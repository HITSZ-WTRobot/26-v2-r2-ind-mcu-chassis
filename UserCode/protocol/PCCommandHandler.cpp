/**
 * @file    PCCommandHandler.cpp
 * @author  syhanjin
 * @date    2026-05-08
 */
#include "PCCommandHandler.hpp"

#include "ActionState.hpp"
#include "PCFeedback.hpp"
#include "RingBuffer.hpp"
#include "chassis/Config.hpp"
#include "chassis/actions/PutKFS.hpp"
#include "chassis/actions/Step.hpp"
#include "chassis/actions/UpR1Switch.hpp"
#include "chassis/chassis.hpp"
#include "chassis/trajectory/trajectory.hpp"
#include "cmsis_os2.h"
#include "diagnostics/StepActionDiagnostics.hpp"
#include "device.hpp"
#include "grip/Config.hpp"
#include "grip/actions/roller_store.hpp"
#include "grip/actions/spear_grab.hpp"
#include "grip/grip.hpp"
#include "motor_trajectory.hpp"
#include "project_parts.hpp"
#include "system.hpp"
#include "watchdog.hpp"

struct Debug
{
    struct
    {
        chassis::Posture last_received_posture{};
        uint32_t         last_received_posture_timestamp{};
        uint32_t         last_received_timestamp{};
        int32_t          last_received_delay{};
    } lidar;
} debug_{};

namespace Protocol
{
namespace
{
uint32_t read_u32(const uint8_t* data)
{
    return static_cast<uint32_t>(data[0]) << 24 | static_cast<uint32_t>(data[1]) << 16 |
           static_cast<uint32_t>(data[2]) << 8 | static_cast<uint32_t>(data[3]);
}

uint16_t read_u16(const uint8_t* data)
{
    return static_cast<uint16_t>(data[0]) << 8 | static_cast<uint16_t>(data[1]);
}

int16_t read_i16(const uint8_t* data)
{
    return static_cast<int16_t>(static_cast<uint16_t>(data[0]) << 8 |
                                static_cast<uint16_t>(data[1]));
}

float read_positive_or_default(const uint8_t* data, const float scale, const float default_value)
{
    const int16_t raw = read_i16(data);
    if (raw <= 0)
        return default_value;
    return static_cast<float>(raw) / scale;
}

trajectory::LinkMode read_lift_link_mode(const uint8_t* data)
{
    switch (read_u16(data))
    {
    case 1:
        return trajectory::LinkMode::CurrentState;
    case 2:
    case 0:
    default:
        return trajectory::LinkMode::PreviousCurve;
    }
}

constexpr uint32_t MsgReceived = 1 << 0;

constexpr uint32_t LidarPostureTimeoutTicks = 400U;

libs::RingBuffer<Frame, 10> command_buffer_{};

osThreadId_t command_handler_task_{};

Sync::Clock global_clock_{};

service::Watchdog lidar_posture_watchdog_{};

bool to_grip_preset_pose(const uint16_t preset_id)
{
    if (Grip::grip == nullptr || !Grip::grip->enabled())
        return false;

    switch (preset_id)
    {
    case 0:
        return Grip::grip->toStandbyPose();
    case 1:
        return Grip::grip->toPrepareGrabPose();
    case 2:
        return Grip::grip->toGrabPose();
    case 3:
        return Grip::grip->toDockingPose();
    case 4:
        return Grip::grip->toKfsPickupPose();
    case 5:
        return Grip::grip->toKfsStorePose();
    case 6:
        return Grip::grip->toKfsReleasePose();
    default:
        return false;
    }
}

/// 如果离线轨迹正在执行，打断它并将控制权归还 Master。
void ensureMasterControl()
{
    if (Chassis::offline_trajectory != nullptr && Chassis::offline_trajectory->isActive())
        Chassis::stopOfflineTrajectory();
}

void reportStepBusy()
{
    Diagnostics::StepAction::report({}, Diagnostics::StepAction::Reason::Busy);
}

void handleCommand(const Frame& frame)
{
    if (frame.protocol == nullptr)
        return;

    if (frame.from_main_protocol)
    {
        const auto  self_time      = static_cast<float>(frame.rx_timestamp);
        const float target_pc_time = static_cast<float>(frame.tx_timestamp) +
                                     frame.protocol->transitionDelayMS();

        global_clock_.align(self_time, target_pc_time);
    }

    if constexpr (ProjectParts::NeedUpperHostIdentifyInit && ProjectParts::EnableUpperHostProtocol)
    {
        if (frame.from_main_protocol)
            System::Init::upperHostIdentified = true;
    }

    if (frame.cmd != PCCommand::LidarPosture)
        Feedback::sendImmediateActionState(ActionState::tableWithCommandRunning(frame.cmd));

    constexpr auto to_pos = [](const int16_t value) { return static_cast<float>(value) / 2000.0f; };
    constexpr auto to_angle = [](const int16_t v) { return static_cast<float>(v) / 100.0f; };

    const auto& data = frame.data;

    const auto read_posture = [&](const uint32_t offset) -> chassis::Posture
    {
        return { .x   = to_pos(read_i16(&data[offset])),
                 .y   = to_pos(read_i16(&data[offset + 2])),
                 .yaw = to_angle(read_i16(&data[offset + 4])) };
    };

    switch (frame.cmd)
    {
    case PCCommand::Ping:
        break;
    case PCCommand::StopChassis:
        // StopChassis 属于“上位机控制命令”范畴；
        // 当该能力关闭时，协议层收到该帧也会直接忽略。
        if constexpr (ProjectParts::EnablePcControl)
        {
            ensureMasterControl();
            if (Chassis::ctrl != nullptr)
                Chassis::ctrl->stop();
        }
        break;
    case PCCommand::SetChassisHeight:
        if constexpr (ProjectParts::EnablePcControl && ProjectParts::EnableLift)
        {
            ensureMasterControl();
            if (Chassis::motion == nullptr || !Chassis::motion->isReady())
                break;

            const float                  chassis_height = to_pos(read_i16(&data[0]));
            const Chassis::Config::Limit limit{
                .max_spd  = read_positive_or_default(&data[2],
                                                    1000.0f,
                                                    Chassis::Config::Lift::OnloadLimit.max_spd),
                .max_acc  = read_positive_or_default(&data[4],
                                                    100.0f,
                                                    Chassis::Config::Lift::OnloadLimit.max_acc),
                .max_jerk = read_positive_or_default(&data[6],
                                                     1.0f,
                                                     Chassis::Config::Lift::OnloadLimit.max_jerk),
            };
            const trajectory::LinkMode link_mode = read_lift_link_mode(&data[8]);

            Chassis::motion->liftAllTo(Chassis::Config::Lift::chassisHeightToLiftPosition(
                                               chassis_height),
                                       limit,
                                       link_mode);
        }
        break;
    case PCCommand::SlavePushChassisTrajectory:
        break;
    case PCCommand::StartOfflineTrajectory:
        if constexpr (ProjectParts::EnablePcControl && ProjectParts::EnableWheelChassis)
        {
            const uint16_t traj_id    = read_u16(&data[0]);
            const uint16_t mirror_raw = read_u16(&data[2]);
            const bool     mirror     = (mirror_raw != 0);
            if (traj_id < 1 || traj_id > 5 || Chassis::loc == nullptr)
                break;

            const auto [cx, cy, cyaw] = Chassis::loc->postureInWorld();

            // 获取轨迹起点
            float sx, sy, syaw;
            if (traj_id == 1)
            {
                const auto& p = ::Config::TrajectoryOffline::traj1::Points[0];
                sx            = p.x;
                sy            = p.y;
                syaw          = p.yaw;
            }
            else if (traj_id == 2)
            {
                const auto& p = ::Config::TrajectoryOffline::traj2::Points[0];
                sx            = p.x;
                sy            = p.y;
                syaw          = p.yaw;
            }
            else if (traj_id == 3)
            {
                const auto& p = ::Config::TrajectoryOffline::traj3::Points[0];
                sx            = p.x;
                sy            = p.y;
                syaw          = p.yaw;
            }
            else if (traj_id == 4)
            {
                const auto& p = ::Config::TrajectoryOffline::traj4::Points[0];
                sx            = p.x;
                sy            = p.y;
                syaw          = p.yaw;
            }
            else if (traj_id == 5)
            {
                const auto& p = ::Config::TrajectoryOffline::traj5::Points[0];
                sx            = p.x;
                sy            = p.y;
                syaw          = p.yaw;
            }
            else
            {
                return;
            }

            if (mirror)
            {
                sy   = -sy;
                syaw = -syaw;
            }

            constexpr float kPosThreshold = 0.05f; // 5cm
            constexpr float kYawThreshold = 5.0f;  // 5deg

            if (fabsf(cx - sx) > kPosThreshold || fabsf(cy - sy) > kPosThreshold ||
                fabsf(chassis::Posture::yawError(cyaw, syaw)) > kYawThreshold)
                break;

            Chassis::startOfflineTrajectory(static_cast<int>(traj_id), mirror);
        }
        break;
    case PCCommand::PutKFS:
    {
        if constexpr (!ProjectParts::EnablePutKfsAction)
            break;

        if (Action::Step::inst().isRunning() || Action::UpR1Switch::inst().isRunning())
        {
            reportStepBusy();
            break;
        }

        ensureMasterControl();

        const float x   = to_pos(read_i16(&data[0]));
        const float y   = to_pos(read_i16(&data[2]));
        const float z   = to_pos(read_i16(&data[4]));
        const float yaw = to_angle(read_i16(&data[6]));

        Action::PutKFS::inst().put(x, y, z, yaw);
        break;
    }
    case PCCommand::SetMasterChassisTargetCurrentState:
    case PCCommand::SetMasterChassisTargetPreviousCurve:
        if constexpr (ProjectParts::EnablePcControl && ProjectParts::EnableWheelChassis)
        {
            ensureMasterControl();
            if (Chassis::ctrl == nullptr)
                break;
            const chassis::Posture target = { .x   = to_pos(read_i16(&data[0])),
                                              .y   = to_pos(read_i16(&data[2])),
                                              .yaw = to_angle(read_i16(&data[4])) };

            const auto xy_vmax_raw = static_cast<uint16_t>(static_cast<uint16_t>(data[6]) << 4 |
                                                           static_cast<uint16_t>(data[7]) >> 4);

            const auto xy_amax_raw = static_cast<uint16_t>(
                    (static_cast<uint16_t>(data[7]) & 0x0F) << 8 | static_cast<uint16_t>(data[8]));

            const auto yaw_vmax_raw = static_cast<uint16_t>(static_cast<uint16_t>(data[9]) << 4 |
                                                            static_cast<uint16_t>(data[10]) >> 4);

            const auto yaw_amax_raw = static_cast<uint16_t>((static_cast<uint16_t>(data[10]) & 0x0F)
                                                                    << 8 |
                                                            static_cast<uint16_t>(data[11]));

            const float xy_vmax  = static_cast<float>(xy_vmax_raw) / 200.0f;
            const float xy_amax  = static_cast<float>(xy_amax_raw) / 200.0f;
            const auto  yaw_vmax = static_cast<float>(yaw_vmax_raw);
            const auto  yaw_amax = static_cast<float>(yaw_amax_raw);

            const Chassis::ChassisController::TrajectoryLimit limit{
                .x = {
                    .max_spd = xy_vmax,
                    .max_acc = xy_amax,
                    .max_jerk = xy_amax * 50.0f,
                },
                .y = {
                    .max_spd = xy_vmax,
                    .max_acc = xy_amax,
                    .max_jerk = xy_amax * 50.0f,
                },
                .yaw = {
                    .max_spd = yaw_vmax,
                    .max_acc = yaw_amax,
                    .max_jerk = yaw_amax * 50.0f,
                },
            };

            const Chassis::ChassisController::TrajectoryLinkMode link_mode =
                    frame.cmd == PCCommand::SetMasterChassisTargetCurrentState
                            ? Chassis::ChassisController::TrajectoryLinkMode::CurrentState
                            : Chassis::ChassisController::TrajectoryLinkMode::PreviousCurve;

            (void)Chassis::ctrl->setTargetPostureInWorld(target, link_mode, limit);
        }
        break;
    case PCCommand::SetMasterChassisVelocity:
        if constexpr (ProjectParts::EnablePcControl && ProjectParts::EnableWheelChassis)
        {
            ensureMasterControl();
            if (Chassis::ctrl == nullptr)
                break;

            const chassis::Velocity target = { .vx = to_pos(read_i16(&data[0])),
                                               .vy = to_pos(read_i16(&data[2])),
                                               .wz = to_angle(read_i16(&data[4])) };

            Chassis::ctrl->setVelocityInBody(target, false);
        }
        break;
    case PCCommand::SetGripPose:
        if constexpr (ProjectParts::EnablePcControl && ProjectParts::EnableGrip)
        {
            if (Grip::grip == nullptr || !Grip::grip->enabled())
                break;

            // data[2..3] is the legacy turn_pos field. The turn axis is now mechanically fixed
            // at 0 deg, so the firmware keeps the frame layout but ignores that field.
            const Grip::Config::JointPose pose{ .arm_pos = to_angle(read_i16(&data[0])) };

            switch (read_u16(&data[4]))
            {
            case 0:
                break;
            case 1:
                Grip::grip->openClaw();
                break;
            case 2:
                Grip::grip->closeClaw();
                break;
            default:
                break;
            }

            Grip::grip->toJointPose(pose);
        }
        break;
    case PCCommand::SetGripPresetPose:
        if constexpr (ProjectParts::EnablePcControl && ProjectParts::EnableGrip)
        {
            to_grip_preset_pose(read_u16(&data[0]));
        }
        break;
    case PCCommand::LidarPosture:
    {
        // LidarPosture 只在“上位机定位包”能力启用时才参与处理。
        // 否则当前工程使用本地定位，不消费外部位姿观测。
        if constexpr (!ProjectParts::EnablePcLocalization)
            break;

        if (!frame.from_main_protocol || !global_clock_.isStable())
            break;

        // 定位流连接状态统一通过 Watchdog 判定，单位是 EatAll() 消耗的 tick。
        lidar_posture_watchdog_.feed(LidarPostureTimeoutTicks);

        const chassis::Posture pos = { .x   = to_pos(read_i16(&data[0])),
                                       .y   = to_pos(read_i16(&data[2])),
                                       .yaw = to_angle(read_i16(&data[4])) };

        debug_.lidar.last_received_posture = pos;

        const uint32_t lidar_time      = read_u32(data.data() + 6);
        const uint32_t lidar_self_time = global_clock_.pcTime2SelfTime(lidar_time);

        debug_.lidar.last_received_posture_timestamp = lidar_self_time;
        debug_.lidar.last_received_timestamp         = HAL_GetTick();

        debug_.lidar.last_received_delay = static_cast<int32_t>(
                                                   debug_.lidar.last_received_timestamp) -
                                           static_cast<int32_t>(lidar_self_time);

        if (Chassis::motion == nullptr || !Chassis::motion->isReady())
            return;

        // 第一帧外部位姿的职责是“定义系统初值”：
        // - 记录 posture
        // - 触发 `System::Init::initPostureReceive()`
        // - 完成 Loc / Controller 的延迟构造
        if (!System::Init::postureReceived)
        {
            if (Device::Sensor::gyro_yaw == nullptr || !Device::Sensor::gyro_yaw->isConnected())
                return;

            System::Init::posture = pos;
            System::Init::initPostureReceive();
            System::Init::postureReceived = true;
            return;
        }

        Chassis::updateLidar(pos, lidar_self_time);
        break;
    }
    case PCCommand::StepUpR1:
    {
        if constexpr (!ProjectParts::EnableStepAction)
            break;

        const chassis::Posture  stepTarget = read_posture(0);
        const uint16_t          dir        = read_u16(&data[6]);
        Action::Step::Direction direction;
        if (dir == 0)
            direction = Action::Step::Direction::Forward;
        else if (dir == 1)
            direction = Action::Step::Direction::Backward;
        else
            break;

        if (Action::Step::inst().isRunning() || Action::UpR1Switch::inst().isRunning() ||
            Action::PutKFS::inst().isRunning())
        {
            reportStepBusy();
            break;
        }

        ensureMasterControl();

        Action::Step::inst().upR1(stepTarget, direction);
        break;
    }
    case PCCommand::StepUpR1Direct:
    {
        if constexpr (!ProjectParts::EnableStepAction)
            break;

        const uint16_t dir = read_u16(&data[0]);
        if (dir == 0)
        {
            if (Action::Step::inst().isRunning() || Action::UpR1Switch::inst().isRunning() ||
                Action::PutKFS::inst().isRunning())
            {
                reportStepBusy();
                break;
            }

            ensureMasterControl();
            Action::Step::inst().upR1_direct(Action::Step::Direction::Forward);
        }
        else if (dir == 1)
        {
            if (Action::Step::inst().isRunning() || Action::UpR1Switch::inst().isRunning() ||
                Action::PutKFS::inst().isRunning())
            {
                reportStepBusy();
                break;
            }

            ensureMasterControl();
            Action::UpR1Switch::inst().start();
        }
        break;
    }
    case PCCommand::TakeSpear:
    {
        if constexpr (!ProjectParts::EnableSpearGrabAction)
            break;

        ensureMasterControl();

        const chassis::Posture target = { .x   = to_pos(read_i16(&data[0])),
                                          .y   = to_pos(read_i16(&data[2])),
                                          .yaw = to_angle(read_i16(&data[4])) };
        const chassis::Posture end    = { .x   = to_pos(read_i16(&data[6])),
                                          .y   = to_pos(read_i16(&data[8])),
                                          .yaw = to_angle(read_i16(&data[10])) };

        Grip::Action::SpearGrab::inst().grab(target, end, Grip::Config::SpearGrab::LiftExecute);
        break;
    }
    case PCCommand::TakeSpearRetry:
    {
        if constexpr (!ProjectParts::EnableSpearGrabAction)
            break;

        ensureMasterControl();

        const chassis::Posture end = { .x   = to_pos(read_i16(&data[6])),
                                       .y   = to_pos(read_i16(&data[8])),
                                       .yaw = to_angle(read_i16(&data[10])) };

        Grip::Action::SpearGrab::inst().retry(end);
        break;
    }
    case PCCommand::StoreKFS:
        if constexpr (ProjectParts::EnableKfsAction)
            Grip::Action::KfsStore::inst().store();
        break;
    case PCCommand::ReleaseKFS:
        if constexpr (ProjectParts::EnableKfsAction)
            Grip::Action::KfsStore::inst().release();
        break;
    case PCCommand::SetGripSuction:
        if constexpr (ProjectParts::EnableGripSuction)
        {
            if (Device::Suction::grip != nullptr)
            {
                if (read_u16(&data[0]))
                    Device::Suction::grip->activate();
                else
                    Device::Suction::grip->deactivate();
            }
        }
        break;
    case PCCommand::SetAbdomenSuction:
        if constexpr (ProjectParts::EnableAbdomenSuction)
        {
            if (Device::Suction::abdomen != nullptr)
            {
                if (read_u16(&data[0]))
                    Device::Suction::abdomen->activate();
                else
                    Device::Suction::abdomen->deactivate();
            }
        }
        break;
    case PCCommand::SetGripClaw:
        if constexpr (ProjectParts::EnablePcControl && ProjectParts::EnableGrip)
        {
            if (Grip::grip == nullptr || !Grip::grip->enabled())
                break;

            switch (read_u16(&data[0]))
            {
            case 0:
                Grip::grip->openClaw();
                break;
            case 1:
                Grip::grip->closeClaw();
                break;
            default:
                break;
            }
        }
        break;
    default:
    {
        const auto cmd = static_cast<uint8_t>(frame.cmd);
        if ((cmd & 0xF0U) != 0x50U)
            break;

        if constexpr (!ProjectParts::EnableStepAction)
            break;

        const bool type_down = (cmd & 0x08U) != 0U;

        const Action::Step::Direction   direction = (cmd & 0x04U) == 0U
                                                            ? Action::Step::Direction::Forward
                                                            : Action::Step::Direction::Backward;
        const Action::Step::Height      height = (cmd & 0x02U) == 0U ? Action::Step::Height::Step200
                                                                     : Action::Step::Height::Step400;
        const Action::Step::FinalHeight final_height = (cmd & 0x01U) == 0U
                                                               ? Action::Step::FinalHeight::Low
                                                               : Action::Step::FinalHeight::High;

        const chassis::Posture step_target = read_posture(0);
        const chassis::Posture end         = read_posture(6);

        if (Action::Step::inst().isRunning() || Action::UpR1Switch::inst().isRunning() ||
            Action::PutKFS::inst().isRunning())
        {
            reportStepBusy();
            break;
        }

        ensureMasterControl();

        if (type_down)
            Action::Step::inst().down(step_target, end, direction, final_height, height);
        else
            Action::Step::inst().up(step_target, end, direction, final_height, height);

        break;
    }
    }
}

[[noreturn]] void PCCommandHandlerTask(void* argument)
{
    (void)argument;

    for (;;)
    {
        Frame frame{};
        while (command_buffer_.pop(frame))
        {
            handleCommand(frame);
        }
        osThreadFlagsWait(MsgReceived, osFlagsWaitAny, osWaitForever);
    }
}
} // namespace

const Sync::Clock& clock()
{
    return global_clock_;
}

bool isPcLocalizationConnected()
{
    return lidar_posture_watchdog_.isFed();
}

bool isUpperHostIdentified()
{
    return !ProjectParts::NeedUpperHostIdentifyInit || System::Init::upperHostIdentified;
}

namespace CommandHandler
{

bool enqueueFrame(const Frame& frame)
{
    const bool pushed = command_buffer_.push(frame);
    if (pushed && command_handler_task_ != nullptr)
        osThreadFlagsSet(command_handler_task_, MsgReceived);

    return pushed;
}

void startTask()
{
    if (command_handler_task_ != nullptr)
        return;

    constexpr osThreadAttr_t processor_attr{
        .name       = "pc-cmd-processor",
        .stack_size = 4096 * 4,
        .priority   = osPriorityRealtime,
    };

    command_handler_task_ = osThreadNew(PCCommandHandlerTask, nullptr, &processor_attr);
}

} // namespace CommandHandler
} // namespace Protocol
