/**
 * @file    ActionState.cpp
 * @author  syhanjin
 * @date    2026-04-23
 */
#include "ActionState.hpp"

#include "chassis/actions/PutKFS.hpp"
#include "chassis/actions/Step.hpp"
#include "chassis/actions/UpR1Switch.hpp"
#include "chassis/chassis.hpp"
#include "cmsis_os2.h"
#include "device.hpp"
#include "grip/actions/roller_store.hpp"
#include "grip/actions/spear_grab.hpp"
#include "grip/grip.hpp"
#include "main.h"
#include "project_parts.hpp"

namespace Protocol::ActionState
{
namespace
{
constexpr uint32_t       ActionStateUpdatePeriodMs = 20U;
constexpr osThreadAttr_t ActionStateTaskAttr{
    .name       = "action-state",
    .stack_size = 512U * sizeof(uint32_t),
    .priority   = osPriorityLow,
};

osThreadId_t task_{};

StepStatus currentStepStatus()
{
    if constexpr (!ProjectParts::EnableStepAction && !ProjectParts::EnablePutKfsAction)
        return StepStatus::Idle;

    bool running  = false;
    bool finished = false;

    if constexpr (ProjectParts::EnableStepAction)
    {
        auto& step         = Action::Step::inst();
        auto& up_r1_switch = Action::UpR1Switch::inst();

        running  = running || step.isRunning() || up_r1_switch.isRunning();
        finished = finished || step.isFinished() || up_r1_switch.isFinished();
    }

    if constexpr (ProjectParts::EnablePutKfsAction)
    {
        auto& put_kfs = Action::PutKFS::inst();

        running  = running || put_kfs.isRunning();
        finished = finished || put_kfs.isFinished();
    }

    if (running)
        return StepStatus::Running;

    if (finished)
        return StepStatus::Done;

    return StepStatus::Idle;
}

ChassisMode currentChassisMode()
{
    // 当前工程仍只实例化 Master 控制器，因此这里暂时只会返回 Stop / Velocity / Position。
    // `ChassisMode::Slave = 3u` 已预留给后续接入从机控制器时使用。
    if constexpr (!ProjectParts::EnableWheelChassis)
        return ChassisMode::Stop;

    if (Chassis::ctrl == nullptr)
        return ChassisMode::Stop;

    switch (Chassis::ctrl->controlMode())
    {
    case Chassis::ChassisController::CtrlMode::Velocity:
        return ChassisMode::Velocity;
    case Chassis::ChassisController::CtrlMode::Posture:
        return ChassisMode::Position;
    case Chassis::ChassisController::CtrlMode::Stopped:
    default:
        return ChassisMode::Stop;
    }
}

bool isChassisCurveFinished()
{
    if constexpr (!ProjectParts::EnableWheelChassis)
        return true;

    if (Chassis::ctrl == nullptr)
        return true;

    return Chassis::ctrl->controlMode() != Chassis::ChassisController::CtrlMode::Posture ||
           Chassis::ctrl->isTrajectoryFinished();
}

LiftStatus currentLiftStatus()
{
    if constexpr (!ProjectParts::EnableLift)
        return LiftStatus::NotEnabled;

    if (Chassis::motion == nullptr || !Chassis::motion->isReady())
        return LiftStatus::Calibrating;

    return Chassis::motion->isLiftAllFinished() ? LiftStatus::Ready : LiftStatus::Running;
}

GripStatus currentGripStatus()
{
    if constexpr (!ProjectParts::EnableGrip)
        return GripStatus::Done;

    if (::Grip::grip == nullptr || !::Grip::grip->isCalibrated())
        return GripStatus::Calibrating;

    const auto& spear = Grip::Action::SpearGrab::inst();

    if constexpr (ProjectParts::EnableKfsAction)
    {
        const auto& kfs = Grip::Action::KfsStore::inst();

        if (kfs.workflowPhase() == Grip::Action::KfsStore::WorkflowPhase::Release)
        {
            return kfs.isRunning() ? GripStatus::KfsRelease : GripStatus::Done;
        }

        if (kfs.workflowPhase() == Grip::Action::KfsStore::WorkflowPhase::Store)
        {
            if (kfs.isRunning())
                return GripStatus::KfsStore;

            if (kfs.isFinished())
                return GripStatus::Done;
        }
    }

    if (spear.isRunning())
        return GripStatus::TakingSpear;

    if (spear.isFinished())
        return GripStatus::Done;

    if (!::Grip::grip->isFinished())
        return GripStatus::Running;

    return GripStatus::Done;
}

uint16_t currentInfraredSwitchState()
{
    uint16_t state = 0u;
    auto&    s     = Device::Switch::infrared_switch;

    for (uint16_t i = 0u; i < 4u; i++)
    {
        if (s[i].isTriggered())
            state |= static_cast<uint16_t>(1u << i);
    }

    return state;
}

TrajectoryOfflineState currentTrajectoryOfflineState()
{
    if (Chassis::offline_trajectory == nullptr)
        return TrajectoryOfflineState::Idle;

    if (Chassis::offline_trajectory->isActive())
    {
        return Chassis::offline_trajectory->isFinished() ? TrajectoryOfflineState::Finished
                                                         : TrajectoryOfflineState::Running;
    }

    if (Chassis::offline_trajectory->isStopped())
        return TrajectoryOfflineState::Interrupted;

    return TrajectoryOfflineState::Idle;
}

[[noreturn]] void loop(void* argument)
{
    for (;;)
    {
        updateTable();
        osDelay(ActionStateUpdatePeriodMs);
    }
}
} // namespace

void init()
{
    if constexpr (!ProjectParts::EnableUpperHostProtocol)
        return;

    if (task_ != nullptr)
        return;

    // 先同步刷新一次，避免协议启动后短时间内仍读到默认零值。
    updateTable();

    task_ = osThreadNew(loop, nullptr, &ActionStateTaskAttr);
    if (task_ == nullptr)
        Error_Handler();
}

void updateTable()
{
    table = pack(currentStepStatus(),
                 currentChassisMode(),
                 isChassisCurveFinished(),
                 currentLiftStatus(),
                 currentGripStatus(),
                 currentTrajectoryOfflineState(),
                 currentInfraredSwitchState());
}

uint16_t tableWithCommandRunning(const PCCommand cmd)
{
    StepStatus             step                     = currentStepStatus();
    ChassisMode            chassis_mode             = currentChassisMode();
    bool                   chassis_curve_finished   = isChassisCurveFinished();
    LiftStatus             lift                     = currentLiftStatus();
    GripStatus             grip                     = currentGripStatus();
    TrajectoryOfflineState trajectory_offline_state = currentTrajectoryOfflineState();

    const auto raw_cmd = static_cast<uint8_t>(cmd);
    if ((raw_cmd & 0xF0U) == 0x50U)
    {
        step = StepStatus::Running;
    }
    else
    {
        switch (cmd)
        {
        case PCCommand::StepUpR1:
        case PCCommand::StepUpR1Direct:
        case PCCommand::PutKFS:
            step = StepStatus::Running;
            break;
        case PCCommand::SetChassisHeight:
            lift = LiftStatus::Running;
            break;
        case PCCommand::StartOfflineTrajectory:
            trajectory_offline_state = TrajectoryOfflineState::Running;
            break;
        case PCCommand::SetGripPose:
        case PCCommand::SetGripPresetPose:
        case PCCommand::TakeSpear:
        case PCCommand::TakeSpearRetry:
        case PCCommand::StoreKFS:
        case PCCommand::ReleaseKFS:
        case PCCommand::SetGripSuction:
        case PCCommand::SetAbdomenSuction:
        case PCCommand::SetGripClaw:
            grip = GripStatus::Running;
            break;
        case PCCommand::StopChassis:
            chassis_mode = ChassisMode::Stop;
            break;
        case PCCommand::SetMasterChassisTargetCurrentState:
        case PCCommand::SetMasterChassisTargetPreviousCurve:
            chassis_mode           = ChassisMode::Position;
            chassis_curve_finished = false;
            break;
        case PCCommand::SetMasterChassisVelocity:
            chassis_mode = ChassisMode::Velocity;
            break;
        case PCCommand::Ping:
        case PCCommand::SlavePushChassisTrajectory:
        case PCCommand::LidarPosture:
        default:
            break;
        }
    }

    return pack(step,
                chassis_mode,
                chassis_curve_finished,
                lift,
                grip,
                trajectory_offline_state,
                currentInfraredSwitchState());
}
} // namespace Protocol::ActionState
