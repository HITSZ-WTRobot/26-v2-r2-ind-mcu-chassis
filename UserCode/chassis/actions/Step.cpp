/**
 * @file    Step.cpp
 * @author  syhanjin
 * @date    2026-04-03
 */
#include "Step.hpp"
#include "chassis/chassis.hpp"
#include "main.h"

#include <cmath>

namespace Action
{
namespace
{
constexpr uint32_t FlagStart = 1 << 0;

using namespace Chassis::Config::ChassisInfo;
using namespace Chassis::Config::Lift;

constexpr Chassis::Config::Limit DeployLiftLimit{ MaxSpeed, MaxOnloadAccel, MaxOnloadAccel * 50 };

using chassis::controller::Master;
} // namespace

Step::Step()
{
    constexpr osThreadAttr_t attr{
        .stack_size = 1024 * 4,
        .priority   = osPriorityNormal,
    };
    task_ = osThreadNew(TaskEntry, this, &attr);

    state_mutex_   = osMutexNew(nullptr);
    pending_mutex_ = osMutexNew(nullptr);
}

Step& Step::inst()
{
    static Step inst;
    return inst;
}

void Step::prepare(const chassis::Posture& stepTargetPos,
                   const chassis::Posture& endPos,
                   const Direction         dir)
{
    direction_        = dir;
    dir_relative_yaw_ = dir == Direction::Forward ? 0.0f : 180.0f;
    step_target_pos_  = stepTargetPos;
    end_pos_          = endPos;

    if (dir == Direction::Forward)
    {
        front_ = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Front);
        rear_  = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Rear);

        auto& s  = Device::Switch::infrared_switch;
        switches = { &s[0], &s[1], &s[2], &s[3] };

        compensation_velocity_ = { 0.4, 0, 0 };
    }
    else
    {
        rear_  = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Front);
        front_ = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Rear);

        auto& s  = Device::Switch::infrared_switch;
        switches = { &s[3], &s[2], &s[1], &s[0] };

        compensation_velocity_ = { -0.4, 0, 0 };
    }
}

bool Step::yawPrepared() const
{
    return std::fabs(chassis::Posture::yawError(currentRelativeToStep().yaw, dir_relative_yaw_)) <
           StepPrepareYawThreshold;
}
bool Step::yPrepared() const
{
    return std::fabs(currentRelativeToStep().y) < StepPrepareYThreshold;
}

bool Step::yDownPrepared() const
{
    return std::fabs(currentRelativeToStep().y) < StepPrepareDownYThreshold;
}

bool Step::upFrontRetractTriggered() const
{
    if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
    {
        return chassis_state_ == ChassisState::Up2_WaitFrontRetract && switches[0]->isTriggered();
    }
    else
    {
        return currentRelativeX() > -AbsAuxOuterWheelX + AuxWheelRadius + 3 * SafeDistance;
    }
}

bool Step::upFrontDeployTriggered() const
{
    if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
    {
        return switches[1]->isTriggered();
    }
    else
    {
        return currentRelativeX() > -AbsWheelInnerEdgeX + 3 * SafeDistance;
    }
}

bool Step::downFrontDeployTriggered() const
{
    if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
    {
        return !switches[1]->isTriggered();
    }
    else
    {
        return currentRelativeX() > -AbsWheelInnerEdgeX + 3 * SafeDistance;
    }
}

bool Step::downFrontUngrounded() const
{
    if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
    {
        return !switches[0]->isTriggered();
    }
    else
    {
        return currentRelativeX() > -AbsWheelOuterEdgeX;
    }
}

bool Step::upRearRetractTriggered() const
{
    if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
    {
        return switches[2]->isTriggered();
    }
    else
    {
        return currentRelativeX() > AbsAuxInnerWheelX + AuxWheelRadius + 3 * SafeDistance;
    }
}

bool Step::upRearDeployTriggered() const
{
    if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
    {
        return switches[3]->isTriggered();
    }
    else
    {
        return currentRelativeX() > AbsWheelOuterEdgeX + 3 * SafeDistance;
    }
}
bool Step::downRearDeployTriggered() const
{
    if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
    {
        return !switches[3]->isTriggered();
    }
    else
    {
        return currentRelativeX() > AbsWheelOuterEdgeX + 3 * SafeDistance;
    }
}

bool Step::downRearUngrounded() const
{
    if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
    {
        return !switches[2]->isTriggered();
    }
    else
    {
        return currentRelativeX() > AbsWheelInnerEdgeX;
    }
}

chassis::Posture Step::endXWithStepYaw() const
{
    const auto end_rel = chassis::loc::IChassisLoc::WorldPosture2RelativePosture(step_target_pos_,
                                                                                 end_pos_);
    return stepRelativePosture({ end_rel.x, 0.0f, dir_relative_yaw_ });
}

chassis::Posture Step::endXYWithStepYaw() const
{
    const auto end_rel = chassis::loc::IChassisLoc::WorldPosture2RelativePosture(step_target_pos_,
                                                                                 end_pos_);
    return stepRelativePosture({ end_rel.x, end_rel.y, dir_relative_yaw_ });
}

float Step::stepUpPosition() const
{
    switch (height_)
    {
    case Height::Step400:
        return Position::StepUp400;
    case Height::R1:
        return Position::UpR1;
    case Height::Step200:
    default:
        return Position::StepUp200;
    }
}

float Step::stepDownTransition2Position() const
{
    switch (height_)
    {
    case Height::Step400:
        return Position::StepTransition2Down400;
    case Height::Step200:
    default:
        return Position::StepTransition2Down200;
    }
}
float Step::stepDownTransition2PositionR() const
{
    switch (height_)
    {
    case Height::Step400:
        return Position::StepTransition2Down400R;
    case Height::Step200:
    default:
        return Position::StepTransition2Down200R;
    }
}

float Step::selectedFinalPosition() const
{
    switch (final_height_)
    {
    case FinalHeight::R1:
        return Position::UpR1EndHeight;
    case FinalHeight::High:
        return Position::StepFinalHigh;
    case FinalHeight::Low:
    default:
        return Position::StepFinalLow;
    }
}

void Step::abort()
{
    // 失败后立即停止所有相关执行器，避免底盘和 lift 继续朝旧目标发散。
    if (Chassis::ctrl != nullptr)
        Chassis::ctrl->stop();
    if (front_ != nullptr)
        front_->stop();
    if (rear_ != nullptr && rear_ != front_)
        rear_->stop();
    failed_ = true;
    pending_steps_.clear();
}

void Step::reset()
{
    osMutexAcquire(state_mutex_, osWaitForever);

    if (Chassis::ctrl != nullptr)
        Chassis::ctrl->stop();
    if (front_ != nullptr)
        front_->stop();
    if (rear_ != nullptr && rear_ != front_)
        rear_->stop();

    osMutexAcquire(pending_mutex_, osWaitForever);
    pending_steps_.clear();
    osMutexRelease(pending_mutex_);

    final_height_          = FinalHeight::Low;
    height_                = Height::Step200;
    direction_             = Direction::Forward;
    type_                  = Type::None;
    dir_relative_yaw_      = 0.0f;
    chassis_state_         = ChassisState::Idle;
    front_state_           = LiftState::Idle;
    rear_state_            = LiftState::Idle;
    failed_                = false;
    current_step_          = {};
    step_target_pos_       = {};
    end_pos_               = {};
    compensation_velocity_ = {};
    front_                 = nullptr;
    rear_                  = nullptr;
    switches               = {};

    osMutexRelease(state_mutex_);
}

bool Step::setChassisTarget(const chassis::Posture& target)
{
    if (Chassis::ctrl == nullptr)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        abort();
        return false;
    }
    bool plan_succeeded = false;
    if (height_ == Height::R1)
    {
        plan_succeeded = Chassis::ctrl->setTargetPostureInWorld(
                target, Chassis::Config::Control::UpR1TrajectoryLimit);
    }
    else if (height_ == Height::Step400 && type_ == Type::Down)
    {
        plan_succeeded = Chassis::ctrl->setTargetPostureInWorld(
                target, Chassis::Config::Control::Down400TrajectoryLimit);
    }
    else if (chassis_state_ == ChassisState::Up3_WaitRearRetract)
    {
        plan_succeeded = Chassis::ctrl->setTargetPostureInWorld(
                target, Chassis::Config::Control::UpEndTrajectoryLimit);
    }
    else
    {
        plan_succeeded = Chassis::ctrl->setTargetPostureInWorld(
                target, Chassis::Config::Control::DefaultMeilinLimit);
    }

    if (!plan_succeeded)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::ChassisPlanFailed,
                                        Chassis::ctrl->lastSCurveFailure());
        abort();
        return false;
    }
    return true;
}

bool Step::moveLift(Lift::LiftSide* side, const float position, const Chassis::Config::Limit& limit)
{
    if (side == nullptr)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        abort();
        return false;
    }

    if (side->to(position, limit) < 0.0f)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::LiftPlanFailed,
                                        side->lastPlanFailureInfo());
        abort();
        return false;
    }

    return true;
}

void Step::up(const chassis::Posture& stepTargetPos,
              const chassis::Posture& endPos,
              const Direction         dir,
              const FinalHeight       endHeight,
              const Height            height)
{
    osMutexAcquire(state_mutex_, osWaitForever);

    if (isRunning())
    {
        const StepAction step{ Type::Up, stepTargetPos, endPos, dir, endHeight, height };
        osMutexAcquire(pending_mutex_, osWaitForever);
        if (!isDuplicateStep(step))
        {
            pending_steps_.push(step);
        }
        osMutexRelease(pending_mutex_);
        osMutexRelease(state_mutex_);
        return;
    }
    if (!dependencyReady())
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        osMutexRelease(state_mutex_);
        return;
    }

    startFromPending({ Type::Up, stepTargetPos, endPos, dir, endHeight, height });
    osThreadFlagsSet(task_, FlagStart);
    osMutexRelease(state_mutex_);
}

/**
 * 上R1台阶 - 系统收尾动作，不参与 pending_steps_ 排队。
 * @param stepTargetPos 台阶边缘在世界坐标系下的位姿
 * @param dir 上台阶方向
 */
void Step::upR1(const chassis::Posture& stepTargetPos, const Direction dir)
{
    osMutexAcquire(state_mutex_, osWaitForever);

    if (isRunning())
    {
        Diagnostics::StepAction::report(diagnosticContext(), Diagnostics::StepAction::Reason::Busy);
        osMutexRelease(state_mutex_);
        return;
    }
    if (!dependencyReady())
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        osMutexRelease(state_mutex_);
        return;
    }

    const chassis::Posture endPos =
            chassis::loc::IChassisLoc::RelativePosture2WorldPosture(stepTargetPos,
                                                                    UpR1EndRelativePos);

    failed_ = false;
    prepare(stepTargetPos, endPos, dir);
    final_height_ = FinalHeight::R1;
    height_       = Height::R1;
    type_         = Type::Up;

    chassis_state_ = ChassisState::Up0_PrepareYaw;
    front_state_   = LiftState::Up1_Lifting;
    rear_state_    = LiftState::Up1_Lifting;

    if (!moveLift(front_, stepUpPosition(), OnloadLimit))
    {
        osMutexRelease(state_mutex_);
        return;
    }
    if (!moveLift(rear_, stepUpPosition(), OnloadLimit))
    {
        osMutexRelease(state_mutex_);
        return;
    }

    if (!setChassisTarget(stepRelativePosture(-(HalfChassisDiagonal + SafeDistance))))
    {
        osMutexRelease(state_mutex_);
        return;
    }

    osThreadFlagsSet(task_, FlagStart);
    osMutexRelease(state_mutex_);
}

void Step::upR1_direct(const Direction dir)
{
    osMutexAcquire(state_mutex_, osWaitForever);

    if (isRunning())
    {
        Diagnostics::StepAction::report(diagnosticContext(), Diagnostics::StepAction::Reason::Busy);
        osMutexRelease(state_mutex_);
        return;
    }
    if (!dependencyReady())
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        osMutexRelease(state_mutex_);
        return;
    }

    const chassis::Posture currentPos = Chassis::loc->postureInWorld();

    // 计算收腿阈值距离，减去微小 epsilon 以满足严格不等式
    constexpr float retractThreshold = AbsAuxOuterWheelX - AuxWheelRadius - 3 * SafeDistance;
    constexpr float stepAheadDist    = retractThreshold - 0.005f;

    const chassis::Posture stepOffset = {
        .x = dir == Direction::Forward ? stepAheadDist : -stepAheadDist, .y = 0.0f, .yaw = 0.0f
    };
    const chassis::Posture stepTargetPos =
            chassis::loc::IChassisLoc::RelativePosture2WorldPosture(currentPos, stepOffset);

    const chassis::Posture endPos =
            chassis::loc::IChassisLoc::RelativePosture2WorldPosture(stepTargetPos,
                                                                    UpR1EndRelativePos);

    failed_ = false;
    prepare(stepTargetPos, endPos, dir);
    final_height_ = FinalHeight::R1;
    height_       = Height::R1;
    type_         = Type::Up;

    if (Chassis::loc_ekf != nullptr)
    {
        Chassis::loc_ekf->setGyroEnabled(false);
        Chassis::loc_ekf->setLidarEnabled(false);
    }

    Chassis::ctrl->hold();

    chassis_state_ = ChassisState::UpR1Direct_WaitLiftUp;
    front_state_   = LiftState::Up1_Lifting;
    rear_state_    = LiftState::Up1_Lifting;

    if (!moveLift(front_, stepUpPosition(), OnloadLimit))
    {
        osMutexRelease(state_mutex_);
        return;
    }
    if (!moveLift(rear_, stepUpPosition(), OnloadLimit))
    {
        osMutexRelease(state_mutex_);
        return;
    }

    osThreadFlagsSet(task_, FlagStart);
    osMutexRelease(state_mutex_);
}

void Step::down(const chassis::Posture& stepTargetPos,
                const chassis::Posture& endPos,
                const Direction         dir,
                const FinalHeight       endHeight,
                const Height            height)
{
    osMutexAcquire(state_mutex_, osWaitForever);

    if (isRunning())
    {
        const StepAction step{ Type::Down, stepTargetPos, endPos, dir, endHeight, height };
        osMutexAcquire(pending_mutex_, osWaitForever);
        if (!isDuplicateStep(step))
        {
            pending_steps_.push(step);
        }
        osMutexRelease(pending_mutex_);
        osMutexRelease(state_mutex_);
        return;
    }
    if (!dependencyReady())
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        osMutexRelease(state_mutex_);
        return;
    }

    startFromPending({ Type::Down, stepTargetPos, endPos, dir, endHeight, height });
    osThreadFlagsSet(task_, FlagStart);
    osMutexRelease(state_mutex_);
}

void Step::startFromPending(const StepAction& step)
{
    current_step_ = step;

    failed_ = false;
    prepare(step.step_target_pos, step.end_pos, step.direction);
    final_height_ = step.final_height;
    height_       = step.height;
    type_         = step.type;

    if (step.type == Type::Up)
    {
        chassis_state_              = ChassisState::Up0_PrepareYaw;
        const auto lift_pos         = Chassis::motion->getLiftPosition();
        const auto step_up_position = stepUpPosition();
        if (lift_pos > step_up_position)
        {
            // 如果当前底盘高度已经更高，可能是贴着另一个更高的台阶
            // 下降可能撞到台阶, 此时先进入等待态
            front_state_ = LiftState::Up0_WaitingLifting;
            rear_state_  = LiftState::Up0_WaitingLifting;
        }
        else
        {
            // 遵循正常上台阶流程
            front_state_ = LiftState::Up1_Lifting;
            rear_state_  = LiftState::Up1_Lifting;
            if (!moveLift(front_, stepUpPosition(), OnloadLimit))
                return;
            if (!moveLift(rear_, stepUpPosition(), OnloadLimit))
                return;
        }
        if (!setChassisTarget(stepRelativePosture(-(HalfChassisDiagonal + SafeDistance))))
            return;
    }
    else // Type::Down
    {
        chassis_state_ = ChassisState::Down0_PrepareYaw;
        if (!yDownPrepared())
        {
            front_state_ = LiftState::Down0_WaitingLower;
            rear_state_  = LiftState::Down0_WaitingLower;
        }
        else
        {
            front_state_ = LiftState::Down1_WaitDeploy;
            rear_state_  = LiftState::Down1_WaitDeploy;
            if (!moveLift(front_, Position::StepTransitionDown, OnloadLimit))
                return;
            if (!moveLift(rear_, Position::StepTransitionDown, OnloadLimit))
                return;
        }
        if (!setChassisTarget(
                    stepRelativePosture(-(HalfWheelDiagonal + WheelRadius + 3 * SafeDistance))))
            return;
    }
    // 不调 osThreadFlagsSet —— task 已在 while(isRunning()) 中运行
}

bool Step::isDuplicateStep(const StepAction& step) const
{
    if (pending_steps_.empty())
        return step == current_step_;
    return step == *pending_steps_.back();
}

void Step::update()
{
    switch (chassis_state_)
    {
    case ChassisState::Idle:
        break;

    // 上台阶预备：先到台阶前的安全预备点，并等待 yaw 对准台阶方向。
    case ChassisState::Up0_PrepareYaw:
        if (yawPrepared())
        {
            if (!setChassisTarget(stepRelativePosture(-(HalfChassisDistanceX + SafeDistance))))
                return;
            chassis_state_ = ChassisState::Up1_ApproachEdge;
        }
        break;

    // 上台阶靠近边缘：等待两侧升到台阶高度，并确认 y 偏差足够小。
    case ChassisState::Up1_ApproachEdge:
        if ((front_state_ == LiftState::Up2_WaitRetract ||
             front_state_ == LiftState::Up0_WaitingLifting) &&
            (rear_state_ == LiftState::Up2_WaitRetract ||
             rear_state_ == LiftState::Up0_WaitingLifting) &&
            yPrepared())
        {
            if (!setChassisTarget(stepRelativePosture(-(AbsWheelOuterEdgeX + 3 * SafeDistance))))
                return;

            chassis_state_ = ChassisState::Up2_WaitFrontRetract;
        }
        break;

    // UpR1 direct：先保证前后 lift 已经到 R1 高度，再进入原收前腿流程。
    case ChassisState::UpR1Direct_WaitLiftUp:
        if (front_state_ == LiftState::Up2_WaitRetract && rear_state_ == LiftState::Up2_WaitRetract)
        {
            chassis_state_ = ChassisState::Up2_WaitFrontRetract;
        }
        break;

    // 等前侧腿收起：前辅助轮越过边缘后，等待前侧腿完成收起。
    case ChassisState::Up2_WaitFrontRetract:
        if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
        {
            // 如果理论底盘曲线已完成，但是还没有收腿，提供一个向前的微小速度再让车向前运行一段
            if (Chassis::ctrl->isTrajectoryFinished() && front_state_ == LiftState::Up2_WaitRetract)
            {
                Chassis::ctrl->setVelocityInBody(compensation_velocity_, false);
            }
        }
        if (front_state_ == LiftState::Up4_WaitDeploy)
        {
            if (!setChassisTarget(stepRelativePosture(AbsWheelInnerEdgeX - 3 * SafeDistance)))
                return;

            chassis_state_ = ChassisState::Up3_WaitRearRetract;
        }
        break;

    // 等后侧腿收起：继续推进到后侧跨越条件，等待后侧腿收起完成。
    case ChassisState::Up3_WaitRearRetract:
        if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
        {
            // 如果理论底盘曲线已完成，但是还没有收腿，提供一个向前的微小速度再让车向前运行一段
            if (Chassis::ctrl->isTrajectoryFinished() && rear_state_ == LiftState::Up2_WaitRetract)
            {
                Chassis::ctrl->setVelocityInBody(compensation_velocity_, false);
            }
        }
        if (rear_state_ == LiftState::Up4_WaitDeploy)
        {
            if (!setChassisTarget(endXWithStepYaw()))
                return;

            chassis_state_ = ChassisState::Up4_MoveToEndX;
        }
        break;

    // 保持台阶 yaw 先对齐终点 x，等后侧腿放下或恢复到位。
    case ChassisState::Up4_MoveToEndX:
        if (rear_state_ == LiftState::Up6_WaitRestoreNormal || rear_state_ == LiftState::Done)
        {
            if (!setChassisTarget(endXYWithStepYaw()))
                return;
            chassis_state_ = ChassisState::Up5_MoveToEndXY;
        }
        break;

    // 保持台阶 yaw 走到终点 x/y，离开台阶安全范围后再切最终位姿。
    case ChassisState::Up5_MoveToEndXY:
        if (currentRelativeX() > HalfWheelDiagonal + WheelRadius + 3 * SafeDistance)
        {
            if (!setChassisTarget(end_pos_))
                return;
            chassis_state_ = ChassisState::Up6_FinalizePose;
        }
        break;

    // 上台阶收尾：有下一条则立即接续，否则等待底盘轨迹完成。
    case ChassisState::Up6_FinalizePose:
        if (height_ != Height::R1)
        {
            osMutexAcquire(pending_mutex_, osWaitForever);
            const StepAction* next = pending_steps_.pop();
            osMutexRelease(pending_mutex_);
            if (next != nullptr)
            {
                startFromPending(*next);
                break;
            }
        }
        if (Chassis::ctrl->isTrajectoryFinished())
        {
            chassis_state_ = ChassisState::Done;
        }
        break;

    // 下台阶预备：先到下台阶预备点，此时进行降底盘和前进到主动轮外边缘的并行。
    case ChassisState::Down0_PrepareYaw:
        if (yawPrepared())
        {
            if (!setChassisTarget(stepRelativePosture(-(AbsWheelOuterEdgeX + 3 * SafeDistance))))
                return;
            chassis_state_ = ChassisState::Down1_ApproachFrontAux;
        }
        break;

    // 等待两侧腿到过渡高度，之后下台阶靠近辅助轮内侧前侧边缘，准备下放前腿。
    case ChassisState::Down1_ApproachFrontAux:
        if (front_state_ != LiftState::Down0_WaitingLower &&
            rear_state_ != LiftState::Down0_WaitingLower && front_->isFinished() &&
            rear_->isFinished())
        {
            if (!setChassisTarget(stepRelativePosture(-(AbsAuxInnerWheelX + 3 * SafeDistance))))
                return;
            chassis_state_ = ChassisState::Down2_WaitFrontDeploy;
        }
        break;

    // 等前侧腿下放：前侧腿支撑到位后，底盘继续推进到后侧外辅助轮边缘。
    case ChassisState::Down2_WaitFrontDeploy:
        if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
        {
            if (Chassis::ctrl->isTrajectoryFinished() &&
                front_state_ == LiftState::Down1_WaitDeploy)
            {
                // 如果曲线推进已完成，但腿还没触发，给一个微小速度前移
                Chassis::ctrl->setVelocityInBody(compensation_velocity_, false);
            }
        }
        if (front_state_ == LiftState::Down3_WaitRestoreNormal)
        {
            if (!setChassisTarget(stepRelativePosture(AbsAuxOuterWheelX - 3 * SafeDistance)))
                return;

            chassis_state_ = ChassisState::Down3_WaitRearDeploy;
        }
        break;

    // 等后侧腿下放：后侧腿支撑到位后，保持台阶 yaw 走到终点 x/y。
    case ChassisState::Down3_WaitRearDeploy:
        if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
        {
            if (Chassis::ctrl->isTrajectoryFinished() && rear_state_ == LiftState::Down1_WaitDeploy)
            {
                // 如果曲线推进已完成，但腿还没触发，给一个微小速度前移
                Chassis::ctrl->setVelocityInBody(compensation_velocity_, false);
            }
        }
        if (rear_state_ == LiftState::Down3_WaitRestoreNormal)
        {
            if (!setChassisTarget(endXYWithStepYaw()))
                return;

            chassis_state_ = ChassisState::Down4_MoveToEndXY;
        }
        break;

    // 下台阶离开边缘：离开台阶安全范围后再切最终位姿。
    case ChassisState::Down4_MoveToEndXY:
        if (currentRelativeX() > HalfChassisDiagonal + SafeDistance)
        {
            if (!setChassisTarget(end_pos_))
                return;
            chassis_state_ = ChassisState::Down5_FinalizePose;
        }
        break;

    // 下台阶收尾：有下一条则立即接续，否则等待底盘轨迹完成。
    case ChassisState::Down5_FinalizePose:
    {
        osMutexAcquire(pending_mutex_, osWaitForever);
        const StepAction* next = pending_steps_.pop();
        osMutexRelease(pending_mutex_);
        if (next != nullptr)
        {
            startFromPending(*next);
            break;
        }
        if (Chassis::ctrl->isTrajectoryFinished())
        {
            chassis_state_ = ChassisState::Done;
        }
        break;
    }

    case ChassisState::Done:
        break;
    }

    if (front_state_ == LiftState::Up0_WaitingLifting &&
        rear_state_ == LiftState::Up0_WaitingLifting)
    {
        if (yPrepared() && yawPrepared())
        {
            front_state_ = LiftState::Up1_Lifting;
            rear_state_  = LiftState::Up1_Lifting;

            if (!moveLift(front_, stepUpPosition(), OnloadLimit))
                return;
            if (!moveLift(rear_, stepUpPosition(), OnloadLimit))
                return;
        }
        return;
    }

    if (front_state_ == LiftState::Down0_WaitingLower &&
        rear_state_ == LiftState::Down0_WaitingLower)
    {
        if (yDownPrepared())
        {
            front_state_ = LiftState::Down1_WaitDeploy;
            rear_state_  = LiftState::Down1_WaitDeploy;
            if (!moveLift(front_, Position::StepTransitionDown, OnloadLimit))
                return;
            if (!moveLift(rear_, Position::StepTransitionDown, OnloadLimit))
                return;
        }
        return;
    }

    switch (front_state_)
    {
    case LiftState::Idle:
        break;
    case LiftState::Up0_WaitingLifting:
        break;
    case LiftState::Up1_Lifting:
        if (front_->isFinished())
            front_state_ = LiftState::Up2_WaitRetract;
        break;
    case LiftState::Up2_WaitRetract:
        // TODO: 这里不应该这样扩大安全距离
        // 这里是判断前侧辅助轮有没有上台阶, 如果启用了行程开关，则使用行程开关判断
        if (upFrontRetractTriggered())
        {
            if (final_height_ == FinalHeight::R1 && Chassis::loc_ekf != nullptr)
            {
                Chassis::loc_ekf->setGyroEnabled(false);
                Chassis::loc_ekf->setLidarEnabled(false);
            }
            if (!moveLift(front_, Position::StepTransitionUpFirst, NoloadLimit))
                return;
            front_->setGrounding(false); // 离地
            if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
                Chassis::ctrl->hold(); // 底盘立即停住
            front_state_ = LiftState::Up3_Retracting;
        }
        break;
    case LiftState::Up3_Retracting:
        if (front_->isFinished())
            front_state_ = LiftState::Up4_WaitDeploy;
        break;
    case LiftState::Up4_WaitDeploy:
        // 前轮已经完全登上
        // 通过部署在前腿后方的开关触发
        if (upFrontDeployTriggered())
        {
            if (!moveLift(front_, Position::StepTransitionUp, DeployLiftLimit))
                return;
            front_state_ = LiftState::Up5_Deploying;
        }
        break;
    case LiftState::Up5_Deploying:
        if (front_->isFinished())
        {
            front_->setGrounding(true); // 着地
            front_state_ = LiftState::Up6_WaitRestoreNormal;
        }
        break;
    case LiftState::Up6_WaitRestoreNormal:
        // 等待 rear 同步进入过渡态后统一恢复目标高度。
        break;
    case LiftState::Up7_RestoringNormal:
        if (front_->isFinished())
            front_state_ = LiftState::Done;
        break;
        // 等待离地之后并具备放下前腿条件之后开始放腿
    case LiftState::Down0_WaitingLower:
        break;
    case LiftState::Down1_WaitDeploy:
        if (chassis_state_ == ChassisState::Down0_PrepareYaw ||
            chassis_state_ == ChassisState::Down1_ApproachFrontAux)
            break;

        if (downFrontUngrounded())
        {
            // 离地判定, 前侧未触发
            front_->setGrounding(false);
        }
        // 前腿出去, 保护：底盘状态必须是在等待前轮放下
        if (downFrontDeployTriggered() && chassis_state_ == ChassisState::Down2_WaitFrontDeploy)
        {
            if (!moveLift(front_, stepDownTransition2Position(), StepDownLimit))
                return;
            if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
                Chassis::ctrl->hold();
            front_state_ = LiftState::Down2_Deploying;
        }
        break;
        // 等前侧腿下放完成判定状态，并更改底盘支撑状态
    case LiftState::Down2_Deploying:
        if (front_->isFinished())
        {
            front_->setGrounding(true);
            front_state_ = LiftState::Down3_WaitRestoreNormal;
        }
        break;
        // 等待 rear 同步进入该状态后统一恢复目标高度。
    case LiftState::Down3_WaitRestoreNormal:
        break;
    case LiftState::Down4_RestoringNormal:
        if (front_->isFinished())
        {
            front_state_ = LiftState::Done;
        }
        break;
    case LiftState::Done:
        break;
    }

    switch (rear_state_)
    {
    case LiftState::Idle:
        break;
    case LiftState::Up0_WaitingLifting:
        break;
    case LiftState::Up1_Lifting:
        if (rear_->isFinished())
            rear_state_ = LiftState::Up2_WaitRetract;
        break;
    case LiftState::Up2_WaitRetract:
        // 后腿收起的条件是后腿侧行程开关被触发
        if (upRearRetractTriggered() &&
            (front_state_ == LiftState::Done || front_state_ == LiftState::Up6_WaitRestoreNormal))
        {
            if (!moveLift(rear_, Position::StepTransitionUpSecond, NoloadLimit))
                return;
            rear_->setGrounding(false);
            if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
                Chassis::ctrl->hold(); // 底盘立即停住
            rear_state_ = LiftState::Up3_Retracting;
        }
        break;
    case LiftState::Up3_Retracting:
        if (rear_->isFinished())
            rear_state_ = LiftState::Up4_WaitDeploy;
        break;
    case LiftState::Up4_WaitDeploy:
        // 后轮已经完全登上
        if (upRearDeployTriggered())
        {
            if (!moveLift(rear_, Position::StepTransitionUp, DeployLiftLimit))
                return;
            rear_state_ = LiftState::Up5_Deploying;
        }
        break;
    case LiftState::Up5_Deploying:
        if (rear_->isFinished())
        {
            rear_->setGrounding(true); // 着地
            rear_state_ = LiftState::Up6_WaitRestoreNormal;
        }
        break;
    case LiftState::Up6_WaitRestoreNormal:
    {
        const float final_position = selectedFinalPosition();
        if (!moveLift(front_, final_position, DeployLiftLimit))
            return;
        if (!moveLift(rear_, final_position, DeployLiftLimit))
            return;
        front_state_ = LiftState::Up7_RestoringNormal;
        rear_state_  = LiftState::Up7_RestoringNormal;
        break;
    }
    case LiftState::Up7_RestoringNormal:
        if (rear_->isFinished())
            rear_state_ = LiftState::Done;
        break;
        // 等待离地之后并具备放下后腿条件之后开始放腿
    case LiftState::Down0_WaitingLower:
        break;
    case LiftState::Down1_WaitDeploy:
        if (chassis_state_ == ChassisState::Down0_PrepareYaw ||
            chassis_state_ == ChassisState::Down1_ApproachFrontAux)
            break;

        if (downRearUngrounded())
        {
            // 离地判定
            rear_->setGrounding(false);
        }
        if (downRearDeployTriggered() && chassis_state_ == ChassisState::Down3_WaitRearDeploy)
        {
            if (!moveLift(rear_, stepDownTransition2PositionR(), StepDownLimit))
                return;
            if constexpr (ProjectParts::EnableStepInfraredSwitchLogic)
                Chassis::ctrl->hold();
            rear_state_ = LiftState::Down2_Deploying;
        }
        break;
        // 等待后侧腿下放完成判定状态，并更改底盘支撑状态
    case LiftState::Down2_Deploying:
        if (rear_->isFinished())
        {
            rear_->setGrounding(true);
            rear_state_ = LiftState::Down3_WaitRestoreNormal;
        }
        break;
    case LiftState::Down3_WaitRestoreNormal:
        if (chassis_state_ == ChassisState::Down5_FinalizePose)
        {
            const float final_position = selectedFinalPosition();
            if (!moveLift(front_, final_position, OnloadLimit))
                return;
            if (!moveLift(rear_, final_position, OnloadLimit))
                return;
            front_state_ = LiftState::Down4_RestoringNormal;
            rear_state_  = LiftState::Down4_RestoringNormal;
        }
        break;
    case LiftState::Down4_RestoringNormal:
        if (rear_->isFinished())
        {
            rear_state_ = LiftState::Done;
        }
        break;
    case LiftState::Done:
        break;
    }
}

[[noreturn]] void Step::loop()
{
    for (;;)
    {
        osThreadFlagsWait(FlagStart, osFlagsWaitAll, osWaitForever);

        while (isRunning())
        {
            osMutexAcquire(state_mutex_, osWaitForever);
            if (!isRunning())
            {
                osMutexRelease(state_mutex_);
                break;
            }
            update();
            osMutexRelease(state_mutex_);
            osDelay(1);
        }
    }
}
} // namespace Action
