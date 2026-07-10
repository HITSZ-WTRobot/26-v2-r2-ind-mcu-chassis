/**
 * @file    DownR1Switch.cpp
 * @author  syhanjin
 * @date    2026-07-08
 */
#include "DownR1Switch.hpp"

#include "device.hpp"
#include "protocol/PCProtocol.hpp"

namespace Action
{
namespace
{
constexpr uint32_t FlagStart = 1 << 0;

using namespace Chassis::Config::ChassisInfo;
using namespace Chassis::Config::Lift;

constexpr float FirstMoveDistance  = 0.30f - AbsWheelInnerEdgeX;
constexpr float ExtraMoveDistance  = 0.20f;
constexpr float FourthMoveDistance = AbsWheelInnerEdgeX + AbsAuxOuterWheelX - AuxWheelRadius;
constexpr float FinalMoveDistance  = 0.10f + 0.60f;
constexpr float NormalRestoreAfter = 0.15f;

constexpr Chassis::Config::Limit DeployLiftLimit{ MaxSpeed, 5.0, 5.0 * 50 };
} // namespace

DownR1Switch::DownR1Switch()
{
    constexpr osThreadAttr_t attr{
        .name       = "down-r1-switch",
        .stack_size = 1024U * 4U,
        .priority   = osPriorityNormal,
    };

    task_        = osThreadNew(TaskEntry, this, &attr);
    state_mutex_ = osMutexNew(nullptr);
}

DownR1Switch& DownR1Switch::inst()
{
    static DownR1Switch inst;
    return inst;
}

void DownR1Switch::bindDevices()
{
    auto& s = Device::Switch::infrared_switch;

    if (direction_ == Step::Direction::Forward)
    {
        switches_   = { &s[0], &s[1], &s[2], &s[3] };
        lift_front_ = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Front);
        lift_rear_  = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Rear);
    }
    else
    {
        switches_   = { &s[3], &s[2], &s[1], &s[0] };
        lift_front_ = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Rear);
        lift_rear_  = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Front);
    }
}

bool DownR1Switch::dependencyReady()
{
    return Chassis::motion != nullptr && Chassis::ctrl != nullptr && Chassis::loc != nullptr &&
           Chassis::motion->isReady();
}

float DownR1Switch::directionSign() const
{
    return direction_ == Step::Direction::Forward ? 1.0f : -1.0f;
}

bool DownR1Switch::switchTriggered(const size_t index) const
{
    return index < switches_.size() && switches_[index] != nullptr &&
           !switches_[index]->isTriggered();
}

chassis::Posture DownR1Switch::bodyTarget(const float x) const
{
    return { .x = directionSign() * x, .y = 0.0f, .yaw = 0.0f };
}

bool DownR1Switch::movedPastNormalRestorePoint() const
{
    if (Chassis::loc == nullptr)
        return false;

    const auto rel = Chassis::loc->CurrentPostureRelativeTo(final_move_start_);
    return directionSign() * rel.x > NormalRestoreAfter;
}

bool DownR1Switch::moveLift(Lift::LiftSide*               side,
                            const float                   position,
                            const Chassis::Config::Limit& limit)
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

bool DownR1Switch::setChassisTargetInBody(const chassis::Posture& target)
{
    if (Chassis::ctrl == nullptr)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        abort();
        return false;
    }

    if (!Chassis::ctrl->setTargetPostureInBody(target,
                                               Chassis::Config::Control::UpR1TrajectoryLimit))
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::ChassisPlanFailed,
                                        Chassis::ctrl->lastSCurveFailure());
        abort();
        return false;
    }

    return true;
}

bool DownR1Switch::setCompensationVelocity()
{
    if (Chassis::ctrl == nullptr)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        abort();
        return false;
    }

    Chassis::ctrl->setVelocityInBody(
            { .vx = directionSign() * DownR1Velocity, .vy = 0.0f, .wz = 0.0f }, false);
    return true;
}

void DownR1Switch::restoreLocIntake()
{
    if (Chassis::loc_ekf != nullptr)
    {
        chassis::Posture posture{};
        uint32_t         timestamp{};
        if (Protocol::latestLidarPosture(posture, timestamp))
            (void)Chassis::resetLocEkf(posture);

        Chassis::loc_ekf->setLidarEnabled(true);
        Chassis::loc_ekf->setGyroEnabled(true);
    }
}

void DownR1Switch::abort()
{
    if (Chassis::ctrl != nullptr)
        Chassis::ctrl->stop();

    if (lift_front_ != nullptr)
        lift_front_->stop();

    if (lift_rear_ != nullptr && lift_rear_ != lift_front_)
        lift_rear_->stop();

    restoreLocIntake();
    chassis_state_ = ChassisState::Done;
    front_state_   = LiftState::Done;
    rear_state_    = LiftState::Done;
}

void DownR1Switch::reset()
{
    osMutexAcquire(state_mutex_, osWaitForever);

    if (Chassis::ctrl != nullptr)
        Chassis::ctrl->stop();

    if (lift_front_ != nullptr)
    {
        lift_front_->stop();
        lift_front_->setGrounding(true);
    }

    if (lift_rear_ != nullptr && lift_rear_ != lift_front_)
    {
        lift_rear_->stop();
        lift_rear_->setGrounding(true);
    }

    restoreLocIntake();

    chassis_state_    = ChassisState::Idle;
    front_state_      = LiftState::Idle;
    rear_state_       = LiftState::Idle;
    direction_        = Step::Direction::Forward;
    lift_front_       = nullptr;
    lift_rear_        = nullptr;
    switches_         = {};
    final_move_start_ = {};

    osMutexRelease(state_mutex_);
}

void DownR1Switch::start(const Step::Direction dir)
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
    if (task_ == nullptr)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        osMutexRelease(state_mutex_);
        return;
    }

    direction_ = dir;
    bindDevices();

    if (Chassis::loc_ekf != nullptr)
    {
        Chassis::loc_ekf->setLidarEnabled(false);
        Chassis::loc_ekf->setGyroEnabled(false);
    }

    Chassis::ctrl->hold();

    if (!moveLift(lift_front_, Position::StepTransitionDown, OnloadLimit))
    {
        osMutexRelease(state_mutex_);
        return;
    }
    if (!moveLift(lift_rear_, Position::StepTransitionDown, OnloadLimit))
    {
        osMutexRelease(state_mutex_);
        return;
    }

    chassis_state_ = ChassisState::Lowering;
    front_state_   = LiftState::Lowering;
    rear_state_    = LiftState::Lowering;
    osThreadFlagsSet(task_, FlagStart);
    osMutexRelease(state_mutex_);
}

bool DownR1Switch::startFrontDeploy()
{
    if (Chassis::ctrl != nullptr)
        Chassis::ctrl->hold();

    if (lift_front_ != nullptr)
        lift_front_->setGrounding(false);

    if (!moveLift(lift_front_, Position::StepTransition2DownR1, DeployLiftLimit))
        return false;

    front_state_   = LiftState::Deploying;
    chassis_state_ = ChassisState::WaitFrontDeploy;
    return true;
}

bool DownR1Switch::startMoveWaitFourth()
{
    if (lift_front_ != nullptr)
        lift_front_->setGrounding(true);

    if (!setChassisTargetInBody(bodyTarget(FourthMoveDistance)))
        return false;

    chassis_state_ = ChassisState::MoveWaitFourth;
    return true;
}

bool DownR1Switch::startRearDeploy()
{
    if (Chassis::ctrl != nullptr)
        Chassis::ctrl->hold();

    if (lift_rear_ != nullptr)
        lift_rear_->setGrounding(false);

    if (!moveLift(lift_rear_, Position::StepTransition2DownR1, DeployLiftLimit))
        return false;

    rear_state_    = LiftState::Deploying;
    chassis_state_ = ChassisState::WaitRearDeploy;
    return true;
}

bool DownR1Switch::startMoveEnd()
{
    if (Chassis::loc == nullptr)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        abort();
        return false;
    }

    if (lift_rear_ != nullptr)
        lift_rear_->setGrounding(true);

    final_move_start_ = Chassis::loc->postureInWorld();

    if (!setChassisTargetInBody(bodyTarget(FinalMoveDistance)))
        return false;

    chassis_state_ = ChassisState::MoveEnd;
    return true;
}

bool DownR1Switch::startRestoreNormal()
{
    if (!moveLift(lift_front_, Position::Normal, OnloadLimit))
        return false;
    if (!moveLift(lift_rear_, Position::Normal, OnloadLimit))
        return false;

    front_state_   = LiftState::RestoringNormal;
    rear_state_    = LiftState::RestoringNormal;
    chassis_state_ = ChassisState::RestoreNormal;
    return true;
}

void DownR1Switch::update()
{
    if (front_state_ == LiftState::Deploying && lift_front_ != nullptr && lift_front_->isFinished())
    {
        lift_front_->setGrounding(true);
        front_state_ = LiftState::WaitRestoreNormal;
    }

    if (rear_state_ == LiftState::Deploying && lift_rear_ != nullptr && lift_rear_->isFinished())
    {
        lift_rear_->setGrounding(true);
        rear_state_ = LiftState::WaitRestoreNormal;
    }

    if (front_state_ == LiftState::RestoringNormal && lift_front_ != nullptr &&
        lift_front_->isFinished())
    {
        front_state_ = LiftState::Done;
    }

    if (rear_state_ == LiftState::RestoringNormal && lift_rear_ != nullptr &&
        lift_rear_->isFinished())
    {
        rear_state_ = LiftState::Done;
    }

    switch (chassis_state_)
    {
    case ChassisState::Idle:
        break;
    case ChassisState::Lowering:
        if (lift_front_ != nullptr && lift_rear_ != nullptr && lift_front_->isFinished() &&
            lift_rear_->isFinished())
        {
            front_state_ = LiftState::WaitDeploy;
            rear_state_  = LiftState::WaitDeploy;
            if (!setCompensationVelocity())
                return;
            chassis_state_ = ChassisState::ProbeEdge;
        }
        break;
    case ChassisState::ProbeEdge:
        if (switchTriggered(0U))
        {
            if (Chassis::ctrl != nullptr)
                Chassis::ctrl->hold();
            if (!setChassisTargetInBody(bodyTarget(FirstMoveDistance)))
                return;
            chassis_state_ = ChassisState::MoveWaitSecond;
        }
        break;
    case ChassisState::MoveWaitSecond:
        if (switchTriggered(1U))
        {
            (void)startFrontDeploy();
            break;
        }
        if (Chassis::ctrl != nullptr && Chassis::ctrl->isTrajectoryFinished())
        {
            if (!setChassisTargetInBody(bodyTarget(ExtraMoveDistance)))
                return;
            chassis_state_ = ChassisState::MoveExtraWaitSecond;
        }
        break;
    case ChassisState::MoveExtraWaitSecond:
        if (switchTriggered(1U))
        {
            (void)startFrontDeploy();
            break;
        }
        if (Chassis::ctrl != nullptr && Chassis::ctrl->isTrajectoryFinished())
        {
            if (!setCompensationVelocity())
                return;
        }
        break;
    case ChassisState::WaitFrontDeploy:
        if (Chassis::ctrl != nullptr)
            Chassis::ctrl->hold();
        if (front_state_ == LiftState::WaitRestoreNormal)
            (void)startMoveWaitFourth();
        break;
    case ChassisState::MoveWaitFourth:
        if (switchTriggered(3U))
        {
            (void)startRearDeploy();
            break;
        }
        if (Chassis::ctrl != nullptr && Chassis::ctrl->isTrajectoryFinished())
        {
            if (!setCompensationVelocity())
                return;
        }
        break;
    case ChassisState::WaitRearDeploy:
        if (Chassis::ctrl != nullptr)
            Chassis::ctrl->hold();
        if (rear_state_ == LiftState::WaitRestoreNormal)
            (void)startMoveEnd();
        break;
    case ChassisState::MoveEnd:
        if (movedPastNormalRestorePoint())
            (void)startRestoreNormal();
        break;
    case ChassisState::RestoreNormal:
        if (Chassis::ctrl != nullptr && Chassis::motion != nullptr &&
            Chassis::ctrl->isTrajectoryFinished() && front_state_ == LiftState::Done &&
            rear_state_ == LiftState::Done)
        {
            Chassis::ctrl->hold();
            restoreLocIntake();
            chassis_state_ = ChassisState::Done;
        }
        break;
    case ChassisState::Done:
        break;
    }
}

[[noreturn]] void DownR1Switch::loop()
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
