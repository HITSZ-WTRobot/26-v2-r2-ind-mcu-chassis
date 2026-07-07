/**
 * @file    UpR1Switch.cpp
 * @author  syhanjin
 * @date    2026-07-02
 * @brief   Brief description of the file
 *
 * Detailed description (optional).
 *
 */
#include "UpR1Switch.hpp"

#include "device.hpp"

namespace Action
{
namespace
{
constexpr uint32_t FlagStart = 1 << 0;

using namespace Chassis::Config::Lift;

constexpr Chassis::Config::Limit DeployLiftLimit{ MaxSpeed, 2, 2 * 50 };
constexpr Chassis::Config::Limit RetractLiftLimit{ MaxSpeed, MaxOnloadAccel, MaxOnloadAccel * 50 };
} // namespace

UpR1Switch::UpR1Switch()
{
    constexpr osThreadAttr_t attr{
        .name       = "up-r1-switch",
        .stack_size = 1024U * 4U,
        .priority   = osPriorityNormal,
    };

    task_ = osThreadNew(TaskEntry, this, &attr);
    state_mutex_ = osMutexNew(nullptr);
}

UpR1Switch& UpR1Switch::inst()
{
    static UpR1Switch inst;
    return inst;
}

void UpR1Switch::bindDevices()
{
    auto& s   = Device::Switch::infrared_switch;
    switches_ = { &s[0], &s[1], &s[2], &s[3] };

    lift_front_ = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Front);
    lift_rear_  = &Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Rear);
}

bool UpR1Switch::dependencyReady()
{
    return Chassis::motion != nullptr && Chassis::ctrl != nullptr && Chassis::motion->isReady();
}

bool UpR1Switch::switchTriggered(const size_t index) const
{
    return index < switches_.size() && switches_[index] != nullptr &&
           switches_[index]->isTriggered();
}

bool UpR1Switch::moveLift(Lift::LiftSide*               side,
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

bool UpR1Switch::setChassisTargetInBody(const chassis::Posture& target)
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

void UpR1Switch::abort()
{
    if (Chassis::ctrl != nullptr)
        Chassis::ctrl->stop();

    if (lift_front_ != nullptr)
        lift_front_->stop();

    if (lift_rear_ != nullptr && lift_rear_ != lift_front_)
        lift_rear_->stop();

    state_ = State::Done;
}

void UpR1Switch::reset()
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

    if (Chassis::motion != nullptr)
        (void)Chassis::motion->enableRearWheel();

    state_      = State::Idle;
    lift_front_ = nullptr;
    lift_rear_  = nullptr;
    switches_   = {};

    osMutexRelease(state_mutex_);
}

void UpR1Switch::start()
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

    bindDevices();

    if (Chassis::loc_ekf != nullptr)
    {
        Chassis::loc_ekf->setLidarEnabled(false);
        Chassis::loc_ekf->setGyroEnabled(false);
    }

    Chassis::ctrl->stop();

    if (!moveLift(lift_front_, Position::UpR1, OnloadLimit))
    {
        osMutexRelease(state_mutex_);
        return;
    }
    if (!moveLift(lift_rear_, Position::UpR1, OnloadLimit))
    {
        osMutexRelease(state_mutex_);
        return;
    }

    state_ = State::Up0_Lifting;
    osThreadFlagsSet(task_, FlagStart);
    osMutexRelease(state_mutex_);
}

void UpR1Switch::update()
{
    switch (state_)
    {
    case State::Idle:
        break;
    case State::Up0_Lifting:
        if (Chassis::motion != nullptr && Chassis::motion->isLiftAllFinished())
            state_ = State::Up1_WaitOuterRearTrigger;
        break;
    case State::Up1_WaitOuterRearTrigger:
        if (switchTriggered(3U))
        {
            if (!moveLift(lift_rear_, LiftMin, RetractLiftLimit))
                return;
            lift_rear_->setGrounding(false);
            state_ = State::Up2_RetractingRear;
        }
        break;
    case State::Up2_RetractingRear:
        if (lift_rear_ != nullptr && lift_rear_->isFinished())
            state_ = State::Up3_WaitInnerRearTrigger;
        break;
    case State::Up3_WaitInnerRearTrigger:
        if (switchTriggered(2U))
        {
            if (!moveLift(lift_rear_, Position::StepTransitionUp, DeployLiftLimit))
                return;
            if (Chassis::motion != nullptr)
                Chassis::motion->disableRearWheel();
            state_ = State::Up4_DeployingRear;
        }
        break;
    case State::Up4_DeployingRear:
        if (lift_rear_ != nullptr && lift_rear_->isFinished())
            state_ = State::Up5_WaitInnerFrontTrigger;
        break;
    case State::Up5_WaitInnerFrontTrigger:
        if (switchTriggered(1U))
        {
            if (!moveLift(lift_front_, LiftMin, RetractLiftLimit))
                return;
            lift_front_->setGrounding(false);
            if (Chassis::motion == nullptr || !Chassis::motion->enableRearWheel())
            {
                Diagnostics::StepAction::report(
                        diagnosticContext(), Diagnostics::StepAction::Reason::DependencyNotReady);
                abort();
                return;
            }
            state_ = State::Up6_RetractingFront;
        }
        break;
    case State::Up6_RetractingFront:
        if (lift_front_ != nullptr && lift_front_->isFinished())
        {
            if (Chassis::ctrl != nullptr)
                Chassis::ctrl->setVelocityInBody({ -0.2f, 0.0f, 0.0f }, false);
            if (lift_rear_ != nullptr)
                lift_rear_->setGrounding(true);
            state_ = State::Up7_Moving_WaitOuterFrontTrigger;
        }
        break;
    case State::Up7_Moving_WaitOuterFrontTrigger:
        if (switchTriggered(0U))
        {
            if (Chassis::ctrl != nullptr)
                Chassis::ctrl->hold();
            if (!moveLift(lift_front_, Position::StepTransitionUp, DeployLiftLimit))
                return;
            state_ = State::Up8_DeployingFront;
        }
        break;
    case State::Up8_DeployingFront:
        if (lift_front_ != nullptr && lift_front_->isFinished())
        {
            lift_front_->setGrounding(true);
            if (!setChassisTargetInBody({ -0.03f, 0.0f, 0.0f }))
                return;
            state_ = State::Up9_MoveToEnd;
        }
        break;
    case State::Up9_MoveToEnd:
        if (Chassis::ctrl != nullptr && Chassis::ctrl->isTrajectoryFinished())
        {
            if (!moveLift(lift_front_, Position::UpR1EndHeight, DeployLiftLimit))
                return;
            if (!moveLift(lift_rear_, Position::UpR1EndHeight, DeployLiftLimit))
                return;
            state_ = State::Up10_Lifting;
        }
        break;
    case State::Up10_Lifting:
        if (Chassis::motion != nullptr && Chassis::motion->isLiftAllFinished())
            state_ = State::Done;
        break;
    case State::Done:
        break;
    }
}

[[noreturn]] void UpR1Switch::loop()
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
