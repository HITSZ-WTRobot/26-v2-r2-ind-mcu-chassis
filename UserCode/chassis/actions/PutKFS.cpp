/**
 * @file    PutKFS.cpp
 * @author  syhanjin
 * @date    2026-07-04
 * @brief   Independent chassis/lift KFS placement action.
 *
 */
#include "PutKFS.hpp"

#include "project_parts.hpp"

#include <cmath>

namespace Action
{
namespace
{
constexpr uint32_t FlagStart = 1U << 0;

using LiftType = Chassis::IndLiftMecanum4::LiftType;
} // namespace

PutKFS::PutKFS()
{
    constexpr osThreadAttr_t attr{
        .name       = "put-kfs",
        .stack_size = 1024U * 4U,
        .priority   = osPriorityNormal,
    };

    task_ = osThreadNew(TaskEntry, this, &attr);
    state_mutex_ = osMutexNew(nullptr);
}

PutKFS& PutKFS::inst()
{
    static PutKFS inst;
    return inst;
}

bool PutKFS::dependencyReady()
{
    if constexpr (!ProjectParts::EnablePutKfsAction)
        return false;

    return Chassis::motion != nullptr && Chassis::ctrl != nullptr && Chassis::loc != nullptr &&
           Chassis::motion->isReady();
}

void PutKFS::abort()
{
    if (Chassis::ctrl != nullptr)
        Chassis::ctrl->stop();

    if (Chassis::motion != nullptr)
    {
        Chassis::motion->lift(LiftType::Front).stop();
        Chassis::motion->lift(LiftType::Rear).stop();
    }

    state_ = State::Done;
}

void PutKFS::reset()
{
    osMutexAcquire(state_mutex_, osWaitForever);

    if (Chassis::ctrl != nullptr)
        Chassis::ctrl->stop();

    if (Chassis::motion != nullptr)
    {
        Chassis::motion->lift(LiftType::Front).stop();
        Chassis::motion->lift(LiftType::Rear).stop();
    }

    state_           = State::Idle;
    target_posture_  = {};
    target_lift_pos_ = 0.0f;

    osMutexRelease(state_mutex_);
}

bool PutKFS::setChassisTarget(const chassis::Posture&                            target,
                              const Chassis::ChassisController::TrajectoryLimit& limit)
{
    if (Chassis::ctrl == nullptr)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        abort();
        return false;
    }

    if (!Chassis::ctrl->setTargetPostureInWorld(target, limit))
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::ChassisPlanFailed,
                                        Chassis::ctrl->lastSCurveFailure());
        abort();
        return false;
    }

    return true;
}

bool PutKFS::moveLiftAll(const float position)
{
    if (Chassis::motion == nullptr)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        abort();
        return false;
    }

    auto& front = Chassis::motion->lift(LiftType::Front);
    auto& rear  = Chassis::motion->lift(LiftType::Rear);

    if (front.to(position, Chassis::Config::Lift::OnloadLimit) < 0.0f)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::LiftPlanFailed,
                                        front.lastPlanFailureInfo());
        abort();
        return false;
    }

    if (rear.to(position, Chassis::Config::Lift::OnloadLimit) < 0.0f)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::LiftPlanFailed,
                                        rear.lastPlanFailureInfo());
        abort();
        return false;
    }

    return true;
}

void PutKFS::put(const float x, const float y, const float z, const float yaw)
{
    osMutexAcquire(state_mutex_, osWaitForever);

    if (isRunning())
    {
        Diagnostics::StepAction::report(diagnosticContext(), Diagnostics::StepAction::Reason::Busy);
        osMutexRelease(state_mutex_);
        return;
    }

    if (!dependencyReady() || task_ == nullptr)
    {
        Diagnostics::StepAction::report(diagnosticContext(),
                                        Diagnostics::StepAction::Reason::DependencyNotReady);
        osMutexRelease(state_mutex_);
        return;
    }

    if (state_ == State::Done)
        state_ = State::Idle;

    target_posture_  = { x, y, yaw };
    target_lift_pos_ = Chassis::Config::Lift::chassisHeightToLiftPosition(z);

    Chassis::ctrl->stop();

    const auto rel = currentRelativeToTarget();
    if (!setChassisTarget(targetRelativePosture({ Prepare1RelativePosture.x, rel.y, 0.0f })))
    {
        osMutexRelease(state_mutex_);
        return;
    }

    if (!moveLiftAll(target_lift_pos_))
    {
        osMutexRelease(state_mutex_);
        return;
    }

    state_ = State::S00_ToXGuard;
    osThreadFlagsSet(task_, FlagStart);
    osMutexRelease(state_mutex_);
}

void PutKFS::update()
{
    switch (state_)
    {
    case State::Idle:
    case State::Done:
        break;
    case State::S00_ToXGuard:
    {
        const auto rel = currentRelativeToTarget();
        if (std::fabs(rel.x) < YMoveEnableXThreshold)
        {
            if (!setChassisTarget(targetRelativePosture(Prepare1RelativePosture)))
                return;

            state_ = State::S01_ToPrepare1;
        }
        break;
    }
    case State::S01_ToPrepare1:
    {
        if (Chassis::motion == nullptr)
        {
            Diagnostics::StepAction::report(diagnosticContext(),
                                            Diagnostics::StepAction::Reason::DependencyNotReady);
            abort();
            return;
        }

        const auto rel = currentRelativeToTarget();
        if (std::fabs(rel.y) < Prepare1YThreshold &&
            std::fabs(chassis::Posture::yawError(rel.yaw, 0.0f)) < Prepare1YawThreshold &&
            Chassis::motion->isLiftAllFinished())
        {
            if (!setChassisTarget(targetRelativePosture(Prepare2RelativePosture),
                                  Chassis::Config::Control::PutKFSPrepare2Limit))
                return;

            state_ = State::S02_ToPrepare2;
        }
        break;
    }
    case State::S02_ToPrepare2:
    {
        const auto rel = currentRelativeToTarget();
        if (std::fabs(rel.y) < Prepare2YThreshold &&
            std::fabs(chassis::Posture::yawError(rel.yaw, 0.0f)) < Prepare2YawThreshold &&
            Chassis::motion->isLiftAllFinished())
        {
            if (!setChassisTarget(target_posture_, Chassis::Config::Control::PutKFSTargetLimit))
                return;

            state_ = State::S03_ToTarget;
        }
        break;
    }
    case State::S03_ToTarget:
        if (Chassis::ctrl == nullptr)
        {
            Diagnostics::StepAction::report(diagnosticContext(),
                                            Diagnostics::StepAction::Reason::DependencyNotReady);
            abort();
            return;
        }

        if (Chassis::ctrl->isTrajectoryFinished())
        {
            Chassis::ctrl->hold();
            state_ = State::Done;
        }
        break;
    }
}

[[noreturn]] void PutKFS::loop()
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
