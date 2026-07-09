/**
 * @file    DownR1Switch.hpp
 * @author  syhanjin
 * @date    2026-07-08
 */
#pragma once

#include "chassis/LiftSide.hpp"
#include "chassis/actions/Step.hpp"
#include "chassis/chassis.hpp"
#include "chassis/switch.hpp"
#include "cmsis_os2.h"
#include "diagnostics/StepActionDiagnostics.hpp"
#include "traits.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace Action
{

/**
 * 通过行程开关触发的下 R1 动作。
 */
class DownR1Switch : traits::NoCopy, traits::NoDelete
{
private:
    enum class ChassisState : uint8_t
    {
        Idle,

        Lowering,
        ProbeEdge,
        MoveWaitSecond,
        MoveExtraWaitSecond,
        WaitFrontDeploy,
        MoveWaitFourth,
        WaitRearDeploy,
        MoveEnd,
        RestoreNormal,

        Done
    };

    enum class LiftState : uint8_t
    {
        Idle,

        Lowering,
        WaitDeploy,
        Deploying,
        WaitRestoreNormal,
        RestoringNormal,

        Done
    };

public:
    DownR1Switch();

    static DownR1Switch& inst();

    void start(Step::Direction dir = Step::Direction::Forward);
    void update();
    void reset();

    static void TaskEntry(void* self) { static_cast<DownR1Switch*>(self)->loop(); }

    [[noreturn]] void loop();

    [[nodiscard]] bool isIdle() const
    {
        return chassis_state_ == ChassisState::Idle && front_state_ == LiftState::Idle &&
               rear_state_ == LiftState::Idle;
    }
    [[nodiscard]] bool isFinished() const
    {
        return chassis_state_ == ChassisState::Done && front_state_ == LiftState::Done &&
               rear_state_ == LiftState::Done;
    }
    [[nodiscard]] bool isRunning() const { return !isIdle() && !isFinished(); }

private:
    osThreadId_t task_{};
    osMutexId_t  state_mutex_{};

    std::array<InfraredSwitch*, 4> switches_{};

    ChassisState    chassis_state_{ ChassisState::Idle };
    LiftState       front_state_{ LiftState::Idle };
    LiftState       rear_state_{ LiftState::Idle };
    Step::Direction direction_{ Step::Direction::Forward };

    Lift::LiftSide* lift_front_{};
    Lift::LiftSide* lift_rear_{};

    chassis::Posture final_move_start_{};

    [[nodiscard]] Diagnostics::StepAction::Context diagnosticContext() const
    {
        return {
            .chassis_stage    = static_cast<uint8_t>(chassis_state_),
            .front_lift_stage = static_cast<uint8_t>(front_state_),
            .rear_lift_stage  = static_cast<uint8_t>(rear_state_),
        };
    }

    [[nodiscard]] static bool      dependencyReady();
    [[nodiscard]] float            directionSign() const;
    [[nodiscard]] bool             switchTriggered(size_t index) const;
    [[nodiscard]] chassis::Posture bodyTarget(float x) const;
    [[nodiscard]] bool             movedPastNormalRestorePoint() const;
    [[nodiscard]] bool             moveLift(Lift::LiftSide*               side,
                                            float                         position,
                                            const Chassis::Config::Limit& limit);
    [[nodiscard]] bool             setChassisTargetInBody(const chassis::Posture& target);
    [[nodiscard]] bool             setCompensationVelocity();

    void bindDevices();
    void restoreLocIntake();
    void abort();

    [[nodiscard]] bool startFrontDeploy();
    [[nodiscard]] bool startMoveWaitFourth();
    [[nodiscard]] bool startRearDeploy();
    [[nodiscard]] bool startMoveEnd();
    [[nodiscard]] bool startRestoreNormal();
};

} // namespace Action
