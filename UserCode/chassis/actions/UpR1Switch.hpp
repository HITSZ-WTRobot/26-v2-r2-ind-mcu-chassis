/**
 * @file    UpR1Switch.hpp
 * @author  syhanjin
 * @date    2026-07-02
 */
#pragma once
#include "chassis/LiftSide.hpp"
#include "chassis/chassis.hpp"
#include "chassis/switch.hpp"
#include "cmsis_os2.h"
#include "diagnostics/StepActionDiagnostics.hpp"
#include "traits.hpp"

#include <array>
#include <cstddef>

namespace Action
{

/**
 * 通过行程开关触发的上 R1 动作，R1 主动推进
 */
class UpR1Switch : traits::NoCopy, traits::NoDelete
{
public:
    UpR1Switch();

    static UpR1Switch& inst();

    enum class State
    {
        Idle,

        Up0_Lifting,
        Up1_WaitOuterRearTrigger,
        Up2_RetractingRear,
        Up3_WaitInnerRearTrigger,
        Up4_DeployingRear,
        Up5_WaitInnerFrontTrigger,
        Up6_RetractingFront,
        Up7_Moving_WaitOuterFrontTrigger,
        Up8_DeployingFront,
        Up9_MoveToEnd,
        Up10_Lifting,

        Done
    };

    void start();
    void update();
    void reset();

    static void TaskEntry(void* self) { static_cast<UpR1Switch*>(self)->loop(); }

    [[noreturn]] void loop();

    [[nodiscard]] bool isIdle() const { return state_ == State::Idle; }
    [[nodiscard]] bool isFinished() const { return state_ == State::Done; }
    [[nodiscard]] bool isRunning() const { return !isIdle() && !isFinished(); }

private:
    osThreadId_t task_{};
    osMutexId_t  state_mutex_{};

    std::array<InfraredSwitch*, 4> switches_{};

    State state_{ State::Idle };

    Lift::LiftSide* lift_front_{};
    Lift::LiftSide* lift_rear_{};

    [[nodiscard]] Diagnostics::StepAction::Context diagnosticContext() const
    {
        return {
            .chassis_stage    = static_cast<uint8_t>(state_),
            .front_lift_stage = 0U,
            .rear_lift_stage  = 0U,
        };
    }

    [[nodiscard]] static bool dependencyReady();
    [[nodiscard]] bool        switchTriggered(size_t index) const;
    [[nodiscard]] bool        moveLift(Lift::LiftSide*               side,
                                       float                         position,
                                       const Chassis::Config::Limit& limit);
    [[nodiscard]] bool        setChassisTargetInBody(const chassis::Posture& target);

    void bindDevices();
    void abort();
};

} // namespace Action
