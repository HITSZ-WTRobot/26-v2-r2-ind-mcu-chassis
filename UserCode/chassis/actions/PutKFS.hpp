/**
 * @file    PutKFS.hpp
 * @author  syhanjin
 * @date    2026-07-04
 * @brief   Independent chassis/lift KFS placement action.
 *
 */
#pragma once
#include "IChassisDef.hpp"
#include "chassis/Config.hpp"
#include "chassis/chassis.hpp"
#include "cmsis_os2.h"
#include "diagnostics/StepActionDiagnostics.hpp"
#include "traits.hpp"

namespace Action
{

class PutKFS : traits::NoCopy, traits::NoDelete
{
public:
    PutKFS();
    static PutKFS& inst();

    enum class State
    {
        Idle,

        S00_ToXGuard,
        S01_ToPrepare1,
        S02_ToPrepare2,
        S03_ToTarget,

        Done,
    };

    /**
     *
     *
     * @param x, y, z, yaw 放卷轴时的末端姿态
     */
    void put(float x, float y, float z, float yaw);

    void update();

    static void TaskEntry(void* self) { static_cast<PutKFS*>(self)->loop(); }

    [[noreturn]] void loop();

    [[nodiscard]] bool isIdle() const { return state_ == State::Idle; }
    [[nodiscard]] bool isFinished() const { return state_ == State::Done; }
    [[nodiscard]] bool isRunning() const { return !isIdle() && !isFinished(); }
    /** @brief 停止当前 PutKFS 动作并回到未启动状态。 */
    void reset();

private:
    static constexpr chassis::Posture Prepare1RelativePosture{ -1.4f, 0.0f, 0.0f };
    static constexpr chassis::Posture Prepare2RelativePosture{ -0.4f, 0.0f, 0.0f };
    static constexpr float            Prepare1YThreshold    = 0.05f;
    static constexpr float            Prepare2YThreshold    = 0.01f;
    static constexpr float            Prepare1YawThreshold  = 1.0f;
    static constexpr float            Prepare2YawThreshold  = 0.5f;
    static constexpr float            YMoveEnableXThreshold = 3.8f;

    osThreadId_t task_{};
    osMutexId_t  state_mutex_{};

    State state_ = State::Idle;

    chassis::Posture target_posture_{};

    float target_lift_pos_{};

    [[nodiscard]] Diagnostics::StepAction::Context diagnosticContext() const
    {
        return {
            .chassis_stage    = static_cast<uint8_t>(state_),
            .front_lift_stage = 0U,
            .rear_lift_stage  = 0U,
        };
    }

    [[nodiscard]] static bool dependencyReady();
    [[nodiscard]] bool setChassisTarget(const chassis::Posture&                            target,
                                        const Chassis::ChassisController::TrajectoryLimit& limit =
                                                Chassis::Config::Control::DefaultWuguanLimit);
    [[nodiscard]] bool moveLiftAll(float position);

    void abort();

    [[nodiscard]] chassis::Posture currentRelativeToTarget() const
    {
        return Chassis::loc->CurrentPostureRelativeTo(target_posture_);
    }

    [[nodiscard]] chassis::Posture targetRelativePosture(const chassis::Posture& rel_pos) const
    {
        return chassis::loc::IChassisLoc::RelativePosture2WorldPosture(target_posture_, rel_pos);
    }
};

} // namespace Action
