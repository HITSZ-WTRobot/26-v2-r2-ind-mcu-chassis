/**
 * @file    PutKFS.hpp
 * @author  syhanjin
 * @date    2026-07-04
 * @brief   Brief description of the file
 *
 * Detailed description (optional).
 *
 */
#pragma once
#include "IChassisDef.hpp"
#include "chassis/Config.hpp"
#include "chassis/chassis.hpp"

namespace Action
{

class PutKFS
{
public:
    PutKFS();

    enum class State
    {
        Idle,

        // S00_EnsureLow,
        S01_ToPrepare,
        S02_ToTarget,

        Done,
    };

    /**
     *
     *
     * @param x, y, z, yaw 放卷轴时的末端姿态
     */
    void put(const float x, const float y, const float z, const float yaw)
    {
        target_posture_  = { x, y, yaw };
        target_lift_pos_ = Chassis::Config::Lift::chassisHeightToLiftPosition(z);

        Chassis::ctrl->setTargetPostureInWorld(targetRelativePosture({ -0.4, 0, 0 }),
                                               Chassis::Config::Control::DefaultWuguanLimit);
        Chassis::motion->liftAllTo(target_lift_pos_);
        state_ = State::S01_ToPrepare;
    }

    void update()
    {
        switch (state_)
        {
        case State::Idle:
            break;
        case State::S01_ToPrepare:
        {
            const auto [x, y, yaw] = currentRelativeToTarget();
            if (fabsf(y) < 0.05 && fabsf(yaw) < 1.0f && Chassis::motion->isLiftAllFinished())
            {
                Chassis::ctrl->setTargetPostureInWorld(
                        target_posture_, Chassis::Config::Control::DefaultWuguanLimit);
                state_ = State::S02_ToTarget;
            }
            break;
        }
        case State::S02_ToTarget:
            if (Chassis::ctrl->isTrajectoryFinished())
            {
                Chassis::ctrl->hold();
                state_ = State::Done;
            }
            break;
        case State::Done:
            break;
        }
    }

private:
    State state_ = State::Idle;

    chassis::Posture target_posture_;

    float target_lift_pos_;

    [[nodiscard]] chassis::Posture currentRelativeToTarget() const
    {
        return Chassis::loc->CurrentPostureRelativeTo(target_posture_);
    }

    [[nodiscard]] float currentRelativeX() const { return currentRelativeToTarget().x; }

    [[nodiscard]] chassis::Posture targetRelativePosture(const chassis::Posture& rel_pos) const
    {
        return chassis::loc::IChassisLoc::RelativePosture2WorldPosture(target_posture_, rel_pos);
    }
};

} // namespace Action
