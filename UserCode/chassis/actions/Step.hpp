/**
 * @file    Step.hpp
 * @author  syhanjin Luoyue777
 * @date    2026-04-03
 * @brief   上台阶动作
 */
#pragma once
#include "traits.hpp"
#include "chassis/LiftSide.hpp"
#include "chassis/chassis.hpp"
#include "diagnostics/StepActionDiagnostics.hpp"
#include "RingBuffer.hpp"
#include <array>

namespace Action
{

class Step : traits::NoCopy, traits::NoDelete
{
public:
    Step();

    static Step& inst();

    enum class Direction
    {
        Forward,
        Backward
    };

    enum class Height
    {
        Step200,
        Step400,
        R1
    };

    enum class FinalHeight
    {
        Low,
        High,
        R1
    };

    enum class Type : uint8_t
    {
        None,
        Up,
        Down
    };

    void up(const chassis::Posture& stepTargetPos,
            const chassis::Posture& endPos,
            Direction               dir       = Direction::Forward,
            FinalHeight             endHeight = FinalHeight::Low,
            Height                  height    = Height::Step200);

    void down(const chassis::Posture& stepTargetPos,
              const chassis::Posture& endPos,
              Direction               dir       = Direction::Forward,
              FinalHeight             endHeight = FinalHeight::Low,
              Height                  height    = Height::Step200);

    /**
     * 上R1台阶
     * @param stepTargetPos 台阶边缘在世界坐标系下的位姿
     * @param dir 上台阶方向
     */
    void upR1(const chassis::Posture& stepTargetPos, Direction dir = Direction::Forward);

    /**
     * 上R1台阶（直接版本）
     * 以当前位置作为收腿点，立即关闭雷达和陀螺仪并直接进入收腿阶段。
     * @param dir 上台阶方向
     */
    void upR1_direct(Direction dir = Direction::Forward);

    static void TaskEntry(void* self) { static_cast<Step*>(self)->loop(); }

    [[noreturn]] void loop();

    [[nodiscard]] bool isIdle() const
    {
        return chassis_state_ == ChassisState::Idle && front_state_ == LiftState::Idle &&
               rear_state_ == LiftState::Idle;
    }

    [[nodiscard]] bool isFinished() const
    {
        // 失败态也视为 finished，外部等待者可据此解除阻塞，
        // 再通过诊断记录判断这次动作是成功结束还是异常收敛。
        return failed_ || (chassis_state_ == ChassisState::Done &&
                           front_state_ == LiftState::Done && rear_state_ == LiftState::Done);
    }

    static bool dependencyReady()
    {
        return Chassis::motion != nullptr && Chassis::ctrl != nullptr && Chassis::loc != nullptr;
    }

    [[nodiscard]] bool isRunning() const { return !isFinished() && !isIdle(); }

    /** @brief 停止当前 Step 动作并回到未启动状态。 */
    void reset();

    /**
     * 等待执行完成
     */
    void waitForFinish() const
    {
        while (!isFinished())
            osDelay(10);
    }

private:
    osThreadId_t task_;
    osMutexId_t  state_mutex_{};
    osMutexId_t  pending_mutex_{};

    void prepare(const chassis::Posture& stepTargetPos,
                 const chassis::Posture& endPos,
                 Direction               dir);

    void update();

    enum class ChassisState
    {
        Idle,

        // 目标 R{-(HalfChassisDiagonal + SafeDistance), 0, dirRelativeYaw}；
        // 前后腿同步抬升到台阶高度；yaw 到阈值后切换到 Up1_ApproachEdge。
        Up0_PrepareYaw,
        // 目标 R{-(HalfChassisDistanceX + SafeDistance), 0, dirRelativeYaw}；
        // 等待前后腿抬升完成且 y 到阈值后切换到原上台阶动作链。
        Up1_ApproachEdge,
        // UpR1 direct 专用：等待前后腿先抬升到 R1 高度，再进入收前腿流程。
        UpR1Direct_WaitLiftUp,
        // 目标 R{-(AbsWheelOuterEdgeX + SafeDistance), 0, dirRelativeYaw}；
        // 前辅助轮越过台阶边缘，等待前侧腿完成收起。
        Up2_WaitFrontRetract,
        // 目标 R{AbsWheelInnerEdgeX - 3 * SafeDistance, 0, dirRelativeYaw}；
        // 等待后腿收起，之后切到保持台阶 yaw 的 EndPos 相对 x。
        Up3_WaitRearRetract,
        // 目标 R{end_rel.x, 0, dirRelativeYaw}；
        // 等待后腿进入过渡恢复阶段，之后切到保持台阶 yaw 的 EndPos 相对 x/y。
        Up4_MoveToEndX,
        // 目标 R{end_rel.x, end_rel.y, dirRelativeYaw}；
        // 前后腿同步恢复目标高度，离开台阶安全 x 后切最终 EndPos。
        Up5_MoveToEndXY,
        // 目标 EndPos；等待底盘轨迹和前后腿都完成。
        Up6_FinalizePose,

        // 目标 R{-(HalfWheelDiagonal + WheelRadius + 3 * SafeDistance), 0, dirRelativeYaw}；
        // 前后腿同步到过渡高度；yaw 到阈值后切换到 Down1_ApproachFrontAux。
        Down0_PrepareYaw,
        // 目标 R{-(AbsAuxInnerWheelX + 3 * SafeDistance), 0, dirRelativeYaw}；
        // 等待前后腿到过渡高度后进入原下台阶动作链。
        Down1_ApproachFrontAux,
        // 继续前侧辅助轮到达台阶边缘的推进；等待前腿下放完成。
        Down2_WaitFrontDeploy,
        // 目标 R{AbsAuxOuterWheelX - 3 * SafeDistance, 0, dirRelativeYaw}；
        // 等待后腿下放完成。
        Down3_WaitRearDeploy,
        // 目标 W{end_pos.x, end_pos.y, step_target_pos.yaw + dirRelativeYaw}；
        // 腿高度保持不变，离开台阶安全 x 后切最终 EndPos。
        Down4_MoveToEndXY,
        // 目标 EndPos；前后腿同步恢复目标高度，等待底盘完成。
        Down5_FinalizePose,

        Done
    };

    enum class LiftState
    {
        Idle,

        Up0_WaitingLifting,
        Up1_Lifting,
        Up2_WaitRetract,
        Up3_Retracting,
        Up4_WaitDeploy,
        Up5_Deploying,
        Up6_WaitRestoreNormal,
        Up7_RestoringNormal,

        Down0_WaitingLower,
        Down1_WaitDeploy,
        Down2_Deploying,
        Down3_WaitRestoreNormal,
        Down4_RestoringNormal,

        Done
    };

    FinalHeight final_height_ = FinalHeight::Low;

    Height height_ = Height::Step200;

    Direction direction_ = Direction::Forward;

    Type type_{ Type::None };

    float dir_relative_yaw_ = 0.0f;

    ChassisState chassis_state_ = ChassisState::Idle;
    LiftState    front_state_   = LiftState::Idle;
    LiftState    rear_state_    = LiftState::Idle;

    bool failed_ = false;

    struct StepAction
    {
        Type             type{ Type::None };
        chassis::Posture step_target_pos{};
        chassis::Posture end_pos{};
        Direction        direction{ Direction::Forward };
        FinalHeight      final_height{ FinalHeight::Low };
        Height           height{ Height::Step200 };

        bool operator==(const StepAction& other) const
        {
            return type == other.type && direction == other.direction &&
                   final_height == other.final_height && height == other.height &&
                   step_target_pos.x == other.step_target_pos.x &&
                   step_target_pos.y == other.step_target_pos.y &&
                   step_target_pos.yaw == other.step_target_pos.yaw &&
                   end_pos.x == other.end_pos.x && end_pos.y == other.end_pos.y &&
                   end_pos.yaw == other.end_pos.yaw;
        }
    };

    libs::RingBuffer<StepAction, 6> pending_steps_{};
    StepAction                      current_step_{};

    void startFromPending(const StepAction& step);

    [[nodiscard]] bool isDuplicateStep(const StepAction& step) const;

    chassis::Posture  step_target_pos_{};
    chassis::Posture  end_pos_{};
    chassis::Velocity compensation_velocity_{};

    Lift::LiftSide* front_ = nullptr;
    Lift::LiftSide* rear_  = nullptr;

    std::array<InfraredSwitch*, 4> switches{};

    [[nodiscard]] chassis::Posture stepRelativePosture(const float x) const
    {
        return stepRelativePosture({ x, 0.0f, dir_relative_yaw_ });
    }

    [[nodiscard]] chassis::Posture stepRelativePosture(const chassis::Posture& rel_pos) const
    {
        return chassis::loc::IChassisLoc::RelativePosture2WorldPosture(step_target_pos_, rel_pos);
    }

    [[nodiscard]] chassis::Posture currentRelativeToStep() const
    {
        return Chassis::loc->CurrentPostureRelativeTo(step_target_pos_);
    }

    [[nodiscard]] float currentRelativeX() const { return currentRelativeToStep().x; }

    [[nodiscard]] bool yawPrepared() const;
    [[nodiscard]] bool yPrepared() const;
    [[nodiscard]] bool yDownPrepared() const;
    [[nodiscard]] bool upFrontRetractTriggered() const;
    [[nodiscard]] bool upFrontDeployTriggered() const;
    [[nodiscard]] bool downFrontDeployTriggered() const;
    [[nodiscard]] bool downFrontUngrounded() const;
    [[nodiscard]] bool upRearRetractTriggered() const;
    [[nodiscard]] bool upRearDeployTriggered() const;
    [[nodiscard]] bool downRearDeployTriggered() const;
    [[nodiscard]] bool downRearUngrounded() const;

    [[nodiscard]] chassis::Posture endXWithStepYaw() const;

    [[nodiscard]] chassis::Posture endXYWithStepYaw() const;

    [[nodiscard]] float stepUpPosition() const;
    [[nodiscard]] float stepDownTransition2Position() const;
    [[nodiscard]] float stepDownTransition2PositionR() const;

    [[nodiscard]] float selectedFinalPosition() const;

    [[nodiscard]] Diagnostics::StepAction::Context diagnosticContext() const
    {
        return {
            .chassis_stage    = static_cast<uint8_t>(chassis_state_),
            .front_lift_stage = static_cast<uint8_t>(front_state_),
            .rear_lift_stage  = static_cast<uint8_t>(rear_state_),
        };
    }

    /// 停掉底盘与前后 lift 的当前动作，并把状态收敛到 Failed。
    void abort();
    /// 带轨迹衔接模式的底盘目标写入封装。
    [[nodiscard]] bool setChassisTarget(const chassis::Posture& target);
    /// 单侧 lift 目标写入封装，失败时自动上报诊断。
    [[nodiscard]] bool moveLift(Lift::LiftSide*               side,
                                float                         position,
                                const Chassis::Config::Limit& limit);
};

} // namespace Action
