/**
 * @file    grip.hpp
 * @brief   夹取机构入口
 */
#pragma once

#include "Config.hpp"
#include "cmsis_os2.h"
#include "gpio_driver.h"
#include "gpio_driver.hpp"
#include "motor_vel_controller.hpp"
#include "traits.hpp"

#include <array>

namespace Grip
{

enum class ClawState
{
    Open,
    Closed,
};

/**
 * @brief Grip 低层机构对象
 *
 * 负责：
 * - 封装大臂单轴轨迹对象；
 * - 维护夹爪 GPIO 的开合；
 * - 提供上层动作可直接调用的语义姿态接口；
 * - 统一处理姿态规划失败时的立即停车策略。
 */
class Grip : traits::NoCopy, traits::NoDelete
{
public:
    /** @brief 构造底层控制对象并默认张开夹爪。 */
    Grip();

    /** @brief 使能关节轨迹控制器。仅允许在校准完成后调用。 */
    bool enable();
    /** @brief 关闭关节控制器并停止后续输出。 */
    void disable();

    /** @brief 当前 grip 底层轨迹控制是否已整体使能。 */
    [[nodiscard]] bool enabled() const { return enabled_; }

    /** @brief 1 kHz：更新速度环控制输出。 */
    void update_500Hz_2();
    /** @brief 500 Hz：更新位置误差补偿。 */
    void update_500Hz_1();
    /** @brief 100 Hz：推进 S 曲线轨迹。 */
    void update_100Hz();

    /** @brief 启动 grip 大臂待机归位。 */
    void startCalibration();

    /** @brief arm_traj 就位则 grip 校准完成。 */
    [[nodiscard]] bool isCalibrated() const
    {
        return arm_trajectory_.isFinished();
    }

    /** @brief 前往系统待机姿态，并张开夹爪。 */
    bool toStandbyPose();
    /** @brief 前往准备夹取姿态，并张开夹爪等待底盘切入。 */
    bool toPrepareGrabPose();
    /** @brief 前往夹取执行姿态，并先闭合夹爪。 */
    bool toGrabPose();
    /** @brief 前往对接姿态。 */
    bool toDockingPose();
    /** @brief 不附带夹爪语义，直接规划到指定关节位姿。 */
    bool toJointPose(const Config::JointPose& pose);

    /** @brief 当前大臂角度，单位 deg，基于 grip 自身校准零点。 */
    [[nodiscard]] float armPosition() const;

    /** @brief 直接控制夹爪 GPIO 打开。 */
    void openClaw();
    /** @brief 直接控制夹爪 GPIO 闭合。 */
    void closeClaw();
    /** @brief 按软件期望状态控制夹爪。 */
    void setClaw(ClawState state);
    /** @brief 当前夹爪的软件期望状态。 */
    [[nodiscard]] ClawState clawState() const { return claw_state_; }
    /** @brief 强制实际夹爪输出保持张开；软件期望状态仍由 openClaw/closeClaw 维护。 */
    void setClawOpenOverride(bool enabled);
    /** @brief 立即停止当前轨迹。 */
    void stop();

    /** @brief 校准完成且轨迹跑完时返回 true。 */
    [[nodiscard]] bool isFinished() const;
    /** @brief 阻塞等待当前动作结束。 */
    void waitForFinish() const;

    /**
     * @brief 最近一次 planPose() 失败的轴掩码。
     *
     * bit0=arm。上层动作只在 toXxxPose()/toJointPose() 返回 false 后读取该值，
     * 用于生成 S 曲线诊断记录。
     */
    [[nodiscard]] uint8_t lastPlanFailureMask() const { return last_plan_failure_mask_; }
    /// 读取最近一次对应轴的 S 曲线失败详情。
    [[nodiscard]] const velocity_profile::SCurveProfile::FailureInfo& lastPlanFailureInfo(
            const size_t axis) const
    {
        return last_plan_failure_[axis];
    }

private:
    bool enabled_{ false };

    /// 大臂电机速度环控制器。
    controllers::MotorVelController arm_vel_controller_;
    /// 大臂单轴轨迹。
    trajectory::MotorTrajectory<1> arm_trajectory_;

    /// 夹爪气缸 / 电磁控制 GPIO。
    bsp::gpio::GpioPinOutput claw_{};
    /// 当前夹爪的软件期望状态；KEY0 覆写期间实际 GPIO 可能被强制张开。
    volatile ClawState claw_state_{ ClawState::Open };
    /// 临时强制夹爪张开，用于 KEY0 人工覆写。
    volatile bool claw_open_override_{ false };

    /// 最近一次姿态规划失败轴掩码；成功规划会清零。
    uint8_t last_plan_failure_mask_{ 0 };
    /// 最近一次姿态规划失败时，各轴底层轨迹对象给出的 FailureInfo。
    std::array<velocity_profile::SCurveProfile::FailureInfo, 1> last_plan_failure_{};

    /**
     * @brief 按一组关节姿态规划目标
     *
     * 约束：
     * - 规划失败时，立即 stop，避免继续沿旧轨迹运行。
     */
    bool planPose(const Config::JointPose& pose);
    /** @brief 根据覆写状态把夹爪期望状态落到实际 GPIO 输出。 */
    void applyClawOutput(ClawState state);
};

/// 全局单例风格 grip 入口，由 Grip::init() 负责创建。
inline Grip* grip{};

/** @brief 初始化 grip 单例；重复调用安全。 */
void init();

} // namespace Grip
