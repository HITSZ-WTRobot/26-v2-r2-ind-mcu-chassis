/**
 * @file    grip.cpp
 * @brief   夹取机构入口
 */
#include "grip.hpp"

#include "cmsis_os2.h"
#include "device.hpp"

namespace Grip
{

Grip::Grip() :
    arm_vel_controller_(Device::Motor::grip_arm, Config::Motor::ArmVelControllerCfg),
    arm_trajectory_(&arm_vel_controller_, Config::Trajectory::ArmCfg, Config::Trajectory::ArmPDCfg),
    claw_{ RELAY3_GPIO_Port, RELAY3_Pin }
{
    // 默认上电保持张开，避免在校准前误夹持机构或工件。
    openClaw();
}

void init()
{
    // grip 采用单例式入口，重复初始化时直接复用已有实例。
    if (grip != nullptr)
        return;

    grip = new Grip();
}

bool Grip::enable()
{
    // 固定零点初始化完成前禁止使能轨迹控制，避免直接用未定义零点规划姿态。
    if (!isCalibrated())
        return false;

    const bool ok = arm_trajectory_.enable();

    if (!ok)
        disable();

    enabled_ = ok;
    return enabled_;
}

void Grip::disable()
{
    // disable() 内部会先 stop，再关闭速度环输出。
    arm_trajectory_.disable();
    enabled_ = false;
}

void Grip::update_500Hz_2()
{
    // arm 使用内部速度模式，不需要主动维持 controllerUpdate()。
}

void Grip::update_500Hz_1()
{
    // 误差补偿频率低于速度环，但仍需比轨迹推进更快。
    arm_trajectory_.errorUpdate();
}

void Grip::update_100Hz()
{
    // 按固定 dt 推进大臂 S 曲线轨迹。
    arm_trajectory_.profileUpdate(0.01);
}

void Grip::startCalibration()
{
    if (!arm_trajectory_.enable())
    {
        arm_trajectory_.disable();
        return;
    }

    // arm 轴直接移动到 StandBy 位置。
    arm_trajectory_.setTarget(Config::Poses::Standby.arm_pos);
}

bool Grip::planPose(const Config::JointPose& pose)
{
    // 每次新规划前清空旧失败信息，避免上层把上一轮失败误报到本轮动作。
    last_plan_failure_mask_ = 0;
    last_plan_failure_      = {};

    if (!arm_trajectory_.setTarget(pose.arm_pos))
    {
        // bit0 固定表示 arm 轴，供动作诊断按 axis0 展开。
        last_plan_failure_mask_ = 1U << 0U;
        last_plan_failure_[0]   = arm_trajectory_.lastFailureInfo();
        arm_trajectory_.stop();
        return false;
    }

    return true;
}

bool Grip::toStandbyPose()
{
    // 待机时必须保证夹爪张开，避免对接或收纳阶段带着夹持力。
    openClaw();
    return planPose(Config::Poses::Standby);
}

bool Grip::toPrepareGrabPose()
{
    // 准备夹取同样要求夹爪先张开，留给底盘切入和最终夹持动作余量。
    openClaw();
    return planPose(Config::Poses::PrepareGrab2);
}

bool Grip::toGrabPose()
{
    // 夹取执行前先闭爪，再推进到最终夹取姿态。
    closeClaw();
    return planPose(Config::Poses::Grab);
}

bool Grip::toDockingPose()
{
    return planPose(Config::Poses::Docking);
}

bool Grip::toJointPose(const Config::JointPose& pose)
{
    return planPose(pose);
}

float Grip::armPosition() const
{
    return arm_vel_controller_.getMotor()->getAngle();
}

void Grip::openClaw()
{
    setClaw(ClawState::Open);
}

void Grip::closeClaw()
{
    setClaw(ClawState::Closed);
}

void Grip::setClaw(const ClawState state)
{
    claw_state_ = state;
    applyClawOutput(state);
}

void Grip::setClawOpenOverride(const bool enabled)
{
    claw_open_override_ = enabled;
    applyClawOutput(claw_state_);
}

void Grip::applyClawOutput(const ClawState state)
{
    const ClawState output_state = claw_open_override_ ? ClawState::Open : state;
    if (output_state == ClawState::Open)
        claw_.reset();
    else
        claw_.set();
}

void Grip::stop()
{
    arm_trajectory_.stop();
}

bool Grip::isFinished() const
{
    // 只有校准完成且轨迹跑完，外层动作组才可继续推进。
    return isCalibrated() && arm_trajectory_.isFinished();
}

void Grip::waitForFinish() const
{
    // Grip 没有独立事件通知，当前仍使用简单轮询等待。
    while (!isFinished())
        osDelay(10);
}

} // namespace Grip
