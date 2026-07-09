/**
 * @file    app.cpp
 * @author  syhanjin
 * @date    2026-03-02
 */
#include "can.h"
#include "chassis/chassis.hpp"
#include "chassis/actions/DownR1Switch.hpp"
#include "chassis/actions/PutKFS.hpp"
#include "chassis/actions/Step.hpp"
#include "chassis/actions/UpR1Switch.hpp"
#include "cmsis_os2.h"
#include "connection.hpp"
#include "device.hpp"
#include "gpio_driver.hpp"
#include "grip/actions/spear_grab.hpp"
#include "grip/grip.hpp"
#include "i2c.hpp"
#include "project_parts.hpp"
#include "protocol.hpp"
#include "system.hpp"
#include "tim.h"

namespace
{
constexpr uint32_t               GuardStopFlag       = 1U << 0;
constexpr uint32_t               GlobalResetFlag     = 1U << 0;
constexpr uint32_t               Key1ResetDebounceMs = 50U;
constexpr Chassis::Config::Limit ResetLiftNormalLimit{
    Chassis::Config::Lift::MaxSpeed,
    2.0f,
    2.0f * 50.0f,
};

osThreadId_t            guard_task{};
osThreadId_t            global_reset_task{};
bsp::gpio::GpioPinInput key0{ KEY0_GPIO_Port, KEY0_Pin };
// KEY1 is the runtime global reset key. It is active-low like KEY0.
bsp::gpio::GpioPinInput key1{ KEY1_GPIO_Port, KEY1_Pin };
bool                    key0_claw_override_active{ false };
Grip::ClawState         key0_claw_restore_state{ Grip::ClawState::Open };
volatile bool           global_reset_ready{ false };
volatile uint32_t       key1_last_reset_request_tick{ 0U };

void handleKey0ClawOverride()
{
    if constexpr (!ProjectParts::EnableGrip)
    {
        return;
    }
    else
    {
        if (Grip::grip == nullptr)
            return;

        if (key0.isReset())
        {
            if (!key0_claw_override_active)
            {
                key0_claw_restore_state   = Grip::grip->clawState();
                key0_claw_override_active = true;
            }
            Grip::grip->setClawOpenOverride(true);
            return;
        }

        if (key0.isSet() && key0_claw_override_active)
        {
            Grip::grip->setClaw(key0_claw_restore_state);
            Grip::grip->setClawOpenOverride(false);
            key0_claw_override_active = false;
        }
    }
}

void handleKey1GlobalResetRequest()
{
    if (!key1.isReset())
        return;

    if (!global_reset_ready || global_reset_task == nullptr)
        return;

    const uint32_t now = HAL_GetTick();
    if (now - key1_last_reset_request_tick < Key1ResetDebounceMs)
        return;

    key1_last_reset_request_tick = now;
    (void)osThreadFlagsSet(global_reset_task, GlobalResetFlag);
}

void resetAllActions()
{
    if constexpr (ProjectParts::EnableStepAction)
    {
        Action::Step::inst().reset();
        Action::UpR1Switch::inst().reset();
        Action::DownR1Switch::inst().reset();
    }

    if constexpr (ProjectParts::EnablePutKfsAction)
        Action::PutKFS::inst().reset();

    if constexpr (ProjectParts::EnableSpearGrabAction)
        Grip::Action::SpearGrab::inst().reset();
}

void globalResetAll()
{
    Chassis::resetOfflineTrajectory();

    resetAllActions();

    if (Chassis::loc_ekf != nullptr)
    {
        Chassis::loc_ekf->setGyroEnabled(true);
        Chassis::loc_ekf->setLidarEnabled(true);
    }

    if constexpr (ProjectParts::EnableGrip)
    {
        key0_claw_override_active = false;
        if (Grip::grip != nullptr)
        {
            Grip::grip->setClawOpenOverride(false);
            (void)Grip::grip->toStandbyPose();
        }
    }

    if constexpr (ProjectParts::EnableWheelChassis)
    {
        if (Chassis::ctrl != nullptr)
            Chassis::ctrl->hold();
    }

    if constexpr (ProjectParts::EnableLift)
    {
        if (Chassis::motion != nullptr)
        {
            Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Front).setGrounding(true);
            Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Rear).setGrounding(true);
            (void)Chassis::motion->enableRearWheel();
            Chassis::motion->liftAllTo(Chassis::Config::Lift::Position::Normal,
                                       ResetLiftNormalLimit);
        }
    }

    Protocol::ActionState::updateTable();
}

[[noreturn]] void GlobalResetTask(void* argument)
{
    (void)argument;

    for (;;)
    {
        osThreadFlagsWait(GlobalResetFlag, osFlagsWaitAny, osWaitForever);
        globalResetAll();
    }
}

void guardStopAll()
{
    if constexpr (ProjectParts::EnableWheelChassis)
    {
        if (Chassis::ctrl != nullptr)
            Chassis::ctrl->setVelocityInBody(chassis::Velocity::zero(), false);
    }

    if constexpr (ProjectParts::EnableLift)
    {
        if (Chassis::motion != nullptr)
        {
            Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Front).stop();
            Chassis::motion->lift(Chassis::IndLiftMecanum4::LiftType::Rear).stop();
        }
    }

    if constexpr (ProjectParts::EnableGrip)
    {
        if (Grip::grip != nullptr)
        {
            Grip::grip->stop();
            Grip::grip->openClaw();
        }
    }

    if constexpr (ProjectParts::EnableAbdomenSuction)
    {
        if (Device::Suction::abdomen != nullptr)
            Device::Suction::abdomen->deactivate();
    }
}

[[noreturn]] void GuardTask(void* argument)
{
    (void)argument;

    for (;;)
    {
        osThreadFlagsWait(GuardStopFlag, osFlagsWaitAny, osWaitForever);
        guardStopAll();
    }
}

void guardInit()
{
    constexpr osThreadAttr_t attr{
        .name       = "guard",
        .stack_size = 512U * sizeof(uint32_t),
        .priority   = osPriorityRealtime,
    };

    guard_task = osThreadNew(GuardTask, nullptr, &attr);
    if (guard_task == nullptr)
        Error_Handler();
}

void globalResetInit()
{
    constexpr osThreadAttr_t attr{
        .name       = "global-reset",
        .stack_size = 1024U * sizeof(uint32_t),
        .priority   = osPriorityRealtime,
    };

    global_reset_task = osThreadNew(GlobalResetTask, nullptr, &attr);
    if (global_reset_task == nullptr)
        Error_Handler();
}
} // namespace

void TIM_Callback_1kHz_1(TIM_HandleTypeDef* htim)
{
    static uint32_t grip_prescaler_500Hz = 0;

    // 上半拍统一完成本周期控制计算，给下半拍的集中 CAN 发送准备好最新输出。
    Chassis::update_1kHz();
    if (Grip::grip != nullptr)
    {
        grip_prescaler_500Hz++;
        if (grip_prescaler_500Hz >= 2)
        {
            Grip::grip->update_500Hz_1();
            grip_prescaler_500Hz = 0;
        }
        else
        {
            Grip::grip->update_500Hz_2();
            Device::dm_motor_pings();
        }
    }
}

void TIM_Callback_1kHz_2(TIM_HandleTypeDef* htim)
{
    // 下半拍集中处理总线发送和管理刷新，避免把 CAN 发送再拆散到两个中断里。
    Device::update_1kHz();

    Connection::updateTable();
    service::Watchdog::EatAll();

    bool need_stop = false;
    if (System::Init::inited())
    {
        if constexpr (ProjectParts::EnableUpperHostProtocol)
        {
            if (Protocol::pc_rx != nullptr && !Protocol::pc_rx->isConnected())
                need_stop = true;
        }
        if constexpr (ProjectParts::EnablePcLocalization)
        {
            if (!Protocol::isPcLocalizationConnected())
                need_stop = true;
        }
    }

    static uint32_t guard_rate_limit = 0;
    if (need_stop && guard_task != nullptr)
    {
        if (++guard_rate_limit >= 50) // 50ms 间隔
        {
            guard_rate_limit = 0;
            (void)osThreadFlagsSet(guard_task, GuardStopFlag);
        }
    }
    else
    {
        guard_rate_limit = 0; // 恢复连接后立即重置计数器
    }
}

void TIM_Callback_100Hz(TIM_HandleTypeDef* htim)
{
    Chassis::update_100Hz();

    if (Grip::grip != nullptr)
        Grip::grip->update_100Hz();
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::gpio::DispatchExtiInterrupt(GPIO_Pin);
    // ai 写的，shit
    if (GPIO_Pin == KEY0_Pin)
        handleKey0ClawOverride();
    if (GPIO_Pin == KEY1_Pin)
        handleKey1GlobalResetRequest();
}

namespace Arena
{
double get_usage_ratio();
}
double usage = 0;

/**
 * @brief Function implementing the initTask thread.
 * @param argument: Not used
 * @retval None
 */
extern "C" void Init(void* argument)
{
    /* 初始化代码 */
    Device::init();

    Chassis::init();

    Protocol::init();

    if constexpr (ProjectParts::EnableGrip)
        Grip::init();

    if constexpr (ProjectParts::EnableStepAction)
    {
        (void)Action::Step::inst();
        (void)Action::UpR1Switch::inst();
        (void)Action::DownR1Switch::inst();
    }

    if constexpr (ProjectParts::EnablePutKfsAction)
        (void)Action::PutKFS::inst();

    if constexpr (ProjectParts::EnableGrip)
    {
        // SpearGrab 构造函数内部会创建后台线程，必须在线程上下文预创建；
        // 后续 ISR / 反馈路径只读取 `::inst()` 暴露的状态，不再承担首次构造职责。
        (void)Grip::Action::SpearGrab::inst();
    }

    // ActionState 低优先级任务只读取这些已预创建好的动作 / 机构状态，因此放在它们之后启动。
    Protocol::ActionState::init();

    Connection::init();

    if (!AppI2C::start_bus2_manager())
        Error_Handler();

    // 检查看门狗是否已满
    if (service::Watchdog::isFull())
        Error_Handler();

    guardInit();
    globalResetInit();

    // 启动定时器
    // 使用 1 kHz 周期中断 + 半周期后比较中断，把“控制计算”和“CAN 发送 / 管理刷新”分到两个半拍。
    HAL_TIM_RegisterCallback(&htim5, HAL_TIM_PERIOD_ELAPSED_CB_ID, TIM_Callback_1kHz_1);
    HAL_TIM_RegisterCallback(&htim5, HAL_TIM_OC_DELAY_ELAPSED_CB_ID, TIM_Callback_1kHz_2);
    HAL_TIM_Base_Start_IT(&htim5);
    HAL_TIM_OC_Start_IT(&htim5, TIM_CHANNEL_1);
    HAL_TIM_RegisterCallback(&htim13, HAL_TIM_PERIOD_ELAPSED_CB_ID, TIM_Callback_100Hz);
    HAL_TIM_Base_Start_IT(&htim13);

    // 这里只等待下位机本地硬件链路在线；上位机辨识/定位首帧等要求统一放到最终初始化完成门槛。
    Connection::waitAll();

    // 等待更新
    osDelay(2000);

    // Motion 非空表示当前调试形态包含“底盘轮组”或“升降机构”至少一个。
    if (Chassis::motion != nullptr)
    {
        if (!Chassis::motion->enable())
            Error_Handler();

        osDelay(1000);

        // 只有升降机构开启时，才需要执行底盘下部抬升校准。
        if constexpr (ProjectParts::EnableLift)
            Chassis::motion->startCalibration();
    }

    // grip 完全独立于底盘 / 升降，可单独校准。
    if constexpr (ProjectParts::EnableGrip)
    {
        if (Grip::grip != nullptr)
            Grip::grip->startCalibration();
    }

    while (true)
    {
        // “底盘 ready”在当前工程里等价为：若启用了升降，则两个 LiftSide 已校准完成；
        // 若未启用升降，则不阻塞启动流程。
        const bool chassis_ready = !ProjectParts::EnableLift ||
                                   (Chassis::motion != nullptr && Chassis::motion->isReady());
        // grip 未启用时不阻塞；启用时必须 Grip 大臂待机归位完成。
        const bool grip_ready = !ProjectParts::EnableGrip ||
                                (Grip::grip != nullptr && Grip::grip->isCalibrated());

        if (chassis_ready && grip_ready)
            break;

        osDelay(1);
    }

    // 若当前不依赖上位机初始位姿，则在这里直接构造 Loc / Controller：
    // - 无陀螺仪：构造 JustEncoder
    // - 有陀螺仪但无上位机定位包：构造本地下位机 EKF
    Chassis::initStandaloneLocCtrl();

    // 矛头机构使能不需要上位机雷达数据，可以独立使能
    if constexpr (ProjectParts::EnableGrip)
    {
        if (Grip::grip == nullptr || !Grip::grip->enable())
            Error_Handler();
    }

    if constexpr (ProjectParts::EnableLift)
    {
        Chassis::motion->liftAllTo(Chassis::Config::Lift::Position::Normal,
                                   Chassis::Config::Lift::OnloadLimit * 0.3);
        Chassis::motion->waitLiftAllFinished();
    }

    // 这里统一等待“系统初始化完成”：
    // - 若启用了上位机串口辨识初始化，则必须先收到任意合法上位机帧；
    // - 若启用了上位机定位包，则还必须等待首个满足当前接入条件的位姿。
    while (!System::Init::inited())
        osDelay(1);

    osDelay(50);

    // 仅在底盘轮组启用时，才真正使能底盘控制器。
    Chassis::enable();
    if constexpr (ProjectParts::EnableWheelChassis)
    {
        if (Chassis::ctrl != nullptr)
            Chassis::ctrl->hold(); // 直接停下来
    }
    global_reset_ready = true;

    // 等待启动
    osDelay(1000);

    // 创建其他 tasks

    usage = Arena::get_usage_ratio();

    /* 初始化完成后退出线程 */
    osThreadExit();
}
