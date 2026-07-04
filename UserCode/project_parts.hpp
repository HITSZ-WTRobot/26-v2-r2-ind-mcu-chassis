/**
 * @file    project_parts.hpp
 * @brief   项目模块启用开关
 *
 * 本文件是“组件启用逻辑”的唯一入口。
 *
 * 使用规则：
 * - 只修改下面 12 个 0 / 1 宏；
 * - 这些开关的设计目的，是方便局部联调 / 排障 / 单机构验证；
 * - 正式比赛或正式交付构建时，必须按完整硬件形态启用全部功能，不把它当作长期产品分型配置；
 * - 业务代码不要直接重新组合原始宏，统一使用本文件中派生出来的
 *   `ProjectParts::EnableXxx` / `NeedXxx` 常量；
 * - 派生常量的存在意义，是把“模块开关”翻译成“系统能力”。
 *
 * 十二个一级开关分别代表：
 * 1. 底盘（四个底盘电机组成的 mecanum4 平面运动部分）
 * 2. 升降（两个抬升电机组成的抬升机构）
 * 3. grip（夹取机构本体：arm / turn / claw）
 * 4. grip suction（挂在 grip 上的吸盘）
 * 5. grip suction pressure sensor（挂在吸盘上的气压计）
 * 6. 腹部吸盘（位于车体腹部的独立吸盘，当前不连气压计）
 * 7. 陀螺仪（当前为航向陀螺仪）
 * 8. 上位机定位包（上位机下发的外部位姿观测）
 * 9. 上位机控制指令（上位机其他控制命令）
 * 10. 上位机串口辨识初始化（下位机持续发送 0xAA，直到收到任意合法上位机帧）
 * 11. connection table I2C 周期发送
 * 12. Step 红外行程开关切换逻辑（关闭时回退到原位置阈值判定）
 *
 * 常见组合：
 * - 仅底盘调试：
 *   `WHEEL_CHASSIS=1, LIFT=0, GRIP=0, GYRO=0, PC_LOCALIZATION=0, PC_CONTROL=0`
 *   => 使用 JustEncoder 做纯编码器定位
 * - 底盘 + 升降：
 *   `WHEEL_CHASSIS=1, LIFT=1`
 *   => 可独立调试整车下部机构，但不依赖 grip / 上位机
 * - 仅升降：
 *   `WHEEL_CHASSIS=0, LIFT=1`
 *   => 只保留抬升机构初始化、校准和更新逻辑
 * - 仅 grip：
 *   `GRIP=1`，`GRIP_SUCTION=0/1` 视当前调试对象而定，其余可全关
 * - 底盘 + 陀螺仪：
 *   `WHEEL_CHASSIS=1, GYRO=1, PC_LOCALIZATION=0`
 *   => 使用下位机本地 EKF，不等待上位机初始位姿
 * - 底盘 + 陀螺仪 + 上位机定位包：
 *   `WHEEL_CHASSIS=1, GYRO=1, PC_LOCALIZATION=1`
 *   => 使用上下位机融合定位，并等待满足接入条件的上位机初始位姿
 * - 完整项目：
 *   全部置 1
 */
#pragma once

/// 启用四轮底盘部分。它决定是否初始化轮电机、是否构造底盘 Loc / Controller。
#ifndef PROJECT_PART_ENABLE_WHEEL_CHASSIS
#    define PROJECT_PART_ENABLE_WHEEL_CHASSIS 1
#endif

/// 启用前后两个抬升电机组成的升降机构。
#ifndef PROJECT_PART_ENABLE_LIFT
#    define PROJECT_PART_ENABLE_LIFT 1
#endif

/// 启用夹取机构本体，包括 arm / turn 电机、夹爪 GPIO，以及取矛头动作组。
#ifndef PROJECT_PART_ENABLE_GRIP
#    define PROJECT_PART_ENABLE_GRIP 1
#endif

/// 启用挂在 grip 上的吸盘组件，包括气泵 GPIO 与吸附判定逻辑。
#ifndef PROJECT_PART_ENABLE_GRIP_SUCTION
#    define PROJECT_PART_ENABLE_GRIP_SUCTION 1
#endif

/// 启用挂在 grip suction 上的气压计；关闭时吸盘仍可开关，但不再提供是否吸住的判断能力。
#ifndef PROJECT_PART_ENABLE_GRIP_SUCTION_PRESSURE_SENSOR
#    define PROJECT_PART_ENABLE_GRIP_SUCTION_PRESSURE_SENSOR 0
#endif

/// 启用陀螺仪输入。关闭时底盘定位退化为 JustEncoder。
#ifndef PROJECT_PART_ENABLE_GYRO
#    define PROJECT_PART_ENABLE_GYRO 1
#endif

/// 启用上位机外部定位包接入。它要求底盘与陀螺仪同时启用。
#ifndef PROJECT_PART_ENABLE_PC_LOCALIZATION
#    define PROJECT_PART_ENABLE_PC_LOCALIZATION 1
#endif

/// 启用上位机控制命令接入，例如 Stop / StepUp200 / StepDown200 等。
#ifndef PROJECT_PART_ENABLE_PC_CONTROL
#    define PROJECT_PART_ENABLE_PC_CONTROL 1
#endif

/// 启用上位机串口辨识初始化；开启后，下位机会持续发送 0xAA，直到收到任意合法上位机帧。
#ifndef PROJECT_PART_ENABLE_UPPER_HOST_IDENTIFY_INIT
#    define PROJECT_PART_ENABLE_UPPER_HOST_IDENTIFY_INIT 0
#endif

/// 启用 connection table 的 I2C 周期发送。
#ifndef PROJECT_PART_ENABLE_CONNECTION_TABLE_I2C_TX
#    define PROJECT_PART_ENABLE_CONNECTION_TABLE_I2C_TX 1
#endif

/// 启用 Step 动作里的红外行程开关切换逻辑；关闭时使用原本基于位置阈值的判定。
#ifndef PROJECT_PART_ENABLE_STEP_INFRARED_SWITCH_LOGIC
#    define PROJECT_PART_ENABLE_STEP_INFRARED_SWITCH_LOGIC 1
#endif

/// 启用腹部吸盘组件，包括气泵 GPIO（当前不连气压计）。
#ifndef PROJECT_PART_ENABLE_ABDOMEN_SUCTION
#    define PROJECT_PART_ENABLE_ABDOMEN_SUCTION 1
#endif

namespace ProjectParts
{

/// 一级开关：四轮底盘。
inline constexpr bool EnableWheelChassis = PROJECT_PART_ENABLE_WHEEL_CHASSIS != 0;
/// 一级开关：升降机构。
inline constexpr bool EnableLift = PROJECT_PART_ENABLE_LIFT != 0;
/// 一级开关：grip 机构。
inline constexpr bool EnableGrip = PROJECT_PART_ENABLE_GRIP != 0;
/// 一级开关：grip 上的吸盘组件。
inline constexpr bool EnableGripSuction = PROJECT_PART_ENABLE_GRIP_SUCTION != 0;
/// 一级开关：grip suction 上的气压计。
inline constexpr bool EnableGripSuctionPressureSensor =
        EnableGripSuction && (PROJECT_PART_ENABLE_GRIP_SUCTION_PRESSURE_SENSOR != 0);
/// 一级开关：陀螺仪。
inline constexpr bool EnableGyro = PROJECT_PART_ENABLE_GYRO != 0;
/// 一级开关：上位机定位包。
inline constexpr bool EnablePcLocalization = PROJECT_PART_ENABLE_PC_LOCALIZATION != 0;
/// 一级开关：上位机控制命令。
inline constexpr bool EnablePcControl = PROJECT_PART_ENABLE_PC_CONTROL != 0;
/// 一级开关：上位机串口辨识初始化。
inline constexpr bool EnableUpperHostIdentifyInit = PROJECT_PART_ENABLE_UPPER_HOST_IDENTIFY_INIT !=
                                                    0;
/// 一级开关：connection table I2C 周期发送。
inline constexpr bool EnableConnectionTableI2CTx = PROJECT_PART_ENABLE_CONNECTION_TABLE_I2C_TX != 0;
/// 一级开关：Step 动作里的红外行程开关切换逻辑。
inline constexpr bool EnableStepInfraredSwitchLogic =
        PROJECT_PART_ENABLE_STEP_INFRARED_SWITCH_LOGIC != 0;
/// 一级开关：腹部吸盘组件。
inline constexpr bool EnableAbdomenSuction = PROJECT_PART_ENABLE_ABDOMEN_SUCTION != 0;

/**
 * 是否需要构造当前工程的底盘运动对象。
 *
 * 这里使用 `||` 的原因是当前 `IndLiftMecanum4` 被当作“底盘轮组 + 升降机构”的
 * 统一承载对象：
 * - 仅底盘调试时，需要它来驱动四轮；
 * - 仅升降调试时，也需要它来承载 `LiftSide` 更新逻辑；
 * - 两者都关时，整个底盘运动对象不创建。
 */
inline constexpr bool EnableChassisMotion = EnableWheelChassis || EnableLift;

/// 只要上位机任一通道打开，就需要启动上位机串口协议任务。
inline constexpr bool EnableUpperHostProtocol = EnablePcLocalization || EnablePcControl;

/// 是否需要执行“持续发送 0xAA，直到收到任意合法上位机帧”的串口辨识初始化流程。
inline constexpr bool NeedUpperHostIdentifyInit = EnableUpperHostProtocol &&
                                                  EnableUpperHostIdentifyInit;

/**
 * 只要启用了四轮底盘，就认为“需要定位层”。
 *
 * 原因是底盘控制器 `Master` 强依赖 Loc 反馈；即便只是单独调底盘，也需要一个
 * 最简单的定位后端来提供位姿 / 速度反馈接口。
 */
inline constexpr bool EnableChassisLocalization = EnableWheelChassis;

/// 纯编码器定位模式：有底盘，但没有陀螺仪。
inline constexpr bool EnableJustEncoderLocalization = EnableChassisLocalization && !EnableGyro;

/// EKF 定位模式：有底盘，且有陀螺仪。
inline constexpr bool EnableEkfLocalization = EnableChassisLocalization && EnableGyro;

/**
 * 是否必须等待上位机初始位姿后，才允许系统认为“初始化完成”。
 *
 * 仅在 `PC_LOCALIZATION` 打开时需要等待：
 * - 关闭时：说明使用本地下位机定位，不需要外部初始位姿；
 * - 打开时：需要把满足接入条件的上位机位姿作为 EKF 初始参考。
 */
inline constexpr bool NeedUpperHostInitPosture = EnablePcLocalization;

/**
 * 台阶动作链是否具备本地执行条件。
 *
 * 这里不包含“上位机命令入口”本身，供本地测试 / 直接调用复用。
 */
inline constexpr bool EnableStepWorkflow = EnableWheelChassis && EnableLift;

/**
 * 取矛头动作链是否具备本地执行条件。
 *
 * 这里同样不包含“上位机命令入口”本身，供本地测试 / 直接调用复用。
 */
inline constexpr bool EnableSpearGrabWorkflow = EnableGrip && EnableWheelChassis && EnableLift;

/**
 * 台阶动作组是否可用。
 *
 * `StepUp200/400` 和 `StepDown200/400` 同时依赖：
 * - 上位机控制命令入口
 * - 底盘平面运动
 * - 升降机构
 *
 * 三者缺一都无法形成完整动作链，因此统一派生成一个能力开关。
 */
inline constexpr bool EnableStepAction = EnablePcControl && EnableStepWorkflow;

/**
 * 放置卷轴动作组是否可用。
 *
 * `PutKFS` 是独立的底盘 + 升降放置动作，只依赖：
 * - 上位机控制命令入口
 * - 底盘平面运动
 * - 升降机构
 */
inline constexpr bool EnablePutKfsAction = EnablePcControl && EnableStepWorkflow;

/**
 * 卷轴暂存 / 释放动作组是否可用。
 *
 * `StoreKFS/ReleaseKFS` 只依赖：
 * - 上位机控制命令入口
 * - grip 机构
 * - grip 上的吸盘
 * - 吸盘上的气压计判定能力
 */
inline constexpr bool EnableKfsAction = EnablePcControl && EnableGrip && EnableGripSuction &&
                                        EnableGripSuctionPressureSensor;

/**
 * 取矛头动作组是否可用。
 *
 * `TakeSpear` 同时依赖：
 * - 上位机控制命令入口
 * - grip 机构
 * - 底盘平面运动
 * - 升降机构
 */
inline constexpr bool EnableSpearGrabAction = EnablePcControl && EnableSpearGrabWorkflow;

/**
 * 编译期配置约束：
 * 上位机定位包不是独立能力，它本质上是“对 EKF 的外部观测输入”。
 * 因此没有底盘或没有陀螺仪时，不允许单独打开。
 */
static_assert(!EnablePcLocalization || EnableEkfLocalization,
              "PROJECT_PART_ENABLE_PC_LOCALIZATION requires wheel chassis and gyro enabled.");
static_assert(!EnableGripSuction || EnableGrip,
              "PROJECT_PART_ENABLE_GRIP_SUCTION requires PROJECT_PART_ENABLE_GRIP enabled.");
static_assert(!EnableGripSuctionPressureSensor || EnableGripSuction,
              "PROJECT_PART_ENABLE_GRIP_SUCTION_PRESSURE_SENSOR requires "
              "PROJECT_PART_ENABLE_GRIP_SUCTION enabled.");

} // namespace ProjectParts
