# 上位机反馈数据表

本文档面向上位机开发，描述当前串口上行反馈帧的结构、缩放规则以及 `ActionState` / `Connection::table` 的解码方法。

当前实现中，反馈帧由协议层统一构造。主上位机链路在串口辨识阶段完成前仍只发送原始 `0xAA`，辅控制链路则不参与该辨识门控。

## 1. 通用帧格式

下位机当前使用固定长度反馈帧：

| 偏移 | 长度 | 类型 | 含义 |
| --- | --- | --- | --- |
| 0 | 1 | `uint8` | 帧头 `0xAA` |
| 1 | 1 | `uint8` | 帧头 `0xBB` |
| 2 | 4 | `uint32` | 下位机当前时间戳 `timestamp` |
| 6 | 2 | `int16` | `x * 2000` |
| 8 | 2 | `int16` | `y * 2000` |
| 10 | 2 | `int16` | `yaw * 100` |
| 12 | 2 | `int16` | `frontHeight * 2000` |
| 14 | 2 | `int16` | `rearHeight * 2000` |
| 16 | 2 | `uint16` | `ActionState::table` |
| 18 | 2 | `uint16` | `Connection::table` |
| 20 | 2 | `uint16` | `CRC16` |

- 总帧长固定为 `22` 字节。
- 所有多字节字段都按大端发送，即高字节在前。
- `CRC16` 使用 `CRC16-Modbus` 参数：
  `poly=0x8005, init=0xFFFF, refin=true, refout=true, xorout=0x0000`。
- `CRC16` 的计算范围是从 `timestamp` 开始，到 `connection_state` 结束，不包含帧头和 `CRC16` 自身。

## 2. 数值缩放规则

| 字段 | 解码方式 |
| --- | --- |
| `x / y` | `value = int16 / 2000.0`，单位 m |
| `yaw` | `value = int16 / 100.0`，单位 deg |
| `frontHeight / rearHeight` | `value = int16 / 2000.0`，单位 m |

补充：

- `frontHeight / rearHeight` 反馈的是底盘离地高度，不是 lift 内部原始行程。
- 当升降机构未启用或未就绪时，这两个高度会回退到接地默认高度。

## 3. `ActionState::table`

`ActionState::table` 是一个 16 位打包字段，当前布局如下：

| 位段 | 掩码 | 名称 | 说明 |
| --- | --- | --- | --- |
| `bit0..1` | `0x0003` | `StepStatus` | 台阶 / PutKFS 动作状态 |
| `bit2..3` | `0x000C` | `ChassisMode` | 底盘控制模式 |
| `bit4` | `0x0010` | `ChassisCurveFinished` | 底盘位置轨迹是否完成：曲线时间结束且跟踪误差在 Master 跟踪阈值内 |
| `bit5..6` | `0x0060` | `LiftStatus` | 升降机构状态 |
| `bit7..9` | `0x0380` | `GripStatus` | Grip / 动作组状态 |
| `bit10..11` | `0x0C00` | `TrajectoryOfflineState` | 离线轨迹执行状态 |
| `bit12..15` | `0xF000` | `InfraredSwitchState` | 4 个红外 switch 触发状态，按 `Device::Switch::infrared_switch[0..3]` 顺序打包 |

建议上位机按下面方式解码：

```text
step_status              = (table >> 0) & 0x3
chassis_mode             = (table >> 2) & 0x3
chassis_curve_finished   = (table >> 4) & 0x1
lift_status              = (table >> 5) & 0x3
grip_status              = (table >> 7) & 0x7
trajectory_offline_state = (table >> 10) & 0x3
infrared_switch_state    = (table >> 12) & 0xF
infrared_switch_0        = (infrared_switch_state >> 0) & 0x1
infrared_switch_1        = (infrared_switch_state >> 1) & 0x1
infrared_switch_2        = (infrared_switch_state >> 2) & 0x1
infrared_switch_3        = (infrared_switch_state >> 3) & 0x1
```

补充：

- `ActionState::table` 由下位机一个独立的低优先级 `50 Hz` 任务刷新；串口反馈帧可能在相邻多个发送周期里重复同一份 `ActionState`。
- 除 `LidarPosture` 定位流外，下位机每处理一条 CRC 正确并成功入队的上位机指令时，都会额外排入一帧即时反馈；该帧在当前真实状态基础上把命令归属的子字段短暂置为运行态。
- 即时反馈帧优先于普通周期反馈发送；如果 UART DMA 正忙，该帧会进入协议对象的优先反馈 FIFO，并在后续可发送时机按顺序发出。
- 即时运行态只表示“命令已被协议层消费并进入处理流程”，不代表动作一定成功启动；busy、参数非法或功能未启用等结果仍以后续周期反馈和诊断为准。

### 3.1 `StepStatus`

| 值 | 枚举 | 含义 |
| --- | --- | --- |
| `0` | `Idle` | 无台阶动作 |
| `1` | `Done` | 台阶动作完成 |
| `2` | `Running` | 台阶动作执行中 |
| `3` | `WaitingTake` | 旧上台阶暂停流程保留值，当前固件不会主动产生 |

补充：

- `StepStatus` 反馈共用底盘 / 升降动作链状态，包括台阶动作和独立 `PutKFS` 动作；台阶动作不区分当前动作来自 R1 命令 `0x35/0x36` 还是姿态式 `0x50..0x5F` 命令。
- 原距离式台阶命令 `0x30..0x34` 已废弃，当前固件不会从这些命令启动 Step 动作。
- `WaitingTake` 仅为兼容旧反馈布局保留；当前 Step 状态机没有等待取件流程。

### 3.2 `ChassisMode`

| 值 | 枚举 | 含义 |
| --- | --- | --- |
| `0` | `Stop` | 静止 / 停止状态 |
| `1` | `Velocity` | Master 速度控制模式 |
| `2` | `Position` | Master 位置控制模式 |
| `3` | `Slave` | 预留给从机控制模式 |

### 3.3 `ChassisCurveFinished`

| 值 | 含义 |
| --- | --- |
| `0` | 当前底盘位置轨迹尚未完成 |
| `1` | 当前底盘位置轨迹已完成，或当前并不在位置轨迹模式 |

### 3.4 `LiftStatus`

| 值 | 枚举 | 含义 |
| --- | --- | --- |
| `0` | `Calibrating` | 升降仍在初始化 / 未 ready |
| `1` | `Running` | 正在执行升降动作 |
| `2` | `Ready` | 升降机构已就位 |
| `3` | `NotEnabled` | 当前工程未启用升降机构 |

### 3.5 `GripStatus`

| 值 | 枚举 | 含义 |
| --- | --- | --- |
| `0` | `Calibrating` | Grip 仍在初始化 / 未校准完成 |
| `1` | `TakingSpear` | 取矛头动作执行中 |
| `2` | `KfsStore` | 卷轴临时存放动作执行中 |
| `3` | `KfsRelease` | 卷轴释放动作执行中 |
| `5` | `Done` | 动作执行完成 / 空闲 |
| `6` | `Running` | 直接姿态控制运行中（SetGripPose / SetGripPresetPose 等） |

补充：

- `GripStatus::Done` 为缺省空闲状态，无动作时保持此值。
- `KfsStore / KfsRelease` 的区分来自 KFS 动作内部记录的 `workflowPhase`。

### 3.6 `TrajectoryOfflineState`

离线轨迹跟随状态，由下位机 `OfflineTrajectoryFollower` 的内部状态映射。

| 值 | 枚举 | 含义 |
| --- | --- | --- |
| `0` | `Idle` | 无离线轨迹运行（未启动或已清理） |
| `1` | `Running` | 离线轨迹正在执行中 |
| `2` | `Finished` | 离线轨迹已完成（到达终点） |
| `3` | `Interrupted` | 离线轨迹被中断（提前停止） |

补充：

- 离线轨迹通过 `0x18 StartOfflineTrajectory` 命令启动，状态会从 `Idle` → `Running`。
- 正常完成时状态变为 `Finished`，被其他命令中断时变为 `Interrupted`。
- 轨迹清理后回到 `Idle`。
- 该字段与 `ChassisMode` 独立：离线轨迹运行时 `ChassisMode` 可能仍显示先前 Master 模式，上位机应综合两个字段判断系统状态。

### 3.7 `InfraredSwitchState`

4 个红外 GPIO switch 的触发状态。该字段直接读取
`Device::Switch::infrared_switch[0..3]`，不经过 Step 动作方向重排。

| 位 | 对应输入 | 含义 |
| --- | --- | --- |
| `bit0` | `Device::Switch::infrared_switch[0]` | `1` 表示该 switch 当前触发 |
| `bit1` | `Device::Switch::infrared_switch[1]` | `1` 表示该 switch 当前触发 |
| `bit2` | `Device::Switch::infrared_switch[2]` | `1` 表示该 switch 当前触发 |
| `bit3` | `Device::Switch::infrared_switch[3]` | `1` 表示该 switch 当前触发 |

## 4. `Connection::table`

`Connection::table` 是一个 16 位连接位图，`bit=1` 表示对应对象在线。

| Bit | 掩码 | 名称 | 说明 |
| --- | --- | --- | --- |
| `0` | `0x0001` | `wheel[0]` | 前轮驱动，CAN1 `id1=1` |
| `1` | `0x0002` | `wheel[1]` | 前轮驱动，CAN1 `id1=2` |
| `2` | `0x0004` | `wheel[2]` | 后轮驱动，CAN2 `id1=3` |
| `3` | `0x0008` | `wheel[3]` | 后轮驱动，CAN2 `id1=4` |
| `4` | `0x0010` | `lift[0]` | 前侧抬升 0，CAN1 `id1=3` |
| `5` | `0x0020` | `lift[1]` | 前侧抬升 1，CAN1 `id1=4` |
| `6` | `0x0040` | `lift[2]` | 后侧抬升 0，CAN2 `id1=1` |
| `7` | `0x0080` | `lift[3]` | 后侧抬升 1，CAN2 `id1=2` |
| `8` | `0x0100` | `grip_arm` | Grip 大臂电机 |
| `9` | `0x0200` | `grip_turn` | Grip 转向电机 |
| `10` | `0x0400` | `gyro_yaw` | 航向陀螺仪 |
| `11` | `0x0800` | `GripSuctionPressure` | Grip 吸盘气压计在线位（仅 `PROJECT_PART_ENABLE_GRIP_SUCTION_PRESSURE_SENSOR=1` 时参与本地 required mask；当前实现固定反馈 `0`） |
| `12` | `0x1000` | `AbdomenSuctionPressure` | 腹部吸盘气压计在线（预留，当前未实现） |
| `13` | `0x2000` | Reserved | 预留 |
| `14` | `0x4000` | `upper_host_localization` | 上位机定位流在线 |
| `15` | `0x8000` | `upper_host` | 上位机串口链路在线 |

补充：

- `bit14` 表示“定位流在线”，不是单纯“UART 收到过数据”。
- 当前实现中，只有收到来自主上位机链路且当前对时已稳定的合法 `LidarPosture` 帧后才会喂定位流 watchdog；watchdog 超时后 `bit14` 会自动清零。
- 当前定位流 watchdog 超时时间为收到最后一帧合法 `LidarPosture` 后 `400` 个 watchdog tick。
- `bit11 GripSuctionPressure` 当前只是保留的连接位：即使编译打开 grip suction pressure sensor，`Connection::updateTable()` 也仍固定写入离线，尚未接入真实气压计在线检测。
- `bit15` 表示上位机串口链路本身在线。

## 5. 当前反馈字段与上位机建议

- 上位机通常应同时解析 `ActionState::table` 与 `Connection::table`，不要只依赖其中一项判断系统是否 ready。
- 若 `GripStatus=Done` 但相关连接位已掉线，应优先按故障处理，而不是按动作成功处理。
- 若使用上位机定位，应同时监视 `bit14` 与 `bit15`：
  `bit15=1` 但 `bit14=0` 表示串口链路还在，但定位流已经超时。
