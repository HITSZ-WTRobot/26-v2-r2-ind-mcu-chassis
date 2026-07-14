# Repository Guidelines

## Project Structure & Module Organization

Firmware integration lives at the repository root. `UserCode/` is the only project-specific application layer; the current project is split into:

- `UserCode/app.cpp` — RTOS init flow and timer-driven update scheduling.
- `UserCode/device.*` — physical device creation and bus registration.
- `UserCode/i2c.*` — shared `I2CBusDMA` / `I2CUpdateManager` ownership and app-level periodic I2C device registration.
- `UserCode/suction/` — reusable suction-cup component and module-local config: `Config.hpp` centralizes shared pressure-sensor parameters plus the shared object-detection Schmitt thresholds; `SuctionCup.*` implements the reusable cup behavior.
- `UserCode/connection.*` — unified connection bitmap refresh and startup connection wait logic.
- `UserCode/project_parts.hpp` — the single source of truth for compile-time feature toggles and derived capabilities.
- `UserCode/chassis/` — the combined wheel-chassis + lift motion object, localization/controller setup, and step action state machine under `UserCode/chassis/actions/`.
- `UserCode/grip/` — the grip mechanism entry point, trajectory control, arm fixed-zero config, turn homing config, and the `SpearGrab` grip action module under `UserCode/grip/actions/` for taking spearheads.
- `UserCode/protocol/` — upper-host protocol modules: `PCProtocol.*` owns UART RX
  synchronization, CRC validation, frame buffering, and DMA TX state; `PCCommandHandler.*`
  owns buffered CMD consumption and dispatch; `PCFeedback.*` owns feedback-frame building and
  periodic feedback transmission.
- `UserCode/system.hpp` and `UserCode/sync/` — initialization handoff and clock alignment helpers.
- `UserCode/tests/` — optional bench/debug test entry points; `tests.hpp` centralizes per-file enable macros, and each `*.cpp` under this directory owns one test item. `auto_mapping.cpp` is the scripted low-speed automatic-mapping test flow.
- `UserCode/arena.cpp` — the global static-allocation arena backing `new` / `delete`.

`UserCode/grip.hpp` and `UserCode/protocol.hpp` are only umbrella includes; real implementation lives in their subdirectories. `Modules/` holds reusable libraries such as `BasicComponents`, `ChassisController`, `MotorDrivers`, `Sensors`, `TrajectoryControl`, and `VelocityProfile`; each module owns its own `CMakeLists.txt`, and module-local `AGENTS.md` files override this guide when present. `Core/`, `Drivers/`, and `Middlewares/` are STM32CubeMX-generated support code. Generated package indexes live in `index.md` and `cpkg_index.json`.

## STM32 + CubeMX Project Conventions

All STM32 + CubeMX projects in this workspace follow these conventions. Application code lives only under `UserCode/`. Referenced driver libraries live under `Modules/*`; each `Modules/${Name}` directory corresponds to the upstream GitHub repository name pulled in as a submodule. Large driver repositories may contain smaller drivers, identified by the presence of a `cpkg.toml` file in that subdirectory. Main projects consume driver libraries by first adding the repository with `add_subdirectory`, which makes all drivers in that repository available, then linking only the required driver targets by driver name; driver names match the names declared in each `cpkg.toml`. The generated driver index is `/home/syhanjin/workspace/robocon2026/references/Packages/cpkg_index.json`, produced from the available `cpkg.toml` files. Do not inspect `Core/`, `Drivers/`, or `Middlewares/` unless explicitly requested; they are unmodified STM32CubeMX-generated default code.

This repository also has several project-specific conventions derived from `UserCode/`:

- Treat `UserCode/project_parts.hpp` as the only place to enable or disable major subsystems. Prefer using derived `ProjectParts::EnableXxx` / `NeedXxx` constants in code; do not re-combine the raw `PROJECT_PART_ENABLE_*` macros elsewhere.
- `ProjectParts::NeedUpperHostIdentifyInit` gates a dedicated upper-host UART identification stage: the firmware keeps transmitting raw `0xAA` bytes and does not switch to the normal upper-host feedback stream until any CRC-valid upper-host frame is received. This requirement belongs to the final `System::Init::inited()` gate, not to the pre-calibration local connection wait.
- `Chassis::motion` is intentionally a single `IndLiftMecanum4` object that owns both the mecanum wheelset and the dual lift sides. As long as either wheel chassis or lift is enabled, keep that unified motion-object assumption intact.
- Each `Lift::LiftSide` is now a synchronized dual-motor side built from `trajectory::HomingMotorTrajectory<2>` and two `MotorVelController`s. Keep the “front pair + rear pair” grouping intact unless the hardware contract changes again.
- `Chassis::loc` and `Chassis::ctrl` exist only when wheel chassis support is enabled. Localization mode is selected at compile time: no gyro uses `JustEncoder`, gyro uses `LocEKF`, and upper-host localization delays EKF creation until the first posture packet that satisfies the current intake conditions arrives.
- `ProjectParts::EnableStepInfraredSwitchLogic` controls whether Step uses the red-infrared GPIO switch inputs for leg retract/deploy state transitions. When it is disabled, Step must use the original `currentRelativeX()` position-threshold logic instead; the switch feedback bits remain reported to the upper host either way.
- Suction support currently consists only of the abdomen suction cup. `ProjectParts::EnableAbdomenSuction` controls whether that pump hardware exists; the former grip suction device and pressure-sensor capability have been removed.
- `Grip::grip`, `Protocol::pc_rx`, `Chassis::motion`, `Chassis::loc`, and `Chassis::ctrl` are namespace-level singleton-style pointers. `Grip` itself only owns the arm and claw. High-level grip action flow is exposed through `Grip::Action::SpearGrab::inst()`; follow that ownership model instead of introducing additional dynamic-lifetime managers.
- Grip arm is a DM motor on `CAN2`, not a DJI motor. Arm is a DM4310 at DM `id0 = 0x09` in internal velocity mode and uses the configured fixed software zero. The previous grip turn motor has been removed because the mechanism is fixed at 0 deg; `Grip::startCalibration()` only drives the arm to standby.
- `Grip` currently has one high-level action group: `SpearGrab` for spearhead pickup. The former KFS Store / Release grip action has been removed; protocol command IDs `0x42/0x43` are reserved and must not be reintroduced without updating command handling, feedback docs, and the upper-host agreement together.
- `Suction::SuctionCup` is a reusable component, not a grip-only type. It stores an externally owned pressure-sensor pointer that may be null; sensor construction and `AppI2C::manager2().registerDevice(...)` must happen before that pointer is passed into the cup. Its public runtime interface should stay limited to suction on, suction off, and “has object”; pressure-sensor access remains an internal implementation detail. When a fresh pressure sample exists, `hasObject()` should apply the configured Schmitt trigger directly on the current pressure so object slip can be observed as soon as the pressure crosses the release threshold; without a sensor or without a fresh sample, it should return false instead of falling back to timing heuristics. Keep only generic suction behavior and shared suction defaults inside `UserCode/suction/`; owner-specific wiring such as pump GPIO, I2C registration phase, and stale-time policy should live with the owning subsystem config.
- `Protocol::ActionState::table` is a packed 16-bit feedback field. It currently encodes Step / PutKFS status, chassis mode + trajectory-finished flag, lift status, grip/action status, a two-bit offline-trajectory state in bit10..11, and four red-infrared GPIO switch bits in bit12..15. The current chassis-mode subfield uses `Stop / Velocity / Position / Slave`, the current grip subfield uses `Calibrating / TakingSpear / Reserved2 / Reserved3 / Done / Running`, and the switch bits map directly to `Device::Switch::infrared_switch[0..3]` without Step direction remapping; if you change any subfield semantics, update `UserCode/protocol/ActionState.hpp`, the feedback protocol comment, and the upper-host agreement together.
- `UserCode/arena.cpp` overrides global `new` / `delete` with a one-way static arena. Avoid designs that assume `delete` frees memory or that repeatedly allocate and release heap objects at runtime.

## Runtime Flow

The real-time update flow is timer-driven and split by frequency:

- `TIM_Callback_1kHz_1()` in `UserCode/app.cpp` handles the first half-cycle: chassis 1 kHz control plus optional grip 1 kHz / 500 Hz control updates.
- `TIM_Callback_1kHz_2()` handles the second half-cycle, offset by half a timer period: the concentrated DJI CAN current sends for all active groups, followed by connection refresh and watchdog feeding.
- Grip uses a local 500 Hz prescaler inside `TIM_Callback_1kHz_1()` for error updates.
- `Protocol::ActionState::table` is refreshed by its own low-priority 100 Hz task in `UserCode/protocol/ActionState.*`, not from the timer ISR path.
- `TIM_Callback_100Hz()` runs the slower profile updates for chassis and grip.
- `KEY1` requests a runtime global soft reset through a dedicated task; the EXTI callback only posts a thread flag. The reset does not rerun startup self-check/calibration: it resets offline trajectory/action state machines to idle, re-enables EKF gyro/lidar intake if present, holds the wheel chassis, sends lift to `Position::Normal` with 2.0 m/s^2 acceleration, and sends Grip to Standby.

The startup sequence in `Init()` is also part of the project contract:

- Initialize in order: `Device::init()`, `Chassis::init()`, `Protocol::init()`, optional
  `Grip::init()`, then `Connection::init()`.
- Register all shared-I2C periodic devices before calling `AppI2C::start_bus2_manager()`. Do not start the shared I2C manager from an individual device module if other devices may still need to register on the same bus.
- `Connection::waitAll()` is only for lower-controller local hardware links needed before enable/calibration. Do not let any upper-host protocol state participate in this wait.
- Upper-host identification and upper-host first-posture requirements belong to the later `System::Init::inited()` gate, so they must not block lower-controller enable or calibration work.
- Enable and calibrate motion and grip separately, then wait until all enabled subsystems are ready.
- Call `Chassis::initStandaloneLocCtrl()` only for local-initialization modes; when upper-host localization is enabled, the first posture frame that satisfies the current intake conditions triggers `System::Init::initPostureReceive()` instead.
- Only enable the chassis controller after initialization is complete, and only enable grip after it is calibrated.

When adding a new subsystem, update its init, periodic update hooks, readiness gate, and enable/calibration path together so the startup contract remains coherent.

## Device & Protocol Mapping

The current hardware/software mapping in `UserCode/` is:

- `UART1` (`huart1`) is the auxiliary controller host link; `UART2` (`huart2`) is the yaw gyro (`HWT101CT`); `UART3` (`huart3`) is the main upper-host link.
- `Device::Switch::infrared_switch[0..3]` are the four red-infrared GPIO switch inputs, initialized in `UserCode/device.hpp`; their array order is the upper-host feedback order.
- `KEY0` (`PE13`) and `KEY1` (`PE14`) are active-low double-edge EXTI inputs on `EXTI15_10_IRQn`. `KEY0` temporarily forces the Grip claw open while held, restoring the captured claw state on release. `KEY1` triggers the runtime global soft reset after system initialization is complete.
- Wheel motors are DJI motors: front wheel pair on `hcan1` with `id1 = 1, 2`, rear wheel pair on `hcan2` with `id1 = 3, 4`.
- Lift motors are also DJI motors, tracked as `Device::Motor::lift[4]`: front lift pair on `hcan1` with `id1 = 3, 4`, rear lift pair on `hcan2` with `id1 = 1, 2`.
- Grip uses one DM motor on `hcan2`: arm is DM4310 in internal velocity mode with `id0 = 0x09` and fixed zero from `Grip::Config::Motor`.
- Abdomen suction currently uses `RELAY2` as the pump GPIO, and the grip claw uses `RELAY3`. The former grip suction on `RELAY2` and abdomen suction on `RELAY0` mapping has been replaced by a single abdomen suction device on `RELAY2`.

`Connection::table` and `Connection::Bit` in `UserCode/connection.hpp` define the canonical connection bitmap. The upper-host localization stream uses bit14 and is considered online only while its dedicated watchdog remains fed, currently for 400 watchdog ticks after each valid `LidarPosture` frame; the upper-host UART link itself uses bit15 directly. The four lift motors occupy four independent connection bits, bit11 is reserved for the removed grip suction pressure sensor, and bit12 is reserved for a future abdomen suction pressure sensor. If you add, remove, or repurpose a device/protocol link, update the enum, required mask, table refresh logic, and connection wait path together.

Upper-host protocol behavior is likewise feature-gated:

- Create `Protocol::PCProtocol` only when `ProjectParts::EnableUpperHostProtocol` is true.
- During the optional UART identification stage, `PCProtocol` must send only raw `0xAA` bytes on TX; once any valid frame is received, it resumes the normal feedback-frame transmitter.
- Except for the high-frequency `LidarPosture` localization stream, every CRC-valid queued upper-host command must enqueue one immediate feedback frame after command handling has run; refresh `ActionState::table` once immediately before queuing it, then briefly set the command-owned `ActionState` subfield to running in that priority frame. These priority frames must not be dropped just because UART TX DMA is busy; keep the priority feedback FIFO ahead of normal periodic feedback.
- Even when upper-host connection bits are present in `Connection::table`, they are observability bits only and must not be folded back into the pre-calibration local readiness gate.
- Treat the first `LidarPosture` frame that satisfies the current intake conditions as the delayed initialization trigger when upper-host localization is enabled.
- Keep step-action commands gated by `ProjectParts::EnableStepAction`, which currently means PC control + wheel chassis + lift all enabled.
- When upper-host command IDs, payload layouts, or feedback layouts change, update `docs/upper_host_command_table.md` and `docs/upper_host_feedback_table.md` in the same change.
- R1 step commands: `0x35 StepUpR1` carries `StepTargetPos(x,y,yaw)` plus
  direction and derives its end pose / final lift height from local R1 config.
  `0x36 StepUpR1Direct` carries `direction,type` plus reserved fields:
  `type=0` keeps the existing up-R1 split (`direction=0` calls
  `Step::upR1_direct(Forward)`, `direction=1` starts independent
  `Action::UpR1Switch` without direction remapping), while `type=1` starts
  independent `Action::DownR1Switch`. DownR1Switch mirrors Backward from the
  Forward sequence: Forward uses switch order `[0,1,2,3]`, Backward uses
  `[3,2,1,0]`, and all switch events use `!isTriggered()`. It first lowers the
  lift to `Position::StepTransitionDown`, probes slowly, then after the first
  switch sends body target `{0.30 - AbsWheelInnerEdgeX, 0, 0}` while waiting for
  the second switch. If that target finishes before the second switch, it adds a
  `0.20m` body-forward move; if that supplemental move also finishes before the
  switch, it continues forward with `DownR1Velocity` until the switch triggers.
  The second switch holds and deploys the front leg, then sends
  `{AbsWheelInnerEdgeX + AbsAuxOuterWheelX - AuxWheelRadius, 0, 0}`; if that
  target finishes before the fourth switch, it also continues forward with
  `DownR1Velocity`. The fourth switch holds and deploys the rear leg, then sends
  `{0.70, 0, 0}`.
  After the final move has advanced more than `0.15m`, both lifts restore to
  `Position::Normal`. The old distance-style `0x30..0x34` Step commands are
  deprecated and are not dispatched by the current command handler.
- `0x19 PutKFS` carries four packed parameters `x,y,z,yaw` plus two reserved
  `uint16` fields and starts the independent `Action::PutKFS` chassis/lift
  placement action. `x/y/z` use `*2000`, `yaw` uses `*100`; `z` is the target
  chassis height. This action is independent from Grip and suction logic; legacy
  `StoreKFS` / `ReleaseKFS` command IDs are reserved and unsupported.
- Pose-based Step action commands occupy `0x50..0x5F`, encoded as
  `0x50 | type<<3 | dir<<2 | height<<1 | finalHeight`, where `type` selects
  up/down, `dir` selects Forward/Backward, `height` selects Step200/Step400, and
  `finalHeight` selects the final lift target height for both up and down actions
  (`0=Low lift target 0.015m`, `1=High lift target 0.205m`). The payload is
  `StepTargetPos(x,y,yaw) + EndPos(x,y,yaw)`. `StepTargetPos` is a world-frame pose
  on the selected step edge; Step internals use relative poses `R{x,y,yaw}` where
  Forward has relative yaw 0 and Backward has relative yaw 180.
- Offline trajectory: `0x18 StartOfflineTrajectory` carries `traj_id(1..8)`,
  `mirror(0=normal/1=mirror across X-axis)`, plus reserved fields. It requires
  the current pose to be within 5cm(x), 5cm(y), 5deg(yaw) of the trajectory
  start point. The trajectory points are compile-time static arrays generated at
  500Hz by `planning/` for curves 1..3, `planning4/` for curves 4/5,
  `planning6/` for curves 6/7, and `planning8/` for curve 8, then resampled to
  100Hz at build time; the follower
  switches the chassis into Slave control mode until stopped.
  Current trajectory data (defined in `UserCode/chassis/trajectory/dists/`; current
  speed ratios are `1..3=0.60`, `4..5=0.30`, `6..8=0.70`):

  | `traj_id` | Start (x, y, yaw deg, hm) | End (x, y, yaw deg, hm) | Duration |
  |-----------|---------------------------|-------------------------|----------|
  | 1 | (8.55, 1.80, 0, 0.412) | (10.75, 2.00, -90, 0.440) | ~7.90s |
  | 2 | (8.55, 3.00, 0, 0.412) | (10.75, 2.00, -90, 0.440) | ~7.27s |
  | 3 | (8.55, 4.20, 0, 0.412) | (10.75, 2.00, -90, 0.440) | ~6.34s |
  | 4 | (7.90, 5.40, 0, 0.215) | (11.05, 3.227, 0, 0.215) | ~13.23s |
  | 5 | (7.90, 5.40, 0, 0.215) | (10.75, 2.00, -90, 0.440) | ~14.57s |
  | 6 | (11.45, 5.36, 0, 0.215) | (11.00, 2.975, 0, 0.215) | ~2.25s |
  | 7 | (11.45, 5.36, 0, 0.215) | (11.00, 2.275, 0, 0.215) | ~2.50s |
  | 8 | (11.50, 5.60, -90, 0.215) | (10.75, 2.00, -90, 0.440) | ~2.83s |

  When trajectory points are regenerated, the protocol/docs files must be
  updated together.
- Grip action commands occupy `0x40..0x46`: `0x40 TakeSpear` carries target/end posture as 6 packed `int16` values, `0x41 TakeSpearRetry` uses the same payload layout but ignores the first three target fields and only uses `endPos`, `0x42/0x43` are reserved legacy KFS Store / Release command IDs, `0x44` is the reserved legacy grip suction command ID, `0x45` controls abdomen suction, and `0x46` directly controls the grip claw.
- `TakeSpear` uses `Grip::Config::SpearGrab::SafeDistance` as a fixed retreat distance and is gated by `ProjectParts::EnableSpearGrabAction`.

## Build, Test, and Development Commands

- `cmake --preset Debug` — configure a Ninja debug build with the `arm-none-eabi` toolchain.
- `cmake --build --preset Debug` — build the STM32F407 firmware ELF.
- `cmake --preset Release && cmake --build --preset Release` — build the optimized release variant.
- `stm32tool generate` — regenerate STM32CubeMX-generated code from the project `.ioc` configuration.
- `./update_modules.sh` — switch each module repo to `main` and pull updates; use only when intentionally syncing vendored modules.

## Coding Style & Naming Conventions

Follow the root `.clang-format`: 4-space indentation, Allman braces, no tabs, and a 100-column limit. Keep C at C11 and C++ at C++17. Match local naming patterns instead of forcing one style everywhere: types use `PascalCase`, functions and variables use `snake_case`, low-level module files are usually lowercase (`motor_vel_controller.cpp`), and higher-level chassis files in `UserCode/chassis/` may use `PascalCase` (`IndLiftMecanum4.cpp`).

Preserve the local control-flow style when editing `UserCode/`:

- Prefer `if constexpr` feature gating around subsystem-specific logic instead of runtime branching when the decision is compile-time.
- Keep namespace-scoped inline globals and pointers consistent with existing code instead of hiding them behind new wrappers unless a refactor is explicitly requested.
- Do not add helper functions that only forward a single call to an already semantically clear API, such as wrapping one member-function call with no additional policy or translation; call the original API directly.
- Treat the state-machine enum names in `UserCode/chassis/actions/Step.*` as semantic documentation; do not rename or anglicize them casually.
- Keep configuration constants in `UserCode/chassis/Config.hpp`, `UserCode/grip/Config.hpp`, `UserCode/suction/Config.hpp`, and `UserCode/project_parts.hpp` instead of scattering magic numbers into behavior code.

## Testing Guidelines

There is no repository-wide `ctest` suite yet. At minimum, rebuild the `Debug` preset after every change. For motion-profile work, also run `uv run python plot_display.py` or `uv run python plot_chassis_display.py` in `Modules/VelocityProfile/SCurve/simulation`. Place new automated tests beside the affected module and wire them into CMake.

When changes touch `UserCode/`, prefer validating the smallest affected behavior first:

- For feature-toggle or startup-path changes, rebuild and re-check that the init sequence still matches `ProjectParts` gating.
- For localization or upper-host protocol changes, verify both the local-init path and the delayed-first-posture path still make sense.
- For lift, grip, or step-action logic changes, inspect 1 kHz / 500 Hz / 100 Hz update placement before changing control code.
- For temporary debug tests, keep the on/off switch in `UserCode/tests/tests.hpp`; if one test file covers multiple subsystems, gate the per-subsystem behavior inside that file with `ProjectParts`. Scripted test flows such as `auto_mapping.cpp` should keep their tuning constants at the file top so Ozone-side edits stay localized.

## Commit & Pull Request Guidelines

Recent history uses short type prefixes such as `feat:`, `deps:`, `refactor:`, and `ioc:`. Keep commit subjects imperative and specific, for example `feat: adjust lift trajectory parameters`. Pull requests should list touched directories, describe hardware or control-loop impact, and note validation performed. Include plots, logs, or regenerated artifacts when behavior or CubeMX configuration changes.

## Maintaining Agent Instructions

When project formats, workflows, commands, or requirements change, update this `AGENTS.md` in the same change so future agents follow the current project conventions.

## Generated Code & Configuration

Prefer editing `26-v2-r2-ind-mcu-chassis.ioc` and regenerating CubeMX output instead of hand-editing generated HAL files under `Core/`, `Drivers/`, or `Middlewares/`. Use `stm32tool generate` to regenerate CubeMX-managed files after `.ioc` changes. Do not commit `build/` outputs or transient simulation artifacts.
