# Spinphony

[English](README.md) | **简体中文**

一个用 Rust 编写的 `#![no_std]` 磁场定向控制（FOC）库，面向 BLDC / PMSM 电机。

> **注意：** 这个库还处于非常早期的阶段 —— 当前只是一个个人兴趣驱动的项目，有空之后会继续更新 😀

Spinphony 专为裸机嵌入式目标设计：无堆分配，基于 [`libm`](https://crates.io/crates/libm) 的 `f32` 数学运算，日志通过 [`defmt-or-log`](https://crates.io/crates/defmt-or-log) 门控，可选启用 `defmt` 或 `log` feature。所有组件都实现统一的 `System` trait；需要显式重置的组件额外实现 `ResetableSystem`（`reset()`），因此控制器、观测器和滤波器可以以相同的方式组合使用。允许运行中被接管的控制器提供 `set_state_by_output(output, dt)`：按下一拍必须达到的输出反推内部状态，交接时输出不跳变（bumpless transfer）。

> 名字是个双关 —— *spin*（旋转）+ *symphony*（交响乐）。没错，它还能让你的电机播放音乐（见 `examples/motor_singing`）。

## 特性

- **FOC 核心** —— Clarke / Park 变换及其逆变换、角度环绕工具、dq 电流测量
- **调制方式** —— SPWM、SVPWM（经典扇区法和 Min-Max 零序注入），带电压限幅、母线电压实时补偿、母线偏置和死区 / 管压降补偿（`VoltageModulator::apply_dead_time_compensate`，沿相电流方向扣除、过零附近线性过渡），输出可直接映射为 PWM 占空比
- **级联控制** —— 位置 → 速度 → `id` / `iq` 双轴电流三环级联，基于带输出限幅和积分抗饱和的 PID 控制器
- **电机 / 板级参数模型** —— `MotorParam` 集中管理极对数、Rs / Ls、永磁体磁链、额定限值与母线电压窗口，并提供电气时间常数 / 转矩常数 / 反电动势估算，以及默认保护阈值与三环输出限幅的派生
- **标定与辨识** —— `MotorCalibrator` 自动串起电流零偏、相序、编码器零位、Rs / Ls / 磁链辨识；各步骤也可单独使用 `calibration` 模块中的基础组件
- **控制模式** —— 位置 / 速度 / 电流闭环、速度开环，以及无感速度控制（V/F 启动，开环到闭环平滑切换）
- **初始位置检测（IPD）** —— `InitialPositionDetector` 在静止时多方向注入短电压脉冲，拟合 `2θ` 谐波并由磁饱和差异区分 N / S 极，输出转子初始电角度
- **无感速度控制** —— `SensorlessVelocity`，启动方式可选（`SensorlessStartupParam`：`Vf` V/F 斜坡，或 `Ipd` 初始位置检测）：启动 → 开环强拖 → 无扰交接到观测器闭环；强拖斜坡由一维插值（`Interpolation1D`：线性 / smoothstep，或阶跃）给定；交接后 d 轴电流给定可按 `handover_id_ramp_time` 斜坡回零，避免小惯量电机交接瞬间的转矩缺口
- **保护与告警** —— 过流、过压 / 欠压、过温、堵转、超时与传感器丢失 / 数值检查；非致命 `MotorWarning` 遥测与锁存 `MotorFault` 保护（阈值、去抖、滞回）
- **无感观测器** —— 滑模反电动势观测器（SMO）+ 锁相环角度观测器（PLL），以及角速度计算器
- **滤波器** —— 一阶（单极点）低通滤波器
- **示例** —— 可在主机直接运行的电机唱歌 demo（`cargo run --example motor_singing`），基于核心 `System` 积木实现
- **高度可移植** —— 得益于 embedded-rust 生态高度可复用的跨平台抽象、`svd2rust` 等 PAC 生成项目，以及 [embassy](https://github.com/embassy-rs/embassy) 这类异步运行时，这个库几乎可以无缝迁移到任何公开了 SVD 文件的 MCU 上运行

## 快速开始

在 `Cargo.toml` 中添加依赖：

```toml
[dependencies]
spinphony = { git = "https://github.com/Carbohydrate-42/spinphony.git" }
```

## 模块概览

| 模块 | 内容 |
|---|---|
| `math` | `CoordinateTransform`（Clarke / Park 变换）、`Angle` 角度归一化与机械角转电角度工具、`VoltageModulator` —— SPWM / SVPWM、电压限幅、母线偏置、死区补偿 |
| `control` | `PosVelCurrCascadeController`、`PIDController`、`OpenLoopVelocity`、`InitialPositionDetector`、`SensorlessVelocity`、`Interpolation1D`（`InterpolationShape` 线性 / S 曲线）、`VoltageFrequencyLauncher` |
| `calibration` | `CurrentOffsetCalibrator`（三相电流零偏）、`EncoderZeroCalibrator`（机械零位）、`PhaseOrderDetector`（相序）、`RsEstimator` / `LsEstimator` / `FluxLinkageEstimator` |
| `motor_runner` | `MotorRunner`、`MotorRunnerParam` / `MotorRunnerModeParam` / `MotorRunnerState`、`MotorControlMode` —— 运行时：按模式分发、根据生命周期输出和调制 |
| `motor_calibrator` | `MotorCalibrator`、`MotorCalibratorParam` / `MotorCalibratorInput`、`MotorCalibrationResult` —— 电流零偏 → 相序 → 编码器零位 → Rs → Ls → 磁链自动标定流程 |
| `domain` | 领域模型：`Command` / `Measurement` / `Telemetry`、`MotorParam`（电机 / 板级参数）、`MotorLifecycleControl` / `MotorLifecycle` / `MotorTransitionError`，以及 `ProtectionMonitor` / `ProtectionParam` / `MotorFault` / `MotorWarningSet` |
| `observer` | `AngleObserver` (SMO + PLL)、`SlidingModeBackEmfObserver`、`PhaseLockLoopAngleObserver`、`AngularVelocityCalculator` |
| `filter` | `LowPass1Pole`、`RateLimiter` |
| `core` | `System` / `ResetableSystem` trait、`FrequencyDivider`、`ExecutionLimiter` |
| `examples/motor_singing` | 振荡器、旋律播放器、MIDI 频率表、《D 大调卡农》示例（已移出主库） |
| `examples/esp32-dengfocv4` | ESP32 + embassy FOC 示例（独立 crate，使用 esp 工具链构建） |
| `examples/stm32h743iit6-embedfire-motor-control` | STM32H743 + embassy FOC 示例（独立 crate）：三相隔离运放电流采样 + `TIM1_TRGO2` 同步注入采样、死区补偿、有感 / 无感（V/F、IPD）任务，详见该目录 README |

## 使用示例

```rust
use spinphony::domain::{Command, Measurement, MotorLifecycleControl, MotorParam};
use spinphony::core::system::System;
use spinphony::motor_runner::{MotorRunner, MotorRunnerModeParam, MotorRunnerParam};
use spinphony::control::pos_vel_curr_cascade_controller::PosVelCurrCascadeControllerParam;
use spinphony::control::pid_controller::PIDControllerParam;

// 1. 电机 / 板级参数：Rs、Ls、磁链、额定限值、温度与母线电压窗口
let motor_param = MotorParam {
    pole_pairs: 7,
    rs: 8.25,               // Ω
    ls: 4.256e-3,           // H（假设 Ld = Lq）
    flux_linkage: 0.004,    // Wb
    rated_current: 1.5,     // A
    max_current: 3.0,       // A
    max_velocity: 300.0,    // rad/s
    max_temperature: 80.0,  // °C
    nominal_bus_voltage: 24.0, // V
    min_bus_voltage: 20.0,  // V
    max_bus_voltage: 28.0,  // V
};

// 2. 配置全局参数，以及当前模式专属参数
let param = MotorRunnerParam {
    motor: motor_param,
    zero_position_angle: 0.0,
    align_voltage: 2.4,
    protection: motor_param.protection_param(), // 也可继续覆盖个别阈值
    voltage_slew_rate: Some(200.0), // V/s，dq 电压变化率上限（slew rate / 压摆率）
    mode: MotorRunnerModeParam::Velocity(PosVelCurrCascadeControllerParam {
        current_d_loop_pid_param: PIDControllerParam { /* kp, ki, kd, 限幅 .. */ ..Default::default() },
        current_q_loop_pid_param: PIDControllerParam { /* kp, ki, kd, 限幅 .. */ ..Default::default() },
        velocity_loop_pid_param: PIDControllerParam { /* .. */ ..Default::default() },
        position_loop_pid_param: PIDControllerParam { /* .. */ ..Default::default() },
        output_limiter: motor_param.output_limiter(), // max_torque_current / max_current / max_velocity / max_position_error
        loop_dividers: Default::default(),
    }),
};

// 开环只需要 `mode: MotorRunnerModeParam::OpenLoopVelocity`，
// 不需要填写 PID、V/F 或无感参数。
let mut motor = MotorRunner::new(param);
// 生命周期：Idle -> Align / Run -> Fault；start() 进入 Run
let _ = motor.start();

// 2. 在控制循环中（例如 PWM 周期中断）：
loop {
    motor.set_command(Command::for_velocity(10.0)); // rad/s
    motor.set_measurement(Measurement {
        position: read_encoder(),       // rad
        velocity: estimate_velocity(), // rad/s
        current_d: 0.0,                // A (id)
        current_q: read_phase_current(), // A (iq)
        bus_voltage: 24.0,             // V
        temperature: 25.0,             // °C
    });

    motor.update(dt);

    // 3. (ua, ub, uc) 已包含母线电压偏置 —— 直接映射为 PWM 占空比
    let (ua, ub, uc) = motor.output();
    set_pwm_duty(ua, ub, uc);

    // 遥测快照：生命周期、模式、故障、告警和三路电压
    let telemetry = motor.telemetry();
    let _ = telemetry;
}
```

## 控制模式

| 模式 | 说明 |
|---|---|
| `Position` | 位置 → 速度 → 电流三环级联，编码器闭环 |
| `Velocity` | 速度 → 电流双环级联，编码器闭环 |
| `Current` | `id` / `iq` 双轴电流（转矩）环 |
| `OpenLoopVelocity` | 速度开环控制（无反馈） |
| `SensorlessVelocity` | 启动方式可选（`Vf`：V/F 曲线斜坡；`Ipd`：初始位置检测后从检测角开环强拖）→ 无扰交接到级联速度闭环 + 观测器角度 |

### d/q 轴说明

- 磁场定向后，d 轴与转子磁链同向。`id` 是定子电流的 d 轴分量，用来建立或削弱定子磁链（弱磁时通常给负 `id_ref`）；它本身不直接产生表贴式 PMSM 的转矩。
- q 轴是转矩轴。表贴式 SPMSM（`Ld = Lq`）的电磁转矩近似为 `T_e = 1.5 * p * psi_f * iq`；凸极 IPMSM 还会多出一项磁阻转矩 `1.5 * p * (Ld - Lq) * id * iq`。
- 因此 SPMSM 正常运行时通常令 `id_ref = 0`，主要由 q 轴电流环控制转矩。
- 仍然保留 d 轴电流闭环的原因：维持 `id = 0` 以抑制交叉耦合和参数误差、输出完整的 `(ud, uq)` 电压矢量，并为后续弱磁控制、MTPA 和交叉耦合前馈解耦留接口。
- 当前实现仅包含 d/q 两轴独立 PI 电流环，尚未实现交叉耦合前馈解耦、弱磁和 MTPA。

### 统一限幅

`TripleLoopOutputLimiter`（通过 `PosVelCurrCascadeControllerParam::output_limiter` 配置）统一管理各级联环的参考量限幅：最大位置误差、最大机械速度、最大 q 轴转矩电流和最大 dq 合成电流幅值（超限时等比缩放，保持 `id` / `iq` 方向不变）。

## 电机生命周期

```mermaid
stateDiagram-v2
    state "Fault(MotorFault)" as Fault

    [*] --> Idle : new()

    Idle --> Align : align()
    Idle --> Run : start()

    Align --> Run : start()
    Align --> Idle : stop()

    Run --> Idle : stop()

    Idle --> Fault : report_fault(fault)
    Align --> Fault : report_fault(fault)
    Run --> Fault : report_fault(fault)

    Fault --> Idle : clear_fault()
```

- `Idle` —— 停止控制更新，输出零电压矢量（三相均为 `vbus / 2`）。
- `Align` —— 输出固定 d 轴电压 `align_voltage`，转子对齐期间可更新 `zero_position_angle`。
- `Run` —— 使用 `Command` 和 `Measurement` 执行当前控制模式。
- `Fault(MotorFault)` —— 故障原因作为枚举负载随状态保存；输出零电压矢量，并在 `clear_fault()` 之前拒绝 `start()` / `align()`（返回 `MotorTransitionError::FaultActive`）。
- `stop()` 会将非 Fault 状态切回 `Idle` 并复位当前控制器的动态状态；从 Fault 调用时只保持安全输出，不会清除故障。`voltage_slew_rate` 可选地限制 dq 电压变化率（slew rate / 压摆率），使启动 / 模式切换从安全输出平滑过渡而不是阶跃。
- `align()`、`start()`、`clear_fault()` 返回 `Result<(), MotorTransitionError>`，非法转换返回 `Err(MotorTransitionError::InvalidState)`。
- 生命周期操作由 `MotorLifecycleControl` trait 提供；调用 `MotorRunner` 的 `start()`、`align()`、`stop()`、`report_fault()`、`clear_fault()` 和 `lifecycle()` 时需要导入该 trait。
- **告警与故障分级** —— `MotorWarning`（过流、过压 / 欠压、过温、过调制、跟踪误差、传感器饱和）为非致命告警，可通过 `warnings()` 或 `telemetry().warnings` 读取，并带滞回自动恢复；配置为 `MotorFault` 的阈值越界会锁存到 `Fault(MotorFault)` 并强制输出安全电压。
- **安全模式切换** —— `set_mode()` 只允许在 `Idle` 状态调用，顺序为 `stop() → set_mode() → start()`；运行 / 对齐中调用返回 `InvalidState`，故障状态调用返回 `FaultActive(fault)`。

## 电机标定

`MotorCalibrator` 按固定顺序完成 电流零偏 → 相序 → 编码器零位 → Rs → Ls → 磁链 标定，对外用法与 `MotorRunner` 类似：

```rust
use spinphony::core::system::System;
use spinphony::motor_calibrator::{MotorCalibrator, MotorCalibratorInput, MotorCalibratorParam};

let mut calibrator = MotorCalibrator::new(MotorCalibratorParam {
    motor: motor_param,
    align_voltage: 1.0,
    phase_order_voltage: 2.0,
    ..Default::default()
});

loop {
    let (ia, ib, ic) = read_phase_currents();
    calibrator.set_input(MotorCalibratorInput {
        position_meas: read_encoder(),
        velocity_meas: estimate_velocity(),
        phase_current_a: ia,
        phase_current_b: ib,
        phase_current_c: ic,
        bus_voltage_meas: 24.0,
    });
    calibrator.update(dt);
    let (ua, ub, uc) = calibrator.output();
    set_pwm_duty(ua, ub, uc);

    if let Some(result) = calibrator.result() {
        motor.set_zero_position_angle(result.zero_position_angle);
        let mut updated_motor = motor_param;
        result.apply_to_motor(&mut updated_motor);
        break;
    }
}
```

## 硬件验证（STM32H743 + 野火电机控制板）

`examples/stm32h743iit6-embedfire-motor-control` 上已经跑通完整闭环（硬件细节见该目录 README）：

- 板子：野火 STM32H743 电机控制板**新驱动板** —— 三相 **inline** 分流电阻（串在相线里）+ AMC1200 隔离运放（增益 8），`0.01 Ω / 2 W`、偏置 `1.65 V`（旧板 `0.02 Ω / 1.24 V`）；换算 `i = (V_adc − V_bias) / (8 × 0.01)`，量程 ±20.6 A，偏置上电标定不写死
- 同步采样：ADC 注入组由 `TIM1_TRGO2`（TIM1 `set_mms2(Mms2::UPDATE)`）在 PWM 计数波峰 / 波谷触发，采样点落在零矢量中心（电流噪声 std 0.024 → 0.005 A）；embassy-stm32 0.6.0 对 H7（`adc_v4`）没有触发 / 注入组 API，示例直接写 PAC
- 调制：TIM1 互补 PWM 20 kHz，死区 100 tick（0.42 µs @ 240 MHz），母线 24 V → 死区 / 管压降误差 ≈ 0.20 V，观测器与标定都扣除
- 标定（多次）：`rs ≈ 0.69~0.73 Ω`（名义 0.59，偏高 15~20%，待查）、`ls ≈ 0.62~0.78 mH`（名义 0.66）、`flux ≈ 0.0048 Wb`
- 无感：V/F 与 IPD 两种启动都能交接并稳定闭环到 30 rad/s，110~115 s 运行 0 次保护中止；观测器电角度误差开环段 ≈ 0.09 rad、交接 / 闭环段 ≈ 0.11 rad
- 电流重构：这块板是三相 inline 分流，任何 PWM 状态都能直接采三相，**不需要**单 / 双电阻重构

## 这个库不做什么

Spinphony 是一个纯控制算法库，与硬件无关。以下外设相关的工作刻意留给你的 HAL / 应用层处理：

- **位置传感器驱动** —— 编码器、霍尔传感器、旋转变压器、磁编码器（ABI / SPI 等）。你需要自己读取传感器，把 `position_meas` 传进来
- **PWM / DAC 输出** —— 带死区的互补 PWM、普通 PWM，甚至 DAC 输出。库只返回三相电压 `(ua, ub, uc)`，如何送到栅极驱动器由你决定
- **电流采样** —— 单 / 双 / 三电阻采样、相电流 ADC 驱动，以及与 PWM 同步的 ADC 触发调度；示例的 STM32H743 板给出了三相 inline 分流电阻 + 隔离运放、由 `TIM1_TRGO2` 触发注入组的现成写法
- **外设与板级配置** —— 时钟、定时器、GPIO、DMA、中断，以及控制循环的调度

一句话：硬件归你管，Spinphony 负责把测量值变成电压指令。

## TODO List（待办）

Spinphony 距离工业级 FOC 控制栈还有不少差距。相较于成熟电机控制库，以下功能和工程工作尚未实现，按依赖关系、安全性和可验证性排序：

### P0 —— 地基（优先做）

- [x] 基础电机对象仿真器（SPMSM + BLDC）与闭环回归测试 —— 见 `tests/motor_plant`、`tests/closed_loop.rs`（定位为控制逻辑回归测试，不追求硬件级保真）
- [x] `MotorRunner` 生命周期状态机：`Idle / Align / Run / Fault` —— 已实现基础状态切换
- [x] 拆分 `Command`、`Measurement`、`Telemetry` 类型
- [x] 故障检测与保护基线：过流、过压 / 欠压、过温、堵转、传感器丢失、超时、NaN/Inf 防护、告警与故障分级、去抖与滞回
- [x] 模式切换安全基线：`set_mode()` 仅允许在 `Idle` 调用，显式 `stop() → set_mode() → start()` 时序，`Result` 转换错误
- [x] 无扰模式切换基线：dq 电压 slew rate 限幅（`voltage_slew_rate` / 压摆率）、停机 / 清障时复位活动控制器状态、从安全输出到目标电压平滑过渡
- [x] 真正的 `id` / `iq` 双轴电流控制（独立 d/q 电流 PID，输出 `ud` / `uq`）
- [x] 统一的转矩 / 电流 / 速度 / 位置限幅管理（`TripleLoopOutputLimiter`：q 轴转矩电流限幅、dq 电流矢量限幅、速度限幅与位置误差限幅）
- [x] 母线电压测量与补偿（`Measurement::bus_voltage` 每周期更新调制器 `vbus`；无效或 `<= 0` 的测量值会被忽略，保持上一次有效值或标称值）

P0 地基项已完成；P1 的统一电机 / 板级参数模型与标定 / 辨识已完成，无感启动 → 交接 → 闭环也已在硬件上跑通。下一步推荐：库内 ADC / PWM 同步采样抽象（把示例里那套 PAC 写法收进库）、在线 / 更准的 Rs 辨识、弱磁控制与电压限幅策略。

> 现有仿真测试只作为控制逻辑回归（坐标变换符号、环路极性、闭环收敛）使用；更接近硬件的保真度（参数失配、传感器非理想因素、母线纹波、死区、FFT / 波形分析等）不在本仓库内继续堆模型，改为通过 P3 的 MATLAB/Simulink 联合仿真验证。

### P1 —— 核心控制能力

- [x] 标定与调试：编码器零位自动标定、电流零偏 / 相序检测、Rs / Ls / 磁链辨识 —— `CurrentOffsetCalibrator`、`EncoderZeroCalibrator`、`PhaseOrderDetector`、`RsEstimator`、`LsEstimator`、`FluxLinkageEstimator`；`LsEstimator` 用积分形式（`L·Δi = ∫u dt − Rs·∫i dt`），对电流噪声不敏感
- [x] 统一的电机 / 板级参数模型（Rs、Ls、磁链、额定限值、温度）—— `MotorParam`，并提供电气 / 转矩常数、反电动势估算以及默认保护阈值和输出限幅的派生
- [ ] 弱磁控制与电压限幅策略
- [ ] MTPA（最大转矩电流比控制）
- [ ] 轨迹生成：速度斜坡、梯形 / S 曲线规划 —— 已做：`Interpolation1D` 一维插值（线性、smoothstep、零时长阶跃），V/F 启动器与无感强拖斜坡都用它；待做：梯形曲线、多段 / 加速度限幅规划
- [ ] 多圈位置处理、软限位与回零
- [ ] 观测器升级：龙伯格观测器 / 磁链观测器、观测器延时 / 角度补偿、参数失配鲁棒性 —— 已做：反电动势滤波角度滞后补偿（`AngleObserver` 输出加 `atan(ω_e·tf)`）、SMO 增益 / 边界层按电机参数推导（`SlidingModeBackEmfParam::for_motor`）、PLL 角度误差按反电动势幅值归一化（环路带宽不再随转速变化，`PhaseLockLoopAngleObserverParam::from_bandwidth`）、参数失配回归测试（`tests/observer.rs`）、无感启动 → 交接 → 闭环的仿真回归（`tests/sensorless.rs`）；待做：龙伯格 / 磁链观测器、在线 Rs 辨识
- [x] 初始位置检测（IPD）—— `InitialPositionDetector`：多方向脉冲注入 + `2θ` 拟合 + 饱和极性判定
- [x] 启动方式可选的无感速度控制 —— `SensorlessVelocity`（`Vf` / `Ipd`）：启动 → 开环强拖 → 观测器闭环平滑切换（切换判据：观测器速度与开环速度一致；无扰交接：开环电压矢量换算到观测器坐标系后经 `set_state_by_output` 交给级联、角度切到观测器角）。硬件实测（死区 / 管压降补偿 + PWM 同步采样 + 交接 d 轴电流斜坡之后）：V/F 与 IPD 两种启动都能完成交接并稳定闭环到 30 rad/s，110~115 s 运行 0 次保护中止；观测器电角度误差开环段 ≈ 0.09 rad、交接 / 闭环段 ≈ 0.11 rad —— 待改善：Rs 标定偏高 15~20%（0.69~0.73 Ω vs 名义 0.59 Ω）
- [ ] 宽速域下的观测器 / 估计器验证
- [ ] 电流重构（单 / 双电阻采样）与相电流零偏校准 —— 已做：相电流零偏标定（`CurrentOffsetCalibrator`、示例驱动上电标定）；重构暂不做：现在的板子是三相 inline 分流电阻（串在相线里），任何 PWM 状态都能直接采三相
- [ ] ADC / PWM 同步钩子与采样时序抽象 —— 示例侧已实现（STM32H743：PAC 注入组由 `TIM1_TRGO2` 在计数波峰 / 波谷触发，三相一次采完）；库内抽象接口待做
- [ ] 更多滤波器：陷波、滑动平均、双二阶、速率限制器
- [ ] 基准测试、代码体积检查与 `no_std` / feature 组合的 CI

### P2 —— 高性能与复杂算法

- [ ] 高频注入（HFI），用于低速 / 零速无感控制
- [ ] 扩展卡尔曼滤波（EKF）或 UKF
- [ ] MRAS / 非线性磁链观测器
- [ ] 前馈解耦 / 交叉耦合抑制
- [x] 死区补偿 —— `VoltageModulator::apply_dead_time_compensate`（沿相电流方向扣除死区 / 管压降电压，过零附近线性过渡）；示例 `DEAD_TIME_VOLTAGE = 0.20 V`（20 kHz、死区 0.42 µs、24 V 母线），观测器与标定都扣
- [ ] 过调制 / 六步换相 / 梯形波驱动支持
- [ ] 制动、能量回馈与安全滑行策略
- [ ] 闭环自整定（电流 / 速度 / 位置环整定）
- [ ] 运行时调参与参数自适应
- [ ] 模型预测控制（MPC）
- [ ] 多电机调度与共享母线处理
- [ ] 基于 [`fixed`](https://gitlab.com/tspiteri/fixed) 的定点数支持

### P3 —— 生态与工具

- [ ] 更多 MCU 示例（STM32 / ESP32 / RP2040 等）以及嵌入式 Linux `std` 示例
- [ ] `embedded-hal` 风格的适配示例与可复用传感器 / 电流采样 trait
- [ ] 接线、调参和移植文档
- [ ] 可选的遥测 / 通信钩子（CAN、UART 等；硬件协议仍留在应用层）
- [ ] MATLAB / Simulink 联合仿真（方案一）：将本库编译为 C ABI 动态库（`cdylib`），Simulink 通过 `loadlibrary` / S-Function / MATLAB Function 调用，每步传入测量值并取回三相电压
- [ ] MATLAB / Simulink 联合仿真（方案二）：本地启动一个服务进程，通过 socket（UDP / TCP）与 MATLAB / Simulink 通信，做真实闭环并联与波形分析

## 许可证

[MIT](LICENSE)
