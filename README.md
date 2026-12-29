# Spinphony

**English** | [简体中文](README.zh-CN.md)

A `#![no_std]` Field-Oriented Control (FOC) library for BLDC / PMSM motors, written in Rust.

> **Note:** This library is still at a very early stage — it's currently a personal hobby project, and I'll keep updating it when I have time 😀

Spinphony is designed for bare-metal embedded targets: no heap allocation, `f32` math backed by [`libm`](https://crates.io/crates/libm), and optional logging gated by [`defmt-or-log`](https://crates.io/crates/defmt-or-log) (`defmt` or `log` feature). Every component implements a unified `ResetableSystem` trait (aliased as `System`), so controllers, observers and filters compose the same way.

> The name is a pun — *spin* + *symphony*. Yes, it can also play music on your motor (see `examples/motor_singing`).

## Features

- **FOC core** — Clarke / Park transforms and their inverses, angle wrapping utilities, dq current measurement
- **Modulation** — SPWM, SVPWM (classic sector method and Min-Max zero-sequence injection), with voltage limiting and DC-bus bias output ready for PWM duty cycles
- **Cascade control** — position → velocity → current (torque) loops built on a PID controller with output limiting and integral anti-windup
- **Control modes** — position / velocity / current closed loop, velocity open loop, and sensorless velocity control with V/F launch and a smooth open-loop → closed-loop transition
- **Sensorless observers** — sliding-mode back-EMF observer + PLL angle observer, plus an angular velocity calculator
- **Filters** — first-order (single-pole) low-pass filter
- **Examples** — a host-runnable motor singing demo (`cargo run --example motor_singing`), built on the core `System` blocks
- **Highly portable** — thanks to the embedded-rust ecosystem's reusable cross-platform abstractions, projects like `svd2rust` (PAC generation), and async runtimes like [embassy](https://github.com/embassy-rs/embassy), this library can be ported almost seamlessly to any MCU with a published SVD file

## Getting Started

Add the dependency to your `Cargo.toml`:

```toml
[dependencies]
spinphony = { git = "https://github.com/Carbohydrate-42/spinphony.git" }
```

## Module Overview

| Module | Contents |
|---|---|
| `math` | `CoordinateTransform` (Clarke / Park transforms), `Angle` wrapping helpers |
| `modulation` | `Modulator` — SPWM / SVPWM, voltage limiting, DC-bus bias |
| `control` | `PosVelCurrCascadeController`, `PIDController`, `OpenLoopVelocity`, `SensorlessVelocity`, `VoltageFrequencyLauncher` |
| `motor_runner` | Top-level `MotorRunner`: global params, per-mode config (`MotorRunnerModeParam`), mode dispatch, reset/stop lifecycle, modulation output |
| `observer` | `AngleObserver` (SMO + PLL), `SlidingModeBackEmfObserver`, `PhaseLockLoopAngleObserver`, `AngularVelocityCalculator` |
| `filter` | `LowPass1Pole` |
| `core` | `ResetableSystem` trait (alias `System`), `FrequencyDivider`, `ExecutionLimiter` |
| `examples/motor_singing` | Oscillator, melody player, MIDI note table and Canon in D demo (moved out of the library) |
| `examples/esp32-dengfocv4` | ESP32 + embassy FOC example (standalone crate, build with the esp toolchain) |
| `examples/stm32h743iit6-embedfire-motor-control` | STM32H743 + embassy FOC example (standalone crate) |

## Quick Start

```rust
use spinphony::core::system::System;
use spinphony::motor_runner::{
    MotorRunner, MotorRunnerInput, MotorRunnerModeParam, MotorRunnerParam,
};
use spinphony::control::pos_vel_curr_cascade_controller::{
    PosVelCurrCascadeControllerParam, PosVelCurrCascadeControllerInput,
};
use spinphony::control::pid_controller::PIDControllerParam;

// 1. Configure global params and the current mode
let param = MotorRunnerParam {
    pole_pairs: 7,
    voltage_power_supply: 24.0, // Vbus
    zero_position_angle: 0.0,
    mode: MotorRunnerModeParam::Velocity(PosVelCurrCascadeControllerParam {
        current_loop_pid_param: PIDControllerParam { /* kp, ki, kd, limits .. */ ..Default::default() },
        velocity_loop_pid_param: PIDControllerParam { /* .. */ ..Default::default() },
        position_loop_pid_param: PIDControllerParam { /* .. */ ..Default::default() },
        loop_dividers: Default::default(),
    }),
};

// Open loop only needs `mode: MotorRunnerModeParam::OpenLoopVelocity` —
// no PID, V/F or sensorless parameters are required.
let mut motor = MotorRunner::new(param);

// 2. In your control loop (e.g. a PWM-period interrupt):
loop {
    motor.set_input(MotorRunnerInput {
        position_velocity_current_cascade_controller_input:
            PosVelCurrCascadeControllerInput {
                velocity_ref: 10.0,                 // rad/s
                position_meas: read_encoder(),      // rad
                velocity_meas: estimate_velocity(), // rad/s
                current_meas: read_phase_current(), // A
                ..Default::default()
            },
    });

    motor.update(dt);

    // 3. (ua, ub, uc) already include the Vbus bias — map them to PWM duty cycles
    let (ua, ub, uc) = motor.output();
    set_pwm_duty(ua, ub, uc);
}
```

## Control Modes

| Mode | Description |
|---|---|
| `Position` | Position → velocity → current cascade, closed loop with encoder |
| `Velocity` | Velocity → current cascade, closed loop with encoder |
| `Current` | Current (torque) loop only |
| `OpenLoopVelocity` | Open-loop velocity control (no feedback) |
| `SensorlessVelocity` | V/F launch → SMO + PLL closed loop, with smooth transition |

## What This Library Does NOT Do

Spinphony is a pure control-algorithm library. It is hardware-agnostic and deliberately leaves all peripherals to your HAL / application layer, including:

- **Position sensor drivers** — encoders, Hall sensors, resolvers, magnetic encoders (ABI / SPI / etc.). You read the sensor and pass `position_meas` in
- **PWM / DAC output** — complementary PWM with dead time, plain PWM, or even DAC output. The library only returns the three-phase voltages `(ua, ub, uc)`; how they reach the gate driver is up to you
- **Current sensing** — single / dual / three-shunt sampling, phase-current ADC drivers, and the scheduling of ADC triggers synchronized with PWM
- **Peripheral & board configuration** — clocks, timers, GPIO, DMA, interrupts, and control-loop scheduling

In short: you own the hardware; Spinphony turns measurements into voltage commands.

## TODO List

Spinphony is still far from a production-grade FOC stack. Compared with mature motor-control libraries, the following features and engineering tasks are not implemented yet:

### Control algorithms

- [ ] True dual-axis `id` / `iq` current control (currently only a scalar q-axis/current loop with `ud = 0`)
- [ ] Field-weakening control and voltage-limit strategies
- [ ] MTPA (maximum torque per ampere)
- [ ] Model predictive control (MPC)
- [ ] Feed-forward decoupling / cross-coupling compensation
- [ ] Dead-time compensation and overmodulation
- [ ] Trajectory generation: velocity ramps, trapezoidal / S-curve profiles
- [ ] Multi-turn position handling, soft limits and homing
- [ ] Braking, regeneration and safe freewheel/coast strategies
- [ ] Unified torque / current / velocity / position limiting
- [ ] Runtime tuning and parameter adaptation

### Sensorless and observers

- [ ] Luenberger observer / flux observer
- [ ] Extended Kalman filter (EKF) or UKF
- [ ] High-frequency injection (HFI) for low-speed / zero-speed sensorless control
- [ ] MRAS / nonlinear flux-linkage observers
- [ ] Initial position detection (IPD) and sensorless startup without V/F
- [ ] Observer delay / angle compensation and parameter-mismatch robustness
- [ ] Observer and estimator verification across speed ranges

### Modulation and signal processing

- [ ] Current reconstruction (single / double shunt) and phase-current offset calibration
- [ ] ADC / PWM synchronization hooks and sampling timing abstractions
- [ ] Bus-voltage measurement and compensation
- [ ] Additional filters: notch, moving average, biquad, rate limiter
- [ ] Fixed-point math support based on [`fixed`](https://gitlab.com/tspiteri/fixed)
- [ ] Overmodulation / six-step / trapezoidal commutation support

### Motor runner and lifecycle

- [ ] Full `Idle / Align / Run / Fault` state machine
- [ ] Separate `Command`, `Measurements` and `Telemetry` types
- [ ] Safe mode-transition policy (bumpless transfer, stop/reset/start sequencing)
- [ ] Fault detection and protection: overcurrent, over/under-voltage, over-temperature, stall, sensor loss, timeout, NaN/Inf guards
- [ ] Unified motor / board parameter model (Rs, Ls, flux, rated limits, temperature)
- [ ] Calibration and commissioning workflows, including encoder zero-offset auto-calibration and phase-order detection
- [ ] Closed-loop autotuning (current / velocity / position loop tuning)
- [ ] Multi-motor scheduling and shared bus handling

### Validation and ecosystem

- [ ] Motor plant simulator and closed-loop regression tests
- [ ] More MCU examples (STM32 / ESP32 / RP2040 / etc.) and an embedded Linux `std` example
- [ ] `embedded-hal`-style adapter examples and reusable sensor/current-sampling traits
- [ ] Benchmarks, code-size checks and CI for `no_std` / feature combinations
- [ ] Wiring, tuning and porting documentation
- [ ] Optional telemetry / communication hooks (CAN, UART, etc.; hardware protocols stay in the application layer)

## License

[MIT](LICENSE)
