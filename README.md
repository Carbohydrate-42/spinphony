# Spinphony

**English** | [简体中文](README.zh-CN.md)

A `#![no_std]` Field-Oriented Control (FOC) library for BLDC / PMSM motors, written in Rust.

> **Note:** This library is still at a very early stage — it's currently a personal hobby project, and I'll keep updating it when I have time 😀

Spinphony is designed for bare-metal embedded targets: no heap allocation, `f32` math backed by [`libm`](https://crates.io/crates/libm), and optional logging gated by [`defmt-or-log`](https://crates.io/crates/defmt-or-log) (`defmt` or `log` feature). Every component implements a unified `System` trait; components that support explicit resetting additionally implement `ResetableSystem` (`reset()`), so controllers, observers and filters compose the same way. Controllers that can be taken over mid-run expose `set_state_by_output(output, dt)`, which works the internal state backwards from the output the next tick must produce, so a handover does not bump.

> The name is a pun — *spin* + *symphony*. Yes, it can also play music on your motor (see `examples/motor_singing`).

## Features

- **FOC core** — Clarke / Park transforms and their inverses, angle wrapping utilities, dq current measurement
- **Modulation** — SPWM, SVPWM (classic sector method and Min-Max zero-sequence injection), with voltage limiting, runtime bus-voltage compensation, DC-bus bias and dead-time / voltage-drop compensation (`VoltageModulator::apply_dead_time_compensate`, subtracted along the phase-current direction with a linear ramp across zero), output ready for PWM duty cycles
- **Cascade control** — position → velocity → dual-axis `id` / `iq` current loops built on PID controllers with output limiting and integral anti-windup
- **Motor / board parameter model** — `MotorParam` centralizes pole pairs, Rs / Ls, permanent-magnet flux linkage, rated limits and the bus-voltage window, with electrical time-constant / torque-constant / back-EMF estimates and derivation of default protection thresholds and triple-loop output limits
- **Calibration & identification** — `MotorCalibrator` runs the current-offset → phase-order → encoder-zero → Rs / Ls / flux sequence automatically; each step is also available as a standalone building block in the `calibration` module
- **Control modes** — position / velocity / current closed loop, velocity open loop, and sensorless velocity control with V/F launch and a smooth open-loop → closed-loop transition
- **Initial position detection (IPD)** — `InitialPositionDetector` injects short voltage pulses along multiple directions at standstill, fits the `2θ` harmonic, resolves the N/S pole by magnetic-saturation asymmetry and outputs the initial rotor electrical angle
- **Sensorless velocity control** — `SensorlessVelocity` with selectable startup (`SensorlessStartupParam`: `Vf` V/F ramp, or `Ipd` initial-angle detection): startup → open-loop drag → bumpless handoff to observer closed loop. A speed ramp produced by 1-D interpolation (`Interpolation1D`: linear / smoothstep, or a step) drives the drag. After the handover the d-axis current reference can be ramped back to zero over `handover_id_ramp_time`, avoiding the torque notch on low-inertia motors
- **Protection & warnings** — overcurrent, over/under-voltage, over-temperature, stall, timeout and sensor-loss/numerical checks, with non-fatal `MotorWarning` telemetry and latching `MotorFault` protection (thresholds, debounce and hysteresis)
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
| `math` | `CoordinateTransform` (Clarke / Park transforms), `Angle` wrapping and mechanical-to-electrical angle helpers, `VoltageModulator` — SPWM / SVPWM, voltage limiting, DC-bus bias, dead-time compensation |
| `control` | `PosVelCurrCascadeController`, `PIDController`, `OpenLoopVelocity`, `InitialPositionDetector`, `SensorlessVelocity`, `Interpolation1D` (`InterpolationShape` linear / S-curve), `VoltageFrequencyLauncher` |
| `calibration` | `CurrentOffsetCalibrator` (three-phase current offsets), `EncoderZeroCalibrator` (mechanical zero), `PhaseOrderDetector` (phase order), `RsEstimator` / `LsEstimator` / `FluxLinkageEstimator` (`LsEstimator` uses the integral form `L·Δi = ∫u dt − Rs·∫i dt`, insensitive to current noise) |
| `motor_runner` | `MotorRunner`, `MotorRunnerParam` / `MotorRunnerModeParam` / `MotorRunnerState`, `MotorControlMode` — runtime dispatch, lifecycle-driven output and modulation |
| `motor_calibrator` | `MotorCalibrator`, `MotorCalibratorParam` / `MotorCalibratorInput`, `MotorCalibrationResult` — automatic current-offset → phase-order → encoder-zero → Rs → Ls → flux calibration sequence |
| `domain` | Domain model types: `Command` / `Measurement` / `Telemetry`, `MotorParam` (motor / board parameters), `MotorLifecycleControl` / `MotorLifecycle` / `MotorTransitionError`, and `ProtectionMonitor` / `ProtectionParam` / `MotorFault` / `MotorWarningSet` |
| `observer` | `AngleObserver` (SMO + PLL), `SlidingModeBackEmfObserver`, `PhaseLockLoopAngleObserver`, `AngularVelocityCalculator` |
| `filter` | `LowPass1Pole`, `RateLimiter` |
| `core` | `System` / `ResetableSystem` traits, `FrequencyDivider`, `ExecutionLimiter` |
| `examples/motor_singing` | Oscillator, melody player, MIDI note table and Canon in D demo (moved out of the library) |
| `examples/esp32-dengfocv4` | ESP32 + embassy FOC example (standalone crate, build with the esp toolchain) |
| `examples/stm32h743iit6-embedfire-motor-control` | STM32H743 + embassy FOC example (standalone crate): three-phase isolated-amplifier current sensing with `TIM1_TRGO2`-triggered injected ADC sampling, dead-time compensation, sensored / sensorless (V/F, IPD) tasks — see the README in that directory |

## Quick Start

```rust
use spinphony::domain::{Command, Measurement, MotorLifecycleControl, MotorParam};
use spinphony::core::system::System;
use spinphony::motor_runner::{MotorRunner, MotorRunnerModeParam, MotorRunnerParam};
use spinphony::control::pos_vel_curr_cascade_controller::PosVelCurrCascadeControllerParam;
use spinphony::control::pid_controller::PIDControllerParam;

// 1. Motor / board parameters: Rs, Ls, flux linkage, rated limits, temperature and bus-voltage window
let motor_param = MotorParam {
    pole_pairs: 7,
    rs: 8.25,               // Ω
    ls: 4.256e-3,           // H (assume Ld = Lq)
    flux_linkage: 0.004,    // Wb
    rated_current: 1.5,     // A
    max_current: 3.0,       // A
    max_velocity: 300.0,    // rad/s
    max_temperature: 80.0,  // °C
    nominal_bus_voltage: 24.0, // V
    min_bus_voltage: 20.0,  // V
    max_bus_voltage: 28.0,  // V
};

// 2. Configure global params and the current mode
let param = MotorRunnerParam {
    motor: motor_param,
    zero_position_angle: 0.0,
    align_voltage: 2.4,
    protection: motor_param.protection_param(), // individual thresholds can still be overridden
    voltage_slew_rate: Some(200.0), // V/s，dq 电压变化率上限（slew rate / 压摆率）
    mode: MotorRunnerModeParam::Velocity(PosVelCurrCascadeControllerParam {
        current_d_loop_pid_param: PIDControllerParam { /* kp, ki, kd, limits .. */ ..Default::default() },
        current_q_loop_pid_param: PIDControllerParam { /* kp, ki, kd, limits .. */ ..Default::default() },
        velocity_loop_pid_param: PIDControllerParam { /* .. */ ..Default::default() },
        position_loop_pid_param: PIDControllerParam { /* .. */ ..Default::default() },
        output_limiter: motor_param.output_limiter(), // max_torque_current / max_current / max_velocity / max_position_error
        loop_dividers: Default::default(),
    }),
};

// Open loop only needs `mode: MotorRunnerModeParam::OpenLoopVelocity` —
// no PID, V/F or sensorless parameters are required.
let mut motor = MotorRunner::new(param);
// Lifecycle: Idle -> Align / Run -> Fault; start() enters Run
let _ = motor.start();

// 2. In your control loop (e.g. a PWM-period interrupt):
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

    // 3. (ua, ub, uc) already include the Vbus bias — map them to PWM duty cycles
    let (ua, ub, uc) = motor.output();
    set_pwm_duty(ua, ub, uc);

    // Telemetry snapshot: lifecycle, mode, fault, warnings and voltage outputs
    let telemetry = motor.telemetry();
    let _ = telemetry;
}
```

## Control Modes

| Mode | Description |
|---|---|
| `Position` | Position → velocity → current cascade, closed loop with encoder |
| `Velocity` | Velocity → current cascade, closed loop with encoder |
| `Current` | Dual-axis `id` / `iq` current (torque) loop |
| `OpenLoopVelocity` | Open-loop velocity control (no feedback) |
| `SensorlessVelocity` | Selectable startup (`Vf`: V/F curve ramp; `Ipd`: initial-position detection, then open-loop drag from the detected angle) → bumpless handoff to cascade velocity closed loop with observer angle |

### About d/q Axes

- After field-oriented alignment, the d axis is aligned with the rotor flux. `id` is the d-axis component of stator current and is used to build or weaken stator flux (field weakening usually applies a negative `id_ref`); it does not directly produce torque in a surface-mounted PMSM.
- The q axis is the torque axis. For SPMSM (`Ld = Lq`) the electromagnetic torque is approximately `T_e = 1.5 * p * psi_f * iq`; for salient IPMSM there is also a reluctance-torque term `1.5 * p * (Ld - Lq) * id * iq`.
- Therefore SPMSM operation usually keeps `id_ref = 0` and controls torque mainly through the q-axis current loop.
- The d-axis current loop is still useful: it holds `id = 0` against cross-coupling and parameter errors, produces the full `(ud, uq)` voltage vector, and leaves room for field weakening, MTPA and decoupling feed-forward.
- The current implementation has independent d/q PI current loops; cross-coupling feed-forward, field weakening and MTPA are not implemented yet.

### Unified Limits

`TripleLoopOutputLimiter` (configured through `PosVelCurrCascadeControllerParam::output_limiter`) centralizes reference limiting across the cascade: maximum position error, maximum mechanical velocity, maximum q-axis torque current, and maximum dq current vector magnitude (the vector is scaled proportionally so `id` / `iq` keep their direction).

## Motor Lifecycle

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

- `Idle` — control update disabled; outputs the zero voltage vector (`vbus / 2` on all phases).
- `Align` — outputs the fixed d-axis voltage `align_voltage`; update `zero_position_angle` while the rotor is aligned.
- `Run` — executes the active control mode using `Command` and `Measurement`.
- `Fault(MotorFault)` — the fault reason is carried by the enum variant; outputs the zero voltage vector and rejects `start()` / `align()` with `MotorTransitionError::FaultActive` until `clear_fault()`.
- `stop()` moves non-Fault states back to `Idle` and resets the active controller's dynamic state; from `Fault` it only keeps the safe output and does not clear the fault. `voltage_slew_rate` optionally limits the dq voltage rate of change (slew rate / 压摆率) so start / mode switch ramps from the safe output instead of stepping.
- `align()`, `start()` and `clear_fault()` return `Result<(), MotorTransitionError>`; illegal transitions return `Err(MotorTransitionError::InvalidState)`.
- Lifecycle operations are provided by the `MotorLifecycleControl` trait; import it to call `start()`, `align()`, `stop()`, `report_fault()`, `clear_fault()` and `lifecycle()` on `MotorRunner`.
- **Warnings vs faults** — `MotorWarning` (overcurrent, over/under-voltage, over-temperature, over-modulation, tracking error, sensor saturation) is non-fatal, available through `warnings()` and `telemetry().warnings`, and clears automatically with hysteresis. Threshold crossings configured as `MotorFault` latch into `Fault(MotorFault)` and force a safe output.
- **Safe mode switching** — `set_mode()` is only accepted in `Idle`; stop first (`stop()`), then `set_mode()`, then `start()`. Calling it while running/aligning returns `InvalidState`; while faulted it returns `FaultActive(fault)`.

## Motor Calibration

`MotorCalibrator` runs the fixed sequence current-offset → phase-order → encoder-zero → Rs → Ls → flux linkage, with a usage pattern similar to `MotorRunner`:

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

## Hardware Validation (STM32H743 + EmbedFire motor control board)

The full closed loop runs on `examples/stm32h743iit6-embedfire-motor-control` (hardware details in that directory's README):

- Board: EmbedFire STM32H743 motor control board, **new driver board** — three **inline** shunts (in series with the phases) + AMC1200 isolated amplifiers (gain 8), `0.01 Ω / 2 W`, `1.65 V` bias (the old board: `0.02 Ω / 1.24 V`); current is `i = (V_adc − V_bias) / (8 × 0.01)`, ±20.6 A range, bias calibrated at startup rather than hard-coded
- Synchronised sampling: the ADC injected group is triggered by `TIM1_TRGO2` (TIM1 `set_mms2(Mms2::UPDATE)`) at the PWM counter peak / valley, so the sample lands at the centre of the zero vector (current noise std 0.024 → 0.005 A); embassy-stm32 0.6.0 has no triggered / injected ADC API for H7 (`adc_v4`), so the example writes the PAC registers directly
- Modulation: TIM1 complementary PWM at 20 kHz, 100-tick dead time (0.42 µs @ 240 MHz), 24 V bus → dead-time / voltage-drop error ≈ 0.20 V, subtracted in both the observer and the calibrator
- Calibration (repeated runs): `rs ≈ 0.69~0.73 Ω` (nominal 0.59, still 15~20% high, to be investigated), `ls ≈ 0.62~0.78 mH` (nominal 0.66), `flux ≈ 0.0048 Wb`
- Sensorless: both V/F and IPD startups hand over and hold closed loop at 30 rad/s with 0 protection aborts over 110~115 s runs; observer electrical angle error ≈ 0.09 rad in open loop and ≈ 0.11 rad after handover
- Current reconstruction: this board has three inline shunts, so all three currents are measurable in any PWM state — single / double-shunt reconstruction is **not** needed

## What This Library Does NOT Do

Spinphony is a pure control-algorithm library. It is hardware-agnostic and deliberately leaves all peripherals to your HAL / application layer, including:

- **Position sensor drivers** — encoders, Hall sensors, resolvers, magnetic encoders (ABI / SPI / etc.). You read the sensor and pass `position_meas` in
- **PWM / DAC output** — complementary PWM with dead time, plain PWM, or even DAC output. The library only returns the three-phase voltages `(ua, ub, uc)`; how they reach the gate driver is up to you
- **Current sensing** — single / dual / three-shunt sampling, phase-current ADC drivers, and the scheduling of ADC triggers synchronized with PWM; the STM32H743 example shows a working three-shunt inline + isolated-amplifier setup triggered by `TIM1_TRGO2`
- **Peripheral & board configuration** — clocks, timers, GPIO, DMA, interrupts, and control-loop scheduling

In short: you own the hardware; Spinphony turns measurements into voltage commands.

## TODO List

Spinphony is still far from a production-grade FOC stack. Compared with mature motor-control libraries, the following features and engineering tasks are not implemented yet. Items are ranked by dependency, safety and verifiability.

### P0 — Foundation (do first)

- [x] Basic motor plant simulator (SPMSM + BLDC) and closed-loop regression tests — see `tests/motor_plant` and `tests/closed_loop.rs` (intended as control-logic regression tests, not hardware-level fidelity)
- [x] `MotorRunner` lifecycle state machine: `Idle / Align / Run / Fault` — basic transitions implemented
- [x] Separate `Command`, `Measurement` and `Telemetry` types
- [x] Fault detection and protection baseline: overcurrent, over/under-voltage, over-temperature, stall, sensor loss, timeout, NaN/Inf guards, warnings vs faults, debounce and hysteresis
- [x] Mode-transition safety baseline: `set_mode()` only in `Idle`, explicit `stop() → set_mode() → start()` sequence, `Result`-based transition errors
- [x] Bumpless mode-transfer baseline: dq voltage slew-rate limit (`voltage_slew_rate`), active controller state reset on stop/fault-clear, smooth ramp from safe output to target voltage
- [x] True dual-axis `id` / `iq` current control (separate d/q current PIDs with `ud` / `uq` output)
- [x] Unified torque / current / velocity / position limiting (`TripleLoopOutputLimiter`: q-axis torque-current limit, dq current vector limit, velocity limit and position-error limit)
- [x] Bus-voltage measurement and compensation (`Measurement::bus_voltage` updates the modulator's `vbus` each cycle; invalid / non-positive measurements are ignored so the last valid / nominal value remains)

P0 foundation items are complete; the P1 unified motor / board parameter model and calibration / identification are done too, and the sensorless startup → handover → closed loop now runs on hardware. Next recommended: a library-level ADC / PWM synchronised-sampling abstraction (lifting the PAC code out of the example), online / more accurate Rs identification, and field-weakening control with voltage-limit strategies.

> The simulation tests are intended as control-logic regression only (coordinate sign, loop polarity, closed-loop convergence). Hardware-level fidelity (parameter mismatch, sensor non-idealities, bus ripple, dead time, FFT / waveform analysis, etc.) is not modelled further in this repo and is delegated to the MATLAB/Simulink co-simulation listed under P3.

### P1 — Core control capability

- [x] Calibration and commissioning: encoder zero-offset auto-calibration, current offset / phase-order detection, Rs / Ls / flux identification — `CurrentOffsetCalibrator`, `EncoderZeroCalibrator`, `PhaseOrderDetector`, `RsEstimator`, `LsEstimator`, `FluxLinkageEstimator`
- [x] Unified motor / board parameter model (Rs, Ls, flux, rated limits, temperature) — `MotorParam`, with electrical / torque constant and back-EMF estimates plus derived default protection thresholds and output limits
- [ ] Field-weakening control and voltage-limit strategies
- [ ] MTPA (maximum torque per ampere)
- [ ] Trajectory generation: velocity ramps, trapezoidal / S-curve profiles — done: `Interpolation1D` 1-D interpolation (linear, smoothstep, zero-duration step), used by the V/F launcher and the sensorless drag ramp; remaining: trapezoidal profiles, multi-segment / acceleration-limited planning
- [ ] Multi-turn position handling, soft limits and homing
- [ ] Observer upgrade: Luenberger observer / flux observer, observer delay / angle compensation, parameter-mismatch robustness — done: back-EMF filter phase-lag compensation (`AngleObserver` adds `atan(ω_e·tf)` to the angle), SMO gain / boundary layer derived from the motor parameters (`SlidingModeBackEmfParam::for_motor`), PLL angle error normalized by the back-EMF magnitude so the loop bandwidth no longer scales with speed (`PhaseLockLoopAngleObserverParam::from_bandwidth`), parameter-mismatch regression tests (`tests/observer.rs`), closed-loop sensorless startup/handover simulation (`tests/sensorless.rs`); remaining: Luenberger / flux observers, online Rs identification
- [x] Initial position detection (IPD) — `InitialPositionDetector`: multi-direction pulse injection + `2θ` fit + saturation-based polarity detection
- [x] Sensorless velocity control with selectable startup — `SensorlessVelocity` (`Vf` / `Ipd`): startup → open-loop drag → smooth observer closed-loop handoff (switch criterion: observer velocity agrees with the open-loop velocity; bumpless handover: the open-loop voltage vector is re-expressed in the observer frame and handed to the cascade via `set_state_by_output`, the angle switches to the observer angle). On hardware (after dead-time compensation, PWM-synchronised sampling and the handover d-axis current ramp): both V/F and IPD startups complete the handoff and hold closed loop at 30 rad/s with 0 protection aborts over 110~115 s runs; observer electrical angle error ≈ 0.09 rad during open loop and ≈ 0.11 rad after handover — to improve: Rs calibration reads 15~20% high (0.69~0.73 Ω vs nominal 0.59 Ω)
- [ ] Observer and estimator verification across speed ranges
- [ ] Current reconstruction (single / double shunt) and phase-current offset calibration — done: phase-current offset calibration (`CurrentOffsetCalibrator`, and on startup in the example driver); reconstruction deferred: the current board uses three inline shunts (in series with the phases), so all three currents are measurable in any PWM state
- [ ] ADC / PWM synchronization hooks and sampling timing abstractions — implemented in the example (STM32H743: PAC injected group triggered by `TIM1_TRGO2` at the counter peak / valley, three phases in one shot); the library-level abstraction is still to do
- [ ] Additional filters: notch, moving average, biquad, rate limiter
- [ ] Benchmarks, code-size checks and CI for `no_std` / feature combinations

### P2 — High performance and advanced algorithms

- [ ] High-frequency injection (HFI) for low-speed / zero-speed sensorless control
- [ ] Extended Kalman filter (EKF) or UKF
- [ ] MRAS / nonlinear flux-linkage observers
- [ ] Feed-forward decoupling / cross-coupling compensation
- [x] Dead-time compensation — `VoltageModulator::apply_dead_time_compensate` (subtracts the dead-time / voltage-drop voltage along the phase-current direction, linear ramp across zero); the example uses `DEAD_TIME_VOLTAGE = 0.20 V` (20 kHz, 0.42 µs dead time, 24 V bus) in both the observer and the calibrator
- [ ] Overmodulation / six-step / trapezoidal commutation support
- [ ] Braking, regeneration and safe freewheel/coast strategies
- [ ] Closed-loop autotuning (current / velocity / position loop tuning)
- [ ] Runtime tuning and parameter adaptation
- [ ] Model predictive control (MPC)
- [ ] Multi-motor scheduling and shared bus handling
- [ ] Fixed-point math support based on [`fixed`](https://gitlab.com/tspiteri/fixed)

### P3 — Ecosystem and tooling

- [ ] More MCU examples (STM32 / ESP32 / RP2040 / etc.) and an embedded Linux `std` example
- [ ] `embedded-hal`-style adapter examples and reusable sensor/current-sampling traits
- [ ] Wiring, tuning and porting documentation
- [ ] Optional telemetry / communication hooks (CAN, UART, etc.; hardware protocols stay in the application layer)
- [ ] MATLAB / Simulink co-simulation (option 1): build this library as a C-ABI dynamic library (`cdylib`) and call it from Simulink via `loadlibrary` / S-Function / a MATLAB Function, passing measurements and returning three-phase voltages each step
- [ ] MATLAB / Simulink co-simulation (option 2): run a local server process and communicate with MATLAB / Simulink over a socket (UDP / TCP) for real closed-loop runs and waveform analysis

## License

[MIT](LICENSE)
