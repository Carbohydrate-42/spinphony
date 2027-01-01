//! 有感（编码器）伺服示例：电流环 → 速度环（多段速度）→ 位置环（30° 步进，多圈循环）。
//!
//! 阶段循环（不结束，一直跑）：
//!
//! `Current`（iq 0 → 0.2 → 0 A）→ `Idle` → `Velocity`（8 → 16 → 24 → 32 → 24 → 16 → 8 → 0
//! rad/s，每段 2 s）→ `Idle` → `Position`（每 1.5 s 步进 30°，共 24 步 = 2 圈）→ `Idle`
//! → `Current` → …
//!
//! 每个阶段开始前 `stop()` 并重新 `set_mode` / `start`，`Idle` 段 stop（零矢量短路制动）。
//! 角度 / 速度直接来自编码器，电流反馈按编码器电角度做 dq 变换。
//! 日志约 100 ms 一条：`ph` 阶段号、`t` 阶段内计时、`vr` 速度给定、`ve` 编码器速度、
//! `id/iq` 窗口平均电流、`ud/uq` 施加电压、`pe` 位置误差、`prd/ppd` 位置给定 / 反馈（度）。

use crate::driver::optical_electricity_encoder::EncoderSensor;
use crate::driver::pmsm_motor_42jsf840as10008::PmsmMotor42JSF840AS10008;
use crate::driver::triple_shunt_current_sensor_amc1200sdubr::TripleShuntCurrentSensorAmc1200sdubr;
use crate::task::motor_bringup::{calibrate, cascade_param, EncoderVelocityEstimator};
use core::f32::consts::PI;
use defmt::{debug, info};
use embassy_executor::task;
use embassy_stm32::adc::SampleTime;
use embassy_stm32::gpio::Output;
use embassy_stm32::peripherals::{ADC1, PA3, PA4, PA6, TIM1};
use embassy_stm32::Peri;
use embassy_time::{Duration, Instant, Ticker, Timer};
use spinphony::core::frequency_divider::FrequencyDivider;
use spinphony::core::system::System;
use spinphony::domain::{Command, Measurement, MotorLifecycleControl};
use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::motor_runner::{MotorRunner, MotorRunnerModeParam, MotorRunnerParam};

/// 电流环阶段时长 /s
const PHASE_DUR_CURRENT: f32 = 3.0;
/// Idle（零矢量制动）阶段时长 /s
const PHASE_DUR_IDLE: f32 = 1.0;

/// 速度环的多段速度给定 /(rad/s)：8 → 16 → 24 → 32 → 24 → 16 → 8 → 0
const VELOCITY_STEPS: [f32; 8] = [8.0, 16.0, 32.0, 64.0, 128.0, 256.0, 512.0, 0.0];
/// 速度环每段时长 /s
const VELOCITY_STEP_TIME: f32 = 5.0;
/// 速度环阶段总时长 /s
const PHASE_DUR_VELOCITY: f32 = VELOCITY_STEP_TIME * VELOCITY_STEPS.len() as f32;

/// 位置环每步角度 /rad（30°）
const POSITION_STEP_RAD: f32 = PI / 6.0;
/// 位置环每步停留时长 /s
const POSITION_STEP_TIME: f32 = 5.0;
/// 位置环步数（24 步 × 30° = 2 圈）
const POSITION_STEPS: u32 = 24;
/// 位置环阶段总时长 /s
const PHASE_DUR_POSITION: f32 = POSITION_STEP_TIME * POSITION_STEPS as f32;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
	Current,
	Idle1,
	Velocity,
	Idle2,
	Position,
	Idle3,
}

impl Phase {
	/// 循环：最后一个阶段之后回到 Current
	fn next(self) -> Phase {
		match self {
			Phase::Current => Phase::Idle1,
			Phase::Idle1 => Phase::Velocity,
			Phase::Velocity => Phase::Idle2,
			Phase::Idle2 => Phase::Position,
			Phase::Position => Phase::Idle3,
			Phase::Idle3 => Phase::Current,
		}
	}

	fn id(self) -> u8 {
		match self {
			Phase::Current => 1,
			Phase::Velocity => 2,
			Phase::Position => 3,
			_ => 0,
		}
	}

	fn duration(self) -> f32 {
		match self {
			Phase::Current => PHASE_DUR_CURRENT,
			Phase::Velocity => PHASE_DUR_VELOCITY,
			Phase::Position => PHASE_DUR_POSITION,
			_ => PHASE_DUR_IDLE,
		}
	}

	fn is_idle(self) -> bool {
		matches!(self, Phase::Idle1 | Phase::Idle2 | Phase::Idle3)
	}
}

fn mode_param(phase: Phase) -> MotorRunnerModeParam {
	match phase {
		Phase::Current => MotorRunnerModeParam::Current(cascade_param()),
		Phase::Velocity => MotorRunnerModeParam::Velocity(cascade_param()),
		Phase::Position => MotorRunnerModeParam::Position(cascade_param()),
		_ => MotorRunnerModeParam::OpenLoopVelocity,
	}
}

#[task]
pub async fn sensored_control_task(
	mut motor_1_enable: Output<'static>,
	mut pmsm_motor: PmsmMotor42JSF840AS10008<'static, TIM1>,
	optical_electricity_encoder: EncoderSensor,
	mut triple_shunt_current_sensor: TripleShuntCurrentSensorAmc1200sdubr<
		'static,
		ADC1,
		Peri<'static, PA3>,
		Peri<'static, PA4>,
		Peri<'static, PA6>,
	>,
) {
	info!("after 3 secs, motor will be enable");
	Timer::after_secs(3).await;
	motor_1_enable.set_high();

	// part 1~2. 电流零偏 + 电机参数标定
	let bringup = calibrate(
		&mut pmsm_motor,
		&optical_electricity_encoder,
		&mut triple_shunt_current_sensor,
	)
	.await;
	let motor_param = bringup.motor_param;

	// part 3. motor runner
	let mut motor_controller = MotorRunner::new(MotorRunnerParam {
		motor: motor_param,
		zero_position_angle: bringup.zero_position_angle,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});

	// 测速窗口分频与速度环分频一致（1 kHz）
	let mut velocity_estimator = EncoderVelocityEstimator::new(10, 0.001);

	let mut phase = Phase::Current;
	let mut phase_started = false;
	let mut phase_elapsed = 0.0f32;
	let mut phase_position_ref = 0.0f32;

	let mut ticker = Ticker::every(Duration::from_micros(100)); // 10 kHz
	let mut log_print_div = FrequencyDivider::new(1000); // ~100 ms
	let mut id_avg_sum: f32 = 0.0;
	let mut iq_avg_sum: f32 = 0.0;
	let mut avg_count: u32 = 0;

	let mut last = Instant::now();

	loop {
		let now = Instant::now();
		let mut dt = now.duration_since(last).as_micros() as f32 * 1e-6;
		last = now;
		if !(dt > 0.0) {
			dt = 1e-4;
		}
		if dt > 0.05 {
			dt = 0.05;
		}

		// phase transition
		if phase_elapsed >= phase.duration() {
			phase = phase.next();
			phase_elapsed = 0.0;
			phase_started = false;
		}

		if !phase_started {
			phase_started = true;
			phase_elapsed = 0.0;
			motor_controller.stop();
			if !phase.is_idle() {
				let _ = motor_controller.set_mode(mode_param(phase));
				let _ = motor_controller.start();
			}
			id_avg_sum = 0.0;
			iq_avg_sum = 0.0;
			avg_count = 0;
			log_print_div.reset();
			info!("=== phase {} ===", phase.id());
		}

		phase_elapsed += dt;

		// encoder position / velocity
		let enc_pos =
			(pmsm_motor.dir as f32) * optical_electricity_encoder.mechanical_angle();
		let enc_vel = velocity_estimator.update(enc_pos, dt);

		// phase currents
		let currents = triple_shunt_current_sensor.read(SampleTime::CYCLES8_5, dt);
		let theta_dq = motor_controller.get_theta_by_mech_angle(enc_pos);
		let (id_meas, iq_meas) = CoordinateTransform::measure_dq(
			currents.iu,
			currents.iv,
			currents.iw,
			theta_dq,
		);

		// command per phase
		let command = match phase {
			Phase::Current => {
				let iq_ref = if phase_elapsed < 0.5 {
					0.2 * phase_elapsed / 0.5
				} else if phase_elapsed < 1.5 {
					0.2
				} else if phase_elapsed < 2.0 {
					0.2 * (1.0 - (phase_elapsed - 1.5) / 0.5)
				} else {
					0.0
				};
				// 防止电流模式把电机一直加速
				let iq_ref = if enc_vel.abs() > 60.0 { 0.0 } else { iq_ref };
				Command::for_current(iq_ref)
			}
			Phase::Velocity => {
				let step = ((phase_elapsed / VELOCITY_STEP_TIME) as usize)
					.min(VELOCITY_STEPS.len() - 1);
				Command::for_velocity(VELOCITY_STEPS[step])
			}
			Phase::Position => {
				// 每 1.5 s 往前走 30°，走满 POSITION_STEPS 步（2 圈）后阶段结束
				let step =
					((phase_elapsed / POSITION_STEP_TIME) as u32).min(POSITION_STEPS - 1);
				phase_position_ref = step as f32 * POSITION_STEP_RAD;
				Command::for_position(phase_position_ref)
			}
			_ => Command::default(),
		};

		// 位置日志：给定 / 反馈的机械角（度，0~360）
		let position_ref_deg = if phase == Phase::Position {
			// 30° 一步，第 k 步 ≡ k·30° (mod 360°)
			let step = (phase_position_ref / POSITION_STEP_RAD + 0.5) as u32 % 12;
			step as f32 * 30.0
		} else {
			0.0
		};
		let position_meas_deg = enc_pos * (180.0 / PI);

		motor_controller.set_command(command);
		motor_controller.set_measurement(Measurement {
			position: enc_pos,
			velocity: enc_vel,
			current_d: id_meas,
			current_q: iq_meas,
			bus_voltage: pmsm_motor.voltage_power_supply,
			temperature: 0.0,
		});
		motor_controller.update(dt);
		let (ua, ub, uc) = motor_controller.output();
		pmsm_motor.set_pwm_output(ua, ub, uc);

		id_avg_sum += id_meas;
		iq_avg_sum += iq_meas;
		avg_count += 1;

		// safety：速度远超测试范围时结束当前阶段（下一阶段是 Idle 制动）
		if !phase.is_idle() && enc_vel.abs() > 150.0 {
			info!("phase {} aborted: overspeed {}", phase.id(), enc_vel);
			phase_elapsed = phase.duration();
		}

		if log_print_div.tick() {
			let inv = 1.0 / avg_count as f32;
			let (ud_cmd, uq_cmd, _) = motor_controller.telemetry().park_result;
			let pos_err = Angle::wrap_to_pi(command.position_ref - enc_pos);
			debug!(
				"ph{} t{} vr{} ve{} id{} iq{} ud{} uq{} pe{} prd{} ppd{}",
				phase.id(),
				phase_elapsed,
				command.velocity_ref,
				enc_vel,
				id_avg_sum * inv,
				iq_avg_sum * inv,
				ud_cmd,
				uq_cmd,
				pos_err,
				position_ref_deg,
				position_meas_deg,
			);
			id_avg_sum = 0.0;
			iq_avg_sum = 0.0;
			avg_count = 0;
		}

		ticker.next().await;
	}
}
