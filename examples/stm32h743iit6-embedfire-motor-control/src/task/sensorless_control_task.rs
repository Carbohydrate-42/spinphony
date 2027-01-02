//! 无感（无编码器反馈）示例：开环 V/F → 无感速度（V/F 启动）→ 无感速度（IPD 启动）。
//!
//! 阶段循环（不结束，一直跑）：
//!
//! `OpenLoop`（开环 V/F，0 → 15 rev/s）→ `Idle` → `VfSensorless`（V/F 启动 + 观测器闭环）
//! → `Idle` → `IpdSensorless`（IPD 初始角 + 强拖 + 观测器闭环）→ `Idle` → `OpenLoop` → …
//!
//! 无感模式用 `AngleObserver`（SMO + PLL）估计角度 / 速度，`Measurement.position/velocity`
//! 传观测器的机械角 / 机械角速度；编码器只用于日志对比（`ve` vs `vo`、`te` 观测器角误差）
//! 和安全保护，不进入控制回路。
//!
//! 日志约 100 ms 一条：`ph` 阶段号、`t` 阶段内计时、`vr` 速度给定、`iqr` q 轴电流给定、
//! `ve` 编码器速度、`vo` 观测器速度、`id/iq` 窗口平均电流、`ud/uq` 施加电压、
//! `te` 编码器电角度 − 观测器电角度、`pe` 位置误差、`ld` 负载角（编码器电角度 − 施加角）。

use crate::driver::optical_electricity_encoder::EncoderSensor;
use crate::driver::pmsm_motor_42jsf840as10008::PmsmMotor42JSF840AS10008;
use crate::driver::triple_shunt_current_sensor_amc1200sdubr::TripleShuntCurrentSensorAmc1200sdubr;
use crate::task::motor_bringup::{calibrate, cascade_param, EncoderVelocityEstimator, DEAD_TIME_VOLTAGE};
use core::f32::consts::PI;
use defmt::{debug, info};
use embassy_executor::task;
use embassy_stm32::adc::SampleTime;
use embassy_stm32::gpio::Output;
use embassy_stm32::peripherals::{ADC1, PA3, PA4, PA6, TIM1};
use embassy_stm32::Peri;
use embassy_time::{Duration, Instant, Ticker, Timer};
use spinphony::control::initial_position_detect_launcher::InitialPositionDetectorParam;
use spinphony::control::interpolation_1d::{Interpolation1DParam, InterpolationShape};
use spinphony::control::pos_vel_curr_cascade_controller::PosVelCurrCascadeControllerParam;
use spinphony::control::sensorless_velocity::{
	IpdStartupParam, SensorlessStartupParam, SensorlessSwitchParam, SensorlessVelocityParam,
};
use spinphony::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use spinphony::core::frequency_divider::FrequencyDivider;
use spinphony::core::system::{ResetableSystem, System};
use spinphony::domain::{Command, Measurement, MotorLifecycleControl, MotorParam};
use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::math::voltage_modulator::VoltageModulator;
use spinphony::motor_runner::{MotorRunner, MotorRunnerModeParam, MotorRunnerParam};
use spinphony::observer::angle_observer::{AngleObserver, AngleObserverParam};
use spinphony::observer::phase_lock_loop_angle_observer::PhaseLockLoopAngleObserverParam;
use spinphony::observer::sliding_mode_back_emf_observer::{
	SlidingModeBackEmfInput, SlidingModeBackEmfParam,
};

/// 无感闭环的目标机械角速度 /(rad/s)
const TARGET_VEL_RAD_S: f32 = 30.0;
/// 开环 V/F 阶段的目标机械角速度 /(rad/s)（15 rev/s）
const OPEN_LOOP_TARGET_VEL_RAD_S: f32 = 15.0 * (2.0 * PI);
/// Idle（零矢量制动）阶段时长 /s
const PHASE_DUR_IDLE: f32 = 1.5;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
	OpenLoop,
	Idle1,
	VfSensorless,
	Idle2,
	IpdSensorless,
	Idle3,
}

impl Phase {
	fn next(self) -> Phase {
		match self {
			Phase::OpenLoop => Phase::Idle1,
			Phase::Idle1 => Phase::VfSensorless,
			Phase::VfSensorless => Phase::Idle2,
			Phase::Idle2 => Phase::IpdSensorless,
			Phase::IpdSensorless => Phase::Idle3,
			Phase::Idle3 => Phase::OpenLoop,
		}
	}

	fn id(self) -> u8 {
		match self {
			Phase::OpenLoop => 1,
			Phase::VfSensorless => 2,
			Phase::IpdSensorless => 3,
			_ => 0,
		}
	}

	fn duration(self) -> f32 {
		match self {
			Phase::OpenLoop => 8.0,
			Phase::VfSensorless => 11.0,
			Phase::IpdSensorless => 12.0,
			_ => PHASE_DUR_IDLE,
		}
	}

	fn is_idle(self) -> bool {
		matches!(self, Phase::Idle1 | Phase::Idle2 | Phase::Idle3)
	}

	/// 用观测器闭环的无感阶段（有反转 / 超速保护）
	fn is_sensorless(self) -> bool {
		matches!(self, Phase::VfSensorless | Phase::IpdSensorless)
	}
}

/// 无感闭环用的级联参数：速度环比有感慢（观测器速度里带纹波，0.02 的 kp 会把纹波
/// 放大成 iq 抖动）。
///
/// 实测（同步采样之后）提到 0.01/0.5、PLL 从 12 Hz 提到 20 Hz、反电动势低通从
/// 4 ms 降到 2 ms 时闭环反而振荡（`ve` 摆到 10~46 rad/s，`|te|` 到 0.67 rad），
/// 说明瓶颈是 PLL 与速度环的相位滞后，而不是电流噪声，所以保持这一组。
fn sensorless_cascade_param() -> PosVelCurrCascadeControllerParam {
	let mut param = cascade_param();
	param.velocity_loop_pid_param.kp = 0.005;
	param.velocity_loop_pid_param.ki = 0.3;
	param
}

/// 强拖用的 V/F 曲线（`uq = voltage_boost + v_f_ratio · ω`）。
///
/// 斜率不能取得太贴反电动势系数 `p·ψ_f`（实测 ≈ 0.024）：逆变器死区误差要吃掉
/// ~0.2 V 的拖动余量，boost 留小了一拖动就丢步（仿真里注入 0.2 V 死区误差直接能
/// 复现）。这里保持 0.019 + 0.4 V 的“斜率略低、截距略高”组合，实测拖动段电流
/// `id ≈ 0.5~0.8 A`，观测器角误差约 -0.23 rad。
fn vf_launcher_param() -> VoltageFrequencyLauncherParam {
	VoltageFrequencyLauncherParam {
		trajectory: Interpolation1DParam {
			value_start: 0.0,
			value_end: TARGET_VEL_RAD_S,
			duration: 4.0,
			shape: InterpolationShape::Linear,
		},
		v_f_ratio: 0.019,
		voltage_boost: 0.4,
	}
}

fn switch_param() -> SensorlessSwitchParam {
	// 切换判据：强拖轨迹走完，且观测器速度与开环速度一致
	// （100 ms 低通后的偏差 ≤ 3 rad/s）时无扰交接给级联闭环。
	SensorlessSwitchParam {
		velocity_err_limit: 3.0,
		switch_filter_tf: 0.1,
		// 交接后 100 ms 内把 d 轴电流给定从实测值斜坡到 0（J 只有 2e-6，
		// 瞬间钳 0 会让转速一个控制周期内反向、触发 -5 rad/s 保护）
		handover_id_ramp_time: 0.1,
	}
}

fn mode_param(phase: Phase, motor_param: MotorParam) -> MotorRunnerModeParam {
	match phase {
		Phase::OpenLoop => MotorRunnerModeParam::OpenLoopVelocity,
		Phase::VfSensorless => {
			MotorRunnerModeParam::SensorlessVelocity(SensorlessVelocityParam {
				pole_pairs: motor_param.pole_pairs,
				cascade_controller_param: sensorless_cascade_param(),
				startup: SensorlessStartupParam::Vf(vf_launcher_param()),
				switch_param: switch_param(),
			})
		}
		Phase::IpdSensorless => {
			MotorRunnerModeParam::SensorlessVelocity(SensorlessVelocityParam {
				pole_pairs: motor_param.pole_pairs,
				cascade_controller_param: sensorless_cascade_param(),
				startup: SensorlessStartupParam::Ipd(IpdStartupParam {
					initial_position_detector_param: InitialPositionDetectorParam {
						motor: motor_param,
						pulse_voltage: 1.0,
						pulse_time: 0.002,
						decay_time: 0.004,
						sample_count: 6,
						invert_polarity: false,
					},
					// 强拖电压也用 V/F 曲线（固定 1.0 V 在低速是 1.7 A，高速又只剩
					// 0.3 V 余量）；轨迹从 2 rad/s 起步（IPD 已经给出初始角）。
					launcher: VoltageFrequencyLauncherParam {
						trajectory: Interpolation1DParam {
							value_start: 2.0,
							..vf_launcher_param().trajectory
						},
						..vf_launcher_param()
					},
				}),
				switch_param: switch_param(),
			})
		}
		_ => MotorRunnerModeParam::OpenLoopVelocity,
	}
}

#[task]
pub async fn sensorless_control_task(
	mut motor_1_enable: Output<'static>,
	mut pmsm_motor: PmsmMotor42JSF840AS10008<'static, TIM1>,
	optical_electricity_encoder: EncoderSensor,
	mut triple_shunt_current_sensor: TripleShuntCurrentSensorAmc1200sdubr<'static, ADC1>,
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

	// part 3. angle observer (SMO + PLL)
	// smo_h / smo_limit 由电机参数推导（保证滑模可达条件）；反电动势低通取 3 ms
	// （ADC 电流噪声被 SMO 增益放大，实测 1 ms 时速度估计纹波 ±5 rad/s），角度滞后
	// 由 AngleObserver 的 atan(ω_e·tf) 补偿，所以可以放心加大滤波。
	let mut angle_observer = AngleObserver::new(AngleObserverParam {
		// 反电动势低通取 4 ms：SMO 误差增益 5 A/V 会把电流噪声放大成反电动势噪声
		// （|E| 才 0.6 V），角度滞后由 AngleObserver 的 atan(ω_e·tf) 补偿。
		// 降到 2 ms 反而让闭环振荡（见 `sensorless_cascade_param`）。
		sliding_mode_back_emf_param: SlidingModeBackEmfParam::for_motor(&motor_param, 0.004),
		// PLL 的角度误差已按反电动势幅值 |E| 归一化（rad），带宽不随转速变化。
		// 12 Hz、ζ = 1：20 Hz 配 0.01 的速度环会振荡；更慢（≤10 Hz）速度环在 30
		// rad/s 闭环时与 PLL 相位滞后相互作用也会振（仿真复现）。
		phase_lock_loop_angle_observer_param: PhaseLockLoopAngleObserverParam::from_bandwidth(
			12.0, 1.0, 0.003,
		),
	});

	// part 4. motor runner (idle initially)
	let mut motor_controller = MotorRunner::new(MotorRunnerParam {
		motor: motor_param,
		zero_position_angle: bringup.zero_position_angle,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});

	// 编码器测速只用于日志对比 / 安全保护
	let mut velocity_estimator = EncoderVelocityEstimator::new(10, 0.001);

	let mut phase = Phase::OpenLoop;
	let mut phase_started = false;
	let mut phase_elapsed = 0.0f32;

	let mut ticker = Ticker::every(Duration::from_micros(100)); // 10 kHz
	let mut log_print_div = FrequencyDivider::new(1000); // ~100 ms
	let mut id_avg_sum: f32 = 0.0;
	let mut iq_avg_sum: f32 = 0.0;
	let mut avg_count: u32 = 0;

	let mut u_alpha_prev = 0.0f32;
	let mut u_beta_prev = 0.0f32;
	let pole_pairs_f = motor_param.pole_pairs as f32;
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
				let _ = motor_controller.set_mode(mode_param(phase, motor_param));
				let _ = motor_controller.start();
			}
			angle_observer.reset();
			u_alpha_prev = 0.0;
			u_beta_prev = 0.0;
			id_avg_sum = 0.0;
			iq_avg_sum = 0.0;
			avg_count = 0;
			log_print_div.reset();
			info!("=== phase {} ===", phase.id());
		}

		phase_elapsed += dt;

		// encoder position / velocity（只用于对比与保护）
		let enc_pos =
			(pmsm_motor.dir as f32) * optical_electricity_encoder.mechanical_angle();
		let enc_vel = velocity_estimator.update(enc_pos, dt);

		// phase currents
		let currents = triple_shunt_current_sensor.read(SampleTime::CYCLES8_5, dt);
		let (i_alpha, i_beta) =
			CoordinateTransform::clarke(currents.iu, currents.iv, currents.iw);

		// angle observer
		angle_observer.set_input(SlidingModeBackEmfInput {
			i_alpha,
			i_beta,
			u_alpha: u_alpha_prev,
			u_beta: u_beta_prev,
		});
		angle_observer.update(dt);
		let observer_output = angle_observer.output();
		let obs_elec = observer_output.electrical_angle;
		let obs_mech = Angle::wrap_to_pi(obs_elec / pole_pairs_f);
		let obs_vel = observer_output.electrical_velocity / pole_pairs_f;

		let (id_meas, iq_meas) = CoordinateTransform::measure_dq(
			currents.iu,
			currents.iv,
			currents.iw,
			obs_elec,
		);

		// command per phase
		let command = match phase {
			Phase::OpenLoop => {
				let velocity_ref =
					OPEN_LOOP_TARGET_VEL_RAD_S * (phase_elapsed / 5.0).min(1.0);
				let voltage_ref = 0.25 + 0.02 * velocity_ref;
				Command::for_open_loop_velocity(voltage_ref, velocity_ref)
			}
			Phase::VfSensorless | Phase::IpdSensorless => {
				Command::for_velocity(TARGET_VEL_RAD_S)
			}
			_ => Command::default(),
		};

		motor_controller.set_command(command);
		motor_controller.set_measurement(Measurement {
			position: obs_mech,
			velocity: obs_vel,
			current_d: id_meas,
			current_q: iq_meas,
			bus_voltage: pmsm_motor.voltage_power_supply,
			temperature: 0.0,
		});
		motor_controller.update(dt);
		let (ua, ub, uc) = motor_controller.output();
		pmsm_motor.set_pwm_output(ua, ub, uc);

		// store the applied voltage (alpha-beta) for the next observer step
		// 用调制器实际输出（含母线偏置 / 过调制限幅）反算 αβ 电压，比用指令 dq 更贴近真实施加值；
		// 再扣掉死区 / 管压降造成的相电压误差（沿相电流方向，不补偿时拖动段
		// |E| 只有 0.6 V，那 0.2 V 直接变成 ~0.3 rad 观测器角度误差）。
		let (ua_c, ub_c, uc_c) = VoltageModulator::apply_dead_time_compensate(
			ua,
			ub,
			uc,
			currents.iu,
			currents.iv,
			currents.iw,
			DEAD_TIME_VOLTAGE,
		);
		let (ud_cmd, uq_cmd, theta_cmd) = motor_controller.telemetry().park_result;
		let common_mode = (ua_c + ub_c + uc_c) / 3.0;
		let (u_alpha, u_beta) = CoordinateTransform::clarke(
			ua_c - common_mode,
			ub_c - common_mode,
			uc_c - common_mode,
		);
		u_alpha_prev = u_alpha;
		u_beta_prev = u_beta;

		id_avg_sum += id_meas;
		iq_avg_sum += iq_meas;
		avg_count += 1;

		// safety: 无感模式反转 / 超速时结束当前阶段（下一阶段是 Idle 制动）
		// 阶段开始 0.5 s 内不检查（IPD 注入脉冲会让编码器速度出现瞬态）
		let startup_grace = phase_elapsed < 0.5;
		let sensorless_unsafe =
			phase.is_sensorless() && !startup_grace && (enc_vel < -5.0 || enc_vel > 60.0);
		if (!phase.is_idle() && enc_vel.abs() > 150.0) || sensorless_unsafe {
			info!("phase {} aborted: overspeed {}", phase.id(), enc_vel);
			phase_elapsed = phase.duration();
		}

		if log_print_div.tick() {
			let inv = 1.0 / avg_count as f32;
			let enc_elec = motor_controller.get_theta_by_mech_angle(enc_pos);
			let theta_err = Angle::diff(enc_elec, obs_elec);
			let load_angle = Angle::diff(enc_elec, theta_cmd);
			debug!(
				"ph{} t{} vr{} iqr{} ve{} vo{} id{} iq{} ud{} uq{} te{} ld{}",
				phase.id(),
				phase_elapsed,
				command.velocity_ref,
				command.current_q_ref,
				enc_vel,
				obs_vel,
				id_avg_sum * inv,
				iq_avg_sum * inv,
				ud_cmd,
				uq_cmd,
				theta_err,
				load_angle,
			);
			id_avg_sum = 0.0;
			iq_avg_sum = 0.0;
			avg_count = 0;
		}

		ticker.next().await;
	}
}
