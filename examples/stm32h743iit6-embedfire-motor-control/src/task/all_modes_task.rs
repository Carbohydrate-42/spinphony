//! 依次跑一遍 MotorControlMode 的全部 6 个模式，用于在硬件上观察各模式效果：
//! Current -> Velocity -> Position -> OpenLoopVelocity
//! -> VoltageFrequencyLauncherSensorlessVelocity -> InitialPositionDetectorSensorlessVelocity。
//!
//! 每个模式结束后会 stop 并留一段 Idle（零矢量短路制动），再切换到下一个模式。
//! 无感模式用 `AngleObserver`（SMO + PLL）估计角度/速度，`Measurement.position/velocity`
//! 传入观测器的机械角/机械角速度；有感模式直接使用编码器。

use crate::driver::optical_electricity_encoder::EncoderSensor;
use crate::driver::pmsm_motor_42jsf840as10008::PmsmMotor42JSF840AS10008;
use crate::driver::triple_shunt_current_sensor_amc1200sdubr::TripleShuntCurrentSensorAmc1200sdubr;
use core::f32::consts::PI;
use defmt::{debug, info};
use embassy_executor::task;
use embassy_stm32::adc::SampleTime;
use embassy_stm32::gpio::Output;
use embassy_stm32::peripherals::{ADC1, PA3, PA4, PA6, TIM1};
use embassy_stm32::Peri;
use embassy_time::{Duration, Instant, Ticker, Timer};
use spinphony::calibration::PhaseOrder;
use spinphony::control::initial_position_detector::InitialPositionDetectorParam;
use spinphony::control::initial_position_detector_sensorless_velocity::InitialPositionDetectorSensorlessVelocityParam;
use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::{
	LoopDividers, PosVelCurrCascadeControllerParam, TripleLoopOutputLimiter,
};
use spinphony::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use spinphony::control::voltage_frequency_launcher_sensorless_velocity::{
	SensorlessVelocityParam, VoltageFrequencyLauncherSensorlessVelocityParam,
};
use spinphony::core::frequency_divider::FrequencyDivider;
use spinphony::core::system::{ResetableSystem, System};
use spinphony::domain::{Command, Measurement, MotorLifecycleControl, MotorParam};
use spinphony::filter::low_pass_1_pole::LowPass1PoleParam;
use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::motor_calibrator::{MotorCalibrator, MotorCalibratorInput, MotorCalibratorParam};
use spinphony::motor_runner::{MotorRunner, MotorRunnerModeParam, MotorRunnerParam};
use spinphony::observer::angle_observer::{AngleObserver, AngleObserverParam};
use spinphony::observer::angular_velocity_calculator::{
	AngularVelocityCalculator, AngularVelocityCalculatorParam,
};
use spinphony::observer::phase_lock_loop_angle_observer::PhaseLockLoopAngleObserverParam;
use spinphony::observer::sliding_mode_back_emf_observer::{
	SlidingModeBackEmfInput, SlidingModeBackEmfParam,
};

/// 闭环测试的目标机械角速度 /(rad/s)
const TARGET_VEL_RAD_S: f32 = 30.0;
/// 开环 V/F 测试目标机械角速度 /(rad/s)（15 rev/s）
const OPEN_LOOP_TARGET_VEL_RAD_S: f32 = 15.0 * (2.0 * PI);

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
	Current,
	Idle1,
	Velocity,
	Idle2,
	Position,
	Idle3,
	OpenLoop,
	Idle4,
	VfSensorless,
	Idle5,
	IpdSensorless,
}

impl Phase {
	fn next(self) -> Option<Phase> {
		match self {
			Phase::Current => Some(Phase::Idle1),
			Phase::Idle1 => Some(Phase::Velocity),
			Phase::Velocity => Some(Phase::Idle2),
			Phase::Idle2 => Some(Phase::Position),
			Phase::Position => Some(Phase::Idle3),
			Phase::Idle3 => Some(Phase::OpenLoop),
			Phase::OpenLoop => Some(Phase::Idle4),
			Phase::Idle4 => Some(Phase::VfSensorless),
			Phase::VfSensorless => Some(Phase::Idle5),
			Phase::Idle5 => Some(Phase::IpdSensorless),
			Phase::IpdSensorless => None,
		}
	}

	fn id(self) -> u8 {
		match self {
			Phase::Current => 1,
			Phase::Velocity => 2,
			Phase::Position => 3,
			Phase::OpenLoop => 4,
			Phase::VfSensorless => 5,
			Phase::IpdSensorless => 6,
			_ => 0,
		}
	}

	fn duration(self) -> f32 {
		match self {
			Phase::Current => 2.5,
			Phase::Velocity => 7.0,
			Phase::Position => 8.0,
			Phase::OpenLoop => 8.0,
			Phase::VfSensorless => 11.0,
			Phase::IpdSensorless => 12.0,
			_ => 1.5, // Idle
		}
	}

	fn is_idle(self) -> bool {
		matches!(
			self,
			Phase::Idle1 | Phase::Idle2 | Phase::Idle3 | Phase::Idle4 | Phase::Idle5
		)
	}

	fn is_sensorless(self) -> bool {
		matches!(self, Phase::VfSensorless | Phase::IpdSensorless)
	}
}

fn cascade_param() -> PosVelCurrCascadeControllerParam {
	PosVelCurrCascadeControllerParam {
		current_d_loop_pid_param: PIDControllerParam {
			kp: 0.4,
			ki: 30.0,
			kd: 0.0,
			output_limit: Some(12.0),
			integral_limit: Some(2.0),
		},
		current_q_loop_pid_param: PIDControllerParam {
			kp: 0.4,
			ki: 30.0,
			kd: 0.0,
			output_limit: Some(12.0),
			integral_limit: Some(2.0),
		},
		velocity_loop_pid_param: PIDControllerParam {
			kp: 0.08,
			ki: 0.5,
			kd: 0.0,
			output_limit: Some(2.0),
			integral_limit: Some(2.0),
		},
		position_loop_pid_param: PIDControllerParam {
			kp: 0.5,
			ki: 0.0,
			kd: 0.1,
			output_limit: Some(20.0),
			integral_limit: None,
		},
		output_limiter: TripleLoopOutputLimiter {
			max_torque_current: Some(2.0),
			max_current: Some(2.0),
			max_velocity: Some(100.0),
			max_position_error: Some(PI),
		},
		loop_dividers: LoopDividers::default(),
	}
}

fn sensorless_velocity_param() -> SensorlessVelocityParam {
	// 观测器角度与开环磁场角存在偏差（对齐/参数/死区），用较紧的阈值保证切换时电压连续。
	SensorlessVelocityParam {
		theta_err_limit: 1.5,
		uq_err_limit: 0.5,
		blend_time: 0.5,
	}
}

/// 无感模式闭环部分用更保守的限幅：开环拖动期间内部级联也在跑，避免其电压/电流冲高。
fn sensorless_cascade_param() -> PosVelCurrCascadeControllerParam {
	let mut param = cascade_param();
	param.velocity_loop_pid_param.output_limit = Some(0.4);
	param.velocity_loop_pid_param.integral_limit = Some(0.4);
	param.current_d_loop_pid_param.output_limit = Some(2.0);
	param.current_q_loop_pid_param.output_limit = Some(2.0);
	param.current_d_loop_pid_param.integral_limit = Some(1.0);
	param.current_q_loop_pid_param.integral_limit = Some(1.0);
	param.output_limiter.max_torque_current = Some(0.4);
	param.output_limiter.max_current = Some(0.4);
	param
}

fn mode_param(phase: Phase, motor_param: MotorParam) -> MotorRunnerModeParam {
	match phase {
		Phase::Current => MotorRunnerModeParam::Current(cascade_param()),
		Phase::Velocity => MotorRunnerModeParam::Velocity(cascade_param()),
		Phase::Position => MotorRunnerModeParam::Position(cascade_param()),
		Phase::OpenLoop => MotorRunnerModeParam::OpenLoopVelocity,
		Phase::VfSensorless => {
			MotorRunnerModeParam::VoltageFrequencyLauncherSensorlessVelocity(
				VoltageFrequencyLauncherSensorlessVelocityParam {
					cascade_controller_param: sensorless_cascade_param(),
					voltage_frequency_launcher_param: VoltageFrequencyLauncherParam {
						velocity_start: 0.0,
						velocity_end: TARGET_VEL_RAD_S,
						ramp_time: 4.0,
						v_f_ratio: 0.04,
					},
					sensorless_velocity_param: sensorless_velocity_param(),
				},
			)
		}
		Phase::IpdSensorless => {
			MotorRunnerModeParam::InitialPositionDetectorSensorlessVelocity(
				InitialPositionDetectorSensorlessVelocityParam {
					cascade_controller_param: sensorless_cascade_param(),
					initial_position_detector_param: InitialPositionDetectorParam {
						motor: motor_param,
						pulse_voltage: 1.0,
						pulse_time: 0.002,
						decay_time: 0.004,
						sample_count: 6,
						invert_polarity: false,
					},
					sensorless_velocity_param: sensorless_velocity_param(),
					open_loop_voltage: 1.0,
					open_loop_velocity_start: 2.0,
					open_loop_velocity_end: TARGET_VEL_RAD_S,
					open_loop_ramp_time: 4.0,
				},
			)
		}
		_ => MotorRunnerModeParam::OpenLoopVelocity,
	}
}

/// 加速 -> 保持 -> 减速 的速度曲线
fn velocity_profile(t: f32, up: f32, hold: f32, down: f32, target: f32) -> f32 {
	if t < up {
		target * t / up
	} else if t < up + hold {
		target
	} else if t < up + hold + down {
		target * (1.0 - (t - up - hold) / down)
	} else {
		0.0
	}
}

#[task]
pub async fn all_modes_task(
	mut motor_1_enable: Output<'static>,
	mut pmsm_motor: PmsmMotor42JSF840AS10008<'static, TIM1>,
	optical_electricity_encoder: EncoderSensor,
	mut triple_shunt_current_sensor:
	TripleShuntCurrentSensorAmc1200sdubr<
		'static,
		ADC1,
		Peri<'static, PA3>,
		Peri<'static, PA4>,
		Peri<'static, PA6>
	>,
) {
	info!("after 3 secs, motor will be enable");
	Timer::after_secs(3).await;
	motor_1_enable.set_high();

	// part 1. current sensor init
	let (offset_iu, offset_iv, offset_iw) =
		triple_shunt_current_sensor.calibrate(SampleTime::CYCLES8_5, 1000);
	info!(
		"Current offsets: iu: {}, iv: {}, iw: {}",
		offset_iu, offset_iv, offset_iw
	);

	// part 2. motor calibration
	let mut motor_param = pmsm_motor.motor_param();
	let flux_velocity = 5.0 * (2.0 * PI);
	let mut calibrator = MotorCalibrator::new(MotorCalibratorParam {
		motor: motor_param,
		align_voltage: 1.0,
		phase_order_voltage: 1.0,
		settle_time: 0.5,
		ls_decay_time: 0.05,
		flux_velocity,
		flux_ramp_time: 1.0,
		flux_v_f_ratio: 0.05,
		flux_settle_time: 0.5,
		..Default::default()
	});
	let mut angular_velocity_calculator = AngularVelocityCalculator::new(
		AngularVelocityCalculatorParam {
			low_pass1_pole_param: LowPass1PoleParam { tf: 0.05 },
		},
	);

	info!("starting motor calibration");
	let mut last = Instant::now();
	let mut calibration_ticker = Ticker::every(Duration::from_micros(100)); // 10 kHz
	let calibration = loop {
		let now = Instant::now();
		let mut dt = now.duration_since(last).as_micros() as f32 * 1e-6;
		last = now;
		if !(dt > 0.0) {
			dt = 1e-4;
		}
		if dt > 0.05 {
			dt = 0.05;
		}

		let position_meas =
			(pmsm_motor.dir as f32) * optical_electricity_encoder.mechanical_angle();
		angular_velocity_calculator.set_input(position_meas);
		angular_velocity_calculator.update(dt);
		let velocity_meas = angular_velocity_calculator.output();
		let currents = triple_shunt_current_sensor.read(SampleTime::CYCLES8_5, dt);

		calibrator.set_input(MotorCalibratorInput {
			position_meas,
			velocity_meas,
			phase_current_a: currents.iu,
			phase_current_b: currents.iv,
			phase_current_c: currents.iw,
			bus_voltage_meas: pmsm_motor.voltage_power_supply,
		});
		calibrator.update(dt);
		let (ua, ub, uc) = calibrator.output();
		pmsm_motor.set_pwm_output(ua, ub, uc);

		if let Some(result) = calibrator.result() {
			break result;
		}
		calibration_ticker.next().await;
	};
	let phase_order_code: u8 = match calibration.phase_order {
		Some(PhaseOrder::Normal) => 1,
		Some(PhaseOrder::Reversed) => 2,
		_ => 0,
	};
	info!(
		"calibration done: zero={}, rs={}, ls={}, flux={}, phase_order={}",
		calibration.zero_position_angle,
		calibration.rs,
		calibration.ls,
		calibration.flux_linkage,
		phase_order_code,
	);
	calibration.apply_to_motor(&mut motor_param);
	info!(
		"encoder z aligned: {}",
		optical_electricity_encoder.is_aligned()
	);

	// part 3. angle observer (SMO + PLL) for sensorless modes
	// 校准出来的 Rs 受死区/采样影响偏大（0.6~1.0Ω），SMO 先用电机铭牌参数；
	// smo_h / smo_limit 由电机参数推导（保证滑模可达条件），角度滱后由 AngleObserver 补偿。
	let mut angle_observer = AngleObserver::new(AngleObserverParam {
		sliding_mode_back_emf_param: SlidingModeBackEmfParam::for_motor(
			&motor_param,
			0.001,
		),
		phase_lock_loop_angle_observer_param: PhaseLockLoopAngleObserverParam {
			pid_param: PIDControllerParam {
				kp: 521.0,
				ki: 40000.0,
				kd: 0.0,
				output_limit: Some(2000.0),
				integral_limit: Some(2000.0),
			},
			lpf_tf: 0.0008,
		},
	});

	// part 4. motor runner (idle initially)
	let mut motor_controller = MotorRunner::new(MotorRunnerParam {
		motor: motor_param,
		zero_position_angle: calibration.zero_position_angle,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});

	let mut phase = Phase::Current;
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
			match phase.next() {
				Some(next) => {
					phase = next;
					phase_elapsed = 0.0;
					phase_started = false;
				}
				None => break,
			}
		}

		if !phase_started {
			phase_started = true;
			phase_elapsed = 0.0;
			if phase.is_idle() {
				motor_controller.stop();
			} else {
				motor_controller.stop();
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

		// encoder position / velocity
		let enc_pos =
			(pmsm_motor.dir as f32) * optical_electricity_encoder.mechanical_angle();
		angular_velocity_calculator.set_input(enc_pos);
		angular_velocity_calculator.update(dt);
		let enc_vel = angular_velocity_calculator.output();

		// phase currents
		let currents = triple_shunt_current_sensor.read(SampleTime::CYCLES8_5, dt);
		let (i_alpha, i_beta) =
			CoordinateTransform::clarke(currents.iu, currents.iv, currents.iw);

		// angle observer (runs in every mode; logged against the encoder)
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

		let (pos_meas, vel_meas, theta_dq) = if phase.is_sensorless() {
			(obs_mech, obs_vel, obs_elec)
		} else {
			let theta = motor_controller.get_theta_by_mech_angle(enc_pos);
			(enc_pos, enc_vel, theta)
		};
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
			Phase::Velocity => Command::for_velocity(velocity_profile(
				phase_elapsed,
				3.0,
				2.0,
				1.0,
				TARGET_VEL_RAD_S,
			)),
			Phase::Position => {
				let position_ref = if phase_elapsed < 0.5 {
					0.0
				} else if phase_elapsed < 4.5 {
					1.0
				} else {
					0.0
				};
				Command::for_position(position_ref)
			}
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
			position: pos_meas,
			velocity: vel_meas,
			current_d: id_meas,
			current_q: iq_meas,
			bus_voltage: pmsm_motor.voltage_power_supply,
			temperature: 0.0,
		});
		motor_controller.update(dt);
		let (ua, ub, uc) = motor_controller.output();
		pmsm_motor.set_pwm_output(ua, ub, uc);

		// store the applied voltage (alpha-beta) for the next observer step
		// 用调制器实际输出（含母线偏置 / 过调制限幅）反算 αβ 电压，比用指令 dq 更贴近真实施加值
		let (ud_cmd, uq_cmd, theta_cmd) = motor_controller.telemetry().park_result;
		let common_mode = (ua + ub + uc) / 3.0;
		let (u_alpha, u_beta) = CoordinateTransform::clarke(
			ua - common_mode,
			ub - common_mode,
			uc - common_mode,
		);
		u_alpha_prev = u_alpha;
		u_beta_prev = u_beta;

		id_avg_sum += id_meas;
		iq_avg_sum += iq_meas;
		avg_count += 1;

		// safety: 速度远超测试范围/无感模式反转时直接结束当前阶段（下一阶段是 Idle 制动）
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
			let pos_err = Angle::wrap_to_pi(command.position_ref - pos_meas);
			debug!(
				"ph{} t{} vr{} iqr{} ve{} vo{} id{} iq{} ud{} uq{} te{} pe{} ld{}",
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
				pos_err,
				load_angle,
			);
			id_avg_sum = 0.0;
			iq_avg_sum = 0.0;
			avg_count = 0;
		}

		ticker.next().await;
	}

	// safe output after all phases
	motor_controller.stop();
	let (ua, ub, uc) = motor_controller.output();
	pmsm_motor.set_pwm_output(ua, ub, uc);
	info!("all modes done");

	loop {
		Timer::after_secs(1).await;
	}
}
