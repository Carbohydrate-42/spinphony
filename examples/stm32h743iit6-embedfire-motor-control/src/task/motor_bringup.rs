//! 有感 / 无感两个示例共用的部分：电流零偏标定 + 电机参数标定 + 编码器测速 + 调好的
//! 三环级联参数。
//!
//! 实测电机参数（42JSF840AS10008 + 这块板子）：
//! - 极对数 p = 4，ψ ≈ 0.0046 Wb → kt = 1.5·p·ψ ≈ 0.0276 N·m/A
//! - R_s ≈ 0.65 Ω，L_s ≈ 0.66 mH（标定值随运行漂 0.3~0.9 mH）
//! - J ≈ 2e-6 kg·m²（极小：0.2 A 电流阶跃下 0.1 s 从 5 → 60 rad/s）
//! - 静摩擦 ≈ 0.003 N·m（≈ 0.12 A）

use crate::driver::optical_electricity_encoder::EncoderSensor;
use crate::driver::pmsm_motor_42jsf840as10008::PmsmMotor42JSF840AS10008;
use crate::driver::triple_shunt_current_sensor_amc1200sdubr::TripleShuntCurrentSensorAmc1200sdubr;
use core::f32::consts::PI;
use defmt::info;
use embassy_stm32::adc::SampleTime;
use embassy_stm32::peripherals::{ADC1, PA3, PA4, PA6, TIM1};
use embassy_stm32::Peri;
use embassy_time::{Duration, Instant, Ticker};
use spinphony::calibration::PhaseOrder;
use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::{
	LoopDividers, PosVelCurrCascadeControllerParam, TripleLoopOutputLimiter,
};
use spinphony::core::frequency_divider::FrequencyDivider;
use spinphony::core::system::System;
use spinphony::domain::MotorParam;
use spinphony::math::angle::Angle;
use spinphony::filter::low_pass_1_pole::{LowPass1Pole, LowPass1PoleParam};
use spinphony::motor_calibrator::{MotorCalibrator, MotorCalibratorInput, MotorCalibratorParam};

/// 逆变器死区 / 管压降造成的每相电压误差 /V：
/// 死区 0.42 µs（DTG=100 @ 240 MHz TIM1）、PWM 20 kHz、母线 24 V
/// → `24 V · 0.42 µs / 50 µs ≈ 0.20 V`
pub const DEAD_TIME_VOLTAGE: f32 = 0.20;

/// 调好的三环级联参数（控制周期 10 kHz）
pub fn cascade_param() -> PosVelCurrCascadeControllerParam {
	// 电流环：带宽 kp/L，kp = 1.0 → ≈ 1500 rad/s（240 Hz）；ki = kp·R/L ≈ 600 抵消电气极点
	// （原 ki = 30 积出 1 V 需 0.5 s，电流环跟不上，转矩指令形同虚设）；
	// 积分项限幅 8 V 是为了高速时用积分承接反电动势（94 rad/s 时 ≈ 1.7 V）。
	// 速度环：1 kHz 执行（分频 10）。J 极小，逐拍回路的离散增益 g = kp·kt·dt/J：
	// 500 Hz、kp = 0.035 时 g ≈ 0.97（实测 ve 在 30 rad/s 附近 ±40 rad/s 振荡），
	// 所以速度环提到 1 kHz 并降 kp：g = 0.02·0.0276·0.001/2e-6 ≈ 0.28；
	// ki = 1.0 负责建起摩擦电流（≈ 0.12 A）。
	// 位置环：100 Hz 执行（分频 100），kp = 8 → 1 rad 误差给 8 rad/s 速度给定
	// （原 kp = 0.5 时 1 rad 只给 0.5 rad/s、摩擦残差 0.39 rad）；ki = 8 消掉摩擦静差。
	PosVelCurrCascadeControllerParam {
		current_d_loop_pid_param: PIDControllerParam {
			kp: 1.0,
			ki: 600.0,
			kd: 0.0,
			output_limit: Some(12.0),
			integral_limit: Some(8.0),
		},
		current_q_loop_pid_param: PIDControllerParam {
			kp: 1.0,
			ki: 600.0,
			kd: 0.0,
			output_limit: Some(12.0),
			integral_limit: Some(8.0),
		},
		velocity_loop_pid_param: PIDControllerParam {
			kp: 0.02,
			ki: 1.0,
			kd: 0.0,
			output_limit: Some(2.0),
			integral_limit: Some(2.0),
		},
		position_loop_pid_param: PIDControllerParam {
			kp: 8.0,
			ki: 8.0,
			kd: 0.0,
			output_limit: Some(20.0),
			integral_limit: None,
		},
		output_limiter: TripleLoopOutputLimiter {
			max_torque_current: Some(2.0),
			max_current: Some(2.0),
			max_velocity: Some(100.0),
			max_position_error: Some(PI),
		},
		// 速度环 1 kHz（电流环 10 kHz，位置环 100 Hz）
		loop_dividers: LoopDividers {
			current: 1,
			velocity: 10,
			position: 100,
		},
	}
}

/// 编码器测速。
///
/// 4000 线编码器 1 计数 = 0.00157 rad，10 kHz 控制周期下逐拍差分量化台阶达
/// 15.7 rad/s，噪声只能靠 50 ms 低通压住，而 50 ms 相位滞后会把速度环 / 位置环拖垮
/// （实测位置环 1 rad 阶跃 4 s 只走一半、还留 0.39 rad 静差）。
/// 这里按速度环速率做窗口差分（每 10 拍 = 1 ms 一次，量化 → 0.79 rad/s），再配 1 ms
/// 轻滤波；两次更新之间输出保持不变。一个窗口都还没走完时不输出（避免拿 0 当上一次角度）。
pub struct EncoderVelocityEstimator {
	lpf: LowPass1Pole,
	div: FrequencyDivider,
	dt_sum: f32,
	prev: f32,
	velocity: f32,
	primed: bool,
}

impl EncoderVelocityEstimator {
	/// `div`：窗口分频（与速度环分频一致，10 kHz / 10 = 1 kHz）
	pub fn new(div: u32, lpf_tf: f32) -> Self {
		Self {
			lpf: LowPass1Pole::new(LowPass1PoleParam { tf: lpf_tf }),
			div: FrequencyDivider::new(div),
			dt_sum: 0.0,
			prev: 0.0,
			velocity: 0.0,
			primed: false,
		}
	}

	/// 每个控制周期调用一次，返回机械角速度 /(rad/s)
	pub fn update(&mut self, position: f32, dt: f32) -> f32 {
		self.dt_sum += dt;
		if self.div.tick() {
			if self.primed && self.dt_sum > 0.0 {
				let raw = Angle::diff(position, self.prev) / self.dt_sum;
				self.lpf.set_input(raw);
				self.lpf.update(self.dt_sum);
				self.velocity = self.lpf.output();
			}
			self.prev = position;
			self.dt_sum = 0.0;
			self.primed = true;
		}
		self.velocity
	}
}

/// 标定结果
pub struct MotorBringup {
	pub motor_param: MotorParam,
	pub zero_position_angle: f32,
}

/// 电流零偏 + 电机参数标定（对齐 / 相序 / 编码器零位 / Rs / Ls / 磁链）
pub async fn calibrate(
	pmsm_motor: &mut PmsmMotor42JSF840AS10008<'static, TIM1>,
	optical_electricity_encoder: &EncoderSensor,
	triple_shunt_current_sensor: &mut TripleShuntCurrentSensorAmc1200sdubr<'static, ADC1>,
) -> MotorBringup {
	// part 1. current sensor init
	let (offset_iu, offset_iv, offset_iw) =
		triple_shunt_current_sensor.calibrate(SampleTime::CYCLES8_5, 1000);
	info!(
		"Current offsets: iu: {}, iv: {}, iw: {}",
		offset_iu, offset_iv, offset_iw
	);

	// 零偏校好后，后面的采样全部走 TIM1_TRGO2 触发的注入序列（与 PWM 同步、固定在
	// 零矢量中心）；标定期间再关掉相电流低通，让 Ls 辨识拿到的 di/dt 不带滤波器相位滞后。
	if !triple_shunt_current_sensor.enable_synchronized_sampling(SampleTime::CYCLES8_5) {
		info!("TIM1_TRGO2 没触发到 ADC，仍用软件触发采样");
	}
	triple_shunt_current_sensor.set_filter_enabled(false);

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
		dead_time_voltage: DEAD_TIME_VOLTAGE,
		..Default::default()
	});
	let mut velocity_estimator = EncoderVelocityEstimator::new(10, 0.001);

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
		let velocity_meas = velocity_estimator.update(position_meas, dt);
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
	// 标定结束，恢复正常控制用的相电流低通
	triple_shunt_current_sensor.set_filter_enabled(true);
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

	MotorBringup {
		motor_param,
		zero_position_angle: calibration.zero_position_angle,
	}
}
