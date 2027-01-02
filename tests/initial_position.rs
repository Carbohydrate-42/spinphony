use spinphony::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use spinphony::control::initial_position_detect_launcher::{
	InitialPositionDetector, InitialPositionDetectorInput, InitialPositionDetectorParam,
	InitialPositionStage,
};
use spinphony::control::sensorless_velocity::{
	IpdStartupParam, SensorlessStartupParam, SensorlessSwitchParam, SensorlessVelocity,
	SensorlessVelocityInput, SensorlessVelocityParam, SensorlessVelocityState,
};
use spinphony::control::interpolation_1d::{InterpolationShape, Interpolation1DParam};
use spinphony::core::system::{ResetableSystem, System};
use spinphony::domain::MotorParam;
use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::math::voltage_modulator::VoltageModulator;

fn assert_close(actual: f32, expected: f32, eps: f32) {
	assert!(
		(actual - expected).abs() <= eps,
		"expected {expected}, got {actual} (eps {eps})"
	);
}

/// 静止转子下的简化凸极 RL 模型，仅用于验证 IPD 脉冲拟合 / 极性判断逻辑。
struct SalientRlStandstill {
	rs: f32,
	ld: f32,
	lq: f32,
	theta_rotor: f32,
	pulse_voltage: f32,
	i_d: f32,
	i_q: f32,
}

impl SalientRlStandstill {
	fn new(theta_rotor: f32) -> Self {
		Self {
			rs: 0.5,
			ld: 0.5e-3,
			lq: 0.8e-3,
			theta_rotor,
			pulse_voltage: 1.0,
			i_d: 0.0,
			i_q: 0.0,
		}
	}

	fn step(&mut self, dt: f32, ua: f32, ub: f32, uc: f32) {
		let mean = (ua + ub + uc) / 3.0;
		let (alpha, beta) =
			CoordinateTransform::clarke(ua - mean, ub - mean, uc - mean);
		let (u_d, u_q) = CoordinateTransform::park(alpha, beta, self.theta_rotor);

		// 磁化方向饱和：+d 方向电感略低，用于区分 N / S 极
		let ld_effect = self.ld * (1.0 - 0.15 * (u_d / self.pulse_voltage));

		let substeps = 10;
		let h = dt / substeps as f32;
		for _ in 0..substeps {
			self.i_d += h * (u_d - self.rs * self.i_d) / ld_effect;
			self.i_q += h * (u_q - self.rs * self.i_q) / self.lq;
		}
	}

	/// 电流矢量幅值 /A：dq 坐标旋转不变，IPD 只用幅值。
	fn current_magnitude(&self) -> f32 {
		(self.i_d * self.i_d + self.i_q * self.i_q).sqrt()
	}
}

fn motor_param() -> MotorParam {
	MotorParam {
		pole_pairs: 4,
		rs: 0.5,
		ls: 0.5e-3,
		flux_linkage: 0.01,
		rated_current: 2.0,
		max_current: 3.0,
		max_velocity: 100.0,
		max_temperature: 80.0,
		nominal_bus_voltage: 24.0,
		min_bus_voltage: 18.0,
		max_bus_voltage: 30.0,
	}
}

/// 推进一个控制周期：检测器电流反馈 → 输出 dq 电压请求 → `VoltageModulator` 调制 → 驱动对象模型。
fn step_ipd(
	detector: &mut InitialPositionDetector,
	plant: &mut SalientRlStandstill,
	modulator: &VoltageModulator,
	dt: f32,
) {
	detector.set_input(InitialPositionDetectorInput {
		current_d: plant.current_magnitude(),
		current_q: 0.0,
	});
	detector.update(dt);

	let output = detector.output();
	let (ua, ub, uc) = modulator.svpwm_with_vbus_bias(output.ud, output.uq, output.theta);
	plant.step(dt, ua, ub, uc);
}

fn ipd_param() -> InitialPositionDetectorParam {
	InitialPositionDetectorParam {
		motor: motor_param(),
		pulse_voltage: 1.0,
		pulse_time: 0.002,
		decay_time: 0.004,
		sample_count: 6,
		invert_polarity: false,
	}
}

fn run_ipd(theta_rotor: f32) -> f32 {
	let mut detector = InitialPositionDetector::new(ipd_param());
	let mut plant = SalientRlStandstill::new(theta_rotor);
	let modulator = VoltageModulator::new(motor_param().nominal_bus_voltage);

	let dt = 1e-4;
	let mut steps = 0;
	while !detector.is_done() && steps < 5000 {
		step_ipd(&mut detector, &mut plant, &modulator, dt);
		steps += 1;
	}

	assert_eq!(detector.stage(), InitialPositionStage::Done);
	detector.electrical_angle().unwrap()
}

#[test]
fn initial_position_detector_finds_rotor_angle() {
	for theta_rotor in [0.4, 2.2, -1.5, 3.0] {
		let detected = run_ipd(theta_rotor);
		let error = Angle::diff(detected, theta_rotor).abs();
		assert!(
			error < 0.25,
			"theta_rotor = {theta_rotor}, detected = {detected}, error = {error}"
		);
	}
}

#[test]
fn initial_position_detector_reset_clears_result() {
	let mut detector = InitialPositionDetector::new(ipd_param());
	let mut plant = SalientRlStandstill::new(0.7);
	let modulator = VoltageModulator::new(motor_param().nominal_bus_voltage);

	let dt = 1e-4;
	for _ in 0..500 {
		step_ipd(&mut detector, &mut plant, &modulator, dt);
		if detector.is_done() {
			break;
		}
	}
	assert!(detector.is_done());
	assert_close(detector.electrical_angle().unwrap(), 0.7, 0.25);

	detector.reset();
	assert!(!detector.is_done());
	assert_eq!(detector.stage(), InitialPositionStage::Decay);
	assert!(detector.electrical_angle().is_none());
}

#[test]
fn initial_position_detector_handles_negative_angle_wrap() {
	let theta_rotor = -2.8;
	let detected = run_ipd(theta_rotor);
	assert!(
		Angle::diff(detected, theta_rotor).abs() < 0.25,
		"theta_rotor = {theta_rotor}, detected = {detected}"
	);
}

#[test]
fn ipd_sensorless_value_starts_from_detected_angle() {
	let theta_rotor = 1.1;
	let motor = motor_param();

	let param = SensorlessVelocityParam {
		pole_pairs: motor.pole_pairs,
		cascade_controller_param: Default::default(),
		startup: SensorlessStartupParam::Ipd(IpdStartupParam {
			initial_position_detector_param: ipd_param(),
			launcher: VoltageFrequencyLauncherParam {
				trajectory: Interpolation1DParam {
					value_start: 0.0,
					value_end: 0.0,
					// 斜坡未走完 -> 不会马上切闭环，便于断言开环阶段从 IPD 角度起步
					duration: 1.0,
					shape: InterpolationShape::Linear,
				},
				v_f_ratio: 0.0,
				voltage_boost: 1.0,
			},
		}),
		switch_param: SensorlessSwitchParam {
			velocity_err_limit: 0.05,
			switch_filter_tf: 0.0,
			handover_id_ramp_time: 0.0,
		},
	};
	let mut controller = SensorlessVelocity::new(param);
	let mut plant = SalientRlStandstill::new(theta_rotor);
	let modulator = VoltageModulator::new(motor.nominal_bus_voltage);

	let dt = 1e-4;
	let mut finished_ipd = false;
	for _ in 0..5000 {
		controller.set_input(SensorlessVelocityInput {
			position_meas: 0.0,
			velocity_ref: 0.0,
			velocity_meas: 0.0,
			current_d_meas: plant.current_magnitude(),
			current_q_meas: 0.0,
		});
		controller.update(dt);
		let output = controller.output();
		let (ua, ub, uc) = modulator.svpwm_with_vbus_bias(output.ud, output.uq, output.theta);
		plant.step(dt, ua, ub, uc);

		if controller.state() != SensorlessVelocityState::InitialPosition {
			finished_ipd = true;
			break;
		}
	}
	assert!(finished_ipd);
	assert_eq!(
		controller.state(),
		SensorlessVelocityState::OpenLoop
	);

	// 开环第一拍：电压矢量应从 IPD 检测到的电角度开始
	controller.set_input(SensorlessVelocityInput {
		position_meas: 0.0,
		velocity_ref: 0.0,
		velocity_meas: 0.0,
		current_d_meas: plant.current_magnitude(),
		current_q_meas: 0.0,
	});
	controller.update(dt);
	let output = controller.output();
	assert_eq!(
		controller.state(),
		SensorlessVelocityState::OpenLoop
	);
	assert!(
		Angle::diff(output.theta, theta_rotor).abs() < 0.25,
		"theta_rotor = {theta_rotor}, output.theta = {}",
		output.theta
	);
	assert_close(output.uq, 1.0, 1e-6);
}
