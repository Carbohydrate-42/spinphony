use spinphony::control::initial_position_detector::InitialPositionDetectorParam;
use spinphony::control::initial_position_detector_sensorless_velocity::{
	InitialPositionDetectorSensorlessVelocity, InitialPositionDetectorSensorlessVelocityInput,
	InitialPositionDetectorSensorlessVelocityParam,
	InitialPositionDetectorSensorlessVelocityState,
};
use spinphony::control::open_loop_velocity::{
	OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use spinphony::control::pid_controller::{PIDController, PIDControllerParam};
use spinphony::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerParam, TripleLoopOutputLimiter,
};
use spinphony::control::voltage_frequency_launcher::{
	VoltageFrequencyLauncher, VoltageFrequencyLauncherParam,
};
use spinphony::control::voltage_frequency_launcher_sensorless_velocity::{
	SensorlessVelocityParam, SensorlessVelocityState, VoltageFrequencyLauncherSensorlessVelocity,
	VoltageFrequencyLauncherSensorlessVelocityInput,
	VoltageFrequencyLauncherSensorlessVelocityParam,
};
use spinphony::core::system::{ResetableSystem, System};
use spinphony::filter::low_pass_1_pole::{LowPass1Pole, LowPass1PoleParam};
use spinphony::filter::rate_limiter::{RateLimiter, RateLimiterParam};

fn assert_close(actual: f32, expected: f32, eps: f32) {
	assert!(
		(actual - expected).abs() <= eps,
		"expected {expected}, got {actual} (eps {eps})"
	);
}

#[test]
fn pid_first_update_has_no_derivative_spike() {
	let mut pid = PIDController::new(PIDControllerParam {
		kp: 0.0,
		ki: 0.0,
		kd: 1.0,
		output_limit: None,
		integral_limit: None,
	});

	pid.set_input(10.0);
	pid.update(0.01);
	assert_close(pid.output(), 0.0, 1e-6);

	pid.set_input(10.0);
	pid.update(0.01);
	assert_close(pid.output(), 0.0, 1e-6);

	pid.set_input(11.0);
	pid.update(0.01);
	assert_close(pid.output(), 100.0, 1e-3);
}

#[test]
fn pid_integral_limit_limits_integral_term() {
	let mut pid = PIDController::new(PIDControllerParam {
		kp: 0.0,
		ki: 10.0,
		kd: 0.0,
		output_limit: None,
		integral_limit: Some(2.0),
	});

	pid.set_input(1.0);
	for _ in 0..1000 {
		pid.update(0.1);
	}

	assert_close(pid.output(), 2.0, 1e-3);
}

#[test]
fn pid_reset_clears_integral_and_derivative_state() {
	let mut pid = PIDController::new(PIDControllerParam {
		kp: 0.0,
		ki: 10.0,
		kd: 1.0,
		output_limit: None,
		integral_limit: None,
	});
	pid.set_input(1.0);
	pid.update(0.1);
	pid.update(0.1);
	assert!(pid.output() != 0.0);

	pid.reset();
	assert_close(pid.output(), 0.0, 1e-6);

	pid.set_input(1.0);
	pid.update(0.1);
	assert_close(pid.output(), 1.0, 1e-4);
}

#[test]
fn low_pass_1_pole_uses_exact_discretization() {
	let mut lpf = LowPass1Pole::new(LowPass1PoleParam { tf: 0.01 });
	lpf.set_input(1.0);
	lpf.update(0.01);
	assert_close(lpf.output(), 0.5, 1e-6);
}

#[test]
fn control_limit_clamps_position_velocity_and_current() {
	let limiter = TripleLoopOutputLimiter {
		max_torque_current: Some(0.5),
		max_current: Some(1.0),
		max_velocity: Some(10.0),
		max_position_error: Some(0.5),
	};

	assert_close(limiter.limit_position_error(2.0), 0.5, 1e-6);
	assert_close(limiter.limit_position_error(-2.0), -0.5, 1e-6);
	assert_close(limiter.limit_velocity(20.0), 10.0, 1e-6);
	assert_close(limiter.limit_velocity(-20.0), -10.0, 1e-6);

	let (id, iq) = limiter.limit_current(0.0, 2.0);
	assert_close(id, 0.0, 1e-6);
	assert_close(iq, 0.5, 1e-6);

	let (id, iq) = limiter.limit_current(3.0, 4.0);
	assert!(iq <= 0.5 + 1e-6);
	assert!((id * id + iq * iq).sqrt() <= 1.0 + 1e-5);
}

#[test]
fn cascade_controller_applies_unified_limits() {
	let mut controller = PosVelCurrCascadeController::new(PosVelCurrCascadeControllerParam {
		current_d_loop_pid_param: PIDControllerParam {
			kp: 1.0,
			..Default::default()
		},
		current_q_loop_pid_param: PIDControllerParam {
			kp: 1.0,
			..Default::default()
		},
		output_limiter: TripleLoopOutputLimiter {
			max_torque_current: Some(0.3),
			max_current: Some(0.5),
			..Default::default()
		},
		..Default::default()
	});
	controller.set_mode(CascadeMode::Current);
	controller.set_input(PosVelCurrCascadeControllerInput {
		current_d_ref: 10.0,
		current_q_ref: 10.0,
		..Default::default()
	});
	controller.update(0.001);

	let output = controller.output();
	assert!(output.uq <= 0.3 + 1e-6);
	assert!((output.ud * output.ud + output.uq * output.uq).sqrt() <= 0.5 + 1e-4);
}

#[test]
fn rate_limiter_limits_input_rate_and_resets() {
	let mut limiter = RateLimiter::new(RateLimiterParam {
		max_rate: Some(10.0),
	});
	limiter.set_input(5.0);
	limiter.update(0.1);
	assert_close(limiter.output(), 1.0, 1e-6);
	limiter.update(0.1);
	assert_close(limiter.output(), 2.0, 1e-6);

	limiter.reset();
	assert_close(limiter.output(), 0.0, 1e-6);
	limiter.set_input(5.0);
	limiter.update(0.1);
	assert_close(limiter.output(), 1.0, 1e-6);

	let mut unbounded = RateLimiter::new(RateLimiterParam { max_rate: None });
	unbounded.set_input(5.0);
	unbounded.update(0.1);
	assert_close(unbounded.output(), 5.0, 1e-6);
}

#[test]
fn voltage_frequency_launcher_ramps_and_handles_zero_ramp_time() {
	let mut launcher = VoltageFrequencyLauncher::new(VoltageFrequencyLauncherParam {
		velocity_start: 0.0,
		velocity_end: 10.0,
		ramp_time: 1.0,
		v_f_ratio: 0.5,
	});
	launcher.launch();

	for _ in 0..200 {
		launcher.set_input(());
		launcher.update(0.01);
	}

	assert!(launcher.finished());
	let output = launcher.output();
	assert_close(output.velocity, 10.0, 1e-3);
	assert_close(output.uq, 5.0, 1e-3);

	let mut zero_ramp = VoltageFrequencyLauncher::new(VoltageFrequencyLauncherParam {
		velocity_start: 0.0,
		velocity_end: 10.0,
		ramp_time: 0.0,
		v_f_ratio: 0.5,
	});
	zero_ramp.launch();
	zero_ramp.update(0.01);
	let output = zero_ramp.output();
	assert!(output.velocity.is_finite());
	assert!(output.uq.is_finite());
}

#[test]
fn open_loop_velocity_integrates_electrical_angle() {
	let mut drive = OpenLoopVelocity::new(OpenLoopVelocityParam { pole_pairs: 2 });
	drive.set_input(OpenLoopVelocityInput {
		velocity_ref: 10.0,
		voltage_ref: 5.0,
	});
	drive.update(0.1);

	let out = drive.output();
	assert_close(out.ud, 0.0, 1e-6);
	assert_close(out.uq, 5.0, 1e-6);
	assert_close(out.theta, 2.0, 1e-5);
}

fn sensorless_velocity_controller() -> VoltageFrequencyLauncherSensorlessVelocity {
	VoltageFrequencyLauncherSensorlessVelocity::new(
		4,
		VoltageFrequencyLauncherSensorlessVelocityParam {
			cascade_controller_param: Default::default(),
			voltage_frequency_launcher_param: VoltageFrequencyLauncherParam {
				velocity_start: 0.0,
				velocity_end: 0.0,
				ramp_time: 0.0,
				v_f_ratio: 0.0,
			},
			sensorless_velocity_param: SensorlessVelocityParam {
				theta_err_limit: 0.05,
				uq_err_limit: 0.005,
				blend_time: 0.1,
			},
		},
	)
}

#[test]
fn sensorless_velocity_enters_closed_loop() {
	let mut sensorless = sensorless_velocity_controller();

	sensorless.set_input(VoltageFrequencyLauncherSensorlessVelocityInput {
		position_meas: 0.0,
		velocity_ref: 0.0,
		velocity_meas: 0.0,
		current_d_meas: 0.0,
		current_q_meas: 0.0,
	});
	sensorless.update(0.01);
	assert_eq!(sensorless.output().state, SensorlessVelocityState::Transition);

	for _ in 0..20 {
		sensorless.update(0.01);
	}
	assert_eq!(sensorless.output().state, SensorlessVelocityState::ClosedLoop);
}

#[test]
fn sensorless_velocity_reset_returns_to_open_loop() {
	let mut sensorless = sensorless_velocity_controller();

	sensorless.set_input(VoltageFrequencyLauncherSensorlessVelocityInput {
		position_meas: 0.0,
		velocity_ref: 0.0,
		velocity_meas: 0.0,
		current_d_meas: 0.0,
		current_q_meas: 0.0,
	});
	sensorless.update(0.01);
	assert_eq!(sensorless.output().state, SensorlessVelocityState::Transition);

	sensorless.reset();
	let output = sensorless.output();
	assert_eq!(output.state, SensorlessVelocityState::OpenLoop);
	assert_close(output.uq, 0.0, 1e-6);
	assert_close(output.theta, 0.0, 1e-6);
}

fn ipd_sensorless_controller() -> InitialPositionDetectorSensorlessVelocity {
	InitialPositionDetectorSensorlessVelocity::new(
		4,
		InitialPositionDetectorSensorlessVelocityParam {
			cascade_controller_param: Default::default(),
			initial_position_detector_param: InitialPositionDetectorParam {
				pulse_voltage: 1.0,
				pulse_time: 1e-3,
				decay_time: 1e-3,
				sample_count: 3,
				..Default::default()
			},
			sensorless_velocity_param: SensorlessVelocityParam {
				theta_err_limit: 0.05,
				uq_err_limit: 0.005,
				blend_time: 0.1,
			},
			open_loop_voltage: 0.0,
			open_loop_velocity_start: 0.0,
			open_loop_velocity_end: 0.0,
			open_loop_ramp_time: 0.0,
		},
	)
}

#[test]
fn ipd_sensorless_velocity_enters_closed_loop() {
	let mut controller = ipd_sensorless_controller();
	controller.set_input(InitialPositionDetectorSensorlessVelocityInput {
		position_meas: 0.0,
		velocity_ref: 0.0,
		velocity_meas: 0.0,
		current_d_meas: 0.0,
		current_q_meas: 0.0,
	});
	assert_eq!(
		controller.state(),
		InitialPositionDetectorSensorlessVelocityState::InitialPosition
	);

	// 零电流下 IPD 很快结束；期间输出应为脉冲电压请求
	let mut saw_pulse = false;
	for _ in 0..20 {
		controller.update(0.01);
		let output = controller.output();
		if output.state == InitialPositionDetectorSensorlessVelocityState::InitialPosition
			&& output.ud > 0.0
		{
			saw_pulse = true;
		}
		if controller.state() != InitialPositionDetectorSensorlessVelocityState::InitialPosition {
			break;
		}
	}
	assert!(saw_pulse);
	assert_eq!(
		controller.state(),
		InitialPositionDetectorSensorlessVelocityState::OpenLoop
	);

	controller.update(0.01);
	assert_eq!(
		controller.state(),
		InitialPositionDetectorSensorlessVelocityState::Transition
	);

	for _ in 0..20 {
		controller.update(0.01);
	}
	assert_eq!(
		controller.state(),
		InitialPositionDetectorSensorlessVelocityState::ClosedLoop
	);
	let output = controller.output();
	assert!(output.ud.is_finite() && output.uq.is_finite() && output.theta.is_finite());
}

#[test]
fn ipd_sensorless_velocity_reset_returns_to_initial_position() {
	let mut controller = ipd_sensorless_controller();
	controller.set_input(InitialPositionDetectorSensorlessVelocityInput {
		position_meas: 0.0,
		velocity_ref: 0.0,
		velocity_meas: 0.0,
		current_d_meas: 0.0,
		current_q_meas: 0.0,
	});
	for _ in 0..20 {
		controller.update(0.01);
		if controller.state() != InitialPositionDetectorSensorlessVelocityState::InitialPosition {
			break;
		}
	}
	controller.update(0.01);
	assert_eq!(
		controller.state(),
		InitialPositionDetectorSensorlessVelocityState::Transition
	);

	controller.reset();
	let output = controller.output();
	assert_eq!(
		controller.state(),
		InitialPositionDetectorSensorlessVelocityState::InitialPosition
	);
	assert_eq!(
		output.state,
		InitialPositionDetectorSensorlessVelocityState::InitialPosition
	);
	assert_close(output.ud, 0.0, 1e-6);
	assert_close(output.uq, 0.0, 1e-6);
	assert_close(output.theta, 0.0, 1e-6);
}
