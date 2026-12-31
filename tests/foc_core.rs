use core::f32::consts::PI;

use spinphony::control::pid_controller::{PIDController, PIDControllerParam};
use spinphony::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerParam, TripleLoopOutputLimiter,
};
use spinphony::control::open_loop_velocity::{
	OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use spinphony::control::voltage_frequency_launcher::{
	VoltageFrequencyLauncher, VoltageFrequencyLauncherParam,
};
use spinphony::control::voltage_frequency_launcher_sensorless_velocity::{
	SensorlessVelocityParam, SensorlessVelocityState, VoltageFrequencyLauncherSensorlessVelocity,
	VoltageFrequencyLauncherSensorlessVelocityInput,
	VoltageFrequencyLauncherSensorlessVelocityParam,
};
use spinphony::core::system::System;
use spinphony::filter::low_pass_1_pole::{LowPass1Pole, LowPass1PoleParam};
use spinphony::filter::rate_limiter::{RateLimiter, RateLimiterParam};
use spinphony::math::angle::Angle;
use spinphony::math::transforms::CoordinateTransform;
use spinphony::math::modulator::Modulator;
use spinphony::domain::{
	Command, Measurement, MotorFault, MotorLifecycle, MotorLifecycleControl, MotorParam,
	MotorTransitionError, MotorWarning, ProtectionParam,
};
use spinphony::motor_runner::{
	MotorControlMode, MotorRunner, MotorRunnerModeParam, MotorRunnerParam,
};

fn assert_close(actual: f32, expected: f32, eps: f32) {
	assert!(
		(actual - expected).abs() <= eps,
		"expected {expected}, got {actual} (eps {eps})"
	);
}

/// 测试用电机 / 板级参数。
fn test_motor(pole_pairs: u8, nominal_bus_voltage: f32) -> MotorParam {
	MotorParam {
		pole_pairs,
		rs: 0.5,
		ls: 0.5e-3,
		flux_linkage: 0.01,
		rated_current: 1.0,
		max_current: 2.0,
		max_velocity: 100.0,
		max_temperature: 80.0,
		nominal_bus_voltage,
		min_bus_voltage: nominal_bus_voltage * 0.75,
		max_bus_voltage: nominal_bus_voltage * 1.25,
	}
}

#[test]
fn angle_wrapping_works() {
	assert_close(Angle::wrap_to_pi(0.1), 0.1, 1e-6);
	assert_close(Angle::wrap_to_pi(3.0 * PI), -PI, 1e-5);
	assert_close(Angle::wrap_to_pi(-3.0 * PI), -PI, 1e-5);
	assert_close(Angle::diff(0.1, 2.0 * PI - 0.1), 0.2, 1e-5);
	assert_close(Angle::wrap_to_0_to_2pi(-PI / 2.0), 1.5 * PI, 1e-5);
	assert_close(Angle::wrap_to_0_to_2pi(2.0 * PI), 0.0, 1e-5);
}

#[test]
fn transform_roundtrip_matches_input() {
	let (a, b, c) = (0.6, -0.2, -0.4);

	let (alpha, beta) = CoordinateTransform::clarke(a, b, c);
	let (a2, b2, c2) = CoordinateTransform::inverse_clarke(alpha, beta);
	assert_close(a2, a, 1e-6);
	assert_close(b2, b, 1e-6);
	assert_close(c2, c, 1e-6);

	let theta = 0.7;
	let (d, q) = CoordinateTransform::park(alpha, beta, theta);
	let (alpha2, beta2) = CoordinateTransform::inverse_park(d, q, theta);
	assert_close(alpha2, alpha, 1e-6);
	assert_close(beta2, beta, 1e-6);
}

#[test]
fn spwm_applies_vbus_bias_once() {
	let vbus = 24.0;
	let m = Modulator::new(vbus);
	let (ua, ub, uc) = m.spwm(1.0, 0.0, 0.0);

	// centered phase voltages are (1.0, -0.5, -0.5), plus vbus / 2
	assert_close(ua, 13.0, 1e-4);
	assert_close(ub, 11.5, 1e-4);
	assert_close(uc, 11.5, 1e-4);
}

#[test]
fn modulator_set_vbus_updates_bias_and_validates() {
	let mut m = Modulator::new(24.0);
	let (ua, ub, uc) = m.svpwm_with_vbus_bias(0.0, 0.0, 0.0);
	assert_close(ua, 12.0, 1e-4);
	assert_close(ub, 12.0, 1e-4);
	assert_close(uc, 12.0, 1e-4);

	m.set_vbus(12.0);
	let (ua, ub, uc) = m.svpwm_with_vbus_bias(0.0, 0.0, 0.0);
	assert_close(ua, 6.0, 1e-4);
	assert_close(ub, 6.0, 1e-4);
	assert_close(uc, 6.0, 1e-4);

	m.set_vbus(0.0);
	m.set_vbus(f32::NAN);
	assert_close(m.vbus(), 12.0, 1e-6);
}

#[test]
fn svpwm_classic_matches_min_max_and_stays_in_range() {
	let vbus = 24.0;
	let m = Modulator::new(vbus);

	let samples = [
		(0.0, 0.0),
		(5.0, 0.0),
		(0.0, 5.0),
		(5.0, 3.0),
		(-5.0, 1.0),
	];

	for (ud, uq) in samples {
		for theta in [0.0, 0.3, PI / 2.0, 2.0 * PI / 3.0, -1.1] {
			let a = m.svpwm_with_vbus_bias(ud, uq, theta);
			let b = m.svpwm_classic(ud, uq, theta);

			for v in [a.0, a.1, a.2, b.0, b.1, b.2] {
				assert!(v.is_finite());
				assert!((0.0..=vbus).contains(&v), "phase voltage {v} out of range");
			}

			assert_close(a.0, b.0, 1e-3);
			assert_close(a.1, b.1, 1e-3);
			assert_close(a.2, b.2, 1e-3);
		}
	}
}

#[test]
fn svpwm_clamps_reference_magnitude() {
	let vbus = 24.0;
	let m = Modulator::new(vbus);
	let (ua, ub, uc) = m.svpwm(100.0, 0.0, 0.0);

	for v in [ua, ub, uc] {
		assert!(v.is_finite());
		assert!(v.abs() <= vbus * 0.5 + 1e-3);
	}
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
fn motor_runner_uses_measured_bus_voltage() {
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(7, 24.0),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	assert_close(mc.bus_voltage(), 24.0, 1e-6);

	mc.update(0.001);
	let (ua, _, _) = mc.output();
	assert_close(ua, 12.0, 1e-4);

	let mut measurement = nominal_measurement();
	measurement.bus_voltage = 12.0;
	mc.set_measurement(measurement);
	mc.update(0.001);
	assert_close(mc.bus_voltage(), 12.0, 1e-6);
	let (ua, ub, uc) = mc.output();
	assert_close(ua, 6.0, 1e-4);
	assert_close(ub, 6.0, 1e-4);
	assert_close(uc, 6.0, 1e-4);

	measurement.bus_voltage = 0.0;
	mc.set_measurement(measurement);
	mc.update(0.001);
	assert_close(mc.bus_voltage(), 12.0, 1e-6);
	measurement.bus_voltage = 12.0;
	mc.set_measurement(measurement);

	mc.set_command(Command::for_open_loop_velocity(10.0, 10.0));
	assert!(mc.start().is_ok());
	mc.update(0.001);
	for v in [mc.output().0, mc.output().1, mc.output().2] {
		assert!(v.is_finite());
		assert!((0.0..=12.0).contains(&v));
	}
}

#[test]
fn motor_runner_open_loop_produces_valid_duties() {
	let vbus = 24.0;
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(7, vbus),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});

	mc.set_command(Command::for_open_loop_velocity(5.0, 10.0));
	assert!(mc.start().is_ok());
	mc.update(0.001);

	let (ua, ub, uc) = mc.output();
	for v in [ua, ub, uc] {
		assert!(v.is_finite());
		assert!((0.0..=vbus).contains(&v));
	}
}

#[test]
fn motor_runner_switches_mode_with_mode_specific_param() {
	let vbus = 24.0;
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(4, vbus),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	assert_eq!(mc.mode(), MotorControlMode::OpenLoopVelocity);

	assert!(mc
		.set_mode(MotorRunnerModeParam::Velocity(
			PosVelCurrCascadeControllerParam::default(),
		))
		.is_ok());
	assert_eq!(mc.mode(), MotorControlMode::Velocity);

	mc.set_command(Command::for_velocity(1.0));
	mc.set_measurement(Measurement::default());
	assert!(mc.start().is_ok());
	mc.update(0.001);

	let (ua, ub, uc) = mc.output();
	for v in [ua, ub, uc] {
		assert!(v.is_finite());
		assert!((0.0..=vbus).contains(&v));
	}
}

#[test]
fn motor_runner_sensorless_mode_uses_mode_specific_param() {
	let vbus = 24.0;
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(4, vbus),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::VoltageFrequencyLauncherSensorlessVelocity(Default::default()),
	});
	assert_eq!(
		mc.mode(),
		MotorControlMode::VoltageFrequencyLauncherSensorlessVelocity
	);

	mc.set_command(Command::for_velocity(1.0));
	mc.set_measurement(Measurement::default());
	assert!(mc.start().is_ok());
	mc.update(0.001);

	let (ua, ub, uc) = mc.output();
	for v in [ua, ub, uc] {
		assert!(v.is_finite());
		assert!((0.0..=vbus).contains(&v));
	}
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

#[test]
fn motor_runner_stop_holds_zero_voltage_until_start() {
	let vbus = 24.0;
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(7, vbus),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	mc.set_command(Command::for_open_loop_velocity(5.0, 10.0));
	assert!(mc.start().is_ok());
	mc.update(0.001);
	assert!(!mc.is_stopped());

	mc.stop();
	assert!(mc.is_stopped());
	let stopped_output = mc.output();
	assert_close(stopped_output.0, vbus * 0.5, 1e-4);
	assert_close(stopped_output.1, vbus * 0.5, 1e-4);
	assert_close(stopped_output.2, vbus * 0.5, 1e-4);

	mc.update(0.1);
	assert_eq!(mc.output(), stopped_output);

	assert!(mc.start().is_ok());
	assert!(!mc.is_stopped());
	mc.update(0.001);
}

#[test]
fn motor_runner_voltage_slew_limits_start_and_restart() {
	let vbus = 24.0;
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(7, vbus),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: Some(100.0),
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	mc.set_command(Command::for_open_loop_velocity(5.0, 10.0));
	assert!(mc.start().is_ok());

	mc.update(0.001);
	assert_close(mc.state.park_result.1, 0.1, 1e-4);
	mc.update(0.001);
	assert_close(mc.state.park_result.1, 0.2, 1e-4);

	for _ in 0..60 {
		mc.update(0.001);
	}
	assert_close(mc.state.park_result.1, 5.0, 1e-3);

	mc.stop();
	assert_eq!(mc.state.park_result, (0.0, 0.0, 0.0));
	assert!(mc.start().is_ok());
	mc.update(0.001);
	assert_close(mc.state.park_result.1, 0.1, 1e-4);
}

#[test]
fn motor_runner_stop_resets_active_mode_state() {
	let vbus = 24.0;
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(7, vbus),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	mc.set_command(Command::for_open_loop_velocity(5.0, 10.0));
	assert!(mc.start().is_ok());
	mc.update(0.001);
	assert_close(mc.state.park_result.2, 0.07, 1e-5);
	mc.update(0.001);
	assert_close(mc.state.park_result.2, 0.14, 1e-5);

	mc.stop();
	assert!(mc.start().is_ok());
	mc.update(0.001);
	assert_close(mc.state.park_result.2, 0.07, 1e-5);
}

#[test]
fn motor_runner_mode_switch_ramps_from_safe_output() {
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(4, 24.0),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: Some(100.0),
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	mc.set_command(Command::for_open_loop_velocity(5.0, 10.0));
	assert!(mc.start().is_ok());
	mc.update(0.001);
	assert_close(mc.state.park_result.1, 0.1, 1e-4);

	mc.stop();
	let mut cascade_param = PosVelCurrCascadeControllerParam::default();
	cascade_param.current_q_loop_pid_param = PIDControllerParam {
		kp: 1.0,
		..Default::default()
	};
	assert!(mc
		.set_mode(MotorRunnerModeParam::Current(cascade_param))
		.is_ok());
	assert!(mc.start().is_ok());
	mc.set_command(Command::for_current(5.0));
	mc.set_measurement(Measurement::default());
	mc.update(0.001);
	assert_close(mc.state.park_result.1, 0.1, 1e-4);
}

#[test]
fn motor_runner_reset_clears_state_and_keeps_zero_angle() {
	let vbus = 24.0;
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(7, vbus),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	mc.set_zero_position_angle(0.5);
	mc.set_command(Command::for_open_loop_velocity(5.0, 10.0));
	assert!(mc.start().is_ok());
	mc.update(0.001);

	mc.reset();
	assert_close(mc.get_zero_position_angle(), 0.5, 1e-6);
	let safe = (vbus * 0.5, vbus * 0.5, vbus * 0.5);
	assert_eq!(mc.output(), safe);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Idle);
	assert!(mc.is_stopped());
}

#[test]
fn motor_runner_lifecycle_align_run_fault_transitions() {
	let vbus = 24.0;
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(4, vbus),
		zero_position_angle: 0.0,
		align_voltage: 2.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});

	assert_eq!(mc.lifecycle(), MotorLifecycle::Idle);
	assert!(mc.is_stopped());
	let (ua, ub, uc) = mc.output();
	assert_close(ua, vbus * 0.5, 1e-4);
	assert_close(ub, vbus * 0.5, 1e-4);
	assert_close(uc, vbus * 0.5, 1e-4);

	assert!(mc.align().is_ok());
	assert_eq!(mc.lifecycle(), MotorLifecycle::Align);
	mc.update(0.001);
	assert_eq!(mc.state.park_result, (2.0, 0.0, 0.0));
	let (ua, ub, uc) = mc.output();
	for v in [ua, ub, uc] {
		assert!(v.is_finite());
		assert!((0.0..=vbus).contains(&v));
	}

	assert!(mc.start().is_ok());
	assert_eq!(mc.lifecycle(), MotorLifecycle::Run);
	assert!(mc.is_running());
	assert_eq!(mc.align(), Err(MotorTransitionError::InvalidState));
	mc.set_command(Command::for_open_loop_velocity(2.0, 10.0));
	mc.update(0.001);
	let telemetry = mc.telemetry();
	assert_eq!(telemetry.lifecycle, MotorLifecycle::Run);
	assert_eq!(telemetry.mode, MotorControlMode::OpenLoopVelocity);
	assert_eq!(telemetry.fault(), None);

	mc.stop();
	assert_eq!(mc.lifecycle(), MotorLifecycle::Idle);
	assert!(mc.is_stopped());

	assert!(mc.start().is_ok());
	mc.report_fault(MotorFault::OverCurrent);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Fault(MotorFault::OverCurrent));
	assert_eq!(mc.fault(), Some(MotorFault::OverCurrent));
	assert_eq!(
		mc.start(),
		Err(MotorTransitionError::FaultActive(MotorFault::OverCurrent))
	);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Fault(MotorFault::OverCurrent));

	let fault_output = mc.output();
	mc.update(0.001);
	assert_eq!(mc.output(), fault_output);

	assert!(mc.clear_fault().is_ok());
	assert_eq!(mc.lifecycle(), MotorLifecycle::Idle);
	assert_eq!(mc.fault(), None);
	assert_eq!(mc.clear_fault(), Err(MotorTransitionError::InvalidState));
}

fn protected_runner(protection: ProtectionParam) -> MotorRunner {
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(4, 24.0),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection,
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	assert!(mc.start().is_ok());
	mc
}

fn nominal_measurement() -> Measurement {
	Measurement {
		position: 0.0,
		velocity: 0.0,
		current_d: 0.0,
		current_q: 0.0,
		bus_voltage: 24.0,
		temperature: 25.0,
	}
}

#[test]
fn motor_runner_warning_and_fault_thresholds() {
	let protection = ProtectionParam {
		current_warning: Some(0.5),
		current_fault: Some(1.0),
		warning_hysteresis: 0.1,
		..Default::default()
	};
	let mut mc = protected_runner(protection);

	let mut measurement = nominal_measurement();
	measurement.current_q = 0.6;
	mc.set_measurement(measurement);
	mc.update(0.001);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Run);
	assert!(mc.warnings().contains(MotorWarning::OverCurrent));
	assert!(mc.telemetry().warnings.contains(MotorWarning::OverCurrent));

	measurement.current_q = 0.4;
	mc.set_measurement(measurement);
	mc.update(0.001);
	assert!(!mc.warnings().contains(MotorWarning::OverCurrent));

	measurement.current_q = 1.2;
	mc.set_measurement(measurement);
	mc.update(0.001);
	assert_eq!(
		mc.lifecycle(),
		MotorLifecycle::Fault(MotorFault::OverCurrent)
	);
	assert!(mc.warnings().contains(MotorWarning::OverCurrent));
	let (ua, ub, uc) = mc.output();
	assert_close(ua, 12.0, 1e-4);
	assert_close(ub, 12.0, 1e-4);
	assert_close(uc, 12.0, 1e-4);
}

#[test]
fn motor_runner_protection_debounces_overcurrent() {
	let protection = ProtectionParam {
		current_fault: Some(1.0),
		fault_debounce: 0.01,
		..Default::default()
	};
	let mut mc = protected_runner(protection);
	let mut measurement = nominal_measurement();
	measurement.current_q = 1.5;
	mc.set_measurement(measurement);

	mc.update(0.005);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Run);
	mc.update(0.005);
	assert_eq!(
		mc.lifecycle(),
		MotorLifecycle::Fault(MotorFault::OverCurrent)
	);
}

#[test]
fn motor_runner_protection_detects_other_faults() {
	let mut measurement = nominal_measurement();

	let mut mc = protected_runner(ProtectionParam {
		voltage_over_fault: Some(30.0),
		..Default::default()
	});
	measurement.bus_voltage = 31.0;
	mc.set_measurement(measurement);
	mc.update(0.001);
	assert_eq!(
		mc.lifecycle(),
		MotorLifecycle::Fault(MotorFault::OverVoltage)
	);

	let mut mc = protected_runner(ProtectionParam {
		voltage_under_fault: Some(20.0),
		..Default::default()
	});
	measurement.bus_voltage = 19.0;
	mc.set_measurement(measurement);
	mc.update(0.001);
	assert_eq!(
		mc.lifecycle(),
		MotorLifecycle::Fault(MotorFault::UnderVoltage)
	);

	let mut mc = protected_runner(ProtectionParam {
		temperature_fault: Some(80.0),
		..Default::default()
	});
	measurement.bus_voltage = 24.0;
	measurement.temperature = 90.0;
	mc.set_measurement(measurement);
	mc.update(0.001);
	assert_eq!(
		mc.lifecycle(),
		MotorLifecycle::Fault(MotorFault::OverTemperature)
	);

	let mut mc = protected_runner(ProtectionParam {
		stall_current: Some(0.5),
		stall_velocity: Some(1.0),
		stall_time: Some(0.01),
		..Default::default()
	});
	measurement.temperature = 25.0;
	measurement.current_q = 1.0;
	measurement.velocity = 0.1;
	mc.set_measurement(measurement);
	mc.update(0.005);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Run);
	mc.update(0.005);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Fault(MotorFault::Stall));

	let mut mc = protected_runner(ProtectionParam {
		max_dt: Some(0.01),
		..Default::default()
	});
	measurement.current_q = 0.0;
	measurement.velocity = 0.0;
	mc.set_measurement(measurement);
	mc.update(0.02);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Fault(MotorFault::Timeout));

	let mut mc = protected_runner(ProtectionParam::default());
	measurement.position = f32::NAN;
	mc.set_measurement(measurement);
	mc.update(0.001);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Fault(MotorFault::SensorLost));

	let mut mc = protected_runner(ProtectionParam::default());
	mc.set_measurement(nominal_measurement());
	mc.update(f32::NAN);
	assert_eq!(mc.lifecycle(), MotorLifecycle::Fault(MotorFault::Numerical));
}

#[test]
fn motor_runner_set_mode_requires_idle() {
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(4, 24.0),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});

	assert!(mc
		.set_mode(MotorRunnerModeParam::Velocity(
			PosVelCurrCascadeControllerParam::default(),
		))
		.is_ok());
	assert!(mc.start().is_ok());
	assert_eq!(
		mc.set_mode(MotorRunnerModeParam::Current(
			PosVelCurrCascadeControllerParam::default(),
		)),
		Err(MotorTransitionError::InvalidState)
	);

	mc.report_fault(MotorFault::Numerical);
	assert_eq!(
		mc.set_mode(MotorRunnerModeParam::Current(
			PosVelCurrCascadeControllerParam::default(),
		)),
		Err(MotorTransitionError::FaultActive(MotorFault::Numerical))
	);
	assert!(mc.clear_fault().is_ok());
	assert!(mc
		.set_mode(MotorRunnerModeParam::Current(
			PosVelCurrCascadeControllerParam::default(),
		))
		.is_ok());
}

#[test]
fn motor_param_derives_constants_protection_and_limiter() {
	let motor = test_motor(4, 24.0);

	assert_close(motor.electrical_time_constant(), 1e-3, 1e-9);
	assert_close(motor.torque_constant(), 1.5 * 4.0 * 0.01, 1e-9);
	assert_close(motor.back_emf_peak(10.0), 4.0 * 0.01 * 10.0, 1e-9);

	let protection = motor.protection_param();
	assert_eq!(protection.current_warning, Some(motor.rated_current));
	assert_eq!(protection.current_fault, Some(motor.max_current));
	assert_eq!(protection.voltage_over_warning, Some(motor.max_bus_voltage));
	assert_eq!(protection.voltage_under_warning, Some(motor.min_bus_voltage));
	assert_eq!(protection.temperature_fault, Some(motor.max_temperature));
	assert_eq!(
		protection.temperature_warning,
		Some(motor.max_temperature - 10.0)
	);

	let limiter = motor.output_limiter();
	assert_eq!(limiter.max_current, Some(motor.max_current));
	assert_eq!(limiter.max_torque_current, Some(motor.max_current));
	assert_eq!(limiter.max_velocity, Some(motor.max_velocity));

	let mc = MotorRunner::new(MotorRunnerParam {
		motor,
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: motor.protection_param(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	assert_eq!(mc.motor_param(), motor);
	assert_close(mc.bus_voltage(), motor.nominal_bus_voltage, 1e-6);
}
