use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::PosVelCurrCascadeControllerParam;
use spinphony::control::sensorless_velocity::{
	IpdStartupParam, SensorlessStartupParam, SensorlessVelocityParam,
};
use spinphony::core::system::{ResetableSystem, System};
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
		mode: MotorRunnerModeParam::SensorlessVelocity(SensorlessVelocityParam {
			startup: SensorlessStartupParam::Vf(Default::default()),
			..Default::default()
		}),
	});
	assert_eq!(mc.mode(), MotorControlMode::SensorlessVelocity);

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
fn motor_runner_ipd_sensorless_mode_uses_mode_specific_param() {
	let vbus = 24.0;
	let mut mc = MotorRunner::new(MotorRunnerParam {
		motor: test_motor(4, vbus),
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::SensorlessVelocity(SensorlessVelocityParam {
			startup: SensorlessStartupParam::Ipd(IpdStartupParam::default()),
			..Default::default()
		}),
	});
	assert_eq!(mc.mode(), MotorControlMode::SensorlessVelocity);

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
