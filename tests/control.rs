use spinphony::control::initial_position_detect_launcher::InitialPositionDetectorParam;
use spinphony::control::open_loop_velocity::{
	OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use spinphony::control::pid_controller::{PIDController, PIDControllerParam};
use spinphony::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerOutput, PosVelCurrCascadeControllerParam, TripleLoopOutputLimiter,
};
use spinphony::control::sensorless_velocity::{
	IpdStartupParam, SensorlessStartupParam, SensorlessSwitchParam, SensorlessVelocity,
	SensorlessVelocityInput, SensorlessVelocityParam, SensorlessVelocityState,
};
use spinphony::control::interpolation_1d::{
	InterpolationShape, Interpolation1D, Interpolation1DParam,
};
use spinphony::control::voltage_frequency_launcher::{
	VoltageFrequencyLauncher, VoltageFrequencyLauncherParam,
};
use spinphony::core::system::{ResetableSystem, System};
use spinphony::math::angle::Angle;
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


/// 无扰切换：`set_state_by_output` 之后的第一拍，级联输出就等于给定的电压。
#[test]
fn cascade_set_state_by_output_is_bumpless() {
	let mut cascade = PosVelCurrCascadeController::new(PosVelCurrCascadeControllerParam {
		current_d_loop_pid_param: PIDControllerParam {
			kp: 1.0,
			ki: 20.0,
			kd: 0.0,
			output_limit: None,
			integral_limit: None,
		},
		current_q_loop_pid_param: PIDControllerParam {
			kp: 1.0,
			ki: 20.0,
			kd: 0.0,
			output_limit: None,
			integral_limit: None,
		},
		velocity_loop_pid_param: PIDControllerParam {
			kp: 0.1,
			ki: 1.0,
			kd: 0.0,
			output_limit: None,
			integral_limit: None,
		},
		..Default::default()
	});
	cascade.set_mode(CascadeMode::Velocity);

	// 速度误差 3 rad/s、实测 id 0.1 / iq 0.4 A
	cascade.set_input(PosVelCurrCascadeControllerInput::for_velocity(
		3.0, 0.0, 0.0, 0.1, 0.4,
	));
	cascade.set_state_by_output(
		PosVelCurrCascadeControllerOutput { ud: 0.2, uq: 1.2 },
		0.01,
	);
	cascade.update(0.01);
	let out = cascade.output();
	assert_close(out.ud, 0.2, 1e-4);
	assert_close(out.uq, 1.2, 1e-4);
}

fn interp_param(
	value_start: f32,
	value_end: f32,
	duration: f32,
	shape: InterpolationShape,
) -> Interpolation1DParam {
	Interpolation1DParam {
		value_start,
		value_end,
		duration,
		shape,
	}
}

#[test]
fn interpolation_1d_linear() {
	let mut trajectory = Interpolation1D::new(interp_param(1.0, 5.0, 2.0, InterpolationShape::Linear));
	// 未开始时停在起点
	assert_close(trajectory.output(), 1.0, 1e-6);
	assert!(!trajectory.finished());

	trajectory.start();
	trajectory.update(1.0);
	assert_close(trajectory.output(), 3.0, 1e-5);
	assert!(!trajectory.finished());

	// 超过时长后停在终点
	trajectory.update(1.5);
	assert!(trajectory.finished());
	assert_close(trajectory.output(), 5.0, 1e-5);
}

#[test]
fn interpolation_1d_smooth_step_has_zero_end_slopes() {
	let mut trajectory = Interpolation1D::new(interp_param(0.0, 10.0, 1.0, InterpolationShape::SmoothStep));
	trajectory.start();
	let dt = 0.01;
	let mut prev = trajectory.output();
	let mut first_step = 0.0;
	let mut last_step = 0.0;
	for k in 0..100 {
		trajectory.update(dt);
		let now = trajectory.output();
		let step = now - prev;
		if k == 0 {
			first_step = step;
		}
		last_step = step;
		prev = now;
	}
	// 浮点累加可能还差一点，补一拍收尾
	trajectory.update(dt);
	assert!(trajectory.finished());
	assert_close(trajectory.output(), 10.0, 1e-5);
	// 两端斜率趋零：首末步（约 0.003）远小于线性斜坡的 0.1
	assert!(first_step > 0.0 && first_step < 0.01, "first_step = {first_step}");
	assert!(last_step > 0.0 && last_step < 0.01, "last_step = {last_step}");
}

#[test]
fn interpolation_1d_zero_duration_is_a_step() {
	let mut trajectory = Interpolation1D::new(interp_param(0.0, 7.0, 0.0, InterpolationShape::Linear));
	trajectory.start();
	assert!(trajectory.finished());
	assert_close(trajectory.output(), 7.0, 1e-6);
}

#[test]
fn voltage_frequency_launcher_ramps_and_handles_zero_ramp_time() {
	let mut launcher = VoltageFrequencyLauncher::new(VoltageFrequencyLauncherParam {
		trajectory: interp_param(0.0, 10.0, 1.0, InterpolationShape::Linear),
		v_f_ratio: 0.5,
		voltage_boost: 0.0,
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

	// 电压偏置（低速转矩补偿）叠加在 V/F 曲线上
	let mut boosted = VoltageFrequencyLauncher::new(VoltageFrequencyLauncherParam {
		trajectory: interp_param(0.0, 10.0, 0.0, InterpolationShape::Linear),
		v_f_ratio: 0.5,
		voltage_boost: 0.4,
	});
	boosted.launch();
	boosted.update(0.01);
	assert_close(boosted.output().uq, 5.4, 1e-3);

	let mut zero_ramp = VoltageFrequencyLauncher::new(VoltageFrequencyLauncherParam {
		trajectory: interp_param(0.0, 10.0, 0.0, InterpolationShape::Linear),
		v_f_ratio: 0.5,
		voltage_boost: 0.0,
	});
	zero_ramp.launch();
	zero_ramp.update(0.01);
	let output = zero_ramp.output();
	assert_close(output.velocity, 10.0, 1e-3);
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

const POLE_PAIRS: u8 = 4;

fn vf_startup(
	value_start: f32,
	value_end: f32,
	duration: f32,
	v_f_ratio: f32,
	voltage_boost: f32,
) -> SensorlessStartupParam {
	SensorlessStartupParam::Vf(VoltageFrequencyLauncherParam {
		trajectory: interp_param(value_start, value_end, duration, InterpolationShape::Linear),
		v_f_ratio,
		voltage_boost,
	})
}

fn switch_param(velocity_err_limit: f32, switch_filter_tf: f32) -> SensorlessSwitchParam {
	SensorlessSwitchParam {
		handover_id_ramp_time: 0.0,
		velocity_err_limit,
		switch_filter_tf,
	}
}

fn sensorless_controller(
	cascade_controller_param: PosVelCurrCascadeControllerParam,
	startup: SensorlessStartupParam,
	switch_param_param: SensorlessSwitchParam,
) -> SensorlessVelocity {
	SensorlessVelocity::new(SensorlessVelocityParam {
		pole_pairs: POLE_PAIRS,
		cascade_controller_param,
		startup,
		switch_param: switch_param_param,
	})
}

/// 强拖轨迹立即走完、零电压的 V/F 启动
fn sensorless_velocity_controller() -> SensorlessVelocity {
	sensorless_controller(
		Default::default(),
		vf_startup(0.0, 0.0, 0.0, 0.0, 0.0),
		switch_param(0.05, 0.0),
	)
}

fn sensorless_input(
	position_meas: f32,
	velocity_ref: f32,
	velocity_meas: f32,
	current_d_meas: f32,
	current_q_meas: f32,
) -> SensorlessVelocityInput {
	SensorlessVelocityInput {
		position_meas,
		velocity_ref,
		velocity_meas,
		current_d_meas,
		current_q_meas,
	}
}

/// V/F 启动：一开始就处于开环强拖（不需要初始位置检测）。
#[test]
fn sensorless_vf_starts_in_open_loop() {
	let mut sensorless = sensorless_controller(
		Default::default(),
		vf_startup(0.0, 10.0, 1.0, 0.02, 0.0),
		switch_param(0.05, 0.0),
	);
	assert_eq!(sensorless.state(), SensorlessVelocityState::OpenLoop);
	sensorless.set_input(sensorless_input(0.0, 0.0, 0.0, 0.0, 0.0));
	sensorless.update(0.01);
	// 轨迹未走完（1 s），即使速度一致也不切换
	assert_eq!(sensorless.output().state, SensorlessVelocityState::OpenLoop);
	let output = sensorless.output();
	assert_close(output.ud, 0.0, 1e-6);
	assert!(output.uq > 0.0);
}

#[test]
fn sensorless_velocity_enters_closed_loop() {
	let mut sensorless = sensorless_velocity_controller();

	sensorless.set_input(sensorless_input(0.0, 0.0, 0.0, 0.0, 0.0));
	sensorless.update(0.01);
	assert_eq!(sensorless.state(), SensorlessVelocityState::ClosedLoop);
	assert_eq!(sensorless.output().state, SensorlessVelocityState::ClosedLoop);
}

#[test]
fn sensorless_velocity_reset_returns_to_open_loop() {
	let mut sensorless = sensorless_velocity_controller();

	sensorless.set_input(sensorless_input(0.0, 0.0, 0.0, 0.0, 0.0));
	sensorless.update(0.01);
	assert_eq!(sensorless.output().state, SensorlessVelocityState::ClosedLoop);

	sensorless.reset();
	let output = sensorless.output();
	assert_eq!(output.state, SensorlessVelocityState::OpenLoop);
	assert_close(output.uq, 0.0, 1e-6);
	assert_close(output.theta, 0.0, 1e-6);
}

/// 观测器速度与开环速度不一致（差 > velocity_err_limit）时不允许切换。
#[test]
fn sensorless_stays_open_loop_when_observer_velocity_far() {
	let mut sensorless = sensorless_velocity_controller();

	// 开环 0 rad/s，观测器给 5 rad/s -> 偏差 5 > 0.05
	sensorless.set_input(sensorless_input(0.0, 0.0, 5.0, 0.0, 0.0));
	for _ in 0..5 {
		sensorless.update(0.01);
	}
	assert_eq!(sensorless.output().state, SensorlessVelocityState::OpenLoop);
}

/// 切换判据经过低通滤波：瞬时速度偏差在 ±0.6 rad/s 抖动（均值 0）时，
/// 滤波后能满足 0.5 rad/s 门限，不滤波则永远停在开环。
#[test]
fn sensorless_switch_criterion_is_filtered() {
	let startup = || vf_startup(0.0, 0.0, 0.0, 0.0, 0.0);
	let mut filtered = sensorless_controller(
		Default::default(),
		startup(),
		switch_param(0.5, 0.05),
	);
	let mut unfiltered = sensorless_controller(
		Default::default(),
		startup(),
		switch_param(0.5, 0.0),
	);
	for k in 0..400 {
		let velocity_err = if k % 2 == 0 { 0.6f32 } else { -0.6f32 };
		let input = sensorless_input(0.0, 0.0, velocity_err, 0.0, 0.0);
		filtered.set_input(input);
		filtered.update(0.01);
		unfiltered.set_input(input);
		unfiltered.update(0.01);
	}
	assert_eq!(
		unfiltered.output().state,
		SensorlessVelocityState::OpenLoop
	);
	assert_eq!(filtered.output().state, SensorlessVelocityState::ClosedLoop);
}

/// 闭环阶段施加角度用观测器角度（不再保留切换瞬间的开环角度偏置）。
#[test]
fn sensorless_closed_loop_uses_observer_angle() {
	let theta_smo = 0.04; // 电角度；极对数 4 -> 机械角 0.01
	let mut sensorless = sensorless_velocity_controller();
	sensorless.set_input(sensorless_input(theta_smo / 4.0, 0.0, 0.0, 0.0, 0.0));
	sensorless.update(0.01);
	assert_eq!(sensorless.output().state, SensorlessVelocityState::ClosedLoop);
	sensorless.update(0.01);
	let output = sensorless.output();
	assert_close(output.theta, theta_smo, 1e-4);
	assert_close(output.ud, 0.0, 1e-6);
	assert_close(output.uq, 0.0, 1e-6);
}

/// 交接是无扰的：切换后下一拍施加的 dq 电压，换算回开环坐标系后仍等于原来的开环电压
/// （角度从开环角切到观测器角时，物理电压矢量不跳变）。
#[test]
fn sensorless_handover_is_bumpless() {
	// 极对数 4、开环 30 rad/s、v_f_ratio 0.04 -> uq_open = 1.2 V
	let cascade = PosVelCurrCascadeControllerParam {
		current_d_loop_pid_param: PIDControllerParam {
			kp: 1.0,
			ki: 20.0,
			kd: 0.0,
			output_limit: None,
			integral_limit: None,
		},
		current_q_loop_pid_param: PIDControllerParam {
			kp: 1.0,
			ki: 20.0,
			kd: 0.0,
			output_limit: None,
			integral_limit: None,
		},
		velocity_loop_pid_param: PIDControllerParam {
			kp: 0.1,
			ki: 1.0,
			kd: 0.0,
			output_limit: None,
			integral_limit: None,
		},
		..Default::default()
	};
	let mut controller = sensorless_controller(
		cascade,
		vf_startup(30.0, 30.0, 0.0, 0.04, 0.0),
		switch_param(0.5, 0.0),
	);
	let dt = 0.001f32;
	// 观测器角度固定 0、速度与开环一致（30 rad/s）
	let input = sensorless_input(0.0, 30.0, 30.0, 0.0, 0.0);
	controller.set_input(input);
	// 第 1 拍：开环 -> 切换（本拍仍输出开环电压 / 开环角度）
	controller.update(dt);
	assert_eq!(controller.output().state, SensorlessVelocityState::ClosedLoop);
	let open_loop_out = controller.output();
	assert_close(open_loop_out.uq, 1.2, 1e-4);
	let theta_open = open_loop_out.theta;
	assert!(theta_open.abs() > 0.1, "开环角度应已推进: {theta_open}");

	// 第 2 拍：闭环输出，施加在观测器角度（0）上
	controller.set_input(input);
	controller.update(dt);
	let closed_loop_out = controller.output();
	assert_close(closed_loop_out.theta, 0.0, 1e-6);
	// 换算回开环坐标系应与开环电压一致（dq 坐标系旋转：角度 = 原坐标角 − 新坐标角）
	let (d_open, q_open) = Angle::rotate_vector(
		closed_loop_out.ud,
		closed_loop_out.uq,
		Angle::diff(0.0, theta_open),
	);
	assert_close(d_open, 0.0, 1e-3);
	assert_close(q_open, 1.2, 1e-3);
}

fn ipd_sensorless_controller() -> SensorlessVelocity {
	sensorless_controller(
		Default::default(),
		SensorlessStartupParam::Ipd(IpdStartupParam {
			initial_position_detector_param: InitialPositionDetectorParam {
				pulse_voltage: 1.0,
				pulse_time: 1e-3,
				decay_time: 1e-3,
				sample_count: 3,
				..Default::default()
			},
			launcher: VoltageFrequencyLauncherParam {
				trajectory: interp_param(0.0, 0.0, 0.0, InterpolationShape::Linear),
				v_f_ratio: 0.0,
				voltage_boost: 0.0,
			},
		}),
		switch_param(0.05, 0.0),
	)
}

#[test]
fn ipd_sensorless_velocity_enters_closed_loop() {
	let mut controller = ipd_sensorless_controller();
	controller.set_input(sensorless_input(0.0, 0.0, 0.0, 0.0, 0.0));
	assert_eq!(controller.state(), SensorlessVelocityState::InitialPosition);

	// 零电流下 IPD 很快结束；期间输出应为脉冲电压请求
	let mut saw_pulse = false;
	for _ in 0..20 {
		controller.update(0.01);
		let output = controller.output();
		if output.state == SensorlessVelocityState::InitialPosition && output.ud > 0.0 {
			saw_pulse = true;
		}
		if controller.state() != SensorlessVelocityState::InitialPosition {
			break;
		}
	}
	assert!(saw_pulse);
	assert_eq!(controller.state(), SensorlessVelocityState::OpenLoop);

	controller.update(0.01);
	assert_eq!(controller.state(), SensorlessVelocityState::ClosedLoop);
	let output = controller.output();
	assert!(output.ud.is_finite() && output.uq.is_finite() && output.theta.is_finite());
}

#[test]
fn ipd_sensorless_velocity_reset_returns_to_initial_position() {
	let mut controller = ipd_sensorless_controller();
	controller.set_input(sensorless_input(0.0, 0.0, 0.0, 0.0, 0.0));
	for _ in 0..20 {
		controller.update(0.01);
		if controller.state() != SensorlessVelocityState::InitialPosition {
			break;
		}
	}
	controller.update(0.01);
	assert_eq!(controller.state(), SensorlessVelocityState::ClosedLoop);

	controller.reset();
	let output = controller.output();
	assert_eq!(controller.state(), SensorlessVelocityState::InitialPosition);
	assert_eq!(output.state, SensorlessVelocityState::InitialPosition);
	assert_close(output.ud, 0.0, 1e-6);
	assert_close(output.uq, 0.0, 1e-6);
	assert_close(output.theta, 0.0, 1e-6);
}
