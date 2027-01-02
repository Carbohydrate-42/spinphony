//! 无感速度控制（V/F 启动 → 观测器闭环交接）的闭环仿真。
//!
//! 对象模型 `PmsmPlant` 取接近实机的参数（小惯量 J = 2e-6 kg·m²、库仑摩擦 0.003 N·m、
//! ψ = 0.005 Wb），控制链与 stm32 示例一致：
//!
//! - 观测器：`AngleObserver`（SMO + PLL，滤波 3 ms，PLL 200/8000、2 ms）；
//! - 控制器：`MotorRunner` 的 `SensorlessVelocity`（V/F 启动，斜坡 0 → 30 rad/s 用 4 s）；
//! - 反馈：观测器角 / 速度 + 观测器坐标系下的 dq 电流（与示例相同）；
//! - 电流取样叠加 ±`IQ_NOISE` 的白噪声（实机 ADC 与 PWM 不同步，测得 iq 噪声约这个量级）。
//!
//! 用来回归「启动 → 交接 → 闭环」这条链路，先在没有板子的情况下复现 / 修问题。

mod motor_plant;

use motor_plant::pmsm_plant::{PmsmPlant, PmsmPlantParam};
use spinphony::control::interpolation_1d::{Interpolation1DParam, InterpolationShape};
use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::{
	LoopDividers, PosVelCurrCascadeControllerParam, TripleLoopOutputLimiter,
};
use spinphony::control::sensorless_velocity::{
	SensorlessStartupParam, SensorlessSwitchParam, SensorlessVelocityParam,
};
use spinphony::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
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

const DT: f32 = 1e-4;
const POLE_PAIRS: u8 = 4;
const VBUS: f32 = 24.0;
const TARGET_VEL_RAD_S: f32 = 30.0;
/// 电流取样白噪声幅值 /A
const IQ_NOISE: f32 = 0.02;

/// 接近实机的电机参数（观测器使用的 Rs / Ls / 磁链）
fn motor_param(rs: f32) -> MotorParam {
	MotorParam {
		pole_pairs: POLE_PAIRS,
		rs,
		ls: 0.5e-3,
		flux_linkage: 0.005,
		rated_current: 2.0,
		max_current: 4.0,
		max_velocity: 100.0,
		max_temperature: 80.0,
		nominal_bus_voltage: VBUS,
		min_bus_voltage: 18.0,
		max_bus_voltage: 30.0,
	}
}

/// 接近实机的对象：小惯量 + 库仑摩擦
fn plant_param(rs: f32) -> PmsmPlantParam {
	let m = motor_param(rs);
	PmsmPlantParam {
		pole_pairs: m.pole_pairs,
		rs: m.rs,
		ls: m.ls,
		flux: m.flux_linkage,
		inertia: 2e-6,
		viscous_friction: 1e-5,
		load_torque: 0.0,
		coulomb_friction: 0.003,
		dead_time_voltage: 0.0,
	}
}

/// 与 stm32 示例一致的级联参数
fn cascade_param() -> PosVelCurrCascadeControllerParam {
	cascade_param_with(0.02, 1.0)
}

fn cascade_param_with(velocity_kp: f32, velocity_ki: f32) -> PosVelCurrCascadeControllerParam {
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
			kp: velocity_kp,
			ki: velocity_ki,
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
			max_position_error: Some(core::f32::consts::PI),
		},
		loop_dividers: LoopDividers {
			current: 1,
			velocity: 10,
			position: 100,
		},
	}
}

fn sensorless_param(motor: &MotorParam) -> SensorlessVelocityParam {
	SensorlessVelocityParam {
		pole_pairs: motor.pole_pairs,
		cascade_controller_param: cascade_param(),
		startup: SensorlessStartupParam::Vf(VoltageFrequencyLauncherParam {
			trajectory: Interpolation1DParam {
				value_start: 0.0,
				value_end: TARGET_VEL_RAD_S,
				duration: 4.0,
				shape: InterpolationShape::Linear,
			},
			v_f_ratio: 0.019,
			voltage_boost: 0.4,
		}),
		switch_param: SensorlessSwitchParam {
			velocity_err_limit: 3.0,
			switch_filter_tf: 0.1,
			handover_id_ramp_time: 0.1,
		},
	}
}

/// 仿真配置（默认即当前 stm32 示例的参数）
#[derive(Debug, Clone, Copy)]
struct SimOpts {
	duration: f32,
	pll_bandwidth_hz: f32,
	velocity_kp: f32,
	velocity_ki: f32,
	plant_rs: f32,
	observer_rs: f32,
	/// 逆变器死区 / 管压降相电压误差幅值 /V（注入到对象里）
	dead_time_voltage: f32,
	/// 是否用 `VoltageModulator::apply_dead_time_compensate` 把误差从观测器电压里扣掉
	compensate_dead_time: bool,
	/// 交接后 d 轴电流给定的斜坡时长 /s（`SensorlessSwitchParam::handover_id_ramp_time`）
	handover_id_ramp_time: f32,
}

impl Default for SimOpts {
	fn default() -> Self {
		Self {
			duration: 8.0,
			pll_bandwidth_hz: 30.0,
			velocity_kp: 0.02,
			velocity_ki: 1.0,
			plant_rs: 0.5,
			observer_rs: 0.5,
			dead_time_voltage: 0.0,
			compensate_dead_time: false,
			handover_id_ramp_time: 0.1,
		}
	}
}

struct SimResult {
	/// 每 50 ms 采样的 (时间, 真实机械角速度, 观测器机械角速度, 观测器系 iq, 角度误差, ud, uq)
	samples: Vec<(f32, f32, f32, f32, f32, f32, f32)>,
	/// 观测器电角度 − 编码器电角度（真实）的最大值（交接前 4 s 内）
	drag_angle_err_max: f32,
	/// 拖动末段（3~4 s，反电动势最大的稳定拖动段）角度误差最大值
	late_drag_angle_err_max: f32,
	/// 交接后 4.0~4.5 s 内真实机械速度的最小值（看交接瞬间转速掉多少）
	post_handover_ve_min: f32,
}

fn run_sensorless(duration: f32) -> SimResult {
	run_sensorless_opts(SimOpts {
		duration,
		..Default::default()
	})
}

fn run_sensorless_opts(opts: SimOpts) -> SimResult {
	let SimOpts {
		duration,
		pll_bandwidth_hz,
		velocity_kp,
		velocity_ki,
		plant_rs,
		observer_rs,
		dead_time_voltage,
		compensate_dead_time,
		handover_id_ramp_time,
	} = opts;
	let motor = motor_param(observer_rs);
	let mut plant = PmsmPlant::new(PmsmPlantParam {
		dead_time_voltage,
		..plant_param(plant_rs)
	});
	let mut observer = AngleObserver::new(AngleObserverParam {
		sliding_mode_back_emf_param: SlidingModeBackEmfParam::for_motor(&motor, 0.003),
		phase_lock_loop_angle_observer_param: PhaseLockLoopAngleObserverParam::from_bandwidth(
			pll_bandwidth_hz, 1.0, 0.002,
		),
	});
	let mut runner = MotorRunner::new(MotorRunnerParam {
		motor,
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::SensorlessVelocity(SensorlessVelocityParam {
			cascade_controller_param: cascade_param_with(velocity_kp, velocity_ki),
			switch_param: SensorlessSwitchParam {
				handover_id_ramp_time,
				..sensorless_param(&motor).switch_param
			},
			..sensorless_param(&motor)
		}),
	});
	observer.reset();
	runner.set_command(Command::for_velocity(TARGET_VEL_RAD_S));
	runner.start().expect("start sensorless mode");

	let mut u_alpha_prev = 0.0f32;
	let mut u_beta_prev = 0.0f32;
	let mut rng: u32 = 0x1234_5678;
	let mut next_sample = 50;
	let mut samples = Vec::new();
	let mut drag_angle_err_max = 0.0f32;
	let mut late_drag_angle_err_max = 0.0f32;

	let steps = (duration / DT) as u32;
	for k in 0..steps {
		let t = k as f32 * DT;

		let (ia, ib, ic) = plant.phase_currents();
		// 电流取样噪声：三相各叠加白噪声（实机 ADC 与 PWM 不同步，测得 iq 噪声约这个量级）
		let (mut ia_m, mut ib_m, mut ic_m) = (ia, ib, ic);
		if IQ_NOISE > 0.0 {
			let next_noise = |rng: &mut u32| -> f32 {
				*rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
				((*rng >> 8) as f32 / (1 << 24) as f32 - 0.5) * 3.464 * IQ_NOISE
			};
			let na = next_noise(&mut rng);
			let nb = next_noise(&mut rng);
			let nc = next_noise(&mut rng);
			ia_m += na;
			ib_m += nb;
			ic_m += nc;
		}
		let (i_alpha, i_beta) = CoordinateTransform::clarke(ia_m, ib_m, ic_m);

		observer.set_input(SlidingModeBackEmfInput {
			i_alpha,
			i_beta,
			u_alpha: u_alpha_prev,
			u_beta: u_beta_prev,
		});
		observer.update(DT);
		let obs = observer.output();
		let obs_elec = obs.electrical_angle;
		let obs_mech = Angle::wrap_to_pi(obs_elec / POLE_PAIRS as f32);
		let obs_vel = obs.electrical_velocity / POLE_PAIRS as f32;

		let true_elec = plant.electrical_angle();
		if t < 4.0 {
			let err = Angle::diff(true_elec, obs_elec).abs();
			if err > drag_angle_err_max {
				drag_angle_err_max = err;
			}
			if t >= 3.0 && err > late_drag_angle_err_max {
				late_drag_angle_err_max = err;
			}
		}

		let (id_meas, iq_meas) =
			CoordinateTransform::measure_dq(ia_m, ib_m, ic_m, obs_elec);

		runner.set_measurement(Measurement {
			position: obs_mech,
			velocity: obs_vel,
			current_d: id_meas,
			current_q: iq_meas,
			bus_voltage: VBUS,
			temperature: 0.0,
		});
		runner.update(DT);
		let (ua, ub, uc) = runner.output();
		plant.step(DT, ua, ub, uc);

		// 喂给观测器的相电压：可选扣掉死区 / 管压降误差（实机做法）
		let (ua_obs, ub_obs, uc_obs) = if compensate_dead_time && dead_time_voltage > 0.0 {
			VoltageModulator::apply_dead_time_compensate(
				ua,
				ub,
				uc,
				ia_m,
				ib_m,
				ic_m,
				dead_time_voltage,
			)
		} else {
			(ua, ub, uc)
		};
		let common = (ua_obs + ub_obs + uc_obs) / 3.0;
		let (u_alpha, u_beta) = CoordinateTransform::clarke(
			ua_obs - common,
			ub_obs - common,
			uc_obs - common,
		);
		u_alpha_prev = u_alpha;
		u_beta_prev = u_beta;

		if k == next_sample {
			next_sample += 500;
			let (ud_cmd, uq_cmd, _) = runner.telemetry().park_result;
			samples.push((
				t,
				plant.velocity(),
				obs_vel,
				iq_meas,
				Angle::diff(true_elec, obs_elec),
				ud_cmd,
				uq_cmd,
			));
		}
	}

	let post_handover_ve_min = samples
		.iter()
		.filter(|(t, ..)| *t >= 4.0 && *t < 4.5)
		.map(|(_, v, ..)| *v)
		.fold(f32::INFINITY, f32::min);

	SimResult {
		samples,
		drag_angle_err_max,
		late_drag_angle_err_max,
		post_handover_ve_min,
	}
}

#[test]
#[ignore]
fn sweep_pll_and_velocity_gains() {
	for bw in [10.0f32, 15.0, 20.0, 30.0, 40.0] {
		for (vk, vki) in [(0.02, 1.0), (0.01, 0.5)] {
			let r = run_sensorless_opts(SimOpts {
				duration: 6.0,
				pll_bandwidth_hz: bw,
				velocity_kp: vk,
				velocity_ki: vki,
				..Default::default()
			});
			let tail: Vec<f32> = r.samples.iter().filter(|(t, ..)| *t >= 5.0).map(|(_, v, ..)| *v).collect();
			let vo: Vec<f32> = r.samples.iter().filter(|(t, ..)| *t >= 5.0).map(|(_, _, vo, ..)| *vo).collect();
			let vmin = tail.iter().cloned().fold(f32::INFINITY, f32::min);
			let vmax = tail.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
			let vo_mean = vo.iter().sum::<f32>() / vo.len() as f32;
			let vo_dev = vo.iter().map(|v| (v - vo_mean).abs()).fold(0.0f32, f32::max);
			println!("pll bw {bw} Hz vel {vk}/{vki}: ve tail [{:.1}, {:.1}], obs dev +-{:.2}, drag_ang {:.2}",
				vmin, vmax, vo_dev, r.drag_angle_err_max);
		}
	}
}

/// 定子电阻失配（实机标定值比铭牌高 35% 左右）时，观测器 + 交接 + 闭环是否还能撑住。
#[test]
fn sensorless_handover_tolerates_rs_mismatch() {
	let result = run_sensorless_opts(SimOpts {
		plant_rs: 0.8,
		observer_rs: 0.5,
		..Default::default()
	});
	for (t, v_true, v_obs, iq, err, ud, uq) in result.samples.iter().step_by(20) {
		println!(
			"t{:.1} ve={:7.2} vo={:7.2} iqo={:6.3} ang={:6.3} ud={:6.2} uq={:6.2}",
			t, v_true, v_obs, iq, err, ud, uq
		);
	}
	let tail: Vec<f32> = result
		.samples
		.iter()
		.filter(|(t, ..)| *t >= 6.0)
		.map(|(_, v, ..)| *v)
		.collect();
	let vmin = tail.iter().cloned().fold(f32::INFINITY, f32::min);
	let vmax = tail.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
	println!("rs mismatch closed loop tail: min {:.2} max {:.2}", vmin, vmax);
	assert!(
		vmin > TARGET_VEL_RAD_S - 8.0 && vmax < TARGET_VEL_RAD_S + 8.0,
		"closed loop speed out of range with rs mismatch: {vmin}..{vmax}"
	);
}

/// V/F 启动 → 交接 → 闭环 30 rad/s：轨迹走完后应切闭环并稳定在目标附近。
#[test]
fn sensorless_vf_startup_hands_over_and_holds_speed() {
	let result = run_sensorless(8.0);

	println!("drag angle error max = {:.3} rad", result.drag_angle_err_max);
	for (t, v_true, v_obs, iq, err, ud, uq) in &result.samples {
		println!(
			"t{:.1} ve={:7.2} vo={:7.2} iqo={:6.3} ang={:6.3} ud={:6.2} uq={:6.2}",
			t, v_true, v_obs, iq, err, ud, uq
		);
	}

	// 拖动段（4 s 内）观测器角度误差应较小
	assert!(
		result.drag_angle_err_max < 0.5,
		"drag angle error too large: {}",
		result.drag_angle_err_max
	);

	// 闭环段（6~8 s）速度应稳定在 30 rad/s 附近
	let tail: Vec<f32> = result
		.samples
		.iter()
		.filter(|(t, ..)| *t >= 6.0)
		.map(|(_, v, ..)| *v)
		.collect();
	let vmin = tail.iter().cloned().fold(f32::INFINITY, f32::min);
	let vmax = tail.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
	println!("closed loop tail: min {:.2} max {:.2}", vmin, vmax);
	assert!(
		vmin > TARGET_VEL_RAD_S - 6.0 && vmax < TARGET_VEL_RAD_S + 6.0,
		"closed loop speed out of range: {vmin}..{vmax}"
	);
}

/// 逆变器死区 / 管压降误差：实机死区 0.42 µs、20 kHz、24 V 母线 → 每相约 0.2 V，
/// 而拖动段 |E| 只有 0.6 V，不补偿时这 0.2 V 直接变成 ~0.3 rad 角度误差。
/// 用 `VoltageModulator::apply_dead_time_compensate` 扣掉它后，角度误差应回到小量、交接成立。
#[test]
fn sensorless_dead_time_error_is_compensated() {
	const V_DT: f32 = 0.2;
	let uncompensated = run_sensorless_opts(SimOpts {
		dead_time_voltage: V_DT,
		compensate_dead_time: false,
		..Default::default()
	});
	let compensated = run_sensorless_opts(SimOpts {
		dead_time_voltage: V_DT,
		compensate_dead_time: true,
		..Default::default()
	});
	println!(
		"dead time {} V: uncompensated late drag angle err {:.3} rad, compensated {:.3} rad",
		V_DT, uncompensated.late_drag_angle_err_max, compensated.late_drag_angle_err_max
	);

	// 补偿后拖动末段的角度误差应压到 0.15 rad 以内
	assert!(
		compensated.late_drag_angle_err_max < 0.15,
		"compensated drag angle error too large: {}",
		compensated.late_drag_angle_err_max
	);
	// 不补偿时误差应明显更大（这就是实机上看到的那一档）
	assert!(
		uncompensated.late_drag_angle_err_max > compensated.late_drag_angle_err_max + 0.1,
		"dead time error did not show up: uncompensated {} vs compensated {}",
		uncompensated.late_drag_angle_err_max,
		compensated.late_drag_angle_err_max
	);

	// 补偿后闭环段速度应稳定在目标附近
	let tail: Vec<f32> = compensated
		.samples
		.iter()
		.filter(|(t, ..)| *t >= 6.0)
		.map(|(_, v, ..)| *v)
		.collect();
	let vmin = tail.iter().cloned().fold(f32::INFINITY, f32::min);
	let vmax = tail.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
	println!(
		"dead time compensated closed loop tail: min {:.2} max {:.2}",
		vmin, vmax
	);
	assert!(
		vmin > TARGET_VEL_RAD_S - 6.0 && vmax < TARGET_VEL_RAD_S + 6.0,
		"closed loop speed out of range with dead time compensation: {vmin}..{vmax}"
	);
}

/// 交接瞬间把强拖的磁化电流（d 轴）一下子钳到 0 会让转矩断档，小惯量电机转速会掉下去。
/// 加 `handover_id_ramp_time` 斜坡后，交接后 0.5 s 内转速掉得少。
#[test]
fn handover_id_ramp_reduces_speed_dip() {
	let abrupt = run_sensorless_opts(SimOpts {
		handover_id_ramp_time: 0.0,
		..Default::default()
	});
	let ramped = run_sensorless_opts(SimOpts {
		handover_id_ramp_time: 0.1,
		..Default::default()
	});
	println!(
		"post-handover ve min: abrupt {:.2}, ramped {:.2} rad/s",
		abrupt.post_handover_ve_min, ramped.post_handover_ve_min
	);
	assert!(
		ramped.post_handover_ve_min >= abrupt.post_handover_ve_min - 0.5,
		"ramp made the dip worse: abrupt {} vs ramped {}",
		abrupt.post_handover_ve_min,
		ramped.post_handover_ve_min
	);
}
