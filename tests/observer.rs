//! 观测器（SMO + PLL）仿真回归测试。
//!
//! 用一个恒速 SPMSM 电气对象模型（αβ 坐标，转速恒定）产生相电流，把
//! 相电流与施加电压喂给 `AngleObserver`，测量观测器输出的电角度 / 电角
//! 速度与真值之间的稳态误差。
//!
//! 关注三类非理想因素（都来自实测）：
//! 1. 电角速度越高，SMO 反电动势低通滤波的相位滞后越大 → 角度滞后 ∝ ω；
//! 2. 定子电阻失配（标定值含死区误差，实测 0.83Ω vs 铭牌 0.59Ω）→
//!    反电动势估计里混入 ΔR·i 分量，电流越大角度误差越大；
//! 3. 电感失配。
//!
//! 观测器参数与 `examples/stm32h743iit6-embedfire-motor-control` 的实测配置一致。

use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::core::system::System;
use spinphony::domain::MotorParam;
use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::observer::angle_observer::{AngleObserver, AngleObserverParam};
use spinphony::observer::phase_lock_loop_angle_observer::PhaseLockLoopAngleObserverParam;
use spinphony::observer::sliding_mode_back_emf_observer::{
	SlidingModeBackEmfInput, SlidingModeBackEmfParam,
};

/// 控制 / 仿真周期 /s（10 kHz）
const DT: f32 = 1e-4;
/// 极对数（42JSF840AS10008）
const POLE_PAIRS: u8 = 4;

/// 电机真实电气参数（42JSF840AS10008 铭牌值）
#[derive(Debug, Clone, Copy)]
struct PlantParam {
	rs: f32,
	ls: f32,
	flux: f32,
}

const PLANT: PlantParam = PlantParam {
	rs: 0.59,
	ls: 0.66e-3,
	flux: 0.0046,
};

/// 恒速 SPMSM 电气对象模型（αβ 坐标），转速恒定、5 个子步前向欧拉。
struct FixedSpeedPmsm {
	param: PlantParam,
	omega_m: f32,
	theta_m: f32,
	i_alpha: f32,
	i_beta: f32,
}

impl FixedSpeedPmsm {
	fn new(param: PlantParam, omega_m: f32) -> Self {
		Self {
			param,
			omega_m,
			theta_m: 0.0,
			i_alpha: 0.0,
			i_beta: 0.0,
		}
	}

	fn electrical_angle(&self) -> f32 {
		Angle::wrap_to_pi(self.theta_m * POLE_PAIRS as f32)
	}

	fn electrical_velocity(&self) -> f32 {
		self.omega_m * POLE_PAIRS as f32
	}

	/// 为给定的 dq 电流稳态值计算所需的 αβ 电压（电压方程前馈）。
	fn voltage_for_dq(&self, id: f32, iq: f32) -> (f32, f32) {
		let we = self.electrical_velocity();
		let ud = self.param.rs * id - we * self.param.ls * iq;
		let uq = self.param.rs * iq + we * self.param.ls * id + we * self.param.flux;
		CoordinateTransform::inverse_park(ud, uq, self.electrical_angle())
	}

	fn step(&mut self, dt: f32, u_alpha: f32, u_beta: f32) {
		let substeps = 5;
		let h = dt / substeps as f32;
		for _ in 0..substeps {
			let theta_e = self.electrical_angle();
			let we = self.electrical_velocity();
			let e_alpha = -we * self.param.flux * theta_e.sin();
			let e_beta = we * self.param.flux * theta_e.cos();
			let di_alpha =
				(u_alpha - self.param.rs * self.i_alpha - e_alpha) / self.param.ls;
			let di_beta =
				(u_beta - self.param.rs * self.i_beta - e_beta) / self.param.ls;
			self.i_alpha += di_alpha * h;
			self.i_beta += di_beta * h;
			self.theta_m = Angle::wrap_to_pi(self.theta_m + self.omega_m * h);
		}
	}
}

/// 仿真电机的 `MotorParam`（用于由 `SlidingModeBackEmfParam::for_motor` 推导 SMO 参数）。
///
/// `max_velocity` 取本测试最高转速 15 rev/s = 94.25 rad/s。
const MOTOR: MotorParam = MotorParam {
	pole_pairs: POLE_PAIRS,
	rs: 0.59,
	ls: 0.66e-3,
	flux_linkage: 0.0046,
	rated_current: 2.0,
	max_current: 4.0,
	max_velocity: 15.0 * 2.0 * 3.141_592_7,
	max_temperature: 80.0,
	nominal_bus_voltage: 24.0,
	min_bus_voltage: 20.0,
	max_bus_voltage: 28.0,
};

/// 与实测示例一致的观测器参数（SMO + PLL），SMO 参数由 `for_motor` 推导。
fn observer_param(rs: f32, ls: f32) -> AngleObserverParam {
	let mut motor = MOTOR;
	motor.rs = rs;
	motor.ls = ls;
	AngleObserverParam {
		sliding_mode_back_emf_param: SlidingModeBackEmfParam::for_motor(&motor, 0.001),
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
	}
}

/// 显式给定 SMO 参数的观测器（用于对比/还原“手工调错了”的情况）。
fn observer_param_explicit(
	rs: f32,
	ls: f32,
	smo_h: f32,
	smo_limit: f32,
) -> AngleObserverParam {
	AngleObserverParam {
		sliding_mode_back_emf_param: SlidingModeBackEmfParam {
			l_s: ls,
			r_s: rs,
			smo_h,
			smo_limit,
			lpf_tf: 0.001,
		},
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
	}
}

/// 观测器稳态误差统计（电角度 /rad，电角速度 /(rad/s)）。
#[derive(Debug, Clone, Copy)]
struct SteadyError {
	angle_mean: f32,
	angle_abs_max: f32,
	angle_rms: f32,
	velocity_mean: f32,
	velocity_rms: f32,
}

/// 在给定工况下运行观测器，返回稳态误差统计。
///
/// - `omega_m`：机械角速度 /(rad/s)
/// - `id` / `iq`：转子系下的稳态电流 /A
/// - `param`：观测器参数（可与对象模型不一致，用来模拟参数失配）
fn run_observer(
	omega_m: f32,
	id: f32,
	iq: f32,
	param: AngleObserverParam,
) -> SteadyError {
	let mut plant = FixedSpeedPmsm::new(PLANT, omega_m);
	let mut observer = AngleObserver::new(param);

	// 0.5 s 让电流和观测器收敛
	let settle_steps = 5000;
	// 再采 0.5 s 统计稳态误差
	let measure_steps = 5000;

	let mut angle_sum = 0.0f32;
	let mut angle_sq = 0.0f32;
	let mut angle_max = 0.0f32;
	let mut vel_sum = 0.0f32;
	let mut vel_sq = 0.0f32;

	for k in 0..(settle_steps + measure_steps) {
		let (u_alpha, u_beta) = plant.voltage_for_dq(id, iq);
		plant.step(DT, u_alpha, u_beta);

		observer.set_input(SlidingModeBackEmfInput {
			i_alpha: plant.i_alpha,
			i_beta: plant.i_beta,
			u_alpha,
			u_beta,
		});
		observer.update(DT);
		let out = observer.output();

		if k >= settle_steps {
			let angle_err = Angle::diff(plant.electrical_angle(), out.electrical_angle);
			let vel_err = plant.electrical_velocity() - out.electrical_velocity;
			angle_sum += angle_err;
			angle_sq += angle_err * angle_err;
			angle_max = angle_max.max(angle_err.abs());
			vel_sum += vel_err;
			vel_sq += vel_err * vel_err;
		}
	}

	let n = measure_steps as f32;
	SteadyError {
		angle_mean: angle_sum / n,
		angle_abs_max: angle_max,
		angle_rms: (angle_sq / n).sqrt(),
		velocity_mean: vel_sum / n,
		velocity_rms: (vel_sq / n).sqrt(),
	}
}

fn print_case(name: &str, omega_m: f32, id: f32, iq: f32, param: AngleObserverParam) -> SteadyError {
	let e = run_observer(omega_m, id, iq, param);
	println!(
		"{name:>14} | w_e {:>5.0} | i ({:>3.1},{:>3.1}) | dtheta mean {:>+6.3} max {:>6.3} rms {:>6.3} | dw mean {:>+6.2} rms {:>6.2}",
		omega_m * POLE_PAIRS as f32,
		id,
		iq,
		e.angle_mean,
		e.angle_abs_max,
		e.angle_rms,
		e.velocity_mean,
		e.velocity_rms,
	);
	e
}

/// 观测器全速域角度/速度误差回归。
///
/// 标称参数下：SMO 反电动势滤波的相位滞后已补偿（`AngleObserver` 输出加了
/// `atan(ω_e·tf)`），`smo_h` 由 `for_motor` 按最大反电动势推导，保证滑模可达。
#[test]
fn observer_tracks_angle_and_velocity_across_speed_range() {
	for rev_s in [2.0f32, 7.5, 15.0] {
		let omega_m = rev_s * 2.0 * std::f32::consts::PI;
		let e = run_observer(omega_m, 0.0, 0.12, observer_param(PLANT.rs, PLANT.ls));
		print_case("nominal", omega_m, 0.0, 0.12, observer_param(PLANT.rs, PLANT.ls));

		assert!(
			e.angle_abs_max < 0.03,
			"{rev_s} rev/s: |dtheta| = {:.3} rad",
			e.angle_abs_max
		);
		assert!(
			e.velocity_rms < 2.0,
			"{rev_s} rev/s: dw rms = {:.2} rad/s",
			e.velocity_rms
		);
	}
}

/// `smo_h` 必须大于最大反电动势，否则高速下速度输出会剧烈抖动。
///
/// 固定 `smo_h = 1.0`（不够）在 15 rev/s（反电动势 1.73 V）下速度误差很大；
/// 同一工况下 `for_motor` 推导出的参数应该把速度抖动抹平。
#[test]
fn observer_needs_enough_smo_gain_at_high_speed() {
	let omega_m = 15.0 * 2.0 * std::f32::consts::PI;
	let back_emf = omega_m * POLE_PAIRS as f32 * PLANT.flux;
	println!("15 rev/s 反电动势 = {back_emf:.2} V");

	let under_sized = run_observer(
		omega_m,
		0.0,
		0.12,
		observer_param_explicit(PLANT.rs, PLANT.ls, 1.0, 0.2),
	);
	let derived = run_observer(omega_m, 0.0, 0.12, observer_param(PLANT.rs, PLANT.ls));
	println!(
		"smo_h=1.0: dw rms {:.2} | for_motor(h={:.2}): dw rms {:.2}",
		under_sized.velocity_rms,
		SlidingModeBackEmfParam::for_motor(&MOTOR, 0.001).smo_h,
		derived.velocity_rms
	);

	let param = SlidingModeBackEmfParam::for_motor(&MOTOR, 0.001);
	assert!(
		param.smo_h > back_emf,
		"for_motor smo_h {:.2} 必须大于最大反电动势 {:.2}",
		param.smo_h,
		back_emf
	);
	assert!(
		derived.velocity_rms < 2.0,
		"for_motor 参数下 dw rms = {:.2}",
		derived.velocity_rms
	);
}

/// 参数失配的灵敏度上界（实测标定 Rs 偏差 40%、Ls 偏差 50% 量级）。
///
/// - Rs 失配对 **d 轴电流** 敏感（误差项 `ΔR·i_d` 与反电动势垂）；
///   `dtheta ≈ atan(ΔR·i_d / (ω_e·ψ))`，所以低速 + 大 d 轴电流时最差；
/// - Ls 失配的影响约 `i·ΔL/ψ`，与转速无关。
#[test]
fn observer_parameter_mismatch_sensitivity_is_bounded() {
	let omega_m = 30.0;
	let (id, iq) = (0.8, 0.7);

	let nominal = print_case("nominal", omega_m, id, iq, observer_param(PLANT.rs, PLANT.ls));
	let rs_hi = print_case("rs +40%", omega_m, id, iq, observer_param(PLANT.rs * 1.4, PLANT.ls));
	let rs_lo = print_case("rs -40%", omega_m, id, iq, observer_param(PLANT.rs * 0.6, PLANT.ls));
	let ls_hi = print_case("ls +50%", omega_m, id, iq, observer_param(PLANT.rs, PLANT.ls * 1.5));
	let ls_lo = print_case("ls -50%", omega_m, id, iq, observer_param(PLANT.rs, PLANT.ls * 0.5));

	assert!(nominal.angle_abs_max < 0.03);
	assert!(
		rs_hi.angle_abs_max < 0.5 && rs_lo.angle_abs_max < 0.5,
		"Rs ±40% 角度误差超限: {} / {}",
		rs_hi.angle_abs_max,
		rs_lo.angle_abs_max
	);
	assert!(
		ls_hi.angle_abs_max < 0.15 && ls_lo.angle_abs_max < 0.15,
		"Ls ±50% 角度误差超限: {} / {}",
		ls_hi.angle_abs_max,
		ls_lo.angle_abs_max
	);
	// 速度跟踪几乎不受参数失配影响（只是角度有偏，不影响速度量）
	for e in [rs_hi, rs_lo, ls_hi, ls_lo] {
		assert!(e.velocity_rms < 2.0, "dw rms = {:.2}", e.velocity_rms);
	}
}
