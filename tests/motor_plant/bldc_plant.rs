//! 闭环仿真用离散时间 BLDC（梯形反电动势）对象模型。
//!
//! # 模型假设
//!
//! - 三相星形连接且中性点浮空，只有差模电压/反电动势产生电流；
//! - 反电动势为理想 120° 平顶 + 60° 线性过渡的梯形波；
//! - 忽略磁饱和、温度变化、铁损、死区、开关纹波、相间互感；
//! - 定子电感对称：$L_a = L_b = L_c = L_s$；
//! - 坐标变换沿用 `spinphony::math::coordinate_transform::CoordinateTransform` 的
//!   幅值不变 Clarke / Park 约定。
//!
//! # 梯形反电动势
//!
//! 定义归一化梯形波 $f(\theta_e)$（幅值 $\pm 1$）：
//!
//! $$
//! f(\theta_e) =
//! \begin{cases}
//! 1, & \frac{\pi}{6} \le \theta_e < \frac{5\pi}{6} \\
//! -1, & \frac{7\pi}{6} \le \theta_e < \frac{11\pi}{6} \\
//! 1 - \frac{6}{\pi}\left(\theta_e - \frac{5\pi}{6}\right),
//!   & \frac{5\pi}{6} \le \theta_e < \frac{7\pi}{6} \\
//! -1 + \frac{6}{\pi}\left(\theta_e - \frac{11\pi}{6}\right),
//!   & \text{其他区间（平移到 } [\frac{11\pi}{6}, \frac{13\pi}{6}) \text{）}
//! \end{cases}
//! $$
//!
//! 三相相反电动势为：
//!
//! $$
//! \begin{aligned}
//! e_a &= -\omega_e K_e f(\theta_e) \\
//! e_b &= -\omega_e K_e f(\theta_e - 2\pi/3) \\
//! e_c &= -\omega_e K_e f(\theta_e + 2\pi/3)
//! \end{aligned}
//! $$
//!
//! 其中 $\omega_e = p\omega_m$，$K_e$ 为反电动势系数（V·s/rad）。
//!
//! 三相星形中性点浮空，共模反电动势不会产生电流，因此进入 αβ 电流方程前
//! 先去除共模：
//!
//! $$
//! e_{\text{common}} = \frac{e_a + e_b + e_c}{3},\qquad
//! e_\alpha = e_a - e_{\text{common}},\qquad
//! e_\beta = e_b - e_{\text{common}}
//! $$
//!
//! # 电气与机械方程
//!
//! $$
//! \begin{aligned}
//! L_s \frac{d i_\alpha}{dt} &= u_\alpha - R_s i_\alpha - e_\alpha \\
//! L_s \frac{d i_\beta}{dt}  &= u_\beta  - R_s i_\beta  - e_\beta \\
//! T_e &= \frac{e_a i_a + e_b i_b + e_c i_c}{\omega_m}
//!     = -p K_e \left(f_a i_a + f_b i_b + f_c i_c\right) \\
//! J \frac{d\omega_m}{dt} &= T_e - T_{\text{load}} - B\omega_m \\
//! \frac{d\theta_m}{dt} &= \omega_m,\qquad \theta_e = p\theta_m
//! \end{aligned}
//! $$
//!
//! 这里直接由三相电磁功率计算转矩，避免在零速时除以 $\omega_m$。
//!
//! # 离散化
//!
//! 每个控制周期 $dt$ 内部拆成 `substeps` 个前向欧拉子步，子步长
//! $h = dt / N$，控制电压在周期内保持恒定（零阶保持）。

use core::f32::consts::PI;

use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;

use super::SimPlant;

/// BLDC 梯形波反电动势对象模型参数。
#[derive(Debug, Clone, Copy)]
pub struct BldcPlantParam {
	/// 极对数 $p$
	pub pole_pairs: u8,
	/// 单相定子电阻 $R_s$ /Ω
	pub rs: f32,
	/// 单相定子电感 $L_s$ /H
	pub ls: f32,
	/// 相反电动势系数 $K_e$ /(V·s/rad)
	pub ke: f32,
	/// 转子转动惯量 $J$ /kg·m²
	pub inertia: f32,
	/// 粘滞摩擦系数 $B$ /(N·m·s/rad)
	pub viscous_friction: f32,
	/// 恒定负载转矩 $T_{\text{load}}$ /N·m，正值阻碍正方向旋转
	pub load_torque: f32,
}

/// 与 PMSM 默认参数保持相近的量级，便于对比两种对象模型。
impl Default for BldcPlantParam {
	fn default() -> Self {
		Self {
			pole_pairs: 4,
			rs: 0.5,
			ls: 0.5e-3,
			ke: 0.01,
			inertia: 1e-4,
			viscous_friction: 1e-4,
			load_torque: 0.0,
		}
	}
}

/// 离散时间 BLDC 对象模型。
///
/// 运行时状态：
/// - `i_alpha`, `i_beta`: 静止 αβ 坐标系定子电流 /A
/// - `omega_m`: 机械角速度 /(rad/s)
/// - `theta_m`: 机械角 /rad，归一化到 `[-π, π]`
pub struct BldcPlant {
	param: BldcPlantParam,
	substeps: u32,

	i_alpha: f32,
	i_beta: f32,
	omega_m: f32,
	theta_m: f32,
}

impl BldcPlant {
	/// 创建一个静止状态的对象模型：电流、转速、机械角均为 0。
	pub fn new(param: BldcPlantParam) -> Self {
		Self {
			param,
			substeps: 5,

			i_alpha: 0.0,
			i_beta: 0.0,
			omega_m: 0.0,
			theta_m: 0.0,
		}
	}

	/// 设置恒定负载转矩 /N·m；正值表示阻碍正方向旋转。
	pub fn set_load_torque(&mut self, load_torque: f32) {
		self.param.load_torque = load_torque;
	}

	/// 机械角 /rad，已归一化到 [-π, π]
	pub fn position(&self) -> f32 {
		self.theta_m
	}

	/// 机械角速度 /(rad/s)
	pub fn velocity(&self) -> f32 {
		self.omega_m
	}

	/// 电角度 /rad。
	///
	/// $$
	/// \theta_e = \operatorname{wrap\_to\_pi}(p \theta_m)
	/// $$
	pub fn electrical_angle(&self) -> f32 {
		Angle::wrap_to_pi(self.theta_m * self.param.pole_pairs as f32)
	}

	/// 三相电流 $(i_a, i_b, i_c)$ /A。
	///
	/// $$
	/// \begin{aligned}
	/// i_a &= i_\alpha \\
	/// i_b &= \frac{\sqrt{3} i_\beta - i_\alpha}{2} \\
	/// i_c &= -i_a - i_b
	/// \end{aligned}
	/// $$
	pub fn phase_currents(&self) -> (f32, f32, f32) {
		CoordinateTransform::inverse_clarke(self.i_alpha, self.i_beta)
	}

	/// q 轴电流 /A（用于与 `MotorRunner` 的电流反馈对接）。
	///
	/// 对梯形波 BLDC 而言 `i_q` 不是严格转矩电流，但作为 FOC 电流反馈可用。
	///
	/// $$
	/// i_q = -i_\alpha \sin\theta_e + i_\beta \cos\theta_e
	/// $$
	pub fn iq(&self) -> f32 {
		let theta_e = self.electrical_angle();
		let sin = theta_e.sin();
		let cos = theta_e.cos();
		-self.i_alpha * sin + self.i_beta * cos
	}

	/// d 轴电流 /A。
	///
	/// $$
	/// i_d = i_\alpha \cos\theta_e + i_\beta \sin\theta_e
	/// $$
	pub fn id(&self) -> f32 {
		let theta_e = self.electrical_angle();
		let sin = theta_e.sin();
		let cos = theta_e.cos();
		self.i_alpha * cos + self.i_beta * sin
	}

	/// 归一化梯形波反电动势形状函数，周期 $2\pi$，幅值 $\pm 1$。
	fn trapezoid(theta: f32) -> f32 {
		let a = Angle::wrap_to_0_to_2pi(theta);
		let pi_6 = PI / 6.0;

		if a >= pi_6 && a < 5.0 * PI / 6.0 {
			1.0
		} else if a >= 7.0 * PI / 6.0 && a < 11.0 * PI / 6.0 {
			-1.0
		} else if a >= 5.0 * PI / 6.0 && a < 7.0 * PI / 6.0 {
			// 从 +1 线性过渡到 -1（60° 过渡区）
			1.0 - 6.0 / PI * (a - 5.0 * PI / 6.0)
		} else {
			// 从 -1 线性过渡到 +1（跨 0 的 60° 过渡区）
			let a = if a < pi_6 { a + 2.0 * PI } else { a };
			-1.0 + 6.0 / PI * (a - 11.0 * PI / 6.0)
		}
	}

	/// 推进一个控制周期，输入为带母线偏置的三相电压 `ua, ub, uc`。
	///
	/// 先去除共模电压得到 αβ 电压：
	///
	/// $$
	/// \begin{aligned}
	/// u_{\text{common}} &= \frac{u_a + u_b + u_c}{3} \\
	/// u_\alpha &= u_a - u_{\text{common}} \\
	/// u_\beta &= \frac{(u_a - u_{\text{common}}) + 2(u_b - u_{\text{common}})}{\sqrt{3}}
	/// \end{aligned}
	/// $$
	pub fn step(&mut self, dt: f32, ua: f32, ub: f32, uc: f32) {
		if dt <= 0.0 {
			return;
		}

		let common_mode = (ua + ub + uc) / 3.0;
		let (u_alpha, u_beta) = CoordinateTransform::clarke(
			ua - common_mode,
			ub - common_mode,
			uc - common_mode,
		);

		let sub_dt = dt / self.substeps as f32;
		for _ in 0..self.substeps {
			self.step_once(sub_dt, u_alpha, u_beta);
		}
	}

	/// 单个子步的前向欧拉积分。
	fn step_once(&mut self, dt: f32, u_alpha: f32, u_beta: f32) {
		let p = self.param.pole_pairs as f32;
		let theta_e = Angle::wrap_to_pi(self.theta_m * p);
		let omega_e = self.omega_m * p;

		// 三相梯形反电动势形状值
		let trap_a = Self::trapezoid(theta_e);
		let trap_b = Self::trapezoid(theta_e - 2.0 * PI / 3.0);
		let trap_c = Self::trapezoid(theta_e + 2.0 * PI / 3.0);

		// e_phase = -omega_e * K_e * f(theta_e)
		let e_scale = -omega_e * self.param.ke;
		let e_a = e_scale * trap_a;
		let e_b = e_scale * trap_b;
		let e_c = e_scale * trap_c;

		// 中性点浮空，反电动势只保留差模分量
		let e_common = (e_a + e_b + e_c) / 3.0;
		let (e_alpha, e_beta) = CoordinateTransform::clarke(
			e_a - e_common,
			e_b - e_common,
			e_c - e_common,
		);

		// 定子电压方程（三相电感对称 L_s）：
		// L_s * di_alpha/dt = u_alpha - R_s * i_alpha - e_alpha
		// L_s * di_beta/dt  = u_beta  - R_s * i_beta  - e_beta
		let di_alpha = (u_alpha - self.param.rs * self.i_alpha - e_alpha) / self.param.ls;
		let di_beta = (u_beta - self.param.rs * self.i_beta - e_beta) / self.param.ls;

		self.i_alpha += di_alpha * dt;
		self.i_beta += di_beta * dt;

		// 电磁转矩由三相电磁功率计算：
		// P = e_a*i_a + e_b*i_b + e_c*i_c
		// T_e = P / omega_m = -p * K_e * (f_a*i_a + f_b*i_b + f_c*i_c)
		let (ia, ib, ic) = self.phase_currents();
		let torque = -p * self.param.ke * (trap_a * ia + trap_b * ib + trap_c * ic);

		// 机械运动方程：
		// J * d omega_m / dt = T_e - T_load - B * omega_m
		let omega_dot = (torque
			- self.param.load_torque
			- self.param.viscous_friction * self.omega_m)
			/ self.param.inertia;

		self.omega_m += omega_dot * dt;
		self.theta_m = Angle::wrap_to_pi(self.theta_m + self.omega_m * dt);
	}
}

impl SimPlant for BldcPlant {
	fn position(&self) -> f32 {
		BldcPlant::position(self)
	}

	fn velocity(&self) -> f32 {
		BldcPlant::velocity(self)
	}

	fn id(&self) -> f32 {
		BldcPlant::id(self)
	}

	fn iq(&self) -> f32 {
		BldcPlant::iq(self)
	}

	fn phase_currents(&self) -> (f32, f32, f32) {
		BldcPlant::phase_currents(self)
	}

	fn step(&mut self, dt: f32, ua: f32, ub: f32, uc: f32) {
		BldcPlant::step(self, dt, ua, ub, uc);
	}
}
