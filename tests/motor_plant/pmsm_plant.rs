//! 闭环仿真用离散时间 SPMSM（表贴式永磁同步电机）对象模型。
//!
//! # 模型假设
//!
//! - 三相星形连接且中性点浮空，只有差模电压产生电流；
//! - 表贴式电机 $L_d = L_q = L_s$，反电动势为正弦；
//! - 忽略磁饱和、温度变化、铁损、开关纹波；
//! - 可选择注入死区 / 管压降相电压误差 `u_actual = u_cmd - v_dt·sign(i)`（`dead_time_voltage`）；
//! - 坐标变换遵循 `spinphony::math::coordinate_transform::CoordinateTransform`：
//!
//! $$
//! \begin{aligned}
//! d &= \alpha \cos\theta_e + \beta \sin\theta_e \\
//! q &= -\alpha \sin\theta_e + \beta \cos\theta_e
//! \end{aligned}
//! $$
//!
//! $$
//! \begin{aligned}
//! \alpha &= d \cos\theta_e - q \sin\theta_e \\
//! \beta  &= d \sin\theta_e + q \cos\theta_e
//! \end{aligned}
//! $$
//!
//! 该变换是幅值不变形式，因此三相总转矩需要系数 $3/2$。
//!
//! # 状态方程
//!
//! 状态量为 $i_\alpha$、$i_\beta$、$\omega_m$、$\theta_m$：
//!
//! $$
//! \begin{aligned}
//! \theta_e &= p \theta_m \\
//! \omega_e &= p \omega_m \\
//! e_\alpha &= -\omega_e \psi_f \sin\theta_e \\
//! e_\beta  &=  \omega_e \psi_f \cos\theta_e \\
//! L_s \frac{d i_\alpha}{dt} &= u_\alpha - R_s i_\alpha - e_\alpha \\
//! L_s \frac{d i_\beta}{dt}  &= u_\beta  - R_s i_\beta  - e_\beta \\
//! i_q &= -i_\alpha \sin\theta_e + i_\beta \cos\theta_e \\
//! T_e &= \frac{3}{2} p \psi_f i_q \\
//! J \frac{d\omega_m}{dt} &= T_e - T_{\text{load}} - B\omega_m \\
//! \frac{d\theta_m}{dt} &= \omega_m
//! \end{aligned}
//! $$
//!
//! # 离散化
//!
//! 每个控制周期 $dt$ 内部拆成 $N = \text{substeps}$ 个前向欧拉子步，子步长
//! $h = dt / N$，控制电压在周期内保持恒定（零阶保持）。

use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::math::voltage_modulator::VoltageModulator;

use super::SimPlant;

/// 简化 SPMSM（`Ld = Lq`）对象模型参数，仅用于闭环仿真测试。
#[derive(Debug, Clone, Copy)]
pub struct PmsmPlantParam {
	/// 极对数 $p$
	pub pole_pairs: u8,
	/// 单相定子电阻 $R_s$ /Ω
	pub rs: f32,
	/// 单相定子电感 $L_s$ /H（假设 $L_d = L_q = L_s$）
	pub ls: f32,
	/// 永磁体磁链 $\psi_f$ /Wb
	pub flux: f32,
	/// 转子转动惯量 $J$ /kg·m²
	pub inertia: f32,
	/// 粘滞摩擦系数 $B$ /(N·m·s/rad)
	pub viscous_friction: f32,
	/// 恒定负载转矩 $T_{\text{load}}$ /N·m，正值阻碍正方向旋转
	pub load_torque: f32,
	/// 库仑摩擦（含静摩擦）转矩幅值 /N·m：始终阻碍运动，静止时静摩擦可顶住
	/// 不超过该值的转矩（模拟真机的粘滑 / 静差）；`0` 表示无库仑摩擦
	pub coulomb_friction: f32,
	/// 逆变器死区 / 管压降造成的相电压误差幅值 /V，`0` 表示理想逆变器
	pub dead_time_voltage: f32,
}

/// 一组小功率云台类电机的量级参数：
///
/// - `pole_pairs = 4`
/// - `rs = 0.5 Ω`
/// - `ls = 0.5 mH`（电气时间常数 `ls / rs = 1 ms`）
/// - `flux = 0.01 Wb`
/// - `inertia = 1e-4 kg·m²`
/// - `viscous_friction = 1e-4 N·m·s/rad`
/// - `load_torque = 0`
impl Default for PmsmPlantParam {
	fn default() -> Self {
		Self {
			pole_pairs: 4,
			rs: 0.5,
			ls: 0.5e-3,
			flux: 0.01,
			inertia: 1e-4,
			viscous_friction: 1e-4,
			load_torque: 0.0,
			coulomb_friction: 0.0,
			dead_time_voltage: 0.0,
		}
	}
}

/// 离散时间 SPMSM 对象模型。
///
/// 运行时状态：
/// - `i_alpha`, `i_beta`: 静止 αβ 坐标系定子电流 /A
/// - `omega_m`: 机械角速度 /(rad/s)
/// - `theta_m`: 机械角 /rad，归一化到 `[-π, π]`
///
/// 输入电压使用与 `MotorRunner::output()` 相同的 `0..vbus` 带母线偏置形式，
/// 内部先去除共模/零序分量，再做 Clarke 变换。
pub struct PmsmPlant {
	param: PmsmPlantParam,
	substeps: u32,

	i_alpha: f32,
	i_beta: f32,
	omega_m: f32,
	theta_m: f32,
}

impl PmsmPlant {
	/// 创建一个静止状态的对象模型：电流、转速、机械角均为 0。
	pub fn new(param: PmsmPlantParam) -> Self {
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
	/// 由反 Clarke 变换得到：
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

	/// q 轴电流 /A。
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

	/// 推进一个控制周期，输入为带母线偏置的三相电压 $(u_a, u_b, u_c)$。
	///
	/// 先去除三相共模电压：
	///
	/// $$
	/// \begin{aligned}
	/// u_{\text{common}} &= \frac{u_a + u_b + u_c}{3} \\
	/// u_\alpha &= u_a - u_{\text{common}} \\
	/// u_\beta &= \frac{(u_a - u_{\text{common}}) + 2(u_b - u_{\text{common}})}{\sqrt{3}}
	/// \end{aligned}
	/// $$
	///
	/// 这样同时去掉了 $V_{bus} / 2$ 偏置和 SVPWM 的零序注入，再以零阶保持
	/// 送入 `substeps` 个前向欧拉子步。
	pub fn step(&mut self, dt: f32, ua: f32, ub: f32, uc: f32) {
		if dt <= 0.0 {
			return;
		}

		// 死区 / 管压降：实际相电压 = 指令 − v_dt·sign(i)，即
		// `VoltageModulator::apply_dead_time_compensate` 扣掉的那一份。
		let (ua, ub, uc) = if self.param.dead_time_voltage > 0.0 {
			let (ia, ib, ic) = self.phase_currents();
			VoltageModulator::apply_dead_time_compensate(
				ua,
				ub,
				uc,
				ia,
				ib,
				ic,
				self.param.dead_time_voltage,
			)
		} else {
			(ua, ub, uc)
		};

		// 电机定子中性点浮空，只有差模电压有效；去除相电压共模后
		// Clarke 变换才与 SVPWM 的零序注入无关。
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

	/// 单个子步的前向欧拉积分：先更新电流，再更新电磁转矩和机械运动。
	///
	/// 子步内电压 `u_alpha, u_beta` 保持不变。
	fn step_once(&mut self, dt: f32, u_alpha: f32, u_beta: f32) {
		let p = self.param.pole_pairs as f32;
		let theta_e = Angle::wrap_to_pi(self.theta_m * p);
		let sin = theta_e.sin();
		let cos = theta_e.cos();

		let omega_e = self.omega_m * p;

		// 反电动势：永磁磁链矢量旋转在 αβ 轴上的导数
		// $e_\alpha = -\omega_e \psi_f \sin\theta_e$
		// $e_\beta = \omega_e \psi_f \cos\theta_e$
		let e_alpha = -omega_e * self.param.flux * sin;
		let e_beta = omega_e * self.param.flux * cos;

		// 定子电压方程（$L_d = L_q = L_s$）：
		// $L_s \frac{d i_\alpha}{dt} = u_\alpha - R_s i_\alpha - e_\alpha$
		// $L_s \frac{d i_\beta}{dt} = u_\beta - R_s i_\beta - e_\beta$
		let di_alpha = (u_alpha - self.param.rs * self.i_alpha - e_alpha) / self.param.ls;
		let di_beta = (u_beta - self.param.rs * self.i_beta - e_beta) / self.param.ls;

		self.i_alpha += di_alpha * dt;
		self.i_beta += di_beta * dt;

		// 先 Park 变换得到 q 轴电流，再计算电磁转矩：
		// $i_q = -i_\alpha \sin\theta_e + i_\beta \cos\theta_e$
		// $T_e = \frac{3}{2} p \psi_f i_q$
		let iq = -self.i_alpha * sin + self.i_beta * cos;
		let torque = 1.5 * p * self.param.flux * iq;

		// 机械运动方程：
		// $J \frac{d\omega_m}{dt} = T_e - T_{\text{load}} - B\omega_m - T_c$
		let mut t_net = torque
			- self.param.load_torque
			- self.param.viscous_friction * self.omega_m;
		let t_coulomb = self.param.coulomb_friction;
		if t_coulomb > 0.0 {
			if self.omega_m.abs() < 1e-3 && t_net.abs() <= t_coulomb {
				// 静摩擦：顶住，转子不动
				t_net = 0.0;
				self.omega_m = 0.0;
			} else if self.omega_m.abs() >= 1e-3 {
				// 滑动摩擦：阻碍运动方向
				t_net -= t_coulomb * self.omega_m.signum();
			} else {
				t_net -= t_coulomb * t_net.signum();
			}
		}
		let omega_dot = t_net / self.param.inertia;

		self.omega_m += omega_dot * dt;

		// 机械角归一化到 [-π, π]；极对数为整数时不影响电角度模 2π 的结果。
		self.theta_m = Angle::wrap_to_pi(self.theta_m + self.omega_m * dt);
	}
}

impl SimPlant for PmsmPlant {
	fn position(&self) -> f32 {
		PmsmPlant::position(self)
	}

	fn velocity(&self) -> f32 {
		PmsmPlant::velocity(self)
	}

	fn id(&self) -> f32 {
		PmsmPlant::id(self)
	}

	fn iq(&self) -> f32 {
		PmsmPlant::iq(self)
	}

	fn phase_currents(&self) -> (f32, f32, f32) {
		PmsmPlant::phase_currents(self)
	}

	fn step(&mut self, dt: f32, ua: f32, ub: f32, uc: f32) {
		PmsmPlant::step(self, dt, ua, ub, uc);
	}
}
