use crate::math::coordinate_transform::CoordinateTransform;
use core::f32::consts::PI;
use libm::{atan2f, floorf, sinf, sqrtf};

/// 将 dq 轴电压参考值调制成三相电压指令。
///
/// 约定：`vbus` 为母线电压。`svpwm_with_vbus_bias`、`spwm`、`svpwm_classic`
/// 返回 `0..vbus` 的相电压（已含母线偏置）；`svpwm` 返回以 0 为中心的相电压。
pub struct VoltageModulator {
	vbus: f32,
}

impl VoltageModulator {
	/// 相电流死区阈值 /A：`|i|` 小于它时误差按线性过渡，避免过零点附近抖动
	pub const DEAD_TIME_CURRENT_DEADBAND: f32 = 0.05;

	pub fn new(vbus: f32) -> Self {
		Self { vbus }
	}

	pub fn vbus(&self) -> f32 {
		self.vbus
	}

	/// 逆变器死区 / 管压降造成的相电压误差。
	///
	/// 桥臂死区加上器件压降，使实际相电压偏离指令：相电流流出桥臂（`i > 0`）时
	/// 实际电压比指令低 `v_dt`，流入时高 `v_dt`：
	///
	/// $$
	/// u_{\text{actual}} = u_{\text{cmd}} - v_{dt} \cdot \operatorname{sign}(i)
	/// $$
	///
	/// 其中 $v_{dt} \approx V_{bus} \cdot t_d / T_{pwm}$（死区时间 / 周期）。
	/// 传入指令相电压与相电流，返回扣掉该误差后的相电压：
	///
	/// - 喂给无感观测器：消掉电压误差引起的反电动势偏差（低反电动势时它直接变成
	///   角度误差 `2·v_dt/(π·|E|)`）；
	/// - 喂回调制器：直接补偿输出，让实际相电压贴近指令。
	pub fn apply_dead_time_compensate(
		ua: f32,
		ub: f32,
		uc: f32,
		ia: f32,
		ib: f32,
		ic: f32,
		v_dt: f32,
	) -> (f32, f32, f32) {
		let deadband = Self::DEAD_TIME_CURRENT_DEADBAND;
		let correct = |u: f32, i: f32| u - v_dt * (i / deadband).clamp(-1.0, 1.0);
		(correct(ua, ia), correct(ub, ib), correct(uc, ic))
	}

	/// 运行时更新母线电压，用于母线电压测量补偿。非法值（非有限或 `<= 0`）会被忽略。
	pub fn set_vbus(&mut self, vbus: f32) {
		if vbus.is_finite() && vbus > 0.0 {
			self.vbus = vbus;
		}
	}

	#[inline]
	pub fn apply_vbus_bias(&self, ua: f32, ub: f32, uc: f32) -> (f32, f32, f32) {
		let half = self.vbus * 0.5;

		let ua = (ua + half).clamp(0.0, self.vbus);
		let ub = (ub + half).clamp(0.0, self.vbus);
		let uc = (uc + half).clamp(0.0, self.vbus);

		(ua, ub, uc)
	}

	/// dq -> 三相（未加母线偏置，中心在 0）
	#[inline]
	pub fn inverse_dq(&self, ud: f32, uq: f32, theta: f32) -> (f32, f32, f32) {
		let (alpha, beta) = CoordinateTransform::inverse_park(ud, uq, theta);
		CoordinateTransform::inverse_clarke(alpha, beta)
	}

	/// SPWM：正弦 PWM，输出带母线偏置的三相电压 `0..vbus`
	pub fn spwm(&self, ud: f32, uq: f32, theta: f32) -> (f32, f32, f32) {
		let vbus = self.vbus;
		let max_voltage = vbus * 0.5;

		let magnitude = sqrtf(ud * ud + uq * uq);

		let (ud, uq) = if magnitude > max_voltage {
			let scale = max_voltage / magnitude;
			(ud * scale, uq * scale)
		} else {
			(ud, uq)
		};

		let (ua, ub, uc) = self.inverse_dq(ud, uq, theta);
		self.apply_vbus_bias(ua, ub, uc)
	}

	/// SVPWM（经典扇区法），输出带母线偏置的三相电压 `0..vbus`
	pub fn svpwm_classic(&self, ud: f32, uq: f32, theta: f32) -> (f32, f32, f32) {
		let vbus = self.vbus;

		let (u_alpha, u_beta) = CoordinateTransform::inverse_park(ud, uq, theta);

		let mut magnitude = sqrtf(u_alpha * u_alpha + u_beta * u_beta);
		let max_voltage = vbus * 0.57735026919;

		if magnitude > max_voltage {
			magnitude = max_voltage;
		}

		if magnitude < 1e-6 {
			return self.apply_vbus_bias(0.0, 0.0, 0.0);
		}

		let mut angle = atan2f(u_beta, u_alpha);
		if angle < 0.0 {
			angle += 2.0 * PI;
		}

		let pi_3 = PI / 3.0;

		let sector = ((floorf(angle / pi_3) as i32) % 6) + 1;

		let t1 = CoordinateTransform::SQRT_3
			* sinf(sector as f32 * pi_3 - angle)
			* magnitude
			/ vbus;

		let t2 = CoordinateTransform::SQRT_3
			* sinf(angle - (sector as f32 - 1.0) * pi_3)
			* magnitude
			/ vbus;

		let t0 = 1.0 - t1 - t2;

		let (ta, tb, tc) = match sector {
			1 => (t1 + t2 + t0 * 0.5, t2 + t0 * 0.5, t0 * 0.5),
			2 => (t1 + t0 * 0.5, t1 + t2 + t0 * 0.5, t0 * 0.5),
			3 => (t0 * 0.5, t1 + t2 + t0 * 0.5, t2 + t0 * 0.5),
			4 => (t0 * 0.5, t1 + t0 * 0.5, t1 + t2 + t0 * 0.5),
			5 => (t2 + t0 * 0.5, t0 * 0.5, t1 + t2 + t0 * 0.5),
			6 => (t1 + t2 + t0 * 0.5, t0 * 0.5, t1 + t0 * 0.5),
			_ => (0.0, 0.0, 0.0),
		};

		// ta / tb / tc 已包含 t0/2 的母线偏置，直接换算为相电压
		(ta * vbus, tb * vbus, tc * vbus)
	}

	/// SVPWM（Min-Max 零序注入），返回未加母线偏置的相电压（中心在 0）
	pub fn svpwm(&self, ud: f32, uq: f32, theta: f32) -> (f32, f32, f32) {
		let vbus = self.vbus;
		let max_voltage = vbus * CoordinateTransform::INV_SQRT_3;

		let magnitude = sqrtf(ud * ud + uq * uq);

		let (ud, uq) = if magnitude > max_voltage {
			let scale = max_voltage / magnitude;
			(ud * scale, uq * scale)
		} else {
			(ud, uq)
		};

		let (mut ua, mut ub, mut uc) = self.inverse_dq(ud, uq, theta);

		let max = ua.max(ub.max(uc));
		let min = ua.min(ub.min(uc));
		let offset = 0.5 * (max + min);

		ua -= offset;
		ub -= offset;
		uc -= offset;

		(ua, ub, uc)
	}

	/// SVPWM（Min-Max 零序注入）+ 母线偏置，输出 `0..vbus` 的相电压
	pub fn svpwm_with_vbus_bias(&self, ud: f32, uq: f32, theta: f32) -> (f32, f32, f32) {
		let (ua, ub, uc) = self.svpwm(ud, uq, theta);
		self.apply_vbus_bias(ua, ub, uc)
	}
}
