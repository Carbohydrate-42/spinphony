use libm::{cosf, sinf};

/// Clarke / Park 坐标变换及其逆变
pub struct CoordinateTransform;

impl CoordinateTransform {
	/// `1.0 / sqrt(3.0)`
	pub const INV_SQRT_3: f32 = 0.577_350_269_189_625_8;

	/// `sqrt(3.0)`
	pub const SQRT_3: f32 = 1.732_050_807_568_877_2;

	/// Clarke 变换：三相电流 -> αβ 静止坐标系
	#[inline]
	pub fn clarke(a: f32, b: f32, _c: f32) -> (f32, f32) {
		// ia + ib + ic = 0
		let alpha = a;
		let beta = (a + 2.0 * b) * Self::INV_SQRT_3;
		(alpha, beta)
	}

	/// Clarke 逆变换：αβ 静止坐标系 -> 三相
	#[inline]
	pub fn inverse_clarke(alpha: f32, beta: f32) -> (f32, f32, f32) {
		let a = alpha;
		let b = (Self::SQRT_3 * beta - alpha) * 0.5;
		let c = -a - b;
		(a, b, c)
	}

	/// Park 变换：αβ 静止坐标系 -> dq 旋转坐标系
	#[inline]
	pub fn park(alpha: f32, beta: f32, theta: f32) -> (f32, f32) {
		let s = sinf(theta);
		let c = cosf(theta);

		let d = alpha * c + beta * s;
		let q = -alpha * s + beta * c;

		(d, q)
	}

	/// Park 逆变换：dq 旋转坐标系 -> αβ 静止坐标系
	#[inline]
	pub fn inverse_park(d: f32, q: f32, theta: f32) -> (f32, f32) {
		let s = sinf(theta);
		let c = cosf(theta);

		let alpha = d * c - q * s;
		let beta = d * s + q * c;

		(alpha, beta)
	}

	/// 从三相电流测量 dq 电流（电角度）
	#[inline]
	pub fn measure_dq(ia: f32, ib: f32, ic: f32, theta: f32) -> (f32, f32) {
		let (alpha, beta) = Self::clarke(ia, ib, ic);
		Self::park(alpha, beta, theta)
	}

	/// 从三相电流和机械角测量 dq 电流
	#[inline]
	pub fn measure_dq_by_mech_pos(
		ia: f32,
		ib: f32,
		ic: f32,
		theta_mech: f32,
		pole_pairs: u8,
	) -> (f32, f32) {
		let (alpha, beta) = Self::clarke(ia, ib, ic);
		Self::park(alpha, beta, theta_mech * (pole_pairs as f32))
	}
}
