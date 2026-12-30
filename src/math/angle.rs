use core::f32::consts::PI;
use libm::floorf;

/// 角度处理工具（单位：弧度）
pub struct Angle;

impl Angle {
	/// 归一化到 `[-π, π]`
	#[inline]
	pub fn wrap_to_pi(angle: f32) -> f32 {
		let two_pi = 2.0 * PI;
		angle - two_pi * floorf((angle + PI) / two_pi)
	}

	/// 归一化到 `[0, 2π)`
	#[inline]
	pub fn wrap_to_0_to_2pi(angle: f32) -> f32 {
		let two_pi = 2.0 * PI;
		let wrapped = angle - two_pi * floorf(angle / two_pi);
		if wrapped >= two_pi {
			wrapped - two_pi
		} else {
			wrapped
		}
	}

	/// 两个角度之间的最短差值（`[-π, π]`）
	#[inline]
	pub fn diff(angle_a: f32, angle_b: f32) -> f32 {
		Self::wrap_to_pi(angle_a - angle_b)
	}

	/// 由机械角、零位角和极对数计算电角度 /rad
	#[inline]
	pub fn electrical_angle(position_meas: f32, zero_position_angle: f32, pole_pairs: u8) -> f32 {
		let mech_rel = Self::wrap_to_pi(position_meas - zero_position_angle);
		Self::wrap_to_pi(mech_rel * (pole_pairs as f32))
	}
}
