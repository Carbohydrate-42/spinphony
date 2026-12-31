//! 编码器机械零位标定。

use crate::math::angle::Angle;
use libm::{atan2f, cosf, sinf};

/// 编码器机械零位标定器。
///
/// 在转子被对齐（`MotorRunner` 的 `Align` 状态输出固定 d 轴电压）并稳定后，
/// 连续采样编码器机械角，使用圆平均（`sin` / `cos` 累加）避免 ±π 附近的
/// 环绕误差，样本足够后输出可用于 `MotorRunner::set_zero_position_angle`
/// 的机械零位角。
pub struct EncoderZeroCalibrator {
	target_samples: u32,
	valid_samples: u32,
	sum_sin: f32,
	sum_cos: f32,
	zero_position_angle: Option<f32>,
}

impl EncoderZeroCalibrator {
	pub fn new(sample_count: u32) -> Self {
		Self {
			target_samples: sample_count.max(1),
			valid_samples: 0,
			sum_sin: 0.0,
			sum_cos: 0.0,
			zero_position_angle: None,
		}
	}

	pub fn reset(&mut self) {
		self.valid_samples = 0;
		self.sum_sin = 0.0;
		self.sum_cos = 0.0;
		self.zero_position_angle = None;
	}

	/// 采入一个机械角样本 /rad。
	pub fn add_sample(&mut self, mechanical_angle: f32) {
		if self.zero_position_angle.is_some() || !mechanical_angle.is_finite() {
			return;
		}

		let wrapped = Angle::wrap_to_pi(mechanical_angle);
		self.sum_sin += sinf(wrapped);
		self.sum_cos += cosf(wrapped);
		self.valid_samples += 1;

		if self.valid_samples >= self.target_samples {
			self.zero_position_angle =
				Some(Angle::wrap_to_pi(atan2f(self.sum_sin, self.sum_cos)));
		}
	}

	pub fn is_done(&self) -> bool {
		self.zero_position_angle.is_some()
	}

	/// 标定得到的机械零位角 /rad；未完成时为 `None`。
	pub fn zero_position_angle(&self) -> Option<f32> {
		self.zero_position_angle
	}
}
