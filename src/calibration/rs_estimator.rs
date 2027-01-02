//! 定子相电阻 Rs 估计器。
//!
//! 稳态 d 轴注入时 $u_d = R_s i_d$，即 Rs 是 `(id, ud)` 样本过原点的斜率
//! `Rs = Σ(id·ud) / Σ(id²)`。

use crate::calibration::least_squares_slope::LeastSquaresSlope;

/// 定子相电阻 Rs 估计器。
pub struct RsEstimator {
	target_samples: u32,
	samples: u32,
	lsq: LeastSquaresSlope,
}

impl RsEstimator {
	pub fn new(sample_count: u32) -> Self {
		Self {
			target_samples: sample_count.max(1),
			samples: 0,
			lsq: LeastSquaresSlope::default(),
		}
	}

	pub fn reset(&mut self) {
		self.samples = 0;
		self.lsq.reset();
	}

	/// 采入稳态 d 轴电压 / 电流样本。
	pub fn add_sample(&mut self, voltage: f32, current: f32) {
		if self.samples >= self.target_samples
			|| !voltage.is_finite()
			|| !current.is_finite()
		{
			return;
		}
		self.lsq.add(current, voltage);
		self.samples += 1;
	}

	pub fn is_done(&self) -> bool {
		self.samples >= self.target_samples
	}

	/// 估计相电阻 /Ω。
	pub fn resistance(&self) -> Option<f32> {
		if !self.is_done() {
			return None;
		}
		self.lsq.slope()
	}
}
