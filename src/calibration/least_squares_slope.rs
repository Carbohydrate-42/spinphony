//! 过原点的最小二乘斜率 `y ≈ k·x`，`k = Σ(x·y) / Σ(x²)`。
//!
//! `RsEstimator` 与 `FluxLinkageEstimator` 都用它把一组 `(x, y)` 样本拟合成一条过
//! 原点的直线；逐点累加，不保存样本，内存固定。

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct LeastSquaresSlope {
	samples: u32,
	sum_xx: f32,
	sum_xy: f32,
}

impl LeastSquaresSlope {
	pub(crate) fn reset(&mut self) {
		*self = Self::default();
	}

	pub(crate) fn add(&mut self, x: f32, y: f32) {
		if x.is_finite() && y.is_finite() {
			self.sum_xx += x * x;
			self.sum_xy += x * y;
			self.samples += 1;
		}
	}

	pub(crate) fn slope(&self) -> Option<f32> {
		if self.samples == 0
			|| !self.sum_xx.is_finite()
			|| !self.sum_xy.is_finite()
			|| self.sum_xx <= 1e-12
		{
			None
		} else {
			Some(self.sum_xy / self.sum_xx)
		}
	}
}
