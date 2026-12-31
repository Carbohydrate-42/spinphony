//! 三相电流零偏标定。

/// 三相电流零偏标定器。
///
/// 在 PWM 输出零电压矢量（或已知零电流条件）下连续采样三相电流，
/// 累加 `sample_count` 个有效样本后求平均，得到每相电流零偏。
/// 非有限样本会被忽略。
pub struct CurrentOffsetCalibrator {
	target_samples: u32,
	valid_samples: u32,
	sum_a: f32,
	sum_b: f32,
	sum_c: f32,
	offset: Option<(f32, f32, f32)>,
}

impl CurrentOffsetCalibrator {
	pub fn new(sample_count: u32) -> Self {
		Self {
			target_samples: sample_count.max(1),
			valid_samples: 0,
			sum_a: 0.0,
			sum_b: 0.0,
			sum_c: 0.0,
			offset: None,
		}
	}

	pub fn reset(&mut self) {
		self.valid_samples = 0;
		self.sum_a = 0.0;
		self.sum_b = 0.0;
		self.sum_c = 0.0;
		self.offset = None;
	}

	/// 采入一相电流样本 `(ia, ib, ic)` /A。
	pub fn add_sample(&mut self, ia: f32, ib: f32, ic: f32) {
		if self.offset.is_some() || !ia.is_finite() || !ib.is_finite() || !ic.is_finite() {
			return;
		}

		self.sum_a += ia;
		self.sum_b += ib;
		self.sum_c += ic;
		self.valid_samples += 1;

		if self.valid_samples >= self.target_samples {
			let inv = 1.0 / self.valid_samples as f32;
			self.offset = Some((self.sum_a * inv, self.sum_b * inv, self.sum_c * inv));
		}
	}

	pub fn is_done(&self) -> bool {
		self.offset.is_some()
	}

	/// 已标定的三相零偏 `(offset_a, offset_b, offset_c)` /A；未完成时为 `None`。
	pub fn offset(&self) -> Option<(f32, f32, f32)> {
		self.offset
	}

	/// 用当前零偏校正三相电流；未完成标定时原样返回。
	pub fn apply(&self, ia: f32, ib: f32, ic: f32) -> (f32, f32, f32) {
		match self.offset {
			Some((offset_a, offset_b, offset_c)) => (ia - offset_a, ib - offset_b, ic - offset_c),
			None => (ia, ib, ic),
		}
	}
}
