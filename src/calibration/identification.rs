//! 电机参数辨识：Rs、Ls 与永磁体磁链 ψf。
//!
//! 三个估计器均使用过原点的最小二乘 `y ≈ k·x`（`k = Σ(x·y) / Σ(x²)`）：
//!
//! - `RsEstimator`：稳态 d 轴注入 `ud = Rs · id`，给 `(ud, id)` 样本；
//! - `LsEstimator`：dq 电压方程 `ud = Rs·id + Ls·di/dt`，给定 `Rs` 后给
//!   `(dt, ud, id)` 序列样本；
//! - `FluxLinkageEstimator`：稳态 q 轴 `uq = Rs·iq + ωe·ψf`（`ωe = p·ωm`），
//!   给定 `Rs` 与极对数后给 `(ωm, iq, uq)` 样本。

#[derive(Debug, Clone, Copy, Default)]
struct LeastSquaresSlope {
	samples: u32,
	sum_xx: f32,
	sum_xy: f32,
}

impl LeastSquaresSlope {
	fn reset(&mut self) {
		*self = Self::default();
	}

	fn add(&mut self, x: f32, y: f32) {
		if x.is_finite() && y.is_finite() {
			self.sum_xx += x * x;
			self.sum_xy += x * y;
			self.samples += 1;
		}
	}

	fn slope(&self) -> Option<f32> {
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

/// 定子电感 Ls 估计器。
pub struct LsEstimator {
	rs: f32,
	target_samples: u32,
	samples: u32,
	prev_current: Option<f32>,
	lsq: LeastSquaresSlope,
}

impl LsEstimator {
	/// `sample_count` 为总采样数，其中第一个样本用于建立 `di/dt` 参考。
	pub fn new(rs: f32, sample_count: u32) -> Self {
		Self {
			rs,
			target_samples: sample_count.max(2),
			samples: 0,
			prev_current: None,
			lsq: LeastSquaresSlope::default(),
		}
	}

	pub fn reset(&mut self) {
		self.samples = 0;
		self.prev_current = None;
		self.lsq.reset();
	}

	/// 采入一个周期的 d 轴电压 / 电流样本。
	pub fn add_sample(&mut self, dt: f32, voltage: f32, current: f32) {
		if self.samples >= self.target_samples
			|| !dt.is_finite()
			|| dt <= 0.0
			|| !voltage.is_finite()
			|| !current.is_finite()
		{
			return;
		}

		if let Some(prev) = self.prev_current {
			let di_dt = (current - prev) / dt;
			let back_emf = voltage - self.rs * current;
			self.lsq.add(di_dt, back_emf);
		}

		self.prev_current = Some(current);
		self.samples += 1;
	}

	pub fn is_done(&self) -> bool {
		self.samples >= self.target_samples
	}

	/// 估计相电感 /H。
	pub fn inductance(&self) -> Option<f32> {
		if !self.is_done() {
			return None;
		}
		self.lsq.slope()
	}
}

/// 永磁体磁链 ψf 估计器。
pub struct FluxLinkageEstimator {
	rs: f32,
	pole_pairs: u8,
	target_samples: u32,
	samples: u32,
	lsq: LeastSquaresSlope,
}

impl FluxLinkageEstimator {
	pub fn new(rs: f32, pole_pairs: u8, sample_count: u32) -> Self {
		Self {
			rs,
			pole_pairs,
			target_samples: sample_count.max(1),
			samples: 0,
			lsq: LeastSquaresSlope::default(),
		}
	}

	pub fn reset(&mut self) {
		self.samples = 0;
		self.lsq.reset();
	}

	/// 采入稳态 q 轴样本：`mechanical_velocity` /(rad/s)、`current_q` /A、`voltage_q` /V。
	pub fn add_sample(
		&mut self,
		mechanical_velocity: f32,
		current_q: f32,
		voltage_q: f32,
	) {
		if self.samples >= self.target_samples
			|| !mechanical_velocity.is_finite()
			|| !current_q.is_finite()
			|| !voltage_q.is_finite()
		{
			return;
		}

		let omega_e = self.pole_pairs as f32 * mechanical_velocity;
		let back_emf = voltage_q - self.rs * current_q;
		self.lsq.add(omega_e, back_emf);
		self.samples += 1;
	}

	pub fn is_done(&self) -> bool {
		self.samples >= self.target_samples
	}

	/// 估计永磁体磁链 /Wb。
	pub fn flux_linkage(&self) -> Option<f32> {
		if !self.is_done() {
			return None;
		}
		self.lsq.slope()
	}
}
