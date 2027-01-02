//! 永磁体磁链 ψf 估计器。
//!
//! 稳态 q 轴电压方程 $u_q = R_s i_q + \omega_e \psi_f$（$\omega_e = p \cdot \omega_m$），
//! 给定 `Rs` 与极对数后，ψf 是 `(ωe, uq − Rs·iq)` 样本过原点的斜率
//! `ψf = Σ(ωe·(uq − Rs·iq)) / Σ(ωe²)`。

use crate::calibration::least_squares_slope::LeastSquaresSlope;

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
