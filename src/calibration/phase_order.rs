//! 相序检测。

use crate::math::angle::Angle;
use crate::math::coordinate_transform::CoordinateTransform;
use core::f32::consts::PI;
use libm::atan2f;

/// 相序检测结果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhaseOrder {
	/// 相序正常：电流矢量与施加的 β 轴电压矢量同向
	Normal,
	/// 相序反向（如 b / c 相接反）：电流矢量落在 -β 轴
	Reversed,
	/// 无法判断：未完成采样、电流过小或电流矢量不在 ±β 轴附近
	Unknown,
}

/// 相序检测器。
///
/// 在静止坐标系 β 轴（电角度 90°）施加固定电压矢量，等电流稳定后连续采入
/// 三相电流样本。正常相序下电流矢量落在 +β 轴；b / c 相序接反时电流矢量
/// 镜像到 -β 轴。样本足够后按平均电流矢量角度输出 [`PhaseOrder`]。
pub struct PhaseOrderDetector {
	target_samples: u32,
	valid_samples: u32,
	sum_alpha: f32,
	sum_beta: f32,
}

impl PhaseOrderDetector {
	pub fn new(sample_count: u32) -> Self {
		Self {
			target_samples: sample_count.max(1),
			valid_samples: 0,
			sum_alpha: 0.0,
			sum_beta: 0.0,
		}
	}

	pub fn reset(&mut self) {
		self.valid_samples = 0;
		self.sum_alpha = 0.0;
		self.sum_beta = 0.0;
	}

	/// 采入一相电流样本 `(ia, ib, ic)` /A（已完成零偏校正）。
	pub fn add_sample(&mut self, ia: f32, ib: f32, ic: f32) {
		if self.valid_samples >= self.target_samples
			|| !ia.is_finite()
			|| !ib.is_finite()
			|| !ic.is_finite()
		{
			return;
		}

		let (alpha, beta) = CoordinateTransform::clarke(ia, ib, ic);
		self.sum_alpha += alpha;
		self.sum_beta += beta;
		self.valid_samples += 1;
	}

	pub fn is_done(&self) -> bool {
		self.valid_samples >= self.target_samples
	}

	/// 根据平均电流矢量方向判断相序；样本不足或幅值过小时返回 [`PhaseOrder::Unknown`]。
	pub fn phase_order(&self) -> PhaseOrder {
		if !self.is_done() {
			return PhaseOrder::Unknown;
		}

		let alpha = self.sum_alpha;
		let beta = self.sum_beta;
		if alpha * alpha + beta * beta <= 1e-12 {
			return PhaseOrder::Unknown;
		}

		let angle = Angle::wrap_to_pi(atan2f(beta, alpha));
		let tolerance = PI / 3.0;

		if Angle::diff(angle, PI / 2.0).abs() <= tolerance {
			PhaseOrder::Normal
		} else if Angle::diff(angle, -PI / 2.0).abs() <= tolerance {
			PhaseOrder::Reversed
		} else {
			PhaseOrder::Unknown
		}
	}
}
