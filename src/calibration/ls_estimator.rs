//! 定子电感 Ls 估计器。
//!
//! 恒定电压阶跃下的 d 轴电压方程 $u_d = R_s i_d + L_s \frac{d i_d}{dt}$ 积分得
//!
//! $$
//! L_s \cdot \Delta i_d = \int u_d\,dt - R_s \int i_d\,dt
//! $$
//!
//! 第一个样本只用来建立 $i_d(0)$ 参考；之后每个样本按矩形积分累加电压 / 电流，
//! 最后 `inductance()` 给出 $L_s$。
//!
//! 相比「用 `u - R i` 对 `di/dt` 做过原点最小二乘回归」，积分形式不依赖干净的导数：
//! 噪声在积分里相互抵消，而回归的横坐标（`di/dt = 电流差分 / dt`）噪声很大，会把
//! 斜率系统性拉低，而且结果对电流低通的相位滞后非常敏感。实测同一台电机（真值
//! 0.66 mH）用导数回归在 0.58~1.53 mH 之间跳，积分形式用同样时长的窗口就稳了。

/// 定子电感 Ls 估计器。
pub struct LsEstimator {
	rs: f32,
	target_samples: u32,
	samples: u32,
	/// 第一个样本的电流 /A，$i_d(0)$
	initial_current: f32,
	/// $\int u_d\,dt$
	voltage_integral: f32,
	/// $\int i_d\,dt$
	current_integral: f32,
	/// 最后一个样本的电流 /A
	last_current: f32,
}

impl LsEstimator {
	/// `sample_count` 为总采样数，其中第一个样本用于建立 $i_d(0)$ 参考。
	pub fn new(rs: f32, sample_count: u32) -> Self {
		Self {
			rs,
			target_samples: sample_count.max(2),
			samples: 0,
			initial_current: 0.0,
			voltage_integral: 0.0,
			current_integral: 0.0,
			last_current: 0.0,
		}
	}

	pub fn reset(&mut self) {
		self.samples = 0;
		self.initial_current = 0.0;
		self.voltage_integral = 0.0;
		self.current_integral = 0.0;
		self.last_current = 0.0;
	}

	/// 采入一个周期的 d 轴电压 / 电流样本（`voltage` 是该周期施加的电压）。
	pub fn add_sample(&mut self, dt: f32, voltage: f32, current: f32) {
		if self.samples >= self.target_samples
			|| !dt.is_finite()
			|| dt <= 0.0
			|| !voltage.is_finite()
			|| !current.is_finite()
		{
			return;
		}

		if self.samples == 0 {
			// 建立 i(0)：这一拍的电压是上一个阶段施加的，不参与积分
			self.initial_current = current;
			self.last_current = current;
		} else {
			// 矩形积分：区间末的样本值代表本区间的电流，电压是本区间施加的
			self.voltage_integral += voltage * dt;
			self.current_integral += current * dt;
			self.last_current = current;
		}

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
		let delta_current = self.last_current - self.initial_current;
		if !delta_current.is_finite() || delta_current.abs() <= 1e-6 {
			return None;
		}
		let flux = self.voltage_integral - self.rs * self.current_integral;
		if !flux.is_finite() {
			return None;
		}
		Some(flux / delta_current)
	}
}
