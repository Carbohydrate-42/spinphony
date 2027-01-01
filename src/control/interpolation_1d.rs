//! 一维插值：把时间归一化成 `u = elapsed / duration ∈ [0, 1]`，再在 `[0, 1]` 上按形状
//! 把标量从 `value_start` 插值到 `value_end`。
//!
//! 目前支持两种形状：
//!
//! - [`InterpolationShape::Linear`]：线性插值（恒定变化率），`s(u) = u`；
//! - [`InterpolationShape::SmoothStep`]：三次 smoothstep `3u² − 2u³`，两端导数为 0，
//!   起止处没有变化率阶跃。
//!
//! `duration <= 0` 表示直接取终值（阶跃）。
//!
//! 用法与其它控制块一致：`new(param)` → `start()` 开始计时 → 每个控制周期 `update(dt)`
//! → `output()` / `value()` 取当前插值结果；`finished()` 表示区间已走完。
//! V/F 启动器与无感强拖斜坡都用它来生成速度给定。

use crate::core::system::{ResetableSystem, System};

/// 插值形状：`[0, 1]` 上把 `u` 映射成进度 `s(u)`
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum InterpolationShape {
	/// 线性插值（恒定变化率）
	#[default]
	Linear,
	/// 三次 smoothstep（`3u² − 2u³`，两端导数为 0）
	SmoothStep,
}

/// 一维插值参数
#[derive(Debug, Clone, Copy)]
pub struct Interpolation1DParam {
	/// 起点值
	pub value_start: f32,
	/// 终点值
	pub value_end: f32,
	/// 从起点到终点的时长 /s；`<= 0` 表示阶跃
	pub duration: f32,
	/// 插值形状
	pub shape: InterpolationShape,
}

impl Default for Interpolation1DParam {
	fn default() -> Self {
		Self {
			value_start: 0.0,
			value_end: 0.0,
			duration: 0.0,
			shape: InterpolationShape::Linear,
		}
	}
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InterpolationFlag {
	NotStarted,
	Running,
	Finished,
}

/// 一维插值的运行状态
pub struct Interpolation1DState {
	elapsed: f32,
	flag: InterpolationFlag,
}

/// 时间驱动的一维插值：每拍按 `dt` 推进进度，输出起点与终点之间的插值结果
pub struct Interpolation1D {
	param: Interpolation1DParam,
	state: Interpolation1DState,
}

impl Interpolation1D {
	/// 开始（或重新开始）计时：进度归零
	pub fn start(&mut self) {
		self.state.elapsed = 0.0;
		self.state.flag = if self.param.duration > 0.0 {
			InterpolationFlag::Running
		} else {
			InterpolationFlag::Finished
		};
	}

	/// 区间是否已走完
	pub fn finished(&self) -> bool {
		self.state.flag == InterpolationFlag::Finished
	}

	/// 归一化进度 `u ∈ [0, 1]`
	fn progress(&self) -> f32 {
		if self.param.duration > 0.0 {
			(self.state.elapsed / self.param.duration).clamp(0.0, 1.0)
		} else {
			1.0
		}
	}

	/// 当前插值结果
	pub fn value(&self) -> f32 {
		// 未开始时停在起点
		if self.state.flag == InterpolationFlag::NotStarted {
			return self.param.value_start;
		}
		let u = self.progress();
		let s = match self.param.shape {
			InterpolationShape::Linear => u,
			// 三次 smoothstep：s(0)=0, s(1)=1, s'(0)=s'(1)=0
			InterpolationShape::SmoothStep => u * u * (3.0 - 2.0 * u),
		};
		self.param.value_start + (self.param.value_end - self.param.value_start) * s
	}
}

impl System for Interpolation1D {
	type Param = Interpolation1DParam;
	type State = Interpolation1DState;
	type Input = ();
	type Output = f32;

	fn new(param: Self::Param) -> Self {
		Self {
			param,
			state: Interpolation1DState {
				elapsed: 0.0,
				flag: InterpolationFlag::NotStarted,
			},
		}
	}

	fn set_input(&mut self, _input: Self::Input) {}

	fn update(&mut self, dt: f32) {
		if self.state.flag != InterpolationFlag::Running {
			return;
		}
		self.state.elapsed += dt;
		if self.state.elapsed >= self.param.duration {
			self.state.elapsed = self.param.duration;
			self.state.flag = InterpolationFlag::Finished;
		}
	}

	fn output(&self) -> Self::Output {
		self.value()
	}
}

impl ResetableSystem for Interpolation1D {
	fn reset(&mut self) {
		self.state.elapsed = 0.0;
		self.state.flag = InterpolationFlag::NotStarted;
	}
}
