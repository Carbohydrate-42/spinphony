/// 动态系统统一接口，支持显式重置运行时状态。
pub trait ResetableSystem {
	type Param;
	type State;
	type Input;
	type Output;

	fn new(param: Self::Param) -> Self;
	fn set_input(&mut self, input: Self::Input);
	fn update(&mut self, dt: f32);
	fn output(&self) -> Self::Output;

	/// 清空运行时状态与输入，保留参数和标定值。
	fn reset(&mut self);
}

/// `ResetableSystem` 的简短别名。
pub use ResetableSystem as System;
