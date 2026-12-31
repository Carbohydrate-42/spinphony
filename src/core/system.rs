/// 动态系统统一接口。
pub trait System {
	type Param;
	type State;
	type Input;
	type Output;

	fn new(param: Self::Param) -> Self;
	fn set_input(&mut self, input: Self::Input);
	fn update(&mut self, dt: f32);
	fn output(&self) -> Self::Output;
}

/// 支持显式重置运行时状态的动态系统接口。
pub trait ResetableSystem: System {
	/// 清空运行时状态与输入，保留参数和标定值。
	fn reset(&mut self);
}
