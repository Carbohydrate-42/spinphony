use crate::core::system::{ResetableSystem, System};

#[derive(Debug, Clone, Copy, Default)]
pub struct RateLimiterParam {
	/// 最大变化率 /（输入输出单位每秒），即 slew rate（压摆率）；`None` 或 `<= 0` 表示关闭限幅。
	pub max_rate: Option<f32>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RateLimiterState {
	pub output: f32,
}

/// 变化率限制器：限制信号每秒钟的最大变化量。
pub struct RateLimiter {
	param: RateLimiterParam,
	input: f32,
	state: RateLimiterState,
}

impl RateLimiter {
	pub fn param(&self) -> RateLimiterParam {
		self.param
	}

	pub fn set_param(&mut self, param: RateLimiterParam) {
		self.param = param;
	}
}

impl System for RateLimiter {
	type Param = RateLimiterParam;
	type State = RateLimiterState;
	type Input = f32;
	type Output = f32;

	fn new(param: Self::Param) -> Self {
		Self {
			param,
			input: 0.0,
			state: RateLimiterState { output: 0.0 },
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		if !dt.is_finite() || dt <= 0.0 {
			return;
		}

		let Some(max_rate) = self.param.max_rate else {
			self.state.output = self.input;
			return;
		};
		if !max_rate.is_finite() || max_rate <= 0.0 {
			self.state.output = self.input;
			return;
		}

		let max_delta = max_rate * dt;
		self.state.output += (self.input - self.state.output).clamp(-max_delta, max_delta);
	}

	fn output(&self) -> Self::Output {
		self.state.output
	}

}

impl ResetableSystem for RateLimiter {
	fn reset(&mut self) {
		self.input = 0.0;
		self.state.output = 0.0;
	}
}
