use crate::core::system::{ResetableSystem, System};

#[derive(Debug, Clone, Copy)]
pub struct PIDControllerParam {
	pub kp: f32,
	pub ki: f32,
	pub kd: f32,
	/// absolute value
	pub output_limit: Option<f32>,
	/// absolute value
	pub integral_limit: Option<f32>,
}

impl Default for PIDControllerParam {
	fn default() -> Self {
		Self {
			kp: 0.0,
			ki: 0.0,
			kd: 0.0,
			output_limit: None,
			integral_limit: None,
		}
	}
}

pub struct PIDControllerState {
	pub integral: f32,
	pub prev_error: f32,
	pub output: f32,
	derivative_initialized: bool,
}

pub struct PIDController {
	param: PIDControllerParam,
	state: PIDControllerState,
	/// error
	input: f32,
}

impl PIDController {
	fn compute_p(&self, error: f32) -> f32 {
		self.param.kp * error
	}

	fn compute_d(&mut self, error: f32, dt: f32) -> f32 {
		if !self.state.derivative_initialized {
			self.state.prev_error = error;
			self.state.derivative_initialized = true;
			return 0.0;
		}

		let derivative = (error - self.state.prev_error) / dt;
		self.state.prev_error = error;
		self.param.kd * derivative
	}

	fn compute_i(&self) -> f32 {
		self.param.ki * self.state.integral
	}

	fn update_integral(&mut self, error: f32, dt: f32) {
		self.state.integral += error * dt;

		if let Some(limit) = self.param.integral_limit {
			let ki = self.param.ki.abs();
			if ki > 0.0 {
				let max_integral = limit.abs() / ki;
				self.state.integral = self.state.integral.clamp(-max_integral, max_integral);
			}
		}
	}

	fn clamp_output(&self, output: f32) -> f32 {
		if let Some(limit) = self.param.output_limit {
			output.clamp(-limit, limit)
		} else {
			output
		}
	}
}

impl System for PIDController {
	type Param = PIDControllerParam;
	type State = PIDControllerState;
	type Input = f32;
	type Output = f32;

	fn new(param: Self::Param) -> Self {
		Self {
			param,
			input: 0.0,
			state: PIDControllerState {
				integral: 0.0,
				prev_error: 0.0,
				output: 0.0,
				derivative_initialized: false,
			},
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		if dt <= 0.0 {
			return;
		}

		let error = self.input;

		let p = self.compute_p(error);
		let d = self.compute_d(error, dt);
		let i = self.compute_i();

		let unsat_output = p + i + d;
		let output = self.clamp_output(unsat_output);

		let saturated = unsat_output != output;

		// anti-windup
		if !saturated
			|| (output > 0.0 && error < 0.0)
			|| (output < 0.0 && error > 0.0)
		{
			self.update_integral(error, dt);
		}

		// redo compute i
		let i = self.compute_i();

		self.state.output = self.clamp_output(p + i + d);
	}

	fn output(&self) -> Self::Output {
		self.state.output
	}

}

impl ResetableSystem for PIDController {
	fn reset(&mut self) {
		self.input = 0.0;
		self.state.integral = 0.0;
		self.state.prev_error = 0.0;
		self.state.output = 0.0;
		self.state.derivative_initialized = false;
	}
}

impl PIDController {
	/// 按输出设置内部状态：按下一拍要达到的输出 `output` 反推积分项，使随后用同一 `dt` 的
	/// `update(dt)` 输出就等于 `output`；同时把微分历史对齐到当前误差（`set_input`
	/// 给入的值），避免微分冲击。用于无扰切换，调用前须先 `set_input`。
	///
	/// `ki == 0` 时积分项无法承担任意输出，只对齐微分历史并返回 `false`。
	pub fn set_state_by_output(&mut self, output: f32, dt: f32) -> bool {
		let error = self.input;
		self.state.prev_error = error;
		self.state.derivative_initialized = true;

		let ki = self.param.ki;
		if ki.abs() < f32::EPSILON {
			self.state.output = self.clamp_output(output);
			return false;
		}

		let output = self.clamp_output(output);
		// update() 先积分再算输出：积分项会多出 `error * dt`
		let mut integral = (output - self.compute_p(error)) / ki - error * dt;

		if let Some(limit) = self.param.integral_limit {
			let max_integral = limit.abs() / ki.abs();
			integral = integral.clamp(-max_integral, max_integral);
		}

		self.state.integral = integral;
		self.state.output = output;
		true
	}
}
