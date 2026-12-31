use crate::core::system::{ResetableSystem, System};
use crate::math::angle::Angle;

#[derive(Debug, Clone, Copy)]
pub struct OpenLoopVelocityParam {
	pub pole_pairs: u8,
}

pub struct OpenLoopVelocityInput {
	/// 机械角速度给定 /(rad/s)
	pub velocity_ref: f32,
	/// q 轴电压给定 /V
	pub voltage_ref: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OpenLoopVelocityOutput {
	pub ud: f32,
	pub uq: f32,
	pub theta: f32,
}

pub struct OpenLoopVelocityState {
	theta: f32,
}

/// 开环速度控制：对 q 轴电压积分得到旋转坐标角度
pub struct OpenLoopVelocity {
	param: OpenLoopVelocityParam,
	input: OpenLoopVelocityInput,
	state: OpenLoopVelocityState,
}

impl OpenLoopVelocity {
	/// 直接设置开环电角度 /rad（用于从 IPD 检测角等初始角接续）。
	pub fn set_electrical_angle(&mut self, theta: f32) {
		self.state.theta = Angle::wrap_to_pi(theta);
	}

	/// 当前开环电角度 /rad。
	pub fn electrical_angle(&self) -> f32 {
		self.state.theta
	}
}

impl System for OpenLoopVelocity {
	type Param = OpenLoopVelocityParam;
	type State = OpenLoopVelocityState;
	type Input = OpenLoopVelocityInput;
	type Output = OpenLoopVelocityOutput;

	fn new(param: Self::Param) -> Self {
		Self {
			param,
			input: OpenLoopVelocityInput {
				velocity_ref: 0.0,
				voltage_ref: 0.0,
			},
			state: OpenLoopVelocityState { theta: 0.0 },
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		self.state.theta += (self.param.pole_pairs as f32) * self.input.velocity_ref * dt;
		self.state.theta = Angle::wrap_to_pi(self.state.theta);
	}

	fn output(&self) -> Self::Output {
		OpenLoopVelocityOutput {
			ud: 0.0,
			uq: self.input.voltage_ref,
			theta: self.state.theta,
		}
	}

}

impl ResetableSystem for OpenLoopVelocity {
	fn reset(&mut self) {
		self.input = OpenLoopVelocityInput {
			velocity_ref: 0.0,
			voltage_ref: 0.0,
		};
		self.state.theta = 0.0;
	}
}
