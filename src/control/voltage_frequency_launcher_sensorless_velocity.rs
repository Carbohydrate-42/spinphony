use crate::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerParam,
};
use crate::control::sensorless_velocity::{
	SensorlessVelocity, SensorlessVelocityInput, SensorlessVelocityParam, SensorlessVelocityState,
};
use crate::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use crate::core::system::ResetableSystem;

/// 无感速度模式专属参数：级联闭环 + V/F 启动 + 无感速度切换。
#[derive(Debug, Clone, Copy, Default)]
pub struct VoltageFrequencyLauncherSensorlessVelocityParam {
	pub cascade_controller_param: PosVelCurrCascadeControllerParam,
	pub voltage_frequency_launcher_param: VoltageFrequencyLauncherParam,
	pub sensorless_velocity_param: SensorlessVelocityParam,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct VoltageFrequencyLauncherSensorlessVelocityInput {
	/// 观测器给出的机械角 /rad
	pub position_meas: f32,
	/// 目标机械速度 /(rad/s)
	pub velocity_ref: f32,
	/// 机械角速度反馈 /(rad/s)
	pub velocity_meas: f32,
	/// d 轴电流反馈 /A
	pub current_d_meas: f32,
	/// q 轴电流反馈 /A
	pub current_q_meas: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VoltageFrequencyLauncherSensorlessVelocityOutput {
	pub uq: f32,
	pub theta: f32,
	pub state: SensorlessVelocityState,
}

/// 无感速度模式组合块：级联闭环控制器 + V/F 启动与无感切换。
pub struct VoltageFrequencyLauncherSensorlessVelocity {
	cascade: PosVelCurrCascadeController,
	sensorless_velocity: SensorlessVelocity,
	input: VoltageFrequencyLauncherSensorlessVelocityInput,
	output: VoltageFrequencyLauncherSensorlessVelocityOutput,
}

impl VoltageFrequencyLauncherSensorlessVelocity {
	pub fn new(
		pole_pairs: u8,
		param: VoltageFrequencyLauncherSensorlessVelocityParam,
	) -> Self {
		let mut cascade = PosVelCurrCascadeController::new(param.cascade_controller_param);
		cascade.set_mode(CascadeMode::Velocity);

		let sensorless_velocity = SensorlessVelocity::new(
			pole_pairs,
			param.voltage_frequency_launcher_param,
			param.sensorless_velocity_param,
		);

		Self {
			cascade,
			sensorless_velocity,
			input: VoltageFrequencyLauncherSensorlessVelocityInput::default(),
			output: VoltageFrequencyLauncherSensorlessVelocityOutput {
				uq: 0.0,
				theta: 0.0,
				state: SensorlessVelocityState::OpenLoop,
			},
		}
	}

	pub fn set_input(&mut self, input: VoltageFrequencyLauncherSensorlessVelocityInput) {
		self.input = input;
	}

	pub fn update(&mut self, dt: f32) {
		let input = self.input;

		self.cascade
			.set_input(PosVelCurrCascadeControllerInput::for_velocity(
				input.velocity_ref,
				input.position_meas,
				input.velocity_meas,
				input.current_d_meas,
				input.current_q_meas,
			));
		self.cascade.update(dt);
		let uq_closed_loop = self.cascade.output().uq;

		self.sensorless_velocity.set_input(SensorlessVelocityInput {
			position_meas: input.position_meas,
			velocity_ref: input.velocity_ref,
			uq_closed_loop,
		});
		self.sensorless_velocity.update(dt);

		let output = self.sensorless_velocity.output();
		self.output = VoltageFrequencyLauncherSensorlessVelocityOutput {
			uq: output.uq,
			theta: output.theta,
			state: output.state,
		};
	}

	pub fn output(&self) -> VoltageFrequencyLauncherSensorlessVelocityOutput {
		self.output
	}

	pub fn reset(&mut self) {
		self.cascade.reset();
		self.sensorless_velocity.reset();
		self.input = VoltageFrequencyLauncherSensorlessVelocityInput::default();
		self.output = VoltageFrequencyLauncherSensorlessVelocityOutput {
			uq: 0.0,
			theta: 0.0,
			state: SensorlessVelocityState::OpenLoop,
		};
	}
}
