use crate::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerParam,
};
use crate::control::open_loop_velocity::{OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam};
use crate::control::sensorless_velocity::{
	SensorlessVelocity, SensorlessVelocityInput, SensorlessVelocityParam,
};
use crate::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use crate::core::dynamic_system::DynamicSystem;
use crate::math::angle::Angle;
use crate::modulation::modulator::Modulator;

pub use crate::control::sensorless_velocity::SensorlessVelocityState;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorControlMode {
	Position,
	Velocity,
	Current,

	OpenLoopVelocity,

	SensorlessVelocity,
}

pub struct MotorRunnerParam {
	pub position_velocity_current_cascade_controller_param: PosVelCurrCascadeControllerParam,

	pub voltage_frequency_launcher_param: VoltageFrequencyLauncherParam,

	pub sensorless_velocity_param: SensorlessVelocityParam,

	pub voltage_power_supply: f32,
	pub pole_pairs: u8,

	/// mechanical angle /rad
	pub zero_position_angle: f32,

	pub mode: MotorControlMode,
}

pub struct MotorRunnerState {
	/// (ua, ub, uc)
	triple_phase_voltage_with_vbus_bias: (f32, f32, f32),
	pub triple_phase_voltage: (f32, f32, f32),

	/// (ud, uq, theta)
	pub park_result: (f32, f32, f32),
}

pub struct MotorRunnerInput {
	pub position_velocity_current_cascade_controller_input: PosVelCurrCascadeControllerInput,
}

/// 电机运行入口：负责模式分发、开环/无感启动流程与调制输出
pub struct MotorRunner {
	position_velocity_current_cascade_controller: PosVelCurrCascadeController,
	open_loop_velocity: OpenLoopVelocity,
	sensorless_velocity: SensorlessVelocity,

	input: MotorRunnerInput,
	pub state: MotorRunnerState,

	mode: MotorControlMode,
	pole_pairs: u8,
	zero_position_angle: f32,

	pub modulator: Modulator,
}

impl MotorRunner {
	fn cascade_mode(mode: MotorControlMode) -> CascadeMode {
		match mode {
			MotorControlMode::Position => CascadeMode::Position,
			MotorControlMode::Velocity
			| MotorControlMode::OpenLoopVelocity
			| MotorControlMode::SensorlessVelocity => CascadeMode::Velocity,
			MotorControlMode::Current => CascadeMode::Current,
		}
	}

	pub fn set_mode(&mut self, mode: MotorControlMode) {
		self.mode = mode;
		self.position_velocity_current_cascade_controller
			.set_mode(Self::cascade_mode(mode));
	}

	pub fn mode(&self) -> MotorControlMode {
		self.mode
	}

	pub fn set_zero_position_angle(&mut self, zero_position_angle: f32) {
		self.zero_position_angle = zero_position_angle;
	}

	pub fn get_zero_position_angle(&self) -> f32 {
		self.zero_position_angle
	}

	pub fn get_theta_by_mech_angle(&self, position_meas: f32) -> f32 {
		let mech_rel = Angle::wrap_to_pi(position_meas - self.zero_position_angle);
		Angle::wrap_to_pi(mech_rel * (self.pole_pairs as f32))
	}

	fn run_closed_loop(&mut self, dt: f32) -> (f32, f32, f32) {
		let position_meas = self
			.input
			.position_velocity_current_cascade_controller_input
			.position_meas;

		self.position_velocity_current_cascade_controller
			.set_input(PosVelCurrCascadeControllerInput {
				..self.input.position_velocity_current_cascade_controller_input
			});
		self.position_velocity_current_cascade_controller
			.update(dt);
		let uq = self.position_velocity_current_cascade_controller.output();

		let theta = self.get_theta_by_mech_angle(position_meas);

		(0.0, uq, theta)
	}

	fn run_open_loop_velocity(&mut self, dt: f32) -> (f32, f32, f32) {
		let input = &self
			.input
			.position_velocity_current_cascade_controller_input;

		self.open_loop_velocity.set_input(OpenLoopVelocityInput {
			velocity_ref: input.velocity_ref,
			voltage_ref: input.torque_ref,
		});
		self.open_loop_velocity.update(dt);
		let output = self.open_loop_velocity.output();

		(output.ud, output.uq, output.theta)
	}

	fn run_sensorless_velocity(&mut self, dt: f32) -> (f32, f32, f32) {
		let input = &self
			.input
			.position_velocity_current_cascade_controller_input;
		let position_meas = input.position_meas;
		let velocity_ref = input.velocity_ref;
		let velocity_meas = input.velocity_meas;
		let current_meas = input.current_meas;

		self.position_velocity_current_cascade_controller
			.set_input(PosVelCurrCascadeControllerInput::for_velocity(
				velocity_ref,
				position_meas,
				velocity_meas,
				current_meas,
			));
		self.position_velocity_current_cascade_controller
			.update(dt);
		let uq_closed_loop = self.position_velocity_current_cascade_controller.output();

		self.sensorless_velocity
			.set_input(SensorlessVelocityInput {
				position_meas,
				velocity_ref,
				uq_closed_loop,
			});
		self.sensorless_velocity.update(dt);
		let output = self.sensorless_velocity.output();

		(0.0, output.uq, output.theta)
	}
}

impl DynamicSystem for MotorRunner {
	type Param = MotorRunnerParam;
	type State = MotorRunnerState;
	type Input = MotorRunnerInput;
	type Output = (f32, f32, f32);

	fn new(param: Self::Param) -> Self {
		let pole_pairs = param.pole_pairs;
		let mut cascade =
			PosVelCurrCascadeController::new(param.position_velocity_current_cascade_controller_param);
		cascade.set_mode(Self::cascade_mode(param.mode));

		Self {
			position_velocity_current_cascade_controller: cascade,
			open_loop_velocity: OpenLoopVelocity::new(OpenLoopVelocityParam { pole_pairs }),
			sensorless_velocity: SensorlessVelocity::new(
				pole_pairs,
				param.voltage_frequency_launcher_param,
				param.sensorless_velocity_param,
			),

			input: MotorRunnerInput {
				position_velocity_current_cascade_controller_input: Default::default(),
			},
			state: MotorRunnerState {
				triple_phase_voltage_with_vbus_bias: (0.0, 0.0, 0.0),
				triple_phase_voltage: (0.0, 0.0, 0.0),
				park_result: (0.0, 0.0, 0.0),
			},

			mode: param.mode,
			pole_pairs: param.pole_pairs,
			zero_position_angle: param.zero_position_angle,

			modulator: Modulator::new(param.voltage_power_supply),
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		let (ud, uq, theta) = match self.mode {
			MotorControlMode::Position
			| MotorControlMode::Velocity
			| MotorControlMode::Current => self.run_closed_loop(dt),
			MotorControlMode::OpenLoopVelocity => self.run_open_loop_velocity(dt),
			MotorControlMode::SensorlessVelocity => self.run_sensorless_velocity(dt),
		};

		// pwm tuning
		self.state.park_result = (ud, uq, theta);
		let (ua, ub, uc) = self.modulator.svpwm(ud, uq, theta);
		self.state.triple_phase_voltage = (ua, ub, uc);
		self.state.triple_phase_voltage_with_vbus_bias = self.modulator.apply_vbus_bias(ua, ub, uc);
	}

	fn output(&self) -> Self::Output {
		self.state.triple_phase_voltage_with_vbus_bias
	}
}
