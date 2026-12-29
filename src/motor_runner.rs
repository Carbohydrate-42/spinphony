use crate::control::open_loop_velocity::{
	OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use crate::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerParam,
};
use crate::control::sensorless_velocity::{
	SensorlessVelocity, SensorlessVelocityInput, SensorlessVelocityParam,
};
use crate::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use crate::core::system::ResetableSystem;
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

/// 无感速度模式专属参数：级联闭环 + V/F 启动 + 无感切换
#[derive(Debug, Clone, Copy, Default)]
pub struct SensorlessVelocityModeParam {
	pub cascade_controller_param: PosVelCurrCascadeControllerParam,
	pub voltage_frequency_launcher_param: VoltageFrequencyLauncherParam,
	pub sensorless_velocity_param: SensorlessVelocityParam,
}

/// 控制模式及其专属参数：只需为当前模式提供参数
pub enum MotorRunnerModeParam {
	Position(PosVelCurrCascadeControllerParam),
	Velocity(PosVelCurrCascadeControllerParam),
	Current(PosVelCurrCascadeControllerParam),
	OpenLoopVelocity,
	SensorlessVelocity(SensorlessVelocityModeParam),
}

pub struct MotorRunnerParam {
	pub pole_pairs: u8,
	pub voltage_power_supply: f32,

	/// mechanical angle /rad
	pub zero_position_angle: f32,

	/// 当前控制模式及其专属参数
	pub mode: MotorRunnerModeParam,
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

struct SensorlessVelocityRunner {
	cascade: PosVelCurrCascadeController,
	sensorless_velocity: SensorlessVelocity,
}

/// 运行时只保留当前模式需要的控制块，避免未使用模式的参数和内存开销
enum MotorRunnerMode {
	Cascade(PosVelCurrCascadeController),
	OpenLoopVelocity(OpenLoopVelocity),
	SensorlessVelocity(SensorlessVelocityRunner),
}

impl MotorRunnerMode {
	fn from_param(mode: MotorRunnerModeParam, pole_pairs: u8) -> Self {
		match mode {
			MotorRunnerModeParam::Position(param) => {
				Self::Cascade(Self::cascade_controller(param, CascadeMode::Position))
			}
			MotorRunnerModeParam::Velocity(param) => {
				Self::Cascade(Self::cascade_controller(param, CascadeMode::Velocity))
			}
			MotorRunnerModeParam::Current(param) => {
				Self::Cascade(Self::cascade_controller(param, CascadeMode::Current))
			}
			MotorRunnerModeParam::OpenLoopVelocity => Self::OpenLoopVelocity(
				OpenLoopVelocity::new(OpenLoopVelocityParam { pole_pairs }),
			),
			MotorRunnerModeParam::SensorlessVelocity(param) => {
				let cascade = Self::cascade_controller(
					param.cascade_controller_param,
					CascadeMode::Velocity,
				);
				let sensorless_velocity = SensorlessVelocity::new(
					pole_pairs,
					param.voltage_frequency_launcher_param,
					param.sensorless_velocity_param,
				);
				Self::SensorlessVelocity(SensorlessVelocityRunner {
					cascade,
					sensorless_velocity,
				})
			}
		}
	}

	fn cascade_controller(
		param: PosVelCurrCascadeControllerParam,
		mode: CascadeMode,
	) -> PosVelCurrCascadeController {
		let mut controller = PosVelCurrCascadeController::new(param);
		controller.set_mode(mode);
		controller
	}
}

/// 电机运行入口：负责模式分发、开环/无感启动流程与调制输出
pub struct MotorRunner {
	pole_pairs: u8,
	runner: MotorRunnerMode,

	input: MotorRunnerInput,
	pub state: MotorRunnerState,

	stopped: bool,
	zero_position_angle: f32,

	pub modulator: Modulator,
}

impl MotorRunner {
	fn theta_by_mech_angle(position_meas: f32, zero_position_angle: f32, pole_pairs: u8) -> f32 {
		let mech_rel = Angle::wrap_to_pi(position_meas - zero_position_angle);
		Angle::wrap_to_pi(mech_rel * (pole_pairs as f32))
	}

	pub fn set_mode(&mut self, mode: MotorRunnerModeParam) {
		self.runner = MotorRunnerMode::from_param(mode, self.pole_pairs);
	}

	/// 停止控制更新，并输出零电压矢量。不会清空控制状态，
	/// 需要重新启动时调用 `start()`，需要清状态时调用 `reset()`。
	pub fn stop(&mut self) {
		self.stopped = true;
		self.state.park_result = (0.0, 0.0, 0.0);
		self.state.triple_phase_voltage = (0.0, 0.0, 0.0);
		self.state.triple_phase_voltage_with_vbus_bias =
			self.modulator.apply_vbus_bias(0.0, 0.0, 0.0);
	}

	/// 允许控制更新继续运行，不修改已有控制状态。
	pub fn start(&mut self) {
		self.stopped = false;
	}

	pub fn is_stopped(&self) -> bool {
		self.stopped
	}

	pub fn mode(&self) -> MotorControlMode {
		match &self.runner {
			MotorRunnerMode::Cascade(controller) => match controller.mode() {
				CascadeMode::Position => MotorControlMode::Position,
				CascadeMode::Velocity => MotorControlMode::Velocity,
				CascadeMode::Current => MotorControlMode::Current,
			},
			MotorRunnerMode::OpenLoopVelocity(_) => MotorControlMode::OpenLoopVelocity,
			MotorRunnerMode::SensorlessVelocity(_) => MotorControlMode::SensorlessVelocity,
		}
	}

	pub fn set_zero_position_angle(&mut self, zero_position_angle: f32) {
		self.zero_position_angle = zero_position_angle;
	}

	pub fn get_zero_position_angle(&self) -> f32 {
		self.zero_position_angle
	}

	pub fn get_theta_by_mech_angle(&self, position_meas: f32) -> f32 {
		Self::theta_by_mech_angle(position_meas, self.zero_position_angle, self.pole_pairs)
	}
}

impl ResetableSystem for MotorRunner {
	type Param = MotorRunnerParam;
	type State = MotorRunnerState;
	type Input = MotorRunnerInput;
	type Output = (f32, f32, f32);

	fn new(param: Self::Param) -> Self {
		let pole_pairs = param.pole_pairs;

		Self {
			pole_pairs,
			runner: MotorRunnerMode::from_param(param.mode, pole_pairs),

			input: MotorRunnerInput {
				position_velocity_current_cascade_controller_input: Default::default(),
			},
			state: MotorRunnerState {
				triple_phase_voltage_with_vbus_bias: (0.0, 0.0, 0.0),
				triple_phase_voltage: (0.0, 0.0, 0.0),
				park_result: (0.0, 0.0, 0.0),
			},

			stopped: false,
			zero_position_angle: param.zero_position_angle,

			modulator: Modulator::new(param.voltage_power_supply),
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		if self.stopped {
			return;
		}

		let cascade_input = self
			.input
			.position_velocity_current_cascade_controller_input;

		let (ud, uq, theta) = match &mut self.runner {
			MotorRunnerMode::Cascade(controller) => {
				controller.set_input(cascade_input);
				controller.update(dt);
				let uq = controller.output();

				let theta = Self::theta_by_mech_angle(
					cascade_input.position_meas,
					self.zero_position_angle,
					self.pole_pairs,
				);

				(0.0, uq, theta)
			}
			MotorRunnerMode::OpenLoopVelocity(open_loop_velocity) => {
				open_loop_velocity.set_input(OpenLoopVelocityInput {
					velocity_ref: cascade_input.velocity_ref,
					voltage_ref: cascade_input.torque_ref,
				});
				open_loop_velocity.update(dt);
				let output = open_loop_velocity.output();

				(output.ud, output.uq, output.theta)
			}
			MotorRunnerMode::SensorlessVelocity(sensorless) => {
				let position_meas = cascade_input.position_meas;
				let velocity_ref = cascade_input.velocity_ref;

				sensorless
					.cascade
					.set_input(PosVelCurrCascadeControllerInput::for_velocity(
						velocity_ref,
						position_meas,
						cascade_input.velocity_meas,
						cascade_input.current_meas,
					));
				sensorless.cascade.update(dt);
				let uq_closed_loop = sensorless.cascade.output();

				sensorless
					.sensorless_velocity
					.set_input(SensorlessVelocityInput {
						position_meas,
						velocity_ref,
						uq_closed_loop,
					});
				sensorless.sensorless_velocity.update(dt);
				let output = sensorless.sensorless_velocity.output();

				(0.0, output.uq, output.theta)
			}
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

	fn reset(&mut self) {
		match &mut self.runner {
			MotorRunnerMode::Cascade(controller) => controller.reset(),
			MotorRunnerMode::OpenLoopVelocity(open_loop_velocity) => open_loop_velocity.reset(),
			MotorRunnerMode::SensorlessVelocity(sensorless) => {
				sensorless.cascade.reset();
				sensorless.sensorless_velocity.reset();
			}
		}

		self.input = MotorRunnerInput {
			position_velocity_current_cascade_controller_input: Default::default(),
		};
		self.state = MotorRunnerState {
			triple_phase_voltage_with_vbus_bias: (0.0, 0.0, 0.0),
			triple_phase_voltage: (0.0, 0.0, 0.0),
			park_result: (0.0, 0.0, 0.0),
		};
		self.stopped = false;
	}
}
