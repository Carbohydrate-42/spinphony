use crate::control::pid_controller::{PIDController, PIDControllerParam};
use crate::core::system::ResetableSystem;
use crate::core::frequency_divider::FrequencyDivider;
use crate::math::angle::Angle;
use core::f32::consts::PI;
use defmt_or_log::debug;

/// 级联控制器支持的模式
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CascadeMode {
	Position,
	Velocity,
	Current,
}

/// 级联控制各环的分频系数
#[derive(Debug, Clone, Copy)]
pub struct LoopDividers {
	/// 电流环分频系数（1 = 每个控制周期都计算）
	pub current: u32,
	/// 速度环分频系数
	pub velocity: u32,
	/// 位置环分频系数
	pub position: u32,
}

impl Default for LoopDividers {
	fn default() -> Self {
		Self {
			current: 1,
			velocity: 20,
			position: 100,
		}
	}
}

#[derive(Debug, Clone, Copy, Default)]
pub struct PosVelCurrCascadeControllerParam {
	pub current_loop_pid_param: PIDControllerParam,
	pub velocity_loop_pid_param: PIDControllerParam,
	pub position_loop_pid_param: PIDControllerParam,

	pub loop_dividers: LoopDividers,
}

pub struct PosVelCurrCascadeControllerState {
	uq: f32,
}

#[derive(Clone, Copy)]
pub struct PosVelCurrCascadeControllerInput {
	pub position_ref: f32,
	pub position_meas: f32,

	pub velocity_ref: f32,
	pub velocity_meas: f32,

	pub current_ref: f32,
	pub current_meas: f32,

	pub torque_ref: f32,
}

impl Default for PosVelCurrCascadeControllerInput {
	fn default() -> Self {
		Self {
			position_ref: 0.0,
			position_meas: 0.0,
			velocity_ref: 0.0,
			velocity_meas: 0.0,
			current_ref: 0.0,
			current_meas: 0.0,
			torque_ref: 0.0,
		}
	}
}

impl PosVelCurrCascadeControllerInput {
	pub fn for_position(
		position_ref: f32,
		position_meas: f32,
		velocity_meas: f32,
		current_meas: f32,
	) -> Self {
		Self {
			position_ref,
			position_meas,
			velocity_meas,
			current_meas,
			..Default::default()
		}
	}

	pub fn for_velocity(
		velocity_ref: f32,
		position_meas: f32,
		velocity_meas: f32,
		current_meas: f32,
	) -> Self {
		Self {
			position_meas,
			velocity_ref,
			velocity_meas,
			current_meas,
			..Default::default()
		}
	}

	pub fn for_sensorless_velocity(
		velocity_ref: f32,
		position_meas: f32,
		velocity_meas: f32,
		current_meas: f32,
	) -> Self {
		Self {
			position_meas,
			velocity_ref,
			velocity_meas,
			current_meas,
			..Default::default()
		}
	}

	pub fn for_current(
		current_ref: f32,
		current_meas: f32,
	) -> Self {
		Self {
			current_ref,
			current_meas,
			..Default::default()
		}
	}

	pub fn for_open_loop_velocity(
		torque_ref: f32,
		velocity_ref: f32,
	) -> Self {
		Self {
			torque_ref,
			velocity_ref,
			..Default::default()
		}
	}
}

pub struct PosVelCurrCascadeController {
	mode: CascadeMode,

	input: PosVelCurrCascadeControllerInput,
	state: PosVelCurrCascadeControllerState,

	current_loop_pid: PIDController,
	velocity_loop_pid: PIDController,
	position_loop_pid: PIDController,

	current_loop_div: FrequencyDivider,
	velocity_loop_div: FrequencyDivider,
	position_loop_div: FrequencyDivider,
	log_print_div: FrequencyDivider,
}

impl PosVelCurrCascadeController {
	pub fn set_mode(&mut self, mode: CascadeMode) {
		self.mode = mode;
	}

	pub fn mode(&self) -> CascadeMode {
		self.mode
	}
}

impl ResetableSystem for PosVelCurrCascadeController {
	type Param = PosVelCurrCascadeControllerParam;
	type State = PosVelCurrCascadeControllerState;
	type Input = PosVelCurrCascadeControllerInput;
	type Output = f32;

	fn new(param: Self::Param) -> Self {
		Self {
			input: PosVelCurrCascadeControllerInput::default(),
			state: PosVelCurrCascadeControllerState { uq: 0.0 },

			current_loop_pid: PIDController::new(param.current_loop_pid_param),
			velocity_loop_pid: PIDController::new(param.velocity_loop_pid_param),
			position_loop_pid: PIDController::new(param.position_loop_pid_param),

			current_loop_div: FrequencyDivider::new(param.loop_dividers.current),
			velocity_loop_div: FrequencyDivider::new(param.loop_dividers.velocity),
			position_loop_div: FrequencyDivider::new(param.loop_dividers.position),
			log_print_div: FrequencyDivider::new(500),

			mode: CascadeMode::Velocity,
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		// position-loop
		let velocity_ref = if self.mode == CascadeMode::Position {
			if self.position_loop_div.tick()
			{
				let pos_dt = dt * self.position_loop_div.div as f32;
				// todo : considering one more position error rectifying mode 'Multi-turn' (多圈定位)
				// 	here is 'Position' Mode (最短路径)
				self.position_loop_pid.set_input(
					Angle::wrap_to_pi(self.input.position_ref - self.input.position_meas)
				);
				self.position_loop_pid.update(pos_dt);
			}
			self.position_loop_pid.output()
		} else {
			self.input.velocity_ref
		};

		// velocity-loop
		let current_ref = if matches!(self.mode, CascadeMode::Position | CascadeMode::Velocity) {
			if self.velocity_loop_div.tick() {
				let vel_dt = dt * self.velocity_loop_div.div as f32;
				self.velocity_loop_pid.set_input(velocity_ref - self.input.velocity_meas);
				self.velocity_loop_pid.update(vel_dt);
			}
			self.velocity_loop_pid.output()
		} else {
			self.input.current_ref
		};

		// current-loop
		if self.current_loop_div.tick() {
			self.current_loop_pid.set_input(current_ref - self.input.current_meas);
			self.current_loop_pid.update(dt);
		}
		let torque_ref = self.current_loop_pid.output();

		if self.log_print_div.tick() {
			debug!(
				"dt : {}, pos_ref : {}, pos_meas : {}, vel_ref : {} (RPM : {}), vel_meas : {} (RPM : {}), curr_ref : {}, curr_meas : {}",
				dt,
				self.input.position_ref,
				self.input.position_meas,
				velocity_ref,
				velocity_ref / (2.0 * PI) * 60.0,
				self.input.velocity_meas,
				self.input.velocity_meas / (2.0 * PI) * 60.0,
				current_ref,
				self.input.current_meas,
			);
		}

		self.state.uq = torque_ref;
	}

	fn output(&self) -> Self::Output {
		self.state.uq
	}

	fn reset(&mut self) {
		self.input = PosVelCurrCascadeControllerInput::default();
		self.state.uq = 0.0;

		self.current_loop_pid.reset();
		self.velocity_loop_pid.reset();
		self.position_loop_pid.reset();

		self.current_loop_div.reset();
		self.velocity_loop_div.reset();
		self.position_loop_div.reset();
		self.log_print_div.reset();
	}
}
