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

/// 控制目标命令，与传感器反馈分离。
#[derive(Debug, Clone, Copy, Default)]
pub struct Command {
	pub position_ref: f32,
	pub velocity_ref: f32,
	pub current_ref: f32,
	/// 开环速度等模式使用的电压参考（当前 `OpenLoopVelocity` 将其作为电压参考）
	pub torque_ref: f32,
}

impl Command {
	pub fn for_position(position_ref: f32) -> Self {
		Self {
			position_ref,
			..Self::default()
		}
	}

	pub fn for_velocity(velocity_ref: f32) -> Self {
		Self {
			velocity_ref,
			..Self::default()
		}
	}

	pub fn for_current(current_ref: f32) -> Self {
		Self {
			current_ref,
			..Self::default()
		}
	}

	pub fn for_open_loop_velocity(torque_ref: f32, velocity_ref: f32) -> Self {
		Self {
			torque_ref,
			velocity_ref,
			..Self::default()
		}
	}
}

/// 传感器反馈测量值，与命令分离。
#[derive(Debug, Clone, Copy, Default)]
pub struct Measurements {
	/// 机械角 /rad
	pub position_meas: f32,
	/// 机械角速度 /(rad/s)
	pub velocity_meas: f32,
	/// q 轴电流 /A
	pub current_meas: f32,
}

/// 电机生命周期状态。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorLifecycle {
	/// 停机，输出零电压矢量
	Idle,
	/// 对齐：输出固定 d 轴电压，用于传感器零位标定
	Align,
	/// 正常运行，执行当前控制模式
	Run,
	/// 故障：输出零电压矢量，并携带故障原因；需要 `clear_fault()` 后才能重新启动
	Fault(MotorFault),
}

/// 故障原因枚举。当前由外部检测后调用 `report_fault()` 上报，
/// 后续可以接上库内自动保护逻辑。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorFault {
	OverCurrent,
	OverVoltage,
	UnderVoltage,
	OverTemperature,
	Stall,
	SensorLost,
	Timeout,
	Numerical,
}

impl core::fmt::Display for MotorFault {
	fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
		f.write_str(match self {
			Self::OverCurrent => "overcurrent",
			Self::OverVoltage => "overvoltage",
			Self::UnderVoltage => "undervoltage",
			Self::OverTemperature => "over-temperature",
			Self::Stall => "stall",
			Self::SensorLost => "sensor lost",
			Self::Timeout => "timeout",
			Self::Numerical => "numerical error",
		})
	}
}

/// 状态转换失败的原因（API 调用不合法，不是硬件故障本身）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorTransitionError {
	/// 当前生命周期状态不允许该操作
	InvalidState,
	/// 电机处于故障状态，需要先 `clear_fault()`
	FaultActive(MotorFault),
}

impl core::fmt::Display for MotorTransitionError {
	fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
		match self {
			Self::InvalidState => f.write_str("invalid motor lifecycle state for this transition"),
			Self::FaultActive(fault) => write!(f, "motor fault active: {fault}"),
		}
	}
}

/// 运行时可观测的遥测快照。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Telemetry {
	pub lifecycle: MotorLifecycle,
	pub mode: MotorControlMode,
	/// (ud, uq, theta_e) /V, V, rad
	pub park_result: (f32, f32, f32),
	pub triple_phase_voltage: (f32, f32, f32),
	pub triple_phase_voltage_with_vbus_bias: (f32, f32, f32),
}

impl Telemetry {
	/// 当前故障原因；正常状态下为 `None`。
	pub fn fault(&self) -> Option<MotorFault> {
		match self.lifecycle {
			MotorLifecycle::Fault(fault) => Some(fault),
			_ => None,
		}
	}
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

	/// Align 状态输出到 d 轴的固定电压 /V
	pub align_voltage: f32,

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

/// 电机运行入口：负责生命周期状态机、模式分发、开环/无感启动流程与调制输出
pub struct MotorRunner {
	pole_pairs: u8,
	runner: MotorRunnerMode,

	command: Command,
	measurements: Measurements,
	pub state: MotorRunnerState,

	lifecycle: MotorLifecycle,
	align_voltage: f32,
	zero_position_angle: f32,

	pub modulator: Modulator,
}

impl MotorRunner {
	fn theta_by_mech_angle(position_meas: f32, zero_position_angle: f32, pole_pairs: u8) -> f32 {
		let mech_rel = Angle::wrap_to_pi(position_meas - zero_position_angle);
		Angle::wrap_to_pi(mech_rel * (pole_pairs as f32))
	}

	fn from_param(param: MotorRunnerParam) -> Self {
		let pole_pairs = param.pole_pairs;
		let modulator = Modulator::new(param.voltage_power_supply);
		let safe_output = modulator.apply_vbus_bias(0.0, 0.0, 0.0);

		Self {
			pole_pairs,
			runner: MotorRunnerMode::from_param(param.mode, pole_pairs),

			command: Command::default(),
			measurements: Measurements::default(),
			state: MotorRunnerState {
				triple_phase_voltage_with_vbus_bias: safe_output,
				triple_phase_voltage: (0.0, 0.0, 0.0),
				park_result: (0.0, 0.0, 0.0),
			},

			lifecycle: MotorLifecycle::Idle,
			align_voltage: param.align_voltage,
			zero_position_angle: param.zero_position_angle,

			modulator,
		}
	}

	pub fn new(param: MotorRunnerParam) -> Self {
		Self::from_param(param)
	}

	pub fn set_mode(&mut self, mode: MotorRunnerModeParam) {
		self.runner = MotorRunnerMode::from_param(mode, self.pole_pairs);
	}

	pub fn set_command(&mut self, command: Command) {
		self.command = command;
	}

	pub fn command(&self) -> Command {
		self.command
	}

	pub fn set_measurements(&mut self, measurements: Measurements) {
		self.measurements = measurements;
	}

	pub fn measurements(&self) -> Measurements {
		self.measurements
	}

	pub fn lifecycle(&self) -> MotorLifecycle {
		self.lifecycle
	}

	pub fn fault(&self) -> Option<MotorFault> {
		match self.lifecycle {
			MotorLifecycle::Fault(fault) => Some(fault),
			_ => None,
		}
	}

	pub fn telemetry(&self) -> Telemetry {
		Telemetry {
			lifecycle: self.lifecycle,
			mode: self.mode(),
			park_result: self.state.park_result,
			triple_phase_voltage: self.state.triple_phase_voltage,
			triple_phase_voltage_with_vbus_bias: self.state.triple_phase_voltage_with_vbus_bias,
		}
	}

	/// 进入对齐状态：输出固定 d 轴电压，用于传感器零位标定。
	pub fn align(&mut self) -> Result<(), MotorTransitionError> {
		match self.lifecycle {
			MotorLifecycle::Idle => {
				self.lifecycle = MotorLifecycle::Align;
				Ok(())
			}
			MotorLifecycle::Fault(fault) => Err(MotorTransitionError::FaultActive(fault)),
			_ => Err(MotorTransitionError::InvalidState),
		}
	}

	/// 进入运行状态。允许从 Idle / Align 启动；Fault 状态需要先 `clear_fault()`。
	pub fn start(&mut self) -> Result<(), MotorTransitionError> {
		match self.lifecycle {
			MotorLifecycle::Idle | MotorLifecycle::Align => {
				self.lifecycle = MotorLifecycle::Run;
				Ok(())
			}
			MotorLifecycle::Run => Ok(()),
			MotorLifecycle::Fault(fault) => Err(MotorTransitionError::FaultActive(fault)),
		}
	}

	/// 停止控制更新并输出零电压矢量。Fault 状态不会被 stop 清除，需要 `clear_fault()`。
	pub fn stop(&mut self) {
		if !matches!(self.lifecycle, MotorLifecycle::Fault(_)) {
			self.lifecycle = MotorLifecycle::Idle;
		}
		self.set_safe_output();
	}

	/// 上报故障并进入 Fault 状态，输出安全零电压矢量。
	pub fn report_fault(&mut self, fault: MotorFault) {
		self.lifecycle = MotorLifecycle::Fault(fault);
		self.set_safe_output();
	}

	/// 清除故障并回到 Idle 状态。
	pub fn clear_fault(&mut self) -> Result<(), MotorTransitionError> {
		match self.lifecycle {
			MotorLifecycle::Fault(_) => {
				self.lifecycle = MotorLifecycle::Idle;
				Ok(())
			}
			_ => Err(MotorTransitionError::InvalidState),
		}
	}

	pub fn is_running(&self) -> bool {
		matches!(self.lifecycle, MotorLifecycle::Run)
	}

	pub fn is_stopped(&self) -> bool {
		matches!(self.lifecycle, MotorLifecycle::Idle | MotorLifecycle::Fault(_))
	}

	pub fn set_align_voltage(&mut self, align_voltage: f32) {
		self.align_voltage = align_voltage;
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

	pub fn output(&self) -> (f32, f32, f32) {
		self.state.triple_phase_voltage_with_vbus_bias
	}

	/// 推进一个控制周期，根据生命周期状态更新输出。
	pub fn step(&mut self, dt: f32) {
		match self.lifecycle {
			MotorLifecycle::Idle | MotorLifecycle::Fault(_) => self.set_safe_output(),
			MotorLifecycle::Align => {
				let ud = self.align_voltage;
				self.emit_voltage(ud, 0.0, 0.0);
			}
			MotorLifecycle::Run => {
				let (ud, uq, theta) = self.run_active_mode(dt);
				self.emit_voltage(ud, uq, theta);
			}
		}
	}

	/// 清空当前模式控制状态、命令/测量、输出和故障，回到 Idle，保留参数与零位标定。
	pub fn reset(&mut self) {
		match &mut self.runner {
			MotorRunnerMode::Cascade(controller) => controller.reset(),
			MotorRunnerMode::OpenLoopVelocity(open_loop_velocity) => open_loop_velocity.reset(),
			MotorRunnerMode::SensorlessVelocity(sensorless) => {
				sensorless.cascade.reset();
				sensorless.sensorless_velocity.reset();
			}
		}

		self.command = Command::default();
		self.measurements = Measurements::default();
		self.lifecycle = MotorLifecycle::Idle;
		self.set_safe_output();
	}

	fn run_active_mode(&mut self, dt: f32) -> (f32, f32, f32) {
		let command = self.command;
		let measurements = self.measurements;

		match &mut self.runner {
			MotorRunnerMode::Cascade(controller) => {
				controller.set_input(PosVelCurrCascadeControllerInput {
					position_ref: command.position_ref,
					position_meas: measurements.position_meas,
					velocity_ref: command.velocity_ref,
					velocity_meas: measurements.velocity_meas,
					current_ref: command.current_ref,
					current_meas: measurements.current_meas,
					torque_ref: command.torque_ref,
				});
				controller.update(dt);
				let uq = controller.output();

				let theta = Self::theta_by_mech_angle(
					measurements.position_meas,
					self.zero_position_angle,
					self.pole_pairs,
				);

				(0.0, uq, theta)
			}
			MotorRunnerMode::OpenLoopVelocity(open_loop_velocity) => {
				open_loop_velocity.set_input(OpenLoopVelocityInput {
					velocity_ref: command.velocity_ref,
					voltage_ref: command.torque_ref,
				});
				open_loop_velocity.update(dt);
				let output = open_loop_velocity.output();

				(output.ud, output.uq, output.theta)
			}
			MotorRunnerMode::SensorlessVelocity(sensorless) => {
				let position_meas = measurements.position_meas;
				let velocity_ref = command.velocity_ref;

				sensorless.cascade.set_input(
					PosVelCurrCascadeControllerInput::for_velocity(
						velocity_ref,
						position_meas,
						measurements.velocity_meas,
						measurements.current_meas,
					),
				);
				sensorless.cascade.update(dt);
				let uq_closed_loop = sensorless.cascade.output();

				sensorless.sensorless_velocity.set_input(SensorlessVelocityInput {
					position_meas,
					velocity_ref,
					uq_closed_loop,
				});
				sensorless.sensorless_velocity.update(dt);
				let output = sensorless.sensorless_velocity.output();

				(0.0, output.uq, output.theta)
			}
		}
	}

	fn emit_voltage(&mut self, ud: f32, uq: f32, theta: f32) {
		self.state.park_result = (ud, uq, theta);
		let (ua, ub, uc) = self.modulator.svpwm(ud, uq, theta);
		self.state.triple_phase_voltage = (ua, ub, uc);
		self.state.triple_phase_voltage_with_vbus_bias =
			self.modulator.apply_vbus_bias(ua, ub, uc);
	}

	fn set_safe_output(&mut self) {
		self.state.park_result = (0.0, 0.0, 0.0);
		self.state.triple_phase_voltage = (0.0, 0.0, 0.0);
		self.state.triple_phase_voltage_with_vbus_bias =
			self.modulator.apply_vbus_bias(0.0, 0.0, 0.0);
	}
}

impl ResetableSystem for MotorRunner {
	type Param = MotorRunnerParam;
	type State = MotorRunnerState;
	type Input = (Command, Measurements);
	type Output = (f32, f32, f32);

	fn new(param: Self::Param) -> Self {
		Self::from_param(param)
	}

	fn set_input(&mut self, (command, measurements): Self::Input) {
		self.command = command;
		self.measurements = measurements;
	}

	fn update(&mut self, dt: f32) {
		self.step(dt);
	}

	fn output(&self) -> Self::Output {
		self.state.triple_phase_voltage_with_vbus_bias
	}

	fn reset(&mut self) {
		MotorRunner::reset(self);
	}
}
