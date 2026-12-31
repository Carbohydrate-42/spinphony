use crate::control::initial_position_detector_sensorless_velocity::{
	InitialPositionDetectorSensorlessVelocity, InitialPositionDetectorSensorlessVelocityInput,
	InitialPositionDetectorSensorlessVelocityParam,
};
use crate::control::open_loop_velocity::{
	OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use crate::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerParam,
};
use crate::control::voltage_frequency_launcher_sensorless_velocity::{
	VoltageFrequencyLauncherSensorlessVelocity, VoltageFrequencyLauncherSensorlessVelocityInput,
	VoltageFrequencyLauncherSensorlessVelocityParam,
};
use crate::core::system::{ResetableSystem, System};
use crate::filter::rate_limiter::{RateLimiter, RateLimiterParam};
use crate::domain::{
	Command, Measurement, MotorFault, MotorLifecycle, MotorLifecycleControl, MotorParam,
	MotorTransitionError, MotorWarning, MotorWarningSet, ProtectionMonitor, ProtectionParam,
	Telemetry,
};
use crate::math::angle::Angle;
use crate::math::voltage_modulator::VoltageModulator;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorControlMode {
	Position,
	Velocity,
	Current,

	OpenLoopVelocity,

	VoltageFrequencyLauncherSensorlessVelocity,

	InitialPositionDetectorSensorlessVelocity,
}

/// 控制模式及其专属参数：只需为当前模式提供参数
pub enum MotorRunnerModeParam {
	Position(PosVelCurrCascadeControllerParam),
	Velocity(PosVelCurrCascadeControllerParam),
	Current(PosVelCurrCascadeControllerParam),
	OpenLoopVelocity,
	VoltageFrequencyLauncherSensorlessVelocity(
		VoltageFrequencyLauncherSensorlessVelocityParam,
	),
	InitialPositionDetectorSensorlessVelocity(
		InitialPositionDetectorSensorlessVelocityParam,
	),
}

pub struct MotorRunnerParam {
	/// 电机 / 板级参数：极对数、Rs / Ls、磁链、额定限值与母线电压窗口
	pub motor: MotorParam,

	/// mechanical angle /rad
	pub zero_position_angle: f32,

	/// Align 状态输出到 d 轴的固定电压 /V
	pub align_voltage: f32,

	/// 保护阈值与去抖配置
	pub protection: ProtectionParam,

	/// dq 电压输出变化率限制 /(V/s)，即 slew rate（压摆率 / 电压变化率）。
	/// `None` 或 `<= 0` 表示关闭限幅。
	/// 开启后启动 / 模式切换时电压从当前输出平滑过渡到控制目标，避免阶跃冲击。
	pub voltage_slew_rate: Option<f32>,

	/// 当前控制模式及其专属参数
	pub mode: MotorRunnerModeParam,
}

pub struct MotorRunnerState {
	/// (ua, ub, uc)
	pub(crate) triple_phase_voltage_with_vbus_bias: (f32, f32, f32),
	pub triple_phase_voltage: (f32, f32, f32),

	/// (ud, uq, theta)
	pub park_result: (f32, f32, f32),
}

/// 运行时只保留当前模式需要的控制块，避免未使用模式的参数和内存开销
enum MotorRunnerMode {
	Cascade(PosVelCurrCascadeController),
	OpenLoopVelocity(OpenLoopVelocity),
	VoltageFrequencyLauncherSensorlessVelocity(VoltageFrequencyLauncherSensorlessVelocity),
	InitialPositionDetectorSensorlessVelocity(
		InitialPositionDetectorSensorlessVelocity,
	),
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
			MotorRunnerModeParam::VoltageFrequencyLauncherSensorlessVelocity(param) => {
				Self::VoltageFrequencyLauncherSensorlessVelocity(
					VoltageFrequencyLauncherSensorlessVelocity::new(pole_pairs, param),
				)
			}
			MotorRunnerModeParam::InitialPositionDetectorSensorlessVelocity(param) => {
				Self::InitialPositionDetectorSensorlessVelocity(
					InitialPositionDetectorSensorlessVelocity::new(pole_pairs, param),
				)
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
	motor: MotorParam,
	runner: MotorRunnerMode,

	command: Command,
	measurement: Measurement,
	pub state: MotorRunnerState,

	lifecycle: MotorLifecycle,
	protection: ProtectionMonitor,
	align_voltage: f32,
	zero_position_angle: f32,
	/// dq 电压变化率上限 /(V/s)，即 slew rate（压摆率）
	voltage_slew_rate: Option<f32>,
	voltage_slew_limiter_ud: RateLimiter,
	voltage_slew_limiter_uq: RateLimiter,

	pub modulator: VoltageModulator,
}

impl MotorRunner {
	fn from_param(param: MotorRunnerParam) -> Self {
		let motor = param.motor;
		let modulator = VoltageModulator::new(motor.nominal_bus_voltage);
		let safe_output = modulator.apply_vbus_bias(0.0, 0.0, 0.0);

		Self {
			motor,
			runner: MotorRunnerMode::from_param(param.mode, motor.pole_pairs),

			command: Command::default(),
			measurement: Measurement::default(),
			state: MotorRunnerState {
				triple_phase_voltage_with_vbus_bias: safe_output,
				triple_phase_voltage: (0.0, 0.0, 0.0),
				park_result: (0.0, 0.0, 0.0),
			},

			lifecycle: MotorLifecycle::Idle,
			protection: ProtectionMonitor::new(param.protection),
			align_voltage: param.align_voltage,
			zero_position_angle: param.zero_position_angle,
			voltage_slew_rate: param.voltage_slew_rate,
			voltage_slew_limiter_ud: RateLimiter::new(RateLimiterParam {
				max_rate: param.voltage_slew_rate,
			}),
			voltage_slew_limiter_uq: RateLimiter::new(RateLimiterParam {
				max_rate: param.voltage_slew_rate,
			}),

			modulator,
		}
	}

	pub fn new(param: MotorRunnerParam) -> Self {
		Self::from_param(param)
	}

	/// 只在 Idle 状态允许切换控制模式；运行/对齐/故障状态需要先停机或清障。
	pub fn set_mode(&mut self, mode: MotorRunnerModeParam) -> Result<(), MotorTransitionError> {
		match self.lifecycle() {
			MotorLifecycle::Idle => {
				self.runner = MotorRunnerMode::from_param(mode, self.motor.pole_pairs);
				self.protection.reset();
				Ok(())
			}
			MotorLifecycle::Fault(fault) => Err(MotorTransitionError::FaultActive(fault)),
			_ => Err(MotorTransitionError::InvalidState),
		}
	}

	pub fn set_command(&mut self, command: Command) {
		self.command = command;
	}

	pub fn command(&self) -> Command {
		self.command
	}

	pub fn set_measurement(&mut self, measurement: Measurement) {
		self.measurement = measurement;
	}

	pub fn measurement(&self) -> Measurement {
		self.measurement
	}

	pub fn warnings(&self) -> MotorWarningSet {
		self.protection.warnings()
	}

	pub fn report_warning(&mut self, warning: MotorWarning) {
		self.protection.insert_warning(warning);
	}

	pub fn clear_warning(&mut self, warning: MotorWarning) {
		self.protection.remove_warning(warning);
	}

	pub fn clear_warnings(&mut self) {
		self.protection.clear_warnings();
	}

	pub fn set_protection_param(&mut self, param: ProtectionParam) {
		self.protection.set_param(param);
	}

	pub fn protection_param(&self) -> ProtectionParam {
		self.protection.param()
	}

	pub fn telemetry(&self) -> Telemetry {
		Telemetry {
			lifecycle: self.lifecycle(),
			mode: self.mode(),
			warnings: self.protection.warnings(),
			park_result: self.state.park_result,
			triple_phase_voltage: self.state.triple_phase_voltage,
			triple_phase_voltage_with_vbus_bias: self.state.triple_phase_voltage_with_vbus_bias,
		}
	}

	pub fn set_align_voltage(&mut self, align_voltage: f32) {
		self.align_voltage = align_voltage;
	}

	/// 设置 dq 电压 slew rate（压摆率 / 电压变化率上限，单位 V/s）
	pub fn set_voltage_slew_rate(&mut self, voltage_slew_rate: Option<f32>) {
		self.voltage_slew_rate = voltage_slew_rate;
		let param = RateLimiterParam {
			max_rate: voltage_slew_rate,
		};
		self.voltage_slew_limiter_ud.set_param(param);
		self.voltage_slew_limiter_uq.set_param(param);
	}

	pub fn voltage_slew_rate(&self) -> Option<f32> {
		self.voltage_slew_rate
	}

	pub fn mode(&self) -> MotorControlMode {
		match &self.runner {
			MotorRunnerMode::Cascade(controller) => match controller.mode() {
				CascadeMode::Position => MotorControlMode::Position,
				CascadeMode::Velocity => MotorControlMode::Velocity,
				CascadeMode::Current => MotorControlMode::Current,
			},
			MotorRunnerMode::OpenLoopVelocity(_) => MotorControlMode::OpenLoopVelocity,
			MotorRunnerMode::VoltageFrequencyLauncherSensorlessVelocity(_) => {
				MotorControlMode::VoltageFrequencyLauncherSensorlessVelocity
			}
			MotorRunnerMode::InitialPositionDetectorSensorlessVelocity(_) => {
				MotorControlMode::InitialPositionDetectorSensorlessVelocity
			}
		}
	}

	pub fn set_zero_position_angle(&mut self, zero_position_angle: f32) {
		self.zero_position_angle = zero_position_angle;
	}

	pub fn get_zero_position_angle(&self) -> f32 {
		self.zero_position_angle
	}

	pub fn get_theta_by_mech_angle(&self, position_meas: f32) -> f32 {
		Angle::electrical_angle(position_meas, self.zero_position_angle, self.motor.pole_pairs)
	}

	/// 电机 / 板级参数快照。
	pub fn motor_param(&self) -> MotorParam {
		self.motor
	}

	pub fn output(&self) -> (f32, f32, f32) {
		self.state.triple_phase_voltage_with_vbus_bias
	}

	/// 当前 modulator 使用的母线电压 /V。
	///
	/// 初始为 `MotorParam::nominal_bus_voltage`；当 `Measurement::bus_voltage`
	/// 有效（有限且 `> 0`）时更新，无效测量不会覆盖上一次有效值。
	pub fn bus_voltage(&self) -> f32 {
		self.modulator.vbus()
	}

	fn update_bus_voltage(&mut self) {
		let measured = self.measurement.bus_voltage;
		if measured.is_finite() && measured > 0.0 {
			self.modulator.set_vbus(measured);
		}
	}

	fn reset_active_mode(&mut self) {
		match &mut self.runner {
			MotorRunnerMode::Cascade(controller) => controller.reset(),
			MotorRunnerMode::OpenLoopVelocity(open_loop_velocity) => open_loop_velocity.reset(),
			MotorRunnerMode::VoltageFrequencyLauncherSensorlessVelocity(sensorless) => {
				sensorless.reset()
			}
			MotorRunnerMode::InitialPositionDetectorSensorlessVelocity(sensorless) => {
				sensorless.reset()
			}
		}
	}

	/// 按 slew rate 限制 dq 电压变化率（压摆率限幅）
	fn limit_voltage_slew(&mut self, ud: f32, uq: f32, dt: f32) -> (f32, f32) {
		self.voltage_slew_limiter_ud.set_input(ud);
		self.voltage_slew_limiter_uq.set_input(uq);
		self.voltage_slew_limiter_ud.update(dt);
		self.voltage_slew_limiter_uq.update(dt);

		(
			self.voltage_slew_limiter_ud.output(),
			self.voltage_slew_limiter_uq.output(),
		)
	}

	fn run_active_mode(&mut self, dt: f32) -> (f32, f32, f32) {
		let command = self.command;
		let measurement = self.measurement;

		match &mut self.runner {
			MotorRunnerMode::Cascade(controller) => {
				controller.set_input(PosVelCurrCascadeControllerInput {
					position_ref: command.position_ref,
					position_meas: measurement.position,
					velocity_ref: command.velocity_ref,
					velocity_meas: measurement.velocity,
					current_d_ref: command.current_d_ref,
					current_q_ref: command.current_q_ref,
					current_d_meas: measurement.current_d,
					current_q_meas: measurement.current_q,
					torque_ref: command.torque_ref,
				});
				controller.update(dt);
				let output = controller.output();

				let theta = Angle::electrical_angle(
					measurement.position,
					self.zero_position_angle,
					self.motor.pole_pairs,
				);

				(output.ud, output.uq, theta)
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
			MotorRunnerMode::VoltageFrequencyLauncherSensorlessVelocity(sensorless) => {
				sensorless.set_input(VoltageFrequencyLauncherSensorlessVelocityInput {
					position_meas: measurement.position,
					velocity_ref: command.velocity_ref,
					velocity_meas: measurement.velocity,
					current_d_meas: measurement.current_d,
					current_q_meas: measurement.current_q,
				});
				sensorless.update(dt);
				let output = sensorless.output();

				(0.0, output.uq, output.theta)
			}
			MotorRunnerMode::InitialPositionDetectorSensorlessVelocity(sensorless) => {
				sensorless.set_input(InitialPositionDetectorSensorlessVelocityInput {
					position_meas: measurement.position,
					velocity_ref: command.velocity_ref,
					velocity_meas: measurement.velocity,
					current_d_meas: measurement.current_d,
					current_q_meas: measurement.current_q,
				});
				sensorless.update(dt);
				let output = sensorless.output();

				(output.ud, output.uq, output.theta)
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
		self.update_bus_voltage();
		self.voltage_slew_limiter_ud.reset();
		self.voltage_slew_limiter_uq.reset();
		self.state.park_result = (0.0, 0.0, 0.0);
		self.state.triple_phase_voltage = (0.0, 0.0, 0.0);
		self.state.triple_phase_voltage_with_vbus_bias =
			self.modulator.apply_vbus_bias(0.0, 0.0, 0.0);
	}
}

impl MotorLifecycleControl for MotorRunner {
	fn lifecycle(&self) -> MotorLifecycle {
		self.lifecycle
	}

	fn set_lifecycle(&mut self, lifecycle: MotorLifecycle) {
		self.lifecycle = lifecycle;
		match lifecycle {
			MotorLifecycle::Idle => {
				self.reset_active_mode();
				self.protection.reset();
				self.set_safe_output();
			}
			MotorLifecycle::Fault(_) => self.set_safe_output(),
			MotorLifecycle::Align | MotorLifecycle::Run => {}
		}
	}

	fn on_safe_output(&mut self) {
		self.set_safe_output();
	}
}

impl System for MotorRunner {
	type Param = MotorRunnerParam;
	type State = MotorRunnerState;
	type Input = (Command, Measurement);
	type Output = (f32, f32, f32);

	fn new(param: Self::Param) -> Self {
		Self::from_param(param)
	}

	fn set_input(&mut self, (command, measurement): Self::Input) {
		self.command = command;
		self.measurement = measurement;
	}

	fn update(&mut self, dt: f32) {
		self.update_bus_voltage();
		let lifecycle = self.lifecycle();
		if !matches!(lifecycle, MotorLifecycle::Idle | MotorLifecycle::Fault(_)) {
			let protection = self.protection.check(dt, &self.measurement);
			if let Some(fault) = protection.fault {
				self.report_fault(fault);
				return;
			}
		}

		match lifecycle {
			MotorLifecycle::Idle | MotorLifecycle::Fault(_) => self.set_safe_output(),
			MotorLifecycle::Align => {
				let ud = self.align_voltage;
				if !ud.is_finite() {
					self.report_fault(MotorFault::Numerical);
					return;
				}
				let (ud, uq) = self.limit_voltage_slew(ud, 0.0, dt);
				if !ud.is_finite() || !uq.is_finite() {
					self.report_fault(MotorFault::Numerical);
					return;
				}
				self.emit_voltage(ud, uq, 0.0);
			}
			MotorLifecycle::Run => {
				let (ud, uq, theta) = self.run_active_mode(dt);
				if !ud.is_finite() || !uq.is_finite() || !theta.is_finite() {
					self.report_fault(MotorFault::Numerical);
					return;
				}
				let (ud, uq) = self.limit_voltage_slew(ud, uq, dt);
				if !ud.is_finite() || !uq.is_finite() {
					self.report_fault(MotorFault::Numerical);
					return;
				}
				self.emit_voltage(ud, uq, theta);
			}
		}
	}

	fn output(&self) -> Self::Output {
		self.state.triple_phase_voltage_with_vbus_bias
	}

}

impl ResetableSystem for MotorRunner {
	fn reset(&mut self) {
		self.command = Command::default();
		self.measurement = Measurement::default();
		self.set_lifecycle(MotorLifecycle::Idle);
	}
}
