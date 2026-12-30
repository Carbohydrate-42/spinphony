use crate::control::open_loop_velocity::{
	OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use crate::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerParam,
};
use crate::control::voltage_frequency_launcher_sensorless_velocity::{
	VoltageFrequencyLauncherSensorlessVelocity, VoltageFrequencyLauncherSensorlessVelocityInput,
};
use crate::core::system::ResetableSystem;
use crate::filter::rate_limiter::{RateLimiter, RateLimiterParam};
use crate::domain::{
	Command, Measurements, MotorControlMode, MotorFault, MotorLifecycle, MotorLifecycleControl,
	MotorRunnerModeParam, MotorRunnerParam, MotorRunnerState, MotorTransitionError, MotorWarning,
	MotorWarningSet, ProtectionMonitor, ProtectionParam, Telemetry,
};
use crate::math::angle::Angle;
use crate::math::modulator::Modulator;

/// 运行时只保留当前模式需要的控制块，避免未使用模式的参数和内存开销
enum MotorRunnerMode {
	Cascade(PosVelCurrCascadeController),
	OpenLoopVelocity(OpenLoopVelocity),
	VoltageFrequencyLauncherSensorlessVelocity(VoltageFrequencyLauncherSensorlessVelocity),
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
	protection: ProtectionMonitor,
	align_voltage: f32,
	zero_position_angle: f32,
	/// dq 电压变化率上限 /(V/s)，即 slew rate（压摆率）
	voltage_slew_rate: Option<f32>,
	voltage_slew_limiter_ud: RateLimiter,
	voltage_slew_limiter_uq: RateLimiter,

	pub modulator: Modulator,
}

impl MotorRunner {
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
				self.runner = MotorRunnerMode::from_param(mode, self.pole_pairs);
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

	pub fn set_measurements(&mut self, measurements: Measurements) {
		self.measurements = measurements;
	}

	pub fn measurements(&self) -> Measurements {
		self.measurements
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
		}
	}

	pub fn set_zero_position_angle(&mut self, zero_position_angle: f32) {
		self.zero_position_angle = zero_position_angle;
	}

	pub fn get_zero_position_angle(&self) -> f32 {
		self.zero_position_angle
	}

	pub fn get_theta_by_mech_angle(&self, position_meas: f32) -> f32 {
		Angle::electrical_angle(position_meas, self.zero_position_angle, self.pole_pairs)
	}

	pub fn output(&self) -> (f32, f32, f32) {
		self.state.triple_phase_voltage_with_vbus_bias
	}

	/// 当前 modulator 使用的母线电压 /V。
	///
	/// 初始为参数中的标称 `voltage_power_supply`；当 `Measurements::bus_voltage_meas`
	/// 有效（有限且 `> 0`）时更新，无效测量不会覆盖上一次有效值。
	pub fn bus_voltage(&self) -> f32 {
		self.modulator.vbus()
	}

	fn update_bus_voltage(&mut self) {
		let measured = self.measurements.bus_voltage_meas;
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
		let measurements = self.measurements;

		match &mut self.runner {
			MotorRunnerMode::Cascade(controller) => {
				controller.set_input(PosVelCurrCascadeControllerInput {
					position_ref: command.position_ref,
					position_meas: measurements.position_meas,
					velocity_ref: command.velocity_ref,
					velocity_meas: measurements.velocity_meas,
					current_d_ref: command.current_d_ref,
					current_q_ref: command.current_q_ref,
					current_d_meas: measurements.current_d_meas,
					current_q_meas: measurements.current_q_meas,
					torque_ref: command.torque_ref,
				});
				controller.update(dt);
				let output = controller.output();

				let theta = Angle::electrical_angle(
					measurements.position_meas,
					self.zero_position_angle,
					self.pole_pairs,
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
					position_meas: measurements.position_meas,
					velocity_ref: command.velocity_ref,
					velocity_meas: measurements.velocity_meas,
					current_d_meas: measurements.current_d_meas,
					current_q_meas: measurements.current_q_meas,
				});
				sensorless.update(dt);
				let output = sensorless.output();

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
		self.update_bus_voltage();
		let lifecycle = self.lifecycle();
		if !matches!(lifecycle, MotorLifecycle::Idle | MotorLifecycle::Fault(_)) {
			let protection = self.protection.check(dt, &self.measurements);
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

	fn reset(&mut self) {
		self.command = Command::default();
		self.measurements = Measurements::default();
		self.set_lifecycle(MotorLifecycle::Idle);
	}
}
