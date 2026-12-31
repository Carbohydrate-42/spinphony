use crate::control::open_loop_velocity::{
	OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use crate::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerParam,
};
use crate::control::voltage_frequency_launcher::{
	VoltageFrequencyLauncher, VoltageFrequencyLauncherParam,
};
use crate::core::execution_limiter::ExecutionLimiter;
use crate::core::system::{ResetableSystem, System};
use crate::math::angle::Angle;
use defmt_or_log::info;
use libm::fabsf;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorlessVelocityState {
	OpenLoop,
	Transition,
	ClosedLoop,
}

/// 无感速度控制从开环（V/F）切换到闭环的条件与混合时间
#[derive(Debug, Clone, Copy)]
pub struct SensorlessVelocityParam {
	/// 进入闭环允许的最大电角度误差 /rad
	pub theta_err_limit: f32,
	/// 进入闭环允许的最大 uq 误差 /V
	pub uq_err_limit: f32,
	/// 开环到闭环的角度/电压混合时间 /s
	pub blend_time: f32,
}

impl Default for SensorlessVelocityParam {
	fn default() -> Self {
		Self {
			theta_err_limit: 0.05,
			uq_err_limit: 0.005,
			blend_time: 0.2,
		}
	}
}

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

struct SensorlessVelocityInternalState {
	state: SensorlessVelocityState,
	blend: f32,
	uq_open_loop: f32,
	theta_offset: f32,
}

impl SensorlessVelocityInternalState {
	fn reset() -> Self {
		Self {
			state: SensorlessVelocityState::OpenLoop,
			blend: 0.0,
			uq_open_loop: 0.0,
			theta_offset: 0.0,
		}
	}
}

/// 无感速度模式组合块：级联速度闭环 + V/F 启动 / 开环速度 + 开环→闭环过渡。
///
/// - 开环阶段：`VoltageFrequencyLauncher` 产生 V/F 速度与电压，`OpenLoopVelocity` 积分开环电角度；
/// - 闭环阶段：`PosVelCurrCascadeController` 速度 / 电流级联直接输出 uq；
/// - 过渡阶段：开环角度 / 电压按 `blend_time` 线性混合到观测器角度 / 闭环电压。
pub struct VoltageFrequencyLauncherSensorlessVelocity {
	pole_pairs: u8,
	param: SensorlessVelocityParam,
	cascade: PosVelCurrCascadeController,
	open_loop_velocity: OpenLoopVelocity,
	voltage_frequency_launcher: VoltageFrequencyLauncher,
	input: VoltageFrequencyLauncherSensorlessVelocityInput,
	state: SensorlessVelocityInternalState,
	output: VoltageFrequencyLauncherSensorlessVelocityOutput,
	execution_limiter: ExecutionLimiter,
}

impl VoltageFrequencyLauncherSensorlessVelocity {
	pub fn new(
		pole_pairs: u8,
		param: VoltageFrequencyLauncherSensorlessVelocityParam,
	) -> Self {
		let mut cascade = PosVelCurrCascadeController::new(param.cascade_controller_param);
		cascade.set_mode(CascadeMode::Velocity);

		let mut voltage_frequency_launcher =
			VoltageFrequencyLauncher::new(param.voltage_frequency_launcher_param);
		voltage_frequency_launcher.launch();

		let open_loop_velocity = OpenLoopVelocity::new(OpenLoopVelocityParam { pole_pairs });

		Self {
			pole_pairs,
			param: param.sensorless_velocity_param,
			cascade,
			open_loop_velocity,
			voltage_frequency_launcher,
			input: VoltageFrequencyLauncherSensorlessVelocityInput::default(),
			state: SensorlessVelocityInternalState::reset(),
			output: VoltageFrequencyLauncherSensorlessVelocityOutput {
				uq: 0.0,
				theta: 0.0,
				state: SensorlessVelocityState::OpenLoop,
			},
			execution_limiter: ExecutionLimiter::new(1),
		}
	}

	pub fn set_input(&mut self, input: VoltageFrequencyLauncherSensorlessVelocityInput) {
		self.input = input;
	}

	/// 闭环：速度 → dq 电流级联，返回闭环 uq。
	fn update_closed_loop(
		&mut self,
		input: VoltageFrequencyLauncherSensorlessVelocityInput,
		dt: f32,
	) -> f32 {
		self.cascade
			.set_input(PosVelCurrCascadeControllerInput::for_velocity(
				input.velocity_ref,
				input.position_meas,
				input.velocity_meas,
				input.current_d_meas,
				input.current_q_meas,
			));
		self.cascade.update(dt);
		self.cascade.output().uq
	}

	/// 开环：V/F 启动器产生速度 / 电压，`OpenLoopVelocity` 积分开环电角度，返回 `(uq, theta)`。
	fn update_open_loop(&mut self, velocity_ref: f32, dt: f32) -> (f32, f32) {
		self.voltage_frequency_launcher.update(dt);
		let vf = self.voltage_frequency_launcher.output();

		let open_loop_velocity_ref = if self.voltage_frequency_launcher.finished() {
			velocity_ref
		} else {
			vf.velocity
		};
		self.open_loop_velocity
			.set_input(OpenLoopVelocityInput {
				velocity_ref: open_loop_velocity_ref,
				voltage_ref: vf.uq,
			});
		self.open_loop_velocity.update(dt);
		let open_loop = self.open_loop_velocity.output();
		(open_loop.uq, open_loop.theta)
	}

	pub fn update(&mut self, dt: f32) {
		let input = self.input;

		let uq_closed_loop = self.update_closed_loop(input, dt);
		let theta_smo = Angle::wrap_to_pi(input.position_meas * (self.pole_pairs as f32));
		let (uq_open_loop, theta_open_loop) =
			self.update_open_loop(input.velocity_ref, dt);

		let (uq, theta) = match self.state.state {
			SensorlessVelocityState::OpenLoop => {
				self.state.uq_open_loop = uq_open_loop;

				let theta_err = Angle::wrap_to_pi(theta_open_loop - theta_smo);
				let uq_err = self.state.uq_open_loop - uq_closed_loop;

				if self.voltage_frequency_launcher.finished()
					&& fabsf(theta_err) <= self.param.theta_err_limit
					&& fabsf(uq_err) <= self.param.uq_err_limit
				{
					self.state.theta_offset = theta_open_loop - theta_smo;
					self.state.blend = 0.0;
					self.state.state = SensorlessVelocityState::Transition;
				}

				(uq_open_loop, theta_open_loop)
			}

			SensorlessVelocityState::Transition => {
				let blend_time = self.param.blend_time;
				if blend_time > 0.0 {
					self.state.blend += dt / blend_time;
				} else {
					self.state.blend = 1.0;
				}
				if self.state.blend > 1.0 {
					self.state.blend = 1.0;
				}

				let theta_smo_aligned =
					Angle::wrap_to_pi(theta_smo + self.state.theta_offset);

				let theta = Angle::wrap_to_pi(
					(1.0 - self.state.blend) * theta_open_loop
						+ self.state.blend * theta_smo_aligned,
				);

				let uq = (1.0 - self.state.blend) * self.state.uq_open_loop
					+ self.state.blend * uq_closed_loop;

				if self.state.blend >= 1.0 {
					self.state.state = SensorlessVelocityState::ClosedLoop;
				}

				(uq, theta)
			}
			SensorlessVelocityState::ClosedLoop => {
				if self.execution_limiter.tick() {
					info!("transition to closed loop");
				}
				let theta = Angle::wrap_to_pi(theta_smo + self.state.theta_offset);
				(uq_closed_loop, theta)
			}
		};

		self.output = VoltageFrequencyLauncherSensorlessVelocityOutput {
			uq,
			theta,
			state: self.state.state,
		};
	}

	pub fn output(&self) -> VoltageFrequencyLauncherSensorlessVelocityOutput {
		self.output
	}

	pub fn reset(&mut self) {
		self.cascade.reset();
		self.open_loop_velocity.reset();
		self.voltage_frequency_launcher.reset();
		self.voltage_frequency_launcher.launch();
		self.input = VoltageFrequencyLauncherSensorlessVelocityInput::default();
		self.state = SensorlessVelocityInternalState::reset();
		self.output = VoltageFrequencyLauncherSensorlessVelocityOutput {
			uq: 0.0,
			theta: 0.0,
			state: SensorlessVelocityState::OpenLoop,
		};
		self.execution_limiter.reset();
	}
}
