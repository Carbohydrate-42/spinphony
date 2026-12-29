use crate::control::voltage_frequency_launcher::{
	VoltageFrequencyLauncher, VoltageFrequencyLauncherParam,
};
use crate::core::system::ResetableSystem;
use crate::core::execution_limiter::ExecutionLimiter;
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

pub struct SensorlessVelocityInput {
	/// 观测器给出的机械角 /rad
	pub position_meas: f32,
	/// 目标机械速度 /(rad/s)
	pub velocity_ref: f32,
	/// 闭环速度/电流环输出 uq /V
	pub uq_closed_loop: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorlessVelocityOutput {
	pub uq: f32,
	pub theta: f32,
	pub state: SensorlessVelocityState,
}

struct SensorlessVelocityInternalState {
	theta_open_loop: f32,
	state: SensorlessVelocityState,
	blend: f32,
	uq_open_loop: f32,
	theta_offset: f32,
}

/// 无感速度控制：VF 启动与开环 → 闭环过渡状态机
pub struct SensorlessVelocity {
	pole_pairs: u8,
	param: SensorlessVelocityParam,
	voltage_frequency_launcher: VoltageFrequencyLauncher,
	input: SensorlessVelocityInput,
	state: SensorlessVelocityInternalState,
	output: SensorlessVelocityOutput,
	execution_limiter: ExecutionLimiter,
}

impl SensorlessVelocity {
	pub fn new(
		pole_pairs: u8,
		voltage_frequency_launcher_param: VoltageFrequencyLauncherParam,
		param: SensorlessVelocityParam,
	) -> Self {
		let mut voltage_frequency_launcher =
			VoltageFrequencyLauncher::new(voltage_frequency_launcher_param);
		voltage_frequency_launcher.launch();

		Self {
			pole_pairs,
			param,
			voltage_frequency_launcher,
			input: SensorlessVelocityInput {
				position_meas: 0.0,
				velocity_ref: 0.0,
				uq_closed_loop: 0.0,
			},
			state: SensorlessVelocityInternalState {
				theta_open_loop: 0.0,
				state: SensorlessVelocityState::OpenLoop,
				blend: 0.0,
				uq_open_loop: 0.0,
				theta_offset: 0.0,
			},
			output: SensorlessVelocityOutput {
				uq: 0.0,
				theta: 0.0,
				state: SensorlessVelocityState::OpenLoop,
			},
			execution_limiter: ExecutionLimiter::new(1),
		}
	}

	pub fn reset(&mut self) {
		self.voltage_frequency_launcher.reset();
		self.voltage_frequency_launcher.launch();

		self.input = SensorlessVelocityInput {
			position_meas: 0.0,
			velocity_ref: 0.0,
			uq_closed_loop: 0.0,
		};
		self.state = SensorlessVelocityInternalState {
			theta_open_loop: 0.0,
			state: SensorlessVelocityState::OpenLoop,
			blend: 0.0,
			uq_open_loop: 0.0,
			theta_offset: 0.0,
		};
		self.output = SensorlessVelocityOutput {
			uq: 0.0,
			theta: 0.0,
			state: SensorlessVelocityState::OpenLoop,
		};
		self.execution_limiter.reset();
	}

	pub fn set_input(&mut self, input: SensorlessVelocityInput) {
		self.input = input;
	}

	pub fn update(&mut self, dt: f32) {
		let theta_smo = Angle::wrap_to_pi(self.input.position_meas * (self.pole_pairs as f32));

		self.voltage_frequency_launcher.update(dt);
		let vf = self.voltage_frequency_launcher.output();

		let open_loop_velocity = if self.voltage_frequency_launcher.finished() {
			self.input.velocity_ref
		} else {
			vf.velocity
		};

		self.state.theta_open_loop += (self.pole_pairs as f32) * open_loop_velocity * dt;
		self.state.theta_open_loop = Angle::wrap_to_pi(self.state.theta_open_loop);

		let uq_closed_loop = self.input.uq_closed_loop;

		let (uq, theta) = match self.state.state {
			SensorlessVelocityState::OpenLoop => {
				self.state.uq_open_loop = vf.uq;

				let theta_err = Angle::wrap_to_pi(self.state.theta_open_loop - theta_smo);
				let uq_err = self.state.uq_open_loop - uq_closed_loop;

				if self.voltage_frequency_launcher.finished()
					&& fabsf(theta_err) <= self.param.theta_err_limit
					&& fabsf(uq_err) <= self.param.uq_err_limit
				{
					self.state.theta_offset = self.state.theta_open_loop - theta_smo;
					self.state.blend = 0.0;
					self.state.state = SensorlessVelocityState::Transition;
				}

				(vf.uq, self.state.theta_open_loop)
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
					(1.0 - self.state.blend) * self.state.theta_open_loop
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

		self.output = SensorlessVelocityOutput {
			uq,
			theta,
			state: self.state.state,
		};
	}

	pub fn output(&self) -> SensorlessVelocityOutput {
		self.output
	}
}
