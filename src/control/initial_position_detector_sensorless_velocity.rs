//! 基于初始位置检测（IPD）的无感速度控制。
//!
//! 与 [`crate::control::voltage_frequency_launcher_sensorless_velocity`] 的区别：
//! 不需要先把转子对齐到固定角度，也不依赖 V/F 曲线拖动，而是
//!
//! 1. `InitialPosition`：IPD 脉冲注入得到转子初始电角度；
//! 2. `OpenLoop`：以检测到的电角度为起点，按速度斜坡强拖加速（固定 q 轴电压）；
//! 3. `Transition`：开环角度逐渐对齐到观测器角度，电压混合到级联闭环输出；
//! 4. `ClosedLoop`：观测器闭环 + 速度 / 电流级联控制。

use crate::control::initial_position_detector::{
	InitialPositionDetector, InitialPositionDetectorInput, InitialPositionDetectorParam,
};
use crate::control::open_loop_velocity::{
	OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use crate::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerParam,
};
use crate::control::voltage_frequency_launcher_sensorless_velocity::SensorlessVelocityParam;
use crate::core::execution_limiter::ExecutionLimiter;
use crate::core::system::{ResetableSystem, System};
use crate::math::angle::Angle;
use defmt_or_log::info;
use libm::fabsf;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InitialPositionDetectorSensorlessVelocityState {
	/// 初始位置检测：多方向脉冲注入、`2θ` 拟合与极性判定
	InitialPosition,
	/// 从检测到的电角度开始的开环强拖加速（观测器尚不可用）
	OpenLoop,
	/// 开环角度 / 电压向观测器角度 / 闭环电压线性混合
	Transition,
	/// 观测器闭环速度控制
	ClosedLoop,
}

/// IPD 无感速度模式参数：级联闭环 + IPD 启动 + 开环强拖 + 开环→闭环过渡。
#[derive(Debug, Clone, Copy, Default)]
pub struct InitialPositionDetectorSensorlessVelocityParam {
	pub cascade_controller_param: PosVelCurrCascadeControllerParam,
	pub initial_position_detector_param: InitialPositionDetectorParam,
	pub sensorless_velocity_param: SensorlessVelocityParam,
	/// 开环强拖阶段的 q 轴电压 /V
	pub open_loop_voltage: f32,
	/// 开环强拖起始机械速度 /(rad/s)
	pub open_loop_velocity_start: f32,
	/// 开环强拖结束机械速度 /(rad/s)
	pub open_loop_velocity_end: f32,
	/// 开环强拖速度斜坡时间 /s
	pub open_loop_ramp_time: f32,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct InitialPositionDetectorSensorlessVelocityInput {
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
pub struct InitialPositionDetectorSensorlessVelocityOutput {
	/// d 轴电压 /V：IPD 阶段为脉冲电压，其余阶段为 0
	pub ud: f32,
	/// q 轴电压 /V
	pub uq: f32,
	/// 施加电压矢量的电角度 /rad
	pub theta: f32,
	pub state: InitialPositionDetectorSensorlessVelocityState,
}

#[derive(Debug, Clone, Copy)]
struct InternalState {
	state: InitialPositionDetectorSensorlessVelocityState,
	blend: f32,
	theta_offset: f32,
	uq_open_loop: f32,
	open_loop_elapsed: f32,
}

impl InternalState {
	fn reset() -> Self {
		Self {
			state: InitialPositionDetectorSensorlessVelocityState::InitialPosition,
			blend: 0.0,
			theta_offset: 0.0,
			uq_open_loop: 0.0,
			open_loop_elapsed: 0.0,
		}
	}
}

/// 无感速度模式组合块：IPD 初始位置检测 → 开环强拖加速 → 开环→闭环过渡 → 级联速度闭环。
///
/// - `InitialPosition` 阶段输出 IPD 的脉冲电压请求（`ud` 为脉冲幅值、`theta` 为注入方向），
///   衰减时段输出零电压；
/// - `OpenLoop` 阶段按速度斜坡从 IPD 检测到的电角度开始强拖，`OpenLoopVelocity` 积分开环电角度；
/// - `Transition` 阶段开环角度 / 电压按 `blend_time` 线性混合到观测器角度 / 闭环电压；
/// - `ClosedLoop` 阶段仅使用级联速度闭环与观测器角度。
pub struct InitialPositionDetectorSensorlessVelocity {
	pole_pairs: u8,
	sensorless_velocity_param: SensorlessVelocityParam,
	open_loop_voltage: f32,
	open_loop_velocity_start: f32,
	open_loop_velocity_end: f32,
	open_loop_ramp_time: f32,
	cascade: PosVelCurrCascadeController,
	open_loop_velocity: OpenLoopVelocity,
	detector: InitialPositionDetector,
	input: InitialPositionDetectorSensorlessVelocityInput,
	state: InternalState,
	output: InitialPositionDetectorSensorlessVelocityOutput,
	execution_limiter: ExecutionLimiter,
}

impl InitialPositionDetectorSensorlessVelocity {
	pub fn new(
		pole_pairs: u8,
		param: InitialPositionDetectorSensorlessVelocityParam,
	) -> Self {
		let mut cascade = PosVelCurrCascadeController::new(param.cascade_controller_param);
		cascade.set_mode(CascadeMode::Velocity);

		Self {
			pole_pairs,
			sensorless_velocity_param: param.sensorless_velocity_param,
			open_loop_voltage: param.open_loop_voltage,
			open_loop_velocity_start: param.open_loop_velocity_start,
			open_loop_velocity_end: param.open_loop_velocity_end,
			open_loop_ramp_time: param.open_loop_ramp_time,
			cascade,
			open_loop_velocity: OpenLoopVelocity::new(OpenLoopVelocityParam { pole_pairs }),
			detector: InitialPositionDetector::new(param.initial_position_detector_param),
			input: InitialPositionDetectorSensorlessVelocityInput::default(),
			state: InternalState::reset(),
			output: InitialPositionDetectorSensorlessVelocityOutput {
				ud: 0.0,
				uq: 0.0,
				theta: 0.0,
				state: InitialPositionDetectorSensorlessVelocityState::InitialPosition,
			},
			execution_limiter: ExecutionLimiter::new(1),
		}
	}

	pub fn set_input(&mut self, input: InitialPositionDetectorSensorlessVelocityInput) {
		self.input = input;
	}

	pub fn state(&self) -> InitialPositionDetectorSensorlessVelocityState {
		self.state.state
	}

	/// 闭环：速度 → dq 电流级联，返回闭环 `(ud, uq)`。
	fn update_closed_loop(
		&mut self,
		input: InitialPositionDetectorSensorlessVelocityInput,
		dt: f32,
	) -> (f32, f32) {
		self.cascade
			.set_input(PosVelCurrCascadeControllerInput::for_velocity(
				input.velocity_ref,
				input.position_meas,
				input.velocity_meas,
				input.current_d_meas,
				input.current_q_meas,
			));
		self.cascade.update(dt);
		let output = self.cascade.output();
		(output.ud, output.uq)
	}

	/// 开环强拖速度斜坡是否已走完。
	fn open_loop_ramp_finished(&self) -> bool {
		self.state.open_loop_elapsed >= self.open_loop_ramp_time
	}

	/// 开环：速度斜坡 + 固定 q 轴电压，`OpenLoopVelocity` 从 IPD 角度继续积分，返回 `(uq, theta)`。
	fn update_open_loop(&mut self, dt: f32) -> (f32, f32) {
		self.state.open_loop_elapsed += dt;

		let velocity = if self.open_loop_ramp_time > 0.0 {
			let ratio =
				(self.state.open_loop_elapsed / self.open_loop_ramp_time).clamp(0.0, 1.0);
			self.open_loop_velocity_start
				+ (self.open_loop_velocity_end - self.open_loop_velocity_start) * ratio
		} else {
			self.open_loop_velocity_end
		};

		self.open_loop_velocity
			.set_input(OpenLoopVelocityInput {
				velocity_ref: velocity,
				voltage_ref: self.open_loop_voltage,
			});
		self.open_loop_velocity.update(dt);
		let open_loop = self.open_loop_velocity.output();
		(open_loop.uq, open_loop.theta)
	}

	/// IPD 阶段：推进检测器，完成后把检测角作为开环起始电角度。
	fn update_initial_position(&mut self, dt: f32) {
		let input = self.input;
		self.detector.set_input(InitialPositionDetectorInput {
			current_d: input.current_d_meas,
			current_q: input.current_q_meas,
		});
		self.detector.update(dt);
		let detector_output = self.detector.output();

		if self.detector.is_done() {
			if let Some(angle) = self.detector.electrical_angle() {
				self.open_loop_velocity.set_electrical_angle(angle);
			}
			self.state.open_loop_elapsed = 0.0;
			self.state.state = InitialPositionDetectorSensorlessVelocityState::OpenLoop;
		}

		self.output = InitialPositionDetectorSensorlessVelocityOutput {
			ud: detector_output.ud,
			uq: detector_output.uq,
			theta: detector_output.theta,
			state: InitialPositionDetectorSensorlessVelocityState::InitialPosition,
		};
	}

	pub fn update(&mut self, dt: f32) {
		let input = self.input;

		if self.state.state == InitialPositionDetectorSensorlessVelocityState::InitialPosition {
			self.update_initial_position(dt);
			return;
		}

		let (ud_closed_loop, uq_closed_loop) = self.update_closed_loop(input, dt);
		let theta_smo = Angle::wrap_to_pi(input.position_meas * (self.pole_pairs as f32));
		let (uq_open_loop, theta_open_loop) = self.update_open_loop(dt);

		let (ud, uq, theta) = match self.state.state {
			InitialPositionDetectorSensorlessVelocityState::OpenLoop => {
				self.state.uq_open_loop = uq_open_loop;

				let theta_err = Angle::wrap_to_pi(theta_open_loop - theta_smo);
				let uq_err = self.state.uq_open_loop - uq_closed_loop;

				let switch_param = self.sensorless_velocity_param;
				if self.open_loop_ramp_finished()
					&& fabsf(theta_err) <= switch_param.theta_err_limit
					&& fabsf(uq_err) <= switch_param.uq_err_limit
				{
					self.state.theta_offset = theta_open_loop - theta_smo;
					self.state.blend = 0.0;
					self.state.state =
						InitialPositionDetectorSensorlessVelocityState::Transition;
				}

				(0.0, uq_open_loop, theta_open_loop)
			}
			InitialPositionDetectorSensorlessVelocityState::Transition => {
				let blend_time = self.sensorless_velocity_param.blend_time;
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

				let ud = self.state.blend * ud_closed_loop;
				let uq = (1.0 - self.state.blend) * self.state.uq_open_loop
					+ self.state.blend * uq_closed_loop;

				if self.state.blend >= 1.0 {
					self.state.state =
						InitialPositionDetectorSensorlessVelocityState::ClosedLoop;
				}

				(ud, uq, theta)
			}
			InitialPositionDetectorSensorlessVelocityState::ClosedLoop => {
				if self.execution_limiter.tick() {
					info!("transition to closed loop");
				}
				let theta = Angle::wrap_to_pi(theta_smo + self.state.theta_offset);
				(ud_closed_loop, uq_closed_loop, theta)
			}
			// 已在函数开头处理，不会到达
			InitialPositionDetectorSensorlessVelocityState::InitialPosition => {
				(0.0, 0.0, 0.0)
			}
		};

		self.output = InitialPositionDetectorSensorlessVelocityOutput {
			ud,
			uq,
			theta,
			state: self.state.state,
		};
	}

	pub fn output(&self) -> InitialPositionDetectorSensorlessVelocityOutput {
		self.output
	}

	pub fn reset(&mut self) {
		self.cascade.reset();
		self.open_loop_velocity.reset();
		self.detector.reset();
		self.input = InitialPositionDetectorSensorlessVelocityInput::default();
		self.state = InternalState::reset();
		self.output = InitialPositionDetectorSensorlessVelocityOutput {
			ud: 0.0,
			uq: 0.0,
			theta: 0.0,
			state: InitialPositionDetectorSensorlessVelocityState::InitialPosition,
		};
		self.execution_limiter.reset();
	}
}
