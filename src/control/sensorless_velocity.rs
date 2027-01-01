//! 无感速度控制：启动（V/F 强拖 或 IPD 初始角 + 强拖）→ 观测器闭环速度控制。
//!
//! # 启动方式
//!
//! 由 [`SensorlessStartupParam`] 选择：
//!
//! - [`SensorlessStartupParam::Vf`]：`VoltageFrequencyLauncher` 按速度轨迹拖动，
//!   电压沿 V/F 曲线随速度上升（`VoltageFrequencyLauncherParam`）；
//! - [`SensorlessStartupParam::Ipd`]：静止时用 IPD 脉冲注入得到转子初始电角度
//!   （`InitialPositionDetector`），再以该角度为起点、固定 q 轴电压按速度轨迹强拖；
//! - 其它启动方式（如 HFI）以后按同样方式加一个变体即可；HFI 属于观测器侧注入，
//!   与这里的“开环强拖到观测器可用”不是同一个结构，需要单独的观测器支持。
//!
//! # 状态机
//!
//! `InitialPosition`（仅 IPD，脉冲注入）→ `OpenLoop`（强拖，观测器尚不可用）
//! → `ClosedLoop`（观测器闭环速度控制）。
//!
//! # 切换到闭环
//!
//! 判据（[`SensorlessSwitchParam`]）：强拖轨迹走完，且**观测器速度与开环速度一致**
//! （低通滤波后）。开环磁场角与观测器角之间差着开环负载角，不能直接比角度。
//!
//! 交接是无扰的（bumpless transfer）：把当前开环电压矢量旋转到观测器坐标系，调用
//! 级联的 `set_state_by_output` 按这个输出电压反推其内部状态，让闭环下一拍的输出就等于它；
//! 施加角度同一切到观测器角。物理电压矢量连续，不产生电压 / 电流跳变，闭环直接用
//! 观测器角度（不保留永久 `theta_offset`）。
//!
//! # 输入约定
//!
//! `position_meas` / `velocity_meas` / `current_d_meas` / `current_q_meas` 均取
//! **观测器坐标系**（dq 电流的电角度与 `position_meas` 一致）。

use crate::control::initial_position_detect_launcher::{
	InitialPositionDetector, InitialPositionDetectorInput, InitialPositionDetectorParam,
};
use crate::control::open_loop_velocity::{
	OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use crate::control::pos_vel_curr_cascade_controller::{
	CascadeMode, PosVelCurrCascadeController, PosVelCurrCascadeControllerInput,
	PosVelCurrCascadeControllerOutput, PosVelCurrCascadeControllerParam,
};
use crate::control::interpolation_1d::{Interpolation1D, Interpolation1DParam};
use crate::control::voltage_frequency_launcher::{
	VoltageFrequencyLauncher, VoltageFrequencyLauncherParam,
};
use crate::core::system::{ResetableSystem, System};
use crate::math::angle::Angle;
use libm::fabsf;

/// 无感速度模式的状态
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorlessVelocityState {
	/// 初始位置检测（IPD 脉冲注入；仅 IPD 启动，V/F 启动直接从 `OpenLoop` 开始）
	InitialPosition,
	/// 开环强拖：按启动器的速度轨迹加速，观测器尚不可用
	OpenLoop,
	/// 观测器闭环速度控制
	ClosedLoop,
}

/// 开环 → 闭环的切换判据
#[derive(Debug, Clone, Copy)]
pub struct SensorlessSwitchParam {
	/// 允许切换的最大速度偏差（观测器速度 − 开环速度）/(rad/s)，对滤波后的值判断
	pub velocity_err_limit: f32,
	/// 切换判据的低通滤波时间常数 /s（强拖时观测器速度含纹波）；`0` 表示用瞬时值
	pub switch_filter_tf: f32,
}

impl Default for SensorlessSwitchParam {
	fn default() -> Self {
		Self {
			velocity_err_limit: 2.0,
			switch_filter_tf: 0.1,
		}
	}
}

/// IPD 启动参数：脉冲注入检测初始角 + 固定 q 轴电压按速度轨迹强拖
#[derive(Debug, Clone, Copy, Default)]
pub struct IpdStartupParam {
	pub initial_position_detector_param: InitialPositionDetectorParam,
	/// 强拖阶段的 q 轴电压 /V
	pub open_loop_voltage: f32,
	/// 强拖速度斜坡：一维插值（起点 / 终点 / 时长 / 形状）
	pub trajectory: Interpolation1DParam,
}

/// 启动方式
#[derive(Debug, Clone, Copy)]
pub enum SensorlessStartupParam {
	/// V/F 启动：速度轨迹 + V/F 曲线电压
	Vf(VoltageFrequencyLauncherParam),
	/// IPD 初始位置检测 + 固定电压强拖
	Ipd(IpdStartupParam),
}

impl Default for SensorlessStartupParam {
	fn default() -> Self {
		Self::Vf(VoltageFrequencyLauncherParam::default())
	}
}

/// 无感速度模式参数：极对数 + 级联闭环 + 启动方式 + 切换判据
#[derive(Debug, Clone, Copy)]
pub struct SensorlessVelocityParam {
	/// 极对数
	pub pole_pairs: u8,
	pub cascade_controller_param: PosVelCurrCascadeControllerParam,
	pub startup: SensorlessStartupParam,
	pub switch_param: SensorlessSwitchParam,
}

impl Default for SensorlessVelocityParam {
	fn default() -> Self {
		Self {
			pole_pairs: 1,
			cascade_controller_param: Default::default(),
			startup: Default::default(),
			switch_param: Default::default(),
		}
	}
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SensorlessVelocityInput {
	/// 观测器给出的机械角 /rad
	pub position_meas: f32,
	/// 目标机械速度 /(rad/s)
	pub velocity_ref: f32,
	/// 机械角速度反馈 /(rad/s)（观测器）
	pub velocity_meas: f32,
	/// d 轴电流反馈 /A（观测器坐标系，即与 `position_meas` 同一电角度）
	pub current_d_meas: f32,
	/// q 轴电流反馈 /A（观测器坐标系）
	pub current_q_meas: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorlessVelocityOutput {
	/// d 轴电压 /V：IPD 阶段为脉冲电压，开环阶段为 0，闭环阶段为级联输出的 ud
	pub ud: f32,
	/// q 轴电压 /V
	pub uq: f32,
	/// 施加电压矢量的电角度 /rad
	pub theta: f32,
	pub state: SensorlessVelocityState,
}

/// 启动器内部状态
enum Startup {
	Vf {
		launcher: VoltageFrequencyLauncher,
	},
	Ipd {
		detector: InitialPositionDetector,
		trajectory: Interpolation1D,
		voltage: f32,
	},
}

struct InternalState {
	state: SensorlessVelocityState,
	/// 切换判据（速度偏差）的滤波值
	velocity_err_filtered: f32,
	/// 开环阶段当前的开环速度给定 /(rad/s)
	open_loop_velocity_ref: f32,
}

impl InternalState {
	fn new(state: SensorlessVelocityState) -> Self {
		Self {
			state,
			velocity_err_filtered: 0.0,
			open_loop_velocity_ref: 0.0,
		}
	}
}

/// 一阶低通（切换判据的平均）
fn lpf_step(value: &mut f32, input: f32, tf: f32, dt: f32) {
	if tf > 0.0 {
		*value += dt / (tf + dt) * (input - *value);
	} else {
		*value = input;
	}
}

/// 无感速度控制：启动 → 开环强拖 → 观测器闭环速度控制
pub struct SensorlessVelocity {
	pole_pairs: u8,
	switch_param: SensorlessSwitchParam,
	startup: Startup,
	initial_state: SensorlessVelocityState,
	cascade: PosVelCurrCascadeController,
	open_loop_velocity: OpenLoopVelocity,
	input: SensorlessVelocityInput,
	state: InternalState,
	output: SensorlessVelocityOutput,
}

impl SensorlessVelocity {
	/// 当前所在阶段
	pub fn state(&self) -> SensorlessVelocityState {
		self.state.state
	}

	/// 闭环：速度 → dq 电流级联，返回 `(ud, uq)`。
	fn update_closed_loop(&mut self, input: SensorlessVelocityInput, dt: f32) -> (f32, f32) {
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

	/// 强拖轨迹是否已走完
	fn drag_finished(&self) -> bool {
		match &self.startup {
			Startup::Vf { launcher } => launcher.finished(),
			Startup::Ipd { trajectory, .. } => trajectory.finished(),
		}
	}

	/// 开环强拖：启动器给出速度给定与 q 轴电压，`OpenLoopVelocity` 积分开环电角度，
	/// 返回 `(uq, theta)`。
	fn update_open_loop(&mut self, dt: f32) -> (f32, f32) {
		let (velocity, uq) = match &mut self.startup {
			Startup::Vf { launcher } => {
				launcher.update(dt);
				let out = launcher.output();
				(out.velocity, out.uq)
			}
			Startup::Ipd {
				trajectory,
				voltage,
				..
			} => {
				trajectory.update(dt);
				(trajectory.output(), *voltage)
			}
		};
		self.state.open_loop_velocity_ref = velocity;

		self.open_loop_velocity
			.set_input(OpenLoopVelocityInput {
				velocity_ref: velocity,
				voltage_ref: uq,
			});
		self.open_loop_velocity.update(dt);
		let open_loop = self.open_loop_velocity.output();
		(open_loop.uq, open_loop.theta)
	}

	/// IPD 阶段：推进检测器；完成后把检测角作为强拖起始电角度并启动强拖轨迹。
	fn update_initial_position(&mut self, dt: f32) {
		let input = self.input;
		if let Startup::Ipd {
			detector,
			trajectory,
			..
		} = &mut self.startup
		{
			detector.set_input(InitialPositionDetectorInput {
				current_d: input.current_d_meas,
				current_q: input.current_q_meas,
			});
			detector.update(dt);
			let detector_output = detector.output();

			if detector.is_done() {
				if let Some(angle) = detector.electrical_angle() {
					self.open_loop_velocity.set_electrical_angle(angle);
				}
				trajectory.start();
				self.state.state = SensorlessVelocityState::OpenLoop;
			}

			self.output = SensorlessVelocityOutput {
				ud: detector_output.ud,
				uq: detector_output.uq,
				theta: detector_output.theta,
				state: SensorlessVelocityState::InitialPosition,
			};
		}
	}

	fn update_stage(&mut self, dt: f32) {
		let input = self.input;

		if self.state.state == SensorlessVelocityState::InitialPosition {
			self.update_initial_position(dt);
			return;
		}

		let theta_smo = Angle::wrap_to_pi(input.position_meas * (self.pole_pairs as f32));
		let (uq_open_loop, theta_open_loop) = self.update_open_loop(dt);

		// 级联的输入 dq 电流按约定取自观测器坐标系，与闭环阶段施加的角度 `theta_smo` 一致。
		let (ud_closed_loop, uq_closed_loop) = self.update_closed_loop(input, dt);

		let (ud, uq, theta) = match self.state.state {
			SensorlessVelocityState::OpenLoop => {
				let velocity_err = input.velocity_meas - self.state.open_loop_velocity_ref;
				lpf_step(
					&mut self.state.velocity_err_filtered,
					velocity_err,
					self.switch_param.switch_filter_tf,
					dt,
				);

				if self.drag_finished()
					&& fabsf(self.state.velocity_err_filtered)
						<= self.switch_param.velocity_err_limit
				{
					// 无扰交接：开环电压矢量换算到观测器坐标系后交给级联
					// （`set_state_by_output` 按这个输出反推其内部状态），从下一拍开始施加在
					// 观测器角度上；本拍仍按开环电压 / 开环角度输出。
					let (ud_smo, uq_smo) = Angle::rotate_vector(
						0.0,
						uq_open_loop,
						Angle::diff(theta_open_loop, theta_smo),
					);
					self.cascade.set_state_by_output(
						PosVelCurrCascadeControllerOutput {
							ud: ud_smo,
							uq: uq_smo,
						},
						dt,
					);
					self.state.state = SensorlessVelocityState::ClosedLoop;
				}

				(0.0, uq_open_loop, theta_open_loop)
			}
			SensorlessVelocityState::ClosedLoop => {
				(ud_closed_loop, uq_closed_loop, theta_smo)
			}
			// 已在函数开头处理，不会到达
			SensorlessVelocityState::InitialPosition => (0.0, 0.0, theta_smo),
		};

		self.output = SensorlessVelocityOutput {
			ud,
			uq,
			theta,
			state: self.state.state,
		};
	}

	fn reset_state(&mut self) {
		self.cascade.reset();
		self.open_loop_velocity.reset();
		match &mut self.startup {
			Startup::Vf { launcher } => {
				launcher.reset();
				launcher.launch();
			}
			Startup::Ipd {
				detector,
				trajectory,
				..
			} => {
				detector.reset();
				trajectory.reset();
			}
		}
		self.input = SensorlessVelocityInput::default();
		self.state = InternalState::new(self.initial_state);
		self.output = SensorlessVelocityOutput {
			ud: 0.0,
			uq: 0.0,
			theta: 0.0,
			state: self.initial_state,
		};
	}
}

impl System for SensorlessVelocity {
	type Param = SensorlessVelocityParam;
	type State = SensorlessVelocityState;
	type Input = SensorlessVelocityInput;
	type Output = SensorlessVelocityOutput;

	fn new(param: Self::Param) -> Self {
		let mut cascade = PosVelCurrCascadeController::new(param.cascade_controller_param);
		cascade.set_mode(CascadeMode::Velocity);

		let (startup, initial_state) = match param.startup {
			SensorlessStartupParam::Vf(launcher_param) => {
				let mut launcher = VoltageFrequencyLauncher::new(launcher_param);
				launcher.launch();
				(
					Startup::Vf { launcher },
					SensorlessVelocityState::OpenLoop,
				)
			}
			SensorlessStartupParam::Ipd(ipd) => (
				Startup::Ipd {
					detector: InitialPositionDetector::new(
						ipd.initial_position_detector_param,
					),
					trajectory: Interpolation1D::new(ipd.trajectory),
					voltage: ipd.open_loop_voltage,
				},
				SensorlessVelocityState::InitialPosition,
			),
		};

		Self {
			pole_pairs: param.pole_pairs,
			switch_param: param.switch_param,
			startup,
			initial_state,
			cascade,
			open_loop_velocity: OpenLoopVelocity::new(OpenLoopVelocityParam {
				pole_pairs: param.pole_pairs,
			}),
			input: SensorlessVelocityInput::default(),
			state: InternalState::new(initial_state),
			output: SensorlessVelocityOutput {
				ud: 0.0,
				uq: 0.0,
				theta: 0.0,
				state: initial_state,
			},
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		self.update_stage(dt);
	}

	fn output(&self) -> Self::Output {
		self.output
	}
}

impl ResetableSystem for SensorlessVelocity {
	fn reset(&mut self) {
		self.reset_state();
	}
}
