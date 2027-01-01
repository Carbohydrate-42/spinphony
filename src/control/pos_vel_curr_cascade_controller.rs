//! 位置 / 速度 / d-q 双轴电流级联控制器。
//!
//! # d/q 轴说明
//!
//! - 磁场定向后，d 轴与转子磁链同向；`id` 是定子电流的 d 轴分量，
//!   用来建立或削弱定子磁链（弱磁时通常给负 `id_ref`），它本身不直接产生 SPMSM 的有功转矩。
//! - q 轴是转矩轴。表贴式 SPMSM（`Ld = Lq`）的电磁转矩近似为
//!   `T_e = 1.5 * p * psi_f * iq`；凸极 IPMSM 还会多出一项磁阻转矩
//!   `1.5 * p * (Ld - Lq) * id * iq`。
//! - 因此 SPMSM 正常运行时通常令 `id_ref = 0`，主要由 q 轴电流环控制转矩。
//! - 仍然保留 d 轴电流闭环的原因：维持 `id = 0` 以抑制交叉耦合和参数误差、
//!   输出完整的 `(ud, uq)` 电压矢量、并给后续的弱磁控制 / MTPA / 交叉耦合前馈解耦留接口。
//! - 当前实现仅包含 d/q 两轴独立 PI 电流环，尚未实现交叉耦合前馈解耦、弱磁和 MTPA。

use crate::control::pid_controller::{PIDController, PIDControllerParam};
use crate::core::system::{ResetableSystem, System};
use crate::core::frequency_divider::FrequencyDivider;
use crate::math::angle::Angle;
use core::f32::consts::PI;
use defmt_or_log::debug;
use libm::sqrtf;

/// 三级环（位置 / 速度 / dq 电流）的统一输出限幅器配置。
///
/// 在位置 / 速度 / dq 电流各级联环之间统一限制参考量，避免每个 PID 各自配置
/// 输出限幅时出现不一致。所有字段为 `None` 时表示不限制该量。
#[derive(Debug, Clone, Copy, Default)]
pub struct TripleLoopOutputLimiter {
	/// 最大 q 轴（转矩）电流 /A
	pub max_torque_current: Option<f32>,
	/// 最大 dq 合成电流矢量幅值 /A
	pub max_current: Option<f32>,
	/// 最大机械角速度 /(rad/s)
	pub max_velocity: Option<f32>,
	/// 最大位置误差 /rad
	pub max_position_error: Option<f32>,
}

impl TripleLoopOutputLimiter {
	#[inline]
	pub fn limit_position_error(&self, error: f32) -> f32 {
		Self::clamp_abs(error, self.max_position_error)
	}

	#[inline]
	pub fn limit_velocity(&self, velocity: f32) -> f32 {
		Self::clamp_abs(velocity, self.max_velocity)
	}

	/// 限制 dq 电流参考：先限制 q 轴转矩电流，再按合成矢量幅值等比缩放。
	pub fn limit_current(&self, id_ref: f32, iq_ref: f32) -> (f32, f32) {
		let iq_ref = Self::clamp_abs(iq_ref, self.max_torque_current);

		match self.max_current {
			Some(limit) if limit.is_finite() && limit >= 0.0 => {
				let magnitude_sq = id_ref * id_ref + iq_ref * iq_ref;
				let limit_sq = limit * limit;
				if magnitude_sq > limit_sq && magnitude_sq > 0.0 {
					let scale = limit / sqrtf(magnitude_sq);
					(id_ref * scale, iq_ref * scale)
				} else {
					(id_ref, iq_ref)
				}
			}
			_ => (id_ref, iq_ref),
		}
	}

	fn clamp_abs(value: f32, limit: Option<f32>) -> f32 {
		match limit {
			Some(limit) if limit.is_finite() && limit >= 0.0 => value.clamp(-limit, limit),
			_ => value,
		}
	}
}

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
	pub current_d_loop_pid_param: PIDControllerParam,
	pub current_q_loop_pid_param: PIDControllerParam,
	pub velocity_loop_pid_param: PIDControllerParam,
	pub position_loop_pid_param: PIDControllerParam,

	/// 位置 / 速度 / dq 电流统一限幅器
	pub output_limiter: TripleLoopOutputLimiter,
	pub loop_dividers: LoopDividers,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PosVelCurrCascadeControllerOutput {
	pub ud: f32,
	pub uq: f32,
}

pub struct PosVelCurrCascadeControllerState {
	output: PosVelCurrCascadeControllerOutput,
}

#[derive(Clone, Copy)]
pub struct PosVelCurrCascadeControllerInput {
	pub position_ref: f32,
	pub position_meas: f32,

	pub velocity_ref: f32,
	pub velocity_meas: f32,

	/// d 轴电流参考 /A（通常为 0，弱磁时为负值）
	pub current_d_ref: f32,
	/// q 轴电流参考 /A（转矩电流）
	pub current_q_ref: f32,
	/// d 轴电流反馈 /A
	pub current_d_meas: f32,
	/// q 轴电流反馈 /A
	pub current_q_meas: f32,

	pub torque_ref: f32,
}

impl Default for PosVelCurrCascadeControllerInput {
	fn default() -> Self {
		Self {
			position_ref: 0.0,
			position_meas: 0.0,
			velocity_ref: 0.0,
			velocity_meas: 0.0,
			current_d_ref: 0.0,
			current_q_ref: 0.0,
			current_d_meas: 0.0,
			current_q_meas: 0.0,
			torque_ref: 0.0,
		}
	}
}

impl PosVelCurrCascadeControllerInput {
	pub fn for_position(
		position_ref: f32,
		position_meas: f32,
		velocity_meas: f32,
		current_d_meas: f32,
		current_q_meas: f32,
	) -> Self {
		Self {
			position_ref,
			position_meas,
			velocity_meas,
			current_d_meas,
			current_q_meas,
			..Default::default()
		}
	}

	pub fn for_velocity(
		velocity_ref: f32,
		position_meas: f32,
		velocity_meas: f32,
		current_d_meas: f32,
		current_q_meas: f32,
	) -> Self {
		Self {
			position_meas,
			velocity_ref,
			velocity_meas,
			current_d_meas,
			current_q_meas,
			..Default::default()
		}
	}

	pub fn for_current(
		current_d_ref: f32,
		current_q_ref: f32,
		current_d_meas: f32,
		current_q_meas: f32,
	) -> Self {
		Self {
			current_d_ref,
			current_q_ref,
			current_d_meas,
			current_q_meas,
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
	output_limiter: TripleLoopOutputLimiter,

	input: PosVelCurrCascadeControllerInput,
	state: PosVelCurrCascadeControllerState,

	current_d_loop_pid: PIDController,
	current_q_loop_pid: PIDController,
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

	/// 按输出设置内部状态：按当前输入逐级算出参考，再按下一拍要达到的输出 `output` 反推
	/// 各级 PID 的内部状态，使随后用同一 `dt` 的 `update(dt)` 的输出就等于 `output`
	/// —— 速度环输出等于当前实测 `iq`（电流环误差为 0），d / q 电流环输出等于给定
	/// `(ud, uq)`，用于从开环（或外部电压源）无扰接管到速度闭环：切换瞬间不产生
	/// 电压 / 电流跳变。调用前须先用 `set_input` 给入下一拍的输入。
	///
	/// `CascadeMode::Velocity` 下含义完整；`ki == 0` 的环无法承担任意输出，此时返回
	/// `false`。
	pub fn set_state_by_output(&mut self, output: PosVelCurrCascadeControllerOutput, dt: f32) -> bool {
		let id_meas = self.input.current_d_meas;
		let iq_meas = self.input.current_q_meas;

		let velocity_ref = self.output_limiter.limit_velocity(self.input.velocity_ref);
		let (d_ref, q_ref) = self
			.output_limiter
			.limit_current(self.input.current_d_ref, iq_meas);

		self.velocity_loop_pid
			.set_input(velocity_ref - self.input.velocity_meas);
		self.current_d_loop_pid.set_input(d_ref - id_meas);
		self.current_q_loop_pid.set_input(q_ref - iq_meas);

		let mut ok = self.velocity_loop_pid.set_state_by_output(q_ref, dt);
		ok &= self.current_d_loop_pid.set_state_by_output(output.ud, dt);
		ok &= self.current_q_loop_pid.set_state_by_output(output.uq, dt);

		self.state.output = output;
		ok
	}
}

impl System for PosVelCurrCascadeController {
	type Param = PosVelCurrCascadeControllerParam;
	type State = PosVelCurrCascadeControllerState;
	type Input = PosVelCurrCascadeControllerInput;
	type Output = PosVelCurrCascadeControllerOutput;

	fn new(param: Self::Param) -> Self {
		Self {
			output_limiter: param.output_limiter,
			input: PosVelCurrCascadeControllerInput::default(),
			state: PosVelCurrCascadeControllerState {
				output: PosVelCurrCascadeControllerOutput::default(),
			},

			current_d_loop_pid: PIDController::new(param.current_d_loop_pid_param),
			current_q_loop_pid: PIDController::new(param.current_q_loop_pid_param),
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
			if self.position_loop_div.tick() {
				let pos_dt = dt * self.position_loop_div.div as f32;
				// NOTE : 当前按最短路径（±π）处理位置误差，多圈定位尚未实现
				let position_error = self.output_limiter.limit_position_error(
					Angle::wrap_to_pi(self.input.position_ref - self.input.position_meas),
				);
				self.position_loop_pid.set_input(position_error);
				self.position_loop_pid.update(pos_dt);
			}
			self.position_loop_pid.output()
		} else {
			self.input.velocity_ref
		};
		let velocity_ref = self.output_limiter.limit_velocity(velocity_ref);

		// velocity-loop
		let current_q_ref = if matches!(self.mode, CascadeMode::Position | CascadeMode::Velocity) {
			if self.velocity_loop_div.tick() {
				let vel_dt = dt * self.velocity_loop_div.div as f32;
				self.velocity_loop_pid
					.set_input(velocity_ref - self.input.velocity_meas);
				self.velocity_loop_pid.update(vel_dt);
			}
			self.velocity_loop_pid.output()
		} else {
			self.input.current_q_ref
		};
		let (current_d_ref, current_q_ref) = self
			.output_limiter
			.limit_current(self.input.current_d_ref, current_q_ref);

		// 电流环：d 轴维持磁链/弱磁电流，q 轴控制转矩电流
		if self.current_loop_div.tick() {
			self.current_d_loop_pid
				.set_input(current_d_ref - self.input.current_d_meas);
			self.current_d_loop_pid.update(dt);

			self.current_q_loop_pid
				.set_input(current_q_ref - self.input.current_q_meas);
			self.current_q_loop_pid.update(dt);
		}
		let ud = self.current_d_loop_pid.output();
		let uq = self.current_q_loop_pid.output();

		if self.log_print_div.tick() {
			debug!(
				"dt : {}, pos_ref : {}, pos_meas : {}, vel_ref : {} (RPM : {}), vel_meas : {} (RPM : {}), curr_d_ref : {}, curr_d_meas : {}, curr_q_ref : {}, curr_q_meas : {}, ud : {}, uq : {}",
				dt,
				self.input.position_ref,
				self.input.position_meas,
				velocity_ref,
				velocity_ref / (2.0 * PI) * 60.0,
				self.input.velocity_meas,
				self.input.velocity_meas / (2.0 * PI) * 60.0,
				current_d_ref,
				self.input.current_d_meas,
				current_q_ref,
				self.input.current_q_meas,
				ud,
				uq,
			);
		}

		self.state.output = PosVelCurrCascadeControllerOutput { ud, uq };
	}

	fn output(&self) -> Self::Output {
		self.state.output
	}

}

impl ResetableSystem for PosVelCurrCascadeController {
	fn reset(&mut self) {
		self.input = PosVelCurrCascadeControllerInput::default();
		self.state.output = PosVelCurrCascadeControllerOutput::default();

		self.current_d_loop_pid.reset();
		self.current_q_loop_pid.reset();
		self.velocity_loop_pid.reset();
		self.position_loop_pid.reset();

		self.current_loop_div.reset();
		self.velocity_loop_div.reset();
		self.position_loop_div.reset();
		self.log_print_div.reset();
	}
}
