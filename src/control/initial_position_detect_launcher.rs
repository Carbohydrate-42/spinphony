//! 初始位置检测（IPD，Initial Position Detection）。
//!
//! 在转子静止时沿多个空间方向注入短电压脉冲，利用凸极 / 磁饱和造成的电感差异，
//! 通过电流响应幅值拟合 `2θ` 一次谐波得到转子 d 轴角度（先得到 modulo π 结果），
//! 再沿候选 d 轴正反方向各注入一次脉冲，由磁饱和导致的电流响应差异区分 N / S 极。
//!
//! 约定：电流响应更大的方向判为 d 轴正方向（磁化方向电感更小、电流上升更快）。
//! 若实际电机饱和特性相反，可将 [`InitialPositionDetectorParam::invert_polarity`] 置为 `true`。
//!
//! 输出与其他控制块一致，是配合 `VoltageModulator` 使用的 `(ud, uq, theta)` 电压请求：
//! 脉冲期间 `ud = pulse_voltage`、`theta` 为注入方向电角度，衰减 / 完成阶段为零电压。
//!
//! 无感启动里，它作为 [`crate::control::sensorless_velocity::SensorlessVelocity`] 的
//! IPD 启动阶段（`SensorlessStartupParam::Ipd`）使用：检测完成后从检测角开始开环强拖。

use crate::core::system::{ResetableSystem, System};
use crate::domain::MotorParam;
use crate::math::angle::Angle;
use core::f32::consts::PI;
use libm::{atan2f, cosf, sinf, sqrtf};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InitialPositionStage {
	/// 零电压衰减，等待上一次脉冲电流衰减
	Decay,
	/// 注入当前方向脉冲并采样电流响应
	Pulse,
	/// 极性判定前的零电压衰减
	PolarityDecay,
	/// 沿候选 d 轴 ± 方向注入极性判定脉冲
	PolarityPulse,
	/// 完成
	Done,
}

#[derive(Debug, Clone, Copy)]
pub struct InitialPositionDetectorParam {
	pub motor: MotorParam,
	/// 注入脉冲电压幅值 /V
	pub pulse_voltage: f32,
	/// 每个脉冲持续时间 /s
	pub pulse_time: f32,
	/// 相邻脉冲之间的零电压衰减时间 /s
	pub decay_time: f32,
	/// `[0, π)` 内的空间采样方向数（至少 3）
	pub sample_count: u32,
	/// 饱和极性判定取反
	pub invert_polarity: bool,
}

impl Default for InitialPositionDetectorParam {
	fn default() -> Self {
		Self {
			motor: MotorParam {
				pole_pairs: 1,
				rs: 0.0,
				ls: 0.0,
				flux_linkage: 0.0,
				rated_current: 0.0,
				max_current: 0.0,
				max_velocity: 0.0,
				max_temperature: 0.0,
				nominal_bus_voltage: 24.0,
				min_bus_voltage: 0.0,
				max_bus_voltage: 0.0,
			},
			pulse_voltage: 1.0,
			pulse_time: 0.002,
			decay_time: 0.004,
			sample_count: 6,
			invert_polarity: false,
		}
	}
}

#[derive(Debug, Clone, Copy, Default)]
pub struct InitialPositionDetectorInput {
	/// d 轴电流反馈 /A（已完成零偏校正）
	pub current_d: f32,
	/// q 轴电流反馈 /A
	pub current_q: f32,
}

/// IPD 输出的电压请求，直接交给 `VoltageModulator` 调制（与 `OpenLoopVelocity` 等控制块一致）。
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct InitialPositionDetectorOutput {
	/// d 轴电压 /V：脉冲期间为 `pulse_voltage`，衰减 / 完成阶段为 0
	pub ud: f32,
	/// q 轴电压 /V：始终为 0
	pub uq: f32,
	/// 电压矢量电角度 /rad：脉冲期间为当前注入方向，其余阶段为 0
	pub theta: f32,
}

pub struct InitialPositionDetector {
	param: InitialPositionDetectorParam,
	input: InitialPositionDetectorInput,

	stage: InitialPositionStage,
	elapsed: f32,
	sample_index: u32,
	polarity_index: u8,

	sum_cos: f32,
	sum_sin: f32,
	theta_est: f32,
	mag_positive: f32,
	mag_negative: f32,

	electrical_angle: Option<f32>,
	output: InitialPositionDetectorOutput,
}

impl InitialPositionDetector {
	pub fn stage(&self) -> InitialPositionStage {
		self.stage
	}

	pub fn is_done(&self) -> bool {
		self.electrical_angle.is_some()
	}

	/// 检测到的转子 d 轴电角度 /rad；未完成时为 `None`。
	pub fn electrical_angle(&self) -> Option<f32> {
		self.electrical_angle
	}

	/// 检测到的机械角 /rad（电角度 / 极对数，归一化到 `[-π, π]`）；未完成时为 `None`。
	pub fn mechanical_angle(&self) -> Option<f32> {
		self.electrical_angle.map(|angle| {
			let pole_pairs = self.param.motor.pole_pairs.max(1) as f32;
			Angle::wrap_to_pi(angle / pole_pairs)
		})
	}

	fn zero_output() -> InitialPositionDetectorOutput {
		InitialPositionDetectorOutput::default()
	}

	fn pulse_output(&self, angle: f32) -> InitialPositionDetectorOutput {
		InitialPositionDetectorOutput {
			ud: self.param.pulse_voltage,
			uq: 0.0,
			theta: angle,
		}
	}

	/// 电流矢量幅值 /A：`dq` 坐标只旋转不缩放，
	/// 因此任意坐标系下的 `sqrt(id² + iq²)` 与静止坐标系电流幅值相同。
	fn current_magnitude(&self) -> f32 {
		let input = self.input;
		sqrtf(input.current_d * input.current_d + input.current_q * input.current_q)
	}

	fn sample_angle(&self) -> f32 {
		let count = self.param.sample_count.max(3) as f32;
		(self.sample_index as f32) * PI / count
	}

	fn polarity_angle(&self) -> f32 {
		if self.polarity_index == 0 {
			self.theta_est
		} else {
			Angle::wrap_to_pi(self.theta_est + PI)
		}
	}

	fn finish_pulse(&mut self, dt: f32) {
		self.elapsed += dt;
		if self.elapsed < self.param.pulse_time {
			return;
		}
		self.elapsed = 0.0;

		match self.stage {
			InitialPositionStage::Pulse => {
				let magnitude = self.current_magnitude();
				let angle = self.sample_angle();
				self.sum_cos += magnitude * cosf(2.0 * angle);
				self.sum_sin += magnitude * sinf(2.0 * angle);

				self.sample_index += 1;
				if self.sample_index >= self.param.sample_count.max(3) {
					self.theta_est =
						Angle::wrap_to_pi(0.5 * atan2f(self.sum_sin, self.sum_cos));
					self.polarity_index = 0;
					self.stage = InitialPositionStage::PolarityDecay;
				} else {
					self.stage = InitialPositionStage::Decay;
				}
			}
			InitialPositionStage::PolarityPulse => {
				let magnitude = self.current_magnitude();
				if self.polarity_index == 0 {
					self.mag_positive = magnitude;
					self.polarity_index = 1;
					self.stage = InitialPositionStage::PolarityDecay;
				} else {
					self.mag_negative = magnitude;
					let positive = if self.param.invert_polarity {
						self.mag_negative > self.mag_positive
					} else {
						self.mag_positive >= self.mag_negative
					};
					let angle = if positive {
						self.theta_est
					} else {
						Angle::wrap_to_pi(self.theta_est + PI)
					};
					self.electrical_angle = Some(angle);
					self.stage = InitialPositionStage::Done;
				}
			}
			_ => {}
		}
	}
}

impl System for InitialPositionDetector {
	type Param = InitialPositionDetectorParam;
	type State = InitialPositionStage;
	type Input = InitialPositionDetectorInput;
	type Output = InitialPositionDetectorOutput;

	fn new(param: Self::Param) -> Self {
		Self {
			input: InitialPositionDetectorInput::default(),
			stage: InitialPositionStage::Decay,
			elapsed: 0.0,
			sample_index: 0,
			polarity_index: 0,
			sum_cos: 0.0,
			sum_sin: 0.0,
			theta_est: 0.0,
			mag_positive: 0.0,
			mag_negative: 0.0,
			electrical_angle: None,
			output: Self::zero_output(),
			param,
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		let dt = if dt.is_finite() && dt > 0.0 {
			dt
		} else {
			0.0
		};

		match self.stage {
			InitialPositionStage::Decay => {
				self.output = Self::zero_output();
				self.elapsed += dt;
				if self.elapsed >= self.param.decay_time {
					self.elapsed = 0.0;
					self.stage = InitialPositionStage::Pulse;
				}
			}
			InitialPositionStage::Pulse => {
				let angle = self.sample_angle();
				self.output = self.pulse_output(angle);
				self.finish_pulse(dt);
			}
			InitialPositionStage::PolarityDecay => {
				self.output = Self::zero_output();
				self.elapsed += dt;
				if self.elapsed >= self.param.decay_time {
					self.elapsed = 0.0;
					self.stage = InitialPositionStage::PolarityPulse;
				}
			}
			InitialPositionStage::PolarityPulse => {
				let angle = self.polarity_angle();
				self.output = self.pulse_output(angle);
				self.finish_pulse(dt);
			}
			InitialPositionStage::Done => {
				self.output = Self::zero_output();
			}
		}
	}

	fn output(&self) -> Self::Output {
		self.output
	}
}

impl ResetableSystem for InitialPositionDetector {
	fn reset(&mut self) {
		*self = <Self as System>::new(self.param);
	}
}
