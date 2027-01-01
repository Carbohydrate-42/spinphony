//! V/F 启动器：按速度轨迹加速，同时给出 V/F 曲线上的 q 轴电压。
//!
//! 电压曲线为
//!
//! $$u_q = \text{voltage\_boost} + \text{v\_f\_ratio} \cdot \omega$$
//!
//! 其中 `voltage_boost` 是零速截距，用来补定子电阻压降与静摩擦（否则低速段拖动
//! 力矩不够、转子会卡住），`v_f_ratio` 大致取反电动势系数
//! $p\cdot\psi_f$（略留余量）。速度轨迹由一维插值 [`Interpolation1D`] 产生，形状
//! （线性 / smoothstep）与时长都在 [`Interpolation1DParam`] 里配置。

use crate::control::interpolation_1d::{Interpolation1D, Interpolation1DParam};
use crate::core::system::{ResetableSystem, System};

/// V/F 启动器参数：速度轨迹 + V/F 电压曲线
#[derive(Debug, Clone, Copy, Default)]
pub struct VoltageFrequencyLauncherParam {
	/// 速度轨迹（起点 / 终点 / 时长 / 形状）
	pub trajectory: Interpolation1DParam,
	/// V/F 斜率 /(V/(rad/s))：`Uq / velocity`
	pub v_f_ratio: f32,
	/// 低速电压补偿（V/F 曲线截距）/V
	pub voltage_boost: f32,
}

/// V/F 启动器输出
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VoltageFrequencyLauncherOutput {
	/// q 轴电压 /V
	pub uq: f32,
	/// 当前速度给定 /(rad/s)
	pub velocity: f32,
}

/// V/F 启动器
pub struct VoltageFrequencyLauncher {
	param: VoltageFrequencyLauncherParam,
	trajectory: Interpolation1D,
}

impl VoltageFrequencyLauncher {
	/// 开始（或重新开始）V/F 加速
	pub fn launch(&mut self) {
		self.trajectory.start();
	}

	/// 速度轨迹是否已走完
	pub fn finished(&self) -> bool {
		self.trajectory.finished()
	}
}

impl System for VoltageFrequencyLauncher {
	type Param = VoltageFrequencyLauncherParam;
	type State = ();
	type Input = ();
	type Output = VoltageFrequencyLauncherOutput;

	fn new(param: Self::Param) -> Self {
		Self {
			param,
			trajectory: Interpolation1D::new(param.trajectory),
		}
	}

	fn set_input(&mut self, _input: Self::Input) {}

	fn update(&mut self, dt: f32) {
		self.trajectory.update(dt);
	}

	/// 当前输出：`uq = voltage_boost + v_f_ratio · velocity`
	fn output(&self) -> Self::Output {
		let velocity = self.trajectory.output();
		VoltageFrequencyLauncherOutput {
			uq: self.param.voltage_boost + velocity * self.param.v_f_ratio,
			velocity,
		}
	}
}

impl ResetableSystem for VoltageFrequencyLauncher {
	fn reset(&mut self) {
		self.trajectory.reset();
	}
}
