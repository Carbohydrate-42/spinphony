//! 运行时可观测遥测快照。

use crate::domain::lifecycle::MotorLifecycle;
use crate::domain::protection::{MotorFault, MotorWarningSet};
use crate::motor_runner::MotorControlMode;

/// 运行时可观测的遥测快照。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Telemetry {
	pub lifecycle: MotorLifecycle,
	pub mode: MotorControlMode,
	pub warnings: MotorWarningSet,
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
