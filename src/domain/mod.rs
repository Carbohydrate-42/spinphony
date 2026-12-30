//! 领域模型：与核心控制算法分离的命令、测量、遥测、生命周期与保护类型。

pub mod lifecycle;
pub mod motor;
pub mod protection;

pub use lifecycle::{MotorLifecycle, MotorLifecycleControl, MotorTransitionError};
pub use motor::{
	Command, Measurements, MotorControlMode, MotorRunnerModeParam, MotorRunnerParam,
	MotorRunnerState, Telemetry,
};
pub use protection::{
	MotorFault, MotorWarning, MotorWarningSet, ProtectionMonitor, ProtectionOutput, ProtectionParam,
};
