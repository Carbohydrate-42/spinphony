//! 领域模型：与核心控制算法分离的命令、测量、遥测、生命周期与保护类型。

pub mod command;
pub mod lifecycle;
pub mod measurement;
pub mod motor;
pub mod protection;
pub mod telemetry;

pub use command::Command;
pub use lifecycle::{MotorLifecycle, MotorLifecycleControl, MotorTransitionError};
pub use measurement::Measurement;
pub use motor::MotorParam;
pub use telemetry::Telemetry;
pub use protection::{
	MotorFault, MotorWarning, MotorWarningSet, ProtectionMonitor, ProtectionOutput, ProtectionParam,
};
