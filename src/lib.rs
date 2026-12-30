#![no_std]

pub mod control;
pub mod core;
pub mod domain;
pub mod filter;
pub mod math;
pub mod modulation;
pub mod motor_runner;
pub mod observer;

pub use control::sensorless_velocity::{SensorlessVelocityParam, SensorlessVelocityState};
pub use control::voltage_frequency_launcher_sensorless_velocity::{
	VoltageFrequencyLauncherSensorlessVelocity,
	VoltageFrequencyLauncherSensorlessVelocityInput,
	VoltageFrequencyLauncherSensorlessVelocityOutput,
	VoltageFrequencyLauncherSensorlessVelocityParam,
};
pub use domain::{
	Command, Measurements, MotorControlMode, MotorFault, MotorLifecycle, MotorLifecycleControl,
	MotorRunnerModeParam, MotorRunnerParam, MotorRunnerState, MotorTransitionError, MotorWarning,
	MotorWarningSet, ProtectionMonitor, ProtectionOutput, ProtectionParam, Telemetry,
};
pub use motor_runner::MotorRunner;