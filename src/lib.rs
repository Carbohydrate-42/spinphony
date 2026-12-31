#![no_std]

pub mod calibration;
pub mod control;
pub mod core;
pub mod domain;
pub mod filter;
pub mod math;
pub mod motor_calibrator;
pub mod motor_runner;
pub mod observer;

pub use calibration::{
	CurrentOffsetCalibrator, EncoderZeroCalibrator, FluxLinkageEstimator, LsEstimator, PhaseOrder,
	PhaseOrderDetector, RsEstimator,
};
pub use control::initial_position_detector::{
	InitialPositionDetector, InitialPositionDetectorInput, InitialPositionDetectorOutput,
	InitialPositionDetectorParam, InitialPositionStage,
};
pub use control::initial_position_detector_sensorless_velocity::{
	InitialPositionDetectorSensorlessVelocity, InitialPositionDetectorSensorlessVelocityInput,
	InitialPositionDetectorSensorlessVelocityOutput,
	InitialPositionDetectorSensorlessVelocityParam,
	InitialPositionDetectorSensorlessVelocityState,
};
pub use control::voltage_frequency_launcher_sensorless_velocity::{
	SensorlessVelocityParam, SensorlessVelocityState,
	VoltageFrequencyLauncherSensorlessVelocity,
	VoltageFrequencyLauncherSensorlessVelocityInput,
	VoltageFrequencyLauncherSensorlessVelocityOutput,
	VoltageFrequencyLauncherSensorlessVelocityParam,
};
pub use domain::{
	Command, Measurement, MotorFault, MotorLifecycle, MotorLifecycleControl, MotorParam,
	MotorTransitionError, MotorWarning, MotorWarningSet, ProtectionMonitor, ProtectionOutput,
	ProtectionParam, Telemetry,
};
pub use motor_calibrator::{
	MotorCalibrationResult, MotorCalibrationStage, MotorCalibrator, MotorCalibratorInput,
	MotorCalibratorParam,
};
pub use motor_runner::{
	MotorControlMode, MotorRunner, MotorRunnerModeParam, MotorRunnerParam, MotorRunnerState,
};