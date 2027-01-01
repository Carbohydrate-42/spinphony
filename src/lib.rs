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
pub use control::initial_position_detect_launcher::{
	InitialPositionDetector, InitialPositionDetectorInput, InitialPositionDetectorOutput,
	InitialPositionDetectorParam, InitialPositionStage,
};
pub use control::sensorless_velocity::{
	IpdStartupParam, SensorlessStartupParam, SensorlessSwitchParam, SensorlessVelocity,
	SensorlessVelocityInput, SensorlessVelocityOutput, SensorlessVelocityParam,
	SensorlessVelocityState,
};
pub use control::interpolation_1d::{
	InterpolationShape, Interpolation1D, Interpolation1DParam,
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