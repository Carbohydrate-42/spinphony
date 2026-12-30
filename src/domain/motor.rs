use crate::control::pos_vel_curr_cascade_controller::PosVelCurrCascadeControllerParam;
use crate::control::voltage_frequency_launcher_sensorless_velocity::VoltageFrequencyLauncherSensorlessVelocityParam;
use crate::domain::lifecycle::MotorLifecycle;
use crate::domain::protection::{MotorFault, MotorWarningSet, ProtectionParam};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorControlMode {
	Position,
	Velocity,
	Current,

	OpenLoopVelocity,

	VoltageFrequencyLauncherSensorlessVelocity,
}

/// 控制目标命令，与传感器反馈分离。
#[derive(Debug, Clone, Copy, Default)]
pub struct Command {
	pub position_ref: f32,
	pub velocity_ref: f32,
	/// d 轴电流参考 /A（通常为 0，弱磁时为负值）
	pub current_d_ref: f32,
	/// q 轴电流参考 /A（转矩电流）
	pub current_q_ref: f32,
	/// 开环速度等模式使用的电压参考（当前 `OpenLoopVelocity` 将其作为电压参考）
	pub torque_ref: f32,
}

impl Command {
	pub fn for_position(position_ref: f32) -> Self {
		Self {
			position_ref,
			..Self::default()
		}
	}

	pub fn for_velocity(velocity_ref: f32) -> Self {
		Self {
			velocity_ref,
			..Self::default()
		}
	}

	/// 仅给定 q 轴电流参考（d 轴电流参考为 0）。
	pub fn for_current(current_q_ref: f32) -> Self {
		Self {
			current_q_ref,
			..Self::default()
		}
	}

	/// 同时给定 d 轴和 q 轴电流参考。
	pub fn for_current_dq(current_d_ref: f32, current_q_ref: f32) -> Self {
		Self {
			current_d_ref,
			current_q_ref,
			..Self::default()
		}
	}

	pub fn for_open_loop_velocity(torque_ref: f32, velocity_ref: f32) -> Self {
		Self {
			torque_ref,
			velocity_ref,
			..Self::default()
		}
	}
}

/// 传感器反馈测量值，与命令分离。
#[derive(Debug, Clone, Copy, Default)]
pub struct Measurements {
	/// 机械角 /rad
	pub position_meas: f32,
	/// 机械角速度 /(rad/s)
	pub velocity_meas: f32,
	/// d 轴电流 /A
	pub current_d_meas: f32,
	/// q 轴电流 /A
	pub current_q_meas: f32,
	/// 母线电压 /V
	pub bus_voltage_meas: f32,
	/// 温度 /°C
	pub temperature_meas: f32,
}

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

/// 控制模式及其专属参数：只需为当前模式提供参数
pub enum MotorRunnerModeParam {
	Position(PosVelCurrCascadeControllerParam),
	Velocity(PosVelCurrCascadeControllerParam),
	Current(PosVelCurrCascadeControllerParam),
	OpenLoopVelocity,
	VoltageFrequencyLauncherSensorlessVelocity(
		VoltageFrequencyLauncherSensorlessVelocityParam,
	),
}

pub struct MotorRunnerParam {
	pub pole_pairs: u8,
	pub voltage_power_supply: f32,

	/// mechanical angle /rad
	pub zero_position_angle: f32,

	/// Align 状态输出到 d 轴的固定电压 /V
	pub align_voltage: f32,

	/// 保护阈值与去抖配置
	pub protection: ProtectionParam,

	/// dq 电压输出变化率限制 /(V/s)，即 slew rate（压摆率 / 电压变化率）。
	/// `None` 或 `<= 0` 表示关闭限幅。
	/// 开启后启动 / 模式切换时电压从当前输出平滑过渡到控制目标，避免阶跃冲击。
	pub voltage_slew_rate: Option<f32>,

	/// 当前控制模式及其专属参数
	pub mode: MotorRunnerModeParam,
}

pub struct MotorRunnerState {
	/// (ua, ub, uc)
	pub(crate) triple_phase_voltage_with_vbus_bias: (f32, f32, f32),
	pub triple_phase_voltage: (f32, f32, f32),

	/// (ud, uq, theta)
	pub park_result: (f32, f32, f32),
}
