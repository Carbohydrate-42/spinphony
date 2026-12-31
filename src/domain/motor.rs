//! 电机与板级参数模型。

use crate::control::pos_vel_curr_cascade_controller::TripleLoopOutputLimiter;
use crate::domain::protection::ProtectionParam;

/// 电机 / 板级参数模型。
///
/// 把电机本体（极对数、Rs、Ls、永磁体磁链）、额定限值与板级母线电压窗口集中在一处，
/// 供控制、保护与输出限幅共用，避免各处重复填写同一批物理量。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorParam {
	/// 极对数 p
	pub pole_pairs: u8,

	/// 单相定子电阻 Rs /Ω
	pub rs: f32,
	/// 单相定子电感 Ls /H（假设 Ld = Lq）
	pub ls: f32,
	/// 永磁体磁链 ψf /Wb
	pub flux_linkage: f32,

	/// 额定相电流 /A，默认作为过流告警阈值
	pub rated_current: f32,
	/// 最大相电流 /A，默认作为过流故障阈值与 dq 电流限幅
	pub max_current: f32,
	/// 最大机械角速度 /(rad/s)，默认作为速度限幅
	pub max_velocity: f32,
	/// 最高允许温度 /°C，默认作为过温故障阈值
	pub max_temperature: f32,

	/// 标称母线电压 /V，调制器初始基准
	pub nominal_bus_voltage: f32,
	/// 最低母线电压 /V，默认作为欠压告警阈值
	pub min_bus_voltage: f32,
	/// 最高母线电压 /V，默认作为过压告警阈值
	pub max_bus_voltage: f32,
}

impl MotorParam {
	/// 电气时间常数 τ = Ls / Rs /s；`Rs <= 0` 时返回 0
	pub fn electrical_time_constant(&self) -> f32 {
		if self.rs > 0.0 {
			self.ls / self.rs
		} else {
			0.0
		}
	}

	/// 转矩常数 Kt = 1.5 · p · ψf /(N·m/A)（表贴式 SPMSM）
	pub fn torque_constant(&self) -> f32 {
		1.5 * self.pole_pairs as f32 * self.flux_linkage
	}

	/// 机械角速度 `velocity` 下的相反电动势峰值 E = p · ψf · ωm /V
	pub fn back_emf_peak(&self, velocity: f32) -> f32 {
		self.pole_pairs as f32 * self.flux_linkage * velocity
	}

	/// 由电机 / 板级参数派生默认保护阈值。
	///
	/// - 电流：`rated_current` 告警、`max_current` 故障
	/// - 母线电压：`min_bus_voltage` / `max_bus_voltage` 告警，故障阈值为 0.9× / 1.1×
	/// - 温度：`max_temperature - 10` 告警、`max_temperature` 故障
	///
	/// 其余保护项（堵转、去抖、最大周期等）使用 `ProtectionParam::default()`，
	/// 需要时可在返回值上继续覆盖字段。
	pub fn protection_param(&self) -> ProtectionParam {
		ProtectionParam {
			current_warning: Some(self.rated_current),
			current_fault: Some(self.max_current),
			voltage_over_warning: Some(self.max_bus_voltage),
			voltage_over_fault: Some(self.max_bus_voltage * 1.1),
			voltage_under_warning: Some(self.min_bus_voltage),
			voltage_under_fault: Some(self.min_bus_voltage * 0.9),
			temperature_warning: Some(self.max_temperature - 10.0),
			temperature_fault: Some(self.max_temperature),
			..ProtectionParam::default()
		}
	}

	/// 由电机 / 板级参数派生默认三环输出限幅。
	///
	/// `max_torque_current` 与 `max_current` 均取 `MotorParam::max_current`，
	/// 速度限幅取 `MotorParam::max_velocity`，位置误差限幅不设默认值。
	pub fn output_limiter(&self) -> TripleLoopOutputLimiter {
		TripleLoopOutputLimiter {
			max_torque_current: Some(self.max_current),
			max_current: Some(self.max_current),
			max_velocity: Some(self.max_velocity),
			max_position_error: None,
		}
	}
}
