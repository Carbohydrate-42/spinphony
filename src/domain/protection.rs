//! 电机保护与告警分级。
//!
//! - `MotorWarning`：非致命、可恢复的告警，不改变生命周期状态；
//! - `MotorFault`：致命故障，会进入 `MotorLifecycle::Fault` 并锁存，需要显式清除；
//! - `ProtectionMonitor`：根据测量值和控制周期做阈值、去抖、滞回检测。

use libm::sqrtf;

use super::motor::Measurements;

/// 故障原因枚举。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorFault {
	OverCurrent,
	OverVoltage,
	UnderVoltage,
	OverTemperature,
	Stall,
	SensorLost,
	Timeout,
	Numerical,
}

impl core::fmt::Display for MotorFault {
	fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
		f.write_str(match self {
			Self::OverCurrent => "overcurrent",
			Self::OverVoltage => "overvoltage",
			Self::UnderVoltage => "undervoltage",
			Self::OverTemperature => "over-temperature",
			Self::Stall => "stall",
			Self::SensorLost => "sensor lost",
			Self::Timeout => "timeout",
			Self::Numerical => "numerical error",
		})
	}
}

/// 非致命告警枚举。告警不改变生命周期状态，可自动恢复。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorWarning {
	OverCurrent,
	OverVoltage,
	UnderVoltage,
	OverTemperature,
	OverModulation,
	TrackingError,
	SensorSaturated,
}

impl MotorWarning {
	const fn mask(self) -> u32 {
		1u32 << (self as u32)
	}
}

/// 无堆分配的告警集合位图。
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MotorWarningSet(u32);

impl MotorWarningSet {
	pub const fn empty() -> Self {
		Self(0)
	}

	pub fn insert(&mut self, warning: MotorWarning) {
		self.0 |= warning.mask();
	}

	pub fn remove(&mut self, warning: MotorWarning) {
		self.0 &= !warning.mask();
	}

	pub fn contains(&self, warning: MotorWarning) -> bool {
		self.0 & warning.mask() != 0
	}

	pub fn is_empty(&self) -> bool {
		self.0 == 0
	}

	pub fn bits(&self) -> u32 {
		self.0
	}
}

/// 保护阈值与去抖配置。`None` 表示关闭对应检测。
#[derive(Debug, Clone, Copy)]
pub struct ProtectionParam {
	/// 电流幅值告警阈值 /A
	pub current_warning: Option<f32>,
	/// 电流幅值故障阈值 /A
	pub current_fault: Option<f32>,

	/// 过压告警阈值 /V
	pub voltage_over_warning: Option<f32>,
	/// 过压故障阈值 /V
	pub voltage_over_fault: Option<f32>,
	/// 欠压告警阈值 /V
	pub voltage_under_warning: Option<f32>,
	/// 欠压故障阈值 /V
	pub voltage_under_fault: Option<f32>,

	/// 过温告警阈值 /°C
	pub temperature_warning: Option<f32>,
	/// 过温故障阈值 /°C
	pub temperature_fault: Option<f32>,

	/// 堵转电流阈值 /A
	pub stall_current: Option<f32>,
	/// 堵转转速阈值 /(rad/s)
	pub stall_velocity: Option<f32>,
	/// 堵转持续时间阈值 /s
	pub stall_time: Option<f32>,

	/// 故障条件连续保持时间 /s；<= 0 表示立即触发
	pub fault_debounce: f32,
	/// 控制周期超过该值视为 Timeout /s；`None` 关闭
	pub max_dt: Option<f32>,
	/// 告警滞回比例，例如 0.05 表示恢复到阈值的 95% 以下才清除告警
	pub warning_hysteresis: f32,
}

impl Default for ProtectionParam {
	fn default() -> Self {
		Self {
			current_warning: None,
			current_fault: None,
			voltage_over_warning: None,
			voltage_over_fault: None,
			voltage_under_warning: None,
			voltage_under_fault: None,
			temperature_warning: None,
			temperature_fault: None,
			stall_current: None,
			stall_velocity: None,
			stall_time: None,
			fault_debounce: 0.0,
			max_dt: None,
			warning_hysteresis: 0.05,
		}
	}
}

#[derive(Debug, Clone, Copy, Default)]
struct ProtectionState {
	current_fault_time: f32,
	voltage_over_fault_time: f32,
	voltage_under_fault_time: f32,
	temperature_fault_time: f32,
	stall_fault_time: f32,
}

/// 保护检测输出。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProtectionOutput {
	pub warnings: MotorWarningSet,
	pub fault: Option<MotorFault>,
}

/// 保护监控器：保存告警集合、故障去抖计时和触发后的恢复逻辑。
pub struct ProtectionMonitor {
	param: ProtectionParam,
	state: ProtectionState,
	warnings: MotorWarningSet,
}

impl ProtectionMonitor {
	pub fn new(param: ProtectionParam) -> Self {
		Self {
			param,
			state: ProtectionState::default(),
			warnings: MotorWarningSet::empty(),
		}
	}

	pub fn param(&self) -> ProtectionParam {
		self.param
	}

	pub fn set_param(&mut self, param: ProtectionParam) {
		self.param = param;
	}

	pub fn warnings(&self) -> MotorWarningSet {
		self.warnings
	}

	pub fn insert_warning(&mut self, warning: MotorWarning) {
		self.warnings.insert(warning);
	}

	pub fn remove_warning(&mut self, warning: MotorWarning) {
		self.warnings.remove(warning);
	}

	pub fn clear_warnings(&mut self) {
		self.warnings = MotorWarningSet::empty();
	}

	pub fn reset(&mut self) {
		self.state = ProtectionState::default();
		self.warnings = MotorWarningSet::empty();
	}

	/// 检查一个控制周期的测量值，更新告警集合并返回可能触发的故障。
	pub fn check(&mut self, dt: f32, measurements: &Measurements) -> ProtectionOutput {
		let hysteresis = self.param.warning_hysteresis.clamp(0.0, 0.99);

		let current = sqrtf(
			measurements.current_d_meas * measurements.current_d_meas
				+ measurements.current_q_meas * measurements.current_q_meas,
		);
		let bus_voltage = measurements.bus_voltage_meas;
		let temperature = measurements.temperature_meas;

		self.update_high_warning(
			MotorWarning::OverCurrent,
			current,
			self.param.current_warning,
			hysteresis,
		);
		self.update_high_warning(
			MotorWarning::OverVoltage,
			bus_voltage,
			self.param.voltage_over_warning,
			hysteresis,
		);
		self.update_low_warning(
			MotorWarning::UnderVoltage,
			bus_voltage,
			self.param.voltage_under_warning,
			hysteresis,
		);
		self.update_high_warning(
			MotorWarning::OverTemperature,
			temperature,
			self.param.temperature_warning,
			hysteresis,
		);

		let fault = self.check_faults(dt, measurements, current, bus_voltage, temperature);

		ProtectionOutput {
			warnings: self.warnings,
			fault,
		}
	}

	fn check_faults(
		&mut self,
		dt: f32,
		measurements: &Measurements,
		current: f32,
		bus_voltage: f32,
		temperature: f32,
	) -> Option<MotorFault> {
		if !measurements.position_meas.is_finite()
			|| !measurements.velocity_meas.is_finite()
			|| !measurements.current_d_meas.is_finite()
			|| !measurements.current_q_meas.is_finite()
			|| !measurements.bus_voltage_meas.is_finite()
			|| !measurements.temperature_meas.is_finite()
		{
			return Some(MotorFault::SensorLost);
		}

		if !dt.is_finite() {
			return Some(MotorFault::Numerical);
		}

		if let Some(max_dt) = self.param.max_dt {
			if dt > max_dt {
				return Some(MotorFault::Timeout);
			}
		}

		let step_dt = if dt > 0.0 { dt } else { 0.0 };
		let debounce = self.param.fault_debounce.max(0.0);

		if let Some(limit) = self.param.current_fault {
			if Self::update_fault_timer(
				&mut self.state.current_fault_time,
				current >= limit,
				debounce,
				step_dt,
			) {
				return Some(MotorFault::OverCurrent);
			}
		} else {
			self.state.current_fault_time = 0.0;
		}

		if let Some(limit) = self.param.voltage_over_fault {
			if Self::update_fault_timer(
				&mut self.state.voltage_over_fault_time,
				bus_voltage >= limit,
				debounce,
				step_dt,
			) {
				return Some(MotorFault::OverVoltage);
			}
		} else {
			self.state.voltage_over_fault_time = 0.0;
		}

		if let Some(limit) = self.param.voltage_under_fault {
			if Self::update_fault_timer(
				&mut self.state.voltage_under_fault_time,
				bus_voltage <= limit,
				debounce,
				step_dt,
			) {
				return Some(MotorFault::UnderVoltage);
			}
		} else {
			self.state.voltage_under_fault_time = 0.0;
		}

		if let Some(limit) = self.param.temperature_fault {
			if Self::update_fault_timer(
				&mut self.state.temperature_fault_time,
				temperature >= limit,
				debounce,
				step_dt,
			) {
				return Some(MotorFault::OverTemperature);
			}
		} else {
			self.state.temperature_fault_time = 0.0;
		}

		if let (Some(current_limit), Some(velocity_limit), Some(stall_time)) = (
			self.param.stall_current,
			self.param.stall_velocity,
			self.param.stall_time,
		) {
			let stalled =
				current >= current_limit && measurements.velocity_meas.abs() <= velocity_limit.abs();
			if Self::update_fault_timer(
				&mut self.state.stall_fault_time,
				stalled,
				stall_time.max(0.0),
				step_dt,
			) {
				return Some(MotorFault::Stall);
			}
		} else {
			self.state.stall_fault_time = 0.0;
		}

		None
	}

	fn update_high_warning(
		&mut self,
		warning: MotorWarning,
		value: f32,
		threshold: Option<f32>,
		hysteresis: f32,
	) {
		if let Some(limit) = threshold {
			let release = limit * (1.0 - hysteresis);
			if value >= limit {
				self.warnings.insert(warning);
			} else if value < release {
				self.warnings.remove(warning);
			}
		} else {
			self.warnings.remove(warning);
		}
	}

	fn update_low_warning(
		&mut self,
		warning: MotorWarning,
		value: f32,
		threshold: Option<f32>,
		hysteresis: f32,
	) {
		if let Some(limit) = threshold {
			let release = limit * (1.0 + hysteresis);
			if value <= limit {
				self.warnings.insert(warning);
			} else if value > release {
				self.warnings.remove(warning);
			}
		} else {
			self.warnings.remove(warning);
		}
	}

	fn update_fault_timer(timer: &mut f32, condition: bool, debounce: f32, dt: f32) -> bool {
		if !condition {
			*timer = 0.0;
			return false;
		}

		if debounce <= 0.0 {
			return true;
		}

		*timer += dt;
		*timer >= debounce
	}
}
