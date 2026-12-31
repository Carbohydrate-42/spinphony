//! 传感器反馈测量值。

/// 传感器反馈测量值，与命令分离。
#[derive(Debug, Clone, Copy, Default)]
pub struct Measurement {
	/// 机械角 /rad
	pub position: f32,
	/// 机械角速度 /(rad/s)
	pub velocity: f32,
	/// d 轴电流 /A
	pub current_d: f32,
	/// q 轴电流 /A
	pub current_q: f32,
	/// 母线电压 /V
	pub bus_voltage: f32,
	/// 温度 /°C
	pub temperature: f32,
}
