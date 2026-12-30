pub mod bldc_plant;
pub mod pmsm_plant;

/// 闭环仿真对象的统一接口，便于同一套测试驱动 SPMSM / BLDC 模型。
pub trait SimPlant {
	/// 机械角 /rad，归一化到 [-π, π]
	fn position(&self) -> f32;
	/// 机械角速度 /(rad/s)
	fn velocity(&self) -> f32;
	/// d 轴电流 /A，作为控制器的电流反馈
	fn id(&self) -> f32;
	/// q 轴电流 /A，作为控制器的电流反馈
	fn iq(&self) -> f32;
	/// 三相电流 (ia, ib, ic) /A
	fn phase_currents(&self) -> (f32, f32, f32);
	/// 输入带母线偏置的三相电压，推进一个控制周期
	fn step(&mut self, dt: f32, ua: f32, ub: f32, uc: f32);
}
