//! 使用 `PmsmPlant` 进行的闭环仿真集成测试。
//!
//! 每个控制周期 `DT = 100 µs` 执行：
//! 1. 从 `PmsmPlant` 取机械角、机械角速度、q 轴电流作为反馈；
//! 2. 通过 `Command` / `Measurement` 喂给 `MotorRunner` 并调用 `update(DT)`；
//! 3. 检查调制输出的三相电压有限且位于 `[0, vbus]`；
//! 4. 将三相电压送入 `PmsmPlant` 推进对象模型。
//!
//! 下面的 PID 参数只是一组能使仿真收敛的工作值，用于验证坐标变换符号、
//! 环路极性和基本动态响应；不代表真实电机的最终调参结果。

mod motor_plant;

use motor_plant::bldc_plant::{BldcPlant, BldcPlantParam};
use motor_plant::pmsm_plant::{PmsmPlant, PmsmPlantParam};
use motor_plant::SimPlant;
use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::{
	LoopDividers, PosVelCurrCascadeControllerParam,
};
use spinphony::core::system::System;
use spinphony::math::angle::Angle;
use spinphony::domain::{Command, Measurement, MotorLifecycleControl, MotorParam};
use spinphony::motor_runner::{MotorRunner, MotorRunnerModeParam, MotorRunnerParam};

/// 母线电压 /V，与 `MotorParam::nominal_bus_voltage` 一致。
const VBUS: f32 = 24.0;
/// 控制和仿真周期 /s（10 kHz）。
const DT: f32 = 1e-4;
/// 极对数，与 `PmsmPlantParam::default()` 一致。
const POLE_PAIRS: u8 = 4;

/// 仿真电机 / 板级参数，物理参数与 `PmsmPlantParam::default()` 一致。
const MOTOR: MotorParam = MotorParam {
	pole_pairs: POLE_PAIRS,
	rs: 0.5,
	ls: 0.5e-3,
	flux_linkage: 0.01,
	rated_current: 1.0,
	max_current: 2.0,
	max_velocity: 100.0,
	max_temperature: 80.0,
	nominal_bus_voltage: VBUS,
	min_bus_voltage: 18.0,
	max_bus_voltage: 30.0,
};

/// 创建默认参数的 PMSM 仿真对象（初始静止）。
fn new_plant() -> PmsmPlant {
	PmsmPlant::new(PmsmPlantParam::default())
}

/// 创建默认参数的 BLDC 仿真对象（初始静止）。
fn new_bldc_plant() -> BldcPlant {
	BldcPlant::new(BldcPlantParam::default())
}

/// 仿真用三环级联 PID 参数。
///
/// - 电流环：`kp = 1.0 V/A`，`ki = 500 V/(A·s)`，输出限幅 `±vbus`
/// - 速度环：`kp = 0.05 A/(rad/s)`，`ki = 1.0 A/rad`，输出限幅 `±2 A`
/// - 位置环：`kp = 10 (rad/s)/rad`，输出限幅 `±50 rad/s`
/// - 三个环分频均为 1，便于测试中每个周期同时更新
fn cascade_param() -> PosVelCurrCascadeControllerParam {
	let current_pid_param = PIDControllerParam {
		kp: 1.0,
		ki: 500.0,
		kd: 0.0,
		output_limit: Some(VBUS),
		integral_limit: Some(VBUS),
	};
	PosVelCurrCascadeControllerParam {
		current_d_loop_pid_param: current_pid_param,
		current_q_loop_pid_param: current_pid_param,
		velocity_loop_pid_param: PIDControllerParam {
			kp: 0.05,
			ki: 1.0,
			kd: 0.0,
			output_limit: Some(2.0),
			integral_limit: Some(2.0),
		},
		position_loop_pid_param: PIDControllerParam {
			kp: 10.0,
			ki: 0.0,
			kd: 0.0,
			output_limit: Some(50.0),
			integral_limit: None,
		},
		output_limiter: Default::default(),
		loop_dividers: LoopDividers {
			current: 1,
			velocity: 1,
			position: 1,
		},
	}
}

/// 按当前模式创建 `MotorRunner`，并直接进入 Run 状态。
fn new_runner(mode: MotorRunnerModeParam) -> MotorRunner {
	let mut runner = MotorRunner::new(MotorRunnerParam {
		motor: MOTOR,
		zero_position_angle: 0.0,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode,
	});
	assert!(runner.start().is_ok());
	runner
}

/// 执行一个完整控制周期：设置命令与反馈 → 控制器 step → 校验电压 → 推进 plant。
///
/// 电压检查模拟实际 PWM 占空比的合法范围 `[0, vbus]`，
/// 同时保证控制环路没有输出 NaN/Inf。
fn step_controller<P: SimPlant>(runner: &mut MotorRunner, plant: &mut P, command: Command) {
	runner.set_command(command);
	runner.set_measurement(Measurement {
		position: plant.position(),
		velocity: plant.velocity(),
		current_d: plant.id(),
		current_q: plant.iq(),
		bus_voltage: VBUS,
		temperature: 25.0,
	});
	runner.update(DT);
	let (ua, ub, uc) = runner.output();
	for v in [ua, ub, uc] {
		assert!(v.is_finite());
		assert!((0.0..=VBUS).contains(&v), "phase voltage {v} out of range");
	}
	plant.step(DT, ua, ub, uc);
}

/// 检查三相电流是否均为有限值。
fn assert_phase_currents_finite<P: SimPlant>(plant: &P) {
	let (ia, ib, ic) = plant.phase_currents();
	for current in [ia, ib, ic] {
		assert!(current.is_finite());
	}
}

/// 开环电压旋转测试：检查给定电压矢量能让电机朝正方向转起来。
///
/// 给一定的负载转矩帮助同步电机稳定牵入，避免纯无载时因电压/频率比不合适
/// 而在开环同步转速附近滑极；只验证方向、电流有限性和电压合法性。
#[test]
fn open_loop_velocity_spins_plant() {
	let mut plant = new_plant();
	plant.set_load_torque(0.002);
	let mut runner = new_runner(MotorRunnerModeParam::OpenLoopVelocity);

	let velocity_ref = 10.0;
	let voltage_ref = 2.0;

	for _ in 0..5000 {
		let command = Command::for_open_loop_velocity(voltage_ref, velocity_ref);
		step_controller(&mut runner, &mut plant, command);
	}

	assert!(
		plant.velocity() > 1.0,
		"motor should spin in positive direction, velocity = {}",
		plant.velocity()
	);
	assert_phase_currents_finite(&plant);
}

/// 电流环阶跃测试：`iq_ref = 0.5 A`，运行 0.2 s 后检查 iq 稳态误差。
///
/// `for_current` 默认不带机械角，这里手动补上 plant 的机械角，
/// 否则 `MotorRunner` 中的 Park 变换角度会固定为 0。
#[test]
fn current_loop_tracks_iq_step() {
	let mut plant = new_plant();
	let mut runner = new_runner(MotorRunnerModeParam::Current(cascade_param()));

	let iq_ref = 0.5;

	for _ in 0..2000 {
		step_controller(&mut runner, &mut plant, Command::for_current(iq_ref));
	}

	let iq = plant.iq();
	assert!(
		(iq - iq_ref).abs() < 0.1,
		"iq should track reference, iq = {iq}, id = {}",
		plant.id()
	);
}

/// 双轴电流环测试：同时给定 `id_ref = 0.2 A`、`iq_ref = 0.5 A`，
/// 检查 d/q 两轴电流都能跟踪参考。
#[test]
fn current_loop_tracks_id_and_iq_step() {
	let mut plant = new_plant();
	let mut runner = new_runner(MotorRunnerModeParam::Current(cascade_param()));

	let id_ref = 0.2;
	let iq_ref = 0.5;

	for _ in 0..2000 {
		step_controller(
			&mut runner,
			&mut plant,
			Command::for_current_dq(id_ref, iq_ref),
		);
	}

	let id = plant.id();
	let iq = plant.iq();
	assert!(
		(id - id_ref).abs() < 0.1,
		"id should track reference, id = {id}, ref = {id_ref}"
	);
	assert!(
		(iq - iq_ref).abs() < 0.1,
		"iq should track reference, iq = {iq}, ref = {iq_ref}"
	);
}

/// 速度环阶跃测试：空载下给定 `30 rad/s`，运行 0.5 s 后检查速度误差。
#[test]
fn velocity_loop_tracks_reference() {
	let mut plant = new_plant();
	let mut runner = new_runner(MotorRunnerModeParam::Velocity(cascade_param()));

	let velocity_ref = 30.0;

	for _ in 0..5000 {
		step_controller(&mut runner, &mut plant, Command::for_velocity(velocity_ref));
	}

	let velocity = plant.velocity();
	assert!(
		(velocity - velocity_ref).abs() < 2.0,
		"velocity should track reference, velocity = {velocity}"
	);
}

/// 位置环阶跃测试：目标机械角 `1.0 rad`，运行 0.8 s 后检查角度误差。
///
/// 位置误差按 `wrap_to_pi` 处理，避免跨越 ±π 时误判。
#[test]
fn position_loop_tracks_target() {
	let mut plant = new_plant();
	let mut runner = new_runner(MotorRunnerModeParam::Position(cascade_param()));

	let target = 1.0;

	for _ in 0..8000 {
		step_controller(&mut runner, &mut plant, Command::for_position(target));
	}

	let error = Angle::wrap_to_pi(plant.position() - target).abs();
	assert!(
		error < 0.05,
		"position should track target, position = {}, error = {error}",
		plant.position()
	);
}

/// 负载扰动测试：给仿真电机对象施加 `0.005 N·m` 恒定负载转矩，
/// 检查速度环积分作用能把速度拉回 `20 rad/s` 给定附近。
#[test]
fn velocity_loop_rejects_load_torque() {
	let mut plant = new_plant();
	plant.set_load_torque(0.005);

	let mut runner = new_runner(MotorRunnerModeParam::Velocity(cascade_param()));
	let velocity_ref = 20.0;

	for _ in 0..8000 {
		step_controller(&mut runner, &mut plant, Command::for_velocity(velocity_ref));
	}

	let velocity = plant.velocity();
	assert!(
		(velocity - velocity_ref).abs() < 2.0,
		"velocity should reject load torque, velocity = {velocity}"
	);
}

/// BLDC 开环旋转测试：验证梯形反电动势模型与 FOC 电压输出方向一致。
///
/// 与 PMSM 测试一样，加一点负载转矩帮助开环牵入同步。
#[test]
fn bldc_open_loop_velocity_spins_plant() {
	let mut plant = new_bldc_plant();
	plant.set_load_torque(0.002);
	let mut runner = new_runner(MotorRunnerModeParam::OpenLoopVelocity);

	let velocity_ref = 10.0;
	let voltage_ref = 2.0;

	for _ in 0..5000 {
		let command = Command::for_open_loop_velocity(voltage_ref, velocity_ref);
		step_controller(&mut runner, &mut plant, command);
	}

	assert!(
		plant.velocity() > 1.0,
		"BLDC should spin in positive direction, velocity = {}",
		plant.velocity()
	);
	assert_phase_currents_finite(&plant);
}

/// BLDC 电流环测试：检查梯形反电动势下 `iq_ref = 0.5 A` 的电流跟踪。
#[test]
fn bldc_current_loop_tracks_iq_step() {
	let mut plant = new_bldc_plant();
	let mut runner = new_runner(MotorRunnerModeParam::Current(cascade_param()));

	let iq_ref = 0.5;

	for _ in 0..2000 {
		step_controller(&mut runner, &mut plant, Command::for_current(iq_ref));
	}

	let iq = plant.iq();
	assert!(
		(iq - iq_ref).abs() < 0.1,
		"BLDC iq should track reference, iq = {iq}, id = {}",
		plant.id()
	);
}

/// BLDC 速度环测试：梯形反电动势会带来转矩脉动，因此放宽稳态速度容差。
#[test]
fn bldc_velocity_loop_tracks_reference() {
	let mut plant = new_bldc_plant();
	let mut runner = new_runner(MotorRunnerModeParam::Velocity(cascade_param()));

	let velocity_ref = 30.0;

	for _ in 0..8000 {
		step_controller(&mut runner, &mut plant, Command::for_velocity(velocity_ref));
	}

	let velocity = plant.velocity();
	assert!(
		(velocity - velocity_ref).abs() < 3.0,
		"BLDC velocity should track reference, velocity = {velocity}"
	);
}
