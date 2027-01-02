#![no_std]
#![no_main]

pub mod board;
pub mod driver;
pub mod task;
mod util;

use crate::board::Board;
use crate::driver::optical_electricity_encoder::{new_encoder, EncoderRunner};
use crate::driver::pmsm_motor_42jsf840as10008::PmsmMotor42JSF840AS10008;
use crate::driver::triple_shunt_current_sensor_amc1200sdubr::TripleShuntCurrentSensorAmc1200sdubr;
use crate::task::sensored_control_task::sensored_control_task;
// 无感示例（无编码器反馈）：开环 V/F / V/F 启动 / IPD 启动 + 观测器闭环。
// 想看无感时把下面这条 use 和 spawn 打开、有感那条注释掉。
// use crate::task::sensorless_control_task::sensorless_control_task;
use core::future::pending;
use defmt::{info, unwrap};
use embassy_executor::{task, Spawner};
use embassy_stm32::peripherals::TIM3;
use {defmt_rtt as _, panic_probe as _};

const CHIP: &str = env!("CHIP");

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
	info!("Hello {}", CHIP);

	// 板级初始化（时钟 + 全部外设，见 board.rs）；这里只负责把外设交给驱动和任务
	let board = Board::init();

	// 三相电流采样：inline 分流电阻 + AMC1200 隔离运放
	let triple_shunt_current_sensor = TripleShuntCurrentSensorAmc1200sdubr::new(
		board.adc1,
		board.motor_1_iu,
		board.motor_1_iv,
		board.motor_1_iw,
	);

	// 编码器（4000 CPR = 1000 线 x 4）
	let (optical_electricity_encoder, optical_electricity_encoder_runner) =
		new_encoder(board.qei, board.motor_1_q_encoder_z, 1000 * 4);

	// 电机：TIM1 三相互补 PWM（20 kHz，死区 100 tick），母线 24 V
	let pmsm_motor =
		PmsmMotor42JSF840AS10008::new(board.motor_1_pwm, 24.0, 1);

	_spawner.spawn(unwrap!(optical_electricity_encoder_runner_task(
		optical_electricity_encoder_runner
	)));

	_spawner.spawn(unwrap!(sensored_control_task(
		board.motor_1_enable,
		pmsm_motor,
		optical_electricity_encoder,
		triple_shunt_current_sensor
	)));

	// 无感示例：同一组外设只能给一个任务，切换时把上面这段 spawn 注释掉
	// _spawner.spawn(unwrap!(
	// sensorless_control_task(
	// motor_1_enable,
	// pmsm_motor,
	// optical_electricity_encoder,
	// triple_shunt_current_sensor
	// )
	// ));

	// make parent task alive
	pending::<()>().await;
}

#[task]
async fn optical_electricity_encoder_runner_task(mut runner: EncoderRunner<'static, TIM3>) {
	runner.run().await;
}
