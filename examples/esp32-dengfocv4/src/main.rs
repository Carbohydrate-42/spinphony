#![no_std]
#![no_main]

mod board;
mod driver;
mod task;
mod util;
#[path = "../../motor_singing/music/mod.rs"]
mod music;

use crate::board::Board;
use crate::driver::angle_encoder_as5600::AngleEncoderAs5600;
use crate::driver::bldc_motor_2208::BldcMotor2208;
use crate::driver::two_shunt_current_sensor_ina240a2::TwoShuntCurrentSensorIna240a2;
use crate::task::single_motor_control_task::motor_0_control_task;
use defmt::{info, unwrap};
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use {esp_backtrace as _, esp_println as _};

esp_bootloader_esp_idf::esp_app_desc!();
const CHIP: &str = env!("CHIP");

#[esp_hal_embassy::main]
async fn main(spawner: Spawner) {
	// 板级初始化（时钟 + 全部外设，见 board.rs）；这里只负责把外设交给驱动和任务
	let mut board = Board::init();

	// spawner.spawn(rmt_ws2812_sample_task(board.rmt_tx)).unwrap();

	//////////////////////////////////////
	info!("after 3 secs, motor will start ...");
	Timer::after_secs(3).await;
	board.motor_enable.set_high();

	// current sensor（两电阻 INA240A2：0.01 Ω 分流，50 倍增益）
	let mut two_shunt_current_sensor_0 = TwoShuntCurrentSensorIna240a2::new(
		board.adc1,
		board.m0_current_phase_a,
		board.m0_current_phase_b,
		0.01,
		50.0,
	);

	// bldc motor（2208 云台电机，12 V）
	let bldc_motor_0 = BldcMotor2208::new(
		board.m0_pwm_a,
		board.m0_pwm_b,
		board.m0_pwm_c,
		12.0,
		-1,
	);

	let bldc_motor_1 = BldcMotor2208::new(
		board.m1_pwm_a,
		board.m1_pwm_b,
		board.m1_pwm_c,
		12.0,
		-1,
	);

	// angle encoder
	let mut angle_encoder_0 = AngleEncoderAs5600::new(board.i2c0);

	// unwrap!(
	// 	spawner.spawn(
	// 		motor_0_no_angle_sensor_control(
	// 			bldc_motor_0,
	// 			angle_encoder_0,
	// 			two_shunt_current_sensor_0,
	// 		)
	// 	)
	// );

	unwrap!(
		spawner.spawn(
			motor_0_control_task(
				bldc_motor_0,
				angle_encoder_0,
				two_shunt_current_sensor_0,
			)
		)
	);

	// unwrap!(
	// 	spawner.spawn(
	// 		motor_audio_task(bldc_motor_0, &cannon_in_d::MELODY_TRACK, 0)
	// 	)
	// );
	//
	// unwrap!(
	// 	spawner.spawn(
	// 		motor_audio_task(bldc_motor_1, &cannon_in_d::BASS_TRACK, 1)
	// 	)
	// );

	#[allow(unused)]
	let _ = bldc_motor_1;

	loop {
		Timer::after(Duration::from_millis(100)).await;
	}
}
