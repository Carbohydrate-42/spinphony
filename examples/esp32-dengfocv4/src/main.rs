#![no_std]
#![no_main]

mod driver;
mod util;
mod task;
#[path = "../../motor_singing/music/mod.rs"]
mod music;

use crate::music::cannon_in_d;
use crate::driver::angle_encoder_as5600::AngleEncoderAs5600;
use crate::driver::bldc_motor_2208::BldcMotor2208;
use crate::driver::two_shunt_current_sensor_ina240a2::TwoShuntCurrentSensorIna240a2;
use crate::task::single_motor_audio_task::motor_audio_task;
use defmt::{info, unwrap};
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use esp_hal::analog::adc::{Adc, AdcConfig, Attenuation};
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::i2c::master::{Config, I2c};
use esp_hal::ledc::channel::ChannelIFace;
use esp_hal::ledc::timer::TimerIFace;
use esp_hal::ledc::{channel, timer, LSGlobalClkSource, Ledc, LowSpeed};
use esp_hal::rmt::{Rmt, TxChannelConfig, TxChannelCreator};
use esp_hal::time::Rate;
use esp_hal::timer::timg::TimerGroup;
use {esp_backtrace as _, esp_println as _};
use crate::task::single_motor_control_task::motor_0_control_task;
use crate::task::single_motor_no_angle_sensor_control::motor_0_no_angle_sensor_control;

esp_bootloader_esp_idf::esp_app_desc!();
const CHIP: &str = env!("CHIP");

#[esp_hal_embassy::main]
async fn main(spawner: Spawner) {
	let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
	let timg0 = TimerGroup::new(peripherals.TIMG0);
	esp_hal_embassy::init(timg0.timer0);

	// rmt
	let rmt = Rmt::new(peripherals.RMT, Rate::from_mhz(80))
		.unwrap()
		.into_async();

	let channel = rmt
		.channel0
		.configure_tx(
			peripherals.GPIO2,
			// 2 分频 : 80MHz → 40MHz
			TxChannelConfig::default().with_clk_divider(2),
		)
		.unwrap();

	// i2c
	let mut i2c0 = I2c::new(peripherals.I2C0, Config::default())
		.unwrap()
		.with_scl(peripherals.GPIO18)
		.with_sda(peripherals.GPIO19)
		.into_async();

	let mut i2c1 = I2c::new(peripherals.I2C1, Config::default())
		.unwrap()
		.with_scl(peripherals.GPIO5)
		.with_sda(peripherals.GPIO23)
		.into_async();

	// adc (current sensor : 2 phase)
	let mut adc1_config = AdcConfig::new();
	let mut m0_current_sensor_phase_a_pin = adc1_config.enable_pin(peripherals.GPIO39, Attenuation::_11dB);
	let mut m0_current_sensor_phase_b_pin = adc1_config.enable_pin(peripherals.GPIO36, Attenuation::_11dB);
	let mut adc1 = Adc::new(peripherals.ADC1, adc1_config);

	let mut adc2_config = AdcConfig::new();
	let mut m1_current_sensor_phase_a_pin = adc2_config.enable_pin(peripherals.GPIO35, Attenuation::_11dB);
	let mut m1_current_sensor_phase_b_pin = adc2_config.enable_pin(peripherals.GPIO34, Attenuation::_11dB);
	let mut adc2 = Adc::new(peripherals.ADC2, adc2_config);

	// enable motor
	let mut motor_enable_led = Output::new(peripherals.GPIO12, Level::Low, OutputConfig::default());

	// ledc
	let ledc = mk_static!(Ledc<'static>, Ledc::new(peripherals.LEDC));;
	ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);


	// setup ledc for motor 0
	let m0_pwm_a = Output::new(peripherals.GPIO32, Level::Low, OutputConfig::default());
	let m0_pwm_b = Output::new(peripherals.GPIO33, Level::Low, OutputConfig::default());
	let m0_pwm_c = Output::new(peripherals.GPIO25, Level::Low, OutputConfig::default());


	let ls_timer0 = mk_static!(
        timer::Timer<LowSpeed>,
        ledc.timer::<LowSpeed>(timer::Number::Timer0)
    );

	ls_timer0
		.configure(timer::config::Config {
			duty: timer::config::Duty::Duty8Bit,
			clock_source: timer::LSClockSource::APBClk,
			frequency: Rate::from_khz(30),
		})
		.unwrap();

	let mut m0_pwm_a_channel = ledc.channel(channel::Number::Channel0, m0_pwm_a);
	m0_pwm_a_channel
		.configure(channel::config::Config {
			timer: ls_timer0,
			duty_pct: 0,
			pin_config: channel::config::PinConfig::PushPull,
		})
		.unwrap();

	let mut m0_pwm_b_channel = ledc.channel(channel::Number::Channel1, m0_pwm_b);
	m0_pwm_b_channel
		.configure(channel::config::Config {
			timer: ls_timer0,
			// 初始占空比: 0
			duty_pct: 0,
			// 推挽输出
			pin_config: channel::config::PinConfig::PushPull,
		})
		.unwrap();

	let mut m0_pwm_c_channel = ledc.channel(channel::Number::Channel2, m0_pwm_c);
	m0_pwm_c_channel
		.configure(channel::config::Config {
			timer: ls_timer0,
			duty_pct: 0,
			pin_config: channel::config::PinConfig::PushPull,
		})
		.unwrap();

	// setup ledc for motor 1
	let m1_pwm_a = Output::new(peripherals.GPIO26, Level::Low, OutputConfig::default());
	let m1_pwm_b = Output::new(peripherals.GPIO27, Level::Low, OutputConfig::default());
	let m1_pwm_c = Output::new(peripherals.GPIO14, Level::Low, OutputConfig::default());

	let ls_timer1 = mk_static!(
        timer::Timer<LowSpeed>,
        ledc.timer::<LowSpeed>(timer::Number::Timer1)
    );

	ls_timer1
		.configure(timer::config::Config {
			duty: timer::config::Duty::Duty8Bit,
			clock_source: timer::LSClockSource::APBClk,
			frequency: Rate::from_khz(30),
		})
		.unwrap();

	let mut m1_pwm_a_channel = ledc.channel(channel::Number::Channel3, m1_pwm_a);
	m1_pwm_a_channel
		.configure(channel::config::Config {
			timer: ls_timer1,
			duty_pct: 0,
			pin_config: channel::config::PinConfig::PushPull,
		})
		.unwrap();

	let mut m1_pwm_b_channel = ledc.channel(channel::Number::Channel4, m1_pwm_b);
	m1_pwm_b_channel
		.configure(channel::config::Config {
			timer: ls_timer1,
			// 初始占空比: 0
			duty_pct: 0,
			// 推挽输出
			pin_config: channel::config::PinConfig::PushPull,
		})
		.unwrap();

	let mut m1_pwm_c_channel = ledc.channel(channel::Number::Channel5, m1_pwm_c);
	m1_pwm_c_channel
		.configure(channel::config::Config {
			timer: ls_timer1,
			duty_pct: 0,
			pin_config: channel::config::PinConfig::PushPull,
		})
		.unwrap();


	// spawner.spawn(rmt_ws2812_sample_task(channel)).unwrap();

	//////////////////////////////////////
	info!("after 3 secs, motor will start ...");
	Timer::after_secs(3).await;
	motor_enable_led.set_high();

	// current sensor
	let mut two_shunt_current_sensor_0 = TwoShuntCurrentSensorIna240a2::new(
		adc1,
		m0_current_sensor_phase_a_pin,
		m0_current_sensor_phase_b_pin,
		0.01,
		50.0,
	);

	// bldc motor
	let bldc_motor_0 = BldcMotor2208::new(
		m0_pwm_a_channel,
		m0_pwm_b_channel,
		m0_pwm_c_channel,
		12.0,
		-1,
	);

	let bldc_motor_1 = BldcMotor2208::new(
		m1_pwm_a_channel,
		m1_pwm_b_channel,
		m1_pwm_c_channel,
		12.0,
		-1,
	);

	// angle encoder
	let mut angle_encoder_0 = AngleEncoderAs5600::new(
		i2c0
	);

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

	loop {
		Timer::after(Duration::from_millis(100)).await;
	}
}
