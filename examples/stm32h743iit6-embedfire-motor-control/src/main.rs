#![no_std]
#![no_main]

pub mod driver;
pub mod task;
mod util;

use crate::driver::hall_sensor;
use crate::driver::hall_sensor::{new_hall, HallRunner, HallSensor};
use crate::driver::optical_electricity_encoder::{new_encoder, EncoderRunner, EncoderSensor};
use crate::driver::pmsm_motor_42jsf840as10008::PmsmMotor42JSF840AS10008;
use crate::driver::triple_shunt_current_sensor_amc1200sdubr::TripleShuntCurrentSensorAmc1200sdubr;
use crate::task::sensored_control_task::sensored_control_task;
// 无感示例（无编码器反馈）：开环 V/F / V/F 启动 / IPD 启动 + 观测器闭环。
// 想看无感时把下面这条 use 和 spawn 打开、有感那条注释掉。
// use crate::task::sensorless_control_task::sensorless_control_task;
use crate::task::optical_electricity_encoder_task::optical_electricity_encoder_task;
use crate::task::triple_shunt_current_task::triple_shunt_current_task;
use core::future::pending;
use defmt::*;
use embassy_executor::{task, Spawner};
use embassy_stm32::adc::{Adc, AdcChannel, SampleTime};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::{Level, Output, OutputType, Pull, Speed};
use embassy_stm32::mode::Async;
use embassy_stm32::peripherals::{ADC1, TIM3};
use embassy_stm32::time::{hz, khz, mhz};
use embassy_stm32::timer::complementary_pwm::{ComplementaryPwm, ComplementaryPwmPin};
use embassy_stm32::timer::input_capture::{CapturePin, InputCapture};
use embassy_stm32::pac::timer::vals::Mms2;
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::qei::{Config, Qei, QeiMode};
use embassy_stm32::timer::simple_pwm::PwmPin;
use embassy_stm32::timer::{qei, Channel};
use embassy_stm32::{bind_interrupts, dma, exti, interrupt, peripherals, timer, Peri};
use embassy_time::{Instant, Timer};
pub use spinphony::core::system::System;
use {defmt_rtt as _, panic_probe as _};

const CHIP: &str = env!("CHIP");

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
	info!("Hello {}", CHIP);

	let config = {
		use embassy_stm32::rcc::*;
		let mut config = embassy_stm32::Config::default();

		// lse : 32.768 KHz
		config.rcc.ls = LsConfig::default_lse();

		// hse : 25 MHz
		config.rcc.hse = Some(Hse {
			freq: mhz(25),
			mode: HseMode::Oscillator,
		});

		config.rcc.hsi48 = Some(Hsi48Config::default());

		// ===== PLL1 =====
		config.rcc.pll1 = Some(Pll {
			source: PllSource::HSE,
			prediv: PllPreDiv::DIV5,    // M = 5
			mul: PllMul::MUL192,        // N = 192
			fracn: None,
			divp: Some(PllDiv::DIV2),   // P = 2
			divq: Some(PllDiv::DIV8),   // Q = 8
			divr: Some(PllDiv::DIV2),   // R = 2
		});

		// ===== PLL2 =====
		config.rcc.pll2 = Some(Pll {
			source: PllSource::HSE,
			prediv: PllPreDiv::DIV5,
			mul: PllMul::MUL160,
			fracn: None,
			divp: Some(PllDiv::DIV4),
			divq: None,
			divr: None,
		});

		config.rcc.mux.adcsel = mux::Adcsel::PLL2_P;

		// ===== system clock =====

		config.rcc.sys = Sysclk::PLL1_P;

		// ===== bus prescalers =====

		config.rcc.ahb_pre = AHBPrescaler::DIV2;
		config.rcc.apb1_pre = APBPrescaler::DIV2;
		config.rcc.apb2_pre = APBPrescaler::DIV2;
		config.rcc.apb3_pre = APBPrescaler::DIV2;
		config.rcc.apb4_pre = APBPrescaler::DIV2;


		config
	};

	let _p = embassy_stm32::init(config);

	// LED (low level enabled)
	let mut led1 = Output::new(_p.PA15, Level::High, Speed::VeryHigh);
	let mut led2 = Output::new(_p.PE2, Level::High, Speed::VeryHigh);
	let mut led3 = Output::new(_p.PG15, Level::High, Speed::VeryHigh);
	let mut led4 = Output::new(_p.PB8, Level::High, Speed::VeryHigh);

	// buzzer
	let mut buzzer = Output::new(_p.PG7, Level::Low, Speed::VeryHigh);

	// button exti
	bind_interrupts!(
		pub struct ButtonIrqs {
			EXTI0 => exti::InterruptHandler<interrupt::typelevel::EXTI0>;
			EXTI2 => exti::InterruptHandler<interrupt::typelevel::EXTI2>;
			EXTI3 => exti::InterruptHandler<interrupt::typelevel::EXTI3>;
			EXTI4 => exti::InterruptHandler<interrupt::typelevel::EXTI4>;
			// EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
			EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
		}
	);
	let mut button1 = ExtiInput::new(_p.PA0, _p.EXTI0, Pull::Up, ButtonIrqs);
	let mut button2 = ExtiInput::new(_p.PG2, _p.EXTI2, Pull::Up, ButtonIrqs);
	let mut button3 = ExtiInput::new(_p.PC13, _p.EXTI13, Pull::Up, ButtonIrqs);
	let mut button4 = ExtiInput::new(_p.PG3, _p.EXTI3, Pull::Up, ButtonIrqs);
	let mut button5 = ExtiInput::new(_p.PG4, _p.EXTI4, Pull::Up, ButtonIrqs);

	// adc
	bind_interrupts!(pub struct Adc1DmaIrqs {
		DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
	});

	// #[unsafe(link_section = ".ram_d3")]
	// static mut DMA_BUF: [u16; 3] = [0; 3];
	// let mut read_buffer = unsafe { &mut DMA_BUF[..] };

	let adc1 = mk_static!(Adc<ADC1>, Adc::new(_p.ADC1));

	// let mut dma = _p.DMA1_CH0;
	// let mut motor_1_iu = _p.PA3.degrade_adc();
	// let mut motor_1_iv = _p.PA4.degrade_adc();
	// let mut motor_1_iw = _p.PA6.degrade_adc();


	let motor_1_iu = _p.PA3;
	let motor_1_iv = _p.PA4;
	let motor_1_iw = _p.PA6;

	let triple_shunt_current_sensor =
		TripleShuntCurrentSensorAmc1200sdubr::new(
			adc1,
			motor_1_iu,
			motor_1_iv,
			motor_1_iw,
		);

	// hall sensor
	// todo : hall input capture and XOR decode
	// bind_interrupts!(pub struct InputCaptureHallIrqs {
	// 	EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
	// });
	//
	// let motor_1_hall_u = ExtiInput::new(_p.PC6, _p.EXTI6, Pull::None, InputCaptureHallIrqs);
	// let motor_1_hall_v = ExtiInput::new(_p.PC7, _p.EXTI7, Pull::None, InputCaptureHallIrqs);
	// let motor_1_hall_w = ExtiInput::new(_p.PC8, _p.EXTI8, Pull::None, InputCaptureHallIrqs);
	//
	// let (
	// 	hall_sensor,
	// 	hall_runner
	// ) = new_hall(motor_1_hall_u, motor_1_hall_v, motor_1_hall_w);

	// optical-electricity encoder
	let qei = Qei::new(
		_p.TIM3,
		_p.PC6, // CH1
		_p.PC7, // CH2
		qei::Config {
			ch1_pull: Pull::Up,
			ch2_pull: Pull::Up,
			..Default::default()
		},
	);

	bind_interrupts!(pub struct QuadratureEncoderZIrqs {
		EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
	});
	let motor_1_q_encoder_z = ExtiInput::new(
		_p.PC8,
		_p.EXTI8,
		Pull::None,
		QuadratureEncoderZIrqs,
	);

	let (
		optical_electricity_encoder,
		optical_electricity_encoder_runner
	) = new_encoder(qei, motor_1_q_encoder_z, 1000 * 4);

	// motor 1 enable (high level is enaable)
	let mut motor_1_enable = Output::new(_p.PG12, Level::Low, Speed::VeryHigh);

	// complementary pwm & motor
	let motor_1_u_positive = PwmPin::new(_p.PA8, OutputType::PushPull);
	let motor_1_u_negative = ComplementaryPwmPin::new(_p.PB13, OutputType::PushPull);

	let motor_1_v_positive = PwmPin::new(_p.PA9, OutputType::PushPull);
	let motor_1_v_negative = ComplementaryPwmPin::new(_p.PB14, OutputType::PushPull);

	let motor_1_w_positive = PwmPin::new(_p.PA10, OutputType::PushPull);
	let motor_1_w_negative = ComplementaryPwmPin::new(_p.PB15, OutputType::PushPull);

	let mut complementary_pwm = ComplementaryPwm::new(
		_p.TIM1,
		// ch1
		Some(motor_1_u_positive),
		// ch1n
		Some(motor_1_u_negative),
		// ch2
		Some(motor_1_v_positive),
		// ch2n
		Some(motor_1_v_negative),
		// ch3
		Some(motor_1_w_positive),
		// ch3n
		Some(motor_1_w_negative),
		None,
		None,
		khz(20),
		CountingMode::CenterAlignedBothInterrupts,
	);
	complementary_pwm.set_dead_time(100);
	// ADC 采样同步：TRGO2 输出 update 事件（中心对齐波峰 / 波谷各一次，25 µs），
	// 电流采样驱动把它当成注入序列的触发源（见 enable_synchronized_sampling）。
	complementary_pwm.set_mms2(Mms2::UPDATE);
	complementary_pwm.enable(Channel::Ch1);
	complementary_pwm.enable(Channel::Ch2);
	complementary_pwm.enable(Channel::Ch3);

	let pmsm_motor = PmsmMotor42JSF840AS10008::new(
		complementary_pwm,
		24.0,
		1,
	);
	//=============================================================================================
	// _spawner.spawn(unwrap!(
	// 	hall_task(hall_runner)
	// ));

	_spawner.spawn(unwrap!(
		optical_electricity_encoder_runner_task(
			optical_electricity_encoder_runner
		)
	));

	_spawner.spawn(unwrap!(
	sensored_control_task(
	motor_1_enable,
	pmsm_motor,
	optical_electricity_encoder,
	triple_shunt_current_sensor
	)
	));

	// 无感示例：同一组外设只能给一个任务，切换时把上面这段 spawn 注释掉
	// _spawner.spawn(unwrap!(
	// sensorless_control_task(
	// motor_1_enable,
	// pmsm_motor,
	// optical_electricity_encoder,
	// triple_shunt_current_sensor
	// )
	// ));

	// _spawner.spawn(unwrap!(
	// 	optical_electricity_encoder_task(
	// 		optical_electricity_encoder
	// 	))
	// );


	// _spawner.spawn(unwrap!(
	// 	fd_can_task(can_fd1)
	// ));

	// loop {
	//
	// 	adc1.read(
	// 		dma.reborrow(),
	// 		Adc1DmaIrqs,
	// 		[
	// 			(&mut motor_1_iu, SampleTime::CYCLES16_5),
	// 			(&mut motor_1_iv, SampleTime::CYCLES16_5),
	// 			(&mut motor_1_iw, SampleTime::CYCLES16_5),
	// 		]
	// 			.into_iter(),
	// 		&mut read_buffer,
	// 	)
	// 		.await;
	//
	// 	debug!("motor_1_iu: {}, motor_1_iv: {}, motor_1_iw: {}", read_buffer[0], read_buffer[1], read_buffer[2]);
	//
	// 	Timer::after_millis(1).await;
	// }


	// make parent task alive
	pending::<()>().await;
}


// #[embassy_executor::task]
// async fn hall_task(mut runner: HallRunner<'static>) {
// 	runner.run().await;
// }


#[task]
async fn optical_electricity_encoder_runner_task(mut runner: EncoderRunner<'static, TIM3>) {
	runner.run().await;
}
