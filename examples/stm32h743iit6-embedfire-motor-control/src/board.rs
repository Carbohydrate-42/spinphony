//! STM32H743IIT6 野火（EmbedFire）电机控制板板级外设定义（BSP）
//!
//! 时钟配置与外设初始化都集中在这里，`main.rs` 只负责把 `Board` 里的外设交给
//! 驱动和任务。这里只做到「原始外设」：电流采样、编码器、三相 PWM 由
//! `driver` + `task` 组装。

use embassy_stm32::adc::Adc;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::{Level, Output, OutputType, Pull, Speed};
use embassy_stm32::mode::Async;
use embassy_stm32::pac::timer::vals::Mms2;
use embassy_stm32::peripherals::{ADC1, TIM1, TIM3};
use embassy_stm32::time::{khz, mhz};
use embassy_stm32::timer::complementary_pwm::{ComplementaryPwm, ComplementaryPwmPin};
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::qei::{self, Qei};
use embassy_stm32::timer::simple_pwm::PwmPin;
use embassy_stm32::timer::Channel;
use embassy_stm32::{bind_interrupts, exti, interrupt, peripherals, Config, Peri, Peripherals};

use crate::mk_static;

bind_interrupts!(pub struct ButtonIrqs {
	EXTI0 => exti::InterruptHandler<interrupt::typelevel::EXTI0>;
	EXTI2 => exti::InterruptHandler<interrupt::typelevel::EXTI2>;
	EXTI3 => exti::InterruptHandler<interrupt::typelevel::EXTI3>;
	EXTI4 => exti::InterruptHandler<interrupt::typelevel::EXTI4>;
	// EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
	EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
});

bind_interrupts!(pub struct QuadratureEncoderZIrqs {
	EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
});

/// STM32H743IIT6 电机控制板板载外设
#[allow(dead_code)]
pub struct Board {
	/// 状态 LED1，PA15（低电平点亮）
	pub led1: Output<'static>,
	/// 状态 LED2，PE2
	pub led2: Output<'static>,
	/// 状态 LED3，PG15
	pub led3: Output<'static>,
	/// 状态 LED4，PB8
	pub led4: Output<'static>,

	/// 蜂鸣器，PG7
	pub buzzer: Output<'static>,

	/// 用户按键 1，PA0，exti
	pub button1: ExtiInput<'static, Async>,
	/// 用户按键 2，PG2，exti
	pub button2: ExtiInput<'static, Async>,
	/// 用户按键 3，PC13，exti
	pub button3: ExtiInput<'static, Async>,
	/// 用户按键 4，PG3，exti
	pub button4: ExtiInput<'static, Async>,
	/// 用户按键 5，PG4，exti
	pub button5: ExtiInput<'static, Async>,

	/// 三相电流采样 ADC1（16 位，ADC 时钟 50 MHz；采样方式见
	/// `TripleShuntCurrentSensorAmc1200sdubr`）
	pub adc1: &'static mut Adc<'static, ADC1>,
	/// 电机 1 U 相电流采样：PA3
	pub motor_1_iu: Peri<'static, peripherals::PA3>,
	/// 电机 1 V 相电流采样：PA4
	pub motor_1_iv: Peri<'static, peripherals::PA4>,
	/// 电机 1 W 相电流采样：PA6
	pub motor_1_iw: Peri<'static, peripherals::PA6>,

	/// 电机 1 正交编码器：TIM3_CH1/CH2 = PC6/PC7
	pub qei: Qei<'static, TIM3>,
	/// 电机 1 编码器 Z 相：PC8，exti
	pub motor_1_q_encoder_z: ExtiInput<'static, Async>,

	/// 电机 1 使能（高电平使能），PG12
	pub motor_1_enable: Output<'static>,
	/// 电机 1 三相互补 PWM：TIM1，20 kHz，死区 100 tick（0.42 µs @ 240 MHz）
	pub motor_1_pwm: ComplementaryPwm<'static, TIM1>,
}

/// LED / 蜂鸣器
struct Gpio {
	led1: Output<'static>,
	led2: Output<'static>,
	led3: Output<'static>,
	led4: Output<'static>,
	buzzer: Output<'static>,
}

/// 五路按键
struct Buttons {
	button1: ExtiInput<'static, Async>,
	button2: ExtiInput<'static, Async>,
	button3: ExtiInput<'static, Async>,
	button4: ExtiInput<'static, Async>,
	button5: ExtiInput<'static, Async>,
}

/// 电机 1 正交编码器 + Z 相
struct Encoder {
	qei: Qei<'static, TIM3>,
	z: ExtiInput<'static, Async>,
}

/// 电机 1 使能 + 三相互补 PWM
struct Motor1 {
	enable: Output<'static>,
	pwm: ComplementaryPwm<'static, TIM1>,
}

impl Board {
	/// 板级初始化：时钟 -> 各类外设
	pub fn init() -> Self {
		let p = embassy_stm32::init(Self::clock_config());

		let Peripherals {
			PA15: pa15,
			PE2: pe2,
			PG15: pg15,
			PB8: pb8,
			PG7: pg7,
			PA0: pa0,
			EXTI0: exti0,
			PG2: pg2,
			EXTI2: exti2,
			PC13: pc13,
			EXTI13: exti13,
			PG3: pg3,
			EXTI3: exti3,
			PG4: pg4,
			EXTI4: exti4,
			ADC1: adc1_peri,
			PA3: pa3,
			PA4: pa4,
			PA6: pa6,
			TIM3: tim3,
			PC6: pc6,
			PC7: pc7,
			PC8: pc8,
			EXTI8: exti8,
			PG12: pg12,
			TIM1: tim1,
			PA8: pa8,
			PB13: pb13,
			PA9: pa9,
			PB14: pb14,
			PA10: pa10,
			PB15: pb15,
			..
		} = p;

		let gpio = Self::init_gpio(pa15, pe2, pg15, pb8, pg7);
		let buttons = Self::init_buttons(pa0, exti0, pg2, exti2, pc13, exti13, pg3, exti3, pg4, exti4);
		let adc1 = Self::init_adc(adc1_peri);
		let encoder = Self::init_encoder(tim3, pc6, pc7, pc8, exti8);
		let motor1 = Self::init_motor1(pg12, tim1, pa8, pb13, pa9, pb14, pa10, pb15);

		Self {
			led1: gpio.led1,
			led2: gpio.led2,
			led3: gpio.led3,
			led4: gpio.led4,
			buzzer: gpio.buzzer,
			button1: buttons.button1,
			button2: buttons.button2,
			button3: buttons.button3,
			button4: buttons.button4,
			button5: buttons.button5,
			adc1,
			motor_1_iu: pa3,
			motor_1_iv: pa4,
			motor_1_iw: pa6,
			qei: encoder.qei,
			motor_1_q_encoder_z: encoder.z,
			motor_1_enable: motor1.enable,
			motor_1_pwm: motor1.pwm,
		}
	}

	/// 时钟配置：LSE 32.768 kHz + HSE 25 MHz + HSI48
	///
	/// - PLL1：VCO_in = 5 MHz，VCO_out = 960 MHz；P=2 -> SYSCLK 480 MHz，
	///   Q=8 -> 120 MHz，R=2 -> 480 MHz
	/// - PLL2：VCO_in = 5 MHz，VCO_out = 800 MHz；P=4 -> ADC 200 MHz
	/// - AHB 240 MHz / APB1-4 均为 240 MHz（各 DIV2）
	fn clock_config() -> Config {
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
	}

	/// LED（低电平点亮）+ 蜂鸣器
	fn init_gpio(
		pa15: Peri<'static, peripherals::PA15>,
		pe2: Peri<'static, peripherals::PE2>,
		pg15: Peri<'static, peripherals::PG15>,
		pb8: Peri<'static, peripherals::PB8>,
		pg7: Peri<'static, peripherals::PG7>,
	) -> Gpio {
		Gpio {
			led1: Output::new(pa15, Level::High, Speed::VeryHigh),
			led2: Output::new(pe2, Level::High, Speed::VeryHigh),
			led3: Output::new(pg15, Level::High, Speed::VeryHigh),
			led4: Output::new(pb8, Level::High, Speed::VeryHigh),
			buzzer: Output::new(pg7, Level::Low, Speed::VeryHigh),
		}
	}

	/// 五路按键，均上拉 + exti
	fn init_buttons(
		pa0: Peri<'static, peripherals::PA0>,
		exti0: Peri<'static, peripherals::EXTI0>,
		pg2: Peri<'static, peripherals::PG2>,
		exti2: Peri<'static, peripherals::EXTI2>,
		pc13: Peri<'static, peripherals::PC13>,
		exti13: Peri<'static, peripherals::EXTI13>,
		pg3: Peri<'static, peripherals::PG3>,
		exti3: Peri<'static, peripherals::EXTI3>,
		pg4: Peri<'static, peripherals::PG4>,
		exti4: Peri<'static, peripherals::EXTI4>,
	) -> Buttons {
		Buttons {
			button1: ExtiInput::new(pa0, exti0, Pull::Up, ButtonIrqs),
			button2: ExtiInput::new(pg2, exti2, Pull::Up, ButtonIrqs),
			button3: ExtiInput::new(pc13, exti13, Pull::Up, ButtonIrqs),
			button4: ExtiInput::new(pg3, exti3, Pull::Up, ButtonIrqs),
			button5: ExtiInput::new(pg4, exti4, Pull::Up, ButtonIrqs),
		}
	}

	/// ADC1：三相电流采样
	fn init_adc(adc1: Peri<'static, ADC1>) -> &'static mut Adc<'static, ADC1> {
		mk_static!(Adc<'static, ADC1>, Adc::new(adc1))
	}

	/// 正交编码器：TIM3_CH1/CH2 = PC6/PC7，Z 相 PC8 走 EXTI
	fn init_encoder(
		tim3: Peri<'static, TIM3>,
		pc6: Peri<'static, peripherals::PC6>,
		pc7: Peri<'static, peripherals::PC7>,
		pc8: Peri<'static, peripherals::PC8>,
		exti8: Peri<'static, peripherals::EXTI8>,
	) -> Encoder {
		Encoder {
			qei: Qei::new(
				tim3,
				pc6, // CH1
				pc7, // CH2
				qei::Config {
					ch1_pull: Pull::Up,
					ch2_pull: Pull::Up,
					..Default::default()
				},
			),
			z: ExtiInput::new(pc8, exti8, Pull::None, QuadratureEncoderZIrqs),
		}
	}

	/// 电机 1：使能 gpio + TIM1 三相互补 PWM（20 kHz，死区 100 tick）
	fn init_motor1(
		pg12: Peri<'static, peripherals::PG12>,
		tim1: Peri<'static, TIM1>,
		pa8: Peri<'static, peripherals::PA8>,
		pb13: Peri<'static, peripherals::PB13>,
		pa9: Peri<'static, peripherals::PA9>,
		pb14: Peri<'static, peripherals::PB14>,
		pa10: Peri<'static, peripherals::PA10>,
		pb15: Peri<'static, peripherals::PB15>,
	) -> Motor1 {
		let u_positive = PwmPin::new(pa8, OutputType::PushPull);
		let u_negative = ComplementaryPwmPin::new(pb13, OutputType::PushPull);
		let v_positive = PwmPin::new(pa9, OutputType::PushPull);
		let v_negative = ComplementaryPwmPin::new(pb14, OutputType::PushPull);
		let w_positive = PwmPin::new(pa10, OutputType::PushPull);
		let w_negative = ComplementaryPwmPin::new(pb15, OutputType::PushPull);

		let mut pwm = ComplementaryPwm::new(
			tim1,
			Some(u_positive), // ch1
			Some(u_negative), // ch1n
			Some(v_positive), // ch2
			Some(v_negative), // ch2n
			Some(w_positive), // ch3
			Some(w_negative), // ch3n
			None,
			None,
			khz(20),
			CountingMode::CenterAlignedBothInterrupts,
		);
		pwm.set_dead_time(100);
		// ADC 采样同步：TRGO2 输出 update 事件（中心对齐波峰 / 波谷各一次，25 µs），
		// 电流采样驱动把它当成注入序列的触发源（见 enable_synchronized_sampling）。
		pwm.set_mms2(Mms2::UPDATE);
		pwm.enable(Channel::Ch1);
		pwm.enable(Channel::Ch2);
		pwm.enable(Channel::Ch3);

		Motor1 {
			enable: Output::new(pg12, Level::Low, Speed::VeryHigh),
			pwm,
		}
	}
}
