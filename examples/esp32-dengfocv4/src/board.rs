//! ESP32（DengFoC v4 电机驱动板）板级外设定义（BSP）
//!
//! 时钟与外设初始化都集中在这里，`main.rs` 只负责把 `Board` 里的外设交给驱动和任务。
//! 这里只做到「原始外设」：电流采样、角度编码器、三相 PWM 由 `driver` + `task` 组装。
//!
//! 板子资源：两路电机各用 INA240A2 采两相电流（ADC1 / ADC2，11 dB 衰减）、LEDC 低速组
//! 生成 30 kHz 三相 PWM（每路电机一个定时器 + 三个通道）；I2C0 接 AS5600 角度编码器；
//! RMT 通道留给 WS2812 灯带。

use crate::mk_static;
use esp_hal::analog::adc::{Adc, AdcConfig, AdcPin, Attenuation};
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::ledc::channel::{self, ChannelIFace};
use esp_hal::ledc::timer::{self, TimerIFace};
use esp_hal::ledc::{LSGlobalClkSource, Ledc, LowSpeed};
use esp_hal::peripherals::{
	ADC1, ADC2, GPIO2, GPIO5, GPIO12, GPIO14, GPIO18, GPIO19, GPIO23, GPIO25, GPIO26, GPIO27,
	GPIO32, GPIO33, GPIO34, GPIO35, GPIO36, GPIO39, I2C0, I2C1, RMT,
};
use esp_hal::rmt::{
	Channel as RmtChannel, ConstChannelAccess, Rmt, Tx, TxChannelConfig, TxChannelCreator,
};
use esp_hal::time::Rate;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::{Async, Blocking};

/// ESP32 DengFoC v4 驱动板板载外设
pub struct Board {
	/// 电机总使能（高电平使能），GPIO12
	pub motor_enable: Output<'static>,

	/// AS5600 角度编码器 I2C：SCL = GPIO18，SDA = GPIO19
	pub i2c0: I2c<'static, Async>,
	/// 第二路 I2C（当前未使用）：SCL = GPIO5，SDA = GPIO23
	pub i2c1: I2c<'static, Async>,

	/// 电机 0 两相电流采样 ADC1
	pub adc1: Adc<'static, ADC1<'static>, Blocking>,
	/// 电机 0 A 相电流采样：GPIO39
	pub m0_current_phase_a: AdcPin<GPIO39<'static>, ADC1<'static>>,
	/// 电机 0 B 相电流采样：GPIO36
	pub m0_current_phase_b: AdcPin<GPIO36<'static>, ADC1<'static>>,

	/// 电机 1 两相电流采样 ADC2
	pub adc2: Adc<'static, ADC2<'static>, Blocking>,
	/// 电机 1 A 相电流采样：GPIO35
	pub m1_current_phase_a: AdcPin<GPIO35<'static>, ADC2<'static>>,
	/// 电机 1 B 相电流采样：GPIO34
	pub m1_current_phase_b: AdcPin<GPIO34<'static>, ADC2<'static>>,

	/// 电机 0 三相 PWM（LEDC Timer0，30 kHz 8 位）：A = GPIO32，B = GPIO33，C = GPIO25
	pub m0_pwm_a: channel::Channel<'static, LowSpeed>,
	pub m0_pwm_b: channel::Channel<'static, LowSpeed>,
	pub m0_pwm_c: channel::Channel<'static, LowSpeed>,

	/// 电机 1 三相 PWM（LEDC Timer1，30 kHz 8 位）：A = GPIO26，B = GPIO27，C = GPIO14
	pub m1_pwm_a: channel::Channel<'static, LowSpeed>,
	pub m1_pwm_b: channel::Channel<'static, LowSpeed>,
	pub m1_pwm_c: channel::Channel<'static, LowSpeed>,

	/// WS2812 灯带的 RMT 发送通道：GPIO2，2 分频（80 MHz → 40 MHz）；当前任务被注释掉
	pub rmt_tx: RmtChannel<Async, ConstChannelAccess<Tx, 0>>,
}

impl Board {
	/// 板级初始化：时钟 -> 各类外设
	pub fn init() -> Self {
		let peripherals =
			esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));

		// embassy 的时基
		let timg0 = TimerGroup::new(peripherals.TIMG0);
		esp_hal_embassy::init(timg0.timer0);

		let rmt_tx = Self::init_rmt(peripherals.RMT, peripherals.GPIO2);
		let i2c0 = Self::init_i2c0(peripherals.I2C0, peripherals.GPIO18, peripherals.GPIO19);
		let i2c1 = Self::init_i2c1(peripherals.I2C1, peripherals.GPIO5, peripherals.GPIO23);

		// adc (current sensor : 2 phase)
		let mut adc1_config = AdcConfig::new();
		let m0_current_phase_a =
			adc1_config.enable_pin(peripherals.GPIO39, Attenuation::_11dB);
		let m0_current_phase_b =
			adc1_config.enable_pin(peripherals.GPIO36, Attenuation::_11dB);
		let adc1 = Adc::new(peripherals.ADC1, adc1_config);

		let mut adc2_config = AdcConfig::new();
		let m1_current_phase_a =
			adc2_config.enable_pin(peripherals.GPIO35, Attenuation::_11dB);
		let m1_current_phase_b =
			adc2_config.enable_pin(peripherals.GPIO34, Attenuation::_11dB);
		let adc2 = Adc::new(peripherals.ADC2, adc2_config);

		// 电机总使能（默认拉低 = 不使能）
		let motor_enable =
			Output::new(peripherals.GPIO12, Level::Low, OutputConfig::default());

		// ledc（低速组 PWM）
		let ledc: &'static mut Ledc<'static> =
			mk_static!(Ledc<'static>, Ledc::new(peripherals.LEDC));
		ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);

		// setup ledc for motor 0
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

		let mut m0_pwm_a = Self::configure_pwm_channel(
			ledc,
			channel::Number::Channel0,
			Output::new(peripherals.GPIO32, Level::Low, OutputConfig::default()),
			ls_timer0,
		);
		let mut m0_pwm_b = Self::configure_pwm_channel(
			ledc,
			channel::Number::Channel1,
			Output::new(peripherals.GPIO33, Level::Low, OutputConfig::default()),
			ls_timer0,
		);
		let mut m0_pwm_c = Self::configure_pwm_channel(
			ledc,
			channel::Number::Channel2,
			Output::new(peripherals.GPIO25, Level::Low, OutputConfig::default()),
			ls_timer0,
		);

		// setup ledc for motor 1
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

		let mut m1_pwm_a = Self::configure_pwm_channel(
			ledc,
			channel::Number::Channel3,
			Output::new(peripherals.GPIO26, Level::Low, OutputConfig::default()),
			ls_timer1,
		);
		let mut m1_pwm_b = Self::configure_pwm_channel(
			ledc,
			channel::Number::Channel4,
			Output::new(peripherals.GPIO27, Level::Low, OutputConfig::default()),
			ls_timer1,
		);
		let mut m1_pwm_c = Self::configure_pwm_channel(
			ledc,
			channel::Number::Channel5,
			Output::new(peripherals.GPIO14, Level::Low, OutputConfig::default()),
			ls_timer1,
		);

		Self {
			motor_enable,
			i2c0,
			i2c1,
			adc1,
			m0_current_phase_a,
			m0_current_phase_b,
			adc2,
			m1_current_phase_a,
			m1_current_phase_b,
			m0_pwm_a,
			m0_pwm_b,
			m0_pwm_c,
			m1_pwm_a,
			m1_pwm_b,
			m1_pwm_c,
			rmt_tx,
		}
	}

	/// RMT 发送通道：GPIO2，2 分频（80 MHz → 40 MHz），留给 WS2812
	fn init_rmt(rmt: RMT<'static>, gpio2: GPIO2<'static>) -> RmtChannel<Async, ConstChannelAccess<Tx, 0>> {
		Rmt::new(rmt, Rate::from_mhz(80))
			.unwrap()
			.into_async()
			.channel0
			.configure_tx(
				gpio2,
				// 2 分频 : 80MHz → 40MHz
				TxChannelConfig::default().with_clk_divider(2),
			)
			.unwrap()
	}

	/// I2C0：AS5600 角度编码器（SCL = GPIO18，SDA = GPIO19），异步模式
	fn init_i2c0(
		i2c0: I2C0<'static>,
		scl: GPIO18<'static>,
		sda: GPIO19<'static>,
	) -> I2c<'static, Async> {
		I2c::new(i2c0, I2cConfig::default())
			.unwrap()
			.with_scl(scl)
			.with_sda(sda)
			.into_async()
	}

	/// I2C1：备用（SCL = GPIO5，SDA = GPIO23），异步模式
	fn init_i2c1(
		i2c1: I2C1<'static>,
		scl: GPIO5<'static>,
		sda: GPIO23<'static>,
	) -> I2c<'static, Async> {
		I2c::new(i2c1, I2cConfig::default())
			.unwrap()
			.with_scl(scl)
			.with_sda(sda)
			.into_async()
	}

	/// 配置一个 LEDC PWM 通道：占空比 0，推挽输出
	fn configure_pwm_channel<'a>(
		ledc: &'a Ledc<'a>,
		number: channel::Number,
		pin: Output<'a>,
		timer: &'a timer::Timer<LowSpeed>,
	) -> channel::Channel<'a, LowSpeed> {
		let mut channel = ledc.channel(number, pin);
		channel
			.configure(channel::config::Config {
				timer,
				// 初始占空比: 0
				duty_pct: 0,
				// 推挽输出
				pin_config: channel::config::PinConfig::PushPull,
			})
			.unwrap();
		channel
	}
}
