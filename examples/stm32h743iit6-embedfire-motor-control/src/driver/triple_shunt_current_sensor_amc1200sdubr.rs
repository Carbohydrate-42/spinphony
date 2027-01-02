use spinphony::core::system::System;
use spinphony::filter::low_pass_1_pole::{LowPass1Pole, LowPass1PoleParam};
use embassy_stm32::adc::{Adc, AdcChannel, AnyAdcChannel, BasicAdcRegs};
use embassy_stm32::pac;

pub struct PhaseCurrents {
	pub iu: f32,
	pub iv: f32,
	pub iw: f32,
}

pub struct TripleShuntCurrentSensorAmc1200sdubr<'a, T>
where
	T: embassy_stm32::adc::Instance,
	<T::Regs as BasicAdcRegs>::SampleTime: Copy,
{
	adc: &'a mut Adc<'a, T>,

	ch_iu: AnyAdcChannel<'a, T>,
	ch_iv: AnyAdcChannel<'a, T>,
	ch_iw: AnyAdcChannel<'a, T>,

	/// 是否已切到 TIM1_TRGO2 触发的注入采样（见 `enable_synchronized_sampling`）
	synchronized: bool,

	/// 相电流低通是否生效（标定阶段的 Ls 辨识要算 di/dt，不能吃滤波器的相位滞后）
	filter_enabled: bool,

	offset_iu: u16,
	offset_iv: u16,
	offset_iw: u16,

	iu_filter: LowPass1Pole,
	iv_filter: LowPass1Pole,
	iw_filter: LowPass1Pole,
}

impl<'a, T> TripleShuntCurrentSensorAmc1200sdubr<'a, T>
where
	T: embassy_stm32::adc::Instance,
	<T::Regs as BasicAdcRegs>::SampleTime: Copy,
{
	const ADC_MAX: f32 = 65535.0;
	const VREF: f32 = 3.3;
	const RSENSE: f32 = 10e-3;
	const GAIN: f32 = 8.0;
	const CURRENT_SCALE: f32 = (Self::VREF / Self::ADC_MAX) / (Self::RSENSE * Self::GAIN);
	pub fn new<IU, IV, IW>(adc: &'a mut Adc<'a, T>, ch_iu: IU, ch_iv: IV, ch_iw: IW) -> Self
	where
		IU: AdcChannel<T> + 'a,
		IV: AdcChannel<T> + 'a,
		IW: AdcChannel<T> + 'a,
	{
		Self {
			adc,
			ch_iu: ch_iu.degrade_adc(),
			ch_iv: ch_iv.degrade_adc(),
			ch_iw: ch_iw.degrade_adc(),
			synchronized: false,
			filter_enabled: true,
			offset_iu: 0,
			offset_iv: 0,
			offset_iw: 0,
			// 电流环带宽要远高于电频率（15 rev/s × 4 极对 = 240 Hz），滤波器不能太重。
			// 切成 TIM1_TRGO2 同步采样后采样点固定在零矢量中心，已经干净很多；0.2 ms
			// 试过（无感闭环 |te| 从 0.055 涨到 0.069），所以保持 0.5 ms。
			iu_filter: LowPass1Pole::new(LowPass1PoleParam { tf: 0.0005 }),
			iv_filter: LowPass1Pole::new(LowPass1PoleParam { tf: 0.0005 }),
			iw_filter: LowPass1Pole::new(LowPass1PoleParam { tf: 0.0005 }),
		}
	}

	pub fn calibrate(
		&mut self,
		sample_time: <T::Regs as BasicAdcRegs>::SampleTime,
		samples: usize,
	) -> (f32, f32, f32) {
		self.offset_iu = Self::calibrate_channel(self.adc, &mut self.ch_iu, sample_time, samples);

		self.offset_iv = Self::calibrate_channel(self.adc, &mut self.ch_iv, sample_time, samples);

		self.offset_iw = Self::calibrate_channel(self.adc, &mut self.ch_iw, sample_time, samples);

		(
			Self::adc_to_current(self.offset_iu, 0),
			Self::adc_to_current(self.offset_iv, 0),
			Self::adc_to_current(self.offset_iw, 0),
		)
	}
	fn calibrate_channel<C>(
		adc: &mut Adc<'a, T>,
		ch: &mut C,
		sample_time: <T::Regs as BasicAdcRegs>::SampleTime,
		samples: usize,
	) -> u16
	where
		C: AdcChannel<T>,
	{
		let mut sum: u32 = 0;

		for _ in 0..samples {
			let v = adc.blocking_read(ch, sample_time);
			sum += v as u32;
		}

		(sum / samples as u32) as u16
	}

	fn adc_to_current(adc: u16, offset: u16) -> f32 {
		// 本板（野火 STM32H743 电机控制板）三相电流采样的极性相对“流入电机相线为正”
		// 的约定是反的（实测：施加 +d 轴电压时 ia 读数为负，校准 Rs 也为负），
		// 这里统一取负号修正。
		-((adc as i32 - offset as i32) as f32) * Self::CURRENT_SCALE
	}

	/// 开 / 关相电流低通。标定阶段关掉：`LsEstimator` 用过原点最小二乘回归
	/// `ud - Rs·id = Ls · di/dt`，用的电流被 0.5 ms 低通拖过相位后会系统性地把 Ls
	/// 估大（实测 0.58~1.53 mH 之间抖，真值 0.66）。同步采样后原始电流已经够干净。
	pub fn set_filter_enabled(&mut self, enabled: bool) {
		self.filter_enabled = enabled;
	}

	/// 让 ADC 改由 TIM1_TRGO2 触发的注入序列采样，替掉软件触发、逐个通道的
	/// `blocking_read`。
	///
	/// embassy-stm32 0.6.0 对 STM32H7（`adc_v4`）没有外部触发 / 注入组 API：
	/// `into_ring_buffered`、`InjectedAdc`、`Trigger` 都只对 v2 / v3 / g4 开（见
	/// embassy-stm32 `src/adc/mod.rs` 的 cfg），所以这里直接写 PAC：
	///
	/// - 注入序列 3 个 rank：iu、iv、iw，采样时间 `sample_time`；
	/// - `JSQR.JEXTSEL = 8`（TIM1_TRGO2）、`JEXTEN = 上升沿`；
	/// - `CFGR`: `JQDIS = 1`（不用注入上下文队列，单序列常驻）、`JAUTO = 0`（注入组自己
	///   的触发）、`JDISCEN = 0`、`AUTDLY = 0`；
	/// - `CR.JADSTART = 1` 武装注入组，等下一个触发沿。
	///
	/// 配合 TIM1 `set_mms2(Mms2::UPDATE)`：中心对齐 PWM 的 update 事件在计数波峰 /
	/// 波谷（两个零矢量中心）各触发一次，20 kHz PWM 下每 25 µs 一组采样，采样点与
	/// 开关纹波相位固定。
	///
	/// 本板是 AMC1200 隔离放大器在线采样（shunt 串在相线上），波峰波谷两个零矢量处
	/// 电流都在过 shunt，取哪个都行；以后上单电阻重构时这里要改成只留波谷那一次。
	/// 返回是否真的切到了同步采样（等不到第一次触发就退回软件触发）。
	pub fn enable_synchronized_sampling(&mut self, sample_time: embassy_stm32::adc::SampleTime) -> bool {
		use embassy_stm32::pac::adc::vals::Exten;

		const JEXTSEL_TIM1_TRGO2: u8 = 8;

		let adc = pac::ADC1;
		let channels = [
			self.ch_iu.get_hw_channel(),
			self.ch_iv.get_hw_channel(),
			self.ch_iw.get_hw_channel(),
		];

		// 通道级采样时间（SMPR1 管通道 0..9，SMPR2 管通道 10..19）
		for c in channels {
			if c <= 9 {
				adc.smpr(0).modify(|w| w.set_smp(c as usize, sample_time));
			} else {
				adc.smpr(1).modify(|w| w.set_smp((c - 10) as usize, sample_time));
			}
		}

		adc.cfgr().modify(|w| {
			w.set_jqdis(true);
			w.set_jauto(false);
			w.set_jdiscen(false);
			w.set_autdly(false);
		});
		adc.jsqr().modify(|w| {
			w.set_jl(2); // 3 个 rank（JL = 个数 - 1）
			w.set_jextsel(JEXTSEL_TIM1_TRGO2);
			w.set_jexten(Exten::RISING_EDGE);
			w.set_jsq(0, channels[0]);
			w.set_jsq(1, channels[1]);
			w.set_jsq(2, channels[2]);
		});

		// 清一次完成标志，再武装注入组
		adc.isr().write(|w| w.set_jeos(true));
		adc.cr().modify(|w| w.set_jadstart(true));

		// 等第一组触发（TIM1 在跑，正常 ≤ 25 µs 就该来）；等不到就退回软件触发，
		// 否则会把恒定的 JDR 当成相电流喂给电流环。
		let start = embassy_time::Instant::now();
		while !adc.isr().read().jeos() {
			if start.elapsed().as_millis() > 2 {
				return false;
			}
		}

		self.synchronized = true;
		true
	}

	pub fn read(
		&mut self,
		sample_time: <T::Regs as BasicAdcRegs>::SampleTime,
		dt: f32,
	) -> PhaseCurrents {
		let (adc_iu, adc_iv, adc_iw) = if self.synchronized {
			let adc = pac::ADC1;
			// 注入序列完成：JEOS 写 1 清零，JDR1..3 就是这一组的三相电流
			if adc.isr().read().jeos() {
				adc.isr().write(|w| w.set_jeos(true));
			}
			(
				adc.jdr(0).read().jdata() as u16,
				adc.jdr(1).read().jdata() as u16,
				adc.jdr(2).read().jdata() as u16,
			)
		} else {
			(
				self.adc.blocking_read(&mut self.ch_iu, sample_time),
				self.adc.blocking_read(&mut self.ch_iv, sample_time),
				self.adc.blocking_read(&mut self.ch_iw, sample_time),
			)
		};

		let iu = Self::adc_to_current(adc_iu, self.offset_iu);
		let iv = Self::adc_to_current(adc_iv, self.offset_iv);
		let iw = Self::adc_to_current(adc_iw, self.offset_iw);

		if !self.filter_enabled {
			return PhaseCurrents { iu, iv, iw };
		}

		self.iu_filter.set_input(iu);
		self.iu_filter.update(dt);

		self.iv_filter.set_input(iv);
		self.iv_filter.update(dt);

		self.iw_filter.set_input(iw);
		self.iw_filter.update(dt);

		// output
		PhaseCurrents {
			iu: self.iu_filter.output(),
			iv: self.iv_filter.output(),
			iw: self.iw_filter.output(),
		}
	}
}
