use spinphony::core::system::System;
use spinphony::filter::low_pass_1_pole::{LowPass1Pole, LowPass1PoleParam};
use embassy_stm32::adc::{Adc, AdcChannel, BasicAdcRegs};

pub struct PhaseCurrents {
	pub iu: f32,
	pub iv: f32,
	pub iw: f32,
}

pub struct TripleShuntCurrentSensorAmc1200sdubr<'a, T, IU, IV, IW>
where
	T: embassy_stm32::adc::Instance,
	IU: AdcChannel<T>,
	IV: AdcChannel<T>,
	IW: AdcChannel<T>,
	<T::Regs as BasicAdcRegs>::SampleTime: Copy,
{
	adc: &'a mut Adc<'a, T>,

	ch_iu: IU,
	ch_iv: IV,
	ch_iw: IW,

	offset_iu: u16,
	offset_iv: u16,
	offset_iw: u16,

	iu_filter: LowPass1Pole,
	iv_filter: LowPass1Pole,
	iw_filter: LowPass1Pole,
}

impl<'a, T, IU, IV, IW> TripleShuntCurrentSensorAmc1200sdubr<'a, T, IU, IV, IW>
where
	T: embassy_stm32::adc::Instance,
	IU: AdcChannel<T>,
	IV: AdcChannel<T>,
	IW: AdcChannel<T>,
	<T::Regs as BasicAdcRegs>::SampleTime: Copy,
{
	const ADC_MAX: f32 = 65535.0;
	const VREF: f32 = 3.3;
	const RSENSE: f32 = 10e-3;
	const GAIN: f32 = 8.0;
	const CURRENT_SCALE: f32 = (Self::VREF / Self::ADC_MAX) / (Self::RSENSE * Self::GAIN);
	pub fn new(adc: &'a mut Adc<'a, T>, ch_iu: IU, ch_iv: IV, ch_iw: IW) -> Self {
		Self {
			adc,
			ch_iu,
			ch_iv,
			ch_iw,
			offset_iu: 0,
			offset_iv: 0,
			offset_iw: 0,
			// 电流环带宽要远高于电频率（15 rev/s × 4 极对 = 240 Hz），滤波器不能太重
			iu_filter: LowPass1Pole::new(LowPass1PoleParam { tf: 0.0002 }),
			iv_filter: LowPass1Pole::new(LowPass1PoleParam { tf: 0.0002 }),
			iw_filter: LowPass1Pole::new(LowPass1PoleParam { tf: 0.0002 }),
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
	pub fn read(
		&mut self,
		sample_time: <T::Regs as BasicAdcRegs>::SampleTime,
		dt: f32,
	) -> PhaseCurrents {
		let adc_iu = self.adc.blocking_read(&mut self.ch_iu, sample_time);
		let adc_iv = self.adc.blocking_read(&mut self.ch_iv, sample_time);
		let adc_iw = self.adc.blocking_read(&mut self.ch_iw, sample_time);

		self.iu_filter.set_input(Self::adc_to_current(adc_iu, self.offset_iu));
		self.iu_filter.update(dt);

		self.iv_filter.set_input(Self::adc_to_current(adc_iv, self.offset_iv));
		self.iv_filter.update(dt);

		self.iw_filter.set_input(Self::adc_to_current(adc_iw, self.offset_iw));
		self.iw_filter.update(dt);

		// output
		PhaseCurrents {
			iu: self.iu_filter.output(),
			iv: self.iv_filter.output(),
			iw: self.iw_filter.output(),
		}
	}
}
