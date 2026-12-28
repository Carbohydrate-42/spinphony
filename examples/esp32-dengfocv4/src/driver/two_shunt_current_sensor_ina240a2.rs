use esp_hal::analog::adc::{Adc, AdcChannel, AdcPin, RegisterAccess};
use esp_hal::Blocking;
use nb::block;

pub struct TwoShuntCurrentSensorIna240a2<'a, ADC, PhaseAPin, PhaseBPin>
where
	ADC: RegisterAccess,
	PhaseAPin: AdcChannel,
	PhaseBPin: AdcChannel,
{
	adc: Adc<'a, ADC, Blocking>,
	phase_a_pin: AdcPin<PhaseAPin, ADC>,
	phase_b_pin: AdcPin<PhaseBPin, ADC>,

	pub offset_a: f32,
	pub offset_b: f32,

	volts_to_amps: f32,
}

impl<'a, ADC, PhaseAPin, PhaseBPin> TwoShuntCurrentSensorIna240a2<'a, ADC, PhaseAPin, PhaseBPin>
where
	ADC: RegisterAccess + 'a,
	PhaseAPin: AdcChannel,
	PhaseBPin: AdcChannel,
{
	const ADC_VOLTAGE: f32 = 3.3;
	const ADC_RESOLUTION: f32 = 4095.0;
	const ADC_CONV: f32 = Self::ADC_VOLTAGE / Self::ADC_RESOLUTION;

	/// shunt: 0.01
	/// amp_gain: 50.0
	pub fn new(
		adc: Adc<'a, ADC, Blocking>,
		pin_a: AdcPin<PhaseAPin, ADC>,
		pin_b: AdcPin<PhaseBPin, ADC>,
		shunt: f32,
		amp_gain: f32,
	) -> Self {
		Self {
			adc,
			phase_a_pin: pin_a,
			phase_b_pin: pin_b,
			offset_a: 0.0,
			offset_b: 0.0,
			volts_to_amps: 1.0 / shunt / amp_gain,
		}
	}

	fn read_voltage_a(&mut self) -> f32 {
		let raw: u16 = block!(self.adc.read_oneshot(&mut self.phase_a_pin)).unwrap();
		raw as f32 * Self::ADC_CONV
	}

	fn read_voltage_b(&mut self) -> f32 {
		let raw: u16 = block!(self.adc.read_oneshot(&mut self.phase_b_pin)).unwrap();
		raw as f32 * Self::ADC_CONV
	}

	/// 校准零电流偏移
	pub fn calibrate(&mut self) {
		const ROUNDS: usize = 1000;

		let mut sum_a = 0.0;
		let mut sum_b = 0.0;

		for _ in 0..ROUNDS {
			sum_a += self.read_voltage_a();
			sum_b += self.read_voltage_b();
		}

		self.offset_a = sum_a / ROUNDS as f32;
		self.offset_b = sum_b / ROUNDS as f32;
	}

	/// 返回 (Ia, Ib, Ic)
	pub fn read_phase_currents(&mut self) -> (f32, f32, f32) {
		let va = self.read_voltage_a();
		let vb = self.read_voltage_b();

		let ia = (va - self.offset_a) * -self.volts_to_amps;
		let ib = (vb - self.offset_b) * -self.volts_to_amps;

		let ic = -(ia + ib);

		(ia, ib, ic)
	}
}
