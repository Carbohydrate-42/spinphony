use crate::driver::triple_shunt_current_sensor_amc1200sdubr::TripleShuntCurrentSensorAmc1200sdubr;
use defmt::{debug, info};
use embassy_executor::task;
use embassy_stm32::adc::{Adc, AdcChannel, SampleTime};
use embassy_stm32::peripherals::{ADC1, PA3, PA4, PA6};
use embassy_stm32::Peri;
use embassy_time::Timer;

#[task]
pub async fn triple_shunt_current_task(
	mut triple_shunt_current_sensor:
	TripleShuntCurrentSensorAmc1200sdubr<
		'static,
		ADC1,
		Peri<'static, PA3>,
		Peri<'static, PA4>,
		Peri<'static, PA6>
	>
) {
	let (
		offset_iu,
		offset_iv,
		offset_iw
	) = triple_shunt_current_sensor.calibrate(SampleTime::CYCLES8_5, 1000);

	info!("Current offsets: iu: {}, iv: {}, iw: {}", offset_iu, offset_iv, offset_iw);


	loop {
		let currents = triple_shunt_current_sensor.read(SampleTime::CYCLES8_5, 0.0001);

		debug!(
			"iu: {} A, iv: {} A, iw: {} A",
			currents.iu,
			currents.iv,
			currents.iw
		);

		Timer::after_millis(500).await;
	}
}
