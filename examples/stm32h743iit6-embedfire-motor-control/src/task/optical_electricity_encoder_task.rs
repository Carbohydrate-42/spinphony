use crate::driver::optical_electricity_encoder_v2::EncoderSensor;
use spinphony::core::dynamic_system::DynamicSystem;
use spinphony::filter::low_pass_1_pole::LowPass1PoleParam;
use spinphony::math::angle::Angle;
use spinphony::observer::angular_velocity_calculator::{AngularVelocityCalculator, AngularVelocityCalculatorParam};
use defmt::debug;
use embassy_executor::task;
use embassy_time::{Instant, Timer};

#[task]
pub async fn optical_electricity_encoder_task(
	optical_electricity_encoder: EncoderSensor
) {
	let mut angular_velocity_calculator = AngularVelocityCalculator::new(
		AngularVelocityCalculatorParam {
			low_pass1_pole_param: LowPass1PoleParam {
				tf: 0.05,
			}
		}
	);


	let mut last = Instant::now().as_micros();

	loop {
		let now = Instant::now().as_micros();
		let mut dt = (now - last) as f32 * 1e-6;
		last = now;

		if dt <= 0.0 {
			dt = 1e-3
		}

		let position_meas = optical_electricity_encoder.mechanical_angle();
		let continuous_position_meas  = optical_electricity_encoder.continuous_angle();
		let position_meas_wrapped = Angle::wrap_to_pi(position_meas);


		// velocity calculator
		angular_velocity_calculator.set_input(continuous_position_meas);
		angular_velocity_calculator.update(dt);
		let velocity_meas = angular_velocity_calculator.output();

		debug!("position_meas: {}, position_meas_wrapped: {}, continuous_position_meas : {}, velocity_meas : {}",
			position_meas,
			position_meas_wrapped,
			continuous_position_meas,
			velocity_meas
		);

		// use await to yield task's control right
		Timer::after_millis(1).await;
	}
}
