use crate::driver::angle_encoder_as5600::AngleEncoderAs5600;
use crate::driver::bldc_motor_2208::BldcMotor2208;
use crate::driver::two_shunt_current_sensor_ina240a2::TwoShuntCurrentSensorIna240a2;
use spinphony::domain::{Command, Measurement, MotorLifecycleControl};
use spinphony::motor_calibrator::{MotorCalibrator, MotorCalibratorInput, MotorCalibratorParam};
use spinphony::motor_runner::{MotorRunner, MotorRunnerModeParam, MotorRunnerParam};
use spinphony::core::system::{ResetableSystem, System};
use spinphony::core::frequency_divider::FrequencyDivider;
use spinphony::filter::low_pass_1_pole::LowPass1PoleParam;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::observer::angular_velocity_calculator::{AngularVelocityCalculator, AngularVelocityCalculatorParam};
use core::f32::consts::PI;
use defmt::{debug, error, info};
use embassy_executor::task;
use embassy_time::Instant;
// don't worry, this error are all attributed to rust-analyzer
use esp_hal::peripherals::{ADC1, GPIO36, GPIO39};

type TriplePhaseCurrentMeasurer1 =
TwoShuntCurrentSensorIna240a2<'static, ADC1<'static>, GPIO39<'static>, GPIO36<'static>>;

#[task]
pub async fn motor_0_control_task(
	mut bldc_motor: BldcMotor2208<'static>,
	mut angle_encoder: AngleEncoderAs5600<'static>,
	mut triple_phase_current_measurer: TriplePhaseCurrentMeasurer1,
) {
	// part 1. current measurer init
	triple_phase_current_measurer.calibrate();

	info!("current sensor offset a : {}, b : {}",
		triple_phase_current_measurer.offset_a,
		triple_phase_current_measurer.offset_b
	);

	info!("init triple phase currents for motor 0: {}", triple_phase_current_measurer.read_phase_currents());

	// part 2. motor calibration: current offset -> phase order -> encoder zero -> Rs / Ls / flux
	let mut motor_param = bldc_motor.motor_param();
	let flux_velocity = 2.0 * (2.0 * PI);
	let flux_v_f_ratio =
		(bldc_motor.voltage_power_supply / 2.0) / (15.0 * (2.0 * PI));
	let mut calibrator = MotorCalibrator::new(MotorCalibratorParam {
		motor: motor_param,
		align_voltage: 1.0,
		phase_order_voltage: 2.0,
		settle_time: 0.5,
		ls_decay_time: 0.05,
		flux_velocity,
		flux_ramp_time: 1.0,
		flux_v_f_ratio,
		flux_settle_time: 0.5,
		..Default::default()
	});
	let mut angular_velocity_calculator = AngularVelocityCalculator::new(
		AngularVelocityCalculatorParam {
			low_pass1_pole_param: LowPass1PoleParam {
				tf: 0.02,
			}
		}
	);

	info!("starting motor calibration");
	let mut last = Instant::now().as_micros();
	let calibration = loop {
		let now = Instant::now().as_micros();
		let mut dt = (now - last) as f32 * 1e-6;
		last = now;
		if dt <= 0.0 {
			dt = 1e-3;
		}

		let position_meas = (bldc_motor.dir as f32)
			* angle_encoder.get_angle().await.unwrap_or_else(|_| {
				error!("read angle error, set 0.0 as default");
				0.0f32
			});
		angular_velocity_calculator.set_input(position_meas);
		angular_velocity_calculator.update(dt);
		let velocity_meas = angular_velocity_calculator.output();
		let (ia, ib, ic) = triple_phase_current_measurer.read_phase_currents();

		calibrator.set_input(MotorCalibratorInput {
			position_meas,
			velocity_meas,
			phase_current_a: ia,
			phase_current_b: ib,
			phase_current_c: ic,
			bus_voltage_meas: bldc_motor.voltage_power_supply,
		});
		calibrator.update(dt);
		let (ua, ub, uc) = calibrator.output();
		bldc_motor.set_pwm_output(ua, ub, uc);

		if let Some(result) = calibrator.result() {
			break result;
		}
	};
	info!(
		"calibration done: zero={}, rs={}, ls={}, flux={}",
		calibration.zero_position_angle,
		calibration.rs,
		calibration.ls,
		calibration.flux_linkage,
	);
	calibration.apply_to_motor(&mut motor_param);
	angular_velocity_calculator.reset();

	// part 3. foc-controller init
	let mut foc_controller = MotorRunner::new(MotorRunnerParam {
		motor: motor_param,
		zero_position_angle: calibration.zero_position_angle,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});

	// part 4. closed loop
	let torque_ref: f32 = bldc_motor.voltage_power_supply / 2.0;
	const TARGET_ANGLE_RAD: f32 = 0.8 * PI;
	const TARGET_VEL_RAD_S: f32 = 10.0 * (2.0 * PI);
	const TARGET_CURRENT_A: f32 = 0.5;

	let mut log_print_div = FrequencyDivider::new(2500);
	let mut last = Instant::now().as_micros();

	let _ = foc_controller.start();

	loop {
		let now = Instant::now().as_micros();
		let dt = (now - last) as f32 * 1e-6;
		last = now;

		// position measure
		let position_meas = (bldc_motor.dir as f32) * angle_encoder.get_angle().await.unwrap_or_else(|_| {
			error!("read angle error, set 0.0 as default");
			0.0f32
		});

		// velocity calculator
		angular_velocity_calculator.set_input(position_meas);
		angular_velocity_calculator.update(dt);
		let velocity_meas = angular_velocity_calculator.output();

		// current measure
		let (ia, ib, ic) = triple_phase_current_measurer.read_phase_currents();
		let (id_meas, iq_meas) = CoordinateTransform::measure_dq_by_mech_pos(
			ia,
			ib,
			ic,
			position_meas,
			bldc_motor.pole_pairs,
		);

		// do update
		foc_controller.set_command(Command::for_open_loop_velocity(
			torque_ref,
			TARGET_VEL_RAD_S,
		));
		foc_controller.set_measurement(Measurement {
			position: position_meas,
			velocity: velocity_meas,
			current_d: id_meas,
			current_q: iq_meas,
			bus_voltage: bldc_motor.voltage_power_supply,
			temperature: 0.0,
		});
		foc_controller.update(dt);
		let (
			ua_with_vbus_bias,
			ub_with_vbus_bias,
			uc_with_vbus_bias
		) = foc_controller.output();

		let (
			ua,
			ub,
			uc
		) = foc_controller.state.triple_phase_voltage;

		// pwm output
		bldc_motor.set_pwm_output(
			ua_with_vbus_bias,
			ub_with_vbus_bias,
			uc_with_vbus_bias,
		);

		if log_print_div.tick() {
			// debug!(
			// 	"ua : {} , ub : {}, uc : {}, ia : {}, ib: {}, ic : {}",
			// 	ua, ub, uc,
			// 	ia, ib, ic
			// );
		}
	}
}
