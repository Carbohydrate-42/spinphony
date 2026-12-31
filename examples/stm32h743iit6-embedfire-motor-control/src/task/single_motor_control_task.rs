use crate::driver::hall_sensor::HallSensor;
use crate::driver::optical_electricity_encoder_v2::EncoderSensor;
use crate::driver::pmsm_motor_42jsf840as10008::PmsmMotor42JSF840AS10008;
use crate::driver::triple_shunt_current_sensor_amc1200sdubr::TripleShuntCurrentSensorAmc1200sdubr;
use spinphony::calibration::PhaseOrder;
use spinphony::domain::{Command, Measurement, MotorLifecycleControl};
use spinphony::motor_calibrator::{MotorCalibrator, MotorCalibratorInput, MotorCalibratorParam};
use spinphony::motor_runner::{MotorRunner, MotorRunnerModeParam, MotorRunnerParam};
use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::PosVelCurrCascadeControllerParam;
use spinphony::core::system::{ResetableSystem, System};
use spinphony::core::frequency_divider::FrequencyDivider;
use spinphony::filter::low_pass_1_pole::{LowPass1Pole, LowPass1PoleParam};
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::observer::angular_velocity_calculator::{AngularVelocityCalculator, AngularVelocityCalculatorParam};
use core::f32::consts::PI;
use defmt::{debug, error, info};
use embassy_executor::task;
use embassy_stm32::adc::SampleTime;
use embassy_stm32::gpio::Output;
use embassy_stm32::peripherals::{ADC1, PA3, PA4, PA6, TIM1};
use embassy_stm32::Peri;
use embassy_time::{Duration, Instant, Ticker, Timer};

#[task]
pub async fn single_motor_control_task(
	mut motor_1_enable: Output<'static>,
	mut pmsm_motor: PmsmMotor42JSF840AS10008<'static, TIM1>,
	// hall_sensor: HallSensor,
	optical_electricity_encoder: EncoderSensor,
	mut triple_shunt_current_sensor:
	TripleShuntCurrentSensorAmc1200sdubr<
		'static,
		ADC1,
		Peri<'static, PA3>,
		Peri<'static, PA4>,
		Peri<'static, PA6>
	>,
) {
	info!("after 3 secs, motor will be enable");
	Timer::after_secs(3).await;
	motor_1_enable.set_high();


	// NOTICE : torque_ref should not be too large, some time i may make motor hard to do OpenLoopVelocity
	let torque_ref: f32 = pmsm_motor.voltage_power_supply * 0.5;
	const TARGET_ANGLE_RAD: f32 = 0.8 * PI;
	const TARGET_VEL_RAD_S: f32 = 15.0 * (2.0 * PI);
	const TARGET_CURRENT_A: f32 = 2.0;


	// part 1. current sensor init
	let (
		offset_iu,
		offset_iv,
		offset_iw
	) = triple_shunt_current_sensor.calibrate(SampleTime::CYCLES8_5, 1000);

	info!("Current offsets: iu: {}, iv: {}, iw: {}", offset_iu, offset_iv, offset_iw);

	// part 2. motor calibration: current offset -> phase order -> encoder zero -> Rs / Ls / flux
	let mut motor_param = pmsm_motor.motor_param();
	// 磁链辨识用较高的转速：低速时死区造成的电压误差占比大，会把磁链估高。
	let flux_velocity = 5.0 * (2.0 * PI);
	let flux_v_f_ratio = 0.05;
	let mut calibrator = MotorCalibrator::new(MotorCalibratorParam {
		motor: motor_param,
		align_voltage: 1.0,
		phase_order_voltage: 1.0,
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
				tf: 0.05,
			}
		}
	);

	info!("starting motor calibration");
	let mut last = Instant::now();
	let mut calibration_ticker = Ticker::every(Duration::from_micros(100)); // 10 kHz
	let mut calibration_log_div = FrequencyDivider::new(2000); // ~200 ms
	let calibration = loop {
		let now = Instant::now();
		let mut dt = now.duration_since(last).as_micros() as f32 * 1e-6;
		last = now;
		if !(dt > 0.0) {
			dt = 1e-4;
		}
		if dt > 0.05 {
			dt = 0.05;
		}

		let position_meas =
			(pmsm_motor.dir as f32) * optical_electricity_encoder.mechanical_angle();
		angular_velocity_calculator.set_input(position_meas);
		angular_velocity_calculator.update(dt);
		let velocity_meas = angular_velocity_calculator.output();
		let currents = triple_shunt_current_sensor.read(SampleTime::CYCLES8_5, dt);

		calibrator.set_input(MotorCalibratorInput {
			position_meas,
			velocity_meas,
			phase_current_a: currents.iu,
			phase_current_b: currents.iv,
			phase_current_c: currents.iw,
			bus_voltage_meas: pmsm_motor.voltage_power_supply,
		});
		calibrator.update(dt);
		let (ua, ub, uc) = calibrator.output();
		pmsm_motor.set_pwm_output(ua, ub, uc);

		if calibration_log_div.tick() {
			debug!(
				"cal stage {}: ia={} ib={} ic={} pos={} vel={} ua={} ub={} uc={}",
				calibrator.stage() as u8,
				currents.iu,
				currents.iv,
				currents.iw,
				position_meas,
				velocity_meas,
				ua,
				ub,
				uc
			);
		}

		if let Some(result) = calibrator.result() {
			break result;
		}
		calibration_ticker.next().await;
	};
	let phase_order_code: u8 = match calibration.phase_order {
		Some(PhaseOrder::Normal) => 1,
		Some(PhaseOrder::Reversed) => 2,
		_ => 0,
	};
	info!(
		"calibration done: zero={}, rs={}, ls={}, flux={}, phase_order={}",
		calibration.zero_position_angle,
		calibration.rs,
		calibration.ls,
		calibration.flux_linkage,
		phase_order_code,
	);
	calibration.apply_to_motor(&mut motor_param);
	angular_velocity_calculator.reset();

	// part 3. motor control init
	let cascade_controller_param = PosVelCurrCascadeControllerParam {
		current_d_loop_pid_param: PIDControllerParam {
			kp: 0.4,
			ki: 30.0,
			kd: 0.0,
			output_limit: Some(pmsm_motor.voltage_power_supply),
			integral_limit: Some(2.0),
		},
		current_q_loop_pid_param: PIDControllerParam {
			kp: 0.4,
			ki: 30.0,
			kd: 0.0,
			output_limit: Some(pmsm_motor.voltage_power_supply),
			integral_limit: Some(2.0),
		},
		velocity_loop_pid_param: PIDControllerParam {
			kp: 0.08,
			ki: 0.5,
			kd: 0.0,
			output_limit: Some(3.0),
			integral_limit: Some(3.0),
		},
		position_loop_pid_param: PIDControllerParam {
			kp: 0.5,
			ki: 0.0,
			kd: 0.1,
			output_limit: Some(3.0 * (2.0 * PI)),
			integral_limit: None,
		},
		output_limiter: Default::default(),
		loop_dividers: Default::default(),
	};
	let mut motor_controller = MotorRunner::new(MotorRunnerParam {
		motor: motor_param,
		zero_position_angle: calibration.zero_position_angle,
		align_voltage: 0.0,
		protection: Default::default(),
		voltage_slew_rate: None,
		// mode: MotorRunnerModeParam::Position(cascade_controller_param),
		mode: MotorRunnerModeParam::OpenLoopVelocity,
	});
	let _ = motor_controller.start();

	// open-loop V/F test
	const OPEN_LOOP_TARGET_VEL_RAD_S: f32 = 15.0 * (2.0 * PI); // 15 rev/s mechanical
	const OPEN_LOOP_RAMP_TIME_S: f32 = 5.0;
	// 实测反电动势约 1.1 V @ 10 rev/s -> 约 0.0175 V/(mech rad/s)；留一点余量取 0.02
	const OPEN_LOOP_V_F_RATIO: f32 = 0.02; // V per mechanical rad/s
	const OPEN_LOOP_V_BOOST: f32 = 0.25; // V at standstill

	let mut open_loop_elapsed: f32 = 0.0;
	let mut log_print_div = FrequencyDivider::new(1000); // ~100 ms at 10 kHz
	let mut control_ticker = Ticker::every(Duration::from_micros(100)); // 10 kHz
	let mut id_avg_sum: f32 = 0.0;
	let mut iq_avg_sum: f32 = 0.0;
	let mut avg_count: u32 = 0;
	let mut last = Instant::now();
	loop {
		let now = Instant::now();
		let mut dt = now.duration_since(last).as_micros() as f32 * 1e-6;
		last = now;
		if !(dt > 0.0) {
			dt = 1e-4;
		}
		if dt > 0.05 {
			dt = 0.05;
		}

		// measure position
		let position_meas = (pmsm_motor.dir as f32) * optical_electricity_encoder.mechanical_angle();

		// velocity calculator
		angular_velocity_calculator.set_input(position_meas);
		angular_velocity_calculator.update(dt);
		let velocity_meas = angular_velocity_calculator.output();

		// read current
		let currents = triple_shunt_current_sensor.read(SampleTime::CYCLES8_5, dt);
		let (id_meas, iq_meas) = CoordinateTransform::measure_dq(
			currents.iu,
			currents.iv,
			currents.iw,
			motor_controller.get_theta_by_mech_angle(position_meas),
		);

		// open-loop V/F ramp: velocity ramps from 0 to target, voltage follows V/F + boost
		open_loop_elapsed += dt;
		let ramp = (open_loop_elapsed / OPEN_LOOP_RAMP_TIME_S).min(1.0);
		let velocity_ref = OPEN_LOOP_TARGET_VEL_RAD_S * ramp;
		let voltage_ref = OPEN_LOOP_V_BOOST + OPEN_LOOP_V_F_RATIO * velocity_ref;
		motor_controller.set_command(Command::for_open_loop_velocity(
			voltage_ref,
			velocity_ref,
		));

		motor_controller.set_measurement(Measurement {
			position: position_meas,
			velocity: velocity_meas,
			current_d: id_meas,
			current_q: iq_meas,
			bus_voltage: pmsm_motor.voltage_power_supply,
			temperature: 0.0,
		});

		motor_controller.update(dt);
		let (
			ua_with_vbus_bias,
			ub_with_vbus_bias,
			uc_with_vbus_bias
		) = motor_controller.output();


		pmsm_motor.set_pwm_output(
			ua_with_vbus_bias,
			ub_with_vbus_bias,
			uc_with_vbus_bias,
		);

		id_avg_sum += id_meas;
		iq_avg_sum += iq_meas;
		avg_count += 1;

		if log_print_div.tick() {
			let (_ud_ref, uq_ref, theta_ref) = motor_controller.telemetry().park_result;
			let inv = 1.0 / avg_count as f32;
			debug!(
				"dt:{} v_ref:{} v_meas:{} theta:{} uq:{} ua:{} ub:{} uc:{} id_avg:{} iq_avg:{} pos:{}",
				dt,
				velocity_ref,
				velocity_meas,
				theta_ref,
				uq_ref,
				ua_with_vbus_bias,
				ub_with_vbus_bias,
				uc_with_vbus_bias,
				id_avg_sum * inv,
				iq_avg_sum * inv,
				position_meas,
			);
			id_avg_sum = 0.0;
			iq_avg_sum = 0.0;
			avg_count = 0;
		}

		// use await to yield task's control right
		control_ticker.next().await;
	}
}
