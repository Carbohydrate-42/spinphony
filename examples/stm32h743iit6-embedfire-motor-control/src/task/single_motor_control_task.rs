use crate::driver::hall_sensor::HallSensor;
use crate::driver::optical_electricity_encoder_v2::EncoderSensor;
use crate::driver::pmsm_motor_42jsf840as10008::PmsmMotor42JSF840AS10008;
use crate::driver::triple_shunt_current_sensor_amc1200sdubr::TripleShuntCurrentSensorAmc1200sdubr;
use spinphony::motor_runner::{MotorControlMode, MotorRunner, MotorRunnerInput, MotorRunnerParam};
use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::{PosVelCurrCascadeControllerInput, PosVelCurrCascadeControllerParam};
use spinphony::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use spinphony::core::dynamic_system::DynamicSystem;
use spinphony::core::frequency_divider::FrequencyDivider;
use spinphony::filter::low_pass_1_pole::{LowPass1Pole, LowPass1PoleParam};
use spinphony::math::transforms::CoordinateTransform;
use spinphony::observer::angular_velocity_calculator::{AngularVelocityCalculator, AngularVelocityCalculatorParam};
use core::f32::consts::PI;
use defmt::{debug, error, info};
use embassy_executor::task;
use embassy_stm32::adc::SampleTime;
use embassy_stm32::gpio::Output;
use embassy_stm32::peripherals::{ADC1, PA3, PA4, PA6, TIM1};
use embassy_stm32::Peri;
use embassy_time::{Duration, Instant, Timer};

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

	// part 2. motor control init
	let mut motor_controller = MotorRunner::new(
		MotorRunnerParam {
			position_velocity_current_cascade_controller_param: PosVelCurrCascadeControllerParam {
				current_loop_pid_param: PIDControllerParam {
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
				// todo : debug position loop
				position_loop_pid_param: PIDControllerParam {
					kp: 0.5,
					ki: 0.0,
					kd: 0.1,
					output_limit: Some(3.0 * (2.0 * PI)),
					integral_limit: None,
				},
				loop_dividers: Default::default(),
			},
			voltage_frequency_launcher_param: VoltageFrequencyLauncherParam {
				velocity_start: 0.0,
				velocity_end: TARGET_VEL_RAD_S,
				ramp_time: 5.0,
				v_f_ratio: (pmsm_motor.voltage_power_supply / 5.0) / (TARGET_VEL_RAD_S),
			},
			sensorless_velocity_param: Default::default(),
			voltage_power_supply: pmsm_motor.voltage_power_supply,
			pole_pairs: pmsm_motor.pole_pairs,
			zero_position_angle: 0.0,
			mode: MotorControlMode::Velocity,
		}
	);


	// part 3. turn pmsm around open-loop to make encoder align
	info!("starting open loop velocity progress");
	motor_controller.set_mode(MotorControlMode::OpenLoopVelocity);

	let mut last = Instant::now();

	while !optical_electricity_encoder.is_aligned() {
		let now = Instant::now();
		let mut dt = now.duration_since(last).as_micros() as f32 * 1e-6;
		last = now;

		if dt <= 0.0 {
			dt = 1e-3
		}

		motor_controller.set_input(MotorRunnerInput {
			position_velocity_current_cascade_controller_input: PosVelCurrCascadeControllerInput::for_open_loop_velocity(
				// NOTICE : turn the motor around like a gentleman, don't be rude, if not PMSM may work unexpectedly
				pmsm_motor.voltage_power_supply * 0.05,
				2.0 * (2.0 * PI),
			)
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

		// use await to yield task's control right
		Timer::after_micros(1).await;
	};
	// loose
	let (
		zero_ua,
		zero_ub,
		zero_uc
	) = motor_controller.modulator.svpwm_with_vbus_bias(
		0.0,
		0.0,
		0.0,
	);
	pmsm_motor.set_pwm_output(
		zero_ua,
		zero_ub,
		zero_uc,
	);
	Timer::after(Duration::from_secs(1)).await;
	info!("finished open loop velocity progress to align the encoder zero position");

	// part 4. measure zero angle
	let (zero_ua, zero_ub, zero_uc) = motor_controller.modulator.svpwm_with_vbus_bias(
		// NOTICE : Ud should not be too large, especially for PMSM with low small shunt resistance
		// 		, shunt current would be very high when impulse raising
		pmsm_motor.voltage_power_supply * 0.1,
		0.0,
		0.0,
	);
	pmsm_motor.set_pwm_output(zero_ua, zero_ub, zero_uc);
	Timer::after(Duration::from_secs(1)).await;
	let zero_position_angle = (pmsm_motor.dir as f32) * optical_electricity_encoder.mechanical_angle();
	info!("zero position angle: {}", zero_position_angle);
	motor_controller.set_zero_position_angle(zero_position_angle);
	// loose
	let (
		zero_ua,
		zero_ub,
		zero_uc
	) = motor_controller.modulator.svpwm_with_vbus_bias(
		0.0,
		0.0,
		0.0,
	);
	pmsm_motor.set_pwm_output(
		zero_ua,
		zero_ub,
		zero_uc,
	);

	// part 5. angular-velocity calculator init
	let mut angular_velocity_calculator = AngularVelocityCalculator::new(
		AngularVelocityCalculatorParam {
			low_pass1_pole_param: LowPass1PoleParam {
				tf: 0.05,
			}
		}
	);

	// closed loop
	motor_controller.set_mode(MotorControlMode::Position);
	let mut log_print_div = FrequencyDivider::new(5000);
	let mut last = Instant::now();
	loop {
		let now = Instant::now();
		let mut dt = now.duration_since(last).as_micros() as f32 * 1e-6;
		last = now;

		if dt <= 0.0 {
			dt = 1e-3
		}

		// measure position
		let position_meas = (pmsm_motor.dir as f32) * optical_electricity_encoder.mechanical_angle();

		// velocity calculator
		angular_velocity_calculator.set_input(position_meas);
		angular_velocity_calculator.update(dt);
		let velocity_meas = angular_velocity_calculator.output();

		// read current
		let currents = triple_shunt_current_sensor.read(SampleTime::CYCLES8_5);
		let (id_meas, iq_meas) = CoordinateTransform::measure_dq(
			currents.iu,
			currents.iv,
			currents.iw,
			motor_controller.get_theta_by_mech_angle(position_meas),
		);
		let current_meas = iq_meas;

		motor_controller.set_input(MotorRunnerInput {
			position_velocity_current_cascade_controller_input:

			// PosVelCurrCascadeControllerInput::for_open_loop_velocity(
			// 	torque_ref,
			// 	TARGET_VEL_RAD_S,
			// )

			PosVelCurrCascadeControllerInput::for_position(
				(pmsm_motor.dir as f32) * TARGET_ANGLE_RAD,
				position_meas,
				velocity_meas,
				current_meas,
			)

			// PosVelCurrCascadeControllerInput::for_velocity(
			// 	TARGET_VEL_RAD_S,
			// 	position_meas,
			// 	velocity_meas,
			// 	current_meas,
			// )

			// PosVelCurrCascadeControllerInput::for_current(
			// 	TARGET_CURRENT_A,
			// 	current_meas,
			// )
		}
		);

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

		if log_print_div.tick() {
			debug!(
				"dt : {} , ua : {} , ub : {}, uc : {}, ia: {}, ib: {}, ic: {}, pos_meas : {}, current_meas : {}",
				dt,
				ua_with_vbus_bias, ub_with_vbus_bias, uc_with_vbus_bias,
				currents.iu, currents.iv, currents.iw,
				position_meas,
				current_meas
			);
		}

		// use await to yield task's control right
		Timer::after_micros(1).await;
	}
}
