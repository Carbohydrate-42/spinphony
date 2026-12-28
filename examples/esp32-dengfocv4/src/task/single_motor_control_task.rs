use crate::driver::angle_encoder_as5600::AngleEncoderAs5600;
use crate::driver::bldc_motor_2208::BldcMotor2208;
use crate::driver::two_shunt_current_sensor_ina240a2::TwoShuntCurrentSensorIna240a2;
use spinphony::motor_runner::{MotorControlMode, MotorRunner, MotorRunnerInput, MotorRunnerParam};
use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::{PosVelCurrCascadeControllerInput, PosVelCurrCascadeControllerParam};
use spinphony::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use spinphony::core::dynamic_system::DynamicSystem;
use spinphony::core::frequency_divider::FrequencyDivider;
use spinphony::filter::low_pass_1_pole::LowPass1PoleParam;
use spinphony::math::transforms::CoordinateTransform;
use spinphony::observer::angular_velocity_calculator::{AngularVelocityCalculator, AngularVelocityCalculatorParam};
use core::f32::consts::PI;
use defmt::{debug, error, info};
use embassy_executor::task;
use embassy_time::{Duration, Instant, Timer};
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

	// part 2. foc-controller init
	let mut foc_controller = MotorRunner::new(
		MotorRunnerParam {
			position_velocity_current_cascade_controller_param: PosVelCurrCascadeControllerParam {
				position_loop_pid_param: PIDControllerParam {
					kp: 5.0,
					ki: 0.0,
					kd: 0.2,
					// 限制 vel_ref
					output_limit: Some(30.0),
					integral_limit: None,
				},
				velocity_loop_pid_param: PIDControllerParam {
					kp: 0.05,
					ki: 0.5,
					kd: 0.0,
					// 最大 iq_ref
					output_limit: Some(0.6),
					integral_limit: Some(0.6),
				},
				current_loop_pid_param: PIDControllerParam {
					kp: 3.0,
					ki: 100.0,
					kd: 0.0,
					output_limit: Some(6.0),
					integral_limit: Some(6.0),
				},
				loop_dividers: Default::default(),
			},
			voltage_frequency_launcher_param: VoltageFrequencyLauncherParam::default(),
			sensorless_velocity_param: Default::default(),
			voltage_power_supply: bldc_motor.voltage_power_supply,
			pole_pairs: bldc_motor.pole_pairs,
			zero_position_angle: 0.0,
			mode: MotorControlMode::OpenLoopVelocity,
		}
	);

	// part 3. measure zero angle
	let (zero_ua, zero_ub, zero_uc) = foc_controller.modulator.svpwm_with_vbus_bias(
		bldc_motor.voltage_power_supply / 3.0,
		0.0,
		0.0,
	);
	bldc_motor.set_pwm_output(zero_ua, zero_ub, zero_uc);
	Timer::after(Duration::from_millis(400)).await;
	let zero_position_angle = (bldc_motor.dir as f32) * angle_encoder.get_angle().await.unwrap_or_else(|_| {
		error!("read init angle error, set 0.0 as default");
		0.0f32
	});
	info!("zero position angle: {}", zero_position_angle);
	foc_controller.set_zero_position_angle(zero_position_angle);


	// part 4. angular-velocity calculator init
	let mut angular_velocity_calculator = AngularVelocityCalculator::new(
		AngularVelocityCalculatorParam {
			low_pass1_pole_param: LowPass1PoleParam {
				tf: 0.02,
			}
		}
	);

	// part 5. closed loop
	let torque_ref: f32 = bldc_motor.voltage_power_supply / 2.0;
	const TARGET_ANGLE_RAD: f32 = 0.8 * PI;
	const TARGET_VEL_RAD_S: f32 = 10.0 * (2.0 * PI);
	const TARGET_CURRENT_A: f32 = 0.5;

	let mut log_print_div = FrequencyDivider::new(2500);
	let mut last = Instant::now().as_micros();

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
		let current_meas = iq_meas;

		// do update
		foc_controller.set_input(MotorRunnerInput {
			position_velocity_current_cascade_controller_input:

			PosVelCurrCascadeControllerInput::for_open_loop_velocity(
				torque_ref,
				TARGET_VEL_RAD_S,
			)

			// PosVelCurrCascadeControllerInput::for_position(
			// 	(bldc_motor.dir as f32) * TARGET_ANGLE_RAD,
			// 	position_meas,
			// 	velocity_meas,
			// 	current_meas,
			// )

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
