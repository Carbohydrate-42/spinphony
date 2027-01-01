use crate::driver::angle_encoder_as5600::AngleEncoderAs5600;
use crate::driver::bldc_motor_2208::BldcMotor2208;
use crate::driver::two_shunt_current_sensor_ina240a2::TwoShuntCurrentSensorIna240a2;
use spinphony::control::sensorless_velocity::{
	SensorlessStartupParam, SensorlessVelocityParam,
};
use spinphony::control::interpolation_1d::{InterpolationShape, Interpolation1DParam};
use spinphony::domain::{Command, Measurement, MotorLifecycleControl};
use spinphony::motor_runner::{MotorRunner, MotorRunnerModeParam, MotorRunnerParam};
use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::PosVelCurrCascadeControllerParam;
use spinphony::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use spinphony::core::system::System;
use spinphony::filter::low_pass_1_pole::LowPass1PoleParam;
use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::observer::angle_observer::{AngleObserver, AngleObserverParam};
use spinphony::observer::angular_velocity_calculator::{AngularVelocityCalculator, AngularVelocityCalculatorParam};
use spinphony::observer::phase_lock_loop_angle_observer::PhaseLockLoopAngleObserverParam;
use spinphony::observer::sliding_mode_back_emf_observer::{SlidingModeBackEmfInput, SlidingModeBackEmfParam};
use core::f32::consts::PI;
use defmt::{debug, error, info};
use embassy_executor::task;
use embassy_time::{Duration, Instant, Timer};
// don't worry, this error are all attributed to rust-analyzer
use esp_hal::peripherals::{ADC1, GPIO36, GPIO39};

type TriplePhaseCurrentMeasurer1 =
TwoShuntCurrentSensorIna240a2<'static, ADC1<'static>, GPIO39<'static>, GPIO36<'static>>;

const TARGET_VEL_RAD_S: f32 = 15.0 * (2.0 * PI);

#[task]
pub async fn motor_0_no_angle_sensor_control(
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

	// part 2. motor-controller init
	let mut motor_controller = MotorRunner::new(
		MotorRunnerParam {
			motor: bldc_motor.motor_param(),
			zero_position_angle: 0.0,
			align_voltage: 0.0,
			protection: Default::default(),
			voltage_slew_rate: None,
			mode: MotorRunnerModeParam::SensorlessVelocity(SensorlessVelocityParam {
				startup: SensorlessStartupParam::Vf(VoltageFrequencyLauncherParam {
					trajectory: Interpolation1DParam {
						value_start: 0.0,
						value_end: TARGET_VEL_RAD_S,
						duration: 5.0,
						shape: InterpolationShape::Linear,
					},
					v_f_ratio: (bldc_motor.voltage_power_supply / 2.0) / (TARGET_VEL_RAD_S),
					voltage_boost: 0.0,
				}),
				switch_param: Default::default(),
				cascade_controller_param: PosVelCurrCascadeControllerParam {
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
						current_d_loop_pid_param: PIDControllerParam {
							kp: 3.0,
							ki: 100.0,
							kd: 0.0,
							output_limit: Some(6.0),
							integral_limit: Some(6.0),
						},
						current_q_loop_pid_param: PIDControllerParam {
							kp: 3.0,
							ki: 100.0,
							kd: 0.0,
							output_limit: Some(6.0),
							integral_limit: Some(6.0),
						},
						output_limiter: Default::default(),
						loop_dividers: Default::default(),
					},
				}
			}),
		}
	);

	// part 3. angle-observer init
	let mut angle_observer = AngleObserver::new(AngleObserverParam {
		sliding_mode_back_emf_param: SlidingModeBackEmfParam {
			l_s: bldc_motor.l_s,
			r_s: bldc_motor.r_s,
			smo_h: 0.3,
			smo_limit: 0.5,
			lpf_tf: 0.001,
		},
		phase_lock_loop_angle_observer_param: PhaseLockLoopAngleObserverParam {
			pid_param: PIDControllerParam {
				kp: 521.0,
				ki: 40000.0,
				kd: 0.0,
				output_limit: None,
				integral_limit: None,
			},
			lpf_tf: 0.0008,
		},
	});

	// part 4. angular-velocity calculator init
	let mut angular_velocity_calculator = AngularVelocityCalculator::new(
		AngularVelocityCalculatorParam {
			low_pass1_pole_param: LowPass1PoleParam {
				tf: 0.02,
			}
		}
	);

	// part 6. closed loop
	let _ = motor_controller.start();
	let mut last = Instant::now().as_micros();

	let mut electrical_angle_smo_prev: f32 = 0.0;
	let mut u_alpha_prev = 0.0;
	let mut u_beta_prev = 0.0;

	loop {
		// dt
		let now = Instant::now().as_micros();
		let dt = (now - last) as f32 * 1e-6;
		last = now;

		// current measure
		let (ia_meas, ib_meas, ic_meas) = triple_phase_current_measurer.read_phase_currents();
		let (id_meas, iq_meas) = CoordinateTransform::measure_dq(
			ia_meas,
			ib_meas,
			ic_meas,
			// position_meas * (bldc_motor.pole_pairs as f32),
			electrical_angle_smo_prev,
		);

		// angle observer
		let (i_alpha, i_beta) = CoordinateTransform::clarke(ia_meas, ib_meas, ic_meas);

		angle_observer.set_input(SlidingModeBackEmfInput {
			i_alpha,
			i_beta,
			u_alpha: u_alpha_prev,
			u_beta: u_beta_prev,
		});
		angle_observer.update(dt);
		let angle_observer_output = angle_observer.output();
		let electrical_angle_smo = angle_observer_output.electrical_angle;
		let vel_meas_smo = angle_observer_output.electrical_velocity / (bldc_motor.pole_pairs as f32);
		electrical_angle_smo_prev = electrical_angle_smo;

		// foc controller
		motor_controller.set_command(Command::for_velocity(TARGET_VEL_RAD_S));
		motor_controller.set_measurement(Measurement {
			position: Angle::wrap_to_pi(
				electrical_angle_smo / (bldc_motor.pole_pairs as f32),
			),
			velocity: vel_meas_smo,
			current_d: id_meas,
			current_q: iq_meas,
			bus_voltage: bldc_motor.voltage_power_supply,
			temperature: 0.0,
		});

		motor_controller.update(dt);
		let (
			ua_with_vbus_bias,
			ub_with_vbus_bias,
			uc_with_vbus_bias
		) = motor_controller.output();

		// calculate and store u_alpha & u_beta
		let (ud, uq, electrical_angle) = motor_controller.state.park_result;

		let (
			u_alpha,
			u_beta
		) = CoordinateTransform::inverse_park(ud, uq, electrical_angle);

		u_alpha_prev = u_alpha;
		u_beta_prev = u_beta;


		// pwm output
		bldc_motor.set_pwm_output(
			ua_with_vbus_bias,
			ub_with_vbus_bias,
			uc_with_vbus_bias,
		);
	}
}
