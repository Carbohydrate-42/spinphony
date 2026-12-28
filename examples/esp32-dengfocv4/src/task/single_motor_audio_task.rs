use crate::driver::bldc_motor_2208::BldcMotor2208;
use crate::music::melody_player::MelodyPlayer;
use crate::music::music_note::Note;
use crate::music::oscillator::{OscInput, OscParam, Oscillator};
use spinphony::motor_runner::{MotorControlMode, MotorRunner, MotorRunnerParam};
use spinphony::control::pid_controller::PIDControllerParam;
use spinphony::control::pos_vel_curr_cascade_controller::PosVelCurrCascadeControllerParam;
use spinphony::control::voltage_frequency_launcher::VoltageFrequencyLauncherParam;
use spinphony::core::dynamic_system::DynamicSystem;
use spinphony::core::frequency_divider::FrequencyDivider;
use defmt::info;
use embassy_executor::task;
use embassy_time::{Instant, Timer};

///
///
/// todo : polyphony must be handled
#[task(pool_size = 2)]
pub async fn motor_audio_task(
	mut bldc_motor: BldcMotor2208<'static>,
	notes: &'static [Note],
	motor_id: u8
) {
	info!("motor_audio_task start ID {}", motor_id);
	// part 1. foc-controller init
	let foc_controller = MotorRunner::new(
		MotorRunnerParam {
			position_velocity_current_cascade_controller_param: PosVelCurrCascadeControllerParam {
				position_loop_pid_param: PIDControllerParam::default(),
				velocity_loop_pid_param: PIDControllerParam::default(),
				current_loop_pid_param: PIDControllerParam::default(),
				loop_dividers: Default::default(),
			},
			voltage_frequency_launcher_param: VoltageFrequencyLauncherParam::default(),
			sensorless_velocity_param: Default::default(),
			voltage_power_supply: bldc_motor.voltage_power_supply,
			pole_pairs: bldc_motor.pole_pairs,
			zero_position_angle: 0.0,
			mode: MotorControlMode::Position,
		}
	);

	// part 2. player init
	let mut log_print_div = FrequencyDivider::new(5000);

	let mut player = MelodyPlayer::new(notes);

	let mut osc = Oscillator::new(OscParam {
		init_freq: 440.0,
	});

	let mut last = Instant::now().as_micros();

	loop {

		// --- dt ---
		let now = Instant::now().as_micros();
		let dt = (now - last) as f32 * 1e-6;
		last = now;

		// --- melody ---
		player.update(dt);

		let freq = player.current_freq();

		// --- oscillator ---
		osc.set_input(OscInput {
			freq,
			gate: freq > 0.0,
		});

		osc.update(dt);

		let sample = osc.output().sample;

		// --- audio voltage ---
		let uq = sample * 4.0;

		// --- FOC ---
		let (ua, ub, uc) = foc_controller.modulator.svpwm_with_vbus_bias(
			0.0,
			uq,
			0.0,
		);

		bldc_motor.set_pwm_output(ua, ub, uc);

		// if log_print_div.tick() {
		// 	debug!(
		// 		"dt : {}",
		// 		dt
		// 	);
		// }

		// yield this task
		Timer::after_micros(1).await;
	}
}

