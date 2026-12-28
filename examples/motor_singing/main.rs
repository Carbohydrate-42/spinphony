//! 电机唱歌示例：`MelodyPlayer` + `Oscillator` 生成音调信号。
//!
//! 运行：
//! ```text
//! cargo run --example motor_singing
//! cargo run --example motor_singing -- --track bass --duration-s 3
//! ```
//!
//! 在真实硬件上，把 `Oscillator::output().sample` 映射到力矩/电流给定即可
//! （例如 `torque_ref = sample * MAX_TORQUE`）。这里为了能在主机上直接运行，
//! 只做仿真并打印采样结果。

mod music;

use clap::{Parser, ValueEnum};
use music::cannon_in_d;
use music::melody_player::MelodyPlayer;
use music::music_note::Note;
use music::oscillator::{OscInput, OscParam, Oscillator};
use music::standard_test_note;
use spinphony::core::dynamic_system::DynamicSystem;

#[derive(Debug, Clone, Copy, ValueEnum)]
enum Track {
	/// Canon in D 主旋律
	Melody,
	/// Canon in D 低音声部
	Bass,
	/// C 大调音阶测试
	Scale,
}

#[derive(Debug, Parser)]
#[command(about = "Motor singing demo (simulated oscillator output)")]
struct Args {
	/// 要播放的曲目
	#[arg(long, value_enum, default_value_t = Track::Melody)]
	track: Track,

	/// 仿真时长（秒）
	#[arg(long, default_value_t = 2.0)]
	duration_s: f32,

	/// 控制周期（毫秒）
	#[arg(long, default_value_t = 1.0)]
	period_ms: f32,
}

fn main() {
	let args = Args::parse();

	let track: &[Note] = match args.track {
		Track::Melody => &cannon_in_d::MELODY_TRACK,
		Track::Bass => &cannon_in_d::BASS_TRACK,
		Track::Scale => &standard_test_note::STANDARD_TEST_NOTE,
	};

	let mut player = MelodyPlayer::new(track);
	let mut oscillator = Oscillator::new(OscParam { init_freq: 440.0 });

	let dt = args.period_ms / 1000.0;
	let steps = (args.duration_s / dt).round().max(1.0) as usize;
	let print_div = 200usize;

	for step in 0..steps {
		player.update(dt);

		let freq = player.current_freq();
		oscillator.set_input(OscInput {
			freq: freq.max(1.0),
			gate: player.is_playing() && freq > 0.0,
		});
		oscillator.update(dt);

		if step % print_div == 0 {
			println!(
				"t = {:>4.2}s  target_freq = {:>7.2}Hz  sample = {:>7.3}",
				step as f32 * dt,
				freq,
				oscillator.output().sample,
			);
		}
	}
}
