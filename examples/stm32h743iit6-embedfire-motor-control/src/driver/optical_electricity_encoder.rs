use core::sync::atomic::{AtomicBool, AtomicI16, AtomicI32, Ordering};

use embassy_futures::select::{select, Either};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::mode::Async;
use embassy_stm32::timer::qei::Qei;
use embassy_stm32::timer::GeneralInstance4Channel;
use embassy_time::{Duration, Timer};
use static_cell::StaticCell;

/// Shared encoder state between async task and user-facing API.
///
/// All fields are atomic so they can be safely accessed across contexts.
pub struct EncoderState {
	/// Last raw hardware counter value (16-bit timer)
	last_raw: AtomicI16,

	/// Extended accumulated position (32-bit, may wrap over long runtime)
	accum_count: AtomicI32,

	/// Whether index (Z) has been seen at least once
	index_seen: AtomicBool,
}

/// Public read-only interface
pub struct EncoderSensor {
	state: &'static EncoderState,
	cpr: i32, // counts per revolution (after x4)
}

/// Async runner (owns hardware)
pub struct EncoderRunner<'a, T>
where
	T: GeneralInstance4Channel,
{
	qei: Qei<'a, T>,
	z: ExtiInput<'a, Async>,
	state: &'static EncoderState,

	/// Local cached values (avoid atomic in fast path)
	last_raw_i16: i16,
	accum_i32: i32,
}

static ENCODER_STATE: StaticCell<EncoderState> = StaticCell::new();

/// Create encoder instance
pub fn new_encoder<'a, T>(
	mut qei: Qei<'a, T>,
	z: ExtiInput<'a, Async>,
	cpr: i32,
) -> (EncoderSensor, EncoderRunner<'a, T>)
where
	T: GeneralInstance4Channel,
{
	let state = ENCODER_STATE.init(EncoderState {
		last_raw: AtomicI16::new(0),
		accum_count: AtomicI32::new(0),
		index_seen: AtomicBool::new(false),
	});

	let init = qei.count() as i16;

	state.last_raw.store(init, Ordering::Release);
	state
		.accum_count
		.store(init as i32, Ordering::Release);

	(
		EncoderSensor { state, cpr },
		EncoderRunner {
			qei,
			z,
			state,
			last_raw_i16: init,
			accum_i32: init as i32,
		},
	)
}

impl<'a, T> EncoderRunner<'a, T>
where
	T: GeneralInstance4Channel,
{
	/// Main async task
	///
	/// - Polls encoder at fixed interval
	/// - Handles overflow-safe delta computation
	/// - Handles index (Z) alignment immediately
	pub async fn run(&mut self) -> ! {
		loop {
			// 10kHz safer
			let tick = Timer::after(Duration::from_micros(50));
			let z_evt = self.z.wait_for_rising_edge();

			match select(tick, z_evt).await {
				Either::First(_) => {
					self.update_position();
				}

				Either::Second(_) => {
					// Z 索引自动清零已禁用：校准里的磁链辨识会让转子转动并经过 Z，
					// 此时把计数清零会随机改变编码器参考零点，使之前标定的
					// zero_position_angle 失效（实测 zero 每次运行偏移 0.2~0.3 rad）。
					// 电角度零位由 MotorCalibrator 的 EncoderZero 阶段标定，这里只做计数累积。
					self.update_position();
				}
			}
		}
	}

	/// Update encoder position using overflow-safe delta
	fn update_position(&mut self) {
		let now = self.qei.count() as i16;

		// Wrapping subtraction handles 16-bit overflow correctly
		let delta = now.wrapping_sub(self.last_raw_i16) as i32;

		self.last_raw_i16 = now;
		self.accum_i32 = self.accum_i32.wrapping_add(delta);

		// Publish to shared state (Release for proper ordering)
		self.state.last_raw.store(now, Ordering::Release);
		self.state
			.accum_count
			.store(self.accum_i32, Ordering::Release);
	}

	/// Align encoder using index (Z) pulse
	///
	/// This resets position to zero exactly at index.
	fn handle_z_align(&mut self) {
		// Only align once (can be extended to multi-turn mode)
		if self.state.index_seen.load(Ordering::Acquire) {
			return;
		}

		cortex_m::interrupt::free(|_| {
			self.qei.reset();

			self.last_raw_i16 = 0;
			self.accum_i32 = 0;

			self.state.last_raw.store(0, Ordering::Release);
			self.state.accum_count.store(0, Ordering::Release);
			self.state.index_seen.store(true, Ordering::Release);
		});
	}
}

impl EncoderSensor {
	/// Get angle within one mechanical revolution [0, 2π)
	pub fn mechanical_angle(&self) -> f32 {
		let accum = self.state.accum_count.load(Ordering::Acquire);
		let cpr = self.cpr as i32;

		let mut single = accum % cpr;
		if single < 0 {
			single += cpr;
		}

		(single as f32 / cpr as f32) * core::f32::consts::TAU
	}

	/// Get continuous angle (no wrap)
	pub fn continuous_angle(&self) -> f32 {
		let accum = self.state.accum_count.load(Ordering::Acquire);

		(accum as f32 / self.cpr as f32) * core::f32::consts::TAU
	}

	/// Raw 16-bit hardware counter
	pub fn raw_count(&self) -> i16 {
		self.state.last_raw.load(Ordering::Acquire)
	}

	/// Extended position (safe, no overflow in practice)
	pub fn accum_count(&self) -> i32 {
		self.state.accum_count.load(Ordering::Acquire)
	}

	/// Whether index alignment has occurred
	pub fn is_aligned(&self) -> bool {
		self.state.index_seen.load(Ordering::Acquire)
	}
}
