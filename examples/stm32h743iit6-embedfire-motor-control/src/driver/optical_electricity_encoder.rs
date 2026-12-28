use core::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use embassy_futures::select::{select, Either};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::mode::Async;
use embassy_stm32::timer::qei::Qei;
use embassy_stm32::timer::GeneralInstance4Channel;
use embassy_time::{Duration, Timer};
use static_cell::StaticCell;

pub struct EncoderState {
	last_raw: AtomicI32,      // 16 位原始值 (0~65535)
	accum_count: AtomicI32,   // 32 位扩展累计
	index_seen: AtomicBool,
}

pub struct EncoderSensor {
	state: &'static EncoderState,
	cpr: i32,
}

pub struct EncoderRunner<'a, T>
where
	T: GeneralInstance4Channel,
{
	qei: Qei<'a, T>,
	z: ExtiInput<'a, Async>,
	state: &'static EncoderState,
	last_raw_i16: i16,        // 本地缓存，避免频繁原子操作
	accum_i32: i32,           // 本地 32 位累计
	z_pending: bool,
}

static ENCODER_STATE: StaticCell<EncoderState> = StaticCell::new();

pub fn new_encoder<'a, T>(
	mut qei: Qei<'a, T>,
	z: ExtiInput<'a, Async>,
	cpr: i32,
) -> (EncoderSensor, EncoderRunner<'a, T>)
where
	T: GeneralInstance4Channel,
{
	let state = ENCODER_STATE.init(EncoderState {
		last_raw: AtomicI32::new(0),
		accum_count: AtomicI32::new(0),
		index_seen: AtomicBool::new(false),
	});

	let init = qei.count() as i16;
	state.last_raw.store(init as i32, Ordering::Relaxed);

	(
		EncoderSensor { state, cpr },
		EncoderRunner {
			qei,
			z,
			state,
			last_raw_i16: init,
			accum_i32: 0,
			z_pending: false,
		},
	)
}

impl<'a, T> EncoderRunner<'a, T>
where
	T: GeneralInstance4Channel,
{
	pub async fn run(&mut self) -> ! {
		loop {
			let tick = Timer::after(Duration::from_micros(100));
			let z_evt = self.z.wait_for_rising_edge();

			match select(tick, z_evt).await {
				Either::First(_) => {
					if self.z_pending {
						self.handle_z_align().await;
						self.z_pending = false;
					}

					let now_u16 = self.qei.count();
					let now_i16 = now_u16 as i16;

					// NOTICE : when QEI timer is i16, it is easily to overflow, then the encoder may work not well
					// 关键：i16 自然回绕，65535 -> 0 时差分为 +1
					let delta_i16 = now_i16.wrapping_sub(self.last_raw_i16);
					let delta = delta_i16 as i32;

					self.last_raw_i16 = now_i16;
					self.accum_i32 = self.accum_i32.wrapping_add(delta);

					// 原子更新
					self.state.last_raw.store(now_i16 as i32, Ordering::Relaxed);
					self.state.accum_count.store(self.accum_i32, Ordering::Relaxed);
				}

				Either::Second(_) => {
					self.z_pending = true;
				}
			}
		}
	}

	async fn handle_z_align(&mut self) {
		if self.state.index_seen.load(Ordering::Relaxed) {
			return;
		}

		cortex_m::interrupt::free(|_| {
			self.qei.reset();
			self.last_raw_i16 = 0;
			self.accum_i32 = 0;
			self.state.last_raw.store(0, Ordering::Relaxed);
			self.state.accum_count.store(0, Ordering::Relaxed);
			self.state.index_seen.store(true, Ordering::Relaxed);
		});
	}
}

impl EncoderSensor {
	pub fn mechanical_angle(&self) -> f32 {
		let accum = self.state.accum_count.load(Ordering::Relaxed) as i32;
		let cpr = self.cpr;

		// 取模到单圈
		let mut single_turn = accum % cpr;
		if single_turn < 0 {
			single_turn += cpr;
		}

		single_turn as f32 / cpr as f32 * core::f32::consts::TAU
	}

	pub fn get_continuous_angle(&self) -> f32 {
		self.state.accum_count.load(Ordering::Relaxed) as f32
			/ self.cpr as f32
			* core::f32::consts::TAU
	}

	pub fn raw_count(&self) -> i16 {
		self.state.last_raw.load(Ordering::Relaxed) as i16
	}

	pub fn accum_count(&self) -> i32 {
		self.state.accum_count.load(Ordering::Relaxed)
	}

	pub fn is_aligned(&self) -> bool {
		self.state.index_seen.load(Ordering::Relaxed)
	}
}
