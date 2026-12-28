use core::cell::Cell;

use embassy_futures::select::select3;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::mode::Async;
use embassy_time::Instant;
use static_cell::StaticCell;


// =============================
// 内部共享状态
// =============================
pub struct HallState {
	last_pos: Cell<u8>,
	direction: Cell<i8>,
	last_edge_time: Cell<Instant>,
	period: Cell<u32>, // us
}

// =============================
// 对外接口（上层用）
// =============================
/// todo : optimize this code
/// NOTICE : the angle which hall measured is electrical angle
pub struct HallSensor {
	state: &'static HallState,
}

// =============================
// 后台执行器（task 用）
// =============================
pub struct HallRunner<'a> {
	u: ExtiInput<'a, Async>,
	v: ExtiInput<'a, Async>,
	w: ExtiInput<'a, Async>,
	state: &'static HallState,
}

// =============================
// 静态状态存储
// =============================
static HALL_STATE: StaticCell<HallState> = StaticCell::new();

// =============================
// 构造（类似 embassy-net）
// =============================
pub fn new_hall<'a>(
	u: ExtiInput<'a, Async>,
	v: ExtiInput<'a, Async>,
	w: ExtiInput<'a, Async>,
) -> (HallSensor, HallRunner<'a>) {
	let state = HALL_STATE.init(HallState {
		last_pos: Cell::new(0),
		direction: Cell::new(0),
		last_edge_time: Cell::new(Instant::now()),
		period: Cell::new(0),
	});

	// 初始化当前位置（关键）
	let ub = u.is_high() as u8;
	let vb = v.is_high() as u8;
	let wb = w.is_high() as u8;

	let bits = (ub << 2) | (vb << 1) | wb;
	let pos = decode(bits);

	state.last_pos.set(pos);

	(
		HallSensor { state },
		HallRunner { u, v, w, state },
	)
}

// =============================
// Runner：后台更新状态
// =============================
impl<'a> HallRunner<'a> {
	pub async fn run(&mut self) -> ! {
		loop {
			// todo : try to use input-capture XOR mode to get a better hall sensor decode
			select3(
				self.u.wait_for_any_edge(),
				self.v.wait_for_any_edge(),
				self.w.wait_for_any_edge(),
			)
				.await;

			let now = Instant::now();

			let u = self.u.is_high() as u8;
			let v = self.v.is_high() as u8;
			let w = self.w.is_high() as u8;

			let bits = (u << 2) | (v << 1) | w;
			let pos = decode(bits);

			let last = self.state.last_pos.get();

			// 过滤非法 & 重复
			if pos == 0 || pos == last {
				continue;
			}

			let dt = now
				.duration_since(self.state.last_edge_time.get())
				.as_micros() as u32;

			let dir = calc_dir(last, pos);

			self.state.last_pos.set(pos);
			self.state.direction.set(dir);
			self.state.period.set(dt);
			self.state.last_edge_time.set(now);
		}
	}
}


// =============================
// Sensor：对外接口
// =============================
impl HallSensor {
	/// 电角度（弧度，0 ~ 2π，带插值）
	pub fn get_electrical_angle(&self) -> f32 {
		let pos = self.state.last_pos.get();
		let dir = self.state.direction.get();
		let period = self.state.period.get();

		let base = pos_to_angle_rad(pos);

		if period == 0 || dir == 0 {
			return base;
		}

		// 低速保护
		if period > 50_000 {
			return base;
		}

		let now = Instant::now();
		let dt = now
			.duration_since(self.state.last_edge_time.get())
			.as_micros() as u32;

		// 超时：认为停止
		if dt > period * 3 {
			return base;
		}

		let mut phase = dt as f32 / period as f32;

		if phase > 1.2 {
			phase = 1.2;
		}

		// 每个 Hall step = 60° = π/3
		let delta = (core::f32::consts::PI / 3.0) * phase * dir as f32;

		let mut angle = base + delta;

		// wrap 到 0~2π
		let two_pi = 2.0 * core::f32::consts::PI;

		if angle < 0.0 {
			angle += two_pi;
		}
		if angle >= two_pi {
			angle -= two_pi;
		}

		angle
	}

	/// 电角速度（rad/s）
	pub fn get_electrical_velocity(&self) -> f32 {
		let period = self.state.period.get();

		if period == 0 {
			return 0.0;
		}

		let now = Instant::now();
		let dt = now
			.duration_since(self.state.last_edge_time.get())
			.as_micros() as u32;

		if dt > period * 3 {
			return 0.0;
		}

		// 60° = π/3
		let rad_per_us = (core::f32::consts::PI / 3.0) / period as f32;

		rad_per_us * 1_000_000.0
	}

	/// 是否在运动
	pub fn is_moving(&self) -> bool {
		let period = self.state.period.get();

		if period == 0 {
			return false;
		}

		let now = Instant::now();
		let dt = now
			.duration_since(self.state.last_edge_time.get())
			.as_micros() as u32;

		dt < period * 3
	}

	/// 原始位置（调试用）
	pub fn position(&self) -> u8 {
		self.state.last_pos.get()
	}
}

// =============================
// 工具函数
// =============================
fn decode(state: u8) -> u8 {
	match state {
		0b001 => 1,
		0b011 => 2,
		0b010 => 3,
		0b110 => 4,
		0b100 => 5,
		0b101 => 6,
		_ => 0,
	}
}

fn calc_dir(last: u8, current: u8) -> i8 {
	match (last, current) {
		(1, 2) | (2, 3) | (3, 4) | (4, 5) | (5, 6) | (6, 1) => 1,
		(2, 1) | (3, 2) | (4, 3) | (5, 4) | (6, 5) | (1, 6) => -1,
		_ => 0,
	}
}

fn pos_to_angle_rad(pos: u8) -> f32 {
	match pos {
		1 => 0.0,
		2 => core::f32::consts::PI / 3.0,
		3 => 2.0 * core::f32::consts::PI / 3.0,
		4 => core::f32::consts::PI,
		5 => 4.0 * core::f32::consts::PI / 3.0,
		6 => 5.0 * core::f32::consts::PI / 3.0,
		_ => 0.0,
	}
}
