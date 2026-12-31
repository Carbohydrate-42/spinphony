use crate::core::system::{ResetableSystem, System};
use crate::domain::motor::MotorParam;
use crate::filter::low_pass_1_pole::{LowPass1Pole, LowPass1PoleParam};

pub struct SlidingModeBackEmfParam {
	/// one shunt Inductance /H
	pub l_s: f32,
	/// one shunt resistance /Ohm
	pub r_s: f32,
	/// SMO 切换增益 /V，必须大于最大反电动势 `ω_e,max · ψ_f`，
	/// 否则滑模不可达（高速时电流误差发散、观测器速度输出剧烈抖动）。
	pub smo_h: f32,
	/// SMO 电流误差边界层宽度 /A（`|i_err| < smo_limit` 时线性区，等效增益 `smo_h / smo_limit`）
	pub smo_limit: f32,
	/// 反电动势估计后的低通滤波时间常数 /s
	pub lpf_tf: f32,
}

impl SlidingModeBackEmfParam {
	/// SMO 电流误差反馈增益 `smo_h / smo_limit` /(V/A)。
	///
	/// 电流误差回路带宽 ≈ `smo_h / (smo_limit · l_s)`，
	/// 取 5 V/A 时时间常数约 `l_s / 5`（0.66 mH 时为 132 µs，与实测示例一致）。
	pub const SMO_ERROR_GAIN: f32 = 5.0;

	/// 由电机参数推导一组全速域可用的 SMO 参数。
	///
	/// - `smo_h = 1.5 · ω_e,max · ψ_f`：留 1.5 倍余量保证滑模可达条件 `smo_h > |e|`；
	/// - `smo_limit = smo_h / SMO_ERROR_GAIN`：与 `smo_h` 同比缩放，
	///   否则单方面增大 `smo_h` 会让电流误差回路的时间常数小于控制周期而失稳；
	/// - `lpf_tf` 由调用方给定（`AngleObserver` 会按它补偿反电动势滤波的角度滞后）。
	pub fn for_motor(motor: &MotorParam, lpf_tf: f32) -> Self {
		let max_electrical_velocity =
			motor.max_velocity * motor.pole_pairs as f32;
		let back_emf_max = (max_electrical_velocity * motor.flux_linkage).abs();
		let smo_h = (1.5 * back_emf_max).max(0.1);
		Self {
			l_s: motor.ls,
			r_s: motor.rs,
			smo_h,
			smo_limit: smo_h / Self::SMO_ERROR_GAIN,
			lpf_tf,
		}
	}
}

pub struct SlidingModeBackEmfInput {
	pub i_alpha: f32,
	pub i_beta: f32,
	pub u_alpha: f32,
	pub u_beta: f32,
}

pub struct SlidingModeBackEmfState {
	e_alpha: f32,
	e_beta: f32,

	e_alpha_filtered: f32,
	e_beta_filtered: f32,

	i_alpha_est: f32,
	i_beta_est: f32,
}

pub struct SlidingModeBackEmfObserver {
	param: SlidingModeBackEmfParam,
	input: SlidingModeBackEmfInput,
	state: SlidingModeBackEmfState,

	low_pass1pole_alpha: LowPass1Pole,
	low_pass1pole_beta: LowPass1Pole,
}

impl SlidingModeBackEmfObserver {
	#[inline]
	fn sat(err: f32, limit: f32) -> f32 {
		if err > limit {
			1.0
		} else if err < -limit {
			-1.0
		} else {
			err / limit
		}
	}

	#[allow(clippy::too_many_arguments)]
	fn update_axis(
		param: &SlidingModeBackEmfParam,
		dt: f32,
		i_meas: f32,
		u_meas: f32,
		i_est: &mut f32,
		e: &mut f32,
		lpf: &mut LowPass1Pole,
		e_filtered: &mut f32,
	) {
		// current estimate model : E_a = V_a - I_a * R_s - L_s * d(I_a)/dt
		*i_est += dt * (-param.r_s / param.l_s * *i_est + (u_meas - *e) / param.l_s);

		// current error
		let i_err = *i_est - i_meas;

		// SMO
		*e = param.smo_h * Self::sat(i_err, param.smo_limit);

		// low pass filter [output directly]
		lpf.set_input(*e);
		lpf.update(dt);
		*e_filtered = lpf.output();
	}
}

impl System for SlidingModeBackEmfObserver {
	type Param = SlidingModeBackEmfParam;
	type State = SlidingModeBackEmfState;
	type Input = SlidingModeBackEmfInput;
	type Output = (f32, f32);

	fn new(param: Self::Param) -> Self {
		let lpf_tf = param.lpf_tf;
		Self {
			param,
			input: SlidingModeBackEmfInput {
				i_alpha: 0.0,
				i_beta: 0.0,
				u_alpha: 0.0,
				u_beta: 0.0,
			},
			state: SlidingModeBackEmfState {
				e_alpha: 0.0,
				e_beta: 0.0,
				e_alpha_filtered: 0.0,
				e_beta_filtered: 0.0,
				i_alpha_est: 0.0,
				i_beta_est: 0.0,
			},
			low_pass1pole_alpha: LowPass1Pole::new(LowPass1PoleParam { tf: lpf_tf }),
			low_pass1pole_beta: LowPass1Pole::new(LowPass1PoleParam { tf: lpf_tf }),
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}


	fn update(&mut self, dt: f32) {
		let Self {
			param,
			input,
			state,
			low_pass1pole_alpha,
			low_pass1pole_beta,
		} = self;

		Self::update_axis(
			param,
			dt,
			input.i_alpha,
			input.u_alpha,
			&mut state.i_alpha_est,
			&mut state.e_alpha,
			low_pass1pole_alpha,
			&mut state.e_alpha_filtered,
		);
		Self::update_axis(
			param,
			dt,
			input.i_beta,
			input.u_beta,
			&mut state.i_beta_est,
			&mut state.e_beta,
			low_pass1pole_beta,
			&mut state.e_beta_filtered,
		);
	}

	fn output(&self) -> Self::Output {
		(self.state.e_alpha_filtered, self.state.e_beta_filtered)
	}

}

impl ResetableSystem for SlidingModeBackEmfObserver {
	fn reset(&mut self) {
		self.input = SlidingModeBackEmfInput {
			i_alpha: 0.0,
			i_beta: 0.0,
			u_alpha: 0.0,
			u_beta: 0.0,
		};
		self.state = SlidingModeBackEmfState {
			e_alpha: 0.0,
			e_beta: 0.0,
			e_alpha_filtered: 0.0,
			e_beta_filtered: 0.0,
			i_alpha_est: 0.0,
			i_beta_est: 0.0,
		};
		self.low_pass1pole_alpha.reset();
		self.low_pass1pole_beta.reset();
	}
}
