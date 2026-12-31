use libm::atanf;

use crate::core::system::{ResetableSystem, System};
use crate::math::angle::Angle;
use crate::observer::phase_lock_loop_angle_observer::{PhaseLockLoopAngleObserver, PhaseLockLoopAngleObserverInput, PhaseLockLoopAngleObserverOutput, PhaseLockLoopAngleObserverParam};
use crate::observer::sliding_mode_back_emf_observer::{SlidingModeBackEmfInput, SlidingModeBackEmfObserver, SlidingModeBackEmfParam};

pub struct AngleObserverParam {
	pub sliding_mode_back_emf_param: SlidingModeBackEmfParam,
	pub phase_lock_loop_angle_observer_param: PhaseLockLoopAngleObserverParam,
}

pub struct AngleObserver {
	input: SlidingModeBackEmfInput,

	sliding_mode_back_emf_observer: SlidingModeBackEmfObserver,
	phase_lock_loop_angle_observer: PhaseLockLoopAngleObserver,

	/// SMO 反电动势低通滤波时间常数 /s，用于角度滞后补偿
	lpf_tf: f32,
}

impl System for AngleObserver {
	type Param = AngleObserverParam;
	type State = ();
	type Input = SlidingModeBackEmfInput;
	type Output = PhaseLockLoopAngleObserverOutput;

	fn new(param: Self::Param) -> Self {
		Self {
			input: SlidingModeBackEmfInput {
				i_alpha: 0.0,
				i_beta: 0.0,
				u_alpha: 0.0,
				u_beta: 0.0,
			},
			lpf_tf: param.sliding_mode_back_emf_param.lpf_tf,
			sliding_mode_back_emf_observer: SlidingModeBackEmfObserver::new(
				param.sliding_mode_back_emf_param
			),
			phase_lock_loop_angle_observer: PhaseLockLoopAngleObserver::new(
				param.phase_lock_loop_angle_observer_param
			),
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		// SMO
		self.sliding_mode_back_emf_observer.set_input(SlidingModeBackEmfInput {
			i_alpha: self.input.i_alpha,
			i_beta: self.input.i_beta,
			u_alpha: self.input.u_alpha,
			u_beta: self.input.u_beta,
		});
		self.sliding_mode_back_emf_observer.update(dt);
		let (
			e_alpha,
			e_beta
		) = self.sliding_mode_back_emf_observer.output();

		// PLL
		self.phase_lock_loop_angle_observer.set_input(PhaseLockLoopAngleObserverInput {
			e_alpha,
			e_beta,
		});
		self.phase_lock_loop_angle_observer.update(dt);
	}

	fn output(&self) -> Self::Output {
		// get PLL output
		let output = self.phase_lock_loop_angle_observer.output();

		// SMO 的反电动势低通滤波会带来 `atan(ω_e · tf)` 的相位滞后，PLL 锁定在
		// 滤波后的反电动势上，所以角度输出要加上同等的超前补偿；
		// 速度不受一阶低通稳态相位影响，无需补偿。
		let phase_lead = atanf(output.electrical_velocity * self.lpf_tf);

		PhaseLockLoopAngleObserverOutput {
			electrical_angle: Angle::wrap_to_pi(output.electrical_angle + phase_lead),
			electrical_velocity: output.electrical_velocity,
		}
	}

}

impl ResetableSystem for AngleObserver {
	fn reset(&mut self) {
		self.input = SlidingModeBackEmfInput {
			i_alpha: 0.0,
			i_beta: 0.0,
			u_alpha: 0.0,
			u_beta: 0.0,
		};
		self.sliding_mode_back_emf_observer.reset();
		self.phase_lock_loop_angle_observer.reset();
	}
}
