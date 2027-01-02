use crate::control::pid_controller::{PIDController, PIDControllerParam};
use crate::core::system::{ResetableSystem, System};
use crate::filter::low_pass_1_pole::{LowPass1Pole, LowPass1PoleParam};
use crate::math::angle::Angle;
use crate::math::coordinate_transform::CoordinateTransform;
use libm::sqrtf;

/// 反电动势幅值下限 /V：用它归一化角度误差，低速时 `|E| → 0` 不能除零 / 放大噪声
const MIN_BACK_EMF: f32 = 0.02;

/// PLL 角度观测器参数。
///
/// 角度误差先按反电动势幅值 `|E|` 归一化成 rad 再进 PI，所以 `pid_param` 的增益
/// **不随转速变化**（旧版直接拿 `e_d` 当误差，环路带宽 ∝ `|E|` ∝ 转速：低速慢 10 倍、
/// 高速快 10 倍）。归一化后 `ωn = sqrt(ki)`、`ζ = kp / (2·ωn)`，可以直接用
/// [`PhaseLockLoopAngleObserverParam::from_bandwidth`] 按带宽 / 阻尼给。
pub struct PhaseLockLoopAngleObserverParam {
	pub pid_param: PIDControllerParam,
	/// 电角速度输出低通滤波时间常数 /s
	pub lpf_tf: f32,
}

impl PhaseLockLoopAngleObserverParam {
	/// 按环路带宽 / 阻尼比推导 PI 参数。
	///
	/// - `bandwidth_hz`：锁定环路的自然频率 `ωn = 2π·f` /Hz；
	/// - `damping`：阻尼比 ζ（1.0 为临界阻尼）；
	/// - `lpf_tf`：电角速度输出低通时间常数 /s。
	///   输出 / 积分限幅取 ±2000 rad/s（远超本库电机的电角速度量程）。
	pub fn from_bandwidth(bandwidth_hz: f32, damping: f32, lpf_tf: f32) -> Self {
		let omega_n = 2.0 * core::f32::consts::PI * bandwidth_hz;
		Self {
			pid_param: PIDControllerParam {
				kp: 2.0 * damping * omega_n,
				ki: omega_n * omega_n,
				kd: 0.0,
				output_limit: Some(2000.0),
				integral_limit: Some(2000.0),
			},
			lpf_tf,
		}
	}
}

pub struct PhaseLockLoopAngleObserverState {
	electrical_angle: f32,
	electrical_velocity: f32,
}

pub struct PhaseLockLoopAngleObserverInput {
	pub e_alpha: f32,
	pub e_beta: f32,
}

pub struct PhaseLockLoopAngleObserverOutput {
	pub electrical_angle: f32,
	pub electrical_velocity: f32,
}

pub struct PhaseLockLoopAngleObserver {
	input: PhaseLockLoopAngleObserverInput,
	state: PhaseLockLoopAngleObserverState,

	low_pass1pole: LowPass1Pole,
	pid_controller: PIDController,
}

impl System for PhaseLockLoopAngleObserver {
	type Param = PhaseLockLoopAngleObserverParam;
	type State = PhaseLockLoopAngleObserverState;
	type Input = PhaseLockLoopAngleObserverInput;
	type Output = PhaseLockLoopAngleObserverOutput;

	fn new(param: Self::Param) -> Self {
		let kp = param.pid_param.kp;
		let ki = param.pid_param.ki;
		let kd = param.pid_param.kd;
		let output_limit = param.pid_param.output_limit;
		let integral_limit = param.pid_param.integral_limit;
		let lpf_tf = param.lpf_tf;

		Self {
			input: PhaseLockLoopAngleObserverInput {
				e_alpha: 0.0,
				e_beta: 0.0,
			},
			state: PhaseLockLoopAngleObserverState {
				electrical_angle: 0.0,
				electrical_velocity: 0.0,
			},
			low_pass1pole: LowPass1Pole::new(LowPass1PoleParam { tf: lpf_tf }),
			pid_controller: PIDController::new(PIDControllerParam {
				kp,
				ki,
				kd,
				output_limit,
				integral_limit,
			}),
		}
	}

	fn set_input(&mut self, input: Self::Input) {
		self.input = input;
	}

	fn update(&mut self, dt: f32) {
		let s = &mut self.state;
		let i = &self.input;
		// 把反电动势投影到当前估计角上：
		//   e_d = Eα cosθ̂ + Eβ sinθ̂ = |E|·sin(θ̂ − θe)
		// 小角度下 θ̂ − θe ≈ e_d / |E|，用 |E| 归一化后误差就是角度误差（rad）：
		//   θ_error = (θe − θ̂) ≈ −e_d / |E|
		// 这样 PLL 环路增益不随转速变化（旧版直接拿 e_d 当误差，带宽 ∝ |E| ∝ 转速）。
		// |E| 很小时（低速 / 静止）用下限避免除零、放大噪声。
		let (e_d_est, _) = CoordinateTransform::park(i.e_alpha, i.e_beta, s.electrical_angle);
		let magnitude = sqrtf(i.e_alpha * i.e_alpha + i.e_beta * i.e_beta).max(MIN_BACK_EMF);
		let theta_error = -e_d_est / magnitude;

		self.pid_controller.set_input(theta_error);
		self.pid_controller.update(dt);
		let electrical_velocity = self.pid_controller.output();

		self.low_pass1pole.set_input(electrical_velocity);
		self.low_pass1pole.update(dt);
		s.electrical_velocity = self.low_pass1pole.output();

		s.electrical_angle += dt * s.electrical_velocity;
		s.electrical_angle = Angle::wrap_to_pi(s.electrical_angle);
	}

	fn output(&self) -> Self::Output {
		PhaseLockLoopAngleObserverOutput {
			electrical_angle: self.state.electrical_angle,
			electrical_velocity: self.state.electrical_velocity,
		}
	}

}

impl ResetableSystem for PhaseLockLoopAngleObserver {
	fn reset(&mut self) {
		self.input = PhaseLockLoopAngleObserverInput {
			e_alpha: 0.0,
			e_beta: 0.0,
		};
		self.state.electrical_angle = 0.0;
		self.state.electrical_velocity = 0.0;
		self.low_pass1pole.reset();
		self.pid_controller.reset();
	}
}
