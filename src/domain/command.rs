//! 控制目标命令。

/// 控制目标命令，与传感器反馈分离。
#[derive(Debug, Clone, Copy, Default)]
pub struct Command {
	pub position_ref: f32,
	pub velocity_ref: f32,
	/// d 轴电流参考 /A（通常为 0，弱磁时为负值）
	pub current_d_ref: f32,
	/// q 轴电流参考 /A（转矩电流）
	pub current_q_ref: f32,
	/// 开环速度等模式使用的电压参考（当前 `OpenLoopVelocity` 将其作为电压参考）
	pub torque_ref: f32,
}

impl Command {
	pub fn for_position(position_ref: f32) -> Self {
		Self {
			position_ref,
			..Self::default()
		}
	}

	pub fn for_velocity(velocity_ref: f32) -> Self {
		Self {
			velocity_ref,
			..Self::default()
		}
	}

	/// 仅给定 q 轴电流参考（d 轴电流参考为 0）。
	pub fn for_current(current_q_ref: f32) -> Self {
		Self {
			current_q_ref,
			..Self::default()
		}
	}

	/// 同时给定 d 轴和 q 轴电流参考。
	pub fn for_current_dq(current_d_ref: f32, current_q_ref: f32) -> Self {
		Self {
			current_d_ref,
			current_q_ref,
			..Self::default()
		}
	}

	pub fn for_open_loop_velocity(torque_ref: f32, velocity_ref: f32) -> Self {
		Self {
			torque_ref,
			velocity_ref,
			..Self::default()
		}
	}
}
