//! 电机生命周期状态机。

use core::fmt;

use super::protection::MotorFault;

/// 电机生命周期状态。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorLifecycle {
	/// 停机，输出零电压矢量
	Idle,
	/// 对齐：输出固定 d 轴电压，用于传感器零位标定
	Align,
	/// 正常运行，执行当前控制模式
	Run,
	/// 故障：输出零电压矢量，并携带故障原因；需要 `clear_fault()` 后才能重新启动
	Fault(MotorFault),
}

/// 状态转换失败的原因（API 调用不合法，不是硬件故障本身）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorTransitionError {
	/// 当前生命周期状态不允许该操作
	InvalidState,
	/// 电机处于故障状态，需要先 `clear_fault()`
	FaultActive(MotorFault),
}

impl fmt::Display for MotorTransitionError {
	fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
		match self {
			Self::InvalidState => f.write_str("invalid motor lifecycle state for this transition"),
			Self::FaultActive(fault) => write!(f, "motor fault active: {fault}"),
		}
	}
}

/// 电机生命周期控制接口。
///
/// 实现者只需维护当前状态并实现 `lifecycle` / `set_lifecycle`，
/// 状态转换合法性、故障查询和运行状态判断由默认实现统一处理。
pub trait MotorLifecycleControl {
	fn lifecycle(&self) -> MotorLifecycle;

	/// 写入生命周期状态。实现方可以在这里同步保护器复位、安全电压输出等副作用。
	fn set_lifecycle(&mut self, lifecycle: MotorLifecycle);

	/// 进入对齐状态：仅允许从 `Idle` 进入。
	fn align(&mut self) -> Result<(), MotorTransitionError> {
		match self.lifecycle() {
			MotorLifecycle::Idle => {
				self.set_lifecycle(MotorLifecycle::Align);
				Ok(())
			}
			MotorLifecycle::Fault(fault) => Err(MotorTransitionError::FaultActive(fault)),
			_ => Err(MotorTransitionError::InvalidState),
		}
	}

	/// 进入运行状态：允许从 `Idle` / `Align` 启动；`Fault` 需要先 `clear_fault()`。
	fn start(&mut self) -> Result<(), MotorTransitionError> {
		match self.lifecycle() {
			MotorLifecycle::Idle | MotorLifecycle::Align => {
				self.set_lifecycle(MotorLifecycle::Run);
				Ok(())
			}
			MotorLifecycle::Run => Ok(()),
			MotorLifecycle::Fault(fault) => Err(MotorTransitionError::FaultActive(fault)),
		}
	}

	/// 停止并回到 `Idle`。`Fault` 状态不会被 `stop` 清除，只保持安全输出。
	fn stop(&mut self) {
		if !matches!(self.lifecycle(), MotorLifecycle::Fault(_)) {
			self.set_lifecycle(MotorLifecycle::Idle);
		}
		self.on_safe_output();
	}

	/// 上报故障并进入 `Fault` 状态。
	fn report_fault(&mut self, fault: MotorFault) {
		self.set_lifecycle(MotorLifecycle::Fault(fault));
	}

	/// 清除故障并回到 `Idle`。
	fn clear_fault(&mut self) -> Result<(), MotorTransitionError> {
		match self.lifecycle() {
			MotorLifecycle::Fault(_) => {
				self.set_lifecycle(MotorLifecycle::Idle);
				Ok(())
			}
			_ => Err(MotorTransitionError::InvalidState),
		}
	}

	fn is_running(&self) -> bool {
		matches!(self.lifecycle(), MotorLifecycle::Run)
	}

	fn is_stopped(&self) -> bool {
		matches!(
			self.lifecycle(),
			MotorLifecycle::Idle | MotorLifecycle::Fault(_)
		)
	}

	/// 当前故障原因；正常状态下为 `None`。
	fn fault(&self) -> Option<MotorFault> {
		match self.lifecycle() {
			MotorLifecycle::Fault(fault) => Some(fault),
			_ => None,
		}
	}

	/// 停机时强制安全输出的钩子；默认无操作。
	fn on_safe_output(&mut self) {}
}
