//! 电机标定与参数辨识辅助模块。
//!
//! 各组件相互独立，可单独使用，也可由 `MotorCalibrator` 按顺序串起来：
//!
//! - `CurrentOffsetCalibrator`：三相电流零偏；
//! - `PhaseOrderDetector`：相序；
//! - `EncoderZeroCalibrator`：编码器零位；
//! - `RsEstimator`：稳态 d 轴 $u_d = R_s i_d$，`(id, ud)` 过原点最小二乘；
//! - `LsEstimator`：$u_d = R_s i_d + L_s \frac{di_d}{dt}$ 的积分形式，给定 `Rs`；
//! - `FluxLinkageEstimator`：稳态 q 轴 $u_q = R_s i_q + \omega_e \psi_f$，给定
//!   `Rs` 与极对数。

mod least_squares_slope;

pub mod current_offset;
pub mod encoder_zero;
pub mod flux_linkage_estimator;
pub mod ls_estimator;
pub mod phase_order;
pub mod rs_estimator;

pub use current_offset::CurrentOffsetCalibrator;
pub use encoder_zero::EncoderZeroCalibrator;
pub use flux_linkage_estimator::FluxLinkageEstimator;
pub use ls_estimator::LsEstimator;
pub use phase_order::{PhaseOrder, PhaseOrderDetector};
pub use rs_estimator::RsEstimator;
