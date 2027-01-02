//! 电机自动标定流程。
//!
//! [`MotorCalibrator`] 将各标定 / 辨识步骤串成固定顺序的状态机，
//! 对外提供与 [`crate::motor_runner::MotorRunner`] 类似的
//! `set_input` / `update` / `output` / `result` 使用方式：
//!
//! 1. `CurrentOffset`：输出零电压矢量，采样三相电流零偏；
//! 2. `PhaseOrder`：施加静止 β 轴电压矢量，检测相序；
//! 3. `EncoderZero`：施加 d 轴对齐电压，采样编码器机械角得到机械零位；
//! 4. `Rs`：保持 d 轴对齐电压，用稳态 `ud / id` 估计定子电阻；
//! 5. `Ls`：先撤去电压让电流衰减，再重新施加 d 轴电压，由 `di/dt` 估计定子电感；
//! 6. `FluxLinkage`：开环 V/F 旋转，稳态 `uq = Rs·iq + ωe·ψf` 估计永磁体磁链；
//! 7. `Done`：输出安全零电压矢量，结果通过 [`MotorCalibrator::result`] 读取。

use crate::calibration::{
    CurrentOffsetCalibrator, EncoderZeroCalibrator, FluxLinkageEstimator, LsEstimator, PhaseOrder,
    PhaseOrderDetector, RsEstimator,
};
use crate::control::open_loop_velocity::{
    OpenLoopVelocity, OpenLoopVelocityInput, OpenLoopVelocityParam,
};
use crate::control::interpolation_1d::{InterpolationShape, Interpolation1DParam};
use crate::control::voltage_frequency_launcher::{
    VoltageFrequencyLauncher, VoltageFrequencyLauncherParam,
};
use crate::core::system::{ResetableSystem, System};
use crate::domain::MotorParam;
use crate::math::angle::Angle;
use crate::math::coordinate_transform::CoordinateTransform;
use crate::math::voltage_modulator::VoltageModulator;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorCalibrationStage {
    CurrentOffset,
    PhaseOrder,
    EncoderZero,
    Rs,
    Ls,
    FluxLinkage,
    Done,
}

#[derive(Debug, Clone, Copy)]
pub struct MotorCalibratorParam {
    pub motor: MotorParam,

    /// 各阶段采样点数
    pub current_offset_samples: u32,
    pub phase_order_samples: u32,
    pub encoder_zero_samples: u32,
    pub rs_samples: u32,
    pub ls_samples: u32,
    pub flux_linkage_samples: u32,

    /// 对齐 / d 轴注入电压 /V
    pub align_voltage: f32,
    /// 相序检测注入的 β 轴电压 /V
    pub phase_order_voltage: f32,
    /// 相序与对齐阶段的等待稳定时间 /s
    pub settle_time: f32,
    /// Ls 辨识前撤压衰减时间 /s
    pub ls_decay_time: f32,

    /// 磁链辨识的开环目标机械角速度 /(rad/s)
    pub flux_velocity: f32,
    /// 磁链辨识 V/F 提速时间 /s
    pub flux_ramp_time: f32,
    /// 磁链辨识 V/F 比例 /(V/(rad/s))
    pub flux_v_f_ratio: f32,
    /// 提速完成后等待稳态的时间 /s
    pub flux_settle_time: f32,

    /// 逆变器死区 / 管压降造成的每相电压误差幅值 /V（`V_bus·t_d/T_pwm`），
    /// `0` 表示忽略。辨识 Rs / Ls / 磁链时扣掉它，否则 d 轴注入的直流电流下
    /// 这个恒定误差会被当成电阻压降（`Rs` 被高估 `(4/3)·v_dt / i_d`）。
    pub dead_time_voltage: f32,
}

impl Default for MotorCalibratorParam {
    fn default() -> Self {
        Self {
            motor: MotorParam {
                pole_pairs: 1,
                rs: 0.0,
                ls: 0.0,
                flux_linkage: 0.0,
                rated_current: 0.0,
                max_current: 0.0,
                max_velocity: 0.0,
                max_temperature: 0.0,
                nominal_bus_voltage: 24.0,
                min_bus_voltage: 0.0,
                max_bus_voltage: 0.0,
            },
            current_offset_samples: 100,
            phase_order_samples: 200,
            encoder_zero_samples: 100,
            rs_samples: 200,
            // 积分形式的 Ls 只需短窗口（2 ms）：窗口越长，∫i dt / i(T) 越大，对 Rs
            // 误差越敏感（20 ms 级窗口会把 Rs 的 0.05 Ω 误差放大成 0.2 mH）。
            ls_samples: 20,
            flux_linkage_samples: 200,
            align_voltage: 1.0,
            phase_order_voltage: 1.0,
            settle_time: 0.1,
            ls_decay_time: 0.02,
            flux_velocity: 20.0,
            flux_ramp_time: 0.5,
            flux_v_f_ratio: 0.05,
            flux_settle_time: 0.2,
            dead_time_voltage: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct MotorCalibratorInput {
    /// 编码器机械角 /rad
    pub position_meas: f32,
    /// 编码器机械角速度 /(rad/s)，用于磁链辨识
    pub velocity_meas: f32,
    /// 三相电流 /A（未扣零偏）
    pub phase_current_a: f32,
    pub phase_current_b: f32,
    pub phase_current_c: f32,
    /// 母线电压 /V；有限且 `> 0` 时更新调制器 `vbus`
    pub bus_voltage_meas: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorCalibrationResult {
    pub current_offset: (f32, f32, f32),
    pub phase_order: Option<PhaseOrder>,
    pub zero_position_angle: f32,
    pub rs: f32,
    pub ls: f32,
    pub flux_linkage: f32,
}

impl MotorCalibrationResult {
    /// 将辨识出的 Rs / Ls / 磁链写回 `MotorParam`。
    pub fn apply_to_motor(&self, motor: &mut MotorParam) {
        motor.rs = self.rs;
        motor.ls = self.ls;
        motor.flux_linkage = self.flux_linkage;
    }
}

pub struct MotorCalibrator {
    param: MotorCalibratorParam,
    input: MotorCalibratorInput,
    stage: MotorCalibrationStage,
    elapsed: f32,

    modulator: VoltageModulator,
    open_loop_velocity: OpenLoopVelocity,
    voltage_frequency_launcher: VoltageFrequencyLauncher,

    current_offset: CurrentOffsetCalibrator,
    phase_order_detector: PhaseOrderDetector,
    encoder_zero: EncoderZeroCalibrator,
    rs_estimator: Option<RsEstimator>,
    ls_estimator: Option<LsEstimator>,
    flux_estimator: Option<FluxLinkageEstimator>,

    current_offset_result: (f32, f32, f32),
    phase_order_result: Option<PhaseOrder>,
    zero_position_angle: f32,
    rs: f32,
    ls: f32,
    flux_linkage: f32,

    output: (f32, f32, f32),
    result: Option<MotorCalibrationResult>,
}

impl MotorCalibrator {
    pub fn stage(&self) -> MotorCalibrationStage {
        self.stage
    }

    pub fn is_done(&self) -> bool {
        self.result.is_some()
    }

    pub fn result(&self) -> Option<MotorCalibrationResult> {
        self.result
    }

    fn update_bus_voltage(&mut self) {
        let measured = self.input.bus_voltage_meas;
        if measured.is_finite() && measured > 0.0 {
            self.modulator.set_vbus(measured);
        }
    }

    fn corrected_phase_currents(&self) -> (f32, f32, f32) {
        let input = self.input;
        self.current_offset.apply(
            input.phase_current_a,
            input.phase_current_b,
            input.phase_current_c,
        )
    }

    fn safe_output(&self) -> (f32, f32, f32) {
        self.modulator.apply_vbus_bias(0.0, 0.0, 0.0)
    }

    /// 把指令 αβ 电压换算成实际加在绕组上的 αβ 电压：
    /// 扣掉每相 `v_dt·sign(i)` 的死区 / 管压降误差（经 Clarke 到 αβ）。
    fn actual_alpha_beta_voltage(&self, u_alpha: f32, u_beta: f32) -> (f32, f32) {
        let v_dt = self.param.dead_time_voltage;
        if !(v_dt > 0.0) {
            return (u_alpha, u_beta);
        }
        let (ia, ib, ic) = self.corrected_phase_currents();
        let (ua_cmd, ub_cmd, uc_cmd) = CoordinateTransform::inverse_clarke(u_alpha, u_beta);
        let (ua, ub, uc) =
            VoltageModulator::apply_dead_time_compensate(ua_cmd, ub_cmd, uc_cmd, ia, ib, ic, v_dt);
        CoordinateTransform::clarke(ua, ub, uc)
    }

    fn measured_dq(&self, theta: f32) -> (f32, f32) {
        let (ia, ib, ic) = self.corrected_phase_currents();
        CoordinateTransform::measure_dq(ia, ib, ic, theta)
    }

    fn enter_stage(&mut self, stage: MotorCalibrationStage) {
        self.stage = stage;
        self.elapsed = 0.0;

        match stage {
            MotorCalibrationStage::CurrentOffset => {
                self.current_offset.reset();
            }
            MotorCalibrationStage::PhaseOrder => {
                self.phase_order_detector.reset();
            }
            MotorCalibrationStage::EncoderZero => {
                self.encoder_zero.reset();
            }
            MotorCalibrationStage::Rs => {
                self.rs_estimator = Some(RsEstimator::new(self.param.rs_samples));
            }
            MotorCalibrationStage::Ls => {
                self.ls_estimator = Some(LsEstimator::new(self.rs, self.param.ls_samples));
            }
            MotorCalibrationStage::FluxLinkage => {
                self.flux_estimator = Some(FluxLinkageEstimator::new(
                    self.rs,
                    self.param.motor.pole_pairs,
                    self.param.flux_linkage_samples,
                ));
                self.voltage_frequency_launcher =
                    VoltageFrequencyLauncher::new(VoltageFrequencyLauncherParam {
                        trajectory: Interpolation1DParam {
                            value_start: 0.0,
                            value_end: self.param.flux_velocity,
                            duration: self.param.flux_ramp_time,
                            shape: InterpolationShape::Linear,
                        },
                        v_f_ratio: self.param.flux_v_f_ratio,
                        voltage_boost: 0.0,
                    });
                self.voltage_frequency_launcher.launch();
                self.open_loop_velocity.reset();
            }
            MotorCalibrationStage::Done => {}
        }
    }

    fn update_current_offset(&mut self) {
        self.output = self.safe_output();
        let input = self.input;
        self.current_offset.add_sample(
            input.phase_current_a,
            input.phase_current_b,
            input.phase_current_c,
        );
        if self.current_offset.is_done() {
            self.current_offset_result = self.current_offset.offset().unwrap_or((0.0, 0.0, 0.0));
            self.enter_stage(MotorCalibrationStage::PhaseOrder);
        }
    }

    fn update_phase_order(&mut self, dt: f32) {
        self.output = self
            .modulator
            .svpwm_with_vbus_bias(0.0, self.param.phase_order_voltage, 0.0);
        self.elapsed += dt;
        if self.elapsed >= self.param.settle_time {
            let (ia, ib, ic) = self.corrected_phase_currents();
            self.phase_order_detector.add_sample(ia, ib, ic);
            if self.phase_order_detector.is_done() {
                self.phase_order_result = Some(self.phase_order_detector.phase_order());
                self.enter_stage(MotorCalibrationStage::EncoderZero);
            }
        }
    }

    fn update_encoder_zero(&mut self, dt: f32) {
        self.output = self
            .modulator
            .svpwm_with_vbus_bias(self.param.align_voltage, 0.0, 0.0);
        self.elapsed += dt;
        if self.elapsed >= self.param.settle_time {
            self.encoder_zero.add_sample(self.input.position_meas);
            if self.encoder_zero.is_done() {
                self.zero_position_angle = self.encoder_zero.zero_position_angle().unwrap_or(0.0);
                self.enter_stage(MotorCalibrationStage::Rs);
            }
        }
    }

    fn update_rs(&mut self, dt: f32) {
        let ud = self.param.align_voltage;
        self.output = self.modulator.svpwm_with_vbus_bias(ud, 0.0, 0.0);
        self.elapsed += dt;
        if self.elapsed >= self.param.settle_time {
            let (id, _iq) = self.measured_dq(0.0);
            // d 轴直流注入时死区误差是一个恒定电压（三相符号 + − −，αβ 上为
            // `(4/3)·v_dt`），不扣掉会直接计入电阻压降。
            let (ud_actual, _) = self.actual_alpha_beta_voltage(ud, 0.0);
            let mut rs_value = None;
            if let Some(estimator) = self.rs_estimator.as_mut() {
                estimator.add_sample(ud_actual, id);
                if estimator.is_done() {
                    rs_value = Some(estimator.resistance().unwrap_or(0.0));
                }
            }
            if let Some(rs) = rs_value {
                self.rs = rs;
                self.enter_stage(MotorCalibrationStage::Ls);
            }
        }
    }

    fn update_ls(&mut self, dt: f32) {
        if self.elapsed < self.param.ls_decay_time {
            self.output = self.safe_output();
            self.elapsed += dt;
            return;
        }

        let ud = self.param.align_voltage;
        self.output = self.modulator.svpwm_with_vbus_bias(ud, 0.0, 0.0);
        let (id, _iq) = self.measured_dq(0.0);
        let (ud_actual, _) = self.actual_alpha_beta_voltage(ud, 0.0);
        let mut ls_value = None;
        if let Some(estimator) = self.ls_estimator.as_mut() {
            estimator.add_sample(dt, ud_actual, id);
            if estimator.is_done() {
                ls_value = Some(estimator.inductance().unwrap_or(0.0));
            }
        }
        if let Some(ls) = ls_value {
            self.ls = ls;
            self.enter_stage(MotorCalibrationStage::FluxLinkage);
        }
    }

    fn update_flux_linkage(&mut self, dt: f32) {
        self.voltage_frequency_launcher.update(dt);
        let vf = self.voltage_frequency_launcher.output();

        self.open_loop_velocity.set_input(OpenLoopVelocityInput {
            velocity_ref: vf.velocity,
            voltage_ref: vf.uq,
        });
        self.open_loop_velocity.update(dt);
        let open_loop = self.open_loop_velocity.output();

        self.output =
            self.modulator
                .svpwm_with_vbus_bias(open_loop.ud, open_loop.uq, open_loop.theta);

        if !self.voltage_frequency_launcher.finished() {
            self.elapsed = 0.0;
            return;
        }

        self.elapsed += dt;
        if self.elapsed < self.param.flux_settle_time {
            return;
        }

        let input = self.input;
        let theta_rotor = Angle::electrical_angle(
            input.position_meas,
            self.zero_position_angle,
            self.param.motor.pole_pairs,
        );
        let (alpha, beta) =
            CoordinateTransform::inverse_park(open_loop.ud, open_loop.uq, open_loop.theta);
        let (alpha_actual, beta_actual) = self.actual_alpha_beta_voltage(alpha, beta);
        let (_ud_rotor, uq_rotor) = CoordinateTransform::park(alpha_actual, beta_actual, theta_rotor);
        let (_id, iq_rotor) = self.measured_dq(theta_rotor);
        let velocity = if input.velocity_meas.is_finite() {
            input.velocity_meas
        } else {
            vf.velocity
        };

        let mut flux_value = None;
        if let Some(estimator) = self.flux_estimator.as_mut() {
            estimator.add_sample(velocity, iq_rotor, uq_rotor);
            if estimator.is_done() {
                flux_value = Some(estimator.flux_linkage().unwrap_or(0.0));
            }
        }
        if let Some(flux_linkage) = flux_value {
            self.flux_linkage = flux_linkage;
            self.result = Some(MotorCalibrationResult {
                current_offset: self.current_offset_result,
                phase_order: self.phase_order_result,
                zero_position_angle: self.zero_position_angle,
                rs: self.rs,
                ls: self.ls,
                flux_linkage: self.flux_linkage,
            });
            self.enter_stage(MotorCalibrationStage::Done);
        }
    }
}

impl System for MotorCalibrator {
    type Param = MotorCalibratorParam;
    type State = MotorCalibrationStage;
    type Input = MotorCalibratorInput;
    type Output = (f32, f32, f32);

    fn new(param: Self::Param) -> Self {
        let modulator = VoltageModulator::new(param.motor.nominal_bus_voltage);
        let output = modulator.apply_vbus_bias(0.0, 0.0, 0.0);

        Self {
            input: MotorCalibratorInput::default(),
            stage: MotorCalibrationStage::CurrentOffset,
            elapsed: 0.0,

            modulator,
            open_loop_velocity: OpenLoopVelocity::new(OpenLoopVelocityParam {
                pole_pairs: param.motor.pole_pairs,
            }),
            voltage_frequency_launcher: VoltageFrequencyLauncher::new(
                VoltageFrequencyLauncherParam::default(),
            ),

            current_offset: CurrentOffsetCalibrator::new(param.current_offset_samples),
            phase_order_detector: PhaseOrderDetector::new(param.phase_order_samples),
            encoder_zero: EncoderZeroCalibrator::new(param.encoder_zero_samples),
            rs_estimator: None,
            ls_estimator: None,
            flux_estimator: None,

            current_offset_result: (0.0, 0.0, 0.0),
            phase_order_result: None,
            zero_position_angle: 0.0,
            rs: 0.0,
            ls: 0.0,
            flux_linkage: 0.0,

            output,
            result: None,
            param,
        }
    }

    fn set_input(&mut self, input: Self::Input) {
        self.input = input;
    }

    fn update(&mut self, dt: f32) {
        let dt = if dt.is_finite() && dt > 0.0 { dt } else { 0.0 };
        self.update_bus_voltage();

        match self.stage {
            MotorCalibrationStage::CurrentOffset => self.update_current_offset(),
            MotorCalibrationStage::PhaseOrder => self.update_phase_order(dt),
            MotorCalibrationStage::EncoderZero => self.update_encoder_zero(dt),
            MotorCalibrationStage::Rs => self.update_rs(dt),
            MotorCalibrationStage::Ls => self.update_ls(dt),
            MotorCalibrationStage::FluxLinkage => self.update_flux_linkage(dt),
            MotorCalibrationStage::Done => {
                self.output = self.safe_output();
            }
        }
    }

    fn output(&self) -> Self::Output {
        self.output
    }
}

impl ResetableSystem for MotorCalibrator {
    fn reset(&mut self) {
        *self = <Self as System>::new(self.param);
    }
}
