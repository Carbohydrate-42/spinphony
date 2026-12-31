use crate::core::system::{ResetableSystem, System};

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum VoltageFrequencyLauncherStateFlag {
    NotStarted,
    Starting,
    Finished,
}

#[derive(Debug, Clone, Copy)]
pub struct VoltageFrequencyLauncherParam {
    /// rad/s
    pub velocity_start: f32,
    /// rag/s
    pub velocity_end: f32,
    // s
    pub ramp_time: f32,
    /// v/(rad/s) , under FOC Coordinate system this is Uq/velocity
    pub v_f_ratio: f32,
}

impl Default for VoltageFrequencyLauncherParam {
    fn default() -> Self {
        Self {
            velocity_start: 0.0,
            velocity_end: 0.0,
            ramp_time: 0.0,
            v_f_ratio: 0.0,
        }
    }
}

pub struct VoltageFrequencyLauncherOutput {
    pub uq: f32,
    pub velocity: f32,
}

pub struct VoltageFrequencyLauncherState {
    velocity: f32,
    acceleration: f32,
    elapsed: f32,
    flag: VoltageFrequencyLauncherStateFlag,
}

pub struct VoltageFrequencyLauncher {
    param: VoltageFrequencyLauncherParam,
    state: VoltageFrequencyLauncherState,
}

impl VoltageFrequencyLauncher {
    pub fn finished(&self) -> bool {
        self.state.flag == VoltageFrequencyLauncherStateFlag::Finished
    }

    pub fn launch(&mut self) {
        self.state.flag = VoltageFrequencyLauncherStateFlag::Starting;
        self.state.elapsed = 0.0;
        self.state.velocity = self.param.velocity_start;
    }

    fn reset(param: &VoltageFrequencyLauncherParam) -> VoltageFrequencyLauncherState {
        let acceleration = if param.ramp_time > 0.0 {
            (param.velocity_end - param.velocity_start) / param.ramp_time
        } else {
            0.0
        };

        VoltageFrequencyLauncherState {
            velocity: param.velocity_start,
            acceleration,
            elapsed: 0.0,
            flag: VoltageFrequencyLauncherStateFlag::NotStarted,
        }
    }
}

impl System for VoltageFrequencyLauncher {
    type Param = VoltageFrequencyLauncherParam;
    type State = VoltageFrequencyLauncherState;
    type Input = ();
    type Output = VoltageFrequencyLauncherOutput;

    fn new(param: Self::Param) -> Self {
        let state = Self::reset(&param);
        Self { param, state }
    }

    fn set_input(&mut self, input: Self::Input) {
        let _ = input;
    }

    fn update(&mut self, dt: f32) {
        if self.state.flag != VoltageFrequencyLauncherStateFlag::Starting {
            return;
        }

        self.state.elapsed += dt;

        if self.state.elapsed >= self.param.ramp_time {
            self.state.elapsed = self.param.ramp_time;
            self.state.flag = VoltageFrequencyLauncherStateFlag::Finished;
        }

        self.state.velocity =
            self.param.velocity_start + self.state.acceleration * self.state.elapsed;
    }

    fn output(&self) -> Self::Output {
        VoltageFrequencyLauncherOutput {
            uq: self.state.velocity * self.param.v_f_ratio,
            velocity: self.state.velocity,
        }
    }
}

impl ResetableSystem for VoltageFrequencyLauncher {
    fn reset(&mut self) {
        self.state = Self::reset(&self.param);
    }
}
