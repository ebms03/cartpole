use crate::{control::ControlMode, logging::buffers::LineBuffer};
use core::fmt::Write;

#[derive(Clone, Copy)]
pub struct Sample {
    pub t_us: u64,
    pub x_m: f32,
    pub x_dot_m_s: f32,
    pub theta_raw_rad: f32,
    pub theta_rad: f32,
    pub theta_dot_rad_s: f32,
    pub u_m_s2: f32,
    pub accel_steps_s2: i32,
    pub dt_us: u32,
}

#[derive(Clone, Copy)]
pub struct ModeChange {
    pub t_us: u64,
    pub previous: ControlMode,
    pub current: ControlMode,
    pub theta: f32,
    pub x: f32,
    pub driver_enabled: bool,
}

pub fn format_sample(line: &mut LineBuffer, sample: &Sample) {
    let _ = write!(
        line,
        "{},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{}",
        sample.t_us,
        sample.x_m,
        sample.x_dot_m_s,
        sample.theta_raw_rad,
        sample.theta_rad,
        sample.theta_dot_rad_s,
        sample.u_m_s2,
        sample.accel_steps_s2,
        sample.dt_us
    );
}

pub fn format_mode_change(line: &mut LineBuffer, mode_change: &ModeChange) {
    let ModeChange {
        t_us,
        previous,
        current,
        theta,
        x,
        driver_enabled,
    } = *mode_change;
    let _ = write!(
        line,
        "# [mode change|{}] cartpole::control: mode {:?} -> {:?} (theta={:.3} rad, x={:.4} m, driver_enabled={})",
        t_us, previous, current, theta, x, driver_enabled
    );
}
