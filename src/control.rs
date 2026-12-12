use crate::config::{
    control::{self as control_config, cbf as cbf_config, lqr, swingup as swingup_config},
    physical,
};
use micromath::F32Ext;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlMode {
    Balance,
    Swingup,
    Kick,
    Crashed,
    Off,
}

pub fn handover(x: f32, x_dot: f32, theta: f32, theta_dot: f32) -> bool {
    let good_angle = theta.abs() < control_config::HANDOVER_ANGLE_RAD;
    let good_position = x.abs() < control_config::BALANCE_WITHIN_X_M;
    let nonsaturating_catch =
        balance(x, x_dot, theta, theta_dot).abs() < control_config::MAX_ACCEL_M_S2;
    return good_angle && good_position && nonsaturating_catch;
}

pub fn balance(x: f32, x_dot: f32, theta: f32, theta_dot: f32) -> f32 {
    let max_w = (control_config::MAX_ACCEL_M_S2 / cbf_config::X_LIMIT_M).sqrt();
    let u_cmd = apply_gain([x, x_dot, theta, theta_dot], lqr::GAIN);
    cbf(u_cmd, x, x_dot, cbf_config::ALPHA, max_w)
}

pub fn swingup(x: f32, x_dot: f32, theta: f32, theta_dot: f32) -> f32 {
    use physical::{G_M_S2, L_EFF_M, M_EFF};
    use swingup_config::{K_E, K_X, K_X_DOT, TARGET_ENERGY_SCALE};
    let cos_theta = theta.cos();
    let e = 0.5 * M_EFF * L_EFF_M * L_EFF_M * theta_dot * theta_dot
        + M_EFF * G_M_S2 * L_EFF_M * (1.0 - cos_theta);
    let e_target = 2.0 * M_EFF * G_M_S2 * L_EFF_M * TARGET_ENERGY_SCALE;
    let u_cmd = -K_E * (e_target - e) * theta_dot * cos_theta - K_X * x - K_X_DOT * x_dot;
    cbf(u_cmd, x, x_dot, cbf_config::ALPHA, cbf_config::W)
}

pub fn cbf(u_cmd: f32, x: f32, x_dot: f32, alpha: f32, w: f32) -> f32 {
    use cbf_config::X_LIMIT_M;
    use control_config::MAX_ACCEL_M_S2;
    let a = -2.0 * x_dot / (w * w);
    let h = X_LIMIT_M * X_LIMIT_M - x * x - x_dot * x_dot / (w * w);
    if x_dot.abs() < 1e-4 {
        return u_cmd.clamp(-MAX_ACCEL_M_S2, MAX_ACCEL_M_S2);
    }

    let b = 2.0 * x * x_dot - alpha * h;
    let u_cbf = b / a;

    let mut low = -MAX_ACCEL_M_S2;
    let mut high = MAX_ACCEL_M_S2;
    if a > 0.0 {
        low = low.max(u_cbf);
    } else {
        high = high.min(u_cbf);
    }

    if low > high {
        return if x_dot > 0.0 {
            -MAX_ACCEL_M_S2
        } else {
            MAX_ACCEL_M_S2
        };
    }

    u_cmd.clamp(low, high)
}
pub fn apply_gain<const N: usize>(state: [f32; N], gain: [f32; N]) -> f32 {
    (0..N).map(|i| state[i] * gain[i]).sum()
}
