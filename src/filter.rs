use micromath::F32Ext;

use crate::config::{
    control::THETA_DOT_FILTER_TAU_S,
    physical::{INV_L_EFF_M, PENDULUM_WN},
};
use crate::encoder::wrap_angle_signed_radians;

pub struct ThetaFilter {
    theta: f32,
    theta_dot: f32,
}

impl ThetaFilter {
    pub fn new(theta: f32, theta_dot: f32) -> Self {
        Self { theta, theta_dot }
    }
    /// call once per sample
    pub fn update(&mut self, theta_meas: f32, u: f32, dt: f32) -> (f32, f32) {
        let e = (-THETA_DOT_FILTER_TAU_S.recip() * dt).exp();
        let alpha = 1.0 - e * e;
        let beta = (1.0 - e) * (1.0 - e);

        let (sin_t, cos_t) = self.theta.sin_cos();
        let theta_ddot = PENDULUM_WN * PENDULUM_WN * sin_t - INV_L_EFF_M * u * cos_t;

        let theta_pred = self.theta + self.theta_dot * dt + 0.5 * theta_ddot * dt * dt;
        let theta_dot_pred = self.theta_dot + theta_ddot * dt;

        let r = wrap_angle_signed_radians(theta_meas - theta_pred);

        self.theta = wrap_angle_signed_radians(theta_pred + alpha * r);
        self.theta_dot = theta_dot_pred + (beta / dt) * r;
        self.estimate()
    }
    pub fn estimate(&self) -> (f32, f32) {
        (self.theta, self.theta_dot)
    }
}
