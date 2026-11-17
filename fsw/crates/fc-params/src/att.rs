//! ICD-005 group `att`: the attitude controller (Simulink model 7,
//! `models/fsw/att_ctrl_params.m`). Roll/pitch kp 20: 3.3 Hz crossover,
//! 74° phase margin; yaw kp 3: 0.5 Hz, 80°.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttParams {
    /// rad/s per rad of attitude error, roll, pitch, yaw.
    pub kp: [f32; 3],
    /// Clamp on the rate setpoint (after the yaw feed-forward), rad/s.
    pub rate_limit: [f32; 3],
    /// Nominal step, s (500 Hz).
    pub dt: f32,
}

impl AttParams {
    pub const DEFAULT: AttParams = AttParams {
        kp: [20.0, 20.0, 3.0],
        rate_limit: [3.5, 3.5, 1.5],
        dt: 2e-3,
    };
}

impl Default for AttParams {
    fn default() -> Self {
        Self::DEFAULT
    }
}
