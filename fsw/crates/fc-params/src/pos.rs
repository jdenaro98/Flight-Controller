//! ICD-005 groups `pos` and `vel`: the position/velocity controller
//! (Simulink model 8, `models/fsw/pos_ctrl_params.m`). Velocity loop
//! 0.78 Hz, 70° phase margin; position 5× below it.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PosParams {
    /// (m/s) per m of position error, N E D.
    pub kp: [f32; 3],
    /// (m/s²) per (m/s) of velocity error.
    pub vel_kp: [f32; 3],
    /// Integrator gain, 1/s².
    pub vel_ki: [f32; 3],
    /// D on the measured acceleration; 0 = off.
    pub vel_kd: [f32; 3],
    /// Low-pass on `accel_n` for the D-term, Hz.
    pub vel_d_lpf_hz: f32,
    /// Integrator clamp, m/s².
    pub vel_i_limit: [f32; 3],
    /// Anti-windup on (> 0) or off.
    pub vel_aw: f32,
    /// Horizontal speed limit (norm), m/s.
    pub vel_max_xy: f32,
    pub vel_max_up: f32,
    pub vel_max_down: f32,
    /// Horizontal acceleration limit (norm), m/s².
    pub acc_max_xy: f32,
    /// Thrust-axis tilt limit, rad.
    pub tilt_max: f32,
    /// Normalized collective that hovers (fallback for mode logic's estimate).
    pub hover_thrust: f32,
    pub thrust_min: f32,
    pub thrust_max: f32,
    /// Scale thrust by the cosine to the current thrust axis (> 0) or not.
    pub thrust_proj: f32,
    /// Nominal step, s (50 Hz).
    pub dt: f32,
}

impl PosParams {
    pub const DEFAULT: PosParams = PosParams {
        kp: [1.0, 1.0, 1.0],
        vel_kp: [5.0, 5.0, 5.0],
        vel_ki: [1.5, 1.5, 2.0],
        vel_kd: [0.0, 0.0, 0.0],
        vel_d_lpf_hz: 5.0,
        vel_i_limit: [4.0, 4.0, 4.0],
        vel_aw: 1.0,
        vel_max_xy: 5.0,
        vel_max_up: 3.0,
        vel_max_down: 1.5,
        acc_max_xy: 5.0,
        tilt_max: (35.0 * core::f64::consts::PI / 180.0) as f32,
        hover_thrust: 0.154,
        thrust_min: 0.05,
        thrust_max: 0.5,
        thrust_proj: 0.0,
        dt: 0.02,
    };
}

impl Default for PosParams {
    fn default() -> Self {
        Self::DEFAULT
    }
}
