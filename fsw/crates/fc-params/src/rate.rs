//! ICD-005 group `rate`: the body-rate controller (Simulink model 6,
//! `models/fsw/rate_ctrl_params.m`). Gains act on normalized torque
//! (ICD-003). Defaults are the 7" quad-X placeholder tuning: roll/pitch
//! 15 Hz crossover, 72° phase margin; yaw 2.3 Hz, 51°.

/// Rate controller parameters, per axis roll, pitch, yaw.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RateParams {
    /// Per (rad/s).
    pub kp: [f32; 3],
    /// Per rad.
    pub ki: [f32; 3],
    /// Per (rad/s²), on the measured rate.
    pub kd: [f32; 3],
    /// Per (rad/s²), on the filtered setpoint derivative.
    pub kff: [f32; 3],
    /// First-order low-pass on the D-term, Hz.
    pub dterm_lpf_hz: f32,
    /// First-order low-pass on the FF derivative, Hz.
    pub ff_lpf_hz: f32,
    /// Clamp on the FF term while the attitude loop drives the setpoint.
    pub ff_max: f32,
    /// Integrator clamp, normalized torque.
    pub i_limit: [f32; 3],
    /// Nominal step, s.
    pub dt: f32,
}

impl RateParams {
    pub const DEFAULT: RateParams = RateParams {
        kp: [0.19, 0.19, 0.4],
        ki: [0.6, 0.6, 0.4],
        kd: [0.0085, 0.0085, 0.0],
        kff: [0.0085, 0.0085, 0.0],
        dterm_lpf_hz: 100.0,
        ff_lpf_hz: 50.0,
        ff_max: 0.15,
        i_limit: [0.3, 0.3, 0.3],
        dt: 1e-3,
    };
}

impl Default for RateParams {
    fn default() -> Self {
        Self::DEFAULT
    }
}
