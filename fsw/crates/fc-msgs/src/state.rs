//! ICD-002 vehicle state: what the estimator gives the controllers, mode
//! logic, telemetry and the logger. The plant's truth copy in the Simulink
//! harness uses the same layout, so a controller can't tell them apart.
//!
//! Frames: `N` is local NED about [`HomePosition`], `B` is body FRD.
//! Quaternions are Hamilton, scalar first, and rotate `B` to `N`.

use crate::{TimeUs, Vec3};
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

/// ICD-002 `VehicleState`, 1 kHz from the estimator.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct VehicleState {
    /// Time of validity (the `ImuSample` it was computed from).
    pub t_us: TimeUs,
    /// Attitude, N←B, unit, scalar first.
    pub q_nb: [f32; 4],
    /// Bias-corrected body rates, rad/s.
    pub rate_b: Vec3,
    /// Angular acceleration, rad/s². Stage-1 estimator: zeros.
    pub ang_accel_b: Vec3,
    /// Kinematic acceleration in N (gravity removed), m/s².
    pub accel_n: Vec3,
    pub vel_n: Vec3,
    /// Relative to home, m.
    pub pos_n: Vec3,
    /// Current gyro bias estimate, rad/s (diagnostics).
    pub gyro_bias_b: Vec3,
    pub att_valid: bool,
    pub vel_valid: bool,
    pub pos_valid: bool,
    pub alt_valid: bool,
    /// 1-sigma tilt uncertainty, rad.
    pub att_std_rad: f32,
    /// 1-sigma position uncertainty in N, m.
    pub pos_std_m: Vec3,
    /// The estimator's landed detector.
    pub on_ground: bool,
}

/// ICD-002 `HomePosition`: the origin of `N`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HomePosition {
    pub t_us: TimeUs,
    pub lat_rad: f64,
    pub lon_rad: f64,
    /// Above the WGS-84 ellipsoid, m.
    pub alt_m: f32,
    pub valid: bool,
}
