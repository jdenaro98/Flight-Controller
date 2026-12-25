//! ICD-005 group `est`: the stage-1 estimator (Simulink model 5,
//! `models/fsw/estimator_params.m`). Defaults are the model's, field for
//! field; `fc-core/tests/estimator_vectors.rs` checks them against the
//! params JSON the model exported with its test vectors.

/// Estimator parameters. Units in the field docs; angles in rad.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EstParams {
    // Attitude (Mahony)
    /// Tilt correction gain, rad/s per unit error.
    pub kp_acc: f32,
    /// Heading correction gain, rad/s per unit error.
    pub kp_mag: f32,
    /// Gyro bias integral gain, 1/s.
    pub ki: f32,
    /// Integrate bias only while |error| is below this, rad.
    pub ki_err_max: f32,
    /// Clamp on the bias estimate, rad/s.
    pub bias_max: f32,
    /// Tilt reference from GPS vs IMU velocity change.
    pub acc_gps_comp: bool,
    /// GPS reference window, in fixes.
    pub acc_ref_fixes: u8,
    /// Fall back to gravity if the GPS reference is older than this, s.
    pub acc_ref_max_age_s: f32,
    /// Use the GPS reference only above this horizontal acceleration, m/s².
    pub acc_ref_min_mps2: f32,
    /// Down-weight accel when |f| is away from g.
    pub acc_gating: bool,
    /// Accel weight is 0 when ||f| − g| ≥ acc_gate·g.
    pub acc_gate: f32,
    /// Down-weight accel when its tilt error is large.
    pub acc_err_gating: bool,
    /// Full weight below this gravity-reference error, rad.
    pub acc_err_lo: f32,
    /// Zero weight above this, rad.
    pub acc_err_hi: f32,
    /// A large error lasting this long is corrected anyway, s.
    pub acc_err_hold_s: f32,
    /// Expected field at home in N, G.
    pub mag_ref_n: [f32; 3],
    /// Reject mag if ||m| − |ref|| > gate·|ref|.
    pub mag_norm_gate: f32,
    /// Reject mag if its dip differs from the reference by more, rad.
    pub mag_dip_gate: f32,
    /// Tilt gain after an IMU clip, rad/s.
    pub boost_kp: f32,
    /// How long the boost lasts, s.
    pub boost_s: f32,
    /// `att_valid` stays false this long after a clip, s.
    pub clip_hold_s: f32,

    // Vertical (baro + accel)
    /// Complementary filter bandwidth, rad/s.
    pub alt_omega: f32,
    /// Time constant for trimming the baro offset to GPS, s.
    pub baro_gps_tau: f32,
    /// Wait this long for GPS before assuming "on the ground at home", s.
    pub alt_init_wait_s: f32,

    // Horizontal (GPS + accel)
    pub hor_tau_p: f32,
    pub hor_tau_v: f32,
    /// Correct the state at the fix time, not now.
    pub gps_delay_comp: bool,
    /// Older fixes are applied without compensation, s.
    pub gps_max_delay_s: f32,

    // Timeouts, s
    pub mag_timeout_s: f32,
    pub baro_timeout_s: f32,
    pub gps_vel_timeout_s: f32,
    pub gps_pos_timeout_s: f32,

    // Uncertainty heuristics (ICD-002)
    pub att_std_min: f32,
    pub att_std_growth: f32,
    pub att_std_tau: f32,
    pub att_std_max: f32,
    pub att_std_clip: f32,
    pub pos_std_acc: f32,
    pub pos_std_max: f32,
    pub alt_std: f32,
    pub alt_std_growth: f32,

    // Landed detector
    pub og_acc_tol: f32,
    pub og_rate_tol: f32,
    pub og_vz_tol: f32,
    pub og_alt_tol: f32,
    pub og_time_s: f32,

    // Home
    /// 0 = from GPS, on arming. 1 = the fixed position below: only for the
    /// simulator, whose home is known; flight firmware refuses it.
    pub home_source: u8,
    pub home_lat_rad: f64,
    pub home_lon_rad: f64,
    /// Above the WGS-84 ellipsoid, m.
    pub home_alt_m: f32,
    /// Home from GPS: true = on every arming, false = only on the first one
    /// since the flight core started.
    pub home_every_arm: bool,

    // Constants
    /// Nominal step, s. The vector replays use it; on the target the
    /// measured step is passed in instead (FW-3 open question 1).
    pub dt: f32,
    pub g: f32,
    pub isa_t0: f32,
    pub isa_p0: f32,
    pub isa_lapse: f32,
    pub isa_r: f32,
}

const fn deg(d: f64) -> f32 {
    (core::f64::consts::PI / 180.0 * d) as f32
}

impl EstParams {
    /// `estimator_params.m` with `environment_params.m`'s field. Home is the
    /// exception: from GPS here, fixed in the models
    /// (`CoreParams::hil_quad_x_7in`).
    pub const DEFAULT: EstParams = EstParams {
        kp_acc: 1.0,
        kp_mag: 1.0,
        ki: 0.05,
        ki_err_max: 0.05,
        bias_max: 0.1,
        acc_gps_comp: true,
        acc_ref_fixes: 10,
        acc_ref_max_age_s: 0.3,
        acc_ref_min_mps2: 0.5,
        acc_gating: true,
        acc_gate: 0.15,
        acc_err_gating: true,
        acc_err_lo: deg(2.0),
        acc_err_hi: deg(5.0),
        acc_err_hold_s: 0.5,
        mag_ref_n: [
            (18425.3257 / 1e5) as f32,
            (4890.9210 / 1e5) as f32,
            (49013.4580 / 1e5) as f32,
        ],
        mag_norm_gate: 0.15,
        mag_dip_gate: deg(10.0),
        boost_kp: 5.0,
        boost_s: 2.0,
        clip_hold_s: 1.0,
        alt_omega: 1.5,
        baro_gps_tau: 60.0,
        alt_init_wait_s: 1.0,
        hor_tau_p: 1.0,
        hor_tau_v: 0.5,
        gps_delay_comp: true,
        gps_max_delay_s: 0.25,
        mag_timeout_s: 0.5,
        baro_timeout_s: 0.5,
        gps_vel_timeout_s: 1.0,
        gps_pos_timeout_s: 2.0,
        att_std_min: deg(0.5),
        att_std_growth: deg(0.3),
        att_std_tau: 2.0,
        att_std_max: deg(10.0),
        att_std_clip: deg(5.0),
        pos_std_acc: 0.3,
        pos_std_max: 10.0,
        alt_std: 0.3,
        alt_std_growth: 0.5,
        og_acc_tol: 0.5,
        og_rate_tol: 0.1,
        og_vz_tol: 0.3,
        og_alt_tol: 2.0,
        og_time_s: 1.0,
        home_source: 0,
        home_lat_rad: 0.0,
        home_lon_rad: 0.0,
        home_alt_m: 0.0,
        home_every_arm: true,
        dt: 1e-3,
        g: 9.80665,
        isa_t0: 288.15,
        isa_p0: 101325.0,
        isa_lapse: 0.0065,
        isa_r: 287.05287,
    };
}

impl Default for EstParams {
    fn default() -> Self {
        Self::DEFAULT
    }
}
