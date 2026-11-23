//! ICD-005 `rc.*`, `batt.*` and the mode logic groups (Simulink model 10,
//! `models/fsw/mode_logic_params.m`).
//!
//! RC conventions (ICD-001 `RcInput` after the driver): roll +1 = right,
//! pitch +1 = stick forward (nose down), yaw +1 = right, throttle 0..1,
//! switches −1..+1.

const fn deg(d: f64) -> f32 {
    (d * core::f64::consts::PI / 180.0) as f32
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MlParams {
    // RC
    /// 1-based channel for roll, pitch, yaw, throttle, arm switch, mode
    /// switch, nav switch; 0 = not used (only the nav switch may be unused).
    pub rc_map: [u8; 7],
    /// Mode for each position of the 3-position mode switch (low, mid, high).
    pub mode_slots: [u8; 3],
    /// Nav switch (low, mid, high): 0 = the mode switch decides, else a mode
    /// that overrides it.
    pub nav_slots: [u8; 3],
    pub rc_deadband: f32,
    /// Stick smoothing corner (two first-order stages), Hz.
    pub rc_smooth_hz: f32,

    // Stick shaping
    /// ACRO full-stick rates, rad/s.
    pub acro_rate_max: [f32; 3],
    pub acro_expo: [f32; 3],
    /// ANGLE tilt at full stick, rad.
    pub angle_max: f32,
    /// Heading rate at full yaw stick outside ACRO, rad/s.
    pub yaw_rate_max: f32,
    pub stick_expo: f32,
    /// ANGLE heading setpoint kept within this of the heading, rad.
    pub yaw_err_max: f32,
    pub hover_thrust: f32,
    pub thr_max: f32,
    pub thr_deadband: f32,
    pub vel_max_up: f32,
    pub vel_max_down: f32,
    pub vel_max_xy: f32,
    pub alt_tilt_max: f32,
    pub hold_latch_vel: f32,

    // Arming and disarming
    pub arm_thr_max: f32,
    pub arm_tilt_max: f32,
    pub disarm_thr: f32,
    pub disarm_land_s: f32,
    pub disarm_preflight_s: f32,

    // Land detector
    pub land_vz_max: f32,
    pub land_vxy_max: f32,
    pub land_rate_max: f32,
    pub land_thr_frac: f32,
    pub land_time_s: f32,
    pub land_contact_s: f32,
    pub takeoff_thr_frac: f32,
    pub takeoff_climb_m: f32,
    pub takeoff_vz: f32,
    /// FlightMode bit5 while airborne (> 0) or never.
    pub airmode: f32,

    // LAND and RTL
    pub land_speed: f32,
    pub rtl_alt: f32,
    pub rtl_direct_radius: f32,
    pub rtl_arrive_radius: f32,
    pub rtl_arrive_vel: f32,
    pub rtl_settle_s: f32,

    // Failsafes
    pub fs_rc_timeout_s: f32,
    pub batt_cells: f32,
    pub batt_v_low: f32,
    pub batt_v_crit: f32,
    pub batt_tau_s: f32,
    pub batt_time_s: f32,
    /// m from home, 0 = no geofence.
    pub fence_radius: f32,
    pub fence_alt: f32,

    // Hover-thrust estimator
    pub hte_enable: f32,
    pub hte_tau_s: f32,
    pub hte_airborne_s: f32,
    pub hte_acc_max: f32,
    pub hte_tilt_max: f32,
    pub hte_min: f32,
    pub hte_max: f32,

    /// Nominal step, s (500 Hz).
    pub dt: f32,
}

impl MlParams {
    pub const DEFAULT: MlParams = MlParams {
        rc_map: [1, 2, 3, 4, 5, 6, 7],
        mode_slots: [2, 3, 4],
        nav_slots: [0, 4, 5],
        rc_deadband: 0.02,
        rc_smooth_hz: 25.0,
        acro_rate_max: [deg(600.0), deg(600.0), deg(400.0)],
        acro_expo: [0.4, 0.4, 0.4],
        angle_max: deg(40.0),
        yaw_rate_max: 1.5,
        stick_expo: 0.3,
        yaw_err_max: 0.5,
        hover_thrust: 0.154,
        thr_max: 1.0,
        thr_deadband: 0.1,
        vel_max_up: 3.0,
        vel_max_down: 1.5,
        vel_max_xy: 5.0,
        alt_tilt_max: deg(30.0),
        hold_latch_vel: 0.3,
        arm_thr_max: 0.05,
        arm_tilt_max: deg(30.0),
        disarm_thr: 0.1,
        disarm_land_s: 2.0,
        disarm_preflight_s: 10.0,
        land_vz_max: 0.3,
        land_vxy_max: 0.5,
        land_rate_max: 0.5,
        land_thr_frac: 0.6,
        land_time_s: 1.0,
        land_contact_s: 0.2,
        takeoff_thr_frac: 0.8,
        takeoff_climb_m: 0.3,
        takeoff_vz: 0.3,
        airmode: 1.0,
        land_speed: 0.7,
        rtl_alt: 15.0,
        rtl_direct_radius: 3.0,
        rtl_arrive_radius: 1.0,
        rtl_arrive_vel: 0.5,
        rtl_settle_s: 2.0,
        fs_rc_timeout_s: 0.5,
        batt_cells: 6.0,
        batt_v_low: 3.5,
        batt_v_crit: 3.3,
        batt_tau_s: 1.0,
        batt_time_s: 2.0,
        fence_radius: 300.0,
        fence_alt: 120.0,
        hte_enable: 1.0,
        hte_tau_s: 2.0,
        hte_airborne_s: 1.0,
        hte_acc_max: 2.0,
        hte_tilt_max: deg(30.0),
        hte_min: 0.077,
        hte_max: 0.31,
        dt: 0.002,
    };
}

impl Default for MlParams {
    fn default() -> Self {
        Self::DEFAULT
    }
}
