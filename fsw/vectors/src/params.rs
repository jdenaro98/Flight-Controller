//! Rust parameter structs from the JSON the MATLAB tests export (the
//! models' `*_params.m` structs as doubles). Used by the vector tests and
//! the SIL harness.

use crate::Params;
use fc_params::{AllocParams, AttParams, EstParams, MlParams, PosParams, RateParams};

pub fn est_params(j: &Params) -> EstParams {
    EstParams {
        kp_acc: j.f32("kp_acc"),
        kp_mag: j.f32("kp_mag"),
        ki: j.f32("ki"),
        ki_err_max: j.f32("ki_err_max"),
        bias_max: j.f32("bias_max"),
        acc_gps_comp: j.bool("acc_gps_comp"),
        acc_ref_fixes: j.u8("acc_ref_fixes"),
        acc_ref_max_age_s: j.f32("acc_ref_max_age_s"),
        acc_ref_min_mps2: j.f32("acc_ref_min_mps2"),
        acc_gating: j.bool("acc_gating"),
        acc_gate: j.f32("acc_gate"),
        acc_err_gating: j.bool("acc_err_gating"),
        acc_err_lo: j.f32("acc_err_lo"),
        acc_err_hi: j.f32("acc_err_hi"),
        acc_err_hold_s: j.f32("acc_err_hold_s"),
        mag_ref_n: j.arr("mag_ref_n"),
        mag_norm_gate: j.f32("mag_norm_gate"),
        mag_dip_gate: j.f32("mag_dip_gate"),
        boost_kp: j.f32("boost_kp"),
        boost_s: j.f32("boost_s"),
        clip_hold_s: j.f32("clip_hold_s"),
        alt_omega: j.f32("alt_omega"),
        baro_gps_tau: j.f32("baro_gps_tau"),
        alt_init_wait_s: j.f32("alt_init_wait_s"),
        hor_tau_p: j.f32("hor_tau_p"),
        hor_tau_v: j.f32("hor_tau_v"),
        gps_delay_comp: j.bool("gps_delay_comp"),
        gps_max_delay_s: j.f32("gps_max_delay_s"),
        mag_timeout_s: j.f32("mag_timeout_s"),
        baro_timeout_s: j.f32("baro_timeout_s"),
        gps_vel_timeout_s: j.f32("gps_vel_timeout_s"),
        gps_pos_timeout_s: j.f32("gps_pos_timeout_s"),
        att_std_min: j.f32("att_std_min"),
        att_std_growth: j.f32("att_std_growth"),
        att_std_tau: j.f32("att_std_tau"),
        att_std_max: j.f32("att_std_max"),
        att_std_clip: j.f32("att_std_clip"),
        pos_std_acc: j.f32("pos_std_acc"),
        pos_std_max: j.f32("pos_std_max"),
        alt_std: j.f32("alt_std"),
        alt_std_growth: j.f32("alt_std_growth"),
        og_acc_tol: j.f32("og_acc_tol"),
        og_rate_tol: j.f32("og_rate_tol"),
        og_vz_tol: j.f32("og_vz_tol"),
        og_alt_tol: j.f32("og_alt_tol"),
        og_time_s: j.f32("og_time_s"),
        home_source: j.u8("home_source"),
        home_lat_rad: j.f64("home_lat_rad"),
        home_lon_rad: j.f64("home_lon_rad"),
        home_alt_m: j.f32("home_alt_m"),
        // Not in the models: they have a fixed home.
        home_every_arm: EstParams::DEFAULT.home_every_arm,
        dt: j.f32("dt"),
        g: j.f32("g"),
        isa_t0: j.f32("isa_T0"),
        isa_p0: j.f32("isa_P0"),
        isa_lapse: j.f32("isa_lapse"),
        isa_r: j.f32("isa_R"),
    }
}

pub fn rate_params(j: &Params) -> RateParams {
    RateParams {
        kp: j.arr("kp"),
        ki: j.arr("ki"),
        kd: j.arr("kd"),
        kff: j.arr("kff"),
        dterm_lpf_hz: j.f32("dterm_lpf_hz"),
        ff_lpf_hz: j.f32("ff_lpf_hz"),
        ff_max: j.f32("ff_max"),
        i_limit: j.arr("i_limit"),
        dt: j.f32("dt"),
    }
}

pub fn att_params(j: &Params) -> AttParams {
    AttParams {
        kp: j.arr("kp"),
        rate_limit: j.arr("rate_limit"),
        dt: j.f32("dt"),
    }
}

pub fn pos_params(j: &Params) -> PosParams {
    PosParams {
        kp: j.arr("kp"),
        vel_kp: j.arr("vel_kp"),
        vel_ki: j.arr("vel_ki"),
        vel_kd: j.arr("vel_kd"),
        vel_d_lpf_hz: j.f32("vel_d_lpf_hz"),
        vel_i_limit: j.arr("vel_i_limit"),
        vel_aw: j.f32("vel_aw"),
        vel_max_xy: j.f32("vel_max_xy"),
        vel_max_up: j.f32("vel_max_up"),
        vel_max_down: j.f32("vel_max_down"),
        acc_max_xy: j.f32("acc_max_xy"),
        tilt_max: j.f32("tilt_max"),
        hover_thrust: j.f32("hover_thrust"),
        thrust_min: j.f32("thrust_min"),
        thrust_max: j.f32("thrust_max"),
        thrust_proj: j.f32("thrust_proj"),
        dt: j.f32("dt"),
    }
}

pub fn ml_params(j: &Params) -> MlParams {
    let u8s = |k: &str| j.nums(k).iter().map(|&v| v as u8).collect::<Vec<u8>>();
    let rc_map = u8s("rc_map");
    let slots = u8s("mode_slots");
    let nav = u8s("nav_slots");
    MlParams {
        rc_map: core::array::from_fn(|i| rc_map[i]),
        mode_slots: core::array::from_fn(|i| slots[i]),
        nav_slots: core::array::from_fn(|i| nav[i]),
        rc_deadband: j.f32("rc_deadband"),
        rc_smooth_hz: j.f32("rc_smooth_hz"),
        acro_rate_max: j.arr("acro_rate_max"),
        acro_expo: j.arr("acro_expo"),
        angle_max: j.f32("angle_max"),
        yaw_rate_max: j.f32("yaw_rate_max"),
        stick_expo: j.f32("stick_expo"),
        yaw_err_max: j.f32("yaw_err_max"),
        hover_thrust: j.f32("hover_thrust"),
        thr_max: j.f32("thr_max"),
        thr_deadband: j.f32("thr_deadband"),
        vel_max_up: j.f32("vel_max_up"),
        vel_max_down: j.f32("vel_max_down"),
        vel_max_xy: j.f32("vel_max_xy"),
        alt_tilt_max: j.f32("alt_tilt_max"),
        hold_latch_vel: j.f32("hold_latch_vel"),
        arm_thr_max: j.f32("arm_thr_max"),
        arm_tilt_max: j.f32("arm_tilt_max"),
        disarm_thr: j.f32("disarm_thr"),
        disarm_land_s: j.f32("disarm_land_s"),
        disarm_preflight_s: j.f32("disarm_preflight_s"),
        land_vz_max: j.f32("land_vz_max"),
        land_vxy_max: j.f32("land_vxy_max"),
        land_rate_max: j.f32("land_rate_max"),
        land_thr_frac: j.f32("land_thr_frac"),
        land_time_s: j.f32("land_time_s"),
        land_contact_s: j.f32("land_contact_s"),
        takeoff_thr_frac: j.f32("takeoff_thr_frac"),
        takeoff_climb_m: j.f32("takeoff_climb_m"),
        takeoff_vz: j.f32("takeoff_vz"),
        airmode: j.f32("airmode"),
        land_speed: j.f32("land_speed"),
        rtl_alt: j.f32("rtl_alt"),
        rtl_direct_radius: j.f32("rtl_direct_radius"),
        rtl_arrive_radius: j.f32("rtl_arrive_radius"),
        rtl_arrive_vel: j.f32("rtl_arrive_vel"),
        rtl_settle_s: j.f32("rtl_settle_s"),
        fs_rc_timeout_s: j.f32("fs_rc_timeout_s"),
        batt_cells: j.f32("batt_cells"),
        batt_v_low: j.f32("batt_v_low"),
        batt_v_crit: j.f32("batt_v_crit"),
        batt_tau_s: j.f32("batt_tau_s"),
        batt_time_s: j.f32("batt_time_s"),
        fence_radius: j.f32("fence_radius"),
        fence_alt: j.f32("fence_alt"),
        hte_enable: j.f32("hte_enable"),
        hte_tau_s: j.f32("hte_tau_s"),
        hte_airborne_s: j.f32("hte_airborne_s"),
        hte_acc_max: j.f32("hte_acc_max"),
        hte_tilt_max: j.f32("hte_tilt_max"),
        hte_min: j.f32("hte_min"),
        hte_max: j.f32("hte_max"),
        dt: j.f32("dt"),
    }
}

pub fn alloc_params(j: &Params) -> AllocParams {
    let pos = j.nums("motor_pos_b");
    let axis = j.nums("motor_axis_b");
    let dir = j.nums("motor_dir");
    AllocParams {
        num_motors: j.u8("num_motors"),
        motor_pos_b: core::array::from_fn(|i| core::array::from_fn(|r| pos[r * 8 + i] as f32)),
        motor_axis_b: core::array::from_fn(|i| core::array::from_fn(|r| axis[r * 8 + i] as f32)),
        motor_dir: core::array::from_fn(|i| dir[i] as f32),
        kq_over_kt: j.f32("kq_over_kt"),
        idle: j.f32("idle"),
        thrust_expo: j.f32("thrust_expo"),
        dt: j.f32("dt"),
    }
}

