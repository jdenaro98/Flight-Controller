//! Back-to-back test of the Rust estimator against Simulink model 5
//! (`fsw_estimator`), on the vectors `test_fsw_estimator` test 13 exports to
//! `models/test-vectors/estimator/` (see its README). Skipped with a hint
//! when the vectors haven't been generated.

use fc_core::estimator::Estimator;
use fc_msgs::{BaroSample, GpsFix, ImuSample, MagSample};
use fc_params::{CoreParams, EstParams};
use fc_vectors::{set_dir, Checker, Params, Table, Tol};
use std::path::Path;

const REGEN: &str = "models/fsw/run_fsw_estimator_tests.m (test 13)";

/// Float outputs: the filter integrates for 30 000 steps, so 1-ulp
/// differences between MATLAB's and libm's single-precision sin, atan2,
/// sqrt and pow grow a little, most in `aggressive` (30° tilts): measured
/// worst 2e-6 in the quaternion (0.0002°), 4e-7 rad/s in the gyro bias,
/// 2.5e-5 m/s² in `accel_n`. Every flag matches exactly. The tolerances are
/// about 4x those, far below anything that matters for flight.
const TOL_F: Tol = Tol::new(1e-5, 1e-5);
/// `accel_n` is R·f: an attitude difference of 2e-6 times g.
const TOL_ACC: Tol = Tol::new(1e-4, 1e-5);
/// Gyro bias (and so `rate_b`), rad/s.
const TOL_BIAS: Tol = Tol::new(2e-6, 1e-5);
/// Positions and velocities: integrated twice (measured worst 1.4e-5 m/s,
/// 6.7e-6 m).
const TOL_NAV: Tol = Tol::new(1e-4, 1e-5);
/// Down position and velocity: baro altitude is 44 km × (1 − p^0.19), so
/// 1 ulp of the power (MATLAB's single `^` and libm's `powf` differ by 1 ulp
/// on some pressures) is ~3 mm of altitude, which the 3rd-order filter turns
/// into up to ~0.4 mm and 0.4 mm/s until the next baro sample.
const TOL_VERT: Tol = Tol::new(1e-3, 1e-5);

fn params(dir: &Path, run: &str) -> Params {
    Params::load(&dir.join(format!("{run}_est_params.json")))
}

#[test]
fn defaults_match_model_params() {
    let Some(dir) = set_dir("estimator", "hover_est_params.json", REGEN) else {
        return;
    };
    let j = params(&dir, "hover");
    // Home is fixed in the models and in HIL, and comes from GPS in flight.
    assert_eq!(EstParams::DEFAULT.home_source, 0);
    let d = CoreParams::hil_quad_x_7in().est;
    let mut c = Checker::new("EstParams::DEFAULT vs estimator_params.m");
    // f32 parameters: compare at f32 (the JSON holds the model's singles as
    // doubles, possibly with fewer digits).
    let mut f = |name: &str, got: f64| {
        c.value(0, name, got as f32 as f64, j.f64(name) as f32 as f64, Tol::EXACT)
    };
    f("kp_acc", d.kp_acc as f64);
    f("kp_mag", d.kp_mag as f64);
    f("ki", d.ki as f64);
    f("ki_err_max", d.ki_err_max as f64);
    f("bias_max", d.bias_max as f64);
    f("acc_gps_comp", d.acc_gps_comp as u8 as f64);
    f("acc_ref_fixes", d.acc_ref_fixes as f64);
    f("acc_ref_max_age_s", d.acc_ref_max_age_s as f64);
    f("acc_ref_min_mps2", d.acc_ref_min_mps2 as f64);
    f("acc_gating", d.acc_gating as u8 as f64);
    f("acc_gate", d.acc_gate as f64);
    f("acc_err_gating", d.acc_err_gating as u8 as f64);
    f("acc_err_lo", d.acc_err_lo as f64);
    f("acc_err_hi", d.acc_err_hi as f64);
    f("acc_err_hold_s", d.acc_err_hold_s as f64);
    f("mag_norm_gate", d.mag_norm_gate as f64);
    f("mag_dip_gate", d.mag_dip_gate as f64);
    f("boost_kp", d.boost_kp as f64);
    f("boost_s", d.boost_s as f64);
    f("clip_hold_s", d.clip_hold_s as f64);
    f("alt_omega", d.alt_omega as f64);
    f("baro_gps_tau", d.baro_gps_tau as f64);
    f("alt_init_wait_s", d.alt_init_wait_s as f64);
    f("hor_tau_p", d.hor_tau_p as f64);
    f("hor_tau_v", d.hor_tau_v as f64);
    f("gps_delay_comp", d.gps_delay_comp as u8 as f64);
    f("gps_max_delay_s", d.gps_max_delay_s as f64);
    f("mag_timeout_s", d.mag_timeout_s as f64);
    f("baro_timeout_s", d.baro_timeout_s as f64);
    f("gps_vel_timeout_s", d.gps_vel_timeout_s as f64);
    f("gps_pos_timeout_s", d.gps_pos_timeout_s as f64);
    f("att_std_min", d.att_std_min as f64);
    f("att_std_growth", d.att_std_growth as f64);
    f("att_std_tau", d.att_std_tau as f64);
    f("att_std_max", d.att_std_max as f64);
    f("att_std_clip", d.att_std_clip as f64);
    f("pos_std_acc", d.pos_std_acc as f64);
    f("pos_std_max", d.pos_std_max as f64);
    f("alt_std", d.alt_std as f64);
    f("alt_std_growth", d.alt_std_growth as f64);
    f("og_acc_tol", d.og_acc_tol as f64);
    f("og_rate_tol", d.og_rate_tol as f64);
    f("og_vz_tol", d.og_vz_tol as f64);
    f("og_alt_tol", d.og_alt_tol as f64);
    f("og_time_s", d.og_time_s as f64);
    f("home_source", d.home_source as f64);
    f("home_alt_m", d.home_alt_m as f64);
    f("dt", d.dt as f64);
    f("g", d.g as f64);
    f("isa_T0", d.isa_t0 as f64);
    f("isa_P0", d.isa_p0 as f64);
    f("isa_lapse", d.isa_lapse as f64);
    f("isa_R", d.isa_r as f64);
    // Home latitude/longitude are f64 in the model too.
    // (1 ulp: the order of MATLAB's deg2rad multiply.)
    c.value(0, "home_lat_rad", d.home_lat_rad, j.f64("home_lat_rad"), Tol::new(0.0, 3e-16));
    c.value(0, "home_lon_rad", d.home_lon_rad, j.f64("home_lon_rad"), Tol::new(0.0, 3e-16));
    let m = j.nums("mag_ref_n");
    for i in 0..3 {
        c.value(0, &format!("mag_ref_n_{i}"), d.mag_ref_n[i] as f64, m[i] as f32 as f64, Tol::EXACT);
    }
    // Every model parameter has a Rust field (dt and the ISA constants included).
    let covered = 56;
    assert_eq!(j.keys().len(), covered, "estimator_params.m gained or lost a parameter: {:?}", j.keys());
    c.finish();
}

/// The params as exported (they equal the defaults, which the test above
/// checks; reading them here keeps a run's own parameters authoritative).
fn est_from_json(j: &Params) -> EstParams {
    let mut p = EstParams::DEFAULT;
    p.home_source = j.u8("home_source");
    p.home_lat_rad = j.f64("home_lat_rad");
    p.home_lon_rad = j.f64("home_lon_rad");
    p.home_alt_m = j.f32("home_alt_m");
    p.mag_ref_n = j.arr("mag_ref_n");
    p.dt = j.f32("dt");
    p
}

fn replay(run: &str) {
    let Some(dir) = set_dir("estimator", &format!("{run}_imu.csv"), REGEN) else {
        return;
    };
    let t = |s: &str| Table::load(&dir.join(format!("{run}_{s}.csv")));
    let (imu, mag, baro, gps) = (t("imu"), t("mag"), t("baro"), t("gps"));
    let (vs_want, home_want) = (t("vehicle_state"), t("home_position"));
    let p = est_from_json(&params(&dir, run));
    let n = imu.len();
    assert!(n > 1000 && vs_want.len() == n, "{run}: {} imu rows, {} state rows", n, vs_want.len());

    let mut est = Estimator::new(&p);
    let mut c = Checker::new(&format!("estimator {run}"));
    for k in 0..n {
        let i = ImuSample {
            t_us: imu.u64(k, "t_us"),
            gyro_b: imu.arr(k, "gyro_b"),
            accel_b: imu.arr(k, "accel_b"),
            gyro_raw_b: imu.arr(k, "gyro_raw_b"),
            temp_c: imu.f32(k, "temp_c"),
            clip_count: imu.u16(k, "clip_count"),
            valid: imu.bool(k, "valid"),
            instance: imu.u8(k, "instance"),
        };
        let m = MagSample {
            t_us: mag.u64(k, "t_us"),
            field_b: mag.arr(k, "field_b"),
            valid: mag.bool(k, "valid"),
            instance: mag.u8(k, "instance"),
        };
        let b = BaroSample {
            t_us: baro.u64(k, "t_us"),
            pressure_pa: baro.f32(k, "pressure_pa"),
            temp_c: baro.f32(k, "temp_c"),
            valid: baro.bool(k, "valid"),
        };
        let g = GpsFix {
            t_us: gps.u64(k, "t_us"),
            lat_rad: gps.f64(k, "lat_rad"),
            lon_rad: gps.f64(k, "lon_rad"),
            alt_m: gps.f32(k, "alt_m"),
            vel_n: gps.arr(k, "vel_n"),
            h_acc_m: gps.f32(k, "h_acc_m"),
            v_acc_m: gps.f32(k, "v_acc_m"),
            s_acc_mps: gps.f32(k, "s_acc_mps"),
            num_sats: gps.u8(k, "num_sats"),
            fix_type: gps.u8(k, "fix_type"),
            valid: gps.bool(k, "valid"),
        };
        let (vs, home) = est.step(&i, &m, &b, &g, &p, p.dt);

        let w = &vs_want;
        c.check_f64(w, k, "t_us", vs.t_us as f64, Tol::EXACT);
        c.check_arr(w, k, "q_nb", &vs.q_nb, TOL_F);
        c.check_arr(w, k, "rate_b", &vs.rate_b, TOL_BIAS);
        c.check_arr(w, k, "ang_accel_b", &vs.ang_accel_b, Tol::EXACT);
        c.check_arr(w, k, "accel_n", &vs.accel_n, TOL_ACC);
        c.check_arr(w, k, "vel_n", &vs.vel_n[..2], TOL_NAV);
        c.check_arr(w, k, "pos_n", &vs.pos_n[..2], TOL_NAV);
        c.check(w, k, "vel_n_2", vs.vel_n[2] as f64, TOL_VERT);
        c.check(w, k, "pos_n_2", vs.pos_n[2] as f64, TOL_VERT);
        c.check_arr(w, k, "gyro_bias_b", &vs.gyro_bias_b, TOL_BIAS);
        c.check(w, k, "att_valid", vs.att_valid as u8 as f64, Tol::EXACT);
        c.check(w, k, "vel_valid", vs.vel_valid as u8 as f64, Tol::EXACT);
        c.check(w, k, "pos_valid", vs.pos_valid as u8 as f64, Tol::EXACT);
        c.check(w, k, "alt_valid", vs.alt_valid as u8 as f64, Tol::EXACT);
        c.check(w, k, "att_std_rad", vs.att_std_rad as f64, TOL_F);
        c.check_arr(w, k, "pos_std_m", &vs.pos_std_m, TOL_F);
        c.check(w, k, "on_ground", vs.on_ground as u8 as f64, Tol::EXACT);

        let h = &home_want;
        c.value(k, "home.t_us", home.t_us as f64, h.f64(k, "t_us"), Tol::EXACT);
        // The params JSON holds 15-16 digits, the CSV 17: 1 ulp of f64.
        c.value(k, "home.lat_rad", home.lat_rad, h.f64(k, "lat_rad"), Tol::new(0.0, 3e-16));
        c.value(k, "home.lon_rad", home.lon_rad, h.f64(k, "lon_rad"), Tol::new(0.0, 3e-16));
        c.value(k, "home.alt_m", home.alt_m as f64, h.f32(k, "alt_m") as f64, Tol::EXACT);
        c.value(k, "home.valid", home.valid as u8 as f64, h.f64(k, "valid"), Tol::EXACT);
    }
    c.finish();
}

#[test]
fn hover_matches_model() {
    replay("hover");
}

#[test]
fn aggressive_matches_model() {
    replay("aggressive");
}
