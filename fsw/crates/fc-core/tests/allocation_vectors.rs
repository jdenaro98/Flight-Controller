//! Back-to-back test of the Rust allocation against Simulink model 9
//! (`fsw_allocation`), on the vectors `test_fsw_allocation` test 8 exports
//! to `models/test-vectors/alloc/`. Skipped when they haven't been generated.

mod common;

use fc_core::allocation::{Allocation, Mixer};
use fc_msgs::{FlightMode, TorqueThrustDemand};
use fc_params::AllocParams;
use fc_vectors::{set_dir, Checker, Params, Table, Tol};

const REGEN: &str = "models/fsw/run_fsw_allocation_tests.m (test 8)";
const TOL: Tol = Tol::new(2e-6, 1e-5);

#[test]
fn defaults_and_init_match_model() {
    let Some(dir) = set_dir("alloc", "random_alloc_params.json", REGEN) else {
        return;
    };
    let j = Params::load(&dir.join("random_alloc_params.json"));
    let p = common::alloc_params(&j);
    assert_eq!(p, AllocParams::QUAD_X_7IN, "AllocParams::QUAD_X_7IN differs from alloc_params.m");
    let want = common::mixer(&j);
    let got = Mixer::new(&p).expect("quad-X gives a mixer");
    let mut c = Checker::new("Mixer::new vs alloc_init.m");
    for r in 0..4 {
        for i in 0..8 {
            c.value(0, &format!("B_{r}_{i}"), got.b[r][i] as f64, want.b[r][i] as f64, Tol::new(1e-7, 1e-6));
            c.value(0, &format!("M_{i}_{r}"), got.m[i][r] as f64, want.m[i][r] as f64, Tol::new(1e-7, 1e-6));
        }
    }
    c.value(0, "tn_min", got.tn_min as f64, want.tn_min as f64, Tol::EXACT);
    c.finish();
}

#[test]
fn random_matches_model() {
    let Some(dir) = set_dir("alloc", "random_demand.csv", REGEN) else {
        return;
    };
    let t = |s: &str| Table::load(&dir.join(format!("random_{s}.csv")));
    let (dem, fm) = (t("demand"), t("flight_mode"));
    let (cmd_w, st_w, log_w) = (t("actuator_cmd"), t("alloc_status"), t("log"));
    let j = Params::load(&dir.join("random_alloc_params.json"));
    let p = common::alloc_params(&j);
    let mut alloc = Allocation::new(common::mixer(&j));
    let mut c = Checker::new("allocation random");
    for k in 0..dem.len() {
        let d = TorqueThrustDemand {
            t_us: dem.u64(k, "t_us"),
            torque_b: dem.arr(k, "torque_b"),
            thrust: dem.f32(k, "thrust"),
        };
        let m = FlightMode {
            t_us: fm.u64(k, "t_us"),
            mode: fm.u8(k, "mode"),
            armed: fm.bool(k, "armed"),
            flags: fm.u16(k, "flags"),
            failsafe_reason: fm.u8(k, "failsafe_reason"),
        };
        let (cmd, st, log) = alloc.step(&d, &m, &p);
        c.value(k, "cmd.t_us", cmd.t_us as f64, cmd_w.f64(k, "t_us"), Tol::EXACT);
        c.check_arr(&cmd_w, k, "motor", &cmd.motor, TOL);
        c.check(&cmd_w, k, "num_motors", cmd.num_motors as f64, Tol::EXACT);
        c.check(&cmd_w, k, "armed", cmd.armed as u8 as f64, Tol::EXACT);
        for i in 0..4 {
            c.check(&st_w, k, &format!("saturated_{i}"), st.saturated[i] as u8 as f64, Tol::EXACT);
        }
        c.check_arr(&log_w, k, "thrust_norm", &log.thrust_norm, TOL);
        c.check_arr(&log_w, k, "achieved", &log.achieved, TOL);
        c.check(&log_w, k, "rp_scale", log.rp_scale as f64, TOL);
        c.check(&log_w, k, "yaw_scale", log.yaw_scale as f64, TOL);
        c.check(&log_w, k, "thrust_shift", log.thrust_shift as f64, TOL);
        c.check(&log_w, k, "airmode", log.airmode as u8 as f64, Tol::EXACT);
        c.check(&log_w, k, "active", log.active as u8 as f64, Tol::EXACT);
        c.check(&log_w, k, "nonfinite_count", log.nonfinite_count as f64, Tol::EXACT);
    }
    c.finish();
}

/// The same code builds a hex-X mixer with no edits (model 9's
/// hardware-agnostic check): every column of B·M is a unit vector.
#[test]
fn hex_x_mixer_inverts() {
    let a = 0.11f64 * std::f64::consts::SQRT_2;
    let ang = [90.0f64, -90.0, -30.0, 150.0, 30.0, -150.0];
    let dir = [-1.0, 1.0, -1.0, 1.0, 1.0, -1.0];
    let mut p = AllocParams::QUAD_X_7IN;
    p.num_motors = 6;
    for i in 0..6 {
        let r = ang[i].to_radians();
        p.motor_pos_b[i] = [(a * r.cos()) as f32, (a * r.sin()) as f32, 0.0];
        p.motor_axis_b[i] = [0.0, 0.0, -1.0];
        p.motor_dir[i] = dir[i];
    }
    let mx = Mixer::new(&p).expect("hex-X gives a mixer");
    for r in 0..4 {
        for c in 0..4 {
            let v: f32 = (0..8).map(|i| mx.b[r][i] * mx.m[i][c]).sum();
            let want = if r == c { 1.0 } else { 0.0 };
            assert!((v - want).abs() < 1e-5, "B·M[{r}][{c}] = {v}");
        }
    }
    assert!((mx.b[0][0] - 1.0 / 6.0).abs() < 1e-6);
}
