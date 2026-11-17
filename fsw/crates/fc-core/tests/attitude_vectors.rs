//! Back-to-back test of the Rust attitude controller against Simulink model
//! 7 (`fsw_attitude_ctrl`), on the vectors `test_fsw_attitude_ctrl` test 7
//! exports to `models/test-vectors/att_ctrl/`. Skipped when they haven't
//! been generated.

use fc_core::control::attitude::AttCtrl;
use fc_msgs::{AttitudeSetpoint, FlightMode, VehicleState};
use fc_params::AttParams;
use fc_vectors::{set_dir, Checker, Params, Table, Tol};

const REGEN: &str = "models/fsw/run_fsw_attitude_ctrl_tests.m (test 7)";
/// The README's tolerance: the gain of 20 amplifies rounding.
const TOL_RATE: Tol = Tol::new(2e-5, 1e-5);
const TOL_ERR: Tol = Tol::new(2e-6, 1e-5);

#[test]
fn defaults_match_model_params() {
    let Some(dir) = set_dir("att_ctrl", "random_att_params.json", REGEN) else {
        return;
    };
    let j = Params::load(&dir.join("random_att_params.json"));
    let p = AttParams {
        kp: j.arr("kp"),
        rate_limit: j.arr("rate_limit"),
        dt: j.f32("dt"),
    };
    assert_eq!(p, AttParams::DEFAULT, "AttParams::DEFAULT differs from att_ctrl_params.m");
    assert_eq!(j.keys().len(), 3, "att_ctrl_params.m changed: {:?}", j.keys());
}

#[test]
fn random_matches_model() {
    let Some(dir) = set_dir("att_ctrl", "random_att_sp.csv", REGEN) else {
        return;
    };
    let t = |s: &str| Table::load(&dir.join(format!("random_{s}.csv")));
    let (sp, vs, fm) = (t("att_sp"), t("vehicle_state"), t("flight_mode"));
    let (rate_w, st_w) = (t("rate_sp"), t("status"));
    let j = Params::load(&dir.join("random_att_params.json"));
    let p = AttParams {
        kp: j.arr("kp"),
        rate_limit: j.arr("rate_limit"),
        dt: j.f32("dt"),
    };
    let mut ctrl = AttCtrl::new();
    let mut c = Checker::new("attitude controller random");
    for k in 0..sp.len() {
        let s = AttitudeSetpoint {
            t_us: sp.u64(k, "t_us"),
            q_nb_sp: sp.arr(k, "q_nb_sp"),
            yaw_rate_ff: sp.f32(k, "yaw_rate_ff"),
            thrust: sp.f32(k, "thrust"),
        };
        let v = VehicleState {
            t_us: vs.u64(k, "t_us"),
            q_nb: vs.arr(k, "q_nb"),
            ..Default::default()
        };
        let m = FlightMode {
            t_us: fm.u64(k, "t_us"),
            mode: fm.u8(k, "mode"),
            armed: fm.bool(k, "armed"),
            flags: fm.u16(k, "flags"),
            failsafe_reason: fm.u8(k, "failsafe_reason"),
        };
        let (out, st) = ctrl.step(&s, &v, &m, &p);
        c.value(k, "rate_sp.t_us", out.t_us as f64, rate_w.f64(k, "t_us"), Tol::EXACT);
        c.check_arr(&rate_w, k, "rate_b_sp", &out.rate_b_sp, TOL_RATE);
        c.check(&rate_w, k, "thrust", out.thrust as f64, Tol::new(0.0, 2.5e-7));
        c.check_arr(&st_w, k, "err_b", &st.err_b, TOL_ERR);
        for i in 0..3 {
            c.check(&st_w, k, &format!("limited_{i}"), st.limited[i] as u8 as f64, Tol::EXACT);
        }
        c.check(&st_w, k, "active", st.active as u8 as f64, Tol::EXACT);
        c.check(&st_w, k, "nonfinite_count", st.nonfinite_count as f64, Tol::EXACT);
    }
    c.finish();
}
