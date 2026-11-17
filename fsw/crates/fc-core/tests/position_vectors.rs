//! Back-to-back test of the Rust position controller against Simulink model
//! 8 (`fsw_pos_ctrl`), on the vectors `test_fsw_pos_ctrl` test 7 exports to
//! `models/test-vectors/pos_ctrl/`. Skipped when they haven't been generated.

mod common;

use fc_core::control::position::PosCtrl;
use fc_msgs::{FlightMode, PositionSetpoint, VehicleState};
use fc_params::PosParams;
use fc_vectors::{set_dir, Checker, Params, Table, Tol};

const REGEN: &str = "models/fsw/run_fsw_pos_ctrl_tests.m (test 7)";
const TOL: Tol = Tol::new(1e-5, 1e-5);

#[test]
fn defaults_match_model_params() {
    let Some(dir) = set_dir("pos_ctrl", "random_pos_params.json", REGEN) else {
        return;
    };
    let j = Params::load(&dir.join("random_pos_params.json"));
    assert_eq!(common::pos_params(&j), PosParams::DEFAULT, "PosParams::DEFAULT differs from pos_ctrl_params.m");
    assert_eq!(j.keys().len(), 17, "pos_ctrl_params.m changed: {:?}", j.keys());
}

#[test]
fn random_matches_model() {
    let Some(dir) = set_dir("pos_ctrl", "random_pos_sp.csv", REGEN) else {
        return;
    };
    let t = |s: &str| Table::load(&dir.join(format!("random_{s}.csv")));
    let (sp, vs, fm) = (t("pos_sp"), t("vehicle_state"), t("flight_mode"));
    let (att_w, st_w) = (t("att_sp"), t("status"));
    let p = common::pos_params(&Params::load(&dir.join("random_pos_params.json")));
    let mut ctrl = PosCtrl::new();
    let mut c = Checker::new("position controller random");
    for k in 0..sp.len() {
        let s = PositionSetpoint {
            t_us: sp.u64(k, "t_us"),
            pos_n: sp.arr(k, "pos_n"),
            vel_n: sp.arr(k, "vel_n"),
            accel_n: sp.arr(k, "accel_n"),
            yaw_rad: sp.f32(k, "yaw_rad"),
            yaw_rate: sp.f32(k, "yaw_rate"),
            hover_thrust: sp.f32(k, "hover_thrust"),
        };
        let v = VehicleState {
            t_us: vs.u64(k, "t_us"),
            q_nb: vs.arr(k, "q_nb"),
            pos_n: vs.arr(k, "pos_n"),
            vel_n: vs.arr(k, "vel_n"),
            accel_n: vs.arr(k, "accel_n"),
            pos_valid: vs.bool(k, "pos_valid"),
            vel_valid: vs.bool(k, "vel_valid"),
            alt_valid: vs.bool(k, "alt_valid"),
            ..Default::default()
        };
        let m = FlightMode {
            t_us: fm.u64(k, "t_us"),
            mode: fm.u8(k, "mode"),
            armed: fm.bool(k, "armed"),
            flags: fm.u16(k, "flags"),
            failsafe_reason: fm.u8(k, "failsafe_reason"),
        };
        let (out, st) = ctrl.step(&s, &v, &m, &p, p.dt);
        c.value(k, "att_sp.t_us", out.t_us as f64, att_w.f64(k, "t_us"), Tol::EXACT);
        c.check_arr(&att_w, k, "q_nb_sp", &out.q_nb_sp, TOL);
        c.check(&att_w, k, "yaw_rate_ff", out.yaw_rate_ff as f64, TOL);
        c.check(&att_w, k, "thrust", out.thrust as f64, TOL);
        c.check_arr(&st_w, k, "vel_sp", &st.vel_sp, TOL);
        c.check_arr(&st_w, k, "acc_sp", &st.acc_sp, TOL);
        c.check_arr(&st_w, k, "integ", &st.integ, TOL);
        for (name, v) in [
            ("pos_ctrl", st.pos_ctrl),
            ("vel_limited", st.vel_limited),
            ("acc_limited", st.acc_limited),
            ("frozen", st.frozen),
            ("degraded", st.degraded),
        ] {
            for i in 0..3 {
                c.check(&st_w, k, &format!("{name}_{i}"), v[i] as u8 as f64, Tol::EXACT);
            }
        }
        c.check(&st_w, k, "tilt_rad", st.tilt_rad as f64, TOL);
        c.check(&st_w, k, "active", st.active as u8 as f64, Tol::EXACT);
        c.check(&st_w, k, "nonfinite_count", st.nonfinite_count as f64, Tol::EXACT);
    }
    c.finish();
}
