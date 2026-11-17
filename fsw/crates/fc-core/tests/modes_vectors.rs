//! Back-to-back test of the Rust mode logic against Simulink model 10
//! (`fsw_mode_logic`), on the vectors `test_fsw_mode_logic` test 9 exports
//! to `models/test-vectors/mode_logic/`. Skipped when they haven't been
//! generated. Modes, flags, check bits and failsafe reasons must match on
//! every step.

mod common;

use fc_core::modes::ModeLogic;
use fc_msgs::{BatteryStatus, RcInput, TorqueThrustDemand, VehicleState};
use fc_params::MlParams;
use fc_vectors::{set_dir, Checker, Params, Table, Tol};

const REGEN: &str = "models/fsw/run_fsw_mode_logic_tests.m (test 9)";
const TOL: Tol = Tol::new(2e-6, 1e-5);

#[test]
fn defaults_match_model_params() {
    let Some(dir) = set_dir("mode_logic", "random_ml_params.json", REGEN) else {
        return;
    };
    let j = Params::load(&dir.join("random_ml_params.json"));
    let mut p = common::ml_params(&j);
    // The vectors run ACRO on the low switch position; everything else is
    // the default.
    assert_eq!(p.mode_slots, [1, 3, 4]);
    p.mode_slots = MlParams::DEFAULT.mode_slots;
    assert_eq!(p, MlParams::DEFAULT, "MlParams::DEFAULT differs from mode_logic_params.m");
    assert_eq!(j.keys().len(), 55, "mode_logic_params.m changed: {:?}", j.keys());
}

#[test]
fn random_matches_model() {
    let Some(dir) = set_dir("mode_logic", "random_rc.csv", REGEN) else {
        return;
    };
    let t = |s: &str| Table::load(&dir.join(format!("random_{s}.csv")));
    let (rc, vs, bat, dem) = (t("rc"), t("vehicle_state"), t("battery"), t("demand_prev"));
    let (fm_w, pos_w, att_w, rate_w, st_w) =
        (t("flight_mode"), t("pos_sp"), t("att_sp"), t("rate_sp"), t("status"));
    let ml = common::ml_params(&Params::load(&dir.join("random_ml_params.json")));
    let mut logic = ModeLogic::new(&ml);
    let mut c = Checker::new("mode logic random");
    let ex = Tol::EXACT;
    for k in 0..rc.len() {
        let r = RcInput {
            t_us: rc.u64(k, "t_us"),
            channels: rc.arr(k, "channels"),
            rssi: rc.u8(k, "rssi"),
            failsafe: rc.bool(k, "failsafe"),
            valid: rc.bool(k, "valid"),
        };
        let v = VehicleState {
            t_us: vs.u64(k, "t_us"),
            q_nb: vs.arr(k, "q_nb"),
            rate_b: vs.arr(k, "rate_b"),
            accel_n: vs.arr(k, "accel_n"),
            vel_n: vs.arr(k, "vel_n"),
            pos_n: vs.arr(k, "pos_n"),
            att_valid: vs.bool(k, "att_valid"),
            vel_valid: vs.bool(k, "vel_valid"),
            pos_valid: vs.bool(k, "pos_valid"),
            alt_valid: vs.bool(k, "alt_valid"),
            ..Default::default()
        };
        let b = BatteryStatus {
            t_us: bat.u64(k, "t_us"),
            voltage_v: bat.f32(k, "voltage_v"),
            current_a: bat.f32(k, "current_a"),
            valid: bat.bool(k, "valid"),
        };
        let d = TorqueThrustDemand {
            t_us: dem.u64(k, "t_us"),
            torque_b: dem.arr(k, "torque_b"),
            thrust: dem.f32(k, "thrust"),
        };
        let o = logic.step(&r, &v, &b, &d, &ml, ml.dt);

        c.check(&fm_w, k, "mode", o.mode.mode as f64, ex);
        c.check(&fm_w, k, "armed", o.mode.armed as u8 as f64, ex);
        c.check(&fm_w, k, "flags", o.mode.flags as f64, ex);
        c.check(&fm_w, k, "failsafe_reason", o.mode.failsafe_reason as f64, ex);

        c.check_arr(&pos_w, k, "pos_n", &o.pos_sp.pos_n, TOL);
        c.check_arr(&pos_w, k, "vel_n", &o.pos_sp.vel_n, TOL);
        c.check_arr(&pos_w, k, "accel_n", &o.pos_sp.accel_n, TOL);
        c.check(&pos_w, k, "yaw_rad", o.pos_sp.yaw_rad as f64, TOL);
        c.check(&pos_w, k, "yaw_rate", o.pos_sp.yaw_rate as f64, TOL);
        c.check(&pos_w, k, "hover_thrust", o.pos_sp.hover_thrust as f64, TOL);

        c.check_arr(&att_w, k, "q_nb_sp", &o.att_sp.q_nb_sp, TOL);
        c.value(k, "att_sp.yaw_rate_ff", o.att_sp.yaw_rate_ff as f64, att_w.f32(k, "yaw_rate_ff") as f64, TOL);
        c.value(k, "att_sp.thrust", o.att_sp.thrust as f64, att_w.f32(k, "thrust") as f64, TOL);
        c.check_arr(&rate_w, k, "rate_b_sp", &o.rate_sp.rate_b_sp, TOL);
        c.value(k, "rate_sp.thrust", o.rate_sp.thrust as f64, rate_w.f32(k, "thrust") as f64, TOL);

        let s = &o.status;
        c.check(&st_w, k, "mode_requested", s.mode_requested as f64, ex);
        c.check(&st_w, k, "rc_ok", s.rc_ok as u8 as f64, ex);
        c.check(&st_w, k, "rc_lost", s.rc_lost as u8 as f64, ex);
        c.check(&st_w, k, "arm_checks", s.arm_checks as f64, ex);
        c.check(&st_w, k, "landed", s.landed as u8 as f64, ex);
        c.check(&st_w, k, "batt_v_cell", s.batt_v_cell as f64, TOL);
        c.check(&st_w, k, "batt_low", s.batt_low as u8 as f64, ex);
        c.check(&st_w, k, "batt_crit", s.batt_crit as u8 as f64, ex);
        c.value(k, "status.hover_thrust", s.hover_thrust as f64, st_w.f32(k, "hover_thrust") as f64, TOL);
        c.check(&st_w, k, "xy_hold", s.xy_hold as u8 as f64, ex);
        c.check(&st_w, k, "z_hold", s.z_hold as u8 as f64, ex);
        c.check(&st_w, k, "rtl_phase", s.rtl_phase as f64, ex);
        c.check_arr(&st_w, k, "sticks", &s.sticks, TOL);
        c.check(&st_w, k, "nonfinite_count", s.nonfinite_count as f64, ex);
    }
    c.finish();
}
