//! Back-to-back test of the Rust rate controller against Simulink model 6
//! (`fsw_rate_ctrl`), on the vectors `test_fsw_rate_ctrl` test 8 exports to
//! `models/test-vectors/rate_ctrl/`. Skipped when they haven't been generated.

use fc_core::control::rate::RateCtrl;
use fc_msgs::{AllocationStatus, FlightMode, RateSetpoint, VehicleState};
use fc_params::RateParams;
use fc_vectors::{set_dir, Checker, Params, Table, Tol};

const REGEN: &str = "models/fsw/run_fsw_rate_ctrl_tests.m (test 8)";
/// Terms and torque: single precision; the D and FF filters divide by dt,
/// which amplifies rounding by ~1e3, hence the absolute part.
const TOL: Tol = Tol::new(2e-5, 1e-5);

fn flight_mode(t: &Table, k: usize) -> FlightMode {
    FlightMode {
        t_us: t.u64(k, "t_us"),
        mode: t.u8(k, "mode"),
        armed: t.bool(k, "armed"),
        flags: t.u16(k, "flags"),
        failsafe_reason: t.u8(k, "failsafe_reason"),
    }
}

#[test]
fn defaults_match_model_params() {
    let Some(dir) = set_dir("rate_ctrl", "random_rate_params.json", REGEN) else {
        return;
    };
    let j = Params::load(&dir.join("random_rate_params.json"));
    let d = RateParams::DEFAULT;
    let mut c = Checker::new("RateParams::DEFAULT vs rate_ctrl_params.m");
    let arr = |c: &mut Checker, name: &str, v: [f32; 3]| {
        let want = j.arr::<3>(name);
        for i in 0..3 {
            c.value(0, &format!("{name}_{i}"), v[i] as f64, want[i] as f64, Tol::EXACT);
        }
    };
    arr(&mut c, "kp", d.kp);
    arr(&mut c, "ki", d.ki);
    arr(&mut c, "kd", d.kd);
    arr(&mut c, "kff", d.kff);
    arr(&mut c, "i_limit", d.i_limit);
    for (name, v) in [
        ("dterm_lpf_hz", d.dterm_lpf_hz),
        ("ff_lpf_hz", d.ff_lpf_hz),
        ("ff_max", d.ff_max),
        ("dt", d.dt),
    ] {
        c.value(0, name, v as f64, j.f32(name) as f64, Tol::EXACT);
    }
    assert_eq!(j.keys().len(), 9, "rate_ctrl_params.m changed: {:?}", j.keys());
    c.finish();
}

#[test]
fn random_matches_model() {
    let Some(dir) = set_dir("rate_ctrl", "random_rate_sp.csv", REGEN) else {
        return;
    };
    let t = |s: &str| Table::load(&dir.join(format!("random_{s}.csv")));
    let (sp, vs, fm, al) = (t("rate_sp"), t("vehicle_state"), t("flight_mode"), t("alloc_status"));
    let (demand, status) = (t("demand"), t("status"));
    let j = Params::load(&dir.join("random_rate_params.json"));
    let p = RateParams {
        kp: j.arr("kp"),
        ki: j.arr("ki"),
        kd: j.arr("kd"),
        kff: j.arr("kff"),
        dterm_lpf_hz: j.f32("dterm_lpf_hz"),
        ff_lpf_hz: j.f32("ff_lpf_hz"),
        ff_max: j.f32("ff_max"),
        i_limit: j.arr("i_limit"),
        dt: j.f32("dt"),
    };

    let mut ctrl = RateCtrl::new();
    let mut c = Checker::new("rate controller random");
    for k in 0..sp.len() {
        let s = RateSetpoint {
            t_us: sp.u64(k, "t_us"),
            rate_b_sp: sp.arr(k, "rate_b_sp"),
            thrust: sp.f32(k, "thrust"),
        };
        let v = VehicleState {
            t_us: vs.u64(k, "t_us"),
            rate_b: vs.arr(k, "rate_b"),
            ..Default::default()
        };
        let a = AllocationStatus {
            t_us: al.u64(k, "t_us"),
            saturated: al.bools(k, "saturated"),
        };
        let (out, st) = ctrl.step(&s, &v, &flight_mode(&fm, k), &a, &p, p.dt);

        c.value(k, "demand.t_us", out.t_us as f64, demand.f64(k, "t_us"), Tol::EXACT);
        c.check_arr(&demand, k, "torque_b", &out.torque_b, TOL);
        // Passthrough; 1 ulp where the input CSV holds a double the model cast.
        c.check(&demand, k, "thrust", out.thrust as f64, Tol::new(0.0, 2.5e-7));
        c.check_arr(&status, k, "p", &st.p, TOL);
        c.check_arr(&status, k, "i", &st.i, TOL);
        c.check_arr(&status, k, "d", &st.d, TOL);
        c.check_arr(&status, k, "ff", &st.ff, TOL);
        for i in 0..3 {
            c.check(&status, k, &format!("frozen_{i}"), st.frozen[i] as u8 as f64, Tol::EXACT);
            c.check(&status, k, &format!("clamped_{i}"), st.clamped[i] as u8 as f64, Tol::EXACT);
        }
        c.check(&status, k, "active", st.active as u8 as f64, Tol::EXACT);
        c.check(&status, k, "nonfinite_count", st.nonfinite_count as f64, Tol::EXACT);
    }
    c.finish();
}
