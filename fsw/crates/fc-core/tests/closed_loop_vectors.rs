//! Whole-chain replay (FW-3 WP6): the Rust flight core as one unit
//! (`ControlLoop`: estimator → mode logic → position → attitude → rate →
//! allocation) against `harness_closed_loop`'s FSW boundary, on the vectors
//! its test 9 exports to `models/test-vectors/closed_loop/`. Open loop: the
//! recorded ICD-001 sensors, RC and battery go in, `FlightMode` and
//! `ActuatorCommand` are compared.
//!
//! The Rust schedule reproduces the harness's rate transitions (see
//! `control_loop.rs`), so this is close to exact: modes and flags must match
//! on every step, and motor commands within 0.01 outside 6 steps of a mode,
//! flag or arming change (where a 1-ulp difference can flip a threshold a
//! step earlier or later).

mod common;

use fc_core::control_loop::{ControlLoop, CoreParams};
use fc_msgs::{BaroSample, BatteryStatus, GpsFix, ImuSample, MagSample, RcInput};
use fc_vectors::{set_dir, Params, Table};

const REGEN: &str = "models/harness/run_harness_closed_loop_tests.m (test 9)";

fn replay(run: &str) {
    let Some(dir) = set_dir("closed_loop", &format!("{run}_fsw_params.json"), REGEN) else {
        return;
    };
    let t = |s: &str| Table::load(&dir.join(format!("{run}_{s}.csv")));
    let (imu, mag, baro, gps) = (t("imu"), t("mag"), t("baro"), t("gps"));
    let (rc, bat) = (t("rc"), t("battery"));
    let (fm_w, cmd_w) = (t("flight_mode"), t("actuator_cmd"));
    let j = Params::load(&dir.join(format!("{run}_fsw_params.json")));
    let params = CoreParams {
        est: common::est_params(&j.sub("est")),
        ml: common::ml_params(&j.sub("ml")),
        pos: common::pos_params(&j.sub("pos")),
        att: common::att_params(&j.sub("att")),
        rate: common::rate_params(&j.sub("rate")),
        alloc: common::alloc_params(&j.sub("alloc")),
    };
    let n_motors = params.alloc.num_motors as usize;
    let mut cl = ControlLoop::with_params(params).expect("frame gives a mixer");

    let n = imu.len().min(cmd_w.len());
    let mut mode_mismatch = Vec::new();
    // Steps near a change of mode, flags or arming (either side).
    let mut events = vec![false; n];
    let mut prev = None;
    for jj in 0..fm_w.len() {
        let key = (fm_w.u8(jj, "mode"), fm_w.u16(jj, "flags"), fm_w.bool(jj, "armed"));
        if prev.is_some_and(|p| p != key) {
            for k in (2 * jj).saturating_sub(6)..(2 * jj + 6).min(n) {
                events[k] = true;
            }
        }
        prev = Some(key);
    }
    let mut worst = (0.0f64, 0usize, 0usize);
    let mut over = 0usize;
    let mut compared = 0usize;
    // Of full motor command. Measured worst 0.005 (quad), 0.007 (hex).
    const TOL: f64 = 0.01;

    // FC_DUMP=<folder> writes the Rust commands for plotting against the model.
    let mut dump = std::env::var("FC_DUMP").ok().map(|d| {
        std::fs::File::create(format!("{d}/{run}_rust_cmd.csv")).unwrap()
    });
    for k in 0..n {
        cl.inputs.mag = MagSample {
            t_us: mag.u64(k, "t_us"),
            field_b: mag.arr(k, "field_b"),
            valid: mag.bool(k, "valid"),
            instance: mag.u8(k, "instance"),
        };
        cl.inputs.baro = BaroSample {
            t_us: baro.u64(k, "t_us"),
            pressure_pa: baro.f32(k, "pressure_pa"),
            temp_c: baro.f32(k, "temp_c"),
            valid: baro.bool(k, "valid"),
        };
        cl.inputs.gps = GpsFix {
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
        let r = (k / 2).min(rc.len() - 1);
        cl.inputs.rc = RcInput {
            t_us: rc.u64(r, "t_us"),
            channels: rc.arr(r, "channels"),
            rssi: rc.u8(r, "rssi"),
            failsafe: rc.bool(r, "failsafe"),
            valid: rc.bool(r, "valid"),
        };
        cl.inputs.battery = BatteryStatus {
            t_us: bat.u64(r, "t_us"),
            voltage_v: bat.f32(r, "voltage_v"),
            current_a: bat.f32(r, "current_a"),
            valid: bat.bool(r, "valid"),
        };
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
        let (cmd, info) = cl.step(&i, |_| {});
        if let Some(f) = dump.as_mut() {
            use std::io::Write;
            let o = cl.outputs();
            let m = &cmd.motor;
            writeln!(f, "{k},{},{},{},{},{},{},{}", cmd.armed as u8, m[0], m[1], m[2], m[3], o.mode.mode, o.mode.flags).unwrap();
        }
        if info.due.mode_logic && k / 2 < fm_w.len() {
            let jj = k / 2;
            let m = cl.outputs().mode;
            let want = (
                fm_w.u8(jj, "mode"),
                fm_w.bool(jj, "armed"),
                fm_w.u16(jj, "flags"),
                fm_w.u8(jj, "failsafe_reason"),
            );
            let got = (m.mode, m.armed, m.flags, m.failsafe_reason);
            if got != want {
                mode_mismatch.push((k, got, want));
            }
        }
        if cmd.armed != cmd_w.bool(k, "armed") {
            if !events[k] {
                mode_mismatch.push((k, (0, cmd.armed, 0, 0), (0, cmd_w.bool(k, "armed"), 0, 0)));
            }
            continue;
        }
        if events[k] {
            continue;
        }
        for m in 0..n_motors {
            let e = (cmd.motor[m] as f64 - cmd_w.f32(k, &format!("motor_{m}")) as f64).abs();
            compared += 1;
            if e > TOL {
                over += 1;
            }
            if e > worst.0 {
                worst = (e, k, m);
            }
        }
    }
    println!(
        "closed loop {run}: {n} steps, {} mode mismatches, motor worst {:.4} at step {} motor {}, {} of {} over {TOL}",
        mode_mismatch.len(),
        worst.0,
        worst.1,
        worst.2 + 1,
        over,
        compared
    );
    assert!(
        mode_mismatch.is_empty(),
        "{run}: FlightMode differs on {} steps, first {:?}",
        mode_mismatch.len(),
        mode_mismatch.first()
    );
    assert!(
        over == 0,
        "{run}: {over} of {compared} motor values differ by more than {TOL}"
    );
}

#[test]
fn quad_est_matches_model() {
    replay("quad_est");
}

#[test]
fn hex_est_matches_model() {
    replay("hex_est");
}
