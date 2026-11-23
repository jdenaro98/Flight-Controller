//! The C interface (`include/fc_sil.h`) on the whole-chain vectors: the
//! recorded CSV rows go into `fc_sil_step` as they are (the array layouts
//! are the CSV column orders), and `FlightMode` / `ActuatorCommand` come out
//! as `harness_closed_loop` recorded them, to the tolerances of fc-core's
//! `closed_loop_vectors.rs`. This is what the Simulink SIL block calls, so
//! a layout slip shows up here, not as a crashed flight in MATLAB.

use fc_core::control_loop::Due;
use fc_sil::*;
use fc_vectors::{set_dir, Table};
use std::ffi::CString;

const REGEN: &str = "models/harness/run_harness_closed_loop_tests.m (test 9)";

fn replay(run: &str) {
    let Some(dir) = set_dir("closed_loop", &format!("{run}_fsw_params.json"), REGEN) else {
        return;
    };
    let t = |s: &str| Table::load(&dir.join(format!("{run}_{s}.csv")));
    let (imu, mag, baro, gps) = (t("imu"), t("mag"), t("baro"), t("gps"));
    let (rc, bat) = (t("rc"), t("battery"));
    let (fm_w, cmd_w) = (t("flight_mode"), t("actuator_cmd"));
    for (tab, len) in [(&imu, IMU_LEN), (&mag, MAG_LEN), (&baro, BARO_LEN), (&rc, RC_LEN)] {
        assert_eq!(tab.columns().len(), len, "{}", tab.name());
    }
    assert_eq!(bat.columns().len(), BATTERY_LEN);
    assert_eq!(cmd_w.columns().len(), CMD_LEN);
    assert_eq!(fm_w.columns().len(), MODE_LEN);
    assert_eq!(gps.columns().len(), 13);

    let path = CString::new(dir.join(format!("{run}_fsw_params.json")).to_str().unwrap()).unwrap();
    let h = unsafe { fc_sil_create(path.as_ptr()) };
    assert!(!h.is_null(), "fc_sil_create failed");
    let n_motors = cmd_w.u8(0, "num_motors") as usize;

    // Steps near a change of mode, flags or arming are skipped for motors.
    let n = imu.len().min(cmd_w.len());
    let mut events = vec![false; n];
    let mut prev = None;
    for j in 0..fm_w.len() {
        let key = (fm_w.u8(j, "mode"), fm_w.u16(j, "flags"), fm_w.bool(j, "armed"));
        if prev.is_some_and(|p| p != key) {
            for e in events.iter_mut().take((2 * j + 6).min(n)).skip((2 * j).saturating_sub(6)) {
                *e = true;
            }
        }
        prev = Some(key);
    }
    const TOL: f64 = 0.01;
    let (mut mode_bad, mut over, mut worst) = (0usize, 0usize, 0.0f64);
    let mut g = [0.0f64; GPS_LEN];
    let (mut cmd, mut mode) = ([0.0f64; CMD_LEN], [0.0f64; MODE_LEN]);
    for k in 0..n {
        g[..13].copy_from_slice(gps.row(k));
        let r = (k / 2).min(rc.len() - 1);
        let ret = unsafe {
            fc_sil_step(
                h,
                imu.row(k).as_ptr(),
                mag.row(k).as_ptr(),
                baro.row(k).as_ptr(),
                g.as_ptr(),
                rc.row(r).as_ptr(),
                bat.row(r).as_ptr(),
                cmd.as_mut_ptr(),
                mode.as_mut_ptr(),
            )
        };
        assert_eq!(ret, 0);
        assert_eq!(cmd[0], imu.row(k)[0], "command time stamp");
        assert_eq!(cmd[9] as usize, n_motors);
        if Due::at(k as u32).mode_logic && k / 2 < fm_w.len() {
            // t_us is the mode step's own, so compare the rest.
            if mode[1..] != fm_w.row(k / 2)[1..] {
                mode_bad += 1;
            }
        }
        if events[k] || cmd[10] != cmd_w.row(k)[10] {
            continue;
        }
        for m in 0..n_motors {
            let e = (cmd[1 + m] - cmd_w.row(k)[1 + m]).abs();
            over += (e > TOL) as usize;
            worst = worst.max(e);
        }
    }
    unsafe { fc_sil_destroy(h) };
    println!("C ABI {run}: {n} steps, {mode_bad} mode mismatches, motor worst {worst:.4}");
    assert_eq!(mode_bad, 0, "{run}: FlightMode differs");
    assert_eq!(over, 0, "{run}: motors differ by more than {TOL}");
}

#[test]
fn quad_est_through_c_abi() {
    replay("quad_est");
}

#[test]
fn hex_est_through_c_abi() {
    replay("hex_est");
}

#[test]
fn bad_params_give_null() {
    let p = CString::new("/nonexistent/fsw_params.json").unwrap();
    assert!(unsafe { fc_sil_create(p.as_ptr()) }.is_null());
    assert_eq!(
        unsafe {
            fc_sil_step(
                std::ptr::null_mut(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            )
        },
        -1
    );
}
