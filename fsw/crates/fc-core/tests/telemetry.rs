//! FW-3 WP8: the telemetry schedule.

use fc_core::control_loop::CoreOutputs;
use fc_core::telemetry::{Telemetry, MODE_MIN_GAP_US, MODE_PERIOD_US, STATE_DIV, STATUS_DIV};

const STEP_US: u64 = 1_022;

/// Counts what is due over `steps` steps with constant outputs.
fn run(t: &mut Telemetry, out: &CoreOutputs, steps: u32) -> [u32; 4] {
    let mut n = [0; 4];
    for s in 0..steps {
        let d = t.due(s, u64::from(s) * STEP_US, out);
        n[0] += d.state as u32;
        n[1] += d.mode as u32;
        n[2] += d.statuses as u32;
        n[3] += d.home as u32;
    }
    n
}

#[test]
fn steady_rates() {
    let mut t = Telemetry::new();
    let n = run(&mut t, &CoreOutputs::default(), 10_000);
    assert_eq!(n[0], 10_000 / STATE_DIV);
    assert_eq!(n[2], 10_000 / STATUS_DIV);
    // 10.22 s: the first step, then every 100 ms (periods land on step
    // boundaries, so a period is 98 or 99 steps).
    let secs = 10_000.0 * STEP_US as f64 * 1e-6;
    let expect = (secs * 1e6 / MODE_PERIOD_US as f64) as u32;
    assert!(
        (expect..=expect + 1).contains(&n[1]),
        "mode {} vs {}",
        n[1],
        expect
    );
    assert_eq!(n[3], 11, "home at start and once a second");
}

#[test]
fn state_and_statuses_do_not_share_a_step() {
    let mut t = Telemetry::new();
    let out = CoreOutputs::default();
    for s in 0..1000 {
        let d = t.due(s, u64::from(s) * STEP_US, &out);
        assert!(!(d.state && d.statuses), "step {s}");
    }
}

#[test]
fn mode_change_goes_out_soon_but_not_flooding() {
    let mut t = Telemetry::new();
    let mut out = CoreOutputs::default();
    assert!(t.due(0, 0, &out).mode);
    // A change 5 ms later waits for the minimum gap.
    out.mode.armed = true;
    assert!(!t.due(1, 5_000, &out).mode);
    assert!(t.due(2, MODE_MIN_GAP_US, &out).mode);
    // Sticks and hover thrust aren't news.
    out.ml_status.sticks = [0.3; 4];
    out.ml_status.hover_thrust = 0.4;
    assert!(!t.due(3, 2 * MODE_MIN_GAP_US, &out).mode);
    // A flickering check bit: at most one per gap.
    let mut sent = 0;
    for i in 0..100u64 {
        out.ml_status.arm_checks = (i % 2) as u16;
        sent += t
            .due(4 + i as u32, 3 * MODE_MIN_GAP_US + i * 1_000, &out)
            .mode as u32;
    }
    assert!(sent <= 11, "{sent}");
}

#[test]
fn home_on_change() {
    let mut t = Telemetry::new();
    let mut out = CoreOutputs::default();
    out.home.lat_rad = f64::NAN;
    assert!(t.due(0, 0, &out).home);
    out.home.t_us = 5;
    assert!(
        !t.due(1, 1_000, &out).home,
        "NaN and t_us don't count as a change"
    );
    out.home.valid = true;
    out.home.lat_rad = 0.7;
    assert!(t.due(2, 2_000, &out).home);
}
