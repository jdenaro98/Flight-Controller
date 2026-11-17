//! Host tests for the control-loop monitor (FW-2 WP1).

use fc_platform::loop_monitor::LoopMonitor;

const HZ: u32 = 520_000_000;
const C_PER_US: u32 = 520;

#[test]
fn counts_overruns_misses_and_dt_rejects() {
    let mut m = LoopMonitor::new(HZ, 200);
    m.status(0); // starts the window
    assert!(!m.step(10 * C_PER_US, Some(20 * C_PER_US), 0, false));
    // exactly the budget: not an overrun
    assert!(!m.step(200 * C_PER_US, None, 2, true));
    assert!(m.step(201 * C_PER_US, Some(15 * C_PER_US), 0, true));
    m.imu_timeout();
    let s = m.status(1_000_000);
    assert_eq!(s.steps, 3);
    assert_eq!(s.missed, 2);
    assert_eq!(s.overruns, 1);
    assert_eq!(s.imu_timeouts, 1);
    assert_eq!(s.dt_rejects, 1);
    assert!((s.step_max_us - 201.0).abs() < 0.01);
    assert!((s.step_mean_us - 137.0).abs() < 0.01);
    assert!((s.latency_max_us - 20.0).abs() < 0.01);
    assert!((s.rate_hz - 3.0).abs() < 1e-4);
}

#[test]
fn window_resets_but_counters_and_run_max_carry_on() {
    let mut m = LoopMonitor::new(HZ, 200);
    m.status(0);
    m.step(300 * C_PER_US, None, 0, true);
    m.status(1_000_000);
    for _ in 0..978 {
        m.step(5 * C_PER_US, None, 0, true);
    }
    let s = m.status(2_000_000);
    assert_eq!(s.steps, 979);
    assert_eq!(s.overruns, 1);
    assert!((s.step_max_us - 5.0).abs() < 0.01, "window max reset");
    assert!((s.run_step_max_us - 300.0).abs() < 0.01, "run max kept");
    assert!((s.rate_hz - 978.0).abs() < 0.01);
    assert_eq!(s.latency_max_us, 0.0, "no latency samples this window");
}

#[test]
fn first_status_has_no_rate_and_stage_times_reset() {
    let mut m = LoopMonitor::new(HZ, 200);
    m.step(C_PER_US, None, 0, true);
    m.stage(0, 3 * C_PER_US);
    m.stage(0, 7 * C_PER_US);
    m.stage(5, 2 * C_PER_US);
    m.stage(99, 1); // out of range: ignored
    let st = m.stage_max_us();
    assert!((st[0] - 7.0).abs() < 0.01 && (st[5] - 2.0).abs() < 0.01);
    let s = m.status(5_000);
    assert_eq!(s.rate_hz, 0.0);
    assert!(
        (s.stage_max_us[0] - 7.0).abs() < 0.01,
        "reported before the reset"
    );
    assert_eq!(m.stage_max_us(), [0.0; 6]);
}
