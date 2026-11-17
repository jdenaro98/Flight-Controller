//! Host tests for the control-loop schedule and step clock (FW-2 WP1).

use fc_core::control_loop::{
    ControlLoop, Due, Stage, StepClock, DT_MAX_US, DT_MIN_US, NOMINAL_DT_S, POSITION_DIV,
};
use fc_msgs::ImuSample;

fn imu(t_us: u64) -> ImuSample {
    ImuSample {
        t_us,
        valid: true,
        ..Default::default()
    }
}

#[test]
fn stage_rates_over_one_second() {
    let mut counts = [0u32; 6];
    for step in 0..1000 {
        let due = Due::at(step);
        for (i, s) in Stage::ALL.iter().enumerate() {
            counts[i] += u32::from(due.runs(*s));
        }
    }
    // Estimator, mode logic, position, attitude, rate, allocation.
    assert_eq!(counts, [1000, 500, 50, 500, 1000, 1000]);
}

#[test]
fn position_runs_on_a_mode_logic_step() {
    // Same step as mode logic, as in Simulink: ALT_HOLD's velocity setpoint
    // is the measured velocity mode logic saw.
    for step in 0..10 * POSITION_DIV {
        let d = Due::at(step);
        assert!(!d.position || d.mode_logic, "step {step}");
        assert_eq!(d.mode_logic, d.attitude);
    }
    assert!(Due::at(0).position, "first step runs everything");
    assert!(!Due::at(1).position);
}

#[test]
fn stages_run_in_order_and_mark_once_each() {
    let mut cl = ControlLoop::new(4);
    let mut seen = Vec::new();
    cl.step(&imu(1_000), |s| seen.push(s)); // step 0: everything
    assert_eq!(
        seen,
        [
            Stage::Estimator,
            Stage::ModeLogic,
            Stage::Position,
            Stage::Attitude,
            Stage::Rate,
            Stage::Allocation
        ]
    );
    seen.clear();
    cl.step(&imu(2_000), |s| seen.push(s)); // step 1: odd, 1 kHz stages only
    assert_eq!(seen, [Stage::Estimator, Stage::Rate, Stage::Allocation]);
}

#[test]
fn command_is_disarmed_in_fw2() {
    let mut cl = ControlLoop::new(4);
    for k in 0..50u64 {
        let (cmd, info) = cl.step(&imu(1_000 + k * 1_022), |_| {});
        assert!(!cmd.armed);
        assert_eq!(cmd.motor, [0.0; 8]);
        assert_eq!(cmd.num_motors, 4);
        assert_eq!(cmd.t_us, 1_000 + k * 1_022);
        assert_eq!(info.step, k as u32);
    }
    let off = cl.imu_timeout(99_000);
    assert!(!off.armed);
    assert_eq!(off.t_us, 99_000);
}

#[test]
fn dt_follows_the_sample_times() {
    let mut c = StepClock::new();
    let first = c.dt(10_000);
    assert!(!first.measured);
    assert_eq!(first.s, NOMINAL_DT_S);
    let d = c.dt(11_022); // the ICM's real period
    assert!(d.measured);
    assert!((d.s - 1.022e-3).abs() < 1e-9);
}

#[test]
fn dt_rejects_gaps_backwards_time_and_duplicates() {
    let mut c = StepClock::new();
    c.dt(100_000);
    for t in [
        100_000 + DT_MAX_US + 1, // gap
        100_000,                 // backwards
        100_000,                 // duplicate (0 µs)
        100_000 + DT_MIN_US - 1, // too short
    ] {
        let d = c.dt(t);
        assert!(!d.measured, "t {t}");
        assert_eq!(d.s, NOMINAL_DT_S);
    }
    // Recovers on the next good pair.
    let base = 100_000 + DT_MIN_US - 1;
    assert!(c.dt(base + 1_000).measured);
    // Bounds are inclusive.
    assert!(c.dt(base + 1_000 + DT_MAX_US).measured);
    assert!(c.dt(base + 1_000 + DT_MAX_US + DT_MIN_US).measured);
}

#[test]
fn imu_timeout_makes_the_next_dt_nominal_and_keeps_the_schedule() {
    let mut cl = ControlLoop::new(4);
    cl.step(&imu(1_000), |_| {});
    cl.step(&imu(2_000), |_| {});
    cl.imu_timeout(6_000);
    let (_, info) = cl.step(&imu(7_000), |_| {});
    assert!(!info.dt.measured);
    assert_eq!(info.step, 2, "a timeout doesn't count as a step");
    let (_, info) = cl.step(&imu(8_000), |_| {});
    assert!(info.dt.measured);
}
