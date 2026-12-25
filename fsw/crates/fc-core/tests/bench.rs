//! Host tests for the bench arming gate (FW-2 WP4): every arm condition,
//! every disarm path, and both bench outputs.

use fc_core::bench::{BenchArming, BenchConfig, LinkCommand};
use fc_msgs::{ActuatorCommand, BenchEvent, BenchState, MotorTest, RcInput};

/// The NUCLEO bench map: AETR, throttle on 3, arm on 5.
const RC_MAP: [u8; 7] = [1, 2, 4, 3, 5, 6, 7];
const THR: usize = 2;
const ARM: usize = 4;
const MS: u64 = 1_000;

fn gate() -> BenchArming {
    BenchArming::new(BenchConfig::new(&RC_MAP, 4))
}

fn rc(t_us: u64, throttle: f32, arm: f32) -> RcInput {
    let mut channels = [0.0; 16];
    channels[THR] = throttle;
    channels[ARM] = arm;
    RcInput {
        t_us,
        channels,
        rssi: 100,
        failsafe: false,
        valid: true,
    }
}

/// Runs steps 1 ms apart with fresh RC, keeping the clock.
struct Bench {
    g: BenchArming,
    t: u64,
}

impl Bench {
    fn new() -> Self {
        Self { g: gate(), t: 0 }
    }

    fn step(&mut self, throttle: f32, arm: f32) -> ActuatorCommand {
        self.t += MS;
        let r = rc(self.t, throttle, arm);
        self.g.step(self.t, Some(&r), false)
    }

    fn step_rc(&mut self, r: Option<RcInput>, overrun: bool) -> ActuatorCommand {
        self.t += MS;
        self.g.step(self.t, r.as_ref(), overrun)
    }

    fn link(&mut self, c: LinkCommand) {
        self.g.link(c, self.t);
    }

    fn ack(&mut self) {
        self.link(LinkCommand::PropsOffAck);
    }

    /// Switch off, then on, throttle low.
    fn flip_on(&mut self) -> ActuatorCommand {
        self.step(0.0, -1.0);
        self.step(0.0, 1.0)
    }

    fn arm(&mut self) {
        self.ack();
        self.flip_on();
        assert!(self.g.armed(), "should have armed");
    }

    fn event(&mut self) -> Option<BenchEvent> {
        self.g.take_event()
    }
}

fn test(motor: u8, value: f32, duration_ms: u16) -> LinkCommand {
    LinkCommand::MotorTest(MotorTest {
        motor,
        value,
        duration_ms,
    })
}

fn all_off(cmd: &ActuatorCommand) -> bool {
    !cmd.armed && cmd.motor.iter().all(|&m| m == 0.0)
}

#[test]
fn starts_disarmed_and_config_follows_rc_map() {
    let mut b = Bench::new();
    assert_eq!(b.g.config().throttle_ch, Some(THR));
    assert_eq!(b.g.config().arm_ch, Some(ARM));
    assert_eq!(b.g.state(), BenchState::Disarmed);
    let cmd = b.step(0.0, -1.0);
    assert!(all_off(&cmd));
    assert_eq!(cmd.num_motors, 4);
    assert_eq!(b.event(), None);
}

#[test]
fn arms_on_rising_edge_with_all_conditions() {
    let mut b = Bench::new();
    b.ack();
    assert_eq!(b.event(), Some(BenchEvent::PropsOffAck));
    b.step(0.0, -1.0);
    assert!(!b.g.armed());
    let cmd = b.step(0.0, 1.0);
    assert!(b.g.armed());
    assert_eq!(b.event(), Some(BenchEvent::Armed));
    assert!(cmd.armed, "armed on the same step");
    assert_eq!(&cmd.motor[..4], &[0.0; 4], "at idle with the stick low");
    assert_eq!(b.g.state(), BenchState::Passthrough);
}

#[test]
fn switch_on_at_boot_must_go_off_first() {
    let mut b = Bench::new();
    b.ack();
    for _ in 0..10 {
        b.step(0.0, 1.0);
    }
    assert!(!b.g.armed(), "no edge seen");
    b.step(0.0, -1.0);
    b.step(0.0, 1.0);
    assert!(b.g.armed());
}

#[test]
fn middle_switch_position_is_neither() {
    let mut b = Bench::new();
    b.ack();
    b.step(0.0, 0.0);
    b.step(0.0, 1.0);
    assert!(!b.g.armed(), "never seen off");
    b.step(0.0, -1.0);
    b.step(0.0, 0.0);
    b.step(0.0, 1.0);
    assert!(b.g.armed(), "off, middle, on is still an edge");
    b.step(0.0, 0.0);
    assert!(!b.g.armed(), "leaving the on position disarms");
    assert_eq!(b.event(), Some(BenchEvent::DisarmedSwitch));
}

#[test]
fn refuses_without_props_off_ack_and_needs_a_new_edge() {
    let mut b = Bench::new();
    b.flip_on();
    assert!(!b.g.armed());
    assert_eq!(b.event(), Some(BenchEvent::ArmRefusedPropsOff));
    // Ack arrives while the switch is still on: no arming by itself.
    b.ack();
    for _ in 0..10 {
        b.step(0.0, 1.0);
    }
    assert!(!b.g.armed());
    b.flip_on();
    assert!(b.g.armed());
}

#[test]
fn refuses_with_throttle_up() {
    let mut b = Bench::new();
    b.ack();
    b.step(0.3, -1.0);
    b.step(0.3, 1.0);
    assert!(!b.g.armed());
    assert_eq!(b.event(), Some(BenchEvent::ArmRefusedThrottle));
    b.step(0.0, 1.0);
    assert!(!b.g.armed(), "lowering the stick isn't an edge");
    // Just under the limit is fine.
    b.step(0.04, -1.0);
    b.step(0.04, 1.0);
    assert!(b.g.armed());
}

#[test]
fn rc_must_be_usable_to_arm() {
    let mut b = Bench::new();
    b.t = 1_000 * MS;
    b.ack();
    b.step(0.0, -1.0);
    // Switch on but invalid, failsafe, or stale: not an "on".
    let t = b.t;
    for r in [
        RcInput {
            valid: false,
            ..rc(t + MS, 0.0, 1.0)
        },
        RcInput {
            failsafe: true,
            ..rc(t + 2 * MS, 0.0, 1.0)
        },
        rc(t + 3 * MS - 300 * MS, 0.0, 1.0), // stale: 300 ms old
    ] {
        b.step_rc(Some(r), false);
        assert!(!b.g.armed());
    }
    b.step_rc(None, false);
    assert!(!b.g.armed());
    assert_eq!(
        b.event(),
        Some(BenchEvent::PropsOffAck),
        "no arm attempt seen"
    );
    // The switch was off before the outage, so the first good "on" arms.
    b.step(0.0, 1.0);
    assert!(b.g.armed());
}

#[test]
fn rc_loss_disarms_and_recovery_with_switch_on_does_not_rearm() {
    let mut b = Bench::new();
    b.arm();
    b.step(0.5, 1.0);
    let t = b.t;
    let cmd = b.step_rc(
        Some(RcInput {
            valid: false,
            ..rc(t + MS, 0.5, 1.0)
        }),
        false,
    );
    assert!(all_off(&cmd), "off on the same step");
    assert_eq!(b.event(), Some(BenchEvent::DisarmedRcLost));
    for _ in 0..5 {
        b.step(0.0, 1.0);
    }
    assert!(!b.g.armed());
    b.flip_on();
    assert!(b.g.armed());
}

#[test]
fn failsafe_and_stale_rc_disarm() {
    let mut b = Bench::new();
    b.arm();
    let t = b.t;
    b.step_rc(
        Some(RcInput {
            failsafe: true,
            ..rc(t + MS, 0.0, 1.0)
        }),
        false,
    );
    assert_eq!(b.event(), Some(BenchEvent::DisarmedRcLost));

    let mut b = Bench::new();
    b.arm();
    let stale = rc(b.t, 0.0, 1.0);
    let limit = b.g.config().rc_stale_us;
    while b.t < stale.t_us + limit {
        b.step_rc(Some(stale), false);
        assert!(b.g.armed(), "still fresh at {} us", b.t - stale.t_us);
    }
    b.step_rc(Some(stale), false);
    assert!(!b.g.armed());
    assert_eq!(b.event(), Some(BenchEvent::DisarmedRcLost));
}

#[test]
fn overrun_streak_disarms_and_blocks_arming() {
    let mut b = Bench::new();
    b.arm();
    let streak = b.g.config().overrun_streak;
    let r = |t| Some(rc(t, 0.0, 1.0));
    // Isolated overruns don't.
    for _ in 0..5 {
        b.step_rc(r(b.t + MS), true);
        b.step_rc(r(b.t + MS), false);
    }
    assert!(b.g.armed());
    for _ in 0..streak - 1 {
        b.step_rc(r(b.t + MS), true);
    }
    assert!(b.g.armed());
    let cmd = b.step_rc(r(b.t + MS), true);
    assert!(all_off(&cmd));
    assert_eq!(b.event(), Some(BenchEvent::DisarmedOverrun));

    // Edge during a streak: refused.
    b.step_rc(Some(rc(b.t + MS, 0.0, -1.0)), true);
    b.step_rc(Some(rc(b.t + MS, 0.0, 1.0)), true);
    assert!(!b.g.armed());
    assert_eq!(b.event(), Some(BenchEvent::ArmRefusedOverrun));
}

#[test]
fn imu_timeout_disarms() {
    let mut b = Bench::new();
    b.arm();
    let cmd = b.g.imu_timeout(b.t + MS);
    assert!(all_off(&cmd));
    assert_eq!(b.event(), Some(BenchEvent::DisarmedImuTimeout));
    // Only reported once.
    b.g.imu_timeout(b.t + 2 * MS);
    assert_eq!(b.event(), None);
}

#[test]
fn passthrough_scales_throttle_and_caps_at_20_percent() {
    let mut b = Bench::new();
    b.arm();
    let cmd = b.step(0.5, 1.0);
    assert!(cmd.armed);
    for m in &cmd.motor[..4] {
        assert!((m - 0.10).abs() < 1e-6, "{m}");
    }
    assert_eq!(&cmd.motor[4..], &[0.0; 4], "unused slots stay 0");
    let cmd = b.step(1.0, 1.0);
    assert_eq!(&cmd.motor[..4], &[0.2; 4]);
    let cmd = b.step(f32::INFINITY, 1.0);
    assert_eq!(&cmd.motor[..4], &[0.2; 4], "clamped");
    let s = b.g.status(b.t);
    assert_eq!(s.state(), Some(BenchState::Passthrough));
    assert!((s.passthrough - 0.2).abs() < 1e-6);
}

#[test]
fn motor_test_spins_one_motor_for_its_duration() {
    let mut b = Bench::new();
    b.arm();
    b.link(test(3, 0.10, 50));
    assert_eq!(b.event(), Some(BenchEvent::TestStarted));
    assert_eq!(b.g.state(), BenchState::MotorTest);
    for _ in 0..49 {
        b.link(LinkCommand::Heartbeat);
        let cmd = b.step(0.0, 1.0);
        assert!(cmd.armed);
        assert_eq!(
            &cmd.motor[..4],
            &[0.0, 0.0, 0.10, 0.0],
            "motor 3 is index 2"
        );
        assert_eq!(b.g.test_motor(), Some(2), "the board stops the others");
    }
    let s = b.g.status(b.t);
    assert_eq!((s.test_motor, s.test_left_ms), (3, 1));
    let cmd = b.step(0.0, 1.0);
    assert_eq!(&cmd.motor[..4], &[0.0; 4]);
    assert!(cmd.armed, "stays armed at idle after the test");
    assert_eq!(b.event(), Some(BenchEvent::TestDone));
    assert_eq!(b.g.test_motor(), None);
    assert_eq!(b.g.state(), BenchState::Passthrough);
}

#[test]
fn motor_test_limits_value_and_duration() {
    let mut b = Bench::new();
    b.arm();
    b.link(test(1, 0.9, u16::MAX));
    let cmd = b.step(0.0, 1.0);
    assert_eq!(cmd.motor[0], 0.15);
    let s = b.g.status(b.t);
    assert!(s.test_left_ms <= 3_000, "{}", s.test_left_ms);

    let mut b = Bench::new();
    b.arm();
    b.link(test(1, f32::NAN, 100));
    assert_eq!(b.step(0.0, 1.0).motor[0], 0.0);
    b.link(test(1, -1.0, 100));
    assert_eq!(b.step(0.0, 1.0).motor[0], 0.0);
}

#[test]
fn motor_test_refusals() {
    let mut b = Bench::new();
    b.link(test(1, 0.1, 1000));
    assert_eq!(b.event(), Some(BenchEvent::TestRefusedDisarmed));
    b.arm();
    for bad in [0, 5, 255] {
        b.link(test(bad, 0.1, 1000));
        assert_eq!(b.event(), Some(BenchEvent::TestRefusedMotor), "motor {bad}");
    }
    b.step(0.2, 1.0);
    b.link(test(1, 0.1, 1000));
    assert_eq!(b.event(), Some(BenchEvent::TestRefusedThrottle));
    assert_eq!(b.g.state(), BenchState::Passthrough);
}

#[test]
fn motor_test_stop_and_no_jump_to_raised_stick() {
    let mut b = Bench::new();
    b.arm();
    b.link(test(2, 0.1, 3000));
    b.step(0.0, 1.0);
    // Stick raised during the test: ignored while it runs...
    let cmd = b.step(0.5, 1.0);
    assert_eq!(&cmd.motor[..4], &[0.0, 0.1, 0.0, 0.0]);
    b.link(LinkCommand::MotorTestStop);
    assert_eq!(b.event(), Some(BenchEvent::TestStopped));
    // ...and passthrough waits for it to come down.
    let cmd = b.step(0.5, 1.0);
    assert_eq!(&cmd.motor[..4], &[0.0; 4]);
    b.step(0.0, 1.0);
    let cmd = b.step(0.5, 1.0);
    assert!((cmd.motor[0] - 0.1).abs() < 1e-6);
    // A stop with no test running is not an event.
    b.link(LinkCommand::MotorTestStop);
    assert_eq!(b.event(), None);
}

#[test]
fn link_timeout_during_motor_test_disarms() {
    let mut b = Bench::new();
    b.arm();
    b.link(test(1, 0.1, 3000));
    let timeout = b.g.config().link_timeout_us;
    let started = b.t;
    while b.t < started + timeout {
        b.step(0.0, 1.0);
        assert!(b.g.armed());
    }
    let cmd = b.step(0.0, 1.0);
    assert!(all_off(&cmd));
    assert_eq!(b.event(), Some(BenchEvent::DisarmedLinkTimeout));
}

#[test]
fn link_silence_without_a_test_is_fine() {
    let mut b = Bench::new();
    b.arm();
    for _ in 0..2_000 {
        b.step(0.0, 1.0);
    }
    assert!(b.g.armed(), "passthrough is RC-only");
}

#[test]
fn heartbeats_keep_a_test_alive() {
    let mut b = Bench::new();
    b.arm();
    b.link(test(4, 0.05, 2000));
    for i in 0..1900 {
        if i % 100 == 0 {
            b.link(LinkCommand::Heartbeat);
        }
        b.step(0.0, 1.0);
        assert!(b.g.armed(), "step {i}");
    }
}

#[test]
fn disarm_ends_a_test_and_rearm_starts_clean() {
    let mut b = Bench::new();
    b.arm();
    b.link(test(1, 0.1, 3000));
    b.step(0.0, -1.0);
    assert_eq!(b.event(), Some(BenchEvent::DisarmedSwitch));
    b.flip_on();
    let cmd = b.step(0.0, 1.0);
    assert_eq!(&cmd.motor[..4], &[0.0; 4], "old test gone");
    assert_eq!(b.g.state(), BenchState::Passthrough);
}

#[test]
fn status_reports_the_gate() {
    let mut b = Bench::new();
    let s = b.g.status(0);
    assert_eq!(s.state(), Some(BenchState::Disarmed));
    assert!(!s.props_off_ack && !s.rc_ok && !s.arm_switch);
    assert_eq!(s.throttle, 0.0, "no RC reads 0 in the status");
    b.arm();
    b.step(0.25, 1.0);
    let s = b.g.status(b.t);
    assert!(s.props_off_ack && s.rc_ok && s.arm_switch);
    assert_eq!(s.throttle, 0.25);
    assert_eq!(s.event(), Some(BenchEvent::Armed));
    assert_eq!(s.events, 2, "ack, armed");
    assert_eq!(s.test_motor, 0);
}

#[test]
fn missing_channels_never_arm() {
    let mut g = BenchArming::new(BenchConfig::new(&[1, 2, 4, 0, 0, 6, 7], 4));
    assert_eq!(g.config().throttle_ch, None);
    g.link(LinkCommand::PropsOffAck, 0);
    let mut channels = [-1.0; 16];
    for t in 1..10u64 {
        channels[4] = if t % 2 == 0 { 1.0 } else { -1.0 };
        let r = RcInput {
            t_us: t * MS,
            channels,
            valid: true,
            ..Default::default()
        };
        assert!(all_off(&g.step(t * MS, Some(&r), false)));
    }
    assert!(!g.armed());
}

// FW-3 WP8: the gate in front of the flight core.

fn core_cmd(armed: bool, v: f32) -> ActuatorCommand {
    let mut c = ActuatorCommand::disarmed(0, 4);
    c.armed = armed;
    c.motor[..4].copy_from_slice(&[v, v + 0.01, v + 0.02, v + 0.03]);
    c
}

impl Bench {
    fn step_core(&mut self, throttle: f32, arm: f32, core: &ActuatorCommand) -> ActuatorCommand {
        self.t += MS;
        let r = rc(self.t, throttle, arm);
        self.g.step_with_core(self.t, Some(&r), false, core)
    }
}

#[test]
fn flight_core_needs_both_gate_and_core_armed() {
    let mut b = Bench::new();
    let on = core_cmd(true, 0.3);
    // Core armed, gate not (no props-off ack): motors off.
    b.step_core(0.0, -1.0, &on);
    assert!(all_off(&b.step_core(0.0, 1.0, &on)));
    assert_eq!(b.event(), Some(BenchEvent::ArmRefusedPropsOff));
    // Gate armed, core not: motors off, state says flight core.
    b.ack();
    b.step_core(0.0, -1.0, &core_cmd(false, 0.3));
    let cmd = b.step_core(0.0, 1.0, &core_cmd(false, 0.3));
    assert!(b.g.armed());
    assert!(all_off(&cmd));
    assert_eq!(b.g.state(), BenchState::FlightCore);
    // Both armed: the core's command, whatever the throttle (no passthrough).
    let cmd = b.step_core(0.0, 1.0, &on);
    assert!(cmd.armed);
    assert_eq!(&cmd.motor[..4], &on.motor[..4]);
    assert_eq!(cmd.t_us, b.t);
    assert_eq!(b.g.status(b.t).passthrough, 0.0);
    // Switch off: off at once even though the core still says armed.
    assert!(all_off(&b.step_core(0.0, -1.0, &on)));
    assert_eq!(b.event(), Some(BenchEvent::DisarmedSwitch));
}

#[test]
fn flight_core_rc_loss_and_motor_test_override() {
    let mut b = Bench::new();
    let on = core_cmd(true, 0.3);
    b.ack();
    b.step_core(0.0, -1.0, &on);
    b.step_core(0.0, 1.0, &on);
    assert!(b.g.armed());
    // A motor test takes over while it runs.
    b.link(test(2, 0.1, 5));
    let cmd = b.step_core(0.0, 1.0, &on);
    assert_eq!(b.g.state(), BenchState::MotorTest);
    assert_eq!(&cmd.motor[..4], &[0.0, 0.1, 0.0, 0.0]);
    for _ in 0..10 {
        b.step_core(0.0, 1.0, &on);
    }
    assert_eq!(b.g.state(), BenchState::FlightCore);
    // RC lost: off at once, whatever the core says.
    b.t += MS;
    let cmd = b.g.step_with_core(b.t, None, false, &on);
    assert!(all_off(&cmd));
    assert!(!b.g.armed());
}

/// M7: no arming while the parameters aren't settled, and not by itself once
/// they are.
#[test]
fn a_hold_refuses_arming_but_never_disarms() {
    let mut b = Bench::new();
    b.ack();
    b.g.hold(true);
    let cmd = b.flip_on();
    assert!(all_off(&cmd));
    assert_eq!(b.event(), Some(BenchEvent::ArmRefusedParams));
    b.g.hold(false);
    assert!(all_off(&b.step(0.0, 1.0)), "needs a new switch edge");
    b.flip_on();
    assert!(b.g.armed());
    b.g.hold(true);
    assert!(b.step(0.0, 1.0).armed);
}

/// M7: new channels after an apply need a fresh look at the switch.
#[test]
fn reconfigure_only_while_disarmed_and_needs_a_new_edge() {
    let mut map = RC_MAP;
    map[4] = 7;
    let moved = BenchConfig::new(&map, 4);
    let mut b = Bench::new();
    b.ack();
    b.step(0.0, -1.0); // the old arm switch was seen off
    b.g.reconfigure(moved);
    assert_eq!(b.g.config().arm_ch, Some(6));
    let on = |t| {
        let mut r = rc(t, 0.0, -1.0);
        r.channels[6] = 1.0;
        r
    };
    b.step_rc(Some(on(b.t + MS)), false);
    assert!(!b.g.armed(), "the new switch was never seen off");

    let mut b = Bench::new();
    b.arm();
    b.g.reconfigure(moved);
    assert_eq!(b.g.config().arm_ch, Some(ARM));
}
