//! Bench uplink (FW-2 WP4): what `fc-link` sends to the board, and the
//! motor-test sequence. No I/O here: [`Uplink::tick`] looks at the newest
//! `BenchStatus` and returns the frames to send and lines to print, so the
//! sequence is tested without a board.
//!
//! The board does the safety work (`fc_core::bench`): it only arms on the RC
//! switch, clamps every test to 15 % for 3 s, and disarms if this tool stops
//! sending. This side only sequences the tests and keeps the link alive.

use fc_msgs::{
    BenchEvent, BenchState, BenchStatus, LinkHeartbeat, Message, MotorTest, MotorTestStop,
    PropsOffAck,
};
use std::time::Duration;

/// Heartbeat period. The board's link timeout during a motor test is 500 ms.
pub const HEARTBEAT: Duration = Duration::from_millis(100);
/// Resend the props-off acknowledgement this often while the board says it
/// hasn't got one (it rebooted, or the first frame was lost).
const ACK_RETRY: Duration = Duration::from_millis(500);
/// How long a test may run past its duration before we call it stuck.
const TEST_SLACK: Duration = Duration::from_millis(1_000);

/// One frame, encoded and ready for the port.
pub type Wire = Vec<u8>;

pub fn wire<M: Message>(msg: &M) -> Wire {
    let mut buf = vec![0u8; fc_frame::frame_len::<M>()];
    let n = fc_frame::encode(msg, &mut buf).expect("uplink frame fits");
    buf.truncate(n);
    buf
}

/// What to run.
#[derive(Clone, Debug, PartialEq)]
pub struct TestPlan {
    /// ICD-005 motor numbers (1-based), in order.
    pub motors: Vec<u8>,
    pub value: f32,
    pub duration: Duration,
    pub pause: Duration,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Step {
    /// Waiting for the operator to arm with the RC switch.
    WaitArm,
    /// Sent the test for `motors[i]` at `since`; waiting for the board to
    /// report it running, then done.
    Running {
        i: usize,
        since: Duration,
        seen: bool,
    },
    /// Between motors, until `until`.
    Pause {
        next: usize,
        until: Duration,
    },
    Done,
}

/// Outcome of a tick.
#[derive(Debug, Default, PartialEq)]
pub struct Tick {
    pub send: Vec<Wire>,
    pub say: Vec<String>,
    /// The sequence ended (all done, or aborted); the caller may stop.
    pub finished: bool,
}

pub struct Uplink {
    plan: Option<TestPlan>,
    step: Step,
    last_heartbeat: Option<Duration>,
    last_ack: Option<Duration>,
    /// `BenchStatus.events` already reported.
    events_seen: Option<u32>,
    said_wait: bool,
}

impl Uplink {
    /// `plan`: `None` only keeps the link alive and acknowledges props off
    /// (for RC throttle passthrough).
    pub fn new(plan: Option<TestPlan>) -> Self {
        Self {
            plan,
            step: Step::WaitArm,
            last_heartbeat: None,
            last_ack: None,
            events_seen: None,
            said_wait: false,
        }
    }

    /// Call every loop. `now`: time since the tool started. `status`: newest
    /// `BenchStatus`, `None` until one arrives.
    pub fn tick(&mut self, now: Duration, status: Option<&BenchStatus>) -> Tick {
        let mut t = Tick::default();
        if self.last_heartbeat.is_none_or(|h| now - h >= HEARTBEAT) {
            self.last_heartbeat = Some(now);
            t.send.push(wire(&LinkHeartbeat {
                pc_ms: now.as_millis() as u32,
            }));
        }
        let needs_ack = status.is_none_or(|s| !s.props_off_ack);
        if needs_ack && self.last_ack.is_none_or(|a| now - a >= ACK_RETRY) {
            self.last_ack = Some(now);
            t.send.push(wire(&PropsOffAck::new()));
        }
        let Some(s) = status else { return t };

        if self.events_seen != Some(s.events) {
            if self.events_seen.is_some() {
                if let Some(e) = s.event() {
                    t.say.push(format!("board: {}", describe(e)));
                }
            }
            self.events_seen = Some(s.events);
        }

        let Some(plan) = self.plan.clone() else {
            return t;
        };
        let state = s.state();
        match self.step {
            Step::Done => t.finished = true,
            Step::WaitArm => {
                if state == Some(BenchState::Passthrough) && s.throttle < 0.05 {
                    self.start(0, now, &plan, &mut t);
                } else if !self.said_wait {
                    self.said_wait = true;
                    t.say.push(
                        "waiting: throttle low, then flip the arm switch (off, then on)".into(),
                    );
                }
            }
            Step::Running { i, since, seen } => {
                let running =
                    state == Some(BenchState::MotorTest) && s.test_motor == plan.motors[i];
                // A short test can start and end between two statuses we see.
                let seen = seen || s.event() == Some(BenchEvent::TestDone);
                if state == Some(BenchState::Disarmed) {
                    t.say.push("disarmed: motor test aborted".into());
                    self.finish(&mut t);
                } else if running {
                    self.step = Step::Running {
                        i,
                        since,
                        seen: true,
                    };
                } else if seen || now - since > plan.duration + TEST_SLACK {
                    if !seen {
                        t.say.push(format!(
                            "motor {} never started (board: {})",
                            plan.motors[i],
                            s.event().map_or("?".into(), describe)
                        ));
                        self.finish(&mut t);
                    } else if i + 1 < plan.motors.len() {
                        self.step = Step::Pause {
                            next: i + 1,
                            until: now + plan.pause,
                        };
                    } else {
                        t.say
                            .push("all motors done; flip the arm switch off to disarm".into());
                        self.finish(&mut t);
                    }
                }
            }
            Step::Pause { next, until } => {
                if state == Some(BenchState::Disarmed) {
                    t.say.push("disarmed: motor test aborted".into());
                    self.finish(&mut t);
                } else if now >= until {
                    self.start(next, now, &plan, &mut t);
                }
            }
        }
        t
    }

    fn start(&mut self, i: usize, now: Duration, plan: &TestPlan, t: &mut Tick) {
        let motor = plan.motors[i];
        t.say.push(format!(
            "motor {motor} ({}) at {:.0} % for {:.1} s",
            position(motor),
            plan.value * 100.0,
            plan.duration.as_secs_f32()
        ));
        t.send.push(wire(&MotorTest {
            motor,
            value: plan.value,
            duration_ms: plan.duration.as_millis().min(u128::from(u16::MAX)) as u16,
        }));
        self.step = Step::Running {
            i,
            since: now,
            seen: false,
        };
    }

    fn finish(&mut self, t: &mut Tick) {
        t.send.push(stop());
        self.step = Step::Done;
        t.finished = true;
    }
}

/// `MotorTestStop`, for Ctrl-C.
pub fn stop() -> Wire {
    wire(&MotorTestStop {})
}

/// ICD-005 quad-X position and spin direction of motor `n` (1-based).
pub fn position(n: u8) -> &'static str {
    match n {
        1 => "front right, CCW",
        2 => "rear left, CCW",
        3 => "front left, CW",
        4 => "rear right, CW",
        _ => "?",
    }
}

pub fn describe(e: BenchEvent) -> String {
    use BenchEvent::*;
    match e {
        None => "no event",
        PropsOffAck => "props-off acknowledged",
        Armed => "ARMED",
        ArmRefusedThrottle => "arm refused: throttle not low",
        ArmRefusedPropsOff => "arm refused: no props-off acknowledgement",
        ArmRefusedOverrun => "arm refused: control loop overrunning",
        DisarmedSwitch => "disarmed (switch)",
        DisarmedRcLost => "DISARMED: RC lost",
        DisarmedOverrun => "DISARMED: control loop overruns",
        DisarmedLinkTimeout => "DISARMED: link timeout during motor test",
        DisarmedImuTimeout => "DISARMED: IMU timeout",
        TestStarted => "motor test started",
        TestDone => "motor test done",
        TestStopped => "motor test stopped",
        TestRefusedDisarmed => "motor test refused: not armed",
        TestRefusedMotor => "motor test refused: no such motor",
        TestRefusedThrottle => "motor test refused: throttle not low",
    }
    .into()
}

/// One-line summary for the status display.
pub fn summary(s: &BenchStatus) -> String {
    let state = match s.state() {
        Some(BenchState::Disarmed) => "disarmed".to_string(),
        Some(BenchState::Passthrough) => format!(
            "ARMED passthrough thr {:.2} -> {:.0} %",
            s.throttle,
            s.passthrough * 100.0
        ),
        Some(BenchState::MotorTest) => format!(
            "ARMED test motor {} at {:.0} % ({} ms left)",
            s.test_motor,
            s.test_value * 100.0,
            s.test_left_ms
        ),
        None => format!("state {}", s.state),
    };
    format!(
        "bench {state}{}{}",
        if s.props_off_ack {
            ""
        } else {
            " (no props-off ack)"
        },
        if s.rc_ok { "" } else { " (RC lost)" }
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use fc_frame::Deframer;

    fn ids(t: &Tick) -> Vec<u8> {
        t.send
            .iter()
            .map(|w| {
                let mut d: Deframer = Deframer::new();
                let mut id = None;
                for &b in w {
                    if let Some(f) = d.push(b) {
                        id = Some(f.unwrap().id);
                    }
                }
                id.unwrap()
            })
            .collect()
    }

    fn status(state: BenchState, motor: u8, events: u32) -> BenchStatus {
        BenchStatus {
            state: state.into(),
            props_off_ack: true,
            rc_ok: true,
            arm_switch: state != BenchState::Disarmed,
            test_motor: motor,
            events,
            ..Default::default()
        }
    }

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn plan() -> TestPlan {
        TestPlan {
            motors: vec![1, 2],
            value: 0.08,
            duration: ms(1000),
            pause: ms(500),
        }
    }

    #[test]
    fn heartbeat_and_ack_until_acknowledged() {
        let mut u = Uplink::new(None);
        let t = u.tick(ms(0), None);
        assert_eq!(ids(&t), [LinkHeartbeat::ID, PropsOffAck::ID]);
        assert!(ids(&u.tick(ms(50), None)).is_empty());
        assert_eq!(ids(&u.tick(ms(100), None)), [LinkHeartbeat::ID]);
        let unacked = BenchStatus::default();
        assert_eq!(
            ids(&u.tick(ms(500), Some(&unacked))),
            [LinkHeartbeat::ID, PropsOffAck::ID]
        );
        let acked = status(BenchState::Disarmed, 0, 1);
        assert_eq!(ids(&u.tick(ms(1000), Some(&acked))), [LinkHeartbeat::ID]);
        assert!(
            !u.tick(ms(1100), Some(&acked)).finished,
            "no plan, never ends"
        );
    }

    #[test]
    fn runs_each_motor_in_turn() {
        let mut u = Uplink::new(Some(plan()));
        let t = u.tick(ms(0), Some(&status(BenchState::Disarmed, 0, 1)));
        assert!(t.say[0].starts_with("waiting"));
        // Armed: motor 1 starts.
        let armed = BenchStatus {
            last_event: BenchEvent::Armed.into(),
            ..status(BenchState::Passthrough, 0, 2)
        };
        let t = u.tick(ms(200), Some(&armed));
        assert!(ids(&t).contains(&MotorTest::ID));
        assert!(t.say.iter().any(|l| l.contains("ARMED")));
        assert!(t.say.iter().any(|l| l.starts_with("motor 1 (front right")));
        u.tick(ms(250), Some(&status(BenchState::MotorTest, 1, 3)));
        // Done: pause, then motor 2.
        let t = u.tick(ms(1250), Some(&status(BenchState::Passthrough, 0, 4)));
        assert!(!ids(&t).contains(&MotorTest::ID));
        let t = u.tick(ms(1500), Some(&status(BenchState::Passthrough, 0, 4)));
        assert!(!ids(&t).contains(&MotorTest::ID), "still pausing");
        let t = u.tick(ms(1760), Some(&status(BenchState::Passthrough, 0, 4)));
        assert!(ids(&t).contains(&MotorTest::ID));
        u.tick(ms(1800), Some(&status(BenchState::MotorTest, 2, 5)));
        let t = u.tick(ms(2800), Some(&status(BenchState::Passthrough, 0, 6)));
        assert!(t.finished);
        assert!(ids(&t).contains(&MotorTestStop::ID));
        assert!(t.say.iter().any(|l| l.contains("arm switch off")));
    }

    #[test]
    fn disarm_aborts() {
        let mut u = Uplink::new(Some(plan()));
        u.tick(ms(0), Some(&status(BenchState::Passthrough, 0, 2)));
        u.tick(ms(10), Some(&status(BenchState::MotorTest, 1, 3)));
        let t = u.tick(ms(20), Some(&status(BenchState::Disarmed, 0, 4)));
        assert!(t.finished);
        assert!(t.say.iter().any(|l| l.contains("aborted")));
    }

    #[test]
    fn refused_test_is_reported() {
        let mut u = Uplink::new(Some(plan()));
        u.tick(ms(0), Some(&status(BenchState::Passthrough, 0, 2)));
        let refused = BenchStatus {
            last_event: BenchEvent::TestRefusedThrottle.into(),
            ..status(BenchState::Passthrough, 0, 3)
        };
        let t = u.tick(ms(2100), Some(&refused));
        assert!(t.finished);
        assert!(t.say.iter().any(|l| l.contains("never started")));
        assert!(t.say.iter().any(|l| l.contains("throttle not low")));
    }

    #[test]
    fn waits_for_low_throttle_before_starting() {
        let mut u = Uplink::new(Some(plan()));
        let high = BenchStatus {
            throttle: 0.3,
            ..status(BenchState::Passthrough, 0, 2)
        };
        assert!(!ids(&u.tick(ms(0), Some(&high))).contains(&MotorTest::ID));
    }
}
