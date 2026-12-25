//! Bench uplink (FW-2 WP4): what `fc-link` sends to the board, and the
//! motor-test sequence. No I/O here: [`Uplink::tick`] looks at the newest
//! `BenchStatus` and returns the frames to send and lines to print, so the
//! sequence is tested without a board.
//!
//! The motor test is interactive: once armed it names the next motor and
//! where it should be, and waits for a [`Key`] (Enter spins it, `r` spins the
//! last one again, `q` quits). The board stops the other motors while one
//! spins, so it's clear which one turns.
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
/// No `BenchStatus` for this long after start → tell the operator the board
/// isn't talking, instead of waiting in silence.
const NO_STATUS_WARN: Duration = Duration::from_secs(2);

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
}

/// The operator's answer to a motor-test prompt: one line on stdin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    /// Enter (or `n`): spin the next motor, or finish after the last.
    Next,
    /// `r`: spin the last motor again.
    Repeat,
    /// `q`: stop the test and quit.
    Quit,
}

impl Key {
    /// `""`/`n` → Next, `r` → Repeat, `q` → Quit (case and surrounding
    /// whitespace ignored), anything else → `None`.
    pub fn parse(line: &str) -> Option<Self> {
        match line.trim().to_ascii_lowercase().as_str() {
            "" | "n" => Some(Self::Next),
            "r" => Some(Self::Repeat),
            "q" => Some(Self::Quit),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Step {
    /// Waiting for the operator to arm with the RC switch.
    WaitArm,
    /// Waiting for a [`Key`]: `next` is the index into `plan.motors` that
    /// Enter spins (`== len` after the last motor), `last` the one `r` spins.
    Prompt {
        next: usize,
        last: Option<usize>,
    },
    /// Sent the test for `motors[i]` at `since`; waiting for the board to
    /// report it running, then done. `back` is the prompt to return to if it
    /// never starts. `events` is `BenchStatus.events` when it was sent, so an
    /// older `TestDone` doesn't count.
    Running {
        i: usize,
        since: Duration,
        seen: bool,
        events: u32,
        back: (usize, Option<usize>),
    },
    Done,
}

/// Outcome of a tick.
#[derive(Debug, Default, PartialEq)]
pub struct Tick {
    pub send: Vec<Wire>,
    pub say: Vec<String>,
    /// The sequence ended (all done, or quit); the caller may stop.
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
    /// The "no status from the board" warning has been printed.
    said_no_status: bool,
    /// The current prompt has been printed.
    said_prompt: bool,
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
            said_no_status: false,
            said_prompt: false,
        }
    }

    /// Call every loop. `now`: time since the tool started. `status`: newest
    /// `BenchStatus`, `None` until one arrives. `key`: the operator's answer
    /// read since the last call, if any (motor test only).
    pub fn tick(&mut self, now: Duration, status: Option<&BenchStatus>, key: Option<Key>) -> Tick {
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

        let Some(plan) = self.plan.clone() else {
            if let Some(s) = status {
                self.report_events(s, &mut t);
            }
            return t;
        };
        if self.step == Step::Done {
            t.finished = true;
            return t;
        }
        if key == Some(Key::Quit) {
            t.say.push("quit: motor test stopped".into());
            self.finish(&mut t);
            return t;
        }
        let Some(s) = status else {
            if (now >= NO_STATUS_WARN || key.is_some()) && !self.said_no_status {
                self.said_no_status = true;
                t.say.push(
                    "no BenchStatus from the board yet: is the firmware running and streaming? \
                     (nothing will spin until it is)"
                        .into(),
                );
            }
            return t;
        };
        self.report_events(s, &mut t);

        let state = s.state();
        if state == Some(BenchState::Disarmed)
            && matches!(self.step, Step::Prompt { .. } | Step::Running { .. })
        {
            t.say
                .push("disarmed: motor test ended. Arm again to carry on".into());
            t.send.push(stop());
            self.step = Step::WaitArm;
            self.said_wait = false;
        }
        match self.step {
            Step::Done => t.finished = true,
            Step::WaitArm => {
                if matches!(key, Some(Key::Next | Key::Repeat)) {
                    t.say
                        .push("not armed yet: throttle low, then the arm switch".into());
                }
                // Armed with no test running: passthrough (FW-2) or the
                // flight core behind the gate (FW-3 WP8).
                let armed_idle = matches!(
                    state,
                    Some(BenchState::Passthrough | BenchState::FlightCore)
                );
                if armed_idle && s.throttle < 0.05 {
                    self.prompt(0, None);
                } else if !self.said_wait {
                    self.said_wait = true;
                    t.say.push(
                        "waiting: throttle low, then flip the arm switch (off, then on)".into(),
                    );
                }
            }
            Step::Prompt { next, last } => match key {
                Some(Key::Next) if next < plan.motors.len() => {
                    self.start(next, (next, last), now, s, &plan, &mut t)
                }
                Some(Key::Next) => {
                    t.say
                        .push("all motors done; flip the arm switch off to disarm".into());
                    self.finish(&mut t);
                }
                Some(Key::Repeat) => match last {
                    Some(l) => self.start(l, (next, last), now, s, &plan, &mut t),
                    None => t.say.push("no motor to repeat yet".into()),
                },
                _ => {}
            },
            Step::Running {
                i,
                since,
                seen,
                events,
                back,
            } => {
                if matches!(key, Some(Key::Next | Key::Repeat)) {
                    t.say.push(format!(
                        "motor {} still running, wait for the prompt",
                        plan.motors[i]
                    ));
                }
                let running =
                    state == Some(BenchState::MotorTest) && s.test_motor == plan.motors[i];
                // A short test can start and end between two statuses we see,
                // so a TestDone that came after the request also counts.
                let fresh = s.events != events;
                let seen = seen || running || (fresh && s.event() == Some(BenchEvent::TestDone));
                let refused = fresh && s.event().is_some_and(is_refusal);
                if running {
                    self.step = Step::Running {
                        i,
                        since,
                        seen,
                        events,
                        back,
                    };
                } else if seen {
                    self.prompt(i + 1, Some(i));
                } else if refused || now - since > plan.duration + TEST_SLACK {
                    t.say.push(format!(
                        "motor {} never started (board: {})",
                        plan.motors[i],
                        s.event().map_or("?".into(), describe)
                    ));
                    self.prompt(back.0, back.1);
                }
            }
        }
        if let Step::Prompt { next, last } = self.step {
            if !self.said_prompt {
                self.said_prompt = true;
                t.say.push(prompt_line(&plan, next, last));
            }
        }
        t
    }

    fn report_events(&mut self, s: &BenchStatus, t: &mut Tick) {
        if self.events_seen != Some(s.events) {
            if self.events_seen.is_some() {
                if let Some(e) = s.event() {
                    t.say.push(format!("board: {}", describe(e)));
                }
            }
            self.events_seen = Some(s.events);
        }
    }

    fn prompt(&mut self, next: usize, last: Option<usize>) {
        self.step = Step::Prompt { next, last };
        self.said_prompt = false;
    }

    fn start(
        &mut self,
        i: usize,
        back: (usize, Option<usize>),
        now: Duration,
        s: &BenchStatus,
        plan: &TestPlan,
        t: &mut Tick,
    ) {
        let motor = plan.motors[i];
        t.say.push(format!(
            "spinning motor {motor} at {:.0} % for {:.1} s, the others stopped",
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
            events: s.events,
            back,
        };
    }

    fn finish(&mut self, t: &mut Tick) {
        t.send.push(stop());
        self.step = Step::Done;
        t.finished = true;
    }
}

fn prompt_line(plan: &TestPlan, next: usize, last: Option<usize>) -> String {
    let again = last.map_or(String::new(), |l| {
        format!(", r = motor {} again", plan.motors[l])
    });
    match plan.motors.get(next) {
        Some(&m) => format!(
            "next: motor {m}, should be {}. Enter = spin{again}, q = quit",
            position(m)
        ),
        None => format!("that was the last motor. Enter = finish{again}, q = quit"),
    }
}

fn is_refusal(e: BenchEvent) -> bool {
    matches!(
        e,
        BenchEvent::TestRefusedDisarmed
            | BenchEvent::TestRefusedMotor
            | BenchEvent::TestRefusedThrottle
    )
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
        ArmRefusedParams => "arm refused: parameters not settled (fc-link param status)",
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
        Some(BenchState::FlightCore) => "ARMED flight core".to_string(),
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
            value: 0.10,
            duration: ms(1000),
        }
    }

    #[test]
    fn keys_parse() {
        assert_eq!(Key::parse("\n"), Some(Key::Next));
        assert_eq!(Key::parse(""), Some(Key::Next));
        assert_eq!(Key::parse("n"), Some(Key::Next));
        assert_eq!(Key::parse(" R\n"), Some(Key::Repeat));
        assert_eq!(Key::parse("q"), Some(Key::Quit));
        assert_eq!(Key::parse("x"), None);
        assert_eq!(Key::parse("next"), None);
    }

    /// Bench 2026-12-05: the board was halted, so no status ever came and the
    /// prompts sat silent. Say so once.
    #[test]
    fn warns_once_when_the_board_is_silent() {
        let mut u = Uplink::new(Some(plan()));
        assert!(u.tick(ms(0), None, None).say.is_empty());
        let t = u.tick(ms(2000), None, None);
        assert!(t.say.iter().any(|l| l.starts_with("no BenchStatus")));
        assert!(u.tick(ms(3000), None, Some(Key::Next)).say.is_empty());
    }

    #[test]
    fn heartbeat_and_ack_until_acknowledged() {
        let mut u = Uplink::new(None);
        let t = u.tick(ms(0), None, None);
        assert_eq!(ids(&t), [LinkHeartbeat::ID, PropsOffAck::ID]);
        assert!(ids(&u.tick(ms(50), None, None)).is_empty());
        assert_eq!(ids(&u.tick(ms(100), None, None)), [LinkHeartbeat::ID]);
        let unacked = BenchStatus::default();
        assert_eq!(
            ids(&u.tick(ms(500), Some(&unacked), None)),
            [LinkHeartbeat::ID, PropsOffAck::ID]
        );
        let acked = status(BenchState::Disarmed, 0, 1);
        assert_eq!(
            ids(&u.tick(ms(1000), Some(&acked), None)),
            [LinkHeartbeat::ID]
        );
        assert!(
            !u.tick(ms(1100), Some(&acked), Some(Key::Quit)).finished,
            "no plan, never ends"
        );
    }

    fn done(events: u32) -> BenchStatus {
        BenchStatus {
            last_event: BenchEvent::TestDone.into(),
            ..status(BenchState::Passthrough, 0, events)
        }
    }

    /// FW-3 WP8: armed behind the flight core counts as armed idle.
    #[test]
    fn starts_when_armed_behind_the_flight_core() {
        let mut u = Uplink::new(Some(plan()));
        u.tick(ms(0), Some(&status(BenchState::Disarmed, 0, 1)), None);
        let armed = BenchStatus {
            last_event: BenchEvent::Armed.into(),
            ..status(BenchState::FlightCore, 0, 2)
        };
        let t = u.tick(ms(200), Some(&armed), None);
        assert!(t.say.iter().any(|l| l.starts_with("next: motor 1")));
        let t = u.tick(ms(300), Some(&armed), Some(Key::Next));
        assert!(ids(&t).contains(&MotorTest::ID));
    }

    #[test]
    fn waits_for_enter_before_each_motor() {
        let mut u = Uplink::new(Some(plan()));
        let t = u.tick(ms(0), Some(&status(BenchState::Disarmed, 0, 1)), None);
        assert!(t.say[0].starts_with("waiting"));
        // Armed: prompt for motor 1, nothing spins yet.
        let armed = BenchStatus {
            last_event: BenchEvent::Armed.into(),
            ..status(BenchState::Passthrough, 0, 2)
        };
        let t = u.tick(ms(200), Some(&armed), None);
        assert!(!ids(&t).contains(&MotorTest::ID));
        assert!(t.say.iter().any(|l| l.contains("ARMED")));
        assert!(t
            .say
            .iter()
            .any(|l| l == "next: motor 1, should be front right, CCW. Enter = spin, q = quit"));
        // The prompt is printed once.
        let t = u.tick(ms(5000), Some(&armed), None);
        assert!(t.say.is_empty() && !ids(&t).contains(&MotorTest::ID));
        // Enter: motor 1.
        let t = u.tick(ms(5100), Some(&armed), Some(Key::Next));
        assert!(ids(&t).contains(&MotorTest::ID));
        assert!(t
            .say
            .contains(&"spinning motor 1 at 10 % for 1.0 s, the others stopped".into()));
        u.tick(ms(5150), Some(&status(BenchState::MotorTest, 1, 3)), None);
        // Enter while it runs is ignored.
        let t = u.tick(
            ms(5200),
            Some(&status(BenchState::MotorTest, 1, 3)),
            Some(Key::Next),
        );
        assert!(!ids(&t).contains(&MotorTest::ID));
        // Done: prompt for motor 2, with repeat.
        let t = u.tick(ms(6150), Some(&done(4)), None);
        assert!(!ids(&t).contains(&MotorTest::ID));
        assert!(t.say.iter().any(|l| {
            l
            == "next: motor 2, should be rear left, CCW. Enter = spin, r = motor 1 again, q = quit"
        }));
        // The old TestDone doesn't end motor 2 at once.
        let t = u.tick(ms(9000), Some(&done(4)), Some(Key::Next));
        assert!(ids(&t).contains(&MotorTest::ID));
        let t = u.tick(ms(9010), Some(&done(4)), None);
        assert!(t.say.is_empty(), "{:?}", t.say);
        u.tick(ms(9050), Some(&status(BenchState::MotorTest, 2, 5)), None);
        let t = u.tick(ms(10050), Some(&done(6)), None);
        assert!(t
            .say
            .iter()
            .any(|l| l.starts_with("that was the last motor")));
        assert!(!t.finished);
        // Enter: finish.
        let t = u.tick(ms(12000), Some(&done(6)), Some(Key::Next));
        assert!(t.finished);
        assert!(ids(&t).contains(&MotorTestStop::ID));
        assert!(t.say.iter().any(|l| l.contains("arm switch off")));
    }

    #[test]
    fn short_test_seen_only_as_done() {
        let mut u = Uplink::new(Some(plan()));
        u.tick(ms(0), Some(&status(BenchState::Passthrough, 0, 2)), None);
        u.tick(
            ms(10),
            Some(&status(BenchState::Passthrough, 0, 2)),
            Some(Key::Next),
        );
        let t = u.tick(ms(1100), Some(&done(4)), None);
        assert!(t.say.iter().any(|l| l.starts_with("next: motor 2")));
    }

    #[test]
    fn repeat_spins_the_last_motor_again() {
        let mut u = Uplink::new(Some(plan()));
        let p = status(BenchState::Passthrough, 0, 2);
        u.tick(ms(0), Some(&p), None);
        let t = u.tick(ms(5), Some(&p), Some(Key::Repeat));
        assert!(t.say.contains(&"no motor to repeat yet".into()));
        assert!(!ids(&t).contains(&MotorTest::ID), "nothing to repeat yet");
        u.tick(ms(10), Some(&p), Some(Key::Next));
        u.tick(ms(20), Some(&status(BenchState::MotorTest, 1, 3)), None);
        u.tick(ms(1100), Some(&done(4)), None);
        let t = u.tick(ms(2000), Some(&done(4)), Some(Key::Repeat));
        assert!(t.say.iter().any(|l| l.starts_with("spinning motor 1 ")));
        u.tick(ms(2050), Some(&status(BenchState::MotorTest, 1, 5)), None);
        let t = u.tick(ms(3050), Some(&done(6)), None);
        assert!(
            t.say.iter().any(|l| l.starts_with("next: motor 2")),
            "still on motor 2 next: {:?}",
            t.say
        );
    }

    #[test]
    fn quit_stops_at_any_time() {
        let mut u = Uplink::new(Some(plan()));
        u.tick(ms(0), Some(&status(BenchState::Passthrough, 0, 2)), None);
        u.tick(
            ms(5),
            Some(&status(BenchState::Passthrough, 0, 2)),
            Some(Key::Next),
        );
        let t = u.tick(
            ms(10),
            Some(&status(BenchState::MotorTest, 1, 3)),
            Some(Key::Quit),
        );
        assert!(t.finished);
        assert!(ids(&t).contains(&MotorTestStop::ID));
        // Before any status too.
        let mut u = Uplink::new(Some(plan()));
        let t = u.tick(ms(0), None, Some(Key::Quit));
        assert!(t.finished);
        assert!(ids(&t).contains(&MotorTestStop::ID));
    }

    #[test]
    fn disarm_goes_back_to_waiting_and_restarts_at_motor_1() {
        let mut u = Uplink::new(Some(plan()));
        u.tick(ms(0), Some(&status(BenchState::Passthrough, 0, 2)), None);
        u.tick(
            ms(5),
            Some(&status(BenchState::Passthrough, 0, 2)),
            Some(Key::Next),
        );
        u.tick(ms(10), Some(&status(BenchState::MotorTest, 1, 3)), None);
        u.tick(ms(1010), Some(&done(4)), None);
        let t = u.tick(ms(1500), Some(&status(BenchState::Disarmed, 0, 5)), None);
        assert!(!t.finished);
        assert!(ids(&t).contains(&MotorTestStop::ID));
        assert!(t
            .say
            .contains(&"disarmed: motor test ended. Arm again to carry on".into()));
        assert!(t.say.iter().any(|l| l.starts_with("waiting")));
        let t = u.tick(ms(3000), Some(&status(BenchState::Passthrough, 0, 6)), None);
        assert!(t.say.iter().any(|l| l.starts_with("next: motor 1,")));
        // Disarm while a motor runs: same.
        u.tick(
            ms(3100),
            Some(&status(BenchState::Passthrough, 0, 6)),
            Some(Key::Next),
        );
        let t = u.tick(ms(3200), Some(&status(BenchState::Disarmed, 0, 7)), None);
        assert!(!t.finished && ids(&t).contains(&MotorTestStop::ID));
    }

    #[test]
    fn refused_test_is_reported_and_reprompted() {
        let mut u = Uplink::new(Some(plan()));
        u.tick(ms(0), Some(&status(BenchState::Passthrough, 0, 2)), None);
        u.tick(
            ms(5),
            Some(&status(BenchState::Passthrough, 0, 2)),
            Some(Key::Next),
        );
        let refused = BenchStatus {
            last_event: BenchEvent::TestRefusedThrottle.into(),
            ..status(BenchState::Passthrough, 0, 3)
        };
        let t = u.tick(ms(50), Some(&refused), None);
        assert!(!t.finished);
        assert!(t.say.iter().any(|l| l.contains("never started")));
        assert!(t.say.iter().any(|l| l.contains("throttle not low")));
        assert!(t.say.iter().any(|l| l.starts_with("next: motor 1,")));
    }

    #[test]
    fn test_that_never_shows_up_times_out() {
        let mut u = Uplink::new(Some(plan()));
        let p = status(BenchState::Passthrough, 0, 2);
        u.tick(ms(0), Some(&p), None);
        u.tick(ms(0), Some(&p), Some(Key::Next));
        assert!(u.tick(ms(1900), Some(&p), None).say.is_empty());
        let t = u.tick(ms(2100), Some(&p), None);
        assert!(t.say.iter().any(|l| l.contains("motor 1 never started")));
        assert!(t.say.iter().any(|l| l.starts_with("next: motor 1,")));
    }

    #[test]
    fn waits_for_low_throttle_before_prompting() {
        let mut u = Uplink::new(Some(plan()));
        let high = BenchStatus {
            throttle: 0.3,
            ..status(BenchState::Passthrough, 0, 2)
        };
        let t = u.tick(ms(0), Some(&high), Some(Key::Next));
        assert!(!ids(&t).contains(&MotorTest::ID));
        assert!(t.say.iter().all(|l| !l.starts_with("next")));
        assert!(t.say.iter().any(|l| l.starts_with("not armed yet")));
    }
}
