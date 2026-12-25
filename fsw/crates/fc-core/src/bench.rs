//! Bench arming gate (FW-2 WP4): the small arming state machine that lets
//! motors spin on the bench, props off, before the real mode logic (Simulink
//! model 10, M5) exists.
//!
//! Pure and clock-free like the rest of `fc-core`: the board's control task
//! calls [`BenchArming::step`] once per control step with the newest
//! `RcInput` and whether the previous step overran, and forwards uplink
//! commands from the engineering link ([`BenchArming::link`]). Every output
//! is an `ActuatorCommand`, so both bench modes use the real motor path.
//!
//! **Arms** only on a rising edge of the arm switch (seen low since boot or
//! since the last attempt, then high) and only if, at that edge:
//! - RC is usable: `valid`, not `failsafe`, and fresh ([`BenchConfig::rc_stale_us`]);
//! - the throttle stick is below [`BenchConfig::arm_thr_max`];
//! - a `PropsOffAck` has arrived over the link since boot;
//! - the loop isn't in an overrun streak;
//! - the board doesn't hold it for the parameters ([`BenchArming::hold`], M7).
//!
//! A refused edge is reported (`BenchEvent::ArmRefused*`) and the switch has
//! to go low again before the next try, so the gate never arms by itself
//! when a condition clears later.
//!
//! **Disarms** on the arm switch leaving its arm position, RC unusable,
//! [`BenchConfig::overrun_streak`] overruns in a row, an IMU timeout, or no
//! uplink frame for [`BenchConfig::link_timeout_us`] while a motor test runs.
//!
//! **While armed** the motors follow one of three outputs:
//! - *flight core* (FW-3 WP8, [`BenchArming::step_with_core`]): the flight
//!   core's command, but only while the core says armed too (mode logic's
//!   own checks passed on the same switch edge); otherwise DShot 0. The gate
//!   stays in front of mode logic until first flight (FW-3 open question 4):
//!   both must allow it before a motor spins, and every gate disarm path
//!   (switch, RC, overruns, IMU timeout) still stops the motors at once;
//! - *throttle passthrough*: every motor gets `throttle × passthrough_max`
//!   (full stick = 20 %). After arming or a motor test it only starts once
//!   the stick has been low, so it never jumps to a raised stick;
//! - *motor test*: one motor at `value` (clamped to [`BenchConfig::test_max`])
//!   for `duration_ms` (clamped to [`BenchConfig::test_max_ms`]), the others
//!   at 0 in the command. The board reads [`BenchArming::test_motor`] and
//!   stops the other motors (DShot 0) instead of leaving them at armed idle,
//!   so only the motor under test turns. Starting one needs the gate armed and
//!   the throttle stick low.

use fc_msgs::actuators::MAX_MOTORS;
use fc_msgs::{ActuatorCommand, BenchEvent, BenchState, BenchStatus, MotorTest, RcInput, TimeUs};

/// Limits and channel assignments. Defaults are the FW-2 plan's numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BenchConfig {
    /// ICD-005 `frame.num_motors`.
    pub num_motors: u8,
    /// 0-based index into `RcInput.channels` of the throttle (0..1).
    pub throttle_ch: Option<usize>,
    /// 0-based index into `RcInput.channels` of the arm switch (−1..+1).
    pub arm_ch: Option<usize>,
    /// Arm switch counts as on above this (−1..+1 scale).
    pub switch_on: f32,
    /// Arm switch counts as off (and can arm on the next edge) below this.
    pub switch_off: f32,
    /// Throttle stick must be below this to arm, start a motor test, or
    /// (re)start passthrough. ICD-005 `arm_thr_max`.
    pub arm_thr_max: f32,
    /// Passthrough motor command at full throttle stick.
    pub passthrough_max: f32,
    /// Largest motor-test command.
    pub test_max: f32,
    /// Longest motor test, ms.
    pub test_max_ms: u32,
    /// No uplink frame for this long during a motor test: disarm, µs.
    pub link_timeout_us: u64,
    /// `RcInput` older than this counts as RC lost, µs. The RC task publishes
    /// at least every 100 ms (an invalid input on timeout), so this only
    /// fires if the RC task itself stops.
    pub rc_stale_us: u64,
    /// This many overruns in a row disarm (and block arming).
    pub overrun_streak: u32,
}

impl BenchConfig {
    /// From ICD-005 `rc.map` (1-based channels for roll, pitch, yaw,
    /// throttle, arm, mode, RTL) and `frame.num_motors`.
    pub fn new(rc_map: &[u8; 7], num_motors: u8) -> Self {
        let ch = |c: u8| (1..=16).contains(&c).then(|| usize::from(c) - 1);
        Self {
            num_motors: num_motors.min(MAX_MOTORS as u8),
            throttle_ch: ch(rc_map[3]),
            arm_ch: ch(rc_map[4]),
            switch_on: 0.5,
            switch_off: -0.5,
            arm_thr_max: 0.05,
            passthrough_max: 0.20,
            test_max: 0.15,
            test_max_ms: 3_000,
            link_timeout_us: 500_000,
            rc_stale_us: 250_000,
            overrun_streak: 3,
        }
    }
}

/// A command from the PC over the engineering link (ICD-007 uplink).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LinkCommand {
    /// A valid `PropsOffAck` (the board checks the magic).
    PropsOffAck,
    MotorTest(MotorTest),
    MotorTestStop,
    /// `LinkHeartbeat`, or any other good uplink frame: only keeps the link alive.
    Heartbeat,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Test {
    /// 0-based.
    index: usize,
    value: f32,
    end_us: TimeUs,
}

/// The gate. See the module docs.
pub struct BenchArming {
    cfg: BenchConfig,
    armed: bool,
    props_off_ack: bool,
    /// The arm switch was seen off; the next "on" is a rising edge.
    switch_was_off: bool,
    overruns_in_a_row: u32,
    last_link_us: Option<TimeUs>,
    hold: bool,
    test: Option<Test>,
    /// Passthrough may follow the stick (it has been low since arming or the
    /// last motor test).
    passthrough_live: bool,
    /// The last step forwarded the flight core instead of passthrough.
    flight_core: bool,
    // From the last step, for the status and for link commands.
    rc_ok: bool,
    switch_on: bool,
    throttle: f32,
    passthrough: f32,
    last_event: BenchEvent,
    events: u32,
    /// Set when an event happens; [`BenchArming::take_event`] clears it.
    new_event: bool,
}

impl BenchArming {
    pub const fn new(cfg: BenchConfig) -> Self {
        Self {
            cfg,
            armed: false,
            props_off_ack: false,
            switch_was_off: false,
            overruns_in_a_row: 0,
            last_link_us: None,
            hold: false,
            test: None,
            passthrough_live: false,
            flight_core: false,
            rc_ok: false,
            switch_on: false,
            throttle: 0.0,
            passthrough: 0.0,
            last_event: BenchEvent::None,
            events: 0,
            new_event: false,
        }
    }

    pub fn config(&self) -> &BenchConfig {
        &self.cfg
    }

    /// New limits and channels after a parameter change (M7). Only while
    /// disarmed; ignored otherwise. The arm switch has to go off and on again,
    /// because it may be another channel now. The props-off acknowledgement
    /// stays.
    pub fn reconfigure(&mut self, cfg: BenchConfig) {
        if !self.armed {
            self.cfg = cfg;
            self.switch_was_off = false;
        }
    }

    /// Refuse to arm while `hold` is set (the parameters aren't settled, M7).
    /// Doesn't disarm.
    pub fn hold(&mut self, hold: bool) {
        self.hold = hold;
    }

    pub fn armed(&self) -> bool {
        self.armed
    }

    /// 0-based index of the motor under test while one runs (read after
    /// [`BenchArming::step`]); the board stops every other motor.
    pub fn test_motor(&self) -> Option<usize> {
        self.test.filter(|_| self.armed).map(|t| t.index)
    }

    pub fn state(&self) -> BenchState {
        match (self.armed, self.test) {
            (false, _) => BenchState::Disarmed,
            (true, None) if self.flight_core => BenchState::FlightCore,
            (true, None) => BenchState::Passthrough,
            (true, Some(_)) => BenchState::MotorTest,
        }
    }

    /// The most recent event and whether it is new since the last call.
    pub fn take_event(&mut self) -> Option<BenchEvent> {
        core::mem::take(&mut self.new_event).then_some(self.last_event)
    }

    fn event(&mut self, e: BenchEvent) {
        self.last_event = e;
        self.events = self.events.wrapping_add(1);
        self.new_event = true;
    }

    fn disarm(&mut self, why: BenchEvent) {
        self.armed = false;
        self.test = None;
        self.passthrough_live = false;
        self.event(why);
    }

    /// A good uplink frame arrived at `now_us`. Every one, whatever it holds,
    /// keeps the link alive.
    pub fn link(&mut self, cmd: LinkCommand, now_us: TimeUs) {
        self.last_link_us = Some(now_us);
        match cmd {
            LinkCommand::Heartbeat => {}
            LinkCommand::PropsOffAck => {
                if !self.props_off_ack {
                    self.props_off_ack = true;
                    self.event(BenchEvent::PropsOffAck);
                }
            }
            LinkCommand::MotorTestStop => {
                if self.test.take().is_some() {
                    self.passthrough_live = false;
                    self.event(BenchEvent::TestStopped);
                }
            }
            LinkCommand::MotorTest(t) => {
                let index = usize::from(t.motor).wrapping_sub(1);
                if !self.armed {
                    self.event(BenchEvent::TestRefusedDisarmed);
                } else if index >= usize::from(self.cfg.num_motors) {
                    self.event(BenchEvent::TestRefusedMotor);
                } else if self.throttle >= self.cfg.arm_thr_max {
                    self.event(BenchEvent::TestRefusedThrottle);
                } else {
                    let value = if t.value.is_nan() {
                        0.0
                    } else {
                        t.value.clamp(0.0, self.cfg.test_max)
                    };
                    let ms = u32::from(t.duration_ms).min(self.cfg.test_max_ms);
                    self.test = Some(Test {
                        index,
                        value,
                        end_us: now_us + u64::from(ms) * 1_000,
                    });
                    self.passthrough_live = false;
                    self.event(BenchEvent::TestStarted);
                }
            }
        }
    }

    /// One control step at `now_us`. `rc` is the newest `RcInput` (`None`
    /// before the first); `overrun` says the previous step went over budget.
    pub fn step(&mut self, now_us: TimeUs, rc: Option<&RcInput>, overrun: bool) -> ActuatorCommand {
        self.run(now_us, rc, overrun, None)
    }

    /// As [`BenchArming::step`], but while armed without a motor test the
    /// motors get `core` (the flight core's command for this step) instead of
    /// throttle passthrough, and only if `core.armed`. A motor test still
    /// takes over while it runs.
    pub fn step_with_core(
        &mut self,
        now_us: TimeUs,
        rc: Option<&RcInput>,
        overrun: bool,
        core: &ActuatorCommand,
    ) -> ActuatorCommand {
        self.run(now_us, rc, overrun, Some(core))
    }

    fn run(
        &mut self,
        now_us: TimeUs,
        rc: Option<&RcInput>,
        overrun: bool,
        core: Option<&ActuatorCommand>,
    ) -> ActuatorCommand {
        self.flight_core = core.is_some();
        self.overruns_in_a_row = if overrun {
            self.overruns_in_a_row.saturating_add(1)
        } else {
            0
        };
        let streak = self.overruns_in_a_row >= self.cfg.overrun_streak;

        let rc = rc.filter(|r| {
            r.valid && !r.failsafe && now_us.saturating_sub(r.t_us) <= self.cfg.rc_stale_us
        });
        self.rc_ok = rc.is_some();
        let channel = |i: Option<usize>| match (rc, i) {
            (Some(r), Some(i)) => r.channels.get(i).copied().filter(|v| !v.is_nan()),
            _ => None,
        };
        let switch = channel(self.cfg.arm_ch);
        self.switch_on = switch.is_some_and(|v| v > self.cfg.switch_on);
        let switch_off = switch.is_some_and(|v| v < self.cfg.switch_off);
        // No throttle channel or no RC reads as full stick, which blocks
        // arming; motors are off anyway without RC.
        self.throttle = channel(self.cfg.throttle_ch).map_or(1.0, |t| t.clamp(0.0, 1.0));
        let throttle_low = self.throttle < self.cfg.arm_thr_max;

        if self.armed {
            let link_lost = self.test.is_some()
                && self
                    .last_link_us
                    .is_none_or(|t| now_us.saturating_sub(t) > self.cfg.link_timeout_us);
            if !self.rc_ok {
                self.disarm(BenchEvent::DisarmedRcLost);
            } else if !self.switch_on {
                self.disarm(BenchEvent::DisarmedSwitch);
            } else if streak {
                self.disarm(BenchEvent::DisarmedOverrun);
            } else if link_lost {
                self.disarm(BenchEvent::DisarmedLinkTimeout);
            }
        } else if switch_off {
            self.switch_was_off = true;
        } else if self.switch_on && self.switch_was_off {
            // Rising edge: one try, then the switch must go off again.
            self.switch_was_off = false;
            if !self.props_off_ack {
                self.event(BenchEvent::ArmRefusedPropsOff);
            } else if self.hold {
                self.event(BenchEvent::ArmRefusedParams);
            } else if !throttle_low {
                self.event(BenchEvent::ArmRefusedThrottle);
            } else if streak {
                self.event(BenchEvent::ArmRefusedOverrun);
            } else {
                self.armed = true;
                self.test = None;
                self.passthrough_live = false;
                self.event(BenchEvent::Armed);
            }
        }
        // (An "on" with RC unusable can't happen here: `switch_on` needs RC.
        // Losing RC while the switch is on clears nothing, so getting RC back
        // with the switch still on is not an edge.)

        let mut cmd = ActuatorCommand::disarmed(now_us, self.cfg.num_motors);
        self.passthrough = 0.0;
        if !self.armed {
            return cmd;
        }
        cmd.armed = true;

        if let Some(t) = self.test {
            if now_us >= t.end_us {
                self.test = None;
                self.passthrough_live = false;
                self.event(BenchEvent::TestDone);
            } else {
                // `index` < num_motors was checked when the test started.
                if let Some(m) = cmd.motor.get_mut(t.index) {
                    *m = t.value;
                }
                return cmd;
            }
        }

        if let Some(core) = core {
            if !core.armed {
                return ActuatorCommand::disarmed(now_us, self.cfg.num_motors);
            }
            let n = usize::from(self.cfg.num_motors);
            for (m, &c) in cmd.motor.iter_mut().zip(&core.motor).take(n) {
                *m = c;
            }
            return cmd;
        }

        self.passthrough_live |= throttle_low;
        if self.passthrough_live {
            self.passthrough = self.throttle * self.cfg.passthrough_max;
            let n = usize::from(self.cfg.num_motors);
            for m in cmd.motor.iter_mut().take(n) {
                *m = self.passthrough;
            }
        }
        cmd
    }

    /// The control loop got no IMU sample in time: disarm. Returns the
    /// disarmed command.
    pub fn imu_timeout(&mut self, now_us: TimeUs) -> ActuatorCommand {
        if self.armed {
            self.disarm(BenchEvent::DisarmedImuTimeout);
        }
        ActuatorCommand::disarmed(now_us, self.cfg.num_motors)
    }

    /// The gate as a `BenchStatus` message stamped `now_us`.
    pub fn status(&self, now_us: TimeUs) -> BenchStatus {
        let (test_motor, test_value, test_left_ms) = self.test.map_or((0, 0.0, 0), |t| {
            let left = t.end_us.saturating_sub(now_us) / 1_000;
            (
                t.index as u8 + 1,
                t.value,
                left.min(u64::from(u16::MAX)) as u16,
            )
        });
        BenchStatus {
            t_us: now_us,
            state: self.state().into(),
            props_off_ack: self.props_off_ack,
            rc_ok: self.rc_ok,
            arm_switch: self.switch_on,
            throttle: if self.rc_ok { self.throttle } else { 0.0 },
            passthrough: self.passthrough,
            test_motor,
            test_value,
            test_left_ms,
            last_event: self.last_event.into(),
            events: self.events,
        }
    }
}
