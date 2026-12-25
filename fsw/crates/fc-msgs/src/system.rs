//! System and health messages (ID range 0x60-0x6F). Board-side diagnostics
//! that ride the engineering link (ICD-007); nothing in the flight core reads
//! them.

use crate::TimeUs;
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

/// Control-loop health, 1 Hz (FW-2 WP1).
///
/// Counters are cumulative since boot and wrap at 2^32, like `LinkStatus`, so
/// the PC takes differences. Times are for the second that just ended, except
/// `run_step_max_us`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LoopStatus {
    pub t_us: TimeUs,
    /// Control steps run, one per `ImuSample` (plus one per IMU timeout).
    pub steps: u32,
    /// `ImuSample`s published that the loop never stepped on, because it was
    /// still busy with an earlier one. Should stay 0.
    pub missed: u32,
    /// Steps that took longer than the step budget. Should stay 0.
    pub overruns: u32,
    /// Times no `ImuSample` arrived within the IMU timeout; the loop then ran
    /// a step with no new data and commanded the motors off.
    pub imu_timeouts: u32,
    /// Steps whose `dt` from the sample times was out of range (first sample,
    /// a gap or a time going backwards); they used the nominal `dt`.
    pub dt_rejects: u32,
    /// Control-loop rate over the last second, Hz (~978 with the ICM clock).
    pub rate_hz: f32,
    /// Mean and worst step time, µs (loop wake to command published).
    pub step_mean_us: f32,
    pub step_max_us: f32,
    /// Worst IMU INT1 edge → command published, µs.
    pub latency_max_us: f32,
    /// Worst step time since boot, µs.
    pub run_step_max_us: f32,
    /// Worst time per flight-core stage this second, µs, in run order:
    /// estimator, mode logic, position, attitude, rate, allocation
    /// (`fc_core::control_loop::Stage::ALL`).
    pub stage_max_us: [f32; 6],
}

/// Bench arming gate (FW-2 WP4, `fc_core::bench`), 10 Hz and at once on
/// every event. Lets `fc-link` show why the board did or didn't arm.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BenchStatus {
    pub t_us: TimeUs,
    /// [`BenchState`] as u8.
    pub state: u8,
    /// A `PropsOffAck` has been received since boot.
    pub props_off_ack: bool,
    /// RC is usable: `valid`, not in failsafe, and fresh.
    pub rc_ok: bool,
    /// The arm switch is in its arm position.
    pub arm_switch: bool,
    /// Throttle stick, 0..1 (0 while RC isn't usable).
    pub throttle: f32,
    /// Motor command sent to every motor in throttle passthrough, 0..1.
    pub passthrough: f32,
    /// Running motor test: ICD-005 motor number (1-based), 0 when none.
    pub test_motor: u8,
    /// Running motor test: command, 0..1.
    pub test_value: f32,
    /// Running motor test: time left, ms.
    pub test_left_ms: u16,
    /// Most recent [`BenchEvent`] as u8.
    pub last_event: u8,
    /// Events since boot, so the PC can tell a repeat of the same event.
    pub events: u32,
}

impl BenchStatus {
    pub fn state(&self) -> Option<BenchState> {
        BenchState::try_from(self.state).ok()
    }

    pub fn event(&self) -> Option<BenchEvent> {
        BenchEvent::try_from(self.last_event).ok()
    }
}

/// What the bench gate is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum BenchState {
    /// Every motor sends DShot 0.
    Disarmed = 0,
    /// Armed, RC throttle passthrough to all motors (capped).
    Passthrough = 1,
    /// Armed, one motor at the motor-test value, the others stopped (DShot 0).
    MotorTest = 2,
    /// Armed (FW-3 WP8): the motors get the flight core's command, and only
    /// while mode logic has armed too; otherwise DShot 0.
    FlightCore = 3,
}

impl From<BenchState> for u8 {
    fn from(s: BenchState) -> u8 {
        s as u8
    }
}

impl TryFrom<u8> for BenchState {
    type Error = u8;
    fn try_from(v: u8) -> Result<Self, u8> {
        Ok(match v {
            0 => Self::Disarmed,
            1 => Self::Passthrough,
            2 => Self::MotorTest,
            3 => Self::FlightCore,
            other => return Err(other),
        })
    }
}

macro_rules! bench_events {
    ($($(#[$doc:meta])* $name:ident = $v:expr,)*) => {
        /// Why the bench gate last changed (or refused to change).
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        #[repr(u8)]
        pub enum BenchEvent {
            $($(#[$doc])* $name = $v,)*
        }

        impl BenchEvent {
            /// Every event, in value order.
            pub const ALL: &'static [BenchEvent] = &[$(BenchEvent::$name,)*];
        }

        impl TryFrom<u8> for BenchEvent {
            type Error = u8;
            fn try_from(v: u8) -> Result<Self, u8> {
                match v {
                    $($v => Ok(Self::$name),)*
                    other => Err(other),
                }
            }
        }
    };
}

bench_events! {
    /// Nothing has happened since boot.
    None = 0,
    /// Props-off acknowledgement received.
    PropsOffAck = 1,
    /// Armed by the arm switch.
    Armed = 2,
    /// Arm switch flipped with the throttle above the arming limit. (RC
    /// unusable can't refuse an arm: the switch position is unknown then.)
    ArmRefusedThrottle = 11,
    /// Arm switch flipped before a props-off acknowledgement this boot.
    ArmRefusedPropsOff = 12,
    /// Arm switch flipped during a loop overrun streak.
    ArmRefusedOverrun = 13,
    /// Arm switch flipped while the parameters aren't settled: a save is
    /// running, or the boot couldn't use everything stored (M7).
    ArmRefusedParams = 14,
    /// Disarmed: arm switch moved off.
    DisarmedSwitch = 20,
    /// Disarmed: RC invalid, in failsafe, or stale.
    DisarmedRcLost = 21,
    /// Disarmed: a streak of control-loop overruns.
    DisarmedOverrun = 22,
    /// Disarmed: no uplink frame for the link timeout during a motor test.
    DisarmedLinkTimeout = 23,
    /// Disarmed: no IMU sample, the control loop timed out.
    DisarmedImuTimeout = 24,
    /// Motor test started.
    TestStarted = 30,
    /// Motor test ran its full duration.
    TestDone = 31,
    /// Motor test ended by `MotorTestStop`.
    TestStopped = 32,
    /// Motor test refused: the gate isn't armed.
    TestRefusedDisarmed = 33,
    /// Motor test refused: no such motor.
    TestRefusedMotor = 34,
    /// Motor test refused: throttle stick not low.
    TestRefusedThrottle = 35,
}

impl From<BenchEvent> for u8 {
    fn from(e: BenchEvent) -> u8 {
        e as u8
    }
}

/// Hardware-in-the-loop session state (M6, ICD-007 "HIL"), from a firmware
/// built with the `hil` feature: 1 Hz, and at once after every `HilControl`.
///
/// Counters are for the current session (zeroed by `HilControl` start) and
/// wrap at 2^32. Times are for the second that just ended. Board time is
/// `t_us`; sim time is what the sensor frames carry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HilStatus {
    /// Board time when sent.
    pub t_us: TimeUs,
    /// A session is running (between `HilControl` start and stop).
    pub running: bool,
    /// Sim time of the newest `ImuSample` received, µs.
    pub sim_t_us: TimeUs,
    /// `ImuSample` frames received this session (= control steps asked for).
    pub imu_frames: u32,
    /// Other sensor, RC and battery frames received this session.
    pub other_frames: u32,
    /// Uplink frames that failed COBS, CRC, ICD version or payload decoding.
    pub bad_frames: u32,
    /// Frames received that the board couldn't pass on (its queue was full),
    /// or sensor frames received with no session running.
    pub dropped: u32,
    /// Times no `ImuSample` arrived within the HIL timeout (500 ms of board
    /// time) while running: the board commanded the motors off.
    pub timeouts: u32,
    /// Mean and worst time from an `ImuSample` frame's last byte arriving to
    /// its `ActuatorCommand` being published, µs: the board's share of the
    /// lockstep round trip.
    pub in_to_cmd_mean_us: f32,
    pub in_to_cmd_max_us: f32,
}
