//! ICD-007 engineering link: messages about the link itself.

use crate::TimeUs;
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

/// Link health from the board, 1 Hz. Counters are cumulative since boot and
/// wrap at 2^32, so the PC computes per-second rates from differences.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LinkStatus {
    pub t_us: TimeUs,
    /// Frames handed to the UART, this one excluded.
    pub frames_sent: u32,
    /// `ImuSample`s published on the bus that the link never sent, because
    /// the link was busy when the next one replaced it.
    pub imu_missed: u32,
    /// Frames that failed to encode or to send.
    pub tx_errors: u32,
    /// `ActuatorCommand`s the link should have sent (every
    /// `ACTUATOR_LINK_DIV`th) but skipped because it was busy (FW-2 WP5).
    pub actuator_missed: u32,
    /// Bytes handed to the UART, delimiters included, this frame excluded
    /// (FW-2 WP5). The PC compares it with what it received to find bytes lost
    /// between the UART and the PC (ST-LINK buffer, USB).
    pub bytes_sent: u32,
}

// ---------------------------------------------------------------------------
// PC → board (the uplink, FW-2 WP4). Same frame as the board → PC direction,
// received on USART3 RX (PD9) from the ST-LINK VCP.
// ---------------------------------------------------------------------------

/// Spin one motor on the bench (FW-2 WP4). Only acted on while the bench gate
/// is armed (RC arm switch), with the throttle stick low; otherwise the board
/// refuses it and says why in `BenchStatus`. The board clamps `value` to its
/// motor-test limit (0.15) and `duration_ms` to 3000, and ends the test early
/// on `MotorTestStop`, a disarm, or no uplink frame for the link timeout.
/// While a test runs the board stops the other motors (DShot 0), so only the
/// motor under test turns.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MotorTest {
    /// ICD-005 motor number, **1-based** as in the ICD (1 FR, 2 RL, 3 FL,
    /// 4 RR): motor 1 is `ActuatorCommand.motor[0]`.
    pub motor: u8,
    /// ICD-004 motor command, 0..1 (before the driver's idle mapping).
    pub value: f32,
    pub duration_ms: u16,
}

/// End a running motor test. The gate stays armed (motors at idle).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MotorTestStop {}

/// The operator confirms the props are off. The bench gate won't arm until it
/// has had one since boot. `magic` must be [`PropsOffAck::MAGIC`], so a
/// corrupted or misrouted frame can't stand in for it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PropsOffAck {
    pub magic: u32,
}

impl PropsOffAck {
    /// "PROP" in ASCII.
    pub const MAGIC: u32 = 0x5052_4F50;

    pub const fn new() -> Self {
        Self { magic: Self::MAGIC }
    }

    pub const fn is_valid(&self) -> bool {
        self.magic == Self::MAGIC
    }
}

/// The PC tool is alive. `fc-link` sends one every 100 ms while it may
/// command motors; a running motor test stops (and the gate disarms) when no
/// uplink frame of any kind has arrived for the link timeout.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LinkHeartbeat {
    /// PC milliseconds since the tool started, for logs only.
    pub pc_ms: u32,
}

/// Start or stop a hardware-in-the-loop session (M6, ICD-007 "HIL"). Only a
/// firmware built with the `hil` feature acts on it; a flight build drops it
/// like any unknown uplink frame. `magic` must be [`HilControl::MAGIC`].
///
/// `Start` puts the flight core back in its boot state (disarmed, estimator
/// re-initialised) and zeroes the session counters, so every simulation run
/// starts the same way, with sim time from 0, without reflashing. `Stop`
/// commands the motors off and ends the session; sensor frames are ignored
/// until the next `Start`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HilControl {
    /// [`HilControl::START`] or [`HilControl::STOP`]; anything else is ignored.
    pub command: u8,
    pub magic: u32,
}

impl HilControl {
    /// "HIL!" in ASCII.
    pub const MAGIC: u32 = 0x4849_4C21;
    pub const START: u8 = 1;
    pub const STOP: u8 = 2;

    pub const fn start() -> Self {
        Self {
            command: Self::START,
            magic: Self::MAGIC,
        }
    }

    pub const fn stop() -> Self {
        Self {
            command: Self::STOP,
            magic: Self::MAGIC,
        }
    }

    /// Right magic and a known command.
    pub const fn is_valid(&self) -> bool {
        self.magic == Self::MAGIC && (self.command == Self::START || self.command == Self::STOP)
    }
}
