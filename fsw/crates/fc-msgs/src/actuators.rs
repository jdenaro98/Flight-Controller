//! ICD-004 actuator bus: what the flight core asks the motors for.
//!
//! The flight core knows nothing about DShot or PWM, and the ESC driver knows
//! nothing about thrust: `motor[i]` is a thrust-linearized 0..1 command, and
//! the driver maps it linearly onto its protocol's range (ICD-004 "Driver
//! mapping").

use crate::TimeUs;
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

/// Most motors a command can carry (quad, hex, octo).
pub const MAX_MOTORS: usize = 8;

/// Motor command, once per control-loop step (1 kHz nominal).
///
/// `Default` is disarmed with every motor at 0, which is what the topic holds
/// before the control loop runs and what an output driver must fall back to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ActuatorCommand {
    /// Time the command was computed, µs.
    pub t_us: TimeUs,
    /// 0..1 per motor, index = ICD-005 motor index. Unused slots are 0.
    pub motor: [f32; MAX_MOTORS],
    /// From the vehicle config (`frame.num_motors`).
    pub num_motors: u8,
    /// When false the driver outputs the protocol's disarmed value (DShot 0,
    /// PWM min) whatever `motor` says.
    pub armed: bool,
}

impl ActuatorCommand {
    /// Disarmed, every motor 0, stamped `t_us`.
    pub fn disarmed(t_us: TimeUs, num_motors: u8) -> Self {
        Self {
            t_us,
            num_motors,
            ..Self::default()
        }
    }
}

/// Per-motor speed from the ESCs (ICD-004, optional): bidirectional DShot
/// eRPM or ESC telemetry. Used later by RPM notch filtering and autotune.
/// Nothing publishes it in FW-2 (bidirectional DShot is the WP2 stretch).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ActuatorFeedback {
    /// Time the speeds were received, µs.
    pub t_us: TimeUs,
    /// Mechanical speed, rev/min: electrical RPM already divided by
    /// `esc.pole_pairs` (ICD-005). Index = ICD-005 motor index.
    pub rpm: [f32; MAX_MOTORS],
    /// `rpm[i]` is fresh and passed its checksum.
    pub valid: [bool; MAX_MOTORS],
}
