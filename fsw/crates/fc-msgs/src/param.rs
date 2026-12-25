//! ICD-007 "Parameters" (M7): reading and changing the vehicle configuration
//! (ICD-005) over the engineering link. The board side is
//! `fc_core::param_server`, the PC side `fc-param-client`.
//!
//! A parameter is named by its index in the board's table, one element per
//! message, values as `f64`. The PC learns the table from [`ParamInfo`]
//! instead of having it built in, so a tool works with any firmware. Because
//! an index only means something for one table, writes and commands carry
//! [`ParamStatus::table`] and the board refuses any other.

use crate::TimeUs;
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

/// PC → board: send something. Always allowed, armed or not.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ParamRequest {
    /// [`ParamRequest::STATUS`], [`ParamRequest::INFO`] or [`ParamRequest::VALUES`].
    pub what: u8,
    /// First parameter index (`INFO`, `VALUES`).
    pub first: u16,
    /// How many parameters; the board stops at the end of its table.
    pub count: u16,
}

impl ParamRequest {
    /// Answered with one [`ParamStatus`].
    pub const STATUS: u8 = 0;
    /// Answered with one [`ParamInfo`] per parameter.
    pub const INFO: u8 = 1;
    /// Answered with one [`ParamValue`] per element.
    pub const VALUES: u8 = 2;
}

/// PC → board: change one element of the staged set. Answered with a
/// [`ParamAck`]. Nothing the vehicle uses changes until [`ParamCommand::APPLY`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ParamWrite {
    pub table: u32,
    pub index: u16,
    pub element: u8,
    pub value: f64,
}

/// PC → board: act on a whole set. Answered with a [`ParamAck`], then a
/// [`ParamStatus`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ParamCommand {
    pub table: u32,
    pub op: u8,
}

impl ParamCommand {
    /// Check the staged set and fly it from now on. Disarmed only.
    pub const APPLY: u8 = 1;
    /// Write the set in use to flash. Disarmed only, and only with nothing
    /// staged: what is saved is what was applied.
    pub const SAVE: u8 = 2;
    /// Drop the staged changes.
    pub const DISCARD: u8 = 3;
    /// Stage the firmware's defaults.
    pub const DEFAULTS: u8 = 4;
    /// Restart the board, for the parameters that need it. Disarmed only.
    /// The ack goes out first.
    pub const REBOOT: u8 = 5;
}

/// Board → PC: the answer to a [`ParamWrite`] or [`ParamCommand`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ParamAck {
    /// 0 for a write, else the [`ParamCommand`] op.
    pub op: u8,
    /// [`ParamResult`] as u8.
    pub result: u8,
    /// The parameter it is about: the one written, or for
    /// [`ParamResult::Conflict`] the one to look at. `u16::MAX` = none.
    pub index: u16,
    pub element: u8,
}

/// Board → PC: one entry of the parameter table.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ParamInfo {
    pub index: u16,
    /// ICD-005 name, ASCII, padded with zeros.
    pub name: [u8; 24],
    /// ASCII, padded with zeros.
    pub unit: [u8; 12],
    /// 0 `f32`, 1 `f64`, 2 `u8`, 3 `bool`.
    pub kind: u8,
    /// Elements.
    pub len: u8,
    /// Bit 0: takes effect at the next boot.
    pub flags: u8,
    pub min: f64,
    pub max: f64,
}

/// Board → PC: one element of the staged set.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ParamValue {
    pub index: u16,
    pub element: u8,
    pub value: f64,
    /// What the firmware would use without a stored value.
    pub default: f64,
}

/// Board → PC: the state of the parameter system.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ParamStatus {
    /// Board time when sent.
    pub t_us: TimeUs,
    /// Identifies this firmware's table (names, types, sizes, order).
    pub table: u32,
    /// Parameters in the table.
    pub count: u16,
    /// Some staged value differs from the set in use.
    pub staged: bool,
    /// The set in use differs from what the next boot would load.
    pub unsaved: bool,
    /// An applied change waits for a reboot.
    pub reboot_needed: bool,
    /// [`ParamStored`] as u8: what the boot found in flash.
    pub stored: u8,
    /// Stored parameters the boot had to drop.
    pub skipped: u16,
    /// The board won't arm until the parameters are saved (or it restarts
    /// with good ones), because the boot couldn't use everything stored.
    pub arming_blocked: bool,
}

impl ParamStatus {
    pub fn stored(&self) -> Option<ParamStored> {
        ParamStored::from_u8(self.stored)
    }
}

macro_rules! codes {
    ($(#[$meta:meta])* $ty:ident { $($(#[$doc:meta])* $name:ident = $v:expr,)* }) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        #[repr(u8)]
        pub enum $ty {
            $($(#[$doc])* $name = $v,)*
        }

        impl $ty {
            pub const fn from_u8(v: u8) -> Option<Self> {
                match v {
                    $($v => Some(Self::$name),)*
                    _ => None,
                }
            }
        }
    };
}

codes! {
    /// Outcome of a write or a command.
    ParamResult {
        Ok = 0,
        /// The index comes from another firmware's table: list it again.
        WrongTable = 1,
        /// No such parameter, element or command.
        Unknown = 2,
        /// NaN, infinite, or a fraction for a whole-number parameter.
        NotANumber = 3,
        OutOfRange = 4,
        /// The values contradict each other; `index` says where to look.
        Conflict = 5,
        /// Not while armed.
        Armed = 6,
        /// Save: apply (or discard) the staged changes first.
        NotApplied = 7,
        /// The flash didn't take it. The set saved before is still there.
        FlashError = 8,
        /// No room left until the next boot.
        FlashFull = 9,
        /// This build has no parameter storage (`hil` builds).
        NoStorage = 10,
        /// The control task didn't answer.
        Busy = 11,
    }
}

codes! {
    /// What the boot found in flash.
    ParamStored {
        /// Nothing: the firmware's defaults.
        None = 0,
        Loaded = 1,
        /// Loaded, but some stored parameters had to be dropped, or a later
        /// save was cut short.
        Partly = 2,
        /// Something is stored but can't be used: defaults.
        Unusable = 3,
    }
}
