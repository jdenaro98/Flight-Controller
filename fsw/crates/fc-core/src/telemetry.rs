//! Which flight-core outputs go on the bus (and the engineering link) on a
//! step (FW-3 WP8). Pure, so the schedule is tested on the host; the board's
//! control task asks [`Telemetry::due`] after each step and publishes what
//! it says.
//!
//! | Message | When |
//! |---|---|
//! | `VehicleState` | every [`STATE_DIV`]th step (~98 Hz) |
//! | `FlightMode` + `ModeLogicStatus` | on a change of a discrete field, at most every [`MODE_MIN_GAP_US`], and every [`MODE_PERIOD_US`] (10 Hz) |
//! | `RateCtrlStatus`, `AttCtrlStatus`, `PosCtrlStatus`, `AllocationStatus` | on the position step, every [`STATUS_DIV`]th (~49 Hz) |
//! | `HomePosition` | on a change, and every [`HOME_PERIOD_US`] |
//!
//! Mode and mode-logic status go together, so a CSV row of one always has a
//! row of the other at the same time. "Change" means the discrete fields
//! only (mode, armed, flags, failsafe reason; requested mode, RC state,
//! arming checks, landed, holds, RTL phase), not the sticks or the
//! hover-thrust estimate, which move on every step. The minimum gap keeps a
//! flickering arm check (tilt right at the limit) from flooding the link.

use crate::control_loop::{CoreOutputs, POSITION_DIV, POSITION_PHASE};
use fc_msgs::{FlightMode, HomePosition, ModeLogicStatus, TimeUs};

/// `VehicleState` every this many steps.
pub const STATE_DIV: u32 = 10;
/// `VehicleState` goes out when `step % STATE_DIV == STATE_PHASE`: half a
/// period from the status burst on the position step, to spread link load.
pub const STATE_PHASE: u32 = 5;
/// Controller statuses every this many steps, on the position step.
pub const STATUS_DIV: u32 = POSITION_DIV;
/// Mode and mode-logic status at least this often, µs.
pub const MODE_PERIOD_US: u64 = 100_000;
/// ... and on a change, but not more often than this, µs.
pub const MODE_MIN_GAP_US: u64 = 10_000;
/// Home position at least this often, µs.
pub const HOME_PERIOD_US: u64 = 1_000_000;

/// What to publish after a step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Due {
    pub state: bool,
    /// `FlightMode` and `ModeLogicStatus`.
    pub mode: bool,
    /// Rate, attitude, position controller and allocation statuses.
    pub statuses: bool,
    pub home: bool,
}

/// The fields of `FlightMode` and `ModeLogicStatus` whose change is news.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ModeKey {
    mode: u8,
    armed: bool,
    flags: u16,
    failsafe_reason: u8,
    mode_requested: u8,
    rc_ok: bool,
    rc_lost: bool,
    arm_checks: u16,
    landed: bool,
    xy_hold: bool,
    z_hold: bool,
    rtl_phase: u8,
}

impl ModeKey {
    fn of(m: &FlightMode, s: &ModeLogicStatus) -> Self {
        Self {
            mode: m.mode,
            armed: m.armed,
            flags: m.flags,
            failsafe_reason: m.failsafe_reason,
            mode_requested: s.mode_requested,
            rc_ok: s.rc_ok,
            rc_lost: s.rc_lost,
            arm_checks: s.arm_checks,
            landed: s.landed,
            xy_hold: s.xy_hold,
            z_hold: s.z_hold,
            rtl_phase: s.rtl_phase,
        }
    }
}

/// The schedule's memory between steps.
#[derive(Clone, Copy, Debug, Default)]
pub struct Telemetry {
    /// Key and time of the last mode publish.
    mode: Option<(ModeKey, TimeUs)>,
    /// Content (without `t_us`) and time of the last home publish.
    home: Option<(HomePosition, TimeUs)>,
}

impl Telemetry {
    pub const fn new() -> Self {
        Self {
            mode: None,
            home: None,
        }
    }

    /// What to publish after step number `step` (as in
    /// `StepInfo::step`), at `now_us`, given the core's outputs.
    pub fn due(&mut self, step: u32, now_us: TimeUs, out: &CoreOutputs) -> Due {
        let key = ModeKey::of(&out.mode, &out.ml_status);
        let mode = match self.mode {
            None => true,
            Some((last, t)) => {
                let age = now_us.saturating_sub(t);
                age >= MODE_PERIOD_US || (key != last && age >= MODE_MIN_GAP_US)
            }
        };
        if mode {
            self.mode = Some((key, now_us));
        }

        let home_now = HomePosition {
            t_us: 0,
            ..out.home
        };
        let home = match self.home {
            None => true,
            Some((last, t)) => {
                now_us.saturating_sub(t) >= HOME_PERIOD_US || !same_home(&last, &home_now)
            }
        };
        if home {
            self.home = Some((home_now, now_us));
        }

        Due {
            state: step % STATE_DIV == STATE_PHASE,
            mode,
            statuses: step % STATUS_DIV == POSITION_PHASE,
            home,
        }
    }
}

/// Bitwise, so a NaN latitude before the first fix doesn't read as a change
/// on every step.
fn same_home(a: &HomePosition, b: &HomePosition) -> bool {
    a.valid == b.valid
        && a.lat_rad.to_bits() == b.lat_rad.to_bits()
        && a.lon_rad.to_bits() == b.lon_rad.to_bits()
        && a.alt_m.to_bits() == b.alt_m.to_bits()
}
