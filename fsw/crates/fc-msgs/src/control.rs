//! ICD-003 control chain: mode logic → position → attitude → rate →
//! allocation, plus the controllers' status messages (logging and tuning).
//! Field names and order match the Simulink buses in `models/fsw/*_buses.m`.
//!
//! "Normalized" torque and thrust are ICD-003's: torque 1 on an axis is the
//! moment from moving every motor's thrust by half of full thrust in the
//! direction that helps that axis; thrust is the 0..1 collective.

use crate::{TimeUs, Vec3};
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

/// `FlightMode.flags` bits (ICD-003).
pub mod flags {
    pub const RATE_CTRL: u16 = 1 << 0;
    pub const ATT_CTRL: u16 = 1 << 1;
    pub const VEL_CTRL: u16 = 1 << 2;
    pub const POS_CTRL: u16 = 1 << 3;
    /// On the ground: integrators held.
    pub const INTEGRATORS_FROZEN: u16 = 1 << 4;
    pub const AIRMODE: u16 = 1 << 5;
}

/// `FlightMode.mode` values (ICD-003).
pub mod mode {
    pub const DISARMED: u8 = 0;
    pub const ACRO: u8 = 1;
    pub const ANGLE: u8 = 2;
    pub const ALT_HOLD: u8 = 3;
    pub const POS_HOLD: u8 = 4;
    pub const RTL: u8 = 5;
    pub const LAND: u8 = 6;
    pub const FAILSAFE: u8 = 7;
    pub const AUTOTUNE: u8 = 8;
}

/// ICD-003 `FlightMode`, 500 Hz from mode logic.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FlightMode {
    pub t_us: TimeUs,
    /// See [`mode`].
    pub mode: u8,
    pub armed: bool,
    /// See [`flags`].
    pub flags: u16,
    /// 0 none, 1 rc_loss, 2 low_batt, 3 estimator, 4 geofence, 5 sensor.
    pub failsafe_reason: u8,
}

impl FlightMode {
    pub fn has(&self, flag: u16) -> bool {
        self.flags & flag != 0
    }
}

/// ICD-003 `PositionSetpoint`, 50 Hz. NaN = not given (see the ICD).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PositionSetpoint {
    pub t_us: TimeUs,
    /// m, N. NaN in an axis = not controlled in position.
    pub pos_n: Vec3,
    /// m/s, N. Feed-forward, or the setpoint when pos is NaN.
    pub vel_n: Vec3,
    /// m/s², N. Feed-forward.
    pub accel_n: Vec3,
    /// rad. NaN = hold / use `yaw_rate`.
    pub yaw_rad: f32,
    /// rad/s about N down.
    pub yaw_rate: f32,
    /// Normalized collective that hovers (mode logic's estimate); NaN = use
    /// the `pos.hover_thrust` parameter.
    pub hover_thrust: f32,
}

/// ICD-003 `AttitudeSetpoint`, 500 Hz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AttitudeSetpoint {
    pub t_us: TimeUs,
    /// N←B, scalar first.
    pub q_nb_sp: [f32; 4],
    /// rad/s about N down.
    pub yaw_rate_ff: f32,
    /// Normalized collective 0..1.
    pub thrust: f32,
}

/// ICD-003 `RateSetpoint`, 1 kHz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RateSetpoint {
    pub t_us: TimeUs,
    /// rad/s, B.
    pub rate_b_sp: Vec3,
    pub thrust: f32,
}

/// ICD-003 `TorqueThrustDemand`, 1 kHz → allocation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TorqueThrustDemand {
    /// Of the `VehicleState` the rates came from.
    pub t_us: TimeUs,
    /// Normalized, −1..+1, B (roll, pitch, yaw).
    pub torque_b: Vec3,
    /// Normalized collective 0..1.
    pub thrust: f32,
}

/// ICD-003 `AllocationStatus`, 1 kHz, allocation → next rate step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AllocationStatus {
    pub t_us: TimeUs,
    /// Roll, pitch, yaw, thrust could not be delivered this step.
    pub saturated: [bool; 4],
}

/// `RateCtrlStatus` (ICD-003), the rate loop's terms and anti-windup flags.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RateCtrlStatus {
    pub t_us: TimeUs,
    pub p: Vec3,
    pub i: Vec3,
    pub d: Vec3,
    pub ff: Vec3,
    pub frozen: [bool; 3],
    pub clamped: [bool; 3],
    pub active: bool,
    pub nonfinite_count: u32,
}

/// `AllocLog` (ICD-003), allocation's per-step detail for logging and tuning.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AllocLog {
    pub t_us: TimeUs,
    /// Per-motor thrust after desaturation, 0..1 of full thrust.
    pub thrust_norm: [f32; 8],
    /// Thrust, roll, pitch, yaw actually delivered (normalized).
    pub achieved: [f32; 4],
    /// Factor applied to the roll/pitch demand (1 = in full).
    pub rp_scale: f32,
    /// Factor applied to the yaw demand.
    pub yaw_scale: f32,
    /// Collective added (+) or removed (−) to make room.
    pub thrust_shift: f32,
    pub airmode: bool,
    pub active: bool,
    pub nonfinite_count: u32,
}

/// `AttCtrlStatus` (ICD-003), 500 Hz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AttCtrlStatus {
    pub t_us: TimeUs,
    /// Attitude error 2·vec(q_e) after the tilt-priority blend, rad.
    pub err_b: Vec3,
    /// Rate setpoint clamped at `att.rate_limit`.
    pub limited: [bool; 3],
    pub active: bool,
    pub nonfinite_count: u32,
}

/// `PosCtrlStatus` (ICD-003), 50 Hz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PosCtrlStatus {
    pub t_us: TimeUs,
    /// Velocity setpoint after its limits, m/s, N.
    pub vel_sp: Vec3,
    /// Acceleration setpoint after the tilt/thrust limits, m/s², N.
    pub acc_sp: Vec3,
    /// Velocity integrator, m/s².
    pub integ: Vec3,
    /// Axis under position control.
    pub pos_ctrl: [bool; 3],
    pub vel_limited: [bool; 3],
    pub acc_limited: [bool; 3],
    /// Integrator held.
    pub frozen: [bool; 3],
    /// Lost position or velocity control because the estimate isn't valid.
    pub degraded: [bool; 3],
    /// Commanded thrust-axis tilt, rad.
    pub tilt_rad: f32,
    pub active: bool,
    pub nonfinite_count: u32,
}

/// `ModeLogicStatus` (ICD-003), 500 Hz, telemetry and logging.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ModeLogicStatus {
    pub t_us: TimeUs,
    /// Mode the switches ask for.
    pub mode_requested: u8,
    pub rc_ok: bool,
    pub rc_lost: bool,
    /// Failing arming checks, 0 = ready: bit0 RC, bit1 throttle, bit2
    /// attitude, bit3 tilt/state, bit4 battery low, bit5 requested mode
    /// unavailable, bit6 arm switch not seen low.
    pub arm_checks: u16,
    pub landed: bool,
    /// Filtered cell voltage, V.
    pub batt_v_cell: f32,
    pub batt_low: bool,
    pub batt_crit: bool,
    /// Hover-thrust estimate (normalized).
    pub hover_thrust: f32,
    pub xy_hold: bool,
    pub z_hold: bool,
    /// 0 climb, 1 return, 2 settle over home, 3 done (land).
    pub rtl_phase: u8,
    /// Smoothed roll, pitch, yaw, throttle.
    pub sticks: [f32; 4],
    pub nonfinite_count: u32,
}
