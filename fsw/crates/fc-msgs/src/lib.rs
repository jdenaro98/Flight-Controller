//! Message types defined by the ICDs in docs/icd/. Shared by the flight
//! software, the SIL harness and ground tools, so it has no dependencies on
//! hardware or on the rest of the workspace.
//!
//! Conventions come from ICD-000: SI units, body frame `B` (FRD) or NED `N`,
//! `f32` in the flight core, `t_us` = microseconds since boot at the moment
//! the data was **sampled**, and a `valid` flag on every sensor message that
//! consumers must check. Field names and order match the ICD tables and the
//! Simulink buses in `models/common/define_buses.m`.
//!
//! Every message derives `serde` (encoded with `postcard` on the engineering
//! and HIL links) and postcard's `MaxSize`, so link code can size its buffers
//! at compile time. With the `defmt` feature they also derive `defmt::Format`.
//!
//! Changing a field's type, order or meaning breaks the wire format: bump the
//! ICD's major version and its `ICD_*_MAJOR` constant here in the same change.
#![no_std]

pub mod actuators;
pub mod control;
pub mod id;
pub mod link;
pub mod param;
pub mod sensors;
pub mod state;
pub mod system;

pub use actuators::{ActuatorCommand, ActuatorFeedback};
pub use control::{
    AllocLog, AllocationStatus, AttCtrlStatus, AttitudeSetpoint, FlightMode, ModeLogicStatus, PosCtrlStatus, PositionSetpoint, RateCtrlStatus, RateSetpoint,
    TorqueThrustDemand,
};
pub use link::{HilControl, LinkHeartbeat, LinkStatus, MotorTest, MotorTestStop, PropsOffAck};
pub use param::{
    ParamAck, ParamCommand, ParamInfo, ParamRequest, ParamResult, ParamStatus, ParamStored,
    ParamValue, ParamWrite,
};
pub use postcard::experimental::max_size::MaxSize;
pub use sensors::{BaroSample, BatteryStatus, FixType, GpsFix, ImuSample, MagSample, RcInput};
pub use state::{HomePosition, VehicleState};
pub use system::{BenchEvent, BenchState, BenchStatus, HilStatus, LoopStatus};

/// Microseconds since boot (ICD-000). The embassy time driver ticks at 1 MHz,
/// so on the target this is `Instant::as_micros()`.
pub type TimeUs = u64;

/// A 3-vector ordered x, y, z (ICD-000). The frame is in the field name.
pub type Vec3 = [f32; 3];

/// Major version of ICD-001 (sensor bus). Draft v0.1, so 0 until it is frozen.
pub const ICD_001_MAJOR: u8 = 0;

/// Major version of ICD-002 (vehicle state). Draft v0.1, so 0.
pub const ICD_002_MAJOR: u8 = 0;

/// Major version of ICD-003 (control chain). Draft v0.1, so 0.
pub const ICD_003_MAJOR: u8 = 0;

/// Major version of ICD-004 (actuator bus). Draft v0.1, so 0.
pub const ICD_004_MAJOR: u8 = 0;

/// Major version of ICD-007 (engineering link). Draft, so 0.
pub const ICD_007_MAJOR: u8 = 0;

/// What every message carries for the topic bus and the links.
///
/// `ID` is unique across all ICDs (ranges in [`id`]); `ICD_MAJOR` goes in the
/// link frame header so the PC tool and the HIL side reject a layout they
/// don't know.
pub trait Message:
    Clone + serde::Serialize + serde::de::DeserializeOwned + MaxSize + Sized
{
    /// Link and log message ID, see [`id`].
    const ID: u8;
    /// Major version of the ICD that defines the message.
    const ICD_MAJOR: u8;
    /// Name as written in the ICD and the Simulink bus.
    const NAME: &'static str;
}

macro_rules! impl_message {
    ($($ty:ident => $id:expr, $major:expr;)*) => {
        $(
            impl Message for $ty {
                const ID: u8 = $id;
                const ICD_MAJOR: u8 = $major;
                const NAME: &'static str = stringify!($ty);
            }
        )*
    };
}

impl_message! {
    ImuSample => id::IMU_SAMPLE, ICD_001_MAJOR;
    MagSample => id::MAG_SAMPLE, ICD_001_MAJOR;
    BaroSample => id::BARO_SAMPLE, ICD_001_MAJOR;
    GpsFix => id::GPS_FIX, ICD_001_MAJOR;
    RcInput => id::RC_INPUT, ICD_001_MAJOR;
    BatteryStatus => id::BATTERY_STATUS, ICD_001_MAJOR;
    VehicleState => id::VEHICLE_STATE, ICD_002_MAJOR;
    HomePosition => id::HOME_POSITION, ICD_002_MAJOR;
    FlightMode => id::FLIGHT_MODE, ICD_003_MAJOR;
    PositionSetpoint => id::POSITION_SETPOINT, ICD_003_MAJOR;
    AttitudeSetpoint => id::ATTITUDE_SETPOINT, ICD_003_MAJOR;
    RateSetpoint => id::RATE_SETPOINT, ICD_003_MAJOR;
    TorqueThrustDemand => id::TORQUE_THRUST_DEMAND, ICD_003_MAJOR;
    AllocationStatus => id::ALLOCATION_STATUS, ICD_003_MAJOR;
    RateCtrlStatus => id::RATE_CTRL_STATUS, ICD_003_MAJOR;
    AllocLog => id::ALLOC_LOG, ICD_003_MAJOR;
    AttCtrlStatus => id::ATT_CTRL_STATUS, ICD_003_MAJOR;
    PosCtrlStatus => id::POS_CTRL_STATUS, ICD_003_MAJOR;
    ModeLogicStatus => id::MODE_LOGIC_STATUS, ICD_003_MAJOR;
    ActuatorCommand => id::ACTUATOR_COMMAND, ICD_004_MAJOR;
    ActuatorFeedback => id::ACTUATOR_FEEDBACK, ICD_004_MAJOR;
    LoopStatus => id::LOOP_STATUS, ICD_007_MAJOR;
    BenchStatus => id::BENCH_STATUS, ICD_007_MAJOR;
    HilStatus => id::HIL_STATUS, ICD_007_MAJOR;
    LinkStatus => id::LINK_STATUS, ICD_007_MAJOR;
    MotorTest => id::MOTOR_TEST, ICD_007_MAJOR;
    MotorTestStop => id::MOTOR_TEST_STOP, ICD_007_MAJOR;
    PropsOffAck => id::PROPS_OFF_ACK, ICD_007_MAJOR;
    LinkHeartbeat => id::LINK_HEARTBEAT, ICD_007_MAJOR;
    HilControl => id::HIL_CONTROL, ICD_007_MAJOR;
    ParamStatus => id::PARAM_STATUS, ICD_007_MAJOR;
    ParamInfo => id::PARAM_INFO, ICD_007_MAJOR;
    ParamValue => id::PARAM_VALUE, ICD_007_MAJOR;
    ParamAck => id::PARAM_ACK, ICD_007_MAJOR;
    ParamRequest => id::PARAM_REQUEST, ICD_007_MAJOR;
    ParamWrite => id::PARAM_WRITE, ICD_007_MAJOR;
    ParamCommand => id::PARAM_COMMAND, ICD_007_MAJOR;
}
