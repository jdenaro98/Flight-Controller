//! Message IDs for the engineering link, HIL link and logs.
//!
//! The ranges are reserved now (FW-1 WP2) so later ICDs slot in without
//! renumbering anything already on the wire. An ID, once used, is never
//! reassigned to a different message.

use core::ops::RangeInclusive;

/// Sensors (ICD-001).
pub const SENSORS: RangeInclusive<u8> = 0x01..=0x1F;
/// Vehicle state and control chain (ICD-002, ICD-003).
pub const STATE_CONTROL: RangeInclusive<u8> = 0x20..=0x2F;
/// Actuators (ICD-004).
pub const ACTUATORS: RangeInclusive<u8> = 0x30..=0x3F;
/// Power and ESC telemetry.
pub const POWER: RangeInclusive<u8> = 0x40..=0x4F;
/// Navigation and mission.
pub const NAVIGATION: RangeInclusive<u8> = 0x50..=0x5F;
/// System and health.
pub const SYSTEM: RangeInclusive<u8> = 0x60..=0x6F;
/// Link control (heartbeat, acks, ...).
pub const LINK: RangeInclusive<u8> = 0xF0..=0xFF;

pub const IMU_SAMPLE: u8 = 0x01;
pub const MAG_SAMPLE: u8 = 0x02;
pub const BARO_SAMPLE: u8 = 0x03;
pub const GPS_FIX: u8 = 0x04;
pub const RC_INPUT: u8 = 0x05;
/// ICD-002, estimator output (FW-3).
pub const VEHICLE_STATE: u8 = 0x20;
/// ICD-002, origin of the N frame.
pub const HOME_POSITION: u8 = 0x21;
/// ICD-003, from mode logic.
pub const FLIGHT_MODE: u8 = 0x22;
/// ICD-003.
pub const POSITION_SETPOINT: u8 = 0x23;
/// ICD-003.
pub const ATTITUDE_SETPOINT: u8 = 0x24;
/// ICD-003.
pub const RATE_SETPOINT: u8 = 0x25;
/// ICD-003, rate controller → allocation.
pub const TORQUE_THRUST_DEMAND: u8 = 0x26;
/// ICD-003, allocation → rate controller.
pub const ALLOCATION_STATUS: u8 = 0x27;
/// ICD-003, rate loop terms (logging, autotune).
pub const RATE_CTRL_STATUS: u8 = 0x28;
/// ICD-003, allocation detail (logging, tuning).
pub const ALLOC_LOG: u8 = 0x29;
/// ICD-003, attitude loop error and limits.
pub const ATT_CTRL_STATUS: u8 = 0x2A;
/// ICD-003, position/velocity loop setpoints and limits.
pub const POS_CTRL_STATUS: u8 = 0x2B;
/// ICD-003, mode logic request, checks, land detector.
pub const MODE_LOGIC_STATUS: u8 = 0x2C;
/// ICD-004.
pub const ACTUATOR_COMMAND: u8 = 0x30;
/// ICD-004, optional ESC speed feedback.
pub const ACTUATOR_FEEDBACK: u8 = 0x31;
/// Defined in ICD-001 but numbered with power, where `EscTelemetry` will join it.
pub const BATTERY_STATUS: u8 = 0x40;
/// Control-loop health (FW-2 WP1), carried on the engineering link (ICD-007).
pub const LOOP_STATUS: u8 = 0x60;
/// Bench arming gate state (FW-2 WP4), carried on the engineering link.
pub const BENCH_STATUS: u8 = 0x61;
/// HIL session state from the board (M6, ICD-007 "HIL").
pub const HIL_STATUS: u8 = 0x62;
/// Parameters (M7, ICD-007 "Parameters"), board → PC.
pub const PARAM_STATUS: u8 = 0x63;
pub const PARAM_INFO: u8 = 0x64;
pub const PARAM_VALUE: u8 = 0x65;
pub const PARAM_ACK: u8 = 0x66;
/// Engineering link health (ICD-007).
pub const LINK_STATUS: u8 = 0xF0;
/// PC → board (ICD-007 uplink, FW-2 WP4): spin one motor on the bench.
pub const MOTOR_TEST: u8 = 0xF1;
/// PC → board: end a motor test now.
pub const MOTOR_TEST_STOP: u8 = 0xF2;
/// PC → board: the operator confirms the props are off for this boot.
pub const PROPS_OFF_ACK: u8 = 0xF3;
/// PC → board: the PC tool is alive (keeps a motor test running).
pub const LINK_HEARTBEAT: u8 = 0xF4;
/// PC → board (M6, ICD-007 "HIL"): start or stop a HIL session. HIL builds only.
pub const HIL_CONTROL: u8 = 0xF5;
/// Parameters (M7, ICD-007 "Parameters"), PC → board.
pub const PARAM_REQUEST: u8 = 0xF6;
pub const PARAM_WRITE: u8 = 0xF7;
pub const PARAM_COMMAND: u8 = 0xF8;
