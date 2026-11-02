//! ICD-001 sensor bus: what every IMU, compass, baro, GPS, RC and battery
//! driver outputs, already rotated into body frame `B`, calibrated and in SI
//! units. The estimator never knows which part produced them.
//!
//! `Default` gives an all-zero message with `valid = false`, which is what a
//! topic holds before its driver publishes anything.

use crate::{TimeUs, Vec3};
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

/// IMU sample, 1 kHz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ImuSample {
    /// Sample time, µs. Mid-point of the decimation window (Stage B).
    pub t_us: TimeUs,
    /// Body rates, rad/s, `B`. Filtered/decimated, static bias removed.
    pub gyro_b: Vec3,
    /// Specific force, m/s², `B`. Reads `[0, 0, -9.81]` level and at rest.
    pub accel_b: Vec3,
    /// Newest raw-rate gyro sample before decimation, rad/s, `B`. Equals
    /// `gyro_b` at 1 kHz ODR with no decimation (Stage A).
    pub gyro_raw_b: Vec3,
    /// Die temperature, °C. Diagnostics only.
    pub temp_c: f32,
    /// Saturated samples since the last message.
    pub clip_count: u16,
    /// False if the driver saw a fault this period.
    pub valid: bool,
    /// 0..N-1, for redundant IMUs.
    pub instance: u8,
}

/// Magnetometer sample, 50-100 Hz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MagSample {
    pub t_us: TimeUs,
    /// Field, gauss, `B`. Raw (uncalibrated) until mag calibration in M7.
    pub field_b: Vec3,
    pub valid: bool,
    /// The GPS-mast compass is instance 0.
    pub instance: u8,
}

/// Barometer sample, 25-50 Hz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BaroSample {
    pub t_us: TimeUs,
    /// Static pressure, Pa.
    pub pressure_pa: f32,
    /// Sensor temperature, °C.
    pub temp_c: f32,
    pub valid: bool,
}

/// GNSS fix, 5-10 Hz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GpsFix {
    /// Time of fix, µs. Receive time until PPS alignment exists.
    pub t_us: TimeUs,
    /// WGS-84 latitude, rad. `f64`: `f32` only resolves ~1 m at Earth scale.
    pub lat_rad: f64,
    /// WGS-84 longitude, rad.
    pub lon_rad: f64,
    /// Height above the ellipsoid, m.
    pub alt_m: f32,
    /// Velocity, m/s, `N` (NED).
    pub vel_n: Vec3,
    /// Receiver's horizontal accuracy estimate, m.
    pub h_acc_m: f32,
    /// Receiver's vertical accuracy estimate, m.
    pub v_acc_m: f32,
    /// Receiver's speed accuracy estimate, m/s.
    pub s_acc_mps: f32,
    pub num_sats: u8,
    /// ICD-001 fix type as a raw `u8`, so the wire value matches the Simulink
    /// bus. Use [`GpsFix::fix`] to read it as a [`FixType`].
    pub fix_type: u8,
    pub valid: bool,
}

impl GpsFix {
    /// `fix_type` decoded; `None` for a value ICD-001 doesn't define.
    pub fn fix(&self) -> Option<FixType> {
        FixType::try_from(self.fix_type).ok()
    }
}

/// ICD-001 `GpsFix.fix_type` values. 1 is unused (u-blox dead reckoning is
/// reported as no fix).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum FixType {
    None = 0,
    Fix2d = 2,
    Fix3d = 3,
    Dgps = 4,
    RtkFloat = 5,
    RtkFixed = 6,
}

impl From<FixType> for u8 {
    fn from(f: FixType) -> u8 {
        f as u8
    }
}

impl TryFrom<u8> for FixType {
    /// The value that isn't a fix type.
    type Error = u8;

    fn try_from(v: u8) -> Result<Self, u8> {
        Ok(match v {
            0 => Self::None,
            2 => Self::Fix2d,
            3 => Self::Fix3d,
            4 => Self::Dgps,
            5 => Self::RtkFloat,
            6 => Self::RtkFixed,
            other => return Err(other),
        })
    }
}

/// RC receiver input, 50-500 Hz depending on the protocol.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RcInput {
    pub t_us: TimeUs,
    /// Normalized channels, −1..+1 (throttle 0..1 after the ICD-005 `rc.map`).
    pub channels: [f32; 16],
    /// Link quality, %.
    pub rssi: u8,
    /// Receiver-reported failsafe.
    pub failsafe: bool,
    /// False on timeout.
    pub valid: bool,
}

/// Battery pack status from the ADC, 10-50 Hz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BatteryStatus {
    pub t_us: TimeUs,
    /// Whole-pack voltage, V.
    pub voltage_v: f32,
    /// Pack current, A. NaN without a current sensor.
    pub current_a: f32,
    /// False if the ADC reading is out of range. Without a valid reading mode
    /// logic runs no battery failsafe.
    pub valid: bool,
}
