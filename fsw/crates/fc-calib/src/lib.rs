//! Sensor calibration (M7), ICD-005 `cal.*`.
//!
//! The board only applies what is stored: one matrix and one offset per
//! sensor ([`Affine`]), put together at boot by [`Correction`]. Finding the
//! values is the PC's job (`fit` feature): it reads the ordinary sensor
//! messages, takes the board's present calibration out again ([`fit::Raw`]),
//! and fits new values. So calibrating needs no extra code or time on the
//! board, and any client can do it.
//!
//! Accelerometer and compass values are in the **chip's own axes**, before
//! `board.*_rot`: they describe the chip and stay right if it is mounted
//! another way. The level trim is in body axes, because it describes the
//! mounting.
//!
//! The gyro isn't here: its bias is measured at every boot
//! (`fc_drivers::gyro_bias`), which beats a stored value.
#![cfg_attr(not(feature = "fit"), no_std)]

#[cfg(feature = "fit")]
pub mod fit;

use fc_hal::rotation::Mat3;
use fc_msgs::Vec3;
use fc_params::CalParams;

/// `out = m · v − o`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine {
    pub m: Mat3,
    pub o: Vec3,
}

impl Affine {
    /// `raw` in chip axes becomes `s · (raw − bias)`, still in chip axes.
    /// This is the same correction for a vector `r` has rotated already.
    fn rotated(s: &Mat3, bias: Vec3, r: &Mat3) -> Self {
        let rs = r.mul(s);
        Self {
            m: rs.mul(&r.transpose()),
            o: rs.apply(bias),
        }
    }

    #[inline]
    pub fn apply(&self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.m.apply(v);
        let [ox, oy, oz] = self.o;
        [x - ox, y - oy, z - oz]
    }
}

/// What the drivers do to each sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Correction {
    /// IMU chip → body, level trim included. For gyro and accelerometer.
    pub imu_r_b_s: Mat3,
    /// On top, for the accelerometer in body axes.
    pub accel: Affine,
    /// For the compass in body axes (after `board.mag_rot`).
    pub mag: Affine,
}

impl Correction {
    /// `imu`: chip → body from the mounting parameters alone
    /// (`fc_hal::rotation::sensor_to_body`). `mag`: `board.mag_rot`.
    pub fn new(cal: &CalParams, imu: &Mat3, mag: &Mat3) -> Self {
        let imu_r_b_s = level(cal.board_level).mul(imu);
        let [sx, sy, sz] = cal.accel_scale;
        let scale = Mat3([[sx, 0.0, 0.0], [0.0, sy, 0.0], [0.0, 0.0, sz]]);
        Self {
            accel: Affine::rotated(&scale, cal.accel_bias, &imu_r_b_s),
            mag: Affine::rotated(&Mat3(cal.mag_softiron), cal.mag_offset, mag),
            imu_r_b_s,
        }
    }
}

/// `cal.board_level` as a rotation, `Ry(pitch) · Rx(roll)`: with the airframe
/// level, an untrimmed board reads exactly this roll and pitch.
fn level([roll, pitch]: [f32; 2]) -> Mat3 {
    let (sr, cr) = libm::sincosf(roll);
    let (sp, cp) = libm::sincosf(pitch);
    Mat3([
        [cp, sp * sr, sp * cr],
        [0.0, cr, -sr],
        [-sp, cp * sr, cp * cr],
    ])
}
