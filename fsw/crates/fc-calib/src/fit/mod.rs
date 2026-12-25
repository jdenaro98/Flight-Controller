//! Finding the `cal.*` values from the board's sensor messages (PC side).

pub mod accel;
mod linalg;
pub mod mag;

use crate::Correction;
use fc_hal::rotation::Mat3;
use fc_msgs::Vec3;
use fc_params::CalParams;
use linalg::{apply, inverse, sub, transpose, wide, M3, V3};

/// Standard gravity, as the drivers use it, m/s².
pub const G0: f64 = 9.806_65;

/// Undoes the calibration and mounting the board applies: from the body-axis
/// values it sends back to what the chips measured.
#[derive(Clone, Copy, Debug)]
pub struct Raw {
    /// Mounting without the level trim.
    imu: M3,
    /// Body axes with the trim → without it.
    untrim: M3,
    accel: (M3, V3),
    mag: (M3, V3),
}

impl Raw {
    /// The calibration and the mounting the board runs on now (what it booted
    /// with). `None` if the values can't be undone.
    pub fn new(cal: &CalParams, imu: &Mat3, mag: &Mat3) -> Option<Self> {
        let c = Correction::new(cal, imu, mag);
        // body = R·S·Rᵀ·v − R·S·b, with v = R·raw, so raw = Rᵀ·(M⁻¹·(body + o)).
        let undo = |a: &crate::Affine, r: &Mat3| {
            let back = linalg::mul(&transpose(&wide(&r.0)), &inverse(&wide(&a.m.0))?);
            Some((back, a.o.map(f64::from)))
        };
        let imu64 = wide(&imu.0);
        Some(Self {
            imu: imu64,
            untrim: linalg::mul(&imu64, &transpose(&wide(&c.imu_r_b_s.0))),
            accel: undo(&c.accel, &c.imu_r_b_s)?,
            mag: undo(&c.mag, mag)?,
        })
    }

    /// `ImuSample.accel_b` → chip axes, uncalibrated, m/s².
    pub fn accel(&self, body: Vec3) -> V3 {
        let (m, o) = &self.accel;
        let b = body.map(f64::from);
        apply(m, sub(b, o.map(|x| -x)))
    }

    /// `MagSample.field_b` → chip axes, uncalibrated, G.
    pub fn mag(&self, body: Vec3) -> V3 {
        let (m, o) = &self.mag;
        let b = body.map(f64::from);
        apply(m, sub(b, o.map(|x| -x)))
    }

    /// Chip axes → body axes by the mounting alone.
    pub fn to_body(&self, chip: V3) -> V3 {
        apply(&self.imu, chip)
    }

    /// `ImuSample.accel_b`, calibrated, but without the level trim.
    pub fn untrimmed(&self, body: Vec3) -> V3 {
        apply(&self.untrim, body.map(f64::from))
    }
}

/// Roll and pitch, rad, of something at rest that measures the specific
/// force `f` (body axes, `[0, 0, -g]` when level).
pub fn tilt(f: V3) -> [f64; 2] {
    let [x, y, z] = f;
    [(-y).atan2(-z), x.atan2(y.hypot(z))]
}
