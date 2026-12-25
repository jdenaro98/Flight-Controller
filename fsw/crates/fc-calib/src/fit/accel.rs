//! Accelerometer bias and scale from resting on six sides, and the level trim.

use super::linalg::{norm, solve, V3};
use super::{tilt, G0};
use fc_msgs::Vec3;

/// Samples averaged per side (2 s at 1 kHz).
const WINDOW: u32 = 2000;
/// Largest peak-to-peak on any axis still counted as resting, m/s² and rad/s.
const ACCEL_SPREAD: f64 = 0.4;
const GYRO_SPREAD: f64 = 0.06;
/// A side counts if gravity is within about 25° of a chip axis.
const ON_AXIS: f64 = 0.906;
/// Beyond these (`fc-params` limits) the chip or the procedure is wrong.
const BIAS_MAX: f64 = 1.5;
const SCALE_OFF: f64 = 0.1;

/// Averages while nothing moves; starts over when something does.
#[derive(Default)]
pub struct Rest {
    n: u32,
    sum: V3,
    /// Accelerometer, then gyro.
    lo: [f64; 6],
    hi: [f64; 6],
}

impl Rest {
    /// One sample. Returns the mean of `accel` after 2 s of rest, then starts
    /// the next average.
    pub fn add(&mut self, accel: V3, gyro: Vec3) -> Option<V3> {
        let [ax, ay, az] = accel;
        let [gx, gy, gz] = gyro.map(f64::from);
        let now = [ax, ay, az, gx, gy, gz];
        if self.n == 0 {
            (self.lo, self.hi) = (now, now);
        }
        let mut still = true;
        for (i, x) in now.into_iter().enumerate() {
            self.lo[i] = self.lo[i].min(x);
            self.hi[i] = self.hi[i].max(x);
            let most = if i < 3 { ACCEL_SPREAD } else { GYRO_SPREAD };
            still &= self.hi[i] - self.lo[i] <= most;
        }
        if !still {
            *self = Self::default();
            return None;
        }
        self.n += 1;
        for (s, x) in self.sum.iter_mut().zip(accel) {
            *s += x;
        }
        if self.n < WINDOW {
            return None;
        }
        let mean = self.sum.map(|s| s / f64::from(self.n));
        *self = Self::default();
        Some(mean)
    }
}

/// `cal.accel_bias` and `cal.accel_scale`: `true = scale · (raw − bias)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AccelCal {
    pub bias: V3,
    pub scale: V3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccelError {
    /// The six averages don't belong to one accelerometer at rest.
    NoSolution,
    /// A value far outside what the chip can have.
    Implausible,
}

/// The six sides, in chip axes: +x, −x, +y, −y, +z, −z up.
#[derive(Default)]
pub struct SixSides {
    pub sides: [Option<V3>; 6],
}

impl SixSides {
    /// A resting average, chip axes, uncalibrated. Returns the side it was
    /// taken for, or `None` if it is on no side (tilted too far). A side
    /// measured again replaces the older one.
    pub fn add(&mut self, mean: V3) -> Option<usize> {
        let len = norm(mean);
        for (axis, x) in mean.into_iter().enumerate() {
            if x.abs() >= ON_AXIS * len {
                let side = 2 * axis + usize::from(x < 0.0);
                self.sides[side] = Some(mean);
                return Some(side);
            }
        }
        None
    }

    /// The direction that points up on a side, chip axes.
    pub fn up(side: usize) -> V3 {
        let mut v = [0.0; 3];
        v[side / 2] = if side.is_multiple_of(2) { 1.0 } else { -1.0 };
        v
    }

    pub fn complete(&self) -> bool {
        self.sides.iter().all(Option::is_some)
    }

    /// Bias and scale that give every side the length of gravity. The sides
    /// don't have to be exactly level: only the length is used.
    pub fn fit(&self) -> Result<AccelCal, AccelError> {
        let poses: Vec<V3> = self.sides.iter().flatten().copied().collect();
        let mut bias = [0.0; 3];
        let mut scale = [1.0; 3];
        for _ in 0..20 {
            // Newton on |scale · (raw − bias)|² = g², six equations for six
            // unknowns (least squares, so more poses would do no harm).
            let mut ata = [[0.0; 6]; 6];
            let mut atb = [0.0; 6];
            for p in &poses {
                let mut row = [0.0; 6];
                let mut err = -1.0;
                for i in 0..3 {
                    let d = (p[i] - bias[i]) / G0;
                    err += (scale[i] * d).powi(2);
                    row[i] = -2.0 * scale[i] * scale[i] * d / G0;
                    row[i + 3] = 2.0 * scale[i] * d * d;
                }
                for i in 0..6 {
                    for j in 0..6 {
                        ata[i][j] += row[i] * row[j];
                    }
                    atb[i] -= row[i] * err;
                }
            }
            let step = solve(ata, atb).ok_or(AccelError::NoSolution)?;
            for i in 0..3 {
                bias[i] += step[i];
                scale[i] += step[i + 3];
            }
            if step.iter().all(|s| s.abs() < 1e-10) {
                let fine = bias.iter().all(|b| b.abs() <= BIAS_MAX)
                    && scale.iter().all(|s| (s - 1.0).abs() <= SCALE_OFF);
                return if fine {
                    Ok(AccelCal { bias, scale })
                } else {
                    Err(AccelError::Implausible)
                };
            }
        }
        Err(AccelError::NoSolution)
    }
}

/// `cal.board_level` from a resting average with the airframe level: body
/// axes, calibrated, without the present trim ([`super::Raw::untrimmed`]).
pub fn level_trim(mean: V3) -> [f64; 2] {
    tilt(mean)
}
