//! Compass calibration from turning the vehicle through every direction.
//!
//! In a constant field a perfect compass draws a sphere around zero. Magnets
//! and steel that turn with it move the centre (hard iron) and stretch the
//! sphere into an ellipsoid (soft iron). The fit finds that ellipsoid; the
//! correction turns it back into a sphere with the field strength the
//! estimator expects (`est.mag_ref_n`).

use super::linalg::{apply, dot, eigen, mul, norm, solve, sub, transpose, M3, V3};

/// Directions are counted in 24 equal cells: the 4 quarters of each face of a
/// cube around the vehicle.
pub const CELLS: usize = 24;
/// Enough of them for a trustworthy fit.
pub const CELLS_NEEDED: usize = 21;
/// Samples closer than this to the last one kept add nothing, G. Keeps a
/// pause from outweighing the movement.
const SPACING: f64 = 0.02;
const SAMPLES_NEEDED: usize = 150;
/// Largest RMS distance from the sphere, as a part of its radius.
pub const RESIDUAL_MAX: f64 = 0.05;
/// Largest ratio of the ellipsoid's axes.
const STRETCH_MAX: f64 = 1.6;
/// The measured strength may be off the expected one by this part: the
/// chip's scale, and the field indoors.
pub const STRENGTH_OFF: f64 = 0.35;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagCal {
    /// `cal.mag_offset`, chip axes, G.
    pub offset: V3,
    /// `cal.mag_softiron`, symmetric.
    pub softiron: M3,
    /// Field strength as measured, before it was scaled to the expected one.
    pub strength: f64,
    /// RMS distance from the sphere, as a part of its radius.
    pub residual: f64,
    /// How many of the [`CELLS`] directions were seen.
    pub cells: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MagError {
    /// Not enough directions yet.
    NeedMore { cells: usize },
    /// The samples lie on no ellipsoid: something magnetic moved relative to
    /// the vehicle, or the field differs from place to place.
    Residual(f64),
    /// Too much steel or a magnet too close: stretched by this ratio.
    Stretched(f64),
    /// The field strength measured, G: not Earth's.
    Strength(f64),
}

#[derive(Default)]
pub struct MagFit {
    points: Vec<V3>,
}

impl MagFit {
    /// One valid compass sample, chip axes, uncalibrated.
    pub fn add(&mut self, raw: V3) {
        if self
            .points
            .last()
            .is_none_or(|&l| norm(sub(raw, l)) >= SPACING)
        {
            self.points.push(raw);
        }
    }

    /// `expected`: the local field strength, G.
    pub fn fit(&self, expected: f64) -> Result<MagCal, MagError> {
        let few = MagError::NeedMore { cells: 0 };
        if self.points.len() < SAMPLES_NEEDED {
            return Err(few);
        }
        // Work around the middle of the samples: the equation below can't
        // describe an ellipsoid through zero, and a hard iron as strong as
        // Earth's field gives just that.
        let mid = |i: usize| {
            let (lo, hi) = self
                .points
                .iter()
                .fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[i]), h.max(p[i])));
            (lo + hi) / 2.0
        };
        let mid = [mid(0), mid(1), mid(2)];

        // x'Qx + 2n'x = 1, linear in the nine unknowns.
        let mut ata = [[0.0; 9]; 9];
        let mut atb = [0.0; 9];
        for p in &self.points {
            let [x, y, z] = sub(*p, mid);
            let row = [
                x * x,
                y * y,
                z * z,
                2.0 * x * y,
                2.0 * x * z,
                2.0 * y * z,
                2.0 * x,
                2.0 * y,
                2.0 * z,
            ];
            for i in 0..9 {
                for j in 0..9 {
                    ata[i][j] += row[i] * row[j];
                }
                atb[i] += row[i];
            }
        }
        let [xx, yy, zz, xy, xz, yz, nx, ny, nz] = solve(ata, atb).ok_or(few)?;
        let q = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]];
        let centre = solve(q, [-nx, -ny, -nz]).ok_or(few)?;
        let k = 1.0 + dot(centre, apply(&q, centre));
        let (l, v) = eigen(q.map(|r| r.map(|x| x / k)));
        // Not an ellipsoid: the samples cover too little of it to tell.
        if k <= 0.0 || l.iter().any(|&x| x <= 0.0) {
            return Err(few);
        }

        let radii = l.map(|x| 1.0 / x.sqrt());
        let strength = radii.iter().product::<f64>().cbrt();
        let s = |i: usize| expected / radii[i];
        let d = [[s(0), 0.0, 0.0], [0.0, s(1), 0.0], [0.0, 0.0, s(2)]];
        let softiron = mul(&v, &mul(&d, &transpose(&v)));
        let offset = [mid[0] + centre[0], mid[1] + centre[1], mid[2] + centre[2]];

        let mut seen = [false; CELLS];
        let mut sq = 0.0;
        for p in &self.points {
            let u = apply(&softiron, sub(*p, offset));
            seen[cell(u)] = true;
            sq += (norm(u) / expected - 1.0).powi(2);
        }
        let cells = seen.iter().filter(|s| **s).count();
        let residual = (sq / self.points.len() as f64).sqrt();
        if cells < CELLS_NEEDED {
            return Err(MagError::NeedMore { cells });
        }
        if residual > RESIDUAL_MAX {
            return Err(MagError::Residual(residual));
        }
        let longest = radii.iter().fold(0.0f64, |m, r| m.max(*r));
        let shortest = radii.iter().fold(f64::MAX, |m, r| m.min(*r));
        if longest / shortest > STRETCH_MAX {
            return Err(MagError::Stretched(longest / shortest));
        }
        if (strength / expected - 1.0).abs() > STRENGTH_OFF {
            return Err(MagError::Strength(strength));
        }
        Ok(MagCal {
            offset,
            softiron,
            strength,
            residual,
            cells,
        })
    }
}

/// Which of the [`CELLS`] a direction falls in.
fn cell(v: V3) -> usize {
    let axis = (0..3)
        .max_by(|&i, &j| v[i].abs().total_cmp(&v[j].abs()))
        .unwrap_or(0);
    let bit = |i: usize| usize::from(v[i] >= 0.0);
    8 * axis + 4 * bit(axis) + 2 * bit((axis + 1) % 3) + bit((axis + 2) % 3)
}
