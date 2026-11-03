//! Sensor and board orientation (ICD-000 frames, ICD-005 `board.*_rot`).
//!
//! A [`Rotation`] names how a frame is turned relative to its parent:
//! `Rotation::Yaw90` on an IMU means the chip is turned 90° nose-right on the
//! board. Its [`matrix`](Rotation::matrix) maps vectors from the rotated frame
//! into the parent, `v_parent = R · v_child`, with `R = Rz(yaw)·Ry(pitch)·Rx(roll)`
//! (ZYX, same as ICD-000's Euler convention and PX4's `ROTATION_*`).
//!
//! Drivers apply `R_B_S = R_B_Brd · R_Brd_S` once at startup ([`sensor_to_body`])
//! and then one matrix-vector product per sample.

use fc_msgs::Vec3;

/// A 3×3 rotation matrix, row-major: `m[row][col]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat3(pub [[f32; 3]; 3]);

impl Mat3 {
    pub const IDENTITY: Mat3 = Mat3([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);

    /// `self · v`
    #[inline]
    pub fn apply(&self, v: Vec3) -> Vec3 {
        let m = &self.0;
        [
            m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
        ]
    }

    /// `self · rhs`
    pub fn mul(&self, rhs: &Mat3) -> Mat3 {
        let (a, b) = (&self.0, &rhs.0);
        let mut out = [[0.0f32; 3]; 3];
        for (i, row) in out.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            }
        }
        Mat3(out)
    }

    /// Transpose, which is the inverse for a rotation.
    pub fn transpose(&self) -> Mat3 {
        let m = &self.0;
        Mat3([
            [m[0][0], m[1][0], m[2][0]],
            [m[0][1], m[1][1], m[2][1]],
            [m[0][2], m[1][2], m[2][2]],
        ])
    }
}

/// Orientations in 90° steps, the ones boards and breakouts actually use.
/// `u8` values are the ICD-005 `ROT_*` parameter encoding; never renumber.
/// A custom (quaternion) orientation is an ICD-005 option added when needed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Rotation {
    #[default]
    None = 0,
    Yaw90 = 1,
    Yaw180 = 2,
    Yaw270 = 3,
    Roll180 = 4,
    Roll180Yaw90 = 5,
    /// Same as pitch 180°.
    Roll180Yaw180 = 6,
    Roll180Yaw270 = 7,
    Roll90 = 8,
    Roll270 = 9,
    Pitch90 = 10,
    Pitch270 = 11,
}

impl Rotation {
    pub const ALL: [Rotation; 12] = [
        Rotation::None,
        Rotation::Yaw90,
        Rotation::Yaw180,
        Rotation::Yaw270,
        Rotation::Roll180,
        Rotation::Roll180Yaw90,
        Rotation::Roll180Yaw180,
        Rotation::Roll180Yaw270,
        Rotation::Roll90,
        Rotation::Roll270,
        Rotation::Pitch90,
        Rotation::Pitch270,
    ];

    /// (roll, pitch, yaw) in quarter turns.
    const fn quarter_turns(self) -> (u8, u8, u8) {
        match self {
            Rotation::None => (0, 0, 0),
            Rotation::Yaw90 => (0, 0, 1),
            Rotation::Yaw180 => (0, 0, 2),
            Rotation::Yaw270 => (0, 0, 3),
            Rotation::Roll180 => (2, 0, 0),
            Rotation::Roll180Yaw90 => (2, 0, 1),
            Rotation::Roll180Yaw180 => (2, 0, 2),
            Rotation::Roll180Yaw270 => (2, 0, 3),
            Rotation::Roll90 => (1, 0, 0),
            Rotation::Roll270 => (3, 0, 0),
            Rotation::Pitch90 => (0, 1, 0),
            Rotation::Pitch270 => (0, 3, 0),
        }
    }

    /// `R_parent_child`, exact (every entry is -1, 0 or 1).
    pub fn matrix(self) -> Mat3 {
        let (r, p, y) = self.quarter_turns();
        let rx = {
            let (c, s) = cos_sin(r);
            Mat3([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
        };
        let ry = {
            let (c, s) = cos_sin(p);
            Mat3([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
        };
        let rz = {
            let (c, s) = cos_sin(y);
            Mat3([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        };
        rz.mul(&ry).mul(&rx)
    }

    /// Rotate `v` from the child frame into the parent.
    pub fn apply(self, v: Vec3) -> Vec3 {
        self.matrix().apply(v)
    }
}

impl From<Rotation> for u8 {
    fn from(r: Rotation) -> u8 {
        r as u8
    }
}

impl TryFrom<u8> for Rotation {
    type Error = u8;
    fn try_from(v: u8) -> Result<Self, u8> {
        Rotation::ALL.into_iter().find(|r| *r as u8 == v).ok_or(v)
    }
}

const fn cos_sin(quarter_turns: u8) -> (f32, f32) {
    match quarter_turns % 4 {
        0 => (1.0, 0.0),
        1 => (0.0, 1.0),
        2 => (-1.0, 0.0),
        _ => (0.0, -1.0),
    }
}

/// `R_B_S = R_B_Brd · R_Brd_S`: the one matrix a driver applies per sample.
pub fn sensor_to_body(board_to_body: Rotation, sensor_to_board: Rotation) -> Mat3 {
    board_to_body.matrix().mul(&sensor_to_board.matrix())
}

#[cfg(test)]
mod tests {
    use super::*;

    const X: Vec3 = [1.0, 0.0, 0.0];
    const Y: Vec3 = [0.0, 1.0, 0.0];
    const Z: Vec3 = [0.0, 0.0, 1.0];

    fn neg(v: Vec3) -> Vec3 {
        [-v[0], -v[1], -v[2]]
    }

    #[test]
    fn named_rotations_move_axes_as_expected() {
        // Yaw 90 (nose right, FRD): the child's x points along the parent's y.
        assert_eq!(Rotation::Yaw90.apply(X), Y);
        assert_eq!(Rotation::Yaw90.apply(Y), neg(X));
        assert_eq!(Rotation::Yaw180.apply(X), neg(X));
        assert_eq!(Rotation::Yaw270.apply(X), neg(Y));
        // Roll 180: upside down about x.
        assert_eq!(Rotation::Roll180.apply(X), X);
        assert_eq!(Rotation::Roll180.apply(Y), neg(Y));
        assert_eq!(Rotation::Roll180.apply(Z), neg(Z));
        // Roll 90 (right wing down): child y points along parent z (down).
        assert_eq!(Rotation::Roll90.apply(Y), Z);
        // Pitch 90 (nose up): child x points along parent -z (up).
        assert_eq!(Rotation::Pitch90.apply(X), neg(Z));
        // Roll 180 then yaw 90.
        assert_eq!(Rotation::Roll180Yaw90.apply(X), Y);
        assert_eq!(Rotation::Roll180Yaw90.apply(Z), neg(Z));
        // Roll180Yaw180 equals pitch 180.
        assert_eq!(Rotation::Roll180Yaw180.apply(X), neg(X));
        assert_eq!(Rotation::Roll180Yaw180.apply(Y), Y);
        assert_eq!(Rotation::Roll180Yaw180.apply(Z), neg(Z));
    }

    #[test]
    fn every_rotation_is_proper_and_distinct() {
        for (i, r) in Rotation::ALL.iter().enumerate() {
            let m = r.matrix();
            assert_eq!(
                m.mul(&m.transpose()),
                Mat3::IDENTITY,
                "{r:?} not orthonormal"
            );
            let a = &m.0;
            let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
                - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
                + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
            assert_eq!(det, 1.0, "{r:?} is a reflection");
            for other in &Rotation::ALL[i + 1..] {
                assert_ne!(m, other.matrix(), "{r:?} == {other:?}");
            }
        }
    }

    #[test]
    fn u8_encoding_roundtrips() {
        for r in Rotation::ALL {
            assert_eq!(Rotation::try_from(u8::from(r)), Ok(r));
        }
        assert_eq!(Rotation::try_from(200), Err(200));
    }

    #[test]
    fn composition_order() {
        // A chip turned yaw 90 on a board that is itself mounted upside down.
        let m = sensor_to_body(Rotation::Roll180, Rotation::Yaw90);
        // Sensor x -> board y -> body -y.
        assert_eq!(m.apply(X), neg(Y));
        assert_eq!(m.apply(Z), neg(Z));
    }
}
