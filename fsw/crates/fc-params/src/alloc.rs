//! ICD-005 `frame.*` and `prop.*` as control allocation reads them
//! (Simulink model 9, `models/fsw/alloc_params.m`). Only the geometry is a
//! parameter; the effectiveness matrix and mixer are derived from it at boot
//! (`fc_core::allocation::Mixer::new`), never edited by hand.

/// Motor slots (ICD-004).
pub const MAX_MOTORS: usize = 8;

/// Frame geometry and thrust curve. Slots past `num_motors` are zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AllocParams {
    pub num_motors: u8,
    /// Motor positions relative to the CG, body FRD, m (one `[x, y, z]` per slot).
    pub motor_pos_b: [[f32; 3]; MAX_MOTORS],
    /// Unit thrust directions, body FRD.
    pub motor_axis_b: [[f32; 3]; MAX_MOTORS],
    /// +1 CCW, −1 CW viewed from above.
    pub motor_dir: [f32; MAX_MOTORS],
    /// Prop drag torque per newton of thrust, m (kq/kt).
    pub kq_over_kt: f32,
    /// Command 0 = idle; the ESC driver adds it (ICD-004).
    pub idle: f32,
    /// Thrust curve model: thrust_norm = (1−e)·u + e·u².
    pub thrust_expo: f32,
    /// Nominal step, s.
    pub dt: f32,
}

const UP: [f32; 3] = [0.0, 0.0, -1.0];
const NONE: [f32; 3] = [0.0; 3];

impl AllocParams {
    /// `alloc_params(propulsion_params('quad_x_7in'))`: 7" quad-X
    /// placeholders, motors 0.11 m off each axis, ICD-005 order 1 FR, 2 RL,
    /// 3 FL, 4 RR.
    pub const QUAD_X_7IN: AllocParams = {
        let a = 0.11;
        AllocParams {
            num_motors: 4,
            motor_pos_b: [
                [a, a, 0.0],
                [-a, -a, 0.0],
                [a, -a, 0.0],
                [-a, a, 0.0],
                NONE,
                NONE,
                NONE,
                NONE,
            ],
            motor_axis_b: [UP, UP, UP, UP, NONE, NONE, NONE, NONE],
            motor_dir: [1.0, 1.0, -1.0, -1.0, 0.0, 0.0, 0.0, 0.0],
            kq_over_kt: (5.4e-8 / 3.0e-6) as f32,
            idle: 0.05,
            thrust_expo: 1.0,
            dt: 1e-3,
        }
    };

    /// Whether slot `i` holds a motor.
    pub fn active(&self, i: usize) -> bool {
        i < self.num_motors as usize
    }
}

impl Default for AllocParams {
    fn default() -> Self {
        Self::QUAD_X_7IN
    }
}
