//! The whole configuration of one vehicle (ICD-005): what the flight core
//! reads ([`CoreParams`]) plus what only the board's drivers read.

use crate::alloc::MAX_MOTORS;
use crate::{AllocParams, AttParams, EstParams, MlParams, PosParams, RateParams};

/// Every parameter set the flight core reads (ICD-005).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CoreParams {
    pub est: EstParams,
    pub ml: MlParams,
    pub pos: PosParams,
    pub att: AttParams,
    pub rate: RateParams,
    pub alloc: AllocParams,
}

impl CoreParams {
    /// What `harness_closed_loop` flies as `quad_x_7in` with its standard
    /// mission: the model defaults, plus the three values the harness changes
    /// per vehicle and mission. `hil` board builds run these (M6), whatever
    /// `radio.toml` says, because the PC's scripted sticks use the models'
    /// channel order and switch slots. They are only the starting point: `fc-hil`
    /// uploads the parameters of the run it is about to fly (M7).
    ///
    /// - Hover collective (`closed_loop_params.m`): mass * g / (4 * kt *
    ///   rho/rho_ref * omega_max^2) = 1.0 * 9.80665 / (4 * 15.7940 N), at the
    ///   ISA density of the 50 m home. The hover-thrust estimator's clamps are
    ///   half and twice that.
    /// - `rtl_alt` (`closed_loop_mission.m`): 6 m, to keep the mission short.
    pub fn hil_quad_x_7in() -> Self {
        const HOVER: f32 = 0.15522784;
        let mut p = Self::default();
        p.pos.hover_thrust = HOVER;
        p.ml.hover_thrust = HOVER;
        p.ml.hte_min = 0.5 * HOVER;
        p.ml.hte_max = 2.0 * HOVER;
        p.ml.rtl_alt = 6.0;
        p
    }
}

/// ICD-005 `board.*`: how the sensors are mounted. Each is an
/// `fc_hal::Rotation` in its `u8` (`ROT_*`) encoding.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BoardParams {
    /// Board in the airframe.
    pub rot_b_brd: u8,
    /// IMU chip on the board.
    pub imu_rot: u8,
    /// Compass relative to the body (it sits on the GPS mast).
    pub mag_rot: u8,
}

/// ICD-005 `esc.*`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EscParams {
    /// Flight-core motor index → physical output, both 0-based. Always a
    /// permutation of 0..8; entries past `frame.num_motors` are unused.
    pub motor_map: [u8; MAX_MOTORS],
}

impl Default for EscParams {
    fn default() -> Self {
        Self {
            motor_map: [0, 1, 2, 3, 4, 5, 6, 7],
        }
    }
}

/// Everything that makes the same firmware fly a different vehicle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleParams {
    pub core: CoreParams,
    pub board: BoardParams,
    pub esc: EscParams,
}
