//! The one list of parameters that can be read, changed over the engineering
//! link and stored (ICD-005 "Rules"): name, type, range, unit. Everything
//! else about a parameter follows from it: what the link lists, what a write
//! may set, what goes to flash.
//!
//! Defaults aren't here. They are the `VehicleParams` the firmware is built
//! with (the Simulink models' values plus the board's own wiring and radio),
//! so there is still one place for each.
//!
//! Values cross this interface one element at a time as `f64`, which holds
//! every `f32`, `u8` and `bool` exactly.
//!
//! **Names are permanent.** Flash stores a hash of the name, so a renamed
//! parameter loses its stored value, and a name must never come back with
//! another meaning. The order may change freely.
//!
//! Not listed on purpose: each controller's nominal `dt` and the atmosphere
//! constants. They describe the firmware, not the vehicle.

use crate::set::VehicleParams;

/// Element type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    F32 = 0,
    F64 = 1,
    U8 = 2,
    Bool = 3,
}

impl Kind {
    /// Bytes per element in flash.
    pub const fn size(self) -> usize {
        match self {
            Kind::F32 => 4,
            Kind::F64 => 8,
            Kind::U8 | Kind::Bool => 1,
        }
    }

    pub const fn from_u8(v: u8) -> Option<Kind> {
        Some(match v {
            0 => Kind::F32,
            1 => Kind::F64,
            2 => Kind::U8,
            3 => Kind::Bool,
            _ => return None,
        })
    }
}

/// A new value takes effect at the next boot, not on apply: a driver reads it
/// once when it starts.
pub const REBOOT: u8 = 1 << 0;

/// Longest name and unit; the link sends them in fixed-size fields.
pub const NAME_MAX: usize = 24;
pub const UNIT_MAX: usize = 12;

/// A field a [`ParamDef`] can point at: a number or an array of them.
pub trait Elems {
    const KIND: Kind;
    const LEN: u8;
    /// Element `i`, 0 past the end.
    fn get(&self, i: usize) -> f64;
    /// Does nothing past the end.
    fn set(&mut self, i: usize, v: f64);
}

macro_rules! scalar {
    ($t:ty, $kind:expr, $get:expr, $set:expr) => {
        impl Elems for $t {
            const KIND: Kind = $kind;
            const LEN: u8 = 1;
            fn get(&self, i: usize) -> f64 {
                if i == 0 {
                    $get(*self)
                } else {
                    0.0
                }
            }
            fn set(&mut self, i: usize, v: f64) {
                if i == 0 {
                    *self = $set(v);
                }
            }
        }
    };
}
scalar!(f32, Kind::F32, f64::from, |v| v as f32);
scalar!(f64, Kind::F64, |v| v, |v| v);
scalar!(u8, Kind::U8, f64::from, |v| v as u8);
scalar!(bool, Kind::Bool, |v| f64::from(u8::from(v)), |v| v != 0.0);

impl<T: Elems, const N: usize> Elems for [T; N] {
    const KIND: Kind = T::KIND;
    const LEN: u8 = N as u8 * T::LEN;
    fn get(&self, i: usize) -> f64 {
        let n = usize::from(T::LEN);
        <[T]>::get(self, i / n).map_or(0.0, |x| x.get(i % n))
    }
    fn set(&mut self, i: usize, v: f64) {
        let n = usize::from(T::LEN);
        if let Some(x) = self.get_mut(i / n) {
            x.set(i % n, v);
        }
    }
}

/// One parameter.
pub struct ParamDef {
    /// ICD-005 name, `group.name`.
    pub name: &'static str,
    pub kind: Kind,
    /// Elements; arrays of vectors are flattened, vector by vector.
    pub len: u8,
    /// Every element must be within `min..=max`.
    pub min: f64,
    pub max: f64,
    /// SI, as in ICD-005. Empty = no unit.
    pub unit: &'static str,
    /// [`REBOOT`] or 0.
    pub flags: u8,
    /// FNV-1a of the name: what flash stores.
    pub hash: u32,
    get: fn(&VehicleParams, usize) -> f64,
    set: fn(&mut VehicleParams, usize, f64),
}

/// Why a value can't go into a parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ValueError {
    /// No such element.
    Element,
    /// NaN, infinite, or a fraction for a whole-number parameter.
    NotANumber,
    OutOfRange,
}

impl ParamDef {
    #[allow(clippy::too_many_arguments)] // only called by the table macro
    const fn new<T: Elems>(
        name: &'static str,
        _field: fn(&VehicleParams) -> &T,
        get: fn(&VehicleParams, usize) -> f64,
        set: fn(&mut VehicleParams, usize, f64),
        min: f64,
        max: f64,
        unit: &'static str,
        flags: u8,
    ) -> Self {
        assert!(name.len() <= NAME_MAX, "parameter name too long");
        assert!(unit.len() <= UNIT_MAX, "parameter unit too long");
        assert!(min < max);
        Self {
            name,
            kind: T::KIND,
            len: T::LEN,
            min,
            max,
            unit,
            flags,
            hash: fnv1a(FNV_INIT, name.as_bytes()),
            get,
            set,
        }
    }

    /// Element `i` (0 past the end).
    pub fn get(&self, p: &VehicleParams, i: usize) -> f64 {
        (self.get)(p, i)
    }

    /// Check `v` and store it as element `i`.
    pub fn set(&self, p: &mut VehicleParams, i: usize, v: f64) -> Result<(), ValueError> {
        if i >= usize::from(self.len) {
            return Err(ValueError::Element);
        }
        let whole = matches!(self.kind, Kind::U8 | Kind::Bool);
        // `as i64` is exact here: the range check below caps whole numbers at 255.
        if !v.is_finite() || (whole && v != (v as i64) as f64) {
            return Err(ValueError::NotANumber);
        }
        // An f32 parameter is checked as the f32 it becomes, so a limit such
        // as 0.1 accepts 0.1f32, which is slightly above it.
        let in_range = match self.kind {
            Kind::F32 => (self.min as f32..=self.max as f32).contains(&(v as f32)),
            _ => (self.min..=self.max).contains(&v),
        };
        if !in_range {
            return Err(ValueError::OutOfRange);
        }
        (self.set)(p, i, v);
        Ok(())
    }

    /// Whether any element differs between `a` and `b`.
    pub fn differs(&self, a: &VehicleParams, b: &VehicleParams) -> bool {
        (0..usize::from(self.len)).any(|i| self.get(a, i) != self.get(b, i))
    }

    pub fn needs_reboot(&self) -> bool {
        self.flags & REBOOT != 0
    }
}

const FNV_INIT: u32 = 0x811C_9DC5;

const fn fnv1a(mut h: u32, bytes: &[u8]) -> u32 {
    let mut i = 0;
    while i < bytes.len() {
        #[allow(clippy::indexing_slicing)] // i < len
        let b = bytes[i];
        h = (h ^ b as u32).wrapping_mul(0x0100_0193);
        i += 1;
    }
    h
}

/// Identifies this table on the link: a write names a parameter by its index,
/// so it also says which table it took the index from. Covers names, types,
/// sizes and order.
pub fn table_id() -> u32 {
    TABLE.iter().fold(FNV_INIT, |h, d| {
        let h = fnv1a(h, d.name.as_bytes());
        fnv1a(h, &[0, d.kind as u8, d.len])
    })
}

pub fn index_of(name: &str) -> Option<usize> {
    TABLE.iter().position(|d| d.name == name)
}

/// `name: path [+ second path set along with it], min..max, unit [, flags]`.
macro_rules! table {
    ($($name:literal: $($f:ident).+ $(+ $($also:ident).+)?, $min:expr, $max:expr, $unit:literal $(, $flags:expr)?;)*) => {
        /// Every parameter. See the module docs before renaming one.
        pub static TABLE: &[ParamDef] = &[$(
            ParamDef::new(
                $name,
                |p| &p.$($f).+,
                |p, i| p.$($f).+.get_elem(i),
                |p, i, v| {
                    p.$($f).+.set_elem(i, v);
                    $(p.$($also).+.set_elem(i, v);)?
                },
                $min as f64,
                $max as f64,
                $unit,
                0 $(| $flags)?,
            ),
        )*];
    };
}

/// `Elems` under names that can't be confused with slice methods.
trait ElemsExt: Elems {
    fn get_elem(&self, i: usize) -> f64 {
        Elems::get(self, i)
    }
    fn set_elem(&mut self, i: usize, v: f64) {
        Elems::set(self, i, v);
    }
}
impl<T: Elems> ElemsExt for T {}

const PI: f64 = core::f64::consts::PI;

table! {
    // Frame and thrust curve (allocation)
    "frame.num_motors": core.alloc.num_motors, 4, 8, "";
    "frame.motor_pos_b": core.alloc.motor_pos_b, -2, 2, "m";
    "frame.motor_axis_b": core.alloc.motor_axis_b, -1, 1, "";
    "frame.motor_dir": core.alloc.motor_dir, -1, 1, "";
    "prop.kq_over_kt": core.alloc.kq_over_kt, 1e-4, 1, "m";
    "prop.idle": core.alloc.idle, 0, 0.2, "";
    "prop.thrust_expo": core.alloc.thrust_expo, 0, 1, "";

    // Wiring and mounting
    "esc.motor_map": esc.motor_map, 0, 7, "";
    "board.rot_b_brd": board.rot_b_brd, 0, 11, "ROT", REBOOT;
    "board.imu_rot": board.imu_rot, 0, 11, "ROT", REBOOT;
    "board.mag_rot": board.mag_rot, 0, 11, "ROT", REBOOT;

    // Sensor calibration (`fc-calib`). The drivers read it when they start.
    "cal.accel_bias": cal.accel_bias, -1.5, 1.5, "m/s2", REBOOT;
    "cal.accel_scale": cal.accel_scale, 0.9, 1.1, "", REBOOT;
    "cal.board_level": cal.board_level, -0.35, 0.35, "rad", REBOOT;
    "cal.mag_offset": cal.mag_offset, -4, 4, "G", REBOOT;
    "cal.mag_softiron": cal.mag_softiron, -3, 3, "", REBOOT;

    // Radio. The receiver driver scales the throttle channel by the map.
    "rc.map": core.ml.rc_map, 0, 16, "channel", REBOOT;
    "ml.mode_slots": core.ml.mode_slots, 1, 8, "mode";
    "ml.nav_slots": core.ml.nav_slots, 0, 8, "mode";
    "ml.rc_deadband": core.ml.rc_deadband, 0, 0.2, "";
    "ml.rc_smooth_hz": core.ml.rc_smooth_hz, 1, 200, "Hz";

    // Rate loop
    "rate.kp": core.rate.kp, 0, 5, "s/rad";
    "rate.ki": core.rate.ki, 0, 20, "1/rad";
    "rate.kd": core.rate.kd, 0, 0.2, "s2/rad";
    "rate.kff": core.rate.kff, 0, 0.2, "s2/rad";
    "rate.dterm_lpf_hz": core.rate.dterm_lpf_hz, 5, 400, "Hz";
    "rate.ff_lpf_hz": core.rate.ff_lpf_hz, 5, 400, "Hz";
    "rate.ff_max": core.rate.ff_max, 0, 1, "";
    "rate.i_limit": core.rate.i_limit, 0, 1, "";

    // Attitude loop
    "att.kp": core.att.kp, 0.1, 50, "1/s";
    "att.rate_limit": core.att.rate_limit, 0.1, 20, "rad/s";

    // Position and velocity loops
    "pos.kp": core.pos.kp, 0, 10, "1/s";
    "pos.vel_kp": core.pos.vel_kp, 0, 30, "1/s";
    "pos.vel_ki": core.pos.vel_ki, 0, 20, "1/s2";
    "pos.vel_kd": core.pos.vel_kd, 0, 5, "";
    "pos.vel_d_lpf_hz": core.pos.vel_d_lpf_hz, 0.5, 25, "Hz";
    "pos.vel_i_limit": core.pos.vel_i_limit, 0, 10, "m/s2";
    "pos.vel_aw": core.pos.vel_aw, 0, 1, "";
    "pos.vel_max_xy": core.pos.vel_max_xy, 0.1, 30, "m/s";
    "pos.vel_max_up": core.pos.vel_max_up, 0.1, 15, "m/s";
    "pos.vel_max_down": core.pos.vel_max_down, 0.1, 10, "m/s";
    "pos.acc_max_xy": core.pos.acc_max_xy, 0.1, 20, "m/s2";
    "pos.tilt_max": core.pos.tilt_max, 0.05, 1.3, "rad";
    // One physical quantity that two blocks read: position control and mode
    // logic's throttle curve and hover-thrust estimate.
    "pos.hover_thrust": core.pos.hover_thrust + core.ml.hover_thrust, 0.02, 0.9, "";
    "pos.thrust_min": core.pos.thrust_min, 0, 0.5, "";
    "pos.thrust_max": core.pos.thrust_max, 0.1, 1, "";
    "pos.thrust_proj": core.pos.thrust_proj, 0, 1, "";

    // Mode logic: sticks
    "ml.acro_rate_max": core.ml.acro_rate_max, 0.1, 35, "rad/s";
    "ml.acro_expo": core.ml.acro_expo, 0, 1, "";
    "ml.angle_max": core.ml.angle_max, 0.05, 1.3, "rad";
    "ml.yaw_rate_max": core.ml.yaw_rate_max, 0.1, 10, "rad/s";
    "ml.stick_expo": core.ml.stick_expo, 0, 1, "";
    "ml.yaw_err_max": core.ml.yaw_err_max, 0.05, 1.5, "rad";
    "ml.thr_max": core.ml.thr_max, 0.1, 1, "";
    "ml.thr_deadband": core.ml.thr_deadband, 0, 0.4, "";
    "ml.vel_max_up": core.ml.vel_max_up, 0.1, 15, "m/s";
    "ml.vel_max_down": core.ml.vel_max_down, 0.1, 10, "m/s";
    "ml.vel_max_xy": core.ml.vel_max_xy, 0.1, 30, "m/s";
    "ml.alt_tilt_max": core.ml.alt_tilt_max, 0.05, 1.3, "rad";
    "ml.hold_latch_vel": core.ml.hold_latch_vel, 0.05, 5, "m/s";

    // Mode logic: arming, landing, takeoff
    "ml.arm_thr_max": core.ml.arm_thr_max, 0.01, 0.2, "";
    "ml.arm_tilt_max": core.ml.arm_tilt_max, 0.05, 1.6, "rad";
    "ml.disarm_thr": core.ml.disarm_thr, 0.01, 0.3, "";
    "ml.disarm_land_s": core.ml.disarm_land_s, 0.1, 60, "s";
    "ml.disarm_preflight_s": core.ml.disarm_preflight_s, 1, 300, "s";
    "ml.land_vz_max": core.ml.land_vz_max, 0.05, 2, "m/s";
    "ml.land_vxy_max": core.ml.land_vxy_max, 0.05, 5, "m/s";
    "ml.land_rate_max": core.ml.land_rate_max, 0.05, 5, "rad/s";
    "ml.land_thr_frac": core.ml.land_thr_frac, 0.1, 0.95, "";
    "ml.land_time_s": core.ml.land_time_s, 0.1, 10, "s";
    "ml.land_contact_s": core.ml.land_contact_s, 0.05, 5, "s";
    "ml.takeoff_thr_frac": core.ml.takeoff_thr_frac, 0.1, 1.5, "";
    "ml.takeoff_climb_m": core.ml.takeoff_climb_m, 0.05, 5, "m";
    "ml.takeoff_vz": core.ml.takeoff_vz, 0.05, 5, "m/s";
    "ml.airmode": core.ml.airmode, 0, 1, "";
    "ml.land_speed": core.ml.land_speed, 0.1, 3, "m/s";

    // Mode logic: return to launch and failsafes
    "ml.rtl_alt": core.ml.rtl_alt, 2, 120, "m";
    "ml.rtl_direct_radius": core.ml.rtl_direct_radius, 0, 100, "m";
    "ml.rtl_arrive_radius": core.ml.rtl_arrive_radius, 0.2, 20, "m";
    "ml.rtl_arrive_vel": core.ml.rtl_arrive_vel, 0.1, 5, "m/s";
    "ml.rtl_settle_s": core.ml.rtl_settle_s, 0, 30, "s";
    "ml.fs_rc_timeout_s": core.ml.fs_rc_timeout_s, 0.1, 5, "s";
    "ml.fence_radius": core.ml.fence_radius, 0, 5000, "m";
    "ml.fence_alt": core.ml.fence_alt, 0, 500, "m";
    "batt.cells": core.ml.batt_cells, 1, 14, "";
    "batt.v_low": core.ml.batt_v_low, 2.5, 4.2, "V/cell";
    "batt.v_crit": core.ml.batt_v_crit, 2.5, 4.2, "V/cell";
    "batt.tau_s": core.ml.batt_tau_s, 0.05, 30, "s";
    "batt.time_s": core.ml.batt_time_s, 0.1, 60, "s";

    // Mode logic: hover-thrust estimator
    "ml.hte_enable": core.ml.hte_enable, 0, 1, "";
    "ml.hte_tau_s": core.ml.hte_tau_s, 0.1, 60, "s";
    "ml.hte_airborne_s": core.ml.hte_airborne_s, 0, 30, "s";
    "ml.hte_acc_max": core.ml.hte_acc_max, 0.1, 10, "m/s2";
    "ml.hte_tilt_max": core.ml.hte_tilt_max, 0.05, 1.3, "rad";
    "ml.hte_min": core.ml.hte_min, 0.01, 0.9, "";
    "ml.hte_max": core.ml.hte_max, 0.02, 1, "";

    // Estimator: attitude
    "est.kp_acc": core.est.kp_acc, 0, 10, "1/s";
    "est.kp_mag": core.est.kp_mag, 0, 10, "1/s";
    "est.ki": core.est.ki, 0, 1, "1/s";
    "est.ki_err_max": core.est.ki_err_max, 0, 1, "rad";
    "est.bias_max": core.est.bias_max, 0, 1, "rad/s";
    "est.acc_gps_comp": core.est.acc_gps_comp, 0, 1, "";
    // 12 fixes fill the estimator's 1.28 s buffer at 10 Hz with 100 ms latency.
    "est.acc_ref_fixes": core.est.acc_ref_fixes, 1, 12, "";
    "est.acc_ref_max_age_s": core.est.acc_ref_max_age_s, 0.05, 5, "s";
    "est.acc_ref_min_mps2": core.est.acc_ref_min_mps2, 0, 10, "m/s2";
    "est.acc_gating": core.est.acc_gating, 0, 1, "";
    "est.acc_gate": core.est.acc_gate, 0.01, 1, "";
    "est.acc_err_gating": core.est.acc_err_gating, 0, 1, "";
    "est.acc_err_lo": core.est.acc_err_lo, 0, 1, "rad";
    "est.acc_err_hi": core.est.acc_err_hi, 0.001, 1.5, "rad";
    "est.acc_err_hold_s": core.est.acc_err_hold_s, 0, 10, "s";
    "est.mag_ref_n": core.est.mag_ref_n, -1, 1, "G";
    "est.mag_norm_gate": core.est.mag_norm_gate, 0.01, 1, "";
    "est.mag_dip_gate": core.est.mag_dip_gate, 0.01, 1.5, "rad";
    "est.boost_kp": core.est.boost_kp, 0, 50, "1/s";
    "est.boost_s": core.est.boost_s, 0, 10, "s";
    "est.clip_hold_s": core.est.clip_hold_s, 0, 10, "s";

    // Estimator: position
    "est.alt_omega": core.est.alt_omega, 0.1, 10, "rad/s";
    "est.baro_gps_tau": core.est.baro_gps_tau, 1, 1000, "s";
    "est.alt_init_wait_s": core.est.alt_init_wait_s, 0, 60, "s";
    "est.hor_tau_p": core.est.hor_tau_p, 0.05, 30, "s";
    "est.hor_tau_v": core.est.hor_tau_v, 0.05, 30, "s";
    "est.gps_delay_comp": core.est.gps_delay_comp, 0, 1, "";
    // The buffer of past predictions is 256 ms long.
    "est.gps_max_delay_s": core.est.gps_max_delay_s, 0, 0.25, "s";
    "est.mag_timeout_s": core.est.mag_timeout_s, 0.02, 10, "s";
    "est.baro_timeout_s": core.est.baro_timeout_s, 0.04, 10, "s";
    "est.gps_vel_timeout_s": core.est.gps_vel_timeout_s, 0.2, 10, "s";
    "est.gps_pos_timeout_s": core.est.gps_pos_timeout_s, 0.2, 10, "s";

    // Estimator: uncertainty and landed detector
    "est.att_std_min": core.est.att_std_min, 0, 1, "rad";
    "est.att_std_growth": core.est.att_std_growth, 0, 1, "rad/s";
    "est.att_std_tau": core.est.att_std_tau, 0.05, 60, "s";
    "est.att_std_max": core.est.att_std_max, 0.01, 3.2, "rad";
    "est.att_std_clip": core.est.att_std_clip, 0, 3.2, "rad";
    "est.pos_std_acc": core.est.pos_std_acc, 0, 10, "m/s2";
    "est.pos_std_max": core.est.pos_std_max, 0.1, 1000, "m";
    "est.alt_std": core.est.alt_std, 0, 100, "m";
    "est.alt_std_growth": core.est.alt_std_growth, 0, 100, "m/s";
    "est.og_acc_tol": core.est.og_acc_tol, 0.01, 10, "m/s2";
    "est.og_rate_tol": core.est.og_rate_tol, 0.001, 5, "rad/s";
    "est.og_vz_tol": core.est.og_vz_tol, 0.01, 5, "m/s";
    "est.og_alt_tol": core.est.og_alt_tol, 0.05, 50, "m";
    "est.og_time_s": core.est.og_time_s, 0.1, 30, "s";

    // Home. `home_source` 1 and the position are for HIL runs (`Limits`).
    "est.home_source": core.est.home_source, 0, 1, "";
    "est.home_lat_rad": core.est.home_lat_rad, -PI / 2.0, PI / 2.0, "rad";
    "est.home_lon_rad": core.est.home_lon_rad, -PI, PI, "rad";
    "est.home_alt_m": core.est.home_alt_m, -500, 9000, "m";
    "est.home_every_arm": core.est.home_every_arm, 0, 1, "";
}

/// What the board can do, for the checks that depend on it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Motor outputs. HIL has no real outputs, so it may use all 8.
    pub outputs: u8,
    /// Home may be a fixed position. Only in HIL: a real vehicle's home comes
    /// from GPS.
    pub fixed_home: bool,
}

/// Check the values against each other, which the per-value ranges can't.
/// The error names the parameter to look at. The mixer is checked by whoever
/// builds it (`fc_core::allocation::Mixer::new`).
pub fn validate(p: &VehicleParams, limits: Limits) -> Result<(), &'static str> {
    let check = |ok: bool, name: &'static str| if ok { Ok(()) } else { Err(name) };
    let a = &p.core.alloc;
    let n = usize::from(a.num_motors);
    check(
        a.num_motors >= 4 && a.num_motors <= limits.outputs,
        "frame.num_motors",
    )?;
    check(
        a.motor_dir.iter().take(n).all(|d| d.abs() == 1.0),
        "frame.motor_dir",
    )?;
    let unit = |v: &[f32; 3]| {
        let sq: f32 = v.iter().map(|x| x * x).sum();
        (0.98..=1.02).contains(&sq)
    };
    check(
        a.motor_axis_b.iter().take(n).all(unit),
        "frame.motor_axis_b",
    )?;

    let map = &p.esc.motor_map;
    let each_once =
        (0..map.len()).all(|o| map.iter().filter(|&&m| usize::from(m) == o).count() == 1);
    let reachable = map.iter().take(n).all(|&m| m < limits.outputs);
    check(each_once && reachable, "esc.motor_map")?;

    // A matrix that flattens or mirrors the field gives no heading.
    let [[a, b, c], [d, e, f], [g, h, i]] = p.cal.mag_softiron;
    let det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    check(det > 0.05, "cal.mag_softiron")?;

    let ml = &p.core.ml;
    let [sticks_and_switches @ .., nav] = &ml.rc_map;
    let used = |c: &u8| ml.rc_map.iter().filter(|x| *x == c).count();
    check(
        sticks_and_switches.iter().all(|c| *c > 0 && used(c) == 1) && (*nav == 0 || used(nav) == 1),
        "rc.map",
    )?;
    // ICD-003 mode numbers: RTL (5) only on the nav switch, 7 is reserved.
    check(
        ml.mode_slots.iter().all(|m| matches!(m, 1..=4 | 6 | 8)),
        "ml.mode_slots",
    )?;
    check(
        ml.nav_slots.iter().all(|m| matches!(m, 0..=6 | 8)),
        "ml.nav_slots",
    )?;
    check(ml.batt_v_crit < ml.batt_v_low, "batt.v_crit")?;
    check(ml.hte_min < ml.hte_max, "ml.hte_min")?;
    check(
        (ml.hte_min..=ml.hte_max).contains(&ml.hover_thrust),
        "pos.hover_thrust",
    )?;

    let pos = &p.core.pos;
    check(pos.thrust_min < pos.thrust_max, "pos.thrust_min")?;
    check(
        pos.thrust_min < pos.hover_thrust && pos.hover_thrust < pos.thrust_max,
        "pos.hover_thrust",
    )?;
    let est = &p.core.est;
    check(est.home_source != 1 || limits.fixed_home, "est.home_source")?;
    check(est.acc_err_lo < est.acc_err_hi, "est.acc_err_lo")?;
    check(est.att_std_min < est.att_std_max, "est.att_std_min")
}

/// `new`, but with the [`REBOOT`] parameters as in `boot`: what the running
/// firmware may use until it restarts.
pub fn until_reboot(new: &VehicleParams, boot: &VehicleParams) -> VehicleParams {
    let mut out = *new;
    for d in TABLE.iter().filter(|d| d.needs_reboot()) {
        for i in 0..usize::from(d.len) {
            (d.set)(&mut out, i, d.get(boot, i));
        }
    }
    out
}
