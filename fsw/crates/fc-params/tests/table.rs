//! The parameter table (M7): unique names, defaults inside their limits,
//! exact round trips, and the cross-checks.

use fc_params::table::{self, until_reboot, validate, Limits, ValueError, TABLE};
use fc_params::{CoreParams, VehicleParams};
use std::collections::BTreeSet;

const QUAD: Limits = Limits { outputs: 4, fixed_home: false };
const SIM: Limits = Limits { outputs: 8, fixed_home: true };

fn def(name: &str) -> &'static table::ParamDef {
    &TABLE[table::index_of(name).unwrap()]
}

fn set(p: &mut VehicleParams, name: &str, i: usize, v: f64) {
    def(name).set(p, i, v).unwrap();
}

#[test]
fn names_and_hashes_are_unique() {
    let names: BTreeSet<_> = TABLE.iter().map(|d| d.name).collect();
    let hashes: BTreeSet<_> = TABLE.iter().map(|d| d.hash).collect();
    assert_eq!(names.len(), TABLE.len());
    assert_eq!(hashes.len(), TABLE.len());
    assert!(names.iter().all(|n| n.contains('.')));
}

/// Flash and saved files depend on these; a change here loses stored values.
#[test]
fn hash_is_pinned() {
    // FNV-1a 32 of "a" is a published test value; same function, one name.
    assert_eq!(def("rate.kp").hash, fnv1a_reference("rate.kp"));
    assert_eq!(fnv1a_reference("a"), 0xE40C_292C);
}

fn fnv1a_reference(s: &str) -> u32 {
    s.bytes().fold(0x811C_9DC5, |h, b| {
        (h ^ u32::from(b)).wrapping_mul(16_777_619)
    })
}

#[test]
fn defaults_are_valid_and_survive_a_rewrite() {
    let hil = VehicleParams {
        core: CoreParams::hil_quad_x_7in(),
        ..Default::default()
    };
    for (p, limits) in [(VehicleParams::default(), QUAD), (hil, SIM)] {
        assert_eq!(validate(&p, limits), Ok(()));
        let mut q = p;
        for d in TABLE {
            for i in 0..usize::from(d.len) {
                d.set(&mut q, i, d.get(&p, i))
                    .unwrap_or_else(|e| panic!("{}[{i}]: {e:?}", d.name));
            }
        }
        assert_eq!(p, q);
    }
}

/// Every element reaches a field of its own: writing one changes that
/// element and nothing else in the table.
#[test]
fn elements_do_not_overlap() {
    let base = VehicleParams::default();
    for d in TABLE {
        for i in 0..usize::from(d.len) {
            let old = d.get(&base, i);
            let new = if old == d.max { d.min } else { d.max };
            let mut p = base;
            d.set(&mut p, i, new).unwrap();
            assert!(
                (d.get(&p, i) - new).abs() <= 1e-6 * new.abs(),
                "{}[{i}]",
                d.name
            );
            for o in TABLE {
                for j in 0..usize::from(o.len) {
                    if (o.name, j) != (d.name, i) {
                        assert_eq!(o.get(&p, j), o.get(&base, j), "{} moved {}", d.name, o.name);
                    }
                }
            }
        }
    }
}

/// The table is complete: with every listed value and the known fixed ones
/// put back, nothing else in the set can differ.
#[test]
fn every_vehicle_field_is_listed() {
    let text = format!("{:?}", VehicleParams::default().core);
    let numbers = text
        .split(|c: char| !(c.is_ascii_alphanumeric() || "._-".contains(c)))
        .filter(|w| w.parse::<f64>().is_ok() || *w == "true" || *w == "false")
        .count();
    let listed: usize = TABLE
        .iter()
        .filter(|d| {
            !["board.", "esc.", "cal."]
                .iter()
                .any(|g| d.name.starts_with(g))
        })
        .map(|d| usize::from(d.len))
        .sum();
    // Fixed: dt of est, ml, pos, att, rate and alloc; g and the four ISA
    // constants. Listed once but held twice: the hover thrust.
    assert_eq!(numbers, listed + 6 + 5 + 1);
}

#[test]
fn bad_values_are_refused_and_change_nothing() {
    let base = VehicleParams::default();
    let mut p = base;
    let mut try_set = |name: &str, i, v| def(name).set(&mut p, i, v);
    assert_eq!(try_set("rate.kp", 3, 0.1), Err(ValueError::Element));
    assert_eq!(try_set("rate.kp", 0, f64::NAN), Err(ValueError::NotANumber));
    assert_eq!(
        try_set("rate.kp", 0, f64::INFINITY),
        Err(ValueError::NotANumber)
    );
    assert_eq!(try_set("rate.kp", 0, -0.1), Err(ValueError::OutOfRange));
    assert_eq!(try_set("rc.map", 0, 1.5), Err(ValueError::NotANumber));
    assert_eq!(try_set("rc.map", 0, 300.0), Err(ValueError::OutOfRange));
    assert_eq!(
        try_set("est.acc_gating", 0, 2.0),
        Err(ValueError::OutOfRange)
    );
    assert_eq!(p, base);
}

#[test]
fn hover_thrust_is_one_parameter() {
    let mut p = VehicleParams::default();
    set(&mut p, "pos.hover_thrust", 0, 0.25);
    assert_eq!(
        (p.core.pos.hover_thrust, p.core.ml.hover_thrust),
        (0.25, 0.25)
    );
    assert!(table::index_of("ml.hover_thrust").is_none());
}

#[test]
fn values_are_checked_against_each_other() {
    let bad = |changes: &[(&str, usize, f64)]| {
        let mut p = VehicleParams::default();
        for &(name, i, v) in changes {
            set(&mut p, name, i, v);
        }
        validate(&p, QUAD).err()
    };
    assert_eq!(bad(&[]), None);
    assert_eq!(
        bad(&[("frame.num_motors", 0, 6.0)]),
        Some("frame.num_motors")
    );
    assert_eq!(bad(&[("frame.motor_dir", 1, 0.5)]), Some("frame.motor_dir"));
    assert_eq!(
        bad(&[("frame.motor_axis_b", 2, 0.0)]),
        Some("frame.motor_axis_b")
    );
    // Two motors on one output, then a motor on an output that isn't there.
    assert_eq!(bad(&[("esc.motor_map", 0, 1.0)]), Some("esc.motor_map"));
    assert_eq!(
        bad(&[("esc.motor_map", 0, 4.0), ("esc.motor_map", 4, 0.0)]),
        Some("esc.motor_map")
    );
    assert_eq!(
        bad(&[("esc.motor_map", 0, 1.0), ("esc.motor_map", 1, 0.0)]),
        None
    );
    assert_eq!(bad(&[("rc.map", 4, 6.0)]), Some("rc.map"));
    assert_eq!(bad(&[("rc.map", 3, 0.0)]), Some("rc.map"));
    assert_eq!(bad(&[("rc.map", 6, 0.0)]), None);
    assert_eq!(bad(&[("ml.mode_slots", 0, 5.0)]), Some("ml.mode_slots"));
    assert_eq!(bad(&[("ml.nav_slots", 0, 7.0)]), Some("ml.nav_slots"));
    assert_eq!(bad(&[("batt.v_crit", 0, 3.6)]), Some("batt.v_crit"));
    assert_eq!(
        bad(&[("pos.hover_thrust", 0, 0.6)]),
        Some("pos.hover_thrust")
    );
}

#[test]
fn reboot_parameters_wait() {
    let boot = VehicleParams::default();
    let mut new = boot;
    set(&mut new, "board.imu_rot", 0, 4.0);
    set(&mut new, "rc.map", 2, 9.0);
    set(&mut new, "rate.kp", 0, 0.3);
    let now = until_reboot(&new, &boot);
    assert_eq!(now.board, boot.board);
    assert_eq!(now.core.ml.rc_map, boot.core.ml.rc_map);
    assert_eq!(now.core.rate.kp[0], 0.3);
}

/// A real vehicle's home comes from GPS; only the simulator may fix it.
#[test]
fn a_fixed_home_is_for_hil_only() {
    let mut p = VehicleParams::default();
    assert_eq!(p.core.est.home_source, 0);
    set(&mut p, "est.home_source", 0, 1.0);
    assert_eq!(validate(&p, QUAD), Err("est.home_source"));
    assert_eq!(validate(&p, SIM), Ok(()));
}

/// A soft-iron matrix that flattens the field can't be stored.
#[test]
fn a_flattening_soft_iron_is_refused() {
    let mut p = VehicleParams::default();
    set(&mut p, "cal.mag_softiron", 8, 0.0);
    assert_eq!(validate(&p, QUAD), Err("cal.mag_softiron"));
}
