//! ICD-007 "Parameters", board side (M7).

use fc_core::param_server::{check, ParamServer, ServerConfig, Todo, NO_INDEX};
use fc_msgs::{ParamAck, ParamCommand, ParamResult, ParamStored, ParamWrite};
use fc_params::store::Loaded;
use fc_params::table::{index_of, Limits, TABLE};
use fc_params::VehicleParams;

const FLIGHT: ServerConfig = ServerConfig {
    limits: Limits { outputs: 4, fixed_home: false },
    storage: true,
    no_reboot: false,
};
const HIL: ServerConfig = ServerConfig {
    limits: Limits { outputs: 8, fixed_home: true },
    storage: false,
    no_reboot: true,
};
const FOUND: Loaded = Loaded {
    found: true,
    applied: 1,
    skipped: 0,
    damaged: false,
};

fn server(cfg: ServerConfig) -> ParamServer {
    let p = VehicleParams::default();
    ParamServer::new(cfg, p, p, Loaded::default())
}

fn write(s: &mut ParamServer, name: &str, element: u8, value: f64) -> ParamResult {
    let a = s.write(&ParamWrite {
        table: s.status(0).table,
        index: index_of(name).unwrap() as u16,
        element,
        value,
    });
    ParamResult::from_u8(a.result).unwrap()
}

fn command(s: &mut ParamServer, op: u8, armed: bool) -> Result<Todo, ParamAck> {
    let table = s.status(0).table;
    s.command(&ParamCommand { table, op }, armed)
}

fn refused(r: Result<Todo, ParamAck>) -> ParamResult {
    ParamResult::from_u8(r.unwrap_err().result).unwrap()
}

#[test]
fn a_change_goes_staged_applied_saved() {
    let mut s = server(FLIGHT);
    assert_eq!(write(&mut s, "rate.kp", 1, 0.3), ParamResult::Ok);
    let st = s.status(0);
    assert!(st.staged && !st.unsaved);
    assert_eq!(s.in_use().core.rate.kp[1], 0.19);

    assert_eq!(
        refused(command(&mut s, ParamCommand::SAVE, false)),
        ParamResult::NotApplied
    );
    assert_eq!(command(&mut s, ParamCommand::APPLY, false), Ok(Todo::Apply));
    assert_eq!(s.to_apply().core.rate.kp[1], 0.3);
    s.applied();
    let st = s.status(0);
    assert!(!st.staged && st.unsaved && !st.reboot_needed);
    assert_eq!(s.in_use().core.rate.kp[1], 0.3);

    assert_eq!(command(&mut s, ParamCommand::SAVE, false), Ok(Todo::Save));
    s.saved();
    assert!(!s.status(0).unsaved);
}

#[test]
fn nothing_in_use_changes_while_armed() {
    let mut s = server(FLIGHT);
    assert_eq!(write(&mut s, "rate.kp", 0, 0.3), ParamResult::Ok);
    for op in [
        ParamCommand::APPLY,
        ParamCommand::SAVE,
        ParamCommand::REBOOT,
    ] {
        assert_eq!(refused(command(&mut s, op, true)), ParamResult::Armed);
    }
    assert_eq!(s.in_use(), VehicleParams::default());
}

#[test]
fn a_contradictory_set_names_the_parameter() {
    let mut s = server(FLIGHT);
    // Two motors on top of each other in both axes: no mixer.
    for (e, v) in [
        (0, 0.0),
        (1, 0.0),
        (3, 0.0),
        (4, 0.0),
        (6, 0.0),
        (7, 0.0),
        (9, 0.0),
        (10, 0.0),
    ] {
        write(&mut s, "frame.motor_pos_b", e, v);
    }
    let a = command(&mut s, ParamCommand::APPLY, false).unwrap_err();
    assert_eq!(a.result, ParamResult::Conflict as u8);
    assert_eq!(TABLE[usize::from(a.index)].name, "frame.motor_pos_b");
    // Six motors need six outputs: fine for HIL, not for this board.
    let mut s = server(FLIGHT);
    write(&mut s, "frame.num_motors", 0, 6.0);
    let a = command(&mut s, ParamCommand::APPLY, false).unwrap_err();
    assert_eq!(TABLE[usize::from(a.index)].name, "frame.num_motors");
    assert_eq!(
        command(&mut s, ParamCommand::DISCARD, false),
        Ok(Todo::Nothing)
    );
    assert_eq!(command(&mut s, ParamCommand::APPLY, false), Ok(Todo::Apply));
}

#[test]
fn reboot_parameters_wait_except_in_hil() {
    let mut s = server(FLIGHT);
    write(&mut s, "board.imu_rot", 0, 4.0);
    command(&mut s, ParamCommand::APPLY, false).unwrap();
    s.applied();
    assert_eq!(s.in_use().board.imu_rot, 0);
    assert!(s.status(0).reboot_needed);

    let mut s = server(HIL);
    write(&mut s, "rc.map", 6, 0.0);
    command(&mut s, ParamCommand::APPLY, false).unwrap();
    s.applied();
    assert_eq!(s.in_use().core.ml.rc_map[6], 0);
    assert!(!s.status(0).reboot_needed);
    assert_eq!(
        refused(command(&mut s, ParamCommand::SAVE, false)),
        ParamResult::NoStorage
    );
}

#[test]
fn another_firmwares_indexes_are_refused() {
    let mut s = server(FLIGHT);
    let table = s.status(0).table ^ 1;
    let w = ParamWrite {
        table,
        index: 0,
        element: 0,
        value: 5.0,
    };
    assert_eq!(s.write(&w).result, ParamResult::WrongTable as u8);
    let c = ParamCommand {
        table,
        op: ParamCommand::DEFAULTS,
    };
    assert_eq!(refused(s.command(&c, false)), ParamResult::WrongTable);
    assert!(!s.status(0).staged);
}

#[test]
fn nonsense_is_refused() {
    let mut s = server(FLIGHT);
    let table = s.status(0).table;
    let w = ParamWrite {
        table,
        index: 9999,
        element: 0,
        value: 0.0,
    };
    assert_eq!(s.write(&w).result, ParamResult::Unknown as u8);
    assert_eq!(write(&mut s, "rate.kp", 3, 0.1), ParamResult::Unknown);
    assert_eq!(write(&mut s, "rate.kp", 0, 99.0), ParamResult::OutOfRange);
    assert_eq!(
        write(&mut s, "rate.kp", 0, f64::NAN),
        ParamResult::NotANumber
    );
    assert_eq!(refused(command(&mut s, 77, false)), ParamResult::Unknown);
    assert!(s.info(9999).is_none() && s.value(0, 200).is_none());
    assert!(!s.status(0).staged);
}

#[test]
fn boot_with_stored_values() {
    let d = VehicleParams::default();
    let mut stored = d;
    stored.core.rate.kp[0] = 0.25;
    let s = ParamServer::new(FLIGHT, d, stored, FOUND);
    assert_eq!(s.in_use(), stored);
    assert_eq!(s.status(0).stored(), Some(ParamStored::Loaded));
    assert!(!s.arming_blocked() && !s.status(0).staged && !s.status(0).unsaved);
}

/// Something stored was lost: fly nothing until someone has looked at it.
#[test]
fn a_partly_lost_set_blocks_arming_until_saved() {
    let d = VehicleParams::default();
    for found in [
        Loaded {
            skipped: 1,
            ..FOUND
        },
        Loaded {
            damaged: true,
            ..FOUND
        },
        Loaded {
            found: false,
            damaged: true,
            ..FOUND
        },
    ] {
        let mut s = ParamServer::new(FLIGHT, d, d, found);
        assert!(s.arming_blocked() && s.status(0).arming_blocked);
        assert_eq!(command(&mut s, ParamCommand::SAVE, false), Ok(Todo::Save));
        s.saved();
        assert!(!s.arming_blocked());
        assert_eq!(s.status(0).skipped, 0);
    }
}

#[test]
fn an_unusable_stored_set_is_staged_not_flown() {
    let d = VehicleParams::default();
    let mut bad = d;
    bad.core.ml.rc_map[0] = 2; // roll on pitch's channel
    let mut s = ParamServer::new(FLIGHT, d, bad, FOUND);
    assert_eq!(s.in_use(), d);
    assert!(s.arming_blocked() && s.status(0).staged);
    assert_eq!(s.status(0).stored(), Some(ParamStored::Unusable));
    let a = command(&mut s, ParamCommand::APPLY, false).unwrap_err();
    assert_eq!(TABLE[usize::from(a.index)].name, "rc.map");
    assert_eq!(write(&mut s, "rc.map", 0, 1.0), ParamResult::Ok);
    assert_eq!(command(&mut s, ParamCommand::APPLY, false), Ok(Todo::Apply));
}

#[test]
fn acks_without_a_parameter_say_so() {
    let mut s = server(FLIGHT);
    let a = command(&mut s, ParamCommand::APPLY, true).unwrap_err();
    assert_eq!((a.op, a.index), (ParamCommand::APPLY, NO_INDEX));
    assert_eq!(check(&VehicleParams::default(), FLIGHT.limits), Ok(()));
}
