//! The board side of ICD-007 "Parameters" (M7): what may be changed when,
//! and what the PC is told. Pure, like the rest of `fc-core`; the firmware's
//! `params.rs` does the flash and the hand-over to the control task, and the
//! HIL tool's virtual board runs the same code.
//!
//! Four copies of the vehicle's parameters explain every state:
//! - `defaults`: what this firmware flies with nothing stored;
//! - `saved`: what the next boot would load;
//! - `active`: what was last applied;
//! - `staged`: `active` plus the writes since. Values that only make sense
//!   together (a new frame) are written one by one and checked as a set on
//!   apply.
//!
//! The control task never sees anything but a checked set, and only while
//! disarmed ([`ParamServer::in_use`], ICD-005 "Rules").

use crate::allocation::Mixer;
use fc_msgs::{
    ParamAck, ParamCommand, ParamInfo, ParamResult, ParamStatus, ParamStored, ParamValue,
    ParamWrite, TimeUs,
};
use fc_params::store::Loaded;
use fc_params::table::{self, until_reboot, Limits, ParamDef, ValueError, TABLE};
use fc_params::VehicleParams;

/// `ParamAck::index` when the ack isn't about one parameter.
pub const NO_INDEX: u16 = u16::MAX;

/// What the build and the board allow.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ServerConfig {
    pub limits: Limits,
    /// Changed values can be saved.
    pub storage: bool,
    /// The parameters marked "at the next boot" take effect on apply. True
    /// for HIL, where the drivers that read them once don't run.
    pub no_reboot: bool,
}

/// What the caller has to do for an accepted [`ParamCommand`], before it
/// sends the ack.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Todo {
    Nothing,
    /// Hand [`ParamServer::to_apply`] to the control loop, then call
    /// [`ParamServer::applied`].
    Apply,
    /// Store [`ParamServer::active`], then call [`ParamServer::saved`].
    Save,
    /// Restart, after the ack is on the wire.
    Reboot,
}

pub struct ParamServer {
    cfg: ServerConfig,
    defaults: VehicleParams,
    saved: VehicleParams,
    active: VehicleParams,
    staged: VehicleParams,
    /// What the drivers started with.
    boot: VehicleParams,
    table: u32,
    stored: ParamStored,
    skipped: u16,
    blocked: bool,
}

/// The first parameter that keeps `p` from flying.
pub fn check(p: &VehicleParams, limits: Limits) -> Result<(), &'static str> {
    table::validate(p, limits)?;
    Mixer::new(&p.core.alloc)
        .map(|_| ())
        .map_err(|_| "frame.motor_pos_b")
}

impl ParamServer {
    /// At boot: `loaded` is `defaults` with the stored values on top, and
    /// `found` what the store said about them. A stored set that doesn't
    /// pass the checks isn't flown; it is staged, so it can be looked at and
    /// repaired over the link.
    pub fn new(
        cfg: ServerConfig,
        defaults: VehicleParams,
        loaded: VehicleParams,
        found: Loaded,
    ) -> Self {
        let usable = check(&loaded, cfg.limits).is_ok();
        let active = if usable { loaded } else { defaults };
        let stored = match (found.found, usable) {
            (true, false) => ParamStored::Unusable,
            (false, _) if found.damaged => ParamStored::Unusable,
            (false, _) => ParamStored::None,
            (true, true) if found.skipped > 0 || found.damaged => ParamStored::Partly,
            (true, true) => ParamStored::Loaded,
        };
        Self {
            cfg,
            defaults,
            saved: active,
            active,
            staged: loaded,
            boot: active,
            table: table::table_id(),
            stored,
            skipped: found.skipped,
            blocked: matches!(stored, ParamStored::Partly | ParamStored::Unusable),
        }
    }

    /// The last applied set. Its "at the next boot" values may still be
    /// waiting; [`ParamServer::in_use`] is what the vehicle runs on.
    pub fn active(&self) -> &VehicleParams {
        &self.active
    }

    pub fn defaults(&self) -> &VehicleParams {
        &self.defaults
    }

    /// What the flight core and the drivers run on now.
    pub fn in_use(&self) -> VehicleParams {
        self.usable_now(&self.active)
    }

    /// What they would run on after an apply.
    pub fn to_apply(&self) -> VehicleParams {
        self.usable_now(&self.staged)
    }

    fn usable_now(&self, p: &VehicleParams) -> VehicleParams {
        if self.cfg.no_reboot {
            *p
        } else {
            until_reboot(p, &self.boot)
        }
    }

    /// Don't arm: the boot couldn't use everything stored, and nobody has
    /// saved since.
    pub fn arming_blocked(&self) -> bool {
        self.blocked
    }

    pub fn status(&self, t_us: TimeUs) -> ParamStatus {
        ParamStatus {
            t_us,
            table: self.table,
            count: TABLE.len() as u16,
            staged: self.staged != self.active,
            unsaved: self.active != self.saved,
            reboot_needed: self.in_use() != self.active,
            stored: self.stored as u8,
            skipped: self.skipped,
            arming_blocked: self.blocked,
        }
    }

    pub fn info(&self, index: u16) -> Option<ParamInfo> {
        let d = TABLE.get(usize::from(index))?;
        Some(ParamInfo {
            index,
            name: padded(d.name),
            unit: padded(d.unit),
            kind: d.kind as u8,
            len: d.len,
            flags: d.flags,
            min: d.min,
            max: d.max,
        })
    }

    /// One element of the staged set; `None` past the parameter's end.
    pub fn value(&self, index: u16, element: u8) -> Option<ParamValue> {
        let d = TABLE.get(usize::from(index))?;
        (element < d.len).then(|| ParamValue {
            index,
            element,
            value: d.get(&self.staged, usize::from(element)),
            default: d.get(&self.defaults, usize::from(element)),
        })
    }

    /// Change one element of the staged set. Allowed while armed: nothing in
    /// use changes.
    pub fn write(&mut self, w: &ParamWrite) -> ParamAck {
        let result = if w.table != self.table {
            ParamResult::WrongTable
        } else {
            match TABLE.get(usize::from(w.index)) {
                None => ParamResult::Unknown,
                Some(d) => self.write_element(d, w),
            }
        };
        ParamAck {
            op: 0,
            result: result as u8,
            index: w.index,
            element: w.element,
        }
    }

    fn write_element(&mut self, d: &ParamDef, w: &ParamWrite) -> ParamResult {
        match d.set(&mut self.staged, usize::from(w.element), w.value) {
            Ok(()) => ParamResult::Ok,
            Err(ValueError::Element) => ParamResult::Unknown,
            Err(ValueError::NotANumber) => ParamResult::NotANumber,
            Err(ValueError::OutOfRange) => ParamResult::OutOfRange,
        }
    }

    /// Check a command. `armed`: the gate or mode logic is armed. An `Err` is
    /// the refusal to send back.
    pub fn command(&mut self, c: &ParamCommand, armed: bool) -> Result<Todo, ParamAck> {
        let refuse = |r| Err(ack(c.op, r));
        if c.table != self.table {
            return refuse(ParamResult::WrongTable);
        }
        let disarmed_only = matches!(
            c.op,
            ParamCommand::APPLY | ParamCommand::SAVE | ParamCommand::REBOOT
        );
        if disarmed_only && armed {
            return refuse(ParamResult::Armed);
        }
        match c.op {
            ParamCommand::APPLY => match check(&self.staged, self.cfg.limits) {
                Ok(()) => Ok(Todo::Apply),
                Err(name) => Err(ParamAck {
                    index: table::index_of(name).map_or(NO_INDEX, |i| i as u16),
                    ..ack(c.op, ParamResult::Conflict)
                }),
            },
            ParamCommand::SAVE if !self.cfg.storage => refuse(ParamResult::NoStorage),
            ParamCommand::SAVE if self.staged != self.active => refuse(ParamResult::NotApplied),
            ParamCommand::SAVE => Ok(Todo::Save),
            ParamCommand::DISCARD => {
                self.staged = self.active;
                Ok(Todo::Nothing)
            }
            ParamCommand::DEFAULTS => {
                self.staged = self.defaults;
                Ok(Todo::Nothing)
            }
            ParamCommand::REBOOT => Ok(Todo::Reboot),
            _ => refuse(ParamResult::Unknown),
        }
    }

    /// The control loop runs on [`ParamServer::to_apply`] now.
    pub fn applied(&mut self) {
        self.active = self.staged;
    }

    /// [`ParamServer::active`] is in flash.
    pub fn saved(&mut self) {
        self.saved = self.active;
        self.stored = ParamStored::Loaded;
        self.skipped = 0;
        self.blocked = false;
    }
}

/// An ack for a command, about no parameter in particular.
pub fn ack(op: u8, result: ParamResult) -> ParamAck {
    ParamAck {
        op,
        result: result as u8,
        index: NO_INDEX,
        element: 0,
    }
}

fn padded<const N: usize>(s: &str) -> [u8; N] {
    let mut out = [0; N];
    for (o, b) in out.iter_mut().zip(s.bytes()) {
        *o = b;
    }
    out
}
