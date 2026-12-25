//! The control-loop step (FW-2 WP1): one call per `ImuSample`, running each
//! flight-core stage at its ICD-000 rate.
//!
//! The rate is set by the IMU, not by a timer: the board calls
//! [`ControlLoop::step`] each time a new `ImuSample` is published (~978 Hz
//! with the ICM-42688's own clock, see `docs/timing-fw1.md`). Slower stages
//! run every Nth step, so their rates follow the IMU too, and every stage's
//! `dt` comes from the sample timestamps ([`StepClock`]), never from an
//! assumed 1 ms.
//!
//! | Stage | Every | Nominal rate | Step phase |
//! |---|---|---|---|
//! | Estimator (predict) | step | 1 kHz | |
//! | Mode logic | 2nd | 500 Hz | even |
//! | Position / velocity | 20th | 50 Hz | step 0 of 20 (with mode logic) |
//! | Attitude | 2nd | 500 Hz | even |
//! | Rate | step | 1 kHz | |
//! | Allocation | step | 1 kHz | |
//!
//! Mode logic runs at 500 Hz as built in Simulink model 10 (ICD-000's rate
//! table still says 50 Hz). Position runs on the same step as mode logic and
//! attitude, as in Simulink (FW-3): in ALT_HOLD mode logic sends the measured
//! velocity as the velocity setpoint, so the position controller must see
//! the same `VehicleState`. FW-2 ran it one step later to spread the work;
//! the whole-chain replay showed that 1 ms offset winds the velocity and
//! rate integrators up.
//!
//! FW-3 (M5) fills the stages with the Rust ports of the Simulink models
//! (estimator 5, mode logic 10, position 8, attitude 7, rate 6, allocation
//! 9). Slower stages hand their latest output to faster ones (latest value,
//! like Simulink's rate transitions). Routing follows ICD-003: the attitude
//! controller takes the position controller's setpoint while `flags` bit2 is
//! set and mode logic's otherwise; the rate controller takes the attitude
//! controller's output while bit1 is set and mode logic's otherwise. The
//! allocation status feeds the next step's rate controller, and the rate
//! controller's demand the next mode-logic step (hover-thrust estimate), as
//! in the models. The autotune slot between rate and allocation passes the
//! demand through until the autotune port (M9).
//!
//! Handoffs between rates follow the Simulink harness's rate transitions
//! (`harness_closed_loop`, `build_mode_logic_harness.m`): fast to slow is
//! the latest value on the same step; slow to fast is held one fast step,
//! so the 1 kHz rate controller and allocation see mode logic's and the
//! attitude controller's outputs from the step before, and the attitude
//! controller sees the position controller's from its previous run. The
//! controllers were tuned and their margins measured with these delays, so
//! the Rust keeps them (found by the whole-chain replay).
//!
//! Each stage gets the measured time since it last ran as its `dt` (FW-3
//! open question 1: the ICM's clock makes a step ~1.022 ms), or its nominal
//! `dt` when that isn't believable. The board passes a `mark` callback that
//! is called after each stage, so it can time each one without this crate
//! knowing about clocks.

use crate::allocation::{Allocation, Mixer, MixerError};
use crate::control::attitude::AttCtrl;
use crate::control::position::PosCtrl;
use crate::control::rate::RateCtrl;
use crate::estimator::Estimator;
use crate::modes::ModeLogic;
use fc_msgs::control::flags;
use fc_msgs::{
    ActuatorCommand, AllocLog, AllocationStatus, AttCtrlStatus, AttitudeSetpoint, BaroSample,
    BatteryStatus, FlightMode, GpsFix, HomePosition, ImuSample, MagSample, ModeLogicStatus,
    PosCtrlStatus, PositionSetpoint, RateCtrlStatus, RateSetpoint, RcInput, TimeUs,
    TorqueThrustDemand, VehicleState,
};
use fc_params::{AllocParams, AttParams, EstParams, MlParams, PosParams, RateParams};

/// Mode logic and attitude run every this many steps (500 Hz).
pub const ATTITUDE_DIV: u32 = 2;
/// Position / velocity runs every this many steps (50 Hz).
pub const POSITION_DIV: u32 = 20;
/// Position runs when `step % POSITION_DIV == POSITION_PHASE`: on a mode
/// logic step, after it (see the module docs).
pub const POSITION_PHASE: u32 = 0;

/// Fallback `dt` when the sample times can't be trusted, s.
pub const NOMINAL_DT_S: f32 = 0.001;
/// Shortest believable step, µs. Two samples closer than this mean a timing
/// fault (the IMU publishes two decimated groups at once 1 ms apart, so even
/// a late group is 1 ms after the one before it).
pub const DT_MIN_US: u64 = 250;
/// Longest believable step, µs. Longer means samples were lost; the
/// integrators shouldn't take one giant step across the gap.
pub const DT_MAX_US: u64 = 5_000;

/// The flight-core stages, in the order they run within a step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Stage {
    Estimator,
    ModeLogic,
    Position,
    Attitude,
    Rate,
    Allocation,
}

impl Stage {
    pub const ALL: [Stage; 6] = [
        Stage::Estimator,
        Stage::ModeLogic,
        Stage::Position,
        Stage::Attitude,
        Stage::Rate,
        Stage::Allocation,
    ];
}

/// Which of the multi-rate stages are due on a step. The 1 kHz stages
/// (estimator, rate, allocation) run on every step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Due {
    pub mode_logic: bool,
    pub position: bool,
    pub attitude: bool,
}

impl Due {
    /// What's due on step number `step` (0 for the first step).
    pub fn at(step: u32) -> Self {
        let attitude = step.is_multiple_of(ATTITUDE_DIV);
        Self {
            mode_logic: attitude,
            position: step % POSITION_DIV == POSITION_PHASE,
            attitude,
        }
    }

    /// Whether `stage` runs on this step.
    pub fn runs(&self, stage: Stage) -> bool {
        match stage {
            Stage::ModeLogic => self.mode_logic,
            Stage::Position => self.position,
            Stage::Attitude => self.attitude,
            Stage::Estimator | Stage::Rate | Stage::Allocation => true,
        }
    }
}

/// Step `dt` from consecutive sample times.
#[derive(Clone, Copy, Debug, Default)]
pub struct StepClock {
    last_t_us: Option<TimeUs>,
}

/// One step's `dt`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dt {
    /// Seconds. [`NOMINAL_DT_S`] when `measured` is false.
    pub s: f32,
    /// False on the first sample, after [`StepClock::reset`], or when the
    /// difference was outside [`DT_MIN_US`]..=[`DT_MAX_US`].
    pub measured: bool,
}

impl StepClock {
    pub const fn new() -> Self {
        Self { last_t_us: None }
    }

    /// `dt` from the previous sample to the one at `t_us`.
    pub fn dt(&mut self, t_us: TimeUs) -> Dt {
        let prev = self.last_t_us.replace(t_us);
        match prev.and_then(|p| t_us.checked_sub(p)) {
            Some(d) if (DT_MIN_US..=DT_MAX_US).contains(&d) => Dt {
                s: (d as f64 * 1e-6) as f32,
                measured: true,
            },
            _ => Dt {
                s: NOMINAL_DT_S,
                measured: false,
            },
        }
    }

    /// Forget the last sample, so the next `dt` is nominal (after an IMU
    /// timeout or a re-init).
    pub fn reset(&mut self) {
        self.last_t_us = None;
    }
}

/// What one step produced, besides the command.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepInfo {
    /// Step number, 0 for the first.
    pub step: u32,
    pub due: Due,
    pub dt: Dt,
}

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
    /// channel order and switch slots. Until parameters can be uploaded (M7)
    /// this is the one vehicle HIL flies; `fc-hil` compares it with the
    /// harness's `<run>_fsw_params.json` before a run.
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

/// The latest message from every source other than the IMU. The board (or
/// the SIL harness) updates these whenever a new one arrives; the slow
/// sensors are held between arrivals and the estimator detects a new
/// sample by its `t_us` changing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Inputs {
    pub mag: MagSample,
    pub baro: BaroSample,
    pub gps: GpsFix,
    pub rc: RcInput,
    pub battery: BatteryStatus,
}

/// The latest output of every stage, for telemetry, logging and tests.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CoreOutputs {
    pub state: VehicleState,
    pub home: HomePosition,
    pub mode: FlightMode,
    pub ml_status: ModeLogicStatus,
    /// Mode logic's own setpoints (which one is used depends on the flags).
    pub ml_pos_sp: PositionSetpoint,
    pub ml_att_sp: AttitudeSetpoint,
    pub ml_rate_sp: RateSetpoint,
    pub pos_att_sp: AttitudeSetpoint,
    pub pos_status: PosCtrlStatus,
    pub rate_sp: RateSetpoint,
    pub att_status: AttCtrlStatus,
    pub demand: TorqueThrustDemand,
    pub rate_status: RateCtrlStatus,
    pub alloc_status: AllocationStatus,
    pub alloc_log: AllocLog,
    pub command: ActuatorCommand,
}

/// Time since a slower stage last ran.
#[derive(Clone, Copy, Debug, Default)]
struct StageClock {
    last_t_us: Option<TimeUs>,
}

impl StageClock {
    /// Measured seconds since the last run, if within 0.5..2 × nominal;
    /// otherwise the nominal step.
    fn dt(&mut self, t_us: TimeUs, nominal: f32) -> f32 {
        let prev = self.last_t_us.replace(t_us);
        match prev.and_then(|p| t_us.checked_sub(p)) {
            Some(d) => {
                let s = (d as f64 * 1e-6) as f32;
                if s >= 0.5 * nominal && s <= 2.0 * nominal {
                    s
                } else {
                    nominal
                }
            }
            None => nominal,
        }
    }

    fn reset(&mut self) {
        self.last_t_us = None;
    }
}

/// The flight core as the board's control task sees it.
pub struct ControlLoop {
    clock: StepClock,
    step: u32,
    params: CoreParams,
    /// Latest messages from the slow sensors, RC and battery.
    pub inputs: Inputs,
    est: Estimator,
    modes: ModeLogic,
    pos: PosCtrl,
    att: AttCtrl,
    rate: RateCtrl,
    alloc: Allocation,
    ml_clock: StageClock,
    pos_clock: StageClock,
    out: CoreOutputs,
    /// Slow-to-fast handoffs, held one step (see the module docs).
    held: Held,
}

/// Outputs of the slower stages as the faster ones see them.
#[derive(Clone, Copy, Debug, Default)]
struct Held {
    /// Mode logic's FlightMode for the 1 kHz stages.
    mode: FlightMode,
    /// Attitude controller's and mode logic's rate setpoints.
    rate_sp: RateSetpoint,
    ml_rate_sp: RateSetpoint,
    /// Position controller's attitude setpoint for the attitude controller.
    pos_att_sp: AttitudeSetpoint,
}

impl ControlLoop {
    /// The model defaults (7" quad-X placeholders) with `num_motors` from
    /// ICD-005 `frame.num_motors`. Only 4 is a known frame; anything else
    /// panics at boot (no mixer), which is the right place to find out.
    /// Boot only, before the first step, so it isn't on the flight path.
    #[allow(clippy::panic)]
    pub fn new(num_motors: u8) -> Self {
        let params = CoreParams::default();
        assert_eq!(num_motors, params.alloc.num_motors, "no frame preset for this motor count");
        match Self::with_params(params) {
            Ok(cl) => cl,
            Err(_) => panic!("default frame has no mixer"),
        }
    }

    /// Build the core from a parameter set; fails if the frame geometry
    /// gives no usable mixer (the vehicle must not fly).
    pub fn with_params(params: CoreParams) -> Result<Self, MixerError> {
        let mixer = Mixer::new(&params.alloc)?;
        Ok(Self {
            clock: StepClock::new(),
            step: 0,
            inputs: Inputs::default(),
            est: Estimator::new(&params.est),
            modes: ModeLogic::new(&params.ml),
            pos: PosCtrl::new(),
            att: AttCtrl::new(),
            rate: RateCtrl::new(),
            alloc: Allocation::new(mixer),
            ml_clock: StageClock::default(),
            pos_clock: StageClock::default(),
            held: Held::default(),
            out: CoreOutputs {
                command: ActuatorCommand::disarmed(0, params.alloc.num_motors),
                ..Default::default()
            },
            params,
        })
    }

    pub fn params(&self) -> &CoreParams {
        &self.params
    }

    /// Latest output of every stage.
    pub fn outputs(&self) -> &CoreOutputs {
        &self.out
    }

    /// Run one step on a new IMU sample. `mark` is called once after each
    /// stage that ran, in order. Returns the command for the output driver.
    ///
    /// An invalid sample (`valid` false) runs no stage and repeats the last
    /// command: one bad sample must not drop the motors in flight. A run of
    /// them ends in the board's IMU timeout, which commands the motors off.
    pub fn step(
        &mut self,
        imu: &ImuSample,
        mut mark: impl FnMut(Stage),
    ) -> (ActuatorCommand, StepInfo) {
        let dt = self.clock.dt(imu.t_us);
        let step = self.step;
        self.step = self.step.wrapping_add(1);
        let due = Due::at(step);
        let info = StepInfo { step, due, dt };
        if !imu.valid {
            let mut cmd = self.out.command;
            cmd.t_us = imu.t_us;
            return (cmd, info);
        }
        let p = &self.params;
        let dt_s = if dt.measured { dt.s } else { p.rate.dt };
        let i = &self.inputs;
        let o = &mut self.out;

        // Estimator (1 kHz)
        (o.state, o.home) = self.est.step(imu, &i.mag, &i.baro, &i.gps, &p.est, dt_s);
        mark(Stage::Estimator);

        // Mode logic (500 Hz)
        if due.mode_logic {
            let d = self.ml_clock.dt(imu.t_us, p.ml.dt);
            let m = self.modes.step(&i.rc, &o.state, &i.battery, &o.demand, &p.ml, d);
            o.mode = m.mode;
            o.ml_status = m.status;
            o.ml_pos_sp = m.pos_sp;
            o.ml_att_sp = m.att_sp;
            o.ml_rate_sp = m.rate_sp;
            mark(Stage::ModeLogic);
        }

        // Position / velocity (50 Hz)
        if due.position {
            let d = self.pos_clock.dt(imu.t_us, p.pos.dt);
            (o.pos_att_sp, o.pos_status) = self.pos.step(&o.ml_pos_sp, &o.state, &o.mode, &p.pos, d);
            mark(Stage::Position);
        }

        // Attitude (500 Hz), on the position setpoint from its last run
        let h = &mut self.held;
        if due.attitude {
            let sp = if o.mode.has(flags::VEL_CTRL) { h.pos_att_sp } else { o.ml_att_sp };
            (o.rate_sp, o.att_status) = self.att.step(&sp, &o.state, &o.mode, &p.att);
            h.pos_att_sp = o.pos_att_sp;
            mark(Stage::Attitude);
        }

        // Rate (1 kHz), on last step's mode and setpoints
        let sp = if h.mode.has(flags::ATT_CTRL) { h.rate_sp } else { h.ml_rate_sp };
        (o.demand, o.rate_status) =
            self.rate.step(&sp, &o.state, &h.mode, &o.alloc_status, &p.rate, dt_s);
        mark(Stage::Rate);

        // Autotune slot: passes the demand through until M9.

        // Allocation (1 kHz)
        let (cmd, st, log) = self.alloc.step(&o.demand, &h.mode, &p.alloc);
        o.command = cmd;
        o.alloc_status = st;
        o.alloc_log = log;
        mark(Stage::Allocation);

        h.mode = o.mode;
        h.rate_sp = o.rate_sp;
        h.ml_rate_sp = o.ml_rate_sp;

        (cmd, info)
    }

    /// No IMU sample arrived in time: command the motors off and make the
    /// next step's `dt` nominal. Doesn't advance the stage schedule.
    pub fn imu_timeout(&mut self, now_us: TimeUs) -> ActuatorCommand {
        self.clock.reset();
        self.ml_clock.reset();
        self.pos_clock.reset();
        ActuatorCommand::disarmed(now_us, self.params.alloc.num_motors)
    }
}
