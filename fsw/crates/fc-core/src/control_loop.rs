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
//! | Position / velocity | 20th | 50 Hz | step 1 of 20 (odd) |
//! | Attitude | 2nd | 500 Hz | even |
//! | Rate | step | 1 kHz | |
//! | Allocation | step | 1 kHz | |
//!
//! Mode logic runs at 500 Hz as built in Simulink model 10 (ICD-000's rate
//! table still says 50 Hz). Position runs on an odd step so it never lands on
//! the same step as attitude and mode logic, which spreads the work.
//!
//! In FW-2 every stage is a stub and the command is always disarmed: this
//! fixes the call order, the rates and the data flow that M5 fills in with
//! the Rust ports of the Simulink models. The board passes a `mark` callback
//! that is called after each stage, so it can time each one without this
//! crate knowing about clocks.

use fc_msgs::{ActuatorCommand, ImuSample, TimeUs};

/// Mode logic and attitude run every this many steps (500 Hz).
pub const ATTITUDE_DIV: u32 = 2;
/// Position / velocity runs every this many steps (50 Hz).
pub const POSITION_DIV: u32 = 20;
/// Position runs when `step % POSITION_DIV == POSITION_PHASE`. Odd, so it is
/// never on an attitude step.
pub const POSITION_PHASE: u32 = 1;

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
                s: d as f32 * 1e-6,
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

/// The flight core as the board's control task sees it.
pub struct ControlLoop {
    clock: StepClock,
    step: u32,
    num_motors: u8,
}

impl ControlLoop {
    /// `num_motors` is ICD-005 `frame.num_motors` (4 for the quad).
    pub const fn new(num_motors: u8) -> Self {
        Self {
            clock: StepClock::new(),
            step: 0,
            num_motors,
        }
    }

    /// Run one step on a new IMU sample. `mark` is called once after each
    /// stage that ran, in order. Returns the command for the output driver.
    pub fn step(
        &mut self,
        imu: &ImuSample,
        mut mark: impl FnMut(Stage),
    ) -> (ActuatorCommand, StepInfo) {
        let dt = self.clock.dt(imu.t_us);
        let step = self.step;
        self.step = self.step.wrapping_add(1);
        let due = Due::at(step);

        for stage in Stage::ALL {
            if due.runs(stage) {
                // M5: estimator predict/update, mode logic, position,
                // attitude, rate and allocation go here, each a plain
                // function on structs from fc-msgs (ICD-002/003/004).
                mark(stage);
            }
        }

        // FW-2: nothing can arm yet (bench arming is WP4), so the command is
        // always disarmed. An invalid IMU sample must also give disarmed once
        // the real stages are in.
        let cmd = ActuatorCommand::disarmed(imu.t_us, self.num_motors);
        (cmd, StepInfo { step, due, dt })
    }

    /// No IMU sample arrived in time: command the motors off and make the
    /// next step's `dt` nominal. Doesn't advance the stage schedule.
    pub fn imu_timeout(&mut self, now_us: TimeUs) -> ActuatorCommand {
        self.clock.reset();
        ActuatorCommand::disarmed(now_us, self.num_motors)
    }
}
