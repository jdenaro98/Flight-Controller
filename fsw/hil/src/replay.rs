//! Target replay (M6 WP3): the closed-loop vectors
//! (`models/test-vectors/closed_loop`, written by `harness_closed_loop` test
//! 9) through the board, open loop. The board's commands and modes are
//! compared with what Simulink recorded, as fc-core's
//! `closed_loop_vectors.rs` does on the PC, and with the same core run on the
//! PC on the same inputs.

use crate::fly::Pacer;
use crate::session::{Inputs, Session};
use crate::{params, Error, Result};
use fc_core::control_loop::{ControlLoop, CoreParams};
use fc_msgs::FlightMode;
use fc_vectors::Table;
use std::collections::HashMap;
use std::path::Path;

/// Largest motor difference from the recorded command, 0..1. The limit of
/// the PC replays (`closed_loop_vectors.rs`), which measure 0.005 on the quad.
pub const VECTOR_TOL: f32 = 0.01;
/// Largest motor difference from the same core on the PC. Same source, same
/// `f32` arithmetic: this allows rounding only.
pub const REFERENCE_TOL: f32 = 1e-4;
/// Motors aren't compared with the vectors within this many 1 kHz steps of a
/// mode, flag or arming change, where one unit in the last place can move a
/// threshold by a step.
const EVENT_MARGIN: usize = 6;
/// A recorded mode that lasts at least this many 500 Hz rows must have been
/// reported: the board sends changes at most 10 ms apart.
const MODE_MIN_ROWS: usize = 10;

pub struct Vectors {
    imu: Table,
    mag: Table,
    baro: Table,
    gps: Table,
    rc: Table,
    battery: Table,
    mode: Table,
    cmd: Table,
    reference: ControlLoop,
}

impl Vectors {
    /// Load `<dir>/<run>_*.csv` and check the parameters they were flown with
    /// against the board's.
    pub fn load(dir: &Path, run: &str) -> Result<Self> {
        let json = dir.join(format!("{run}_fsw_params.json"));
        if !json.is_file() {
            return Err(Error::Setup(format!(
                "{} not found: the vectors are gitignored, write them with \
                 models/harness/run_harness_closed_loop_tests.m (test 9)",
                json.display()
            )));
        }
        let d = params::differences(&json);
        if !d.is_empty() {
            return Err(Error::Setup(format!(
                "{run} was flown with other parameters than the hil firmware has built in \
                 (CoreParams::hil_quad_x_7in):\n  {}",
                d.join("\n  ")
            )));
        }
        Self::with_params(dir, run, fc_sil::load_params(&json))
    }

    /// Load the CSVs only, flown with `p`.
    pub fn with_params(dir: &Path, run: &str, p: CoreParams) -> Result<Self> {
        let t = |s: &str| Table::load(&dir.join(format!("{run}_{s}.csv")));
        Ok(Self {
            imu: t("imu"),
            mag: t("mag"),
            baro: t("baro"),
            gps: t("gps"),
            rc: t("rc"),
            battery: t("battery"),
            mode: t("flight_mode"),
            cmd: t("actuator_cmd"),
            reference: ControlLoop::with_params(p)
                .map_err(|e| Error::Setup(format!("no mixer for {run}: {e:?}")))?,
        })
    }

    pub fn steps(&self) -> usize {
        self.imu.len().min(self.cmd.len())
    }

    /// 500 Hz row for a 1 kHz step.
    fn slow(&self, t: &Table, k: usize) -> usize {
        (k / 2).min(t.len() - 1)
    }

    fn inputs(&self, k: usize) -> Inputs {
        Inputs {
            imu: fc_sil::imu_from(self.imu.row(k)),
            mag: fc_sil::mag_from(self.mag.row(k)),
            baro: fc_sil::baro_from(self.baro.row(k)),
            gps: fc_sil::gps_from(self.gps.row(k)),
            rc: fc_sil::rc_from(self.rc.row(self.slow(&self.rc, k))),
            battery: fc_sil::battery_from(self.battery.row(self.slow(&self.battery, k))),
        }
    }

    /// Mode, armed, flags, failsafe reason of a recorded `FlightMode` row.
    fn mode_key(&self, row: usize) -> (u8, bool, u16, u8) {
        let m = &self.mode;
        (
            m.u8(row, "mode"),
            m.bool(row, "armed"),
            m.u16(row, "flags"),
            m.u8(row, "failsafe_reason"),
        )
    }

    /// First rows of each stretch with constant mode, plus the end.
    fn mode_changes(&self) -> Vec<usize> {
        let n = self.mode.len();
        let mut v = vec![0];
        v.extend((1..n).filter(|&j| self.mode_key(j) != self.mode_key(j - 1)));
        v.push(n);
        v
    }
}

#[derive(Clone, Debug, Default)]
pub struct Replay {
    pub steps: u64,
    pub modes_seen: u64,
    pub modes_differ: u64,
    /// Recorded mode stretches the board never reported.
    pub modes_missing: u64,
    pub armed_differs: u64,
    /// Against the recorded commands, away from events.
    pub vector_worst: f32,
    pub vector_worst_step: u64,
    /// Against the same core on the PC, every step.
    pub reference_worst: f32,
    pub reference_worst_step: u64,
    pub late_steps: u64,
    pub wall_s: f64,
}

impl Replay {
    pub fn passed(&self) -> bool {
        self.steps > 0
            && self.modes_seen > 0
            && self.modes_differ == 0
            && self.modes_missing == 0
            && self.armed_differs == 0
            && self.vector_worst <= VECTOR_TOL
            && self.reference_worst <= REFERENCE_TOL
    }
}

pub fn replay(
    s: &mut Session,
    mut v: Vectors,
    max_steps: Option<usize>,
    pace_hz: Option<f64>,
) -> Result<Replay> {
    let n = v.steps().min(max_steps.unwrap_or(usize::MAX));
    let mut r = Replay::default();
    let changes = v.mode_changes();
    let mut near_event = vec![false; n];
    for &j in &changes[1..changes.len() - 1] {
        let (from, to) = ((2 * j).saturating_sub(EVENT_MARGIN), 2 * j + EVENT_MARGIN);
        near_event[from.min(n)..to.min(n)].fill(true);
    }
    let rows: HashMap<u64, usize> = (0..n).map(|k| (v.imu.u64(k, "t_us"), k / 2)).collect();
    let mut seen = vec![false; v.mode.len()];
    let mut pacer = Pacer::new(pace_hz);

    s.start()?;
    let start = std::time::Instant::now();
    for (k, &event) in near_event.iter().enumerate() {
        let i = v.inputs(k);
        r.late_steps += u64::from(pacer.wait());
        let got = s.step(&i)?;
        r.steps += 1;

        let c = &mut v.reference.inputs;
        (c.mag, c.baro, c.gps, c.rc, c.battery) = (i.mag, i.baro, i.gps, i.rc, i.battery);
        let (want, _) = v.reference.step(&i.imu, |_| {});
        for (g, w) in got.motor.iter().zip(&want.motor) {
            worst(
                (g - w).abs(),
                k,
                &mut r.reference_worst,
                &mut r.reference_worst_step,
            );
        }
        check_modes(s.take_modes(), &v, &rows, &mut seen, &mut r);

        let recorded = v.cmd.row(k);
        if event {
            continue;
        }
        if got.armed != (recorded[10] != 0.0) {
            r.armed_differs += 1;
            continue;
        }
        for (g, w) in got.motor.iter().zip(&recorded[1..9]) {
            worst(
                (g - *w as f32).abs(),
                k,
                &mut r.vector_worst,
                &mut r.vector_worst_step,
            );
        }
    }
    r.wall_s = start.elapsed().as_secs_f64();
    s.stop()?;
    check_modes(s.take_modes(), &v, &rows, &mut seen, &mut r);
    for w in changes.windows(2) {
        let end = w[1].min(n / 2);
        if end >= w[0] + MODE_MIN_ROWS && !seen[w[0]..end].contains(&true) {
            r.modes_missing += 1;
        }
    }
    Ok(r)
}

/// A NaN counts as the worst there is.
fn worst(e: f32, k: usize, max: &mut f32, at: &mut u64) {
    if e > *max || (e.is_nan() && !max.is_nan()) {
        (*max, *at) = (e, k as u64);
    }
}

fn check_modes(
    got: Vec<FlightMode>,
    v: &Vectors,
    rows: &HashMap<u64, usize>,
    seen: &mut [bool],
    r: &mut Replay,
) {
    for m in got {
        r.modes_seen += 1;
        let key = (m.mode, m.armed, m.flags, m.failsafe_reason);
        match rows.get(&m.t_us).filter(|&&j| j < seen.len()) {
            Some(&j) if v.mode_key(j) == key => seen[j] = true,
            _ => r.modes_differ += 1,
        }
    }
}
