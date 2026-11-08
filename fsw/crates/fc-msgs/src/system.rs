//! System and health messages (ID range 0x60-0x6F). Board-side diagnostics
//! that ride the engineering link (ICD-007); nothing in the flight core reads
//! them.

use crate::TimeUs;
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

/// Control-loop health, 1 Hz (FW-2 WP1).
///
/// Counters are cumulative since boot and wrap at 2^32, like `LinkStatus`, so
/// the PC takes differences. Times are for the second that just ended, except
/// `run_step_max_us`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LoopStatus {
    pub t_us: TimeUs,
    /// Control steps run, one per `ImuSample` (plus one per IMU timeout).
    pub steps: u32,
    /// `ImuSample`s published that the loop never stepped on, because it was
    /// still busy with an earlier one. Should stay 0.
    pub missed: u32,
    /// Steps that took longer than the step budget. Should stay 0.
    pub overruns: u32,
    /// Times no `ImuSample` arrived within the IMU timeout; the loop then ran
    /// a step with no new data and commanded the motors off.
    pub imu_timeouts: u32,
    /// Steps whose `dt` from the sample times was out of range (first sample,
    /// a gap or a time going backwards); they used the nominal `dt`.
    pub dt_rejects: u32,
    /// Control-loop rate over the last second, Hz (~978 with the ICM clock).
    pub rate_hz: f32,
    /// Mean and worst step time, µs (loop wake to command published).
    pub step_mean_us: f32,
    pub step_max_us: f32,
    /// Worst IMU INT1 edge → command published, µs.
    pub latency_max_us: f32,
    /// Worst step time since boot, µs.
    pub run_step_max_us: f32,
    /// Worst time per flight-core stage this second, µs, in run order:
    /// estimator, mode logic, position, attitude, rate, allocation
    /// (`fc_core::control_loop::Stage::ALL`).
    pub stage_max_us: [f32; 6],
}
