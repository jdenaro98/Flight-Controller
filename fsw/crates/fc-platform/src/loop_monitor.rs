//! Control-loop health (FW-2 WP1): step time, IMU-edge-to-command latency,
//! missed samples and overruns, turned into a 1 Hz `LoopStatus`.
//!
//! Pure arithmetic on cycle counts like [`crate::timing`], so it is
//! host-tested; the board feeds it `CYCCNT` differences.

use crate::timing::{cycles_to_us, Window};
use fc_msgs::{LoopStatus, TimeUs};

/// Stages timed separately (`fc_core::control_loop::Stage::ALL` order).
pub const STAGES: usize = 6;

/// Collects one second of steps at a time.
pub struct LoopMonitor {
    cpu_hz: u32,
    budget_cycles: u32,
    // Cumulative since boot.
    steps: u32,
    missed: u32,
    overruns: u32,
    imu_timeouts: u32,
    dt_rejects: u32,
    run_step_max: u32,
    // This window.
    window_start_us: Option<TimeUs>,
    window_steps: u32,
    step: Window,
    latency: Window,
    stage: [Window; STAGES],
}

impl LoopMonitor {
    /// `budget_us`: a step longer than this is an overrun.
    pub const fn new(cpu_hz: u32, budget_us: u32) -> Self {
        Self {
            cpu_hz,
            budget_cycles: budget_us * (cpu_hz / 1_000_000),
            steps: 0,
            missed: 0,
            overruns: 0,
            imu_timeouts: 0,
            dt_rejects: 0,
            run_step_max: 0,
            window_start_us: None,
            window_steps: 0,
            step: Window::new(),
            latency: Window::new(),
            stage: [Window::new(); STAGES],
        }
    }

    /// One step finished.
    /// - `step_cycles`: loop wake → command published.
    /// - `latency_cycles`: IMU INT1 edge → command published, if the edge
    ///   stamp belonged to this sample.
    /// - `missed`: samples published since the previous step that the loop
    ///   never saw (the topic subscriber's `Update::missed`).
    /// - `dt_measured`: false if the step used the nominal `dt`.
    ///
    /// Returns true if the step overran the budget (the bench arming gate,
    /// FW-2 WP4, disarms on a streak of them).
    pub fn step(
        &mut self,
        step_cycles: u32,
        latency_cycles: Option<u32>,
        missed: u32,
        dt_measured: bool,
    ) -> bool {
        self.steps = self.steps.wrapping_add(1);
        self.window_steps += 1;
        self.missed = self.missed.wrapping_add(missed);
        self.dt_rejects = self.dt_rejects.wrapping_add(u32::from(!dt_measured));
        let overrun = step_cycles > self.budget_cycles;
        if overrun {
            self.overruns = self.overruns.wrapping_add(1);
        }
        self.run_step_max = self.run_step_max.max(step_cycles);
        self.step.add(step_cycles);
        if let Some(l) = latency_cycles {
            self.latency.add(l);
        }
        overrun
    }

    /// Time spent in stage `index` on this step, cycles.
    pub fn stage(&mut self, index: usize, cycles: u32) {
        if let Some(w) = self.stage.get_mut(index) {
            w.add(cycles);
        }
    }

    /// No sample arrived within the IMU timeout.
    pub fn imu_timeout(&mut self) {
        self.imu_timeouts = self.imu_timeouts.wrapping_add(1);
    }

    /// Worst time per stage this window, µs.
    pub fn stage_max_us(&self) -> [f32; STAGES] {
        self.stage.map(|w| cycles_to_us(w.max, self.cpu_hz))
    }

    /// Close the window at `now_us` and report. The first call only starts
    /// the window (rate 0).
    pub fn status(&mut self, now_us: TimeUs) -> LoopStatus {
        let us = |c: u32| cycles_to_us(c, self.cpu_hz);
        let rate_hz = match self.window_start_us {
            Some(t0) if now_us > t0 => self.window_steps as f32 * 1e6 / (now_us - t0) as f32,
            _ => 0.0,
        };
        let s = LoopStatus {
            t_us: now_us,
            steps: self.steps,
            missed: self.missed,
            overruns: self.overruns,
            imu_timeouts: self.imu_timeouts,
            dt_rejects: self.dt_rejects,
            rate_hz,
            step_mean_us: self.step.mean() * (1e6 / self.cpu_hz as f32),
            step_max_us: us(self.step.max),
            latency_max_us: us(self.latency.max),
            run_step_max_us: us(self.run_step_max),
            stage_max_us: self.stage_max_us(),
        };
        self.window_start_us = Some(now_us);
        self.window_steps = 0;
        self.step = Window::new();
        self.latency = Window::new();
        self.stage = [Window::new(); STAGES];
        s
    }
}
