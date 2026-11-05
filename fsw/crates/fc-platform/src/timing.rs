//! Timing statistics for FW-1 WP8: periods, jitter and latencies measured
//! with a free-running cycle counter (the Cortex-M DWT `CYCCNT` on the
//! target). Pure arithmetic, so it is host-tested; the board supplies the
//! counter readings.
//!
//! Counter values are `u32` and wrap (every 8.3 s at 520 MHz). Every
//! difference here is taken with `wrapping_sub`, which is correct as long as
//! the two readings are less than one wrap apart.

/// Min, max and mean of a series of cycle counts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Window {
    pub n: u32,
    pub sum: u64,
    pub min: u32,
    pub max: u32,
}

impl Window {
    /// Empty, for `const` contexts (same as `Default`).
    pub const fn new() -> Self {
        Self {
            n: 0,
            sum: 0,
            min: 0,
            max: 0,
        }
    }

    pub fn add(&mut self, v: u32) {
        if self.n == 0 {
            self.min = v;
            self.max = v;
        } else {
            self.min = self.min.min(v);
            self.max = self.max.max(v);
        }
        self.n += 1;
        self.sum += u64::from(v);
    }

    /// Mean, or 0 for an empty window.
    pub fn mean(&self) -> f32 {
        if self.n == 0 {
            0.0
        } else {
            self.sum as f32 / self.n as f32
        }
    }

    /// Fold `other` into `self` (for run-long totals built from windows).
    pub fn merge(&mut self, other: &Window) {
        if other.n == 0 {
            return;
        }
        if self.n == 0 {
            *self = *other;
            return;
        }
        self.n += other.n;
        self.sum += other.sum;
        self.min = self.min.min(other.min);
        self.max = self.max.max(other.max);
    }
}

/// Periods between successive events and their jitter.
///
/// Jitter is reported two ways, because they answer different questions:
/// - `worst_step`: the largest change from one period to the next. A steady
///   clock offset (the ICM-42688's clock is ~2 % off the MCU's) doesn't count.
///   This is the ICD-001 "period jitter" number.
/// - `period.max - period.min`: the full spread over the window.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Periods {
    last_edge: Option<u32>,
    last_period: Option<u32>,
    pub period: Window,
    pub worst_step: u32,
}

impl Periods {
    /// Record an event at counter value `at`.
    pub fn event(&mut self, at: u32) {
        if let Some(prev) = self.last_edge {
            let p = at.wrapping_sub(prev);
            self.period.add(p);
            if let Some(lp) = self.last_period {
                self.worst_step = self.worst_step.max(p.abs_diff(lp));
            }
            self.last_period = Some(p);
        }
        self.last_edge = Some(at);
    }

    /// The newest period, if there have been two events since the last restart.
    pub fn last_period(&self) -> Option<u32> {
        self.last_period
    }

    /// Forget the last event, e.g. after a timeout, so the gap isn't counted
    /// as a period.
    pub fn restart(&mut self) {
        self.last_edge = None;
        self.last_period = None;
    }

    /// Start a new window but keep the last event, so the next period is
    /// still measured.
    pub fn new_window(&mut self) {
        self.period = Window::default();
        self.worst_step = 0;
    }
}

/// Busy-time accounting for CPU load: call [`Busy::start`] when a context
/// becomes busy and [`Busy::stop`] when it goes idle. Nested starts (an
/// interrupt-mode executor preempting the busy thread executor) count once,
/// so `cycles` is the time *anything* was busy.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Busy {
    depth: u32,
    since: u32,
    pub cycles: u32,
}

impl Busy {
    pub const fn new() -> Self {
        Self {
            depth: 0,
            since: 0,
            cycles: 0,
        }
    }

    pub fn start(&mut self, now: u32) {
        if self.depth == 0 {
            self.since = now;
        }
        self.depth += 1;
    }

    pub fn stop(&mut self, now: u32) {
        match self.depth {
            0 => {} // unpaired stop: ignore rather than underflow
            1 => {
                self.depth = 0;
                self.cycles = self.cycles.wrapping_add(now.wrapping_sub(self.since));
            }
            _ => self.depth -= 1,
        }
    }

    /// Busy cycles since the last call, counting a still-open busy period up
    /// to `now` (and restarting it from `now`).
    pub fn take(&mut self, now: u32) -> u32 {
        if self.depth > 0 {
            self.cycles = self.cycles.wrapping_add(now.wrapping_sub(self.since));
            self.since = now;
        }
        core::mem::take(&mut self.cycles)
    }
}

/// Cycles to µs at `hz`.
pub fn cycles_to_us(cycles: u32, hz: u32) -> f32 {
    cycles as f32 * (1e6 / hz as f32)
}

/// `part` as a percentage of `whole`.
pub fn percent(part: u32, whole: u32) -> f32 {
    if whole == 0 {
        0.0
    } else {
        100.0 * part as f32 / whole as f32
    }
}
