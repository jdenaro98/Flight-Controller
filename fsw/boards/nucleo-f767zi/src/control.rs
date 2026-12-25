//! The control loop (FW-2 WP1): one `fc_core::ControlLoop` step per
//! `ImuSample`, on the IMU executor, plus the hardware watchdog.
//!
//! The IMU task publishes each sample on the bus; this task, on the same
//! interrupt executor (`prio::IMU_EXECUTOR`), wakes on it, runs the flight
//! core (FW-3: estimator, mode logic, position, attitude, rate, allocation,
//! each at its rate, see `fc_core::control_loop`) and publishes an
//! `ActuatorCommand`. The motor output driver (`motors.rs`, FW-2 WP2)
//! subscribes to it and sends it to the ESCs right after this step.
//!
//! Inputs (FW-3 WP8): before each step the newest `MagSample`, `BaroSample`,
//! `GpsFix`, `RcInput` and `BatteryStatus` on the bus go into
//! `ControlLoop::inputs`; the estimator spots a new sample by its `t_us`.
//! Nothing publishes `BatteryStatus` yet (no battery ADC), so it stays
//! invalid and the battery failsafes can't fire (FW-3 open question 7).
//!
//! Bench gate in front of the core (FW-2 WP4, FW-3 open question 4): each
//! step hands the gate the core's command, the newest `RcInput`, any uplink
//! commands that arrived (`uplink::COMMANDS`) and whether the previous step
//! overran, and publishes what the gate returns. The motors get the core's
//! command only while both the gate (props-off ack, its own arm edge) and
//! mode logic (its arming checks) are armed; a motor test from `fc-link`
//! still takes over while it runs. The gate's `BenchStatus` goes on the bus
//! at [`BENCH_STATUS_PERIOD`] and at once on every event.
//!
//! Telemetry (FW-3 WP8): after the command is out, the core's outputs go on
//! the bus at the rates in `fc_core::telemetry` (`VehicleState` ~100 Hz, mode
//! on change and at 10 Hz, controller statuses ~50 Hz), so it stays out of
//! the INT1 → DShot latency; the link task streams them.
//!
//! Health, from the DWT cycle counter, goes out as a 1 Hz `LoopStatus` on the
//! bus (the link streams it, `loop_log` in `main.rs` prints it), so this task
//! never spends time in defmt:
//! - step time, loop wake → command published, against [`STEP_BUDGET_US`];
//! - IMU INT1 edge → command published (ICD-004 latency, ahead of WP2);
//! - samples the loop never saw (it was busy when the next one came);
//! - IMU timeouts: no sample for [`IMU_TIMEOUT`]. The loop then commands the
//!   motors off by itself, so a dead IMU can't leave the last command running.
//!   Timeouts before the first sample aren't counted: the ICM-42688's init
//!   takes ~47 ms (reset and start-up waits), which would otherwise show as
//!   ~9 timeouts on every boot.
//!
//! Watchdog: the IWDG resets the board if it isn't fed for
//! [`WATCHDOG_TIMEOUT_US`]. Only this task feeds it, and only while the
//! thread-mode executor is also alive (a heartbeat task bumps
//! [`THREAD_HEARTBEAT`]; if it stops for [`THREAD_STALL`], feeding stops). A
//! hang anywhere at or above the IMU executor's priority, or a stuck thread
//! executor, therefore ends in a reset, and a reset leaves the motor pins
//! idle (no DShot frames, so the ESCs stop). The IWDG keeps running while a
//! debugger halts the core: hitting a breakpoint resets the board.
//!
//! Parameters (M7, `params.rs`): the task starts with the set the boot loaded.
//! A set applied over the link arrives through `params::take_pending` and
//! replaces the core, the gate's channels and the motor driver's map between
//! two steps, while disarmed. The gate doesn't arm while `params::HOLD` is set.
//!
//! HIL builds (M6, `hil` feature, ICD-007 "HIL"): the samples come from the
//! PC (`uplink.rs` → bus), and the core and the gate run on their sim time:
//! "now" for a step is its `ImuSample.t_us`, uplink commands are stamped with
//! it, and only slow-sensor messages no newer than it are taken (the bus
//! still holds the last session's until the sim sends new ones). A session
//! start (`hil::Control`) rebuilds the core, the gate and the telemetry
//! decimation from scratch. The 5 ms IMU timeout only keeps the loop (and so
//! the watchdog feed) going; the motors-off timeout is `hil::HIL_TIMEOUT`
//! of board time. There is no INT1 edge, so the edge latency isn't measured;
//! `hil::command_out` measures frame in → command out instead.

use crate::timing;
use crate::BUS;
use core::sync::atomic::{AtomicU32, Ordering};
use defmt::unwrap;
use embassy_stm32::peripherals::IWDG;
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_time::{with_timeout, Duration, Instant, Ticker};
use fc_core::allocation::MixerError;
use fc_core::bench::{BenchArming, BenchConfig};
use fc_core::control_loop::{ControlLoop, CoreOutputs};
use fc_core::telemetry::{Due, Telemetry};
use fc_params::VehicleParams;
use fc_platform::loop_monitor::LoopMonitor;

/// A step longer than this counts as an overrun. Leaves room in the ~1 ms
/// period for the IMU read, DShot (WP2) and everything at lower priority, and
/// keeps INT1 edge → motors well under ICD-001's 250 µs.
pub const STEP_BUDGET_US: u32 = 200;

/// No `ImuSample` for this long: command the motors off. The IMU task itself
/// publishes an invalid sample after 3 ms of silent INT1, so this only fires
/// if the IMU task stops publishing altogether.
pub const IMU_TIMEOUT: Duration = Duration::from_millis(5);

/// IWDG timeout. Long enough for a slow boot step or a burst of defmt, short
/// enough that a hung loop can't keep motors running for long.
pub const WATCHDOG_TIMEOUT_US: u32 = 20_000;

/// Thread-mode heartbeat older than this stops the watchdog feed.
pub const THREAD_STALL: Duration = Duration::from_millis(200);
/// How often [`heartbeat`] bumps the counter.
const HEARTBEAT_PERIOD: Duration = Duration::from_millis(20);

/// How often the bench gate's `BenchStatus` is published without an event.
const BENCH_STATUS_PERIOD: Duration = Duration::from_millis(100);

/// Bumped by the thread-mode [`heartbeat`] task, read by the control task.
static THREAD_HEARTBEAT: AtomicU32 = AtomicU32::new(0);

/// An edge-to-done latency above this can't belong to the sample just
/// processed (it would be from an older edge); it isn't recorded.
const MAX_LATENCY_CYCLES: u32 = timing::CPU_HZ / 1000;

/// The flight core and the bench gate for a parameter set. The gate reads the
/// arm switch and throttle on the core's channels.
fn build(p: &VehicleParams) -> Result<(ControlLoop, BenchConfig), MixerError> {
    let core = ControlLoop::with_params(p.core)?;
    let gate = BenchConfig::new(&p.core.ml.rc_map, p.core.alloc.num_motors);
    Ok((core, gate))
}

#[embassy_executor::task]
pub async fn control_task(
    mut wdg: IndependentWatchdog<'static, IWDG>,
    params: VehicleParams,
) {
    let mut imu = unwrap!(BUS.imu.subscribe());
    // Checked at boot (`params::load`), so there is a mixer.
    let (mut core, gate) = unwrap!(build(&params).ok());
    crate::motors::configure(&params);
    // What a HIL session starts with: the set applied last (M7).
    #[cfg(feature = "hil")]
    let mut params = params;
    let mut mon = LoopMonitor::new(timing::CPU_HZ, STEP_BUDGET_US);
    let mut thread = ThreadWatch::new(Instant::now());
    let mut bench = BenchArming::new(gate);
    let mut overran = false;
    let mut telemetry = Telemetry::new();

    BUS.actuator.publish(fc_msgs::ActuatorCommand::disarmed(
        Instant::now().as_micros(),
        core.params().alloc.num_motors,
    ));
    mon.status(Instant::now().as_micros()); // starts the first window
    let mut next_status = Instant::now() + Duration::from_secs(1);
    let mut next_bench = Instant::now();
    wdg.unleash();
    #[cfg(not(feature = "hil"))]
    let mut imu_seen = false;
    #[cfg(feature = "hil")]
    let mut hil = HilState::new();

    loop {
        let next = with_timeout(IMU_TIMEOUT, imu.next()).await;
        #[cfg(feature = "hil")]
        hil.apply_control(&params, &mut core, &mut bench, &mut telemetry, &mut overran);
        bench.hold(crate::params::HOLD.load(Ordering::SeqCst));
        match next {
            Ok(update) => {
                #[cfg(not(feature = "hil"))]
                {
                    imu_seen = true;
                }
                let wake = timing::now();
                #[cfg(not(feature = "hil"))]
                let (_, edge) = timing::imu_edge();
                #[cfg(not(feature = "hil"))]
                let now_us = Instant::now().as_micros();
                #[cfg(feature = "hil")]
                let now_us = hil.step(update.msg.t_us);
                while let Ok((cmd, _t_us)) = crate::uplink::COMMANDS.try_receive() {
                    #[cfg(not(feature = "hil"))]
                    bench.link(cmd, _t_us);
                    #[cfg(feature = "hil")]
                    bench.link(cmd, now_us);
                }
                let rc = BUS.rc.latest();
                #[cfg(feature = "hil")]
                let rc = rc.filter(|r| r.t_us <= now_us + HIL_STAMP_AHEAD_US);
                take_inputs(&mut core, rc, now_us);
                let mut last = wake;
                let (core_cmd, info) = core.step(&update.msg, |stage| {
                    let t = timing::now();
                    mon.stage(stage as usize, t.wrapping_sub(last));
                    last = t;
                });
                let mut cmd = bench.step_with_core(now_us, rc.as_ref(), overran, &core_cmd);
                cmd.t_us = update.msg.t_us;
                crate::motors::set_test_motor(bench.test_motor());
                BUS.actuator.publish(cmd);
                let done = timing::now();
                crate::motors::command_published(done);
                #[cfg(not(feature = "hil"))]
                let latency = Some(done.wrapping_sub(edge)).filter(|&l| l < MAX_LATENCY_CYCLES);
                #[cfg(feature = "hil")]
                let latency = {
                    crate::hil::command_out(done);
                    None
                };
                overran = mon.step(
                    done.wrapping_sub(wake),
                    latency,
                    update.missed,
                    info.dt.measured,
                );
                let due = telemetry.due(info.step, update.msg.t_us, core.outputs());
                publish_telemetry(due, core.outputs());
            }
            #[cfg(feature = "hil")]
            Err(_) => {
                if let Some(sim_us) = hil.timed_out(Instant::now()) {
                    let _ = core.imu_timeout(sim_us);
                    crate::motors::set_test_motor(None);
                    BUS.actuator.publish(bench.imu_timeout(sim_us));
                    crate::motors::command_published(timing::now());
                    crate::hil::timeout();
                    mon.imu_timeout();
                }
            }
            #[cfg(not(feature = "hil"))]
            Err(_) => {
                let now_us = Instant::now().as_micros();
                let _ = core.imu_timeout(now_us);
                crate::motors::set_test_motor(None);
                BUS.actuator.publish(bench.imu_timeout(now_us));
                crate::motors::command_published(timing::now());
                if imu_seen {
                    mon.imu_timeout();
                }
            }
        }

        // Parameters (M7): a new set replaces the core between two steps, so
        // it starts over like at boot. Never while armed (ICD-005 "Rules").
        let armed = bench.armed() || core.outputs().mode.armed;
        crate::params::ARMED.store(armed, Ordering::SeqCst);
        if let Some(new) = crate::params::take_pending() {
            let ok = !armed
                && build(&new).is_ok_and(|(mut fresh, gate)| {
                    fresh.inputs = core.inputs;
                    core = fresh;
                    bench.reconfigure(gate);
                    telemetry = Telemetry::new();
                    crate::motors::configure(&new);
                    true
                });
            #[cfg(feature = "hil")]
            if ok {
                params = new;
            }
            crate::params::answer(ok);
        }

        let now = Instant::now();
        if thread.alive(now) {
            wdg.pet();
        }
        if bench.take_event().is_some() || now >= next_bench {
            next_bench = now + BENCH_STATUS_PERIOD;
            BUS.bench.publish(bench.status(now.as_micros()));
        }
        if now >= next_status {
            next_status += Duration::from_secs(1);
            BUS.loop_status.publish(mon.status(now.as_micros()));
        }
    }
}

/// How far a sim message may be stamped ahead of the step's `ImuSample` and
/// still belong to it. The sim's IMU can stamp the middle of its averaging
/// window (up to half a step back) while RC and the slow sensors stamp now.
const HIL_STAMP_AHEAD_US: u64 = 1_000;

/// The newest slow-sensor, RC and battery messages into the core's inputs.
/// Before a topic's first message the input keeps its default (invalid).
/// HIL builds take only messages no newer than this step (sim time): after a
/// session start the bus still holds the previous session's last messages,
/// stamped later than the new session's first steps.
fn take_inputs(core: &mut ControlLoop, rc: Option<fc_msgs::RcInput>, now_us: u64) {
    let fresh = |t_us: u64| !cfg!(feature = "hil") || t_us <= now_us + HIL_STAMP_AHEAD_US;
    let i = &mut core.inputs;
    if let Some(m) = BUS.mag.latest().filter(|m| fresh(m.t_us)) {
        i.mag = m;
    }
    if let Some(b) = BUS.baro.latest().filter(|b| fresh(b.t_us)) {
        i.baro = b;
    }
    if let Some(g) = BUS.gps.latest().filter(|g| fresh(g.t_us)) {
        i.gps = g;
    }
    if let Some(r) = rc {
        i.rc = r;
    }
    if let Some(b) = BUS.battery.latest().filter(|b| fresh(b.t_us)) {
        i.battery = b;
    }
}

/// HIL session bookkeeping in the control task (`hil` builds).
#[cfg(feature = "hil")]
struct HilState {
    /// Sim time of the newest sample.
    sim_us: u64,
    /// Board time of the newest sample (or of the session start).
    last_sample: Instant,
    /// A timeout already fired for this silence.
    timed_out: bool,
}

#[cfg(feature = "hil")]
impl HilState {
    fn new() -> Self {
        Self {
            sim_us: 0,
            last_sample: Instant::now(),
            timed_out: false,
        }
    }

    /// Apply session starts and stops from the uplink. Both rebuild the core,
    /// the gate and the telemetry decimation (boot state); a stop also
    /// commands the motors off.
    fn apply_control(
        &mut self,
        params: &VehicleParams,
        core: &mut ControlLoop,
        bench: &mut BenchArming,
        telemetry: &mut Telemetry,
        overran: &mut bool,
    ) {
        while let Ok(c) = crate::hil::CONTROL.try_receive() {
            // Both leave the core and the gate in their boot state, so nothing
            // stays armed after a run that ended in the air. The set was
            // built once already, when it was applied.
            let (fresh, gate) = unwrap!(build(params).ok());
            *core = fresh;
            *bench = BenchArming::new(gate);
            *telemetry = Telemetry::new();
            *overran = false;
            match c {
                crate::hil::Control::Start => *self = Self::new(),
                crate::hil::Control::Stop => {
                    crate::motors::set_test_motor(None);
                    BUS.actuator.publish(fc_msgs::ActuatorCommand::disarmed(
                        self.sim_us,
                        core.params().alloc.num_motors,
                    ));
                    crate::motors::command_published(timing::now());
                }
            }
        }
    }

    /// A sample arrived: returns "now" for this step (its sim time).
    fn step(&mut self, sim_us: u64) -> u64 {
        self.sim_us = sim_us;
        self.last_sample = Instant::now();
        self.timed_out = false;
        sim_us
    }

    /// No sample for `hil::HIL_TIMEOUT` during a session: the sim time to
    /// stamp the motors-off command with, once per silence.
    fn timed_out(&mut self, now: Instant) -> Option<u64> {
        let late = now - self.last_sample >= crate::hil::HIL_TIMEOUT;
        if crate::hil::running() && late && !self.timed_out {
            self.timed_out = true;
            Some(self.sim_us)
        } else {
            None
        }
    }
}

/// Publish the core outputs that are due (see `fc_core::telemetry`).
fn publish_telemetry(due: Due, o: &CoreOutputs) {
    if due.state {
        BUS.state.publish(o.state);
    }
    if due.mode {
        BUS.mode.publish(o.mode);
        BUS.ml_status.publish(o.ml_status);
    }
    if due.statuses {
        BUS.rate_status.publish(o.rate_status);
        BUS.att_status.publish(o.att_status);
        BUS.pos_status.publish(o.pos_status);
        BUS.alloc_status.publish(o.alloc_status);
    }
    if due.home {
        BUS.home.publish(o.home);
    }
}

/// Tracks the thread-mode heartbeat from the control task.
struct ThreadWatch {
    last_count: u32,
    last_change: Instant,
}

impl ThreadWatch {
    fn new(now: Instant) -> Self {
        Self {
            last_count: THREAD_HEARTBEAT.load(Ordering::Relaxed),
            last_change: now,
        }
    }

    fn alive(&mut self, now: Instant) -> bool {
        let c = THREAD_HEARTBEAT.load(Ordering::Relaxed);
        if c != self.last_count {
            self.last_count = c;
            self.last_change = now;
        }
        now - self.last_change < THREAD_STALL
    }
}

/// Thread-mode heartbeat for the watchdog. Runs at the lowest priority on
/// purpose: if anything starves thread mode for [`THREAD_STALL`], the board
/// resets.
#[embassy_executor::task]
pub async fn heartbeat() {
    let mut tick = Ticker::every(HEARTBEAT_PERIOD);
    loop {
        THREAD_HEARTBEAT.fetch_add(1, Ordering::Relaxed);
        tick.next().await;
    }
}

/// Log why the chip last reset (and clear the flags), so a watchdog reset is
/// never silent. Call once at boot.
pub fn log_reset_cause() {
    use embassy_stm32::pac::RCC;
    // The F7 keeps the reset flags in RCC_CSR (RCC_RSR on the H7).
    let rsr = RCC.csr().read();
    if rsr.wdgrstf() {  // IWDGRSTF; the metapac names it `wdgrstf`
        defmt::error!("reset: the IWDG watchdog fired (control loop or thread mode hung)");
    } else if rsr.sftrstf() {
        defmt::info!("reset: software (probe or SYSRESETREQ)");
    } else if rsr.padrstf() && !rsr.porrstf() {  // PINRSTF (`padrstf` here)
        defmt::info!("reset: NRST pin");
    } else if rsr.porrstf() {
        defmt::info!("reset: power-on");
    }
    RCC.csr().modify(|w| w.set_rmvf(true));
}
