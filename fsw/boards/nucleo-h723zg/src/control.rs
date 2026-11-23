//! The control loop (FW-2 WP1): one `fc_core::ControlLoop` step per
//! `ImuSample`, on the IMU executor, plus the hardware watchdog.
//!
//! The IMU task publishes each sample on the bus; this task, on the same
//! interrupt executor (`prio::IMU_EXECUTOR`), wakes on it, runs the flight
//! core's stages (each at its ICD-000 rate, see `fc_core::control_loop`) and
//! publishes an `ActuatorCommand`. In FW-2 every stage is a stub; the
//! command comes from the bench arming gate (`fc_core::bench`, WP4), and the
//! motor output driver (`motors.rs`, WP2) subscribes to it and sends it to
//! the ESCs right after this step.
//!
//! Bench arming (WP4): each step reads the newest `RcInput` from the bus,
//! hands the gate any uplink commands that arrived (`uplink::COMMANDS`) and
//! whether the previous step overran, and publishes what the gate returns: a
//! disarmed command, RC throttle passthrough, or a single-motor test. The
//! gate's `BenchStatus` goes on the bus at [`BENCH_STATUS_PERIOD`] and at once
//! on every event (arm, disarm, refusal, test start or end).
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

use crate::timing;
use crate::BUS;
use core::sync::atomic::{AtomicU32, Ordering};
use defmt::unwrap;
use embassy_stm32::peripherals::IWDG1;
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_time::{with_timeout, Duration, Instant, Ticker};
use fc_core::bench::{BenchArming, BenchConfig};
use fc_core::control_loop::{ControlLoop, CoreParams};
use fc_platform::loop_monitor::LoopMonitor;

/// ICD-005 `frame.num_motors`. Moves to fc-params in M7.
pub const NUM_MOTORS: u8 = 4;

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

/// The model defaults (7" quad-X placeholders) with this board's radio
/// layout from `radio.toml`.
fn core_params() -> CoreParams {
    let mut p = CoreParams::default();
    assert_eq!(NUM_MOTORS, p.alloc.num_motors, "no frame preset for this motor count");
    p.ml.rc_map = crate::board::RC_MAP;
    p.ml.mode_slots = crate::board::MODE_SLOTS;
    p.ml.nav_slots = crate::board::NAV_SLOTS;
    p
}

#[embassy_executor::task]
pub async fn control_task(mut wdg: IndependentWatchdog<'static, IWDG1>) {
    let mut imu = unwrap!(BUS.imu.subscribe());
    let mut core = unwrap!(ControlLoop::with_params(core_params()).ok());
    let mut mon = LoopMonitor::new(timing::CPU_HZ, STEP_BUDGET_US);
    let mut thread = ThreadWatch::new(Instant::now());
    let mut bench = BenchArming::new(BenchConfig::new(&crate::board::RC_MAP, NUM_MOTORS));
    let mut overran = false;

    BUS.actuator.publish(fc_msgs::ActuatorCommand::disarmed(
        Instant::now().as_micros(),
        NUM_MOTORS,
    ));
    mon.status(Instant::now().as_micros()); // starts the first window
    let mut next_status = Instant::now() + Duration::from_secs(1);
    let mut next_bench = Instant::now();
    wdg.unleash();
    let mut imu_seen = false;

    loop {
        match with_timeout(IMU_TIMEOUT, imu.next()).await {
            Ok(update) => {
                imu_seen = true;
                let wake = timing::now();
                let (_, edge) = timing::imu_edge();
                let now_us = Instant::now().as_micros();
                while let Ok((cmd, t_us)) = crate::uplink::COMMANDS.try_receive() {
                    bench.link(cmd, t_us);
                }
                let mut last = wake;
                let (_, info) = core.step(&update.msg, |stage| {
                    let t = timing::now();
                    mon.stage(stage as usize, t.wrapping_sub(last));
                    last = t;
                });
                // FW-2: the stub flight core always says disarmed; the bench
                // gate decides what the motors get.
                let rc = BUS.rc.latest();
                let mut cmd = bench.step(now_us, rc.as_ref(), overran);
                cmd.t_us = update.msg.t_us;
                crate::motors::set_test_motor(bench.test_motor());
                BUS.actuator.publish(cmd);
                let done = timing::now();
                crate::motors::command_published(done);
                let latency = Some(done.wrapping_sub(edge)).filter(|&l| l < MAX_LATENCY_CYCLES);
                overran = mon.step(
                    done.wrapping_sub(wake),
                    latency,
                    update.missed,
                    info.dt.measured,
                );
            }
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
    let rsr = RCC.rsr().read();
    if rsr.iwdg1rstf() {
        defmt::error!("reset: the IWDG watchdog fired (control loop or thread mode hung)");
    } else if rsr.sftrstf() {
        defmt::info!("reset: software (probe or SYSRESETREQ)");
    } else if rsr.pinrstf() && !rsr.porrstf() {
        defmt::info!("reset: NRST pin");
    } else if rsr.porrstf() {
        defmt::info!("reset: power-on");
    }
    RCC.rsr().modify(|w| w.set_rmvf(true));
}
