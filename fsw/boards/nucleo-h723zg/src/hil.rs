//! Hardware in the loop (M6 WP2, ICD-007 "HIL"). Only in builds with the
//! `hil` feature.
//!
//! The Simulink plant on the PC replaces the sensors and the motors. Its
//! ICD-001 frames come in on the uplink (`uplink.rs`), which publishes them on
//! the topic bus exactly where the drivers would; each `ImuSample` wakes the
//! control task (`control.rs`) like INT1 does on the bench, and the
//! `ActuatorCommand` it publishes goes back on the link as the lockstep
//! reply. The sensor and RC drivers aren't started, and the motor driver
//! sends DShot 0 whatever the core commands (`motors.rs`).
//!
//! A session runs from a `HilControl` start to a stop. Start puts the flight
//! core and the bench gate back in their boot state ([`Control::Start`] to the
//! control task) and zeroes the counters here; sensor frames outside a
//! session are dropped.
//!
//! Time: the frames carry sim time, and the control task runs the core and
//! the gate on it. Board time is only used for the [`HIL_TIMEOUT`], the IWDG
//! and the timing numbers in [`HilStatus`].

use crate::timing;
use crate::BUS;
use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use embassy_futures::select::select;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker};
use fc_msgs::{HilStatus, TimeUs};
use fc_platform::timing::cycles_to_us;

/// No `ImuSample` for this long (board time) during a session: the control
/// task commands the motors off and counts a timeout. Replaces the bench
/// build's 5 ms IMU timeout, which a PC pausing for a moment would trip
/// (FW-4 question 3).
pub const HIL_TIMEOUT: Duration = Duration::from_millis(500);

/// Session start/stop, uplink → control task.
#[derive(Clone, Copy, Debug, PartialEq, Eq, defmt::Format)]
pub enum Control {
    Start,
    Stop,
}

/// Uplink → control task. The control task drains it before each step, so a
/// start is applied before the `PropsOffAck` and the first sample behind it.
pub static CONTROL: Channel<CriticalSectionRawMutex, Control, 4> = Channel::new();

/// Between a start and a stop. The uplink drops sensor frames otherwise.
static RUNNING: AtomicBool = AtomicBool::new(false);

/// DWT cycle count when the newest `ImuSample` frame was decoded, for the
/// in → command time.
static IMU_IN_AT: AtomicU32 = AtomicU32::new(0);

/// Ask [`hil_status`] for a `HilStatus` now (after a start or stop).
static REPORT_NOW: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// An in → command time above this can't be this step's (it would pair a
/// command with an older frame); it isn't recorded.
const MAX_IN_TO_CMD_CYCLES: u32 = timing::CPU_HZ / 100;

#[derive(Default)]
struct Session {
    sim_t_us: TimeUs,
    imu_frames: u32,
    other_frames: u32,
    bad_frames: u32,
    dropped: u32,
    timeouts: u32,
    /// This second's in → command times, cycles.
    in_to_cmd_sum: u64,
    in_to_cmd_n: u32,
    in_to_cmd_max: u32,
}

static SESSION: Mutex<CriticalSectionRawMutex, RefCell<Session>> =
    Mutex::new(RefCell::new(Session {
        sim_t_us: 0,
        imu_frames: 0,
        other_frames: 0,
        bad_frames: 0,
        dropped: 0,
        timeouts: 0,
        in_to_cmd_sum: 0,
        in_to_cmd_n: 0,
        in_to_cmd_max: 0,
    }));

fn with<R>(f: impl FnOnce(&mut Session) -> R) -> R {
    SESSION.lock(|s| f(&mut s.borrow_mut()))
}

pub fn running() -> bool {
    RUNNING.load(Ordering::Acquire)
}

/// Uplink: a valid `HilControl`.
pub fn control(c: Control) {
    match c {
        Control::Start => {
            with(|s| *s = Session::default());
            RUNNING.store(true, Ordering::Release);
        }
        Control::Stop => RUNNING.store(false, Ordering::Release),
    }
    if CONTROL.try_send(c).is_err() {
        with(|s| s.dropped = s.dropped.wrapping_add(1));
    }
    REPORT_NOW.signal(());
}

/// Uplink: an `ImuSample` frame decoded, about to be published.
pub fn imu_in(sim_t_us: TimeUs) {
    IMU_IN_AT.store(timing::now(), Ordering::Release);
    with(|s| {
        s.imu_frames = s.imu_frames.wrapping_add(1);
        s.sim_t_us = sim_t_us;
    });
}

/// Uplink: another sensor, RC or battery frame published.
pub fn other_in() {
    with(|s| s.other_frames = s.other_frames.wrapping_add(1));
}

/// Uplink: a frame that failed to decode.
pub fn bad_frame() {
    with(|s| s.bad_frames = s.bad_frames.wrapping_add(1));
}

/// Uplink: a frame that couldn't be passed on, or a sensor frame with no
/// session running.
pub fn dropped() {
    with(|s| s.dropped = s.dropped.wrapping_add(1));
}

/// Control task: a HIL timeout.
pub fn timeout() {
    with(|s| s.timeouts = s.timeouts.wrapping_add(1));
}

/// Control task: the command for the newest `ImuSample` was published at
/// `done` (DWT cycles).
pub fn command_out(done: u32) {
    let c = done.wrapping_sub(IMU_IN_AT.load(Ordering::Acquire));
    if c < MAX_IN_TO_CMD_CYCLES {
        with(|s| {
            s.in_to_cmd_sum += u64::from(c);
            s.in_to_cmd_n += 1;
            s.in_to_cmd_max = s.in_to_cmd_max.max(c);
        });
    }
}

/// Publishes `HilStatus` once a second and right after each start or stop.
/// Thread mode.
#[embassy_executor::task]
pub async fn hil_status() {
    let mut tick = Ticker::every(Duration::from_secs(1));
    loop {
        select(tick.next(), REPORT_NOW.wait()).await;
        let msg = with(|s| {
            let mean = if s.in_to_cmd_n > 0 {
                cycles_to_us((s.in_to_cmd_sum / u64::from(s.in_to_cmd_n)) as u32, timing::CPU_HZ)
            } else {
                0.0
            };
            let m = HilStatus {
                t_us: Instant::now().as_micros(),
                running: running(),
                sim_t_us: s.sim_t_us,
                imu_frames: s.imu_frames,
                other_frames: s.other_frames,
                bad_frames: s.bad_frames,
                dropped: s.dropped,
                timeouts: s.timeouts,
                in_to_cmd_mean_us: mean,
                in_to_cmd_max_us: cycles_to_us(s.in_to_cmd_max, timing::CPU_HZ),
            };
            s.in_to_cmd_sum = 0;
            s.in_to_cmd_n = 0;
            s.in_to_cmd_max = 0;
            m
        });
        BUS.hil.publish(msg);
        log(&msg);
    }
}

fn log(m: &HilStatus) {
    defmt::info!(
        "hil: {} sim {} ms, {} imu + {} other frames, {} bad, {} dropped, {} timeouts, in->cmd {}/{} us (mean/max)",
        if m.running { "running" } else { "stopped" },
        m.sim_t_us / 1000,
        m.imu_frames,
        m.other_frames,
        m.bad_frames,
        m.dropped,
        m.timeouts,
        m.in_to_cmd_mean_us,
        m.in_to_cmd_max_us
    );
}
