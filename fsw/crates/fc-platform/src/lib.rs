//! The topic bus: how drivers hand messages to the flight software, the link
//! and the logger without knowing about each other (FW-1 WP2).
//!
//! One [`Topic`] per message type holds the **latest** value. A producer
//! publishes; any number of consumers subscribe and are woken on each new
//! value. A slow consumer never blocks the producer or the other consumers; it
//! just skips to the newest value, and [`Update::missed`] says how many it
//! skipped. Adding a feature later (OSD, MAVLink, ESC telemetry) means adding a
//! subscriber or a producer; nothing that exists changes.
//!
//! This crate uses embassy (`embassy-sync`) but no chip, so it builds and is
//! tested on the host. `fc-core` stays free of embassy: a task subscribes here
//! and passes plain messages into `fc-core` functions.
//!
//! The lock is a critical section, so a topic may be published from one
//! executor and read from another (the IMU path runs on an interrupt executor,
//! the link on thread mode). Each publish or read holds it only for a copy of
//! one message.
//!
//! ```ignore
//! static BUS: Bus = Bus::new();
//!
//! // producer, IMU executor
//! BUS.imu.publish(sample);
//!
//! // consumer, any executor
//! let mut imu = BUS.imu.subscribe().unwrap();
//! loop {
//!     let Update { msg, missed } = imu.next().await;
//! }
//! ```
#![no_std]

pub mod decimate;
pub mod loop_monitor;
pub mod timing;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::{Receiver, Watch};
use fc_msgs::{
    ActuatorCommand, AllocationStatus, AttCtrlStatus, BaroSample, BatteryStatus, BenchStatus,
    FlightMode, GpsFix, HilStatus, HomePosition, ImuSample, LoopStatus, MagSample, ModeLogicStatus,
    PosCtrlStatus, RateCtrlStatus, RcInput, VehicleState,
};

/// The lock every topic uses. Safe across executors and interrupt priorities.
pub type BusMutex = CriticalSectionRawMutex;

/// What a topic stores: the message plus its publish sequence number.
#[derive(Clone)]
struct Stamped<T> {
    seq: u32,
    msg: T,
}

/// A latest-value topic with room for `N` awaiting subscribers.
///
/// `N` is fixed at compile time because each subscriber needs a waker slot.
/// [`Topic::latest`] reads without subscribing and doesn't count against `N`.
pub struct Topic<T: Clone, const N: usize> {
    watch: Watch<BusMutex, Stamped<T>, N>,
}

impl<T: Clone, const N: usize> Topic<T, N> {
    pub const fn new() -> Self {
        Self {
            watch: Watch::new(),
        }
    }

    /// Replace the topic's value and wake every subscriber. Never blocks.
    pub fn publish(&self, msg: T) {
        self.watch
            .sender()
            .send_modify(|slot: &mut Option<Stamped<T>>| {
                let seq = slot.as_ref().map_or(0, |s| s.seq.wrapping_add(1));
                *slot = Some(Stamped {
                    seq,
                    msg: msg.clone(),
                });
            });
    }

    /// The newest value, or `None` if nothing has been published yet.
    pub fn latest(&self) -> Option<T> {
        self.watch.try_get().map(|s| s.msg)
    }

    /// How many values have been published, modulo 2^32.
    pub fn published(&self) -> u32 {
        self.watch.try_get().map_or(0, |s| s.seq.wrapping_add(1))
    }

    /// A new subscriber, or `None` if all `N` slots are taken. Dropping a
    /// subscriber frees its slot. Its first [`Subscriber::next`] returns the
    /// current value at once, if there is one.
    pub fn subscribe(&self) -> Option<Subscriber<'_, T, N>> {
        self.watch
            .receiver()
            .map(|rx| Subscriber { rx, last_seq: None })
    }
}

impl<T: Clone, const N: usize> Default for Topic<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

/// A value from [`Subscriber::next`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Update<T> {
    pub msg: T,
    /// Values published since this subscriber's previous update that it never
    /// saw. 0 on the first update. A logger or link uses it to count drops.
    pub missed: u32,
}

/// One consumer's handle on a [`Topic`].
pub struct Subscriber<'a, T: Clone, const N: usize> {
    rx: Receiver<'a, BusMutex, Stamped<T>, N>,
    last_seq: Option<u32>,
}

impl<T: Clone, const N: usize> Subscriber<'_, T, N> {
    /// Wait for a value this subscriber hasn't seen yet.
    pub async fn next(&mut self) -> Update<T> {
        let s = self.rx.changed().await;
        self.update(s)
    }

    /// The unseen value if there is one, without waiting.
    pub fn try_next(&mut self) -> Option<Update<T>> {
        self.rx.try_changed().map(|s| self.update(s))
    }

    fn update(&mut self, s: Stamped<T>) -> Update<T> {
        let missed = self
            .last_seq
            .map_or(0, |last| s.seq.wrapping_sub(last).wrapping_sub(1));
        self.last_seq = Some(s.seq);
        Update { msg: s.msg, missed }
    }
}

/// Subscriber slots per topic. Expected consumers, so the numbers can be
/// checked when a new one is added:
/// - IMU: estimator / rate loop (FW-2), engineering link, logger, health.
/// - Mag, baro: estimator, link, logger.
/// - GPS: estimator, link, OSD, MAVLink.
/// - RC: mode logic, link, logger.
/// - Battery: mode logic, link, OSD, MAVLink.
/// - Actuator command: ESC output driver (FW-2 WP2), link, logger.
/// - Loop status: link, health.
/// - Bench status (FW-2 WP4): link, log.
pub mod slots {
    pub const IMU: usize = 4;
    pub const MAG: usize = 3;
    pub const BARO: usize = 3;
    pub const GPS: usize = 4;
    pub const RC: usize = 3;
    pub const BATTERY: usize = 4;
    pub const ACTUATOR: usize = 3;
    pub const LOOP_STATUS: usize = 2;
    pub const BENCH: usize = 2;
    /// HIL session state (M6): the link, plus one logger.
    pub const HIL: usize = 2;
    /// Flight-core telemetry (FW-3 WP8): the link, plus one logger.
    pub const CORE: usize = 2;
}

/// Every ICD-001 topic, the ICD-004 command, loop health and the bench gate. The board declares one `static BUS: Bus = Bus::new();`
/// and hands `&'static Bus` (or single topics) to its tasks.
pub struct Bus {
    pub imu: Topic<ImuSample, { slots::IMU }>,
    pub mag: Topic<MagSample, { slots::MAG }>,
    pub baro: Topic<BaroSample, { slots::BARO }>,
    pub gps: Topic<GpsFix, { slots::GPS }>,
    pub rc: Topic<RcInput, { slots::RC }>,
    pub battery: Topic<BatteryStatus, { slots::BATTERY }>,
    pub actuator: Topic<ActuatorCommand, { slots::ACTUATOR }>,
    pub loop_status: Topic<LoopStatus, { slots::LOOP_STATUS }>,
    /// Bench arming gate (FW-2 WP4).
    pub bench: Topic<BenchStatus, { slots::BENCH }>,
    /// HIL session state (M6), only published by `hil` builds.
    pub hil: Topic<HilStatus, { slots::HIL }>,
    // Flight-core outputs (FW-3 WP8), published by the control task at the
    // rates in `fc_core::telemetry`.
    pub state: Topic<VehicleState, { slots::CORE }>,
    pub home: Topic<HomePosition, { slots::CORE }>,
    pub mode: Topic<FlightMode, { slots::CORE }>,
    pub ml_status: Topic<ModeLogicStatus, { slots::CORE }>,
    pub rate_status: Topic<RateCtrlStatus, { slots::CORE }>,
    pub att_status: Topic<AttCtrlStatus, { slots::CORE }>,
    pub pos_status: Topic<PosCtrlStatus, { slots::CORE }>,
    pub alloc_status: Topic<AllocationStatus, { slots::CORE }>,
}

impl Bus {
    pub const fn new() -> Self {
        Self {
            imu: Topic::new(),
            mag: Topic::new(),
            baro: Topic::new(),
            gps: Topic::new(),
            rc: Topic::new(),
            battery: Topic::new(),
            actuator: Topic::new(),
            loop_status: Topic::new(),
            bench: Topic::new(),
            hil: Topic::new(),
            state: Topic::new(),
            home: Topic::new(),
            mode: Topic::new(),
            ml_status: Topic::new(),
            rate_status: Topic::new(),
            att_status: Topic::new(),
            pos_status: Topic::new(),
            alloc_status: Topic::new(),
        }
    }
}

impl Default for Bus {
    fn default() -> Self {
        Self::new()
    }
}
