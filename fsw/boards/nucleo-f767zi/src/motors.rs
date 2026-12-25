//! Motor output (FW-2 WP2): DShot600 on TIM1 CH1-CH4 (PE9, PE11, PE13, PE14).
//!
//! [`motor_task`] runs on the IMU executor next to the control loop. It wakes
//! on every `ActuatorCommand` the control task publishes, turns it into four
//! DShot frames (`fc_drivers::dshot::command_frames`: `armed`, ICD-005
//! `esc.motor_map` and `prop.idle` applied) and sends them. One `TIM1_UP` DMA
//! burst per bit writes all four compare registers through `TIM1_DMAR`, so
//! the four frames go out together in ~32 µs (19 bit periods: one idle row,
//! 16 data bits, 2 low pad rows; see `dshot::fill_burst`) from one buffer
//! in the non-cacheable `.dma_buffers` region.
//!
//! Safety in the driver itself (ICD-004), independent of the flight core:
//! - `armed == false` → every output sends DShot 0 (motor stop);
//! - no new command for [`STALE`] (one control period plus margin) → DShot 0
//!   until commands come back;
//! - a hang or a watchdog reset stops the frames altogether, which ESCs treat
//!   as signal loss;
//! - HIL builds (M6, `hil` feature): every frame is DShot 0, whatever the
//!   command says. The task still runs, so the DMA burst and its timing on
//!   the IMU executor are the same as in flight.
//!
//! Bench motor test (WP4): while the bench gate runs one, the control task
//! names the motor under test ([`set_test_motor`]) and every other output
//! gets DShot 0 (`dshot::stop_all_but`) instead of armed idle, so only that
//! motor turns.
//!
//! Timing, from the DWT cycle counter, goes to [`motor_log`] once a second
//! (thread mode, so this task never formats a defmt line):
//! - command published → DMA started (ICD-004: < 100 µs after allocation);
//! - IMU INT1 edge → DMA started (plan: ≤ 250 µs);
//! - frame time, DMA start → last burst written.
//!
//! The first DShot bit leaves at most three bit periods (5 µs) after the DMA
//! is started: the idle row goes first, then bit 0 is loaded into the preload
//! registers on the next update event and made active on the one after.

use crate::board::{Irqs, MotorPort};
use crate::memory;
use crate::timing;
use crate::BUS;
use core::cell::Cell;
use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};
use defmt::{info, unwrap, warn};
use embassy_stm32::timer::Channel;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::{with_timeout, Duration, Instant};
use fc_drivers::dshot::{self, Crc, BURST_LEN};
use fc_params::VehicleParams;
use fc_platform::timing::{cycles_to_us, Window};

/// Physical outputs on TIM1.
pub const OUTPUTS: usize = 4;
/// Bit rate. AM32 accepts DShot300 and DShot600.
pub const SPEED: dshot::Speed = dshot::Speed::DShot600;
/// Default for ICD-005 `esc.motor_map`: flight-core motor index → output
/// (0 = TIM1 CH1 = PE9). A stored value replaces it (M7). Fix the motor order here (WP4 checks), not
/// in the mixer.
///
/// Bench 2026-12-05 (F767 harness, `fc-link motor-test`, props off): output 0
/// (PE9 / D6) spins front left, output 1 (PE11 / D5) rear right, output 2
/// (PE13 / D3) front right, output 3 (PE14 / D38) rear left. So ICD-005
/// motor 1 (FR) is output 2, 2 (RL) output 3, 3 (FL) output 0, 4 (RR)
/// output 1. Spin directions matched ICD-005 with no reversal. (The H723
/// bench on 2026-11-11 had a different harness order: `[1, 2, 3, 0]`.)
pub const MOTOR_MAP: [u8; OUTPUTS] = [2, 3, 0, 1];
const _: () = assert!(
    dshot::motor_map_ok(&MOTOR_MAP),
    "esc.motor_map must be a permutation"
);

/// The parameters this driver uses (ICD-005, M7).
#[derive(Clone, Copy)]
struct Config {
    /// `esc.motor_map`, the entries that can be outputs here.
    map: [u8; OUTPUTS],
    /// `prop.idle`: armed output at `motor = 0`.
    idle: f32,
}

/// Until [`configure`] runs no output has a motor, so every frame is a stop.
static CONFIG: Mutex<CriticalSectionRawMutex, Cell<Config>> = Mutex::new(Cell::new(Config {
    map: [u8::MAX; OUTPUTS],
    idle: 0.0,
}));

/// Take `esc.*` and `prop.idle` from `p`. The control task calls it at boot
/// and when it applies new parameters, always disarmed.
pub fn configure(p: &VehicleParams) {
    let mut map = [u8::MAX; OUTPUTS];
    for (to, from) in map.iter_mut().zip(p.esc.motor_map) {
        *to = from;
    }
    CONFIG.lock(|c| {
        c.set(Config {
            map,
            idle: p.core.alloc.idle,
        })
    });
}

/// No new command for this long → motor stop. One control period (~1.02 ms
/// with the ICM clock) plus margin for one late step.
pub const STALE: Duration = Duration::from_micros(1_500);
/// A frame should take ~32 µs. Far longer means the DMA never finished.
const FRAME_TIMEOUT: Duration = Duration::from_micros(500);
/// A latency above this can't belong to the current command or edge.
const MAX_LATENCY_CYCLES: u32 = timing::CPU_HZ / 1000;

const BUF_LEN: usize = BURST_LEN * OUTPUTS;

/// `CYCCNT` when the control task last published an `ActuatorCommand`.
static PUBLISHED_AT: AtomicU32 = AtomicU32::new(0);

/// Motor under test in a bench motor test, as index + 1 (0 = none).
static TEST_MOTOR: AtomicU8 = AtomicU8::new(0);

/// Call before publishing each `ActuatorCommand`: `Some(i)` while the bench
/// gate runs a motor test on flight-core motor `i` (the others then get
/// DShot 0), `None` otherwise.
#[inline]
pub fn set_test_motor(index: Option<usize>) {
    let v = index.map_or(0, |i| u8::try_from(i + 1).unwrap_or(u8::MAX));
    TEST_MOTOR.store(v, Ordering::Release);
}

/// Call right after publishing an `ActuatorCommand`, so the command → ESC
/// latency is measured from there.
#[inline]
pub fn command_published(cycles: u32) {
    PUBLISHED_AT.store(cycles, Ordering::Release);
}

/// Drives the ESCs. Spawn on the IMU executor, after `control_task`.
#[embassy_executor::task]
pub async fn motor_task(port: MotorPort) {
    let MotorPort { mut pwm, mut dma } = port;
    let buf = memory::dma_buffer!([u16; BUF_LEN] = [0; BUF_LEN]);

    // Lines low (compare 0) and enabled before the first frame.
    for ch in [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4] {
        let mut c = pwm.channel(ch);
        c.set_duty_cycle_fully_off();
        c.enable();
    }
    let cfg = CONFIG.lock(Cell::get);
    let period = pwm.max_duty_cycle();
    let (zero, one) = dshot::bit_compare(period);
    info!(
        "motors: DShot{} on TIM1 CH1-4, {} counts/bit, high {}/{} counts for 0/1, map {}, idle {}",
        SPEED.bit_rate_hz() / 1000,
        period,
        zero,
        one,
        cfg.map,
        cfg.idle
    );

    let mut rx = unwrap!(BUS.actuator.subscribe());
    let stop = [dshot::frame(0, false, Crc::Normal); OUTPUTS];
    let mut stats = Stats::default();
    let mut next_report = Instant::now() + Duration::from_secs(1);

    loop {
        let (frames, from_command) = match with_timeout(STALE, rx.next()).await {
            Ok(update) => {
                stats.missed += update.missed;
                stats.armed += u32::from(update.msg.armed);
                let cfg = CONFIG.lock(Cell::get);
                let mut f = dshot::command_frames(&update.msg, &cfg.map, cfg.idle);
                if let Some(i) = TEST_MOTOR.load(Ordering::Acquire).checked_sub(1) {
                    dshot::stop_all_but(&mut f, &cfg.map, i as usize);
                }
                // HIL: the plant on the PC is what this command flies.
                if cfg!(feature = "hil") {
                    f = stop;
                }
                (f, true)
            }
            Err(_) => {
                stats.stale += 1;
                (stop, false)
            }
        };

        dshot::fill_burst(&frames, zero, one, buf);
        let start = timing::now();
        let sent = with_timeout(
            FRAME_TIMEOUT,
            pwm.waveform_up_multi_channel(
                dma.reborrow(),
                Irqs,
                Channel::Ch1,
                Channel::Ch4,
                &buf[..],
            ),
        )
        .await
        .is_ok();
        let end = timing::now();

        if sent {
            stats.frames += 1;
            stats.frame_time.add(end.wrapping_sub(start));
        } else {
            stats.dma_timeouts += 1;
        }
        if from_command {
            let published = PUBLISHED_AT.load(Ordering::Acquire);
            let (_, edge) = timing::imu_edge();
            let l = start.wrapping_sub(published);
            if l < MAX_LATENCY_CYCLES {
                stats.cmd_to_start.add(l);
            }
            let l = start.wrapping_sub(edge);
            if l < MAX_LATENCY_CYCLES {
                stats.edge_to_start.add(l);
            }
        }
        stats.last = frames;

        let now = Instant::now();
        if now >= next_report {
            next_report += Duration::from_secs(1);
            stats.close_window();
            REPORT.signal(stats);
            stats.reset_window();
        }
    }
}

/// Once-a-second motor output summary, plus run-long worst cases.
#[derive(Clone, Copy, Default)]
struct Stats {
    frames: u32,
    /// Frames sent with `armed` set.
    armed: u32,
    /// Commands published that this task never sent (it was still busy).
    missed: u32,
    /// [`STALE`] timeouts: motor stop sent for lack of a command.
    stale: u32,
    /// DMA bursts that never finished.
    dma_timeouts: u32,
    cmd_to_start: Window,
    edge_to_start: Window,
    frame_time: Window,
    /// Frames of the last send, per output.
    last: [u16; OUTPUTS],
    run: Run,
}

#[derive(Clone, Copy, Default)]
struct Run {
    windows: u32,
    frames: u64,
    missed: u32,
    stale: u32,
    dma_timeouts: u32,
    cmd_to_start: Window,
    edge_to_start: Window,
    frame_time: Window,
}

impl Stats {
    fn close_window(&mut self) {
        let r = &mut self.run;
        r.windows += 1;
        r.frames += u64::from(self.frames);
        r.missed += self.missed;
        r.stale += self.stale;
        r.dma_timeouts += self.dma_timeouts;
        r.cmd_to_start.merge(&self.cmd_to_start);
        r.edge_to_start.merge(&self.edge_to_start);
        r.frame_time.merge(&self.frame_time);
    }

    fn reset_window(&mut self) {
        *self = Self {
            run: self.run,
            last: self.last,
            ..Self::default()
        };
    }
}

static REPORT: Signal<CriticalSectionRawMutex, Stats> = Signal::new();

/// Prints [`motor_task`]'s 1 Hz summary from thread mode, and run totals
/// every 10 s.
#[embassy_executor::task]
pub async fn motor_log() {
    let us = |c: u32| cycles_to_us(c, timing::CPU_HZ);
    loop {
        let s = REPORT.wait().await;
        let values = s.last.map(|f| dshot::parse(f, Crc::Normal).value);
        info!(
            "motors: {} frames ({} armed), {} stale, {} missed, cmd->dshot {}/{} us, edge->dshot {}/{} us (mean/max), frame {} us max, values {}",
            s.frames,
            s.armed,
            s.stale,
            s.missed,
            us(s.cmd_to_start.mean() as u32),
            us(s.cmd_to_start.max),
            us(s.edge_to_start.mean() as u32),
            us(s.edge_to_start.max),
            us(s.frame_time.max),
            values
        );
        if s.dma_timeouts > 0 {
            warn!("motors: {} DShot DMA bursts timed out", s.dma_timeouts);
        }
        let r = &s.run;
        if r.windows.is_multiple_of(10) {
            info!(
                "motors run: {} frames, {} stale, {} missed, {} DMA timeouts, worst cmd->dshot {} us, worst edge->dshot {} us, worst frame {} us",
                r.frames,
                r.stale,
                r.missed,
                r.dma_timeouts,
                us(r.cmd_to_start.max),
                us(r.edge_to_start.max),
                us(r.frame_time.max)
            );
        }
    }
}
