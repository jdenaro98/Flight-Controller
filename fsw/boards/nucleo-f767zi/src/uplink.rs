//! Engineering-link uplink (FW-2 WP4, ICD-007 "PC → board"): commands from
//! `tools/fc-link` on USART3 RX (PD9), the ST-LINK VCP's other direction.
//!
//! Same frame as the downlink (`fc-frame`: COBS, CRC-16, ICD major). The
//! bytes come in through a DMA ring buffer in `.dma_buffers` with idle-line
//! detection, like the GPS and RC. Each good frame becomes a
//! [`LinkCommand`] stamped with its arrival time and goes to the control task
//! through [`COMMANDS`]; the control task hands it to the bench arming gate
//! (`fc_core::bench`) at the start of its next step. Any good frame counts as
//! link activity, which is what keeps a motor test alive.
//!
//! Runs in thread mode. A thread-mode stall can't leave a motor test running:
//! no commands reach the gate, so its link timeout disarms it, and a longer
//! stall trips the watchdog anyway (`control.rs`).

use crate::memory;
use defmt::info;
use embassy_stm32::mode::Async;
use embassy_stm32::usart::UartRx;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{with_timeout, Duration, Instant};
use fc_core::bench::LinkCommand;
use fc_frame::{Deframer, Frame, UPLINK_WIRE_LEN};
use fc_msgs::{LinkHeartbeat, Message, MotorTest, MotorTestStop, PropsOffAck, TimeUs};

/// Uplink commands for the control task, with their arrival time. Deep
/// enough for a burst of frames between two control steps (~1 ms).
pub static COMMANDS: Channel<CriticalSectionRawMutex, (LinkCommand, TimeUs), 8> = Channel::new();

/// DMA ring: uplink frames are tiny and rare (heartbeats at 10 Hz).
const RX_RING: usize = 128;
/// Longest a read waits, so the stats line comes out on time.
const POLL: Duration = Duration::from_millis(100);
const LOG_EVERY: Duration = Duration::from_secs(5);

#[embassy_executor::task]
pub async fn uplink_task(rx: UartRx<'static, Async>) {
    let ring = memory::dma_buffer!([u8; RX_RING] = [0; RX_RING]);
    let mut rx = rx.into_ring_buffered(ring);
    let mut deframer: Deframer<{ UPLINK_WIRE_LEN - 1 }> = Deframer::new();
    let mut stats = Stats::default();
    let mut buf = [0u8; 64];
    let mut next_log = Instant::now() + LOG_EVERY;
    info!(
        "uplink: USART3 RX (ST-LINK VCP), frames up to {} bytes",
        UPLINK_WIRE_LEN
    );

    loop {
        let n = match with_timeout(POLL, rx.read(&mut buf)).await {
            Ok(Ok(n)) => n,
            Ok(Err(_)) => {
                stats.rx_errors += 1;
                0
            }
            Err(_) => 0,
        };
        let t_us = Instant::now().as_micros();
        for &b in &buf[..n] {
            match deframer.push(b) {
                None => {}
                Some(Ok(f)) => match command(&f) {
                    Some(cmd) => {
                        stats.frames += 1;
                        log_command(&cmd);
                        if COMMANDS.try_send((cmd, t_us)).is_err() {
                            stats.dropped += 1;
                        }
                    }
                    None => stats.bad_payloads += 1,
                },
                Some(Err(_)) => stats.bad_frames += 1,
            }
        }

        if Instant::now() >= next_log {
            next_log += LOG_EVERY;
            if stats != Stats::default() {
                info!(
                    "uplink: {} frames, {} bad frames, {} bad payloads, {} dropped, {} rx errors (last {} s)",
                    stats.frames,
                    stats.bad_frames,
                    stats.bad_payloads,
                    stats.dropped,
                    stats.rx_errors,
                    LOG_EVERY.as_secs()
                );
            }
            stats = Stats::default();
        }
    }
}

/// A checked frame as a gate command; `None` if it isn't a known uplink
/// message, doesn't decode, or is a `PropsOffAck` without the magic.
fn command(f: &Frame<'_>) -> Option<LinkCommand> {
    match f.id {
        MotorTest::ID => f.parse::<MotorTest>().ok().map(LinkCommand::MotorTest),
        MotorTestStop::ID => f
            .parse::<MotorTestStop>()
            .ok()
            .map(|_| LinkCommand::MotorTestStop),
        PropsOffAck::ID => f
            .parse::<PropsOffAck>()
            .ok()
            .filter(PropsOffAck::is_valid)
            .map(|_| LinkCommand::PropsOffAck),
        LinkHeartbeat::ID => f
            .parse::<LinkHeartbeat>()
            .ok()
            .map(|_| LinkCommand::Heartbeat),
        _ => None,
    }
}

/// Everything but heartbeats goes to the defmt log, so a bench session reads
/// as a story.
fn log_command(cmd: &LinkCommand) {
    match cmd {
        LinkCommand::Heartbeat => {}
        LinkCommand::PropsOffAck => info!("uplink: props-off acknowledged"),
        LinkCommand::MotorTestStop => info!("uplink: motor test stop"),
        LinkCommand::MotorTest(t) => info!(
            "uplink: motor test, motor {} at {} for {} ms",
            t.motor, t.value, t.duration_ms
        ),
    }
}

#[derive(Default, PartialEq)]
struct Stats {
    frames: u32,
    bad_frames: u32,
    bad_payloads: u32,
    dropped: u32,
    rx_errors: u32,
}
