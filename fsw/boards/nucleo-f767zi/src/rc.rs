//! RC input (FW-2 WP3): ExpressLRS receiver speaking CRSF on USART6.
//!
//! RX is a DMA ring buffer in `.dma_buffers` with idle-line detection, like
//! the GPS (`gps.rs`): the receiver sends each frame as one burst, so a read
//! returns about one character time (24 µs) after the frame's last byte. That
//! read time is the `RcInput` timestamp. TX is wired (PG14, D1) and owned here, but
//! nothing is sent yet; telemetry to the radio is later work.
//!
//! The task runs in thread mode. Each channels frame becomes an `RcInput` on
//! the topic bus (`fc_drivers::crsf::RcTracker`); with no channels frame for
//! [`board::RC_TIMEOUT_US`] it publishes `valid = false`, repeated every
//! timeout period while the link stays down. An ELRS receiver in failsafe
//! simply stops sending channels, so that timeout is the main RC-loss signal.

use crate::board;
use crate::memory;
use crate::BUS;
use defmt::{info, warn};
use embassy_stm32::mode::Async;
use embassy_stm32::usart::{RingBufferedUartRx, Uart};
use embassy_time::{with_timeout, Duration, Instant};
use fc_drivers::crsf::{LinkStats, Packet, Parser, RcTracker};

/// DMA ring: 512 bytes is ~12 ms at 420000 baud, many 26-byte frames.
const RX_RING: usize = 512;
/// Longest a read waits, so the timeout check runs at least this often.
const POLL: Duration = Duration::from_millis(10);
const LOG_EVERY: Duration = Duration::from_secs(1);

#[embassy_executor::task]
pub async fn rc_task(uart: Uart<'static, Async>, rc_map: [u8; 7]) {
    // TX kept for CRSF telemetry later.
    let (_tx, rx) = uart.split();
    let ring = memory::dma_buffer!([u8; RX_RING] = [0; RX_RING]);
    let mut rx = rx.into_ring_buffered(ring);

    let mut parser = Parser::new();
    let mut tracker = RcTracker::new(&rc_map, board::RC_TIMEOUT_US);
    let mut stats = Stats::default();
    let mut buf = [0u8; 128];
    let mut next_log = Instant::now() + LOG_EVERY;
    info!(
        "rc: CRSF on USART6 at {} baud, timeout {} ms",
        board::RC_BAUD,
        board::RC_TIMEOUT_US / 1000
    );

    loop {
        let n = read(&mut rx, &mut buf, &mut stats).await;
        let t_us = Instant::now().as_micros();
        for &b in &buf[..n] {
            let Some(p) = parser.push(b) else { continue };
            match &p {
                Packet::Channels(raw) => {
                    stats.channels += 1;
                    stats.raw = *raw;
                }
                Packet::LinkStats(ls) => stats.link = Some(*ls),
                Packet::Other(_) => stats.other += 1,
            }
            if let Some(rc) = tracker.on_packet(&p, t_us) {
                if !stats.was_valid {
                    info!("rc: link up");
                    stats.was_valid = true;
                }
                BUS.rc.publish(rc);
            }
        }

        if let Some(rc) = tracker.check_timeout(Instant::now().as_micros()) {
            if stats.was_valid {
                warn!(
                    "rc: no channels for {} ms, RcInput invalid",
                    board::RC_TIMEOUT_US / 1000
                );
                stats.was_valid = false;
            }
            BUS.rc.publish(rc);
        }

        if Instant::now() >= next_log {
            stats.log(&parser, tracker.last().failsafe);
            stats.reset();
            next_log += LOG_EVERY;
        }
    }
}

/// Read what's there, waiting at most [`POLL`]. Errors (overrun, framing,
/// noise) are counted and read as nothing; the next read restarts the DMA.
async fn read(rx: &mut RingBufferedUartRx<'static>, buf: &mut [u8], stats: &mut Stats) -> usize {
    match with_timeout(POLL, rx.read(buf)).await {
        Ok(Ok(n)) => n,
        Ok(Err(_)) => {
            stats.rx_errors += 1;
            0
        }
        Err(_) => 0,
    }
}

/// RC health over the last [`LOG_EVERY`].
#[derive(Default)]
struct Stats {
    channels: u32,
    other: u32,
    rx_errors: u32,
    raw: [u16; 16],
    link: Option<LinkStats>,
    was_valid: bool,
}

impl Stats {
    fn reset(&mut self) {
        *self = Self {
            raw: self.raw,
            link: self.link,
            was_valid: self.was_valid,
            ..Self::default()
        };
    }

    fn log(&self, parser: &Parser, failsafe: bool) {
        if self.channels == 0 && self.link.is_none() {
            info!(
                "rc: nothing from the receiver (rx errors {}, skipped bytes {})",
                self.rx_errors, parser.stats.skipped
            );
            return;
        }
        let r = &self.raw;
        let (rssi, lq, snr, mode) = self.link.map_or((0, 0, 0, 0), |l| {
            (l.uplink_rssi_1, l.uplink_lq, l.uplink_snr, l.rf_mode)
        });
        info!(
            "rc: {} ch frames/s, LQ {} %, RSSI -{} dBm, SNR {} dB, rf mode {}, failsafe {} | ch1-8 {} {} {} {} {} {} {} {} | rx errors {}, bad crc {} (total), other frames {}",
            self.channels,
            lq,
            rssi,
            snr,
            mode,
            failsafe,
            r[0],
            r[1],
            r[2],
            r[3],
            r[4],
            r[5],
            r[6],
            r[7],
            self.rx_errors,
            parser.stats.bad_crc,
            self.other
        );
    }
}
