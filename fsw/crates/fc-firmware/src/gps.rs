//! GPS path (FW-1 WP5): Walksnail WS-M181 (u-blox M10) on USART2.
//!
//! RX is a DMA ring buffer in `.dma_buffers` with idle-line detection, so a
//! read returns as soon as the receiver pauses after a burst (each 100 ms
//! solution is one burst). TX is DMA too; it only carries configuration.
//!
//! At boot, and whenever `NAV-PVT` stops for [`SILENCE`], the task:
//! 1. finds the receiver's baud rate by listening for UBX or NMEA,
//! 2. moves it to `board::GPS_BAUD` if it was elsewhere,
//! 3. sends `ubx::M10_CONFIG` (UBX only, `NAV-PVT` at 10 Hz, airborne <4g,
//!    GPS + Galileo + BeiDou) to the receiver's RAM and checks the ACK.
//!
//! Settings go to RAM only and are re-sent every boot, so the module's own
//! flash stays factory. A receiver that loses power on its own comes back
//! talking NMEA; the silence check catches that and configures it again.
//!
//! `t_us` is the time the last byte of `NAV-PVT` was read: tens of ms after
//! the measurement itself. Aligning to the receiver's time with PPS is later
//! work; for now [`pps_task`] logs the PPS period, which also measures the
//! MCU clock against GPS time.

use crate::board;
use crate::memory;
use crate::BUS;
use defmt::{info, warn};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::mode::Async;
use embassy_stm32::usart::{RingBufferedUartRx, UartTx};
use embassy_time::{with_timeout, Duration, Instant, Timer};
use fc_drivers::ubx::{self, Ack, BaudProbe, NavPvt, Parser};

/// Baud rates to try, most likely first. The WS-M181 ships at 115200.
const BAUDS: [u32; 5] = [115_200, 230_400, 38_400, 9_600, 460_800];
/// Listening time per trial baud. NMEA at 1 Hz needs a bit over a second to
/// show two sentence starts.
const PROBE_TIME: Duration = Duration::from_millis(1_500);
/// How long to wait for the ACK to a `CFG-VALSET`.
const ACK_TIME: Duration = Duration::from_millis(1_000);
/// No `NAV-PVT` for this long: assume the receiver restarted and reconfigure.
const SILENCE: Duration = Duration::from_secs(3);
/// DMA ring size: about 90 ms of bytes at 115200, several NAV-PVT frames.
const RX_RING: usize = 1024;

#[embassy_executor::task]
pub async fn gps_task(uart: embassy_stm32::usart::Uart<'static, Async>) {
    let (mut tx, rx) = uart.split();
    let ring = memory::dma_buffer!([u8; RX_RING] = [0; RX_RING]);
    let mut rx = rx.into_ring_buffered(ring);
    let txbuf = memory::dma_buffer!([u8; ubx::MAX_FRAME] = [0; ubx::MAX_FRAME]);
    let mut stats = Stats::default();

    loop {
        configure(&mut tx, &mut rx, txbuf, &mut stats).await;
        run(&mut rx, &mut stats).await;
        warn!(
            "gps: no NAV-PVT for {} s, configuring again",
            SILENCE.as_secs()
        );
    }
}

/// Find the receiver, set its baud and configuration. Loops until it answers.
async fn configure(
    tx: &mut UartTx<'static, Async>,
    rx: &mut RingBufferedUartRx<'static>,
    txbuf: &mut [u8; ubx::MAX_FRAME],
    stats: &mut Stats,
) {
    loop {
        let Some(found) = find_baud(rx, stats).await else {
            warn!("gps: no receiver heard at any baud rate, retrying");
            continue;
        };
        info!("gps: receiver heard at {} baud", found);

        if found != board::GPS_BAUD {
            let n = defmt::unwrap!(ubx::baud_valset(board::GPS_BAUD, txbuf));
            let _ = tx.write(&txbuf[..n]).await;
            Timer::after_millis(100).await; // let it finish and switch
            set_baud(rx, board::GPS_BAUD);
            if !probe(rx, stats).await {
                warn!("gps: lost it after the switch to {} baud", board::GPS_BAUD);
                continue;
            }
        }

        let n = defmt::unwrap!(ubx::valset(ubx::LAYER_RAM, &ubx::M10_CONFIG, txbuf));
        for attempt in 1..=3 {
            let _ = tx.write(&txbuf[..n]).await;
            match wait_ack(rx, ubx::msg::CFG_VALSET, stats).await {
                Some(Ack::Ack) => {
                    info!(
                        "gps: configured (UBX only, NAV-PVT 10 Hz, airborne <4g, GPS+GAL+BDS) at {} baud",
                        board::GPS_BAUD
                    );
                    return;
                }
                Some(Ack::Nak) => {
                    // A key this firmware doesn't know. Carry on: NAV-PVT may
                    // still come, and the log says what was refused.
                    warn!("gps: CFG-VALSET refused (NAK), running with what it accepted");
                    return;
                }
                None => warn!("gps: no ACK to CFG-VALSET (attempt {})", attempt),
            }
        }
    }
}

fn set_baud(rx: &mut RingBufferedUartRx<'static>, baud: u32) {
    // TX and RX share USART2's baud register, so one call sets both.
    defmt::unwrap!(rx.set_baudrate(baud));
}

async fn find_baud(rx: &mut RingBufferedUartRx<'static>, stats: &mut Stats) -> Option<u32> {
    for baud in BAUDS {
        set_baud(rx, baud);
        if probe(rx, stats).await {
            return Some(baud);
        }
    }
    None
}

/// Listen for [`PROBE_TIME`] at the current baud.
async fn probe(rx: &mut RingBufferedUartRx<'static>, stats: &mut Stats) -> bool {
    let mut p = BaudProbe::new();
    let mut buf = [0u8; 256];
    let end = Instant::now() + PROBE_TIME;
    while Instant::now() < end {
        let n = read(rx, &mut buf, end - Instant::now(), stats).await;
        for &b in &buf[..n] {
            p.push(b);
        }
        if p.found() {
            return true;
        }
    }
    false
}

async fn wait_ack(
    rx: &mut RingBufferedUartRx<'static>,
    what: (u8, u8),
    stats: &mut Stats,
) -> Option<Ack> {
    let mut parser = Parser::new();
    let mut buf = [0u8; 256];
    let end = Instant::now() + ACK_TIME;
    while Instant::now() < end {
        let n = read(rx, &mut buf, end - Instant::now(), stats).await;
        for &b in &buf[..n] {
            if let Some(a) = parser.push(b).and_then(|f| ubx::ack_for(&f, what)) {
                return Some(a);
            }
        }
    }
    None
}

/// Read what's there, waiting at most `timeout`. Errors (overrun, framing,
/// noise) are counted and read as nothing; the next read restarts the DMA.
async fn read(
    rx: &mut RingBufferedUartRx<'static>,
    buf: &mut [u8],
    timeout: Duration,
    stats: &mut Stats,
) -> usize {
    match with_timeout(timeout, rx.read(buf)).await {
        Ok(Ok(n)) => n,
        Ok(Err(_)) => {
            stats.rx_errors += 1;
            0
        }
        Err(_) => 0,
    }
}

/// Parse and publish until `NAV-PVT` goes quiet.
async fn run(rx: &mut RingBufferedUartRx<'static>, stats: &mut Stats) {
    let mut parser = Parser::new();
    let mut buf = [0u8; 256];
    let mut last_pvt = Instant::now();
    let mut next_log = Instant::now() + LOG_EVERY;

    loop {
        let n = read(rx, &mut buf, Duration::from_millis(500), stats).await;
        let t_us = Instant::now().as_micros();
        for &b in &buf[..n] {
            let Some(f) = parser.push(b) else { continue };
            if !f.is(ubx::msg::NAV_PVT) {
                continue;
            }
            match NavPvt::parse(f.payload) {
                Some(pvt) => {
                    let fix = pvt.to_fix(t_us);
                    BUS.gps.publish(fix);
                    stats.record(&pvt, fix.valid);
                    last_pvt = Instant::now();
                }
                None => stats.bad_pvt += 1,
            }
        }

        if Instant::now() >= next_log {
            stats.log(&parser);
            *stats = Stats::default();
            next_log += LOG_EVERY;
        }
        if Instant::now() - last_pvt > SILENCE {
            return;
        }
    }
}

const LOG_EVERY: Duration = Duration::from_secs(5);

/// GPS health over the last [`LOG_EVERY`].
#[derive(Default)]
struct Stats {
    pvt: u32,
    valid: u32,
    bad_pvt: u32,
    rx_errors: u32,
    last: NavPvt,
}

impl Stats {
    fn record(&mut self, pvt: &NavPvt, valid: bool) {
        self.pvt += 1;
        self.valid += u32::from(valid);
        self.last = *pvt;
    }

    fn log(&self, parser: &Parser) {
        let s = &self.last;
        info!(
            "gps: {} NAV-PVT in {} s ({} valid), fix {} ({}), {} sats, hAcc {} m, vAcc {} m | rx errors {}, bad checksum {} (total), bad PVT {}",
            self.pvt,
            LOG_EVERY.as_secs(),
            self.valid,
            s.icd_fix() as u8,
            s.fix_type,
            s.num_sv,
            s.h_acc_mm as f32 / 1000.0,
            s.v_acc_mm as f32 / 1000.0,
            self.rx_errors,
            parser.stats.bad_checksum,
            self.bad_pvt
        );
    }
}

/// Logs GPS PPS edges (PE10). The receiver only pulses once it has time
/// lock, usually with the first fix. The period measured in MCU time is a
/// direct check of the MCU clock: 1 000 000 µs means it's exact.
#[embassy_executor::task]
pub async fn pps_task(mut pps: ExtiInput<'static, Async>) {
    const AVERAGE: u32 = 10;
    let mut first: Option<u64> = None;
    let mut count = 0u32;
    loop {
        pps.wait_for_rising_edge().await;
        let t = Instant::now().as_micros();
        match first {
            None => {
                info!("gps: first PPS edge at t_us {}", t);
                first = Some(t);
            }
            Some(t0) => {
                count += 1;
                if count == AVERAGE {
                    let period = (t - t0) as f32 / AVERAGE as f32;
                    info!(
                        "gps: PPS period {} us over {} s (MCU clock {} ppm vs GPS)",
                        period,
                        AVERAGE,
                        period - 1e6
                    );
                    first = Some(t);
                    count = 0;
                }
            }
        }
    }
}
