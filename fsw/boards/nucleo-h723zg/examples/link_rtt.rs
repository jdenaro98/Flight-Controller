//! M6 WP0: round trip of the engineering link (ST-LINK VCP, USART3 at
//! `LINK_BAUD`), measured from the PC with `fc-link rtt`. Decides whether
//! lockstep HIL can stay on the VCP (FW-4 plan, open question 2).
//!
//! Echo protocol (raw bytes, not ICD-007 frames: only the transport is
//! measured). Every byte before the 0x00 delimiter is non-zero:
//! ```text
//! PC -> board: seq (8 hex chars) | reply_len (4 hex chars) | padding ... | 0x00
//! board -> PC: seq (8 hex chars) | padding ... | 0x00     (reply_len bytes in all)
//! ```
//! The board answers each request as soon as its delimiter arrives (DMA ring
//! buffer with idle-line detection, like `uplink.rs`), so the PC sees the
//! wire + USB + OS latency both ways plus this task's turnaround. It does not
//! include the topic bus or the control step (those are WP2/WP3).
//!
//! Run from this folder: `cargo run --release --example link_rtt`, then on
//! the PC `fc-link rtt` (see `fc-link rtt --help`).

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_stm32::gpio::Pull;
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{self, Uart};
use embassy_stm32::{bind_interrupts, dma, peripherals, Config};
use embassy_time::{Duration, Instant};
use {defmt_rtt as _, panic_probe as _};

/// Same as `board::LINK_BAUD`.
const LINK_BAUD: u32 = 2_000_000;
/// RX DMA ring. Large enough for several 1 kHz requests while the task is
/// busy sending a reply.
const RX_RING: usize = 1024;
/// Longest request or reply, delimiter included.
const MAX_FRAME: usize = 256;
/// seq + reply_len header.
const HEADER: usize = 12;
const LOG_EVERY: Duration = Duration::from_secs(5);

bind_interrupts!(struct Irqs {
    USART3 => usart::InterruptHandler<peripherals::USART3>;
    DMA1_STREAM4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    DMA1_STREAM7 => dma::InterruptHandler<peripherals::DMA1_CH7>;
});

/// Same clock tree as the main firmware (520 MHz, APB1 = 130 MHz, so USART3
/// divides to 2 Mbaud exactly).
fn clock_config() -> Config {
    use embassy_stm32::rcc::*;

    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Bypass,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL260,
        divp: Some(PllDiv::DIV1),
        divq: Some(PllDiv::DIV4),
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config.rcc.apb3_pre = APBPrescaler::DIV2;
    config.rcc.apb4_pre = APBPrescaler::DIV2;
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config.rcc.supply_config = SupplyConfig::LDO;
    config
}

#[derive(Default)]
struct Stats {
    replies: u32,
    bad: u32,
    overlong: u32,
    rx_errors: u32,
    tx_errors: u32,
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(clock_config());
    let mut cfg = usart::Config::default();
    cfg.baudrate = LINK_BAUD;
    cfg.rx_pull = Pull::Up;
    let (mut tx, rx) = Uart::new(p.USART3, p.PD9, p.PD8, p.DMA1_CH4, p.DMA1_CH7, Irqs, cfg)
        .unwrap()
        .split();

    // Plain statics: this example leaves the D-cache off, and DMA1 reaches
    // AXI SRAM (where .bss is). Never the stack: it is in DTCM.
    let ring = cortex_m::singleton!(: [u8; RX_RING] = [0; RX_RING]).unwrap();
    let reply = cortex_m::singleton!(: [u8; MAX_FRAME] = [b'r'; MAX_FRAME]).unwrap();
    let mut rx = rx.into_ring_buffered(ring);

    info!(
        "link_rtt: echo on USART3 (ST-LINK VCP) at {} baud; run `fc-link rtt` on the PC",
        LINK_BAUD
    );

    let mut frame = [0u8; MAX_FRAME];
    let mut len = 0usize;
    let mut overlong = false;
    let mut buf = [0u8; 256];
    let mut stats = Stats::default();
    let mut next_log = Instant::now() + LOG_EVERY;

    loop {
        let n = match embassy_time::with_timeout(Duration::from_millis(100), rx.read(&mut buf)).await
        {
            Ok(Ok(n)) => n,
            Ok(Err(_)) => {
                stats.rx_errors += 1;
                0
            }
            Err(_) => 0,
        };
        for &b in &buf[..n] {
            if b != 0 {
                if len < MAX_FRAME {
                    frame[len] = b;
                    len += 1;
                } else {
                    overlong = true;
                }
                continue;
            }
            // Delimiter: answer the request in `frame[..len]`.
            let request = &frame[..len];
            let reply_len = if overlong { None } else { parse_request(request) };
            match reply_len {
                Some(r) => {
                    reply[..8].copy_from_slice(&request[..8]);
                    reply[8..r - 1].fill(b'r');
                    reply[r - 1] = 0;
                    if tx.write(&reply[..r]).await.is_ok() {
                        stats.replies += 1;
                    } else {
                        stats.tx_errors += 1;
                    }
                }
                None if overlong => stats.overlong += 1,
                None => stats.bad += 1,
            }
            len = 0;
            overlong = false;
        }

        if Instant::now() >= next_log {
            next_log += LOG_EVERY;
            if stats.replies + stats.bad + stats.overlong + stats.rx_errors + stats.tx_errors > 0 {
                info!(
                    "link_rtt: {} replies, {} bad, {} overlong, {} rx errors, {} tx errors (last {} s)",
                    stats.replies,
                    stats.bad,
                    stats.overlong,
                    stats.rx_errors,
                    stats.tx_errors,
                    LOG_EVERY.as_secs()
                );
                if stats.rx_errors > 0 {
                    warn!("link_rtt: RX errors mean the ring overran or the line is noisy");
                }
            }
            stats = Stats::default();
        }
    }
}

/// Reply length (delimiter included) from a request, or `None` if the
/// header isn't hex or the length is out of range.
fn parse_request(req: &[u8]) -> Option<usize> {
    if req.len() < HEADER || !req[..8].iter().all(u8::is_ascii_hexdigit) {
        return None;
    }
    let mut r = 0usize;
    for &c in &req[8..HEADER] {
        r = r * 16 + (c as char).to_digit(16)? as usize;
    }
    (9..=MAX_FRAME).contains(&r).then_some(r)
}

// The board crate enables embassy-executor's `trace` feature for the CPU load
// measurement (`src/timing.rs`), so every binary must define the hooks. This
// example doesn't measure anything with them.
#[no_mangle]
fn _embassy_trace_poll_start(_executor_id: u32) {}
#[no_mangle]
fn _embassy_trace_executor_idle(_executor_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_new(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_end(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_exec_begin(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_exec_end(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_ready_begin(_executor_id: u32, _task_id: u32) {}
