//! NUCLEO-H723ZG firmware entry point.
//!
//! Boot order: clocks (embassy init) → board pins and buses → D2 SRAM clocks,
//! MPU and caches → interrupt priorities → executors.
//!
//! Two executors (FW-1 WP1):
//! - the IMU executor, an `InterruptExecutor` at `prio::IMU_EXECUTOR`, for the
//!   IMU path (the 1 kHz control loop joins it in FW-2);
//! - the thread-mode executor from `#[embassy_executor::main]`, for GPS, mag,
//!   baro, telemetry and housekeeping.
//!
//! Tasks: the ICM-42688-P driver on the IMU executor (`imu.rs`, FW-1 WP4)
//! publishing `ImuSample` at 1 kHz on the topic bus; the u-blox M10 driver
//! (`gps.rs`, WP5) publishing `GpsFix` at 10 Hz, plus a PPS logger; a
//! thread-mode subscriber that counts IMU samples; and the LED blink. The
//! engineering link (FW-1 WP7) streams every `ImuSample` and `GpsFix` plus a
//! 1 Hz `LinkStatus` over the ST-LINK VCP, by DMA from the non-cacheable
//! region; `tools/fc-link` on the PC records it.

#![no_std]
#![no_main]

mod board;
mod gps;
mod imu;
mod memory;

use board::{Board, Leds};
use defmt::{info, unwrap};
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_futures::select::{select3, Either3};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::mode::Async;
use embassy_stm32::usart::UartTx;
use embassy_time::{Duration, Instant, Ticker, Timer};
use fc_msgs::{LinkStatus, Message};
use fc_platform::Bus;
use {defmt_rtt as _, panic_probe as _};

static IMU_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

/// The topic bus (FW-1 WP2). Drivers publish here, everything else subscribes.
pub(crate) static BUS: Bus = Bus::new();

// Must match board::IMU_EXECUTOR_IRQ.
#[interrupt]
unsafe fn CEC() {
    unsafe { IMU_EXECUTOR.on_interrupt() }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(board::config());
    let board = Board::new(p);

    let mut cp = cortex_m::Peripherals::take().unwrap();
    memory::init(&mut cp.SCB, &mut cp.CPUID, &mut cp.MPU);

    board::set_irq_priorities();

    info!("NUCLEO-H723ZG up");

    // Priority must be set before start(), which unmasks the vector.
    board::IMU_EXECUTOR_IRQ.set_priority(board::prio::IMU_EXECUTOR);
    let imu_spawner = IMU_EXECUTOR.start(board::IMU_EXECUTOR_IRQ);
    imu_spawner.spawn(unwrap!(imu::imu_task(board.imu)));

    spawner.spawn(unwrap!(gps::gps_task(board.gps.uart)));
    spawner.spawn(unwrap!(gps::pps_task(board.gps.pps)));
    spawner.spawn(unwrap!(imu_monitor()));
    spawner.spawn(unwrap!(link(board.link_tx)));
    spawner.spawn(unwrap!(blink(board.leds)));

    // Not used yet (WP6/WP6b: i2c1). Forgotten rather than dropped so the
    // bus stays configured instead of being shut down here.
    core::mem::forget((board.i2c1, board.spare));
}

/// Thread-mode subscriber to the IMU topic: once a second, logs how many
/// samples arrived and how many were overwritten before it read them. With
/// nothing else running, missed should stay 0.
#[embassy_executor::task]
async fn imu_monitor() {
    let mut imu = unwrap!(BUS.imu.subscribe());
    let (mut got, mut missed) = (0u32, 0u32);
    loop {
        let update = imu.next().await;
        got += 1;
        missed += update.missed;
        if got == 1000 {
            info!(
                "imu topic: 1000 received, {} missed, last t_us {}",
                missed, update.msg.t_us
            );
            got = 0;
            missed = 0;
        }
    }
}

/// Engineering link (FW-1 WP7, ICD-007): every `ImuSample` and `GpsFix` from
/// the bus and a `LinkStatus` once a second, framed by `fc-frame` and sent over the
/// ST-LINK VCP by DMA from `.dma_buffers`. Record it with `tools/fc-link`.
///
/// One frame is in flight at a time. If the UART is still busy when the next
/// IMU sample arrives, the bus keeps only the newest and the skipped ones are
/// counted in `LinkStatus::imu_missed`.
#[embassy_executor::task]
async fn link(mut tx: UartTx<'static, Async>) {
    const N: usize = fc_frame::MAX_WIRE_LEN;
    let buf = memory::dma_buffer!([u8; N] = [0; N]);
    let mut imu = unwrap!(BUS.imu.subscribe());
    let mut gps = unwrap!(BUS.gps.subscribe());
    let mut status_tick = Ticker::every(Duration::from_secs(1));
    let mut status = LinkStatus::default();

    loop {
        match select3(imu.next(), gps.next(), status_tick.next()).await {
            Either3::First(update) => {
                status.imu_missed = status.imu_missed.wrapping_add(update.missed);
                send(&mut tx, buf, &update.msg, &mut status).await;
            }
            Either3::Second(update) => send(&mut tx, buf, &update.msg, &mut status).await,
            Either3::Third(()) => {
                let msg = LinkStatus {
                    t_us: Instant::now().as_micros(),
                    ..status
                };
                send(&mut tx, buf, &msg, &mut status).await;
            }
        }
    }
}

/// Encode and send one frame, counting the outcome in `status`.
async fn send<M: Message>(
    tx: &mut UartTx<'static, Async>,
    buf: &mut [u8],
    msg: &M,
    status: &mut LinkStatus,
) {
    let sent = match fc_frame::encode(msg, buf) {
        Ok(n) => tx.write(&buf[..n]).await.is_ok(),
        Err(_) => false,
    };
    if sent {
        status.frames_sent = status.frames_sent.wrapping_add(1);
    } else {
        status.tx_errors = status.tx_errors.wrapping_add(1);
    }
}

#[embassy_executor::task]
async fn blink(mut leds: Leds) {
    loop {
        for led in [&mut leds.green, &mut leds.yellow, &mut leds.red] {
            led.set_high();
            Timer::after_millis(200).await;
            led.set_low();
        }
    }
}
