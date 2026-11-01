//! Bring-up tool: configure the QMC5883L on I2C1 (0x0D, PB8/PB9)
//! for continuous 200 Hz, +/-8 G, and log raw and converted samples at 2 Hz.
//!
//! Run from this folder: `cargo run --release --example qmc_raw`

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::time::Hertz;
use embassy_stm32::Config;
use embassy_time::{Duration, Timer};
use {defmt_rtt as _, panic_probe as _};

const ADDR: u8 = 0x0D;
/// +/-8 G range: 3000 LSB/G.
const LSB_PER_GAUSS: f32 = 3000.0;

/// Same clock tree as the main firmware (520 MHz, APB1 = 130 MHz).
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

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(clock_config());
    let mut cfg = i2c::Config::default();
    cfg.frequency = Hertz::khz(400);
    cfg.timeout = Duration::from_millis(10);
    let mut bus = I2c::new_blocking(p.I2C1, p.PB8, p.PB9, cfg);

    let mut id = [0u8];
    let _ = bus.blocking_write_read(ADDR, &[0x0D], &mut id);
    info!("qmc_raw: chip id reg 0x0D = {=u8:#04x} (expect 0xff)", id[0]);

    // Soft reset, SET/RESET period = 0x01 (datasheet), then
    // CONTROL1 = OSR 512 | RNG 8 G | ODR 200 Hz | continuous = 0x1D.
    let _ = bus.blocking_write(ADDR, &[0x0A, 0x80]);
    Timer::after_millis(10).await;
    let _ = bus.blocking_write(ADDR, &[0x0B, 0x01]);
    let _ = bus.blocking_write(ADDR, &[0x09, 0x1D]);
    let mut c1 = [0u8];
    let _ = bus.blocking_write_read(ADDR, &[0x09], &mut c1);
    info!("CONTROL1 readback = {=u8:#04x} (expect 0x1d)", c1[0]);
    Timer::after_millis(20).await;

    loop {
        let mut b = [0u8; 9];
        match bus.blocking_write_read(ADDR, &[0x00], &mut b) {
            Ok(()) => {
                let x = i16::from_le_bytes([b[0], b[1]]);
                let y = i16::from_le_bytes([b[2], b[3]]);
                let z = i16::from_le_bytes([b[4], b[5]]);
                let status = b[6];
                let t = i16::from_le_bytes([b[7], b[8]]);
                let (gx, gy, gz) = (x as f32 / LSB_PER_GAUSS, y as f32 / LSB_PER_GAUSS, z as f32 / LSB_PER_GAUSS);
                let norm = libm_sqrt(gx * gx + gy * gy + gz * gz);
                info!(
                    "raw [{}, {}, {}] status={=u8:#04x} temp_raw={}  ->  [{=f32}, {=f32}, {=f32}] G  |B|={=f32} G",
                    x, y, z, status, t, gx, gy, gz, norm
                );
            }
            Err(e) => warn!("read failed: {}", e),
        }
        Timer::after_millis(500).await;
    }
}

/// Newton iteration; avoids pulling in libm for a bring-up tool.
fn libm_sqrt(v: f32) -> f32 {
    if v <= 0.0 {
        return 0.0;
    }
    let mut r = v;
    for _ in 0..20 {
        r = 0.5 * (r + v / r);
    }
    r
}
