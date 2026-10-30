//! Bring-up tool: scan I2C1 (SCL = PB8, SDA = PB9) at 400 kHz and
//! 100 kHz, log every address that ACKs, and read the chip ID of the BMP388
//! and the GPS module's QMC5883 compass if they answer.
//!
//! Run from this folder: `cargo run --release --example i2c_scan`

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::mode::Blocking;
use embassy_stm32::time::Hertz;
use embassy_stm32::Config;
use embassy_time::{Duration, Timer};
use {defmt_rtt as _, panic_probe as _};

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

/// Read one register, logging the value against what the datasheet expects.
fn check_id(bus: &mut I2c<'_, Blocking, i2c::Master>, name: &str, addr: u8, reg: u8, expect: u8) {
    let mut id = [0u8];
    match bus.blocking_write_read(addr, &[reg], &mut id) {
        Ok(()) if id[0] == expect => info!("  {} @ {=u8:#04x}: reg {=u8:#04x} = {=u8:#04x} (OK)", name, addr, reg, id[0]),
        Ok(()) => warn!("  {} @ {=u8:#04x}: reg {=u8:#04x} = {=u8:#04x}, expected {=u8:#04x}", name, addr, reg, id[0], expect),
        Err(e) => warn!("  {} @ {=u8:#04x}: ID read failed: {}", name, addr, e),
    }
}

fn scan(bus: &mut I2c<'_, Blocking, i2c::Master>, khz: u32) {
    info!("--- I2C1 scan at {} kHz ---", khz);
    let mut found = [false; 128];
    let mut count = 0;
    for addr in 0x08u8..=0x77 {
        let mut b = [0u8];
        if bus.blocking_read(addr, &mut b).is_ok() {
            info!("  ACK at {=u8:#04x}", addr);
            found[addr as usize] = true;
            count += 1;
        }
    }
    info!("  {} device(s) found", count);
    if count == 0 {
        warn!("  nothing answered: check SDA/SCL swap, pull-ups, BMP388 CSB tied high");
    }

    for addr in [0x76u8, 0x77] {
        if found[addr as usize] {
            check_id(bus, "BMP388", addr, 0x00, 0x50);
        }
    }
    if found[0x0D] {
        check_id(bus, "QMC5883L", 0x0D, 0x0D, 0xFF);
    }
    if found[0x2C] {
        check_id(bus, "QMC5883P", 0x2C, 0x00, 0x80);
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_stm32::init(clock_config());
    info!("i2c_scan: I2C1 SCL=PB8 SDA=PB9");

    loop {
        for khz in [400, 100] {
            let mut cfg = i2c::Config::default();
            cfg.frequency = Hertz::khz(khz);
            cfg.timeout = Duration::from_millis(10);
            let mut bus = I2c::new_blocking(p.I2C1.reborrow(), p.PB8.reborrow(), p.PB9.reborrow(), cfg);
            scan(&mut bus, khz);
        }
        Timer::after_secs(2).await;
    }
}
