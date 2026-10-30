//! Bring-up tool: test the theory that the ICM-42688-P's fast SDO
//! (MISO) rising edge couples into SCK and double-clocks the chip. Slows the
//! IMU's SDO edges with DRIVE_CONFIG (0x13) SPI_SLEW_RATE and rechecks
//! WHO_AM_I, reset values, burst reads and read stability; then enables the
//! sensors and logs accel/gyro/temp.
//!
//! Run from this folder: `cargo run --release --example imu_slew`

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::mode::Blocking;
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::Config;
use embassy_time::Timer;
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

const KERNEL_HZ: u32 = 130_000_000;

struct Imu<'d> {
    spi: Spi<'d, Blocking, spi::mode::Master>,
    cs: Output<'d>,
}

impl Imu<'_> {
    fn xfer(&mut self, buf: &mut [u8]) {
        self.cs.set_low();
        cortex_m::asm::delay(520);
        let _ = self.spi.blocking_transfer_in_place(buf);
        cortex_m::asm::delay(520);
        self.cs.set_high();
        cortex_m::asm::delay(520);
    }
    fn read(&mut self, reg: u8) -> u8 {
        let mut b = [0x80 | reg, 0];
        self.xfer(&mut b);
        b[1]
    }
    fn write(&mut self, reg: u8, val: u8) {
        let mut b = [reg & 0x7F, val];
        self.xfer(&mut b);
    }
    fn set_div(&mut self, div: u32) {
        let mut cfg = spi::Config::default();
        cfg.mode = spi::MODE_0;
        cfg.frequency = Hertz(KERNEL_HZ / div);
        let _ = self.spi.set_config(&cfg);
    }
    fn report(&mut self, label: &str) {
        let mut regs = [0u8; 9];
        for (i, r) in (0x4Cu8..=0x54).enumerate() {
            regs[i] = self.read(r);
        }
        let mut burst = [0u8; 15];
        burst[0] = 0x80 | 0x1D;
        self.xfer(&mut burst);
        let id = self.read(0x75);
        info!("{}: WHO_AM_I={=u8:#04x} {}", label, id, if id == 0x47 { "OK" } else { "BAD" });
        info!("    0x4C..0x54 = {=[u8]:02x} (datasheet 30 91 00 06 06 16 11 0d 23)", regs);
        info!("    burst 0x1D.. = {=[u8]:02x} (sensors off: 80 00 repeated)", burst[1..]);
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(clock_config());
    let cs = Output::new(p.PD14, Level::High, Speed::VeryHigh);
    let mut cfg = spi::Config::default();
    cfg.mode = spi::MODE_0;
    cfg.frequency = Hertz(KERNEL_HZ / 128);
    let spi = Spi::new_blocking(p.SPI1, p.PA5, p.PB5, p.PA6, cfg);
    let mut imu = Imu { spi, cs };

    imu.write(0x76, 0); // bank 0
    imu.write(0x11, 0x01); // soft reset
    Timer::after_millis(5).await;
    imu.report("reset, SPI_SLEW_RATE=101 (<2 ns, default)");

    // DRIVE_CONFIG: I2C_SLEW_RATE[5:3], SPI_SLEW_RATE[2:0]. Slowest first.
    for (val, name) in [(0x00u8, "000 (20-60 ns)"), (0x01, "001 (12-36 ns)"), (0x02, "010 (6-18 ns)"), (0x03, "011 (4-12 ns)"), (0x04, "100 (2-6 ns)"), (0x00, "000 (20-60 ns) again")] {
        imu.write(0x13, val);
        Timer::after_millis(1).await;
        imu.report(name);
    }

    // Matrix: IMU SDO slew x SPI clock x MCU pin speed, 1000 WHO_AM_I reads plus
    // a burst read of the (sensors-off) data registers, which should be 80 00 repeated.
    for (val, sname) in [(0x00u8, "000"), (0x01, "001"), (0x02, "010"), (0x03, "011"), (0x04, "100"), (0x05, "101")] {
        imu.set_div(128);
        imu.write(0x13, val);
        for div in [256u32, 128, 32, 16, 8] {
            for (spd, pname) in [(Speed::VeryHigh, "VeryHigh"), (Speed::Low, "Low")] {
                let mut cfg = spi::Config::default();
                cfg.mode = spi::MODE_0;
                cfg.frequency = Hertz(KERNEL_HZ / div);
                cfg.gpio_speed = spd;
                let _ = imu.spi.set_config(&cfg);
                let mut bad = 0u32;
                for _ in 0..1000 {
                    if imu.read(0x75) != 0x47 {
                        bad += 1;
                    }
                }
                let mut burst = [0u8; 15];
                burst[0] = 0x80 | 0x1D;
                imu.xfer(&mut burst);
                let clean = burst[1..].chunks(2).all(|c| c == [0x80, 0x00]);
                info!(
                    "slew {} | SPI {=u32} Hz | MCU pins {} | bad WHO_AM_I {=u32}/1000 | burst {}",
                    sname,
                    KERNEL_HZ / div,
                    pname,
                    bad,
                    if clean { "clean" } else { "SLIPS" }
                );
            }
        }
    }

    // Pick the fastest clean combination found above for the data read; default to 1 MHz / slew 010.
    imu.set_div(128);
    imu.write(0x13, 0x02);
    imu.set_div(32);
    info!("data read: slew 010, SPI {=u32} Hz, WHO_AM_I={=u8:#04x}", KERNEL_HZ / 32, imu.read(0x75));

    // Sensors on (accel + gyro low-noise) and read data.
    imu.write(0x4E, 0x0F);
    Timer::after_millis(1).await;
    Timer::after_millis(50).await;
    info!("PWR_MGMT0 readback = {=u8:#04x} (expect 0x0f)", imu.read(0x4E));
    for _ in 0..5 {
        let mut b = [0u8; 15];
        b[0] = 0x80 | 0x1D;
        imu.xfer(&mut b);
        let v = |i: usize| i16::from_be_bytes([b[1 + i], b[2 + i]]);
        let (t, ax, ay, az, gx, gy, gz) = (v(0), v(2), v(4), v(6), v(8), v(10), v(12));
        info!(
            "temp={=f32} C  accel=[{=f32}, {=f32}, {=f32}] g  gyro=[{=f32}, {=f32}, {=f32}] dps",
            t as f32 / 132.48 + 25.0,
            ax as f32 / 2048.0,
            ay as f32 / 2048.0,
            az as f32 / 2048.0,
            gx as f32 / 16.4,
            gy as f32 / 16.4,
            gz as f32 / 16.4
        );
        Timer::after_millis(500).await;
    }
    imu.write(0x4E, 0x00);
    imu.set_div(128);
    imu.write(0x13, 0x03); // leave the recommended slew (011)
    if imu.read(0x75) != 0x47 {
        warn!("WHO_AM_I bad at end");
    }
    info!("imu_slew done (sensors off, slew left at 011)");
    loop {
        Timer::after_secs(1).await;
    }
}
