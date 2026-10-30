//! Bring-up tool: check the ICM-42688-P on SPI1 (SCK = PA5, MISO = PA6,
//! MOSI = PB5, CS = PD14, INT1 = PD15). Soft-resets the IMU and slows its SPI
//! output edges (DRIVE_CONFIG = 0x03, see hw/nucleo-h723zg/WIRING.md), then
//! reads WHO_AM_I, enables the sensors and logs raw/converted samples, reports
//! the INT1 level, and hammers WHO_AM_I at ~1, 8 and 16 MHz counting bad reads.
//!
//! Run from this folder: `cargo run --release --example imu_whoami`

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Input, Level, Output, Pull, Speed};
use embassy_stm32::mode::Blocking;
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::Config;
use embassy_time::{block_for, Duration, Timer};
use {defmt_rtt as _, panic_probe as _};

const WHO_AM_I: u8 = 0x75;
const WHO_AM_I_ICM42688P: u8 = 0x47;
const DEVICE_CONFIG: u8 = 0x11;
const TEMP_DATA1: u8 = 0x1D;
const PWR_MGMT0: u8 = 0x4E;
const DRIVE_CONFIG: u8 = 0x13;
/// SPI_SLEW_RATE = 011 (4-12 ns). The <2 ns default double-clocks SCK on jumper wires.
const DRIVE_CONFIG_SLEW_011: u8 = 0x03;

/// SPI1 kernel clock is PLL1_Q = 130 MHz; the SPI prescaler is a power of two.
const SPI_KERNEL_HZ: u32 = 130_000_000;

/// Same clock tree as the main firmware (520 MHz, PLL1_Q = 130 MHz).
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

struct Imu<'d> {
    spi: Spi<'d, Blocking, spi::mode::Master>,
    cs: Output<'d>,
}

impl Imu<'_> {
    /// One CS-low transaction: address byte then `buf.len()` data bytes.
    fn read(&mut self, reg: u8, buf: &mut [u8]) {
        let mut tx = [0u8; 16];
        tx[0] = reg | 0x80;
        let n = buf.len() + 1;
        self.cs.set_low();
        let _ = self.spi.blocking_transfer_in_place(&mut tx[..n]);
        self.cs.set_high();
        buf.copy_from_slice(&tx[1..n]);
    }

    fn read_u8(&mut self, reg: u8) -> u8 {
        let mut b = [0u8];
        self.read(reg, &mut b);
        b[0]
    }

    fn write_u8(&mut self, reg: u8, val: u8) {
        self.cs.set_low();
        let _ = self.spi.blocking_write(&[reg & 0x7F, val]);
        self.cs.set_high();
    }

    fn set_hz(&mut self, hz: u32) {
        let mut cfg = spi::Config::default();
        cfg.mode = spi::MODE_0;
        cfg.frequency = Hertz(hz);
        let _ = self.spi.set_config(&cfg);
    }
}

fn be(b: &[u8], i: usize) -> i16 {
    i16::from_be_bytes([b[i], b[i + 1]])
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(clock_config());
    info!("imu_whoami: SPI1 SCK=PA5 MISO=PA6 MOSI=PB5 CS=PD14 INT1=PD15");

    let int1 = Input::new(p.PD15, Pull::None);
    let cs = Output::new(p.PD14, Level::High, Speed::VeryHigh);
    let mut cfg = spi::Config::default();
    cfg.mode = spi::MODE_0;
    cfg.frequency = Hertz(SPI_KERNEL_HZ / 128); // ~1.02 MHz
    let spi = Spi::new_blocking(p.SPI1, p.PA5, p.PB5, p.PA6, cfg);
    let mut imu = Imu { spi, cs };
    Timer::after_millis(10).await; // >1 ms power-up time
    // Writes are reliable even at the default slew, so fix the slew before any read.
    imu.write_u8(DEVICE_CONFIG, 0x01);
    Timer::after_millis(2).await;
    imu.write_u8(DRIVE_CONFIG, DRIVE_CONFIG_SLEW_011);

    info!("INT1 (PD15) level at boot: {}", if int1.is_high() { "high" } else { "low" });

    // Registers with known reset values, to check addressing and bit alignment.
    for (reg, reset) in [(0x4Cu8, 0x30u8), (0x4D, 0x91), (0x4E, 0x00), (0x4F, 0x06), (0x50, 0x06), (0x75, 0x47), (0x76, 0x00)] {
        let v = imu.read_u8(reg);
        info!("reg {=u8:#04x} = {=u8:#04x} (reset value {=u8:#04x}){}", reg, v, reset, if v == reset { "" } else { "  <-- differs" });
    }

    // 1. WHO_AM_I and temperature at ~1 MHz.
    for _ in 0..3 {
        let id = imu.read_u8(WHO_AM_I);
        match id {
            WHO_AM_I_ICM42688P => info!("WHO_AM_I = {=u8:#04x} (ICM-42688-P, OK)", id),
            0x00 => warn!("WHO_AM_I = 0x00: MISO stuck low or CS not asserted"),
            0xFF => warn!("WHO_AM_I = 0xFF: MISO floating/unconnected or IMU unpowered"),
            _ => warn!("WHO_AM_I = {=u8:#04x}, expected 0x47", id),
        }
        let mut t = [0u8; 2];
        imu.read(TEMP_DATA1, &mut t);
        info!("  TEMP_DATA (0x1D/0x1E) before enable = {=[u8]:#04x}", t);
        Timer::after_millis(100).await;
    }

    // 2. Soft reset, enable accel + gyro in low-noise mode, read samples.
    imu.write_u8(DEVICE_CONFIG, 0x01);
    Timer::after_millis(2).await;
    imu.write_u8(DRIVE_CONFIG, DRIVE_CONFIG_SLEW_011);
    info!("after soft reset: WHO_AM_I = {=u8:#04x}", imu.read_u8(WHO_AM_I));
    imu.write_u8(PWR_MGMT0, 0x0F);
    Timer::after_millis(50).await; // gyro needs ~30 ms to start
    info!("PWR_MGMT0 readback = {=u8:#04x} (expect 0x0f)", imu.read_u8(PWR_MGMT0));

    for _ in 0..5 {
        let mut b = [0u8; 14];
        imu.read(TEMP_DATA1, &mut b);
        let t = be(&b, 0);
        let a = [be(&b, 2), be(&b, 4), be(&b, 6)];
        let g = [be(&b, 8), be(&b, 10), be(&b, 12)];
        info!("raw temp={} accel={} gyro={}", t, a, g);
        info!(
            "  temp={=f32} C  accel=[{=f32}, {=f32}, {=f32}] g  gyro=[{=f32}, {=f32}, {=f32}] dps",
            t as f32 / 132.48 + 25.0,
            a[0] as f32 / 2048.0,
            a[1] as f32 / 2048.0,
            a[2] as f32 / 2048.0,
            g[0] as f32 / 16.4,
            g[1] as f32 / 16.4,
            g[2] as f32 / 16.4,
        );
        info!("  INT1 (PD15) level: {}", if int1.is_high() { "high" } else { "low" });
        Timer::after_secs(1).await;
    }

    // 4. Read stability vs SPI clock.
    for div in [128u32, 16, 8] {
        let hz = SPI_KERNEL_HZ / div;
        imu.set_hz(hz);
        let mut bad = 0u32;
        let mut last_bad = 0u8;
        for _ in 0..1000 {
            let id = imu.read_u8(WHO_AM_I);
            if id != WHO_AM_I_ICM42688P {
                bad += 1;
                last_bad = id;
            }
            block_for(Duration::from_micros(5));
        }
        if bad == 0 {
            info!("SPI {=u32} Hz (/{=u32}): 1000/1000 WHO_AM_I reads OK", hz, div);
        } else {
            warn!("SPI {=u32} Hz (/{=u32}): {=u32}/1000 bad reads (last {=u8:#04x})", hz, div, bad, last_bad);
        }
    }

    info!("done");
    loop {
        Timer::after_secs(1).await;
    }
}
