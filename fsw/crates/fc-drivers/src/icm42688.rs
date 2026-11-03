//! TDK ICM-42688-P 6-axis IMU over SPI (FW-1 WP4 Stage A).
//!
//! Stage A: accel and gyro at 1 kHz ODR, data-ready on INT1, one 14-byte
//! burst read per sample (temperature, accel, gyro). Ranges ±2000 dps and
//! ±16 g. The chip's anti-alias filter and UI filter stay at their reset
//! settings (AAF on); ICD-001 has the open item to confirm their bandwidth.
//!
//! Every SPI transfer goes through a caller-supplied buffer, because on the
//! STM32H7 SPI DMA can't reach the stack (DTCM): the board passes a buffer from
//! its non-cacheable DMA region.
//!
//! Register addresses and values: ICM-42688-P datasheet DS-000347 rev 1.8,
//! sections 14-15 (user bank 0).

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::SpiDevice;
use fc_hal::Mat3;
use fc_msgs::{ImuSample, TimeUs, Vec3};

pub mod reg {
    pub const DEVICE_CONFIG: u8 = 0x11;
    pub const DRIVE_CONFIG: u8 = 0x13;
    pub const INT_CONFIG: u8 = 0x14;
    pub const TEMP_DATA1: u8 = 0x1D;
    pub const PWR_MGMT0: u8 = 0x4E;
    pub const GYRO_CONFIG0: u8 = 0x4F;
    pub const ACCEL_CONFIG0: u8 = 0x50;
    pub const INT_CONFIG1: u8 = 0x64;
    pub const INT_SOURCE0: u8 = 0x65;
    pub const WHO_AM_I: u8 = 0x75;
    pub const REG_BANK_SEL: u8 = 0x76;
}

/// `WHO_AM_I` of the ICM-42688-P.
pub const WHO_AM_I_VALUE: u8 = 0x47;

/// Register values written by [`Icm42688::init`], in order after the reset.
/// Each is read back and checked.
pub const CONFIG: [(u8, u8); 6] = [
    // SPI_SLEW_RATE 011 (4-12 ns). The <2 ns reset default double-clocks SCK
    // on jumper wires (bench finding 2026-10-30, hw/nucleo-h723zg/WIRING.md).
    (reg::DRIVE_CONFIG, 0x03),
    // INT1 pulsed, push-pull, active high.
    (reg::INT_CONFIG, 0x03),
    // INT_ASYNC_RESET = 0 (the datasheet requires it for INT1 to work), 100 µs pulse.
    (reg::INT_CONFIG1, 0x00),
    // UI data ready on INT1 only.
    (reg::INT_SOURCE0, 0x08),
    // ±2000 dps, ODR 1 kHz.
    (reg::GYRO_CONFIG0, 0x06),
    // ±16 g, ODR 1 kHz.
    (reg::ACCEL_CONFIG0, 0x06),
];

/// Gyro and accel in low-noise mode, temperature sensor on.
pub const PWR_MGMT0_LN: u8 = 0x0F;

/// Bytes the driver's buffer must hold: address + 14 data bytes.
pub const BUF_LEN: usize = 16;
const BURST_LEN: usize = 14;

/// LSB per g at ±16 g.
pub const ACCEL_LSB_PER_G: f32 = 2048.0;
/// LSB per °/s at ±2000 dps.
pub const GYRO_LSB_PER_DPS: f32 = 16.4;
/// Standard gravity, m/s² (ICD-000 uses SI throughout).
pub const G0: f32 = 9.806_65;
const DEG_TO_RAD: f32 = core::f32::consts::PI / 180.0;
/// Temperature: °C = raw / 132.48 + 25.
pub const TEMP_LSB_PER_C: f32 = 132.48;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    Spi(E),
    /// No ICM-42688-P answered: wiring, power, or the SPI slew problem.
    WhoAmI(u8),
    /// A configuration register didn't keep the value written to it.
    Readback {
        reg: u8,
        wrote: u8,
        read: u8,
    },
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::Spi(e)
    }
}

/// One burst read, as the chip reports it (sensor frame, big-endian decoded).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Raw {
    pub temp: i16,
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
}

impl Raw {
    /// Decode TEMP_DATA1..GYRO_DATA_Z0 (14 bytes from 0x1D).
    pub fn from_bytes(b: &[u8; BURST_LEN]) -> Raw {
        let be = |i: usize| i16::from_be_bytes([b[i], b[i + 1]]);
        Raw {
            temp: be(0),
            accel: [be(2), be(4), be(6)],
            gyro: [be(8), be(10), be(12)],
        }
    }
}

pub struct Icm42688<'b, S> {
    spi: S,
    buf: &'b mut [u8; BUF_LEN],
}

impl<'b, S: SpiDevice> Icm42688<'b, S> {
    /// `buf` must be reachable by the SPI's DMA.
    pub fn new(spi: S, buf: &'b mut [u8; BUF_LEN]) -> Self {
        Self { spi, buf }
    }

    async fn write(&mut self, reg: u8, val: u8) -> Result<(), S::Error> {
        self.buf[0] = reg & 0x7F;
        self.buf[1] = val;
        self.spi.write(&self.buf[..2]).await
    }

    /// Read `n` bytes starting at `reg` into `buf[1..=n]`.
    async fn read(&mut self, reg: u8, n: usize) -> Result<(), S::Error> {
        self.buf[0] = reg | 0x80;
        self.buf[1..=n].fill(0);
        self.spi.transfer_in_place(&mut self.buf[..=n]).await
    }

    async fn read_u8(&mut self, reg: u8) -> Result<u8, S::Error> {
        self.read(reg, 1).await?;
        Ok(self.buf[1])
    }

    /// Reset and configure the chip; it then raises INT1 at 1 kHz.
    /// Takes about 50 ms, mostly gyro start-up.
    pub async fn init(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<S::Error>> {
        // Bank 0, then soft reset. Writes work at the default slew; reads
        // don't, so the slew is fixed before the first read.
        self.write(reg::REG_BANK_SEL, 0).await?;
        self.write(reg::DEVICE_CONFIG, 0x01).await?;
        delay.delay_ms(2).await; // datasheet: wait 1 ms after soft reset
        self.write(reg::DRIVE_CONFIG, CONFIG[0].1).await?;

        let id = self.read_u8(reg::WHO_AM_I).await?;
        if id != WHO_AM_I_VALUE {
            return Err(Error::WhoAmI(id));
        }

        for (r, v) in CONFIG {
            self.write(r, v).await?;
        }
        for (r, v) in CONFIG {
            let got = self.read_u8(r).await?;
            if got != v {
                return Err(Error::Readback {
                    reg: r,
                    wrote: v,
                    read: got,
                });
            }
        }

        self.write(reg::PWR_MGMT0, PWR_MGMT0_LN).await?;
        // No register access for 200 µs after PWR_MGMT0; gyro needs ~30 ms.
        delay.delay_ms(45).await;
        let got = self.read_u8(reg::PWR_MGMT0).await?;
        if got != PWR_MGMT0_LN {
            return Err(Error::Readback {
                reg: reg::PWR_MGMT0,
                wrote: PWR_MGMT0_LN,
                read: got,
            });
        }
        Ok(())
    }

    /// One sample: temperature, accel and gyro in a single transaction.
    pub async fn read_raw(&mut self) -> Result<Raw, S::Error> {
        self.read(reg::TEMP_DATA1, BURST_LEN).await?;
        let mut b = [0u8; BURST_LEN];
        b.copy_from_slice(&self.buf[1..=BURST_LEN]);
        Ok(Raw::from_bytes(&b))
    }
}

/// Turn a raw sample into an ICD-001 `ImuSample` in body frame.
///
/// - `r_b_s`: `R_B_S` from [`fc_hal::rotation::sensor_to_body`].
/// - `gyro_bias_b`: static bias in body frame, rad/s, subtracted from `gyro_b`
///   only (`gyro_raw_b` keeps it, so logs show what the chip said).
///
/// The chip reports -32768 for data it doesn't have (sensor off, not ready),
/// so any -32768 makes the sample invalid. A full-scale reading (±32767) on
/// any axis counts once in `clip_count`.
pub fn to_sample(
    raw: &Raw,
    r_b_s: &Mat3,
    gyro_bias_b: Vec3,
    t_us: TimeUs,
    instance: u8,
) -> ImuSample {
    let accel_s = raw.accel.map(|v| v as f32 * (G0 / ACCEL_LSB_PER_G));
    let gyro_s = raw.gyro.map(|v| v as f32 * (DEG_TO_RAD / GYRO_LSB_PER_DPS));
    let accel_b = r_b_s.apply(accel_s);
    let gyro_raw_b = r_b_s.apply(gyro_s);
    let gyro_b = [
        gyro_raw_b[0] - gyro_bias_b[0],
        gyro_raw_b[1] - gyro_bias_b[1],
        gyro_raw_b[2] - gyro_bias_b[2],
    ];

    let invalid = raw.accel.iter().chain(&raw.gyro).any(|&v| v == i16::MIN);
    let clipped = raw
        .accel
        .iter()
        .chain(&raw.gyro)
        .any(|&v| v == i16::MAX || v == i16::MIN + 1);

    ImuSample {
        t_us,
        gyro_b,
        // The chip measures specific force: +1 g along its z when lying flat,
        // face up. In FRD body frame that becomes -g on z, as ICD-001 wants.
        accel_b,
        gyro_raw_b,
        temp_c: raw.temp as f32 / TEMP_LSB_PER_C + 25.0,
        clip_count: u16::from(clipped && !invalid),
        valid: !invalid,
        instance,
    }
}
