//! QST QMC5883L 3-axis magnetometer over I2C (FW-1 WP6). On the bench it is
//! the compass inside the Walksnail WS-M181 GPS, address 0x0D, sharing I2C1
//! with the BMP388.
//!
//! Setup: continuous mode, ODR 100 Hz, ±8 G (3000 LSB/G), oversampling 512.
//! The board polls [`Qmc5883l::poll`] faster than the ODR (200 Hz) and
//! publishes only when the chip says a new sample is ready (`DRDY`), so every
//! chip sample is published exactly once and none is read twice.
//!
//! Every I2C transfer goes through a caller-supplied buffer, because on the
//! STM32H7 the I2C DMA can't reach the stack (DTCM): the board passes a buffer
//! from its non-cacheable DMA region.
//!
//! Output is raw: hard- and soft-iron calibration is M7. Register map and
//! values: QMC5883L datasheet (QST, rev C), section 9, cross-checked on the
//! bench with `examples/qmc_raw.rs` (2026-10-30).

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;
use fc_hal::Mat3;
use fc_msgs::{MagSample, TimeUs};

/// 7-bit I2C address (fixed on this part).
pub const ADDR: u8 = 0x0D;

pub mod reg {
    /// X LSB; X, Y, Z follow as little-endian i16 up to 0x05.
    pub const DATA_X_L: u8 = 0x00;
    pub const STATUS: u8 = 0x06;
    pub const CONTROL1: u8 = 0x09;
    pub const CONTROL2: u8 = 0x0A;
    pub const SET_RESET_PERIOD: u8 = 0x0B;
    pub const CHIP_ID: u8 = 0x0D;
}

/// `STATUS` bits.
pub mod status {
    /// New data in the output registers; cleared by reading them.
    pub const DRDY: u8 = 0x01;
    /// An axis exceeded the range; that sample is not usable.
    pub const OVL: u8 = 0x02;
    /// A sample was skipped because the previous one wasn't read in time.
    pub const DOR: u8 = 0x04;
}

/// `CHIP_ID` of the QMC5883L. The QMC5883P (address 0x2C) is a different map.
pub const CHIP_ID_VALUE: u8 = 0xFF;

/// `CONTROL2` soft reset.
pub const SOFT_RST: u8 = 0x80;
/// `SET_RESET_PERIOD` value the datasheet asks for.
pub const SET_RESET_VALUE: u8 = 0x01;
/// `CONTROL1`: OSR 512 (00) | RNG ±8 G (01) | ODR 100 Hz (10) | continuous (01).
pub const CONTROL1_VALUE: u8 = 0b00_01_10_01;
/// Sample rate set by [`CONTROL1_VALUE`].
pub const ODR_HZ: u32 = 100;

/// LSB per gauss at ±8 G.
pub const LSB_PER_GAUSS: f32 = 3000.0;

/// Bytes the driver's buffer must hold: one register address plus 6 data bytes.
pub const BUF_LEN: usize = 8;
const DATA_LEN: usize = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    I2c(E),
    /// The chip at 0x0D isn't a QMC5883L: wiring, power, or a QMC5883P.
    ChipId(u8),
    /// `CONTROL1` didn't keep the value written to it.
    Readback {
        wrote: u8,
        read: u8,
    },
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::I2c(e)
    }
}

/// One sample as the chip reports it: sensor frame, LSB, plus the status byte
/// read just before it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Raw {
    pub field: [i16; 3],
    pub status: u8,
}

impl Raw {
    /// Decode DATA_X_L..DATA_Z_H (6 bytes from 0x00).
    pub fn from_bytes(b: &[u8; DATA_LEN], status: u8) -> Raw {
        let le = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]);
        Raw {
            field: [le(0), le(2), le(4)],
            status,
        }
    }
}

pub struct Qmc5883l<'b, I> {
    i2c: I,
    buf: &'b mut [u8; BUF_LEN],
}

impl<'b, I: I2c> Qmc5883l<'b, I> {
    /// `buf` must be reachable by the I2C's DMA.
    pub fn new(i2c: I, buf: &'b mut [u8; BUF_LEN]) -> Self {
        Self { i2c, buf }
    }

    async fn write(&mut self, reg: u8, val: u8) -> Result<(), I::Error> {
        self.buf[0] = reg;
        self.buf[1] = val;
        self.i2c.write(ADDR, &self.buf[..2]).await
    }

    /// Read `n` bytes starting at `reg` into `buf[1..=n]`.
    async fn read(&mut self, reg: u8, n: usize) -> Result<(), I::Error> {
        let (addr, data) = self.buf.split_at_mut(1);
        addr[0] = reg;
        self.i2c.write_read(ADDR, addr, &mut data[..n]).await
    }

    async fn read_u8(&mut self, reg: u8) -> Result<u8, I::Error> {
        self.read(reg, 1).await?;
        Ok(self.buf[1])
    }

    /// Check the chip ID, reset and configure. The first sample is ready
    /// about 10 ms later.
    pub async fn init(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<I::Error>> {
        let id = self.read_u8(reg::CHIP_ID).await?;
        if id != CHIP_ID_VALUE {
            return Err(Error::ChipId(id));
        }
        self.write(reg::CONTROL2, SOFT_RST).await?;
        delay.delay_ms(10).await;
        self.write(reg::SET_RESET_PERIOD, SET_RESET_VALUE).await?;
        self.write(reg::CONTROL1, CONTROL1_VALUE).await?;
        let got = self.read_u8(reg::CONTROL1).await?;
        if got != CONTROL1_VALUE {
            return Err(Error::Readback {
                wrote: CONTROL1_VALUE,
                read: got,
            });
        }
        Ok(())
    }

    /// Read `STATUS`; if a new sample is ready, read it too. `Ok(None)` means
    /// nothing new since the last sample.
    ///
    /// Status is read first because reading the data registers clears `DRDY`.
    pub async fn poll(&mut self) -> Result<Option<Raw>, I::Error> {
        let status = self.read_u8(reg::STATUS).await?;
        if status & status::DRDY == 0 {
            return Ok(None);
        }
        self.read(reg::DATA_X_L, DATA_LEN).await?;
        let mut b = [0u8; DATA_LEN];
        b.copy_from_slice(&self.buf[1..=DATA_LEN]);
        Ok(Some(Raw::from_bytes(&b, status)))
    }
}

/// Turn a raw sample into an ICD-001 `MagSample` in body frame, gauss.
///
/// - `r_b_s`: `R_B_S` from [`fc_hal::rotation::sensor_to_body`]. For a compass
///   on the GPS mast that is `board.mag_rot` alone (relative to the body).
///
/// An overflow (`OVL`) makes the sample invalid: at least one axis is out of
/// range, so the vector's direction is wrong too.
pub fn to_sample(raw: &Raw, r_b_s: &Mat3, t_us: TimeUs, instance: u8) -> MagSample {
    let field_s = raw.field.map(|v| v as f32 / LSB_PER_GAUSS);
    MagSample {
        t_us,
        field_b: r_b_s.apply(field_s),
        valid: raw.status & status::OVL == 0,
        instance,
    }
}
