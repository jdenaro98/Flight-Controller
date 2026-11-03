//! Bosch BMP388 barometer over I2C (FW-1 WP6b). On the bench it is an
//! Adafruit-style breakout at 0x77 (SDO pulled high), sharing I2C1 with the
//! QMC5883L compass.
//!
//! Setup: normal mode, ODR 50 Hz, pressure oversampling ×8, temperature ×1,
//! IIR filter coefficient 3 (Bosch's "drone" setting, revisit with real data).
//! One conversion takes about 19 ms at these oversampling rates, which is why
//! 50 Hz is the fastest ODR they allow.
//!
//! The board polls [`Bmp388::poll`] at twice the ODR and publishes only when
//! both pressure and temperature are new, so each sample is published once.
//!
//! The factory calibration (`NVM_PAR_*`) is read once at init and turned into
//! the floating-point coefficients of the datasheet's compensation formulas;
//! [`Calib::compensate`] applies them. Pure functions, host-tested.
//!
//! Every I2C transfer goes through a caller-supplied buffer, because on the
//! STM32H7 the I2C DMA can't reach the stack (DTCM).
//!
//! Register map, settings and formulas: BMP388 datasheet BST-BMP388-DS001
//! (rev 1.7), sections 3.4-3.11, 4 and 9.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;
use fc_msgs::{BaroSample, TimeUs};

/// 7-bit address with SDO high (the breakout's default). 0x76 with SDO to GND.
pub const ADDR: u8 = 0x77;

pub mod reg {
    pub const CHIP_ID: u8 = 0x00;
    pub const ERR_REG: u8 = 0x02;
    /// STATUS, then pressure (3 bytes) and temperature (3 bytes): 0x03-0x09.
    pub const STATUS: u8 = 0x03;
    pub const PWR_CTRL: u8 = 0x1B;
    pub const OSR: u8 = 0x1C;
    pub const ODR: u8 = 0x1D;
    pub const CONFIG: u8 = 0x1F;
    /// First of the 21 calibration bytes, 0x31-0x45.
    pub const NVM_PAR_T1: u8 = 0x31;
    pub const CMD: u8 = 0x7E;
}

/// `STATUS` bits.
pub mod status {
    pub const CMD_RDY: u8 = 0x10;
    pub const DRDY_PRESS: u8 = 0x20;
    pub const DRDY_TEMP: u8 = 0x40;
}

/// `ERR_REG` bits.
pub mod err {
    pub const FATAL: u8 = 0x01;
    pub const CMD: u8 = 0x02;
    /// The OSR/ODR combination doesn't fit in one ODR period.
    pub const CONF: u8 = 0x04;
}

pub const CHIP_ID_VALUE: u8 = 0x50;
/// `CMD` soft reset.
pub const SOFT_RESET: u8 = 0xB6;

/// Register values written by [`Bmp388::init`], in order, while the chip is
/// still in sleep mode after the reset. Each is read back and checked.
pub const CONFIG: [(u8, u8); 3] = [
    // osr_t ×1 (000), osr_p ×8 (011).
    (reg::OSR, 0b000_011),
    // odr_sel 0x02: 200 Hz / 2^2 = 50 Hz.
    (reg::ODR, 0x02),
    // iir_filter 010: coefficient 3.
    (reg::CONFIG, 0b010 << 1),
];
/// `PWR_CTRL`: press_en | temp_en | normal mode (11). Written last.
pub const PWR_CTRL_NORMAL: u8 = 0b11_0011;
/// Sample rate set by [`CONFIG`].
pub const ODR_HZ: u32 = 50;

/// The raw value the chip reports before its first conversion.
pub const NO_DATA: u32 = 0x80_0000;

/// Bytes the driver's buffer must hold: register address + 21 calibration bytes.
pub const BUF_LEN: usize = 22;
const CALIB_LEN: usize = 21;
const SAMPLE_LEN: usize = 7;

/// Pressure the sample must fall in to be valid, Pa: the chip's 300-1250 hPa range.
pub const PRESSURE_RANGE_PA: core::ops::RangeInclusive<f32> = 30_000.0..=125_000.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    I2c(E),
    /// The chip didn't answer with the BMP388 ID: wiring, address, or a BMP390 (0x60).
    ChipId(u8),
    /// A configuration register didn't keep the value written to it.
    Readback {
        reg: u8,
        wrote: u8,
        read: u8,
    },
    /// The chip flagged an error (`ERR_REG`) after configuration.
    Config(u8),
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::I2c(e)
    }
}

/// Factory calibration as stored in NVM (datasheet table 23).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct NvmPar {
    pub t1: u16,
    pub t2: u16,
    pub t3: i8,
    pub p1: i16,
    pub p2: i16,
    pub p3: i8,
    pub p4: i8,
    pub p5: u16,
    pub p6: u16,
    pub p7: i8,
    pub p8: i8,
    pub p9: i16,
    pub p10: i8,
    pub p11: i8,
}

impl NvmPar {
    /// Decode the 21 bytes read from 0x31 (little-endian words).
    pub fn from_bytes(b: &[u8; CALIB_LEN]) -> NvmPar {
        let u16le = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
        let i16le = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]);
        let i8_ = |i: usize| b[i] as i8;
        NvmPar {
            t1: u16le(0),
            t2: u16le(2),
            t3: i8_(4),
            p1: i16le(5),
            p2: i16le(7),
            p3: i8_(9),
            p4: i8_(10),
            p5: u16le(11),
            p6: u16le(13),
            p7: i8_(15),
            p8: i8_(16),
            p9: i16le(17),
            p10: i8_(19),
            p11: i8_(20),
        }
    }
}

/// Compensation coefficients, scaled as in datasheet section 9.1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Calib {
    pub t1: f32,
    pub t2: f32,
    pub t3: f32,
    pub p1: f32,
    pub p2: f32,
    pub p3: f32,
    pub p4: f32,
    pub p5: f32,
    pub p6: f32,
    pub p7: f32,
    pub p8: f32,
    pub p9: f32,
    pub p10: f32,
    pub p11: f32,
}

/// 2^n as f32, for the datasheet's power-of-two scale factors (n may be negative).
fn pow2(n: i32) -> f32 {
    f32::from_bits(((127 + n) as u32) << 23)
}

impl Calib {
    pub fn new(n: &NvmPar) -> Calib {
        Calib {
            t1: n.t1 as f32 / pow2(-8),
            t2: n.t2 as f32 / pow2(30),
            t3: n.t3 as f32 / pow2(48),
            p1: (n.p1 as f32 - pow2(14)) / pow2(20),
            p2: (n.p2 as f32 - pow2(14)) / pow2(29),
            p3: n.p3 as f32 / pow2(32),
            p4: n.p4 as f32 / pow2(37),
            p5: n.p5 as f32 / pow2(-3),
            p6: n.p6 as f32 / pow2(6),
            p7: n.p7 as f32 / pow2(8),
            p8: n.p8 as f32 / pow2(15),
            p9: n.p9 as f32 / pow2(48),
            p10: n.p10 as f32 / pow2(48),
            p11: n.p11 as f32 / pow2(65),
        }
    }

    /// Compensated temperature, °C (datasheet 9.2).
    pub fn temperature(&self, ut: u32) -> f32 {
        let d1 = ut as f32 - self.t1;
        let d2 = d1 * self.t2;
        d2 + d1 * d1 * self.t3
    }

    /// Compensated pressure, Pa, given the temperature from
    /// [`Calib::temperature`] (datasheet 9.3).
    pub fn pressure(&self, up: u32, t: f32) -> f32 {
        let up = up as f32;
        let t2 = t * t;
        let t3 = t2 * t;
        let out1 = self.p5 + self.p6 * t + self.p7 * t2 + self.p8 * t3;
        let out2 = up * (self.p1 + self.p2 * t + self.p3 * t2 + self.p4 * t3);
        let up2 = up * up;
        let up3 = up2 * up;
        let out3 = up2 * (self.p9 + self.p10 * t) + up3 * self.p11;
        out1 + out2 + out3
    }

    /// (pressure Pa, temperature °C).
    pub fn compensate(&self, up: u32, ut: u32) -> (f32, f32) {
        let t = self.temperature(ut);
        (self.pressure(up, t), t)
    }
}

/// One sample as the chip reports it: 24-bit pressure and temperature, plus
/// the status byte read in the same burst.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Raw {
    pub pressure: u32,
    pub temperature: u32,
    pub status: u8,
}

impl Raw {
    /// Decode STATUS..DATA_5 (7 bytes from 0x03).
    pub fn from_bytes(b: &[u8; SAMPLE_LEN]) -> Raw {
        let u24 = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], 0]);
        Raw {
            status: b[0],
            pressure: u24(1),
            temperature: u24(4),
        }
    }

    /// Both pressure and temperature are new since the last read.
    pub fn is_new(&self) -> bool {
        let both = status::DRDY_PRESS | status::DRDY_TEMP;
        self.status & both == both
    }
}

pub struct Bmp388<'b, I> {
    i2c: I,
    buf: &'b mut [u8; BUF_LEN],
    calib: Calib,
}

impl<'b, I: I2c> Bmp388<'b, I> {
    /// `buf` must be reachable by the I2C's DMA.
    pub fn new(i2c: I, buf: &'b mut [u8; BUF_LEN]) -> Self {
        Self {
            i2c,
            buf,
            calib: Calib::default(),
        }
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

    /// Check the chip ID, reset, read the calibration and start normal mode.
    /// The first sample is ready about 20 ms later.
    pub async fn init(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<I::Error>> {
        let id = self.read_u8(reg::CHIP_ID).await?;
        if id != CHIP_ID_VALUE {
            return Err(Error::ChipId(id));
        }
        self.write(reg::CMD, SOFT_RESET).await?;
        delay.delay_ms(5).await; // datasheet: 2 ms start-up after reset

        self.read(reg::NVM_PAR_T1, CALIB_LEN).await?;
        let mut b = [0u8; CALIB_LEN];
        b.copy_from_slice(&self.buf[1..=CALIB_LEN]);
        self.calib = Calib::new(&NvmPar::from_bytes(&b));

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
        self.write(reg::PWR_CTRL, PWR_CTRL_NORMAL).await?;
        let e = self.read_u8(reg::ERR_REG).await?;
        if e & (err::FATAL | err::CMD | err::CONF) != 0 {
            return Err(Error::Config(e));
        }
        // An OSR/ODR mix that doesn't fit makes the chip drop back to sleep.
        let got = self.read_u8(reg::PWR_CTRL).await?;
        if got != PWR_CTRL_NORMAL {
            return Err(Error::Readback {
                reg: reg::PWR_CTRL,
                wrote: PWR_CTRL_NORMAL,
                read: got,
            });
        }
        Ok(())
    }

    /// The coefficients read by the last successful [`Bmp388::init`].
    pub fn calib(&self) -> &Calib {
        &self.calib
    }

    /// Read status and data in one burst. `Ok(None)` if pressure and
    /// temperature aren't both new since the last sample.
    pub async fn poll(&mut self) -> Result<Option<Raw>, I::Error> {
        self.read(reg::STATUS, SAMPLE_LEN).await?;
        let mut b = [0u8; SAMPLE_LEN];
        b.copy_from_slice(&self.buf[1..=SAMPLE_LEN]);
        let raw = Raw::from_bytes(&b);
        Ok(raw.is_new().then_some(raw))
    }
}

/// Turn a raw sample into an ICD-001 `BaroSample`.
///
/// Invalid if the chip hasn't converted yet (raw 0x800000) or the result is
/// outside the chip's 300-1250 hPa range, which means bad calibration or a
/// corrupted read.
pub fn to_sample(raw: &Raw, calib: &Calib, t_us: TimeUs) -> BaroSample {
    let (pressure_pa, temp_c) = calib.compensate(raw.pressure, raw.temperature);
    let no_data = raw.pressure == NO_DATA || raw.temperature == NO_DATA;
    let in_range = PRESSURE_RANGE_PA.contains(&pressure_pa) && (-40.0..=85.0).contains(&temp_c);
    BaroSample {
        t_us,
        pressure_pa,
        temp_c,
        valid: !no_data && in_range,
    }
}
