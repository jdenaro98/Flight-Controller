//! TDK ICM-42688-P 6-axis IMU over SPI (FW-1 WP4).
//!
//! Two modes, both ±2000 dps and ±16 g, the chip's anti-alias filter and UI
//! filter at their reset settings (AAF on; ICD-001 has the open item to
//! confirm their bandwidth):
//! - **Stage A** ([`Icm42688::init`], [`Icm42688::read_raw`], [`to_sample`]):
//!   1 kHz ODR, data-ready on INT1, one 14-byte burst read per sample.
//! - **Stage B** ([`Icm42688::init_fifo`], [`Icm42688::read_fifo`],
//!   [`decimate`]): 8 kHz ODR into the chip's FIFO (16-byte packets: header,
//!   accel, gyro, 8-bit temperature, timestamp), INT1 when 8 packets are
//!   waiting, so INT1 still runs at 1 kHz. The driver averages each group of 8
//!   into one `ImuSample` (ICD-001: 8:1 average, `t_us` at the window's
//!   midpoint) and keeps the newest packet's gyro in `gyro_raw_b`.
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
    // Stage B (FIFO).
    pub const FIFO_CONFIG: u8 = 0x16;
    /// FIFO_COUNTH; FIFO_COUNTL follows at 0x2F.
    pub const FIFO_COUNTH: u8 = 0x2E;
    pub const FIFO_DATA: u8 = 0x30;
    pub const SIGNAL_PATH_RESET: u8 = 0x4B;
    pub const INTF_CONFIG0: u8 = 0x4C;
    pub const FIFO_CONFIG1: u8 = 0x5F;
    pub const FIFO_CONFIG2: u8 = 0x60;
    pub const FIFO_CONFIG3: u8 = 0x61;
    pub const INT_CONFIG0: u8 = 0x63;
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

/// Bytes the driver's buffer must hold: address + [`MAX_FIFO_PACKETS`] FIFO
/// packets (Stage A needs only 15).
pub const BUF_LEN: usize = 1 + MAX_FIFO_PACKETS * FIFO_PACKET_LEN;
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

// ---------------------------------------------------------------------------
// Stage B: 8 kHz ODR through the FIFO, 8:1 average in the driver.

/// FIFO packet 3 (accel + gyro): header, accel x/y/z, gyro x/y/z (big-endian),
/// 8-bit temperature, 16-bit timestamp.
pub const FIFO_PACKET_LEN: usize = 16;
/// Packets averaged into one `ImuSample`: 8 kHz / 8 = 1 kHz.
pub const DECIMATION: usize = 8;
/// The most packets one [`Icm42688::read_fifo`] takes: two output samples'
/// worth, for an interrupt serviced late. More than that is an overrun.
pub const MAX_FIFO_PACKETS: usize = 2 * DECIMATION;
/// Chip sample period at 8 kHz ODR, µs (nominal; the chip's clock is ~2 % slow).
pub const FIFO_SAMPLE_US: f32 = 125.0;
/// `t_us` offset from the newest packet back to the middle of the 8-packet
/// window (ICD-001: 3.5 × 125 µs = 437.5 µs).
pub const WINDOW_MID_US: u64 = 437;

/// Register values written by [`Icm42688::init_fifo`] after the reset, in
/// order. Each is read back and checked. The FIFO is then flushed and started.
pub const CONFIG_FIFO: [(u8, u8); 12] = [
    // As Stage A: SPI slew 011 first.
    (reg::DRIVE_CONFIG, 0x03),
    // INT1 pulsed, push-pull, active high.
    (reg::INT_CONFIG, 0x03),
    // INT_ASYNC_RESET = 0, 100 µs pulse.
    (reg::INT_CONFIG1, 0x00),
    // FIFO threshold interrupt cleared by the first FIFO data byte read.
    (reg::INT_CONFIG0, 0x08),
    // FIFO_COUNT in records (packets), count and data big-endian.
    (reg::INTF_CONFIG0, 0x70),
    // ±2000 dps, ODR 8 kHz.
    (reg::GYRO_CONFIG0, 0x03),
    // ±16 g, ODR 8 kHz.
    (reg::ACCEL_CONFIG0, 0x03),
    // Resume partial reads, watermark interrupt while count >= threshold,
    // temperature + gyro + accel in each packet (packet 3).
    (reg::FIFO_CONFIG1, 0x67),
    // Watermark: 8 records.
    (reg::FIFO_CONFIG2, DECIMATION as u8),
    (reg::FIFO_CONFIG3, 0x00),
    // FIFO threshold on INT1 only.
    (reg::INT_SOURCE0, 0x04),
    // FIFO still bypassed while configuring; started after the flush.
    (reg::FIFO_CONFIG, 0x00),
];
/// `FIFO_CONFIG`: stream-to-FIFO mode.
pub const FIFO_STREAM: u8 = 0x40;
/// `SIGNAL_PATH_RESET`: flush the FIFO.
pub const FIFO_FLUSH: u8 = 0x02;

/// 8-bit FIFO temperature: °C = raw / 2.07 + 25.
pub const FIFO_TEMP_LSB_PER_C: f32 = 2.07;

/// One FIFO packet as the chip wrote it (sensor frame).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FifoPacket {
    pub header: u8,
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
    pub temp: i8,
}

impl FifoPacket {
    pub fn from_bytes(b: &[u8]) -> FifoPacket {
        let be = |i: usize| i16::from_be_bytes([b[i], b[i + 1]]);
        FifoPacket {
            header: b[0],
            accel: [be(1), be(3), be(5)],
            gyro: [be(7), be(9), be(11)],
            temp: b[13] as i8,
        }
    }

    /// A packet 3 with both sensors' data present. Header bit 7 set means
    /// the FIFO was empty; bits 6/5 say accel/gyro are in the packet; bit 4
    /// would be a 20-byte high-resolution packet. -32768 marks missing data.
    pub fn is_valid(&self) -> bool {
        self.header & 0xF0 == 0x60 && !self.accel.iter().chain(&self.gyro).any(|&v| v == i16::MIN)
    }
}

impl<'b, S: SpiDevice> Icm42688<'b, S> {
    /// Reset and configure for Stage B; INT1 then pulses at 1 kHz, each time
    /// 8 packets are waiting. Takes about 50 ms.
    pub async fn init_fifo(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<S::Error>> {
        self.write(reg::REG_BANK_SEL, 0).await?;
        self.write(reg::DEVICE_CONFIG, 0x01).await?;
        delay.delay_ms(2).await;
        self.write(reg::DRIVE_CONFIG, CONFIG_FIFO[0].1).await?;

        let id = self.read_u8(reg::WHO_AM_I).await?;
        if id != WHO_AM_I_VALUE {
            return Err(Error::WhoAmI(id));
        }

        for (r, v) in CONFIG_FIFO {
            self.write(r, v).await?;
        }
        for (r, v) in CONFIG_FIFO {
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
        delay.delay_ms(45).await;
        let got = self.read_u8(reg::PWR_MGMT0).await?;
        if got != PWR_MGMT0_LN {
            return Err(Error::Readback {
                reg: reg::PWR_MGMT0,
                wrote: PWR_MGMT0_LN,
                read: got,
            });
        }
        self.restart_fifo().await?;
        Ok(())
    }

    /// Empty the FIFO and (re)start it in stream mode, e.g. after an overrun.
    pub async fn restart_fifo(&mut self) -> Result<(), S::Error> {
        self.write(reg::FIFO_CONFIG, 0x00).await?;
        self.write(reg::SIGNAL_PATH_RESET, FIFO_FLUSH).await?;
        self.write(reg::FIFO_CONFIG, FIFO_STREAM).await
    }

    /// Packets waiting in the FIFO.
    pub async fn fifo_count(&mut self) -> Result<u16, S::Error> {
        self.read(reg::FIFO_COUNTH, 2).await?;
        Ok(u16::from_be_bytes([self.buf[1], self.buf[2]]))
    }

    /// Read `n` packets (at most [`MAX_FIFO_PACKETS`]) in one burst and decode
    /// them into `out`, oldest first.
    pub async fn read_fifo(
        &mut self,
        n: usize,
        out: &mut [FifoPacket; MAX_FIFO_PACKETS],
    ) -> Result<(), S::Error> {
        let n = n.min(MAX_FIFO_PACKETS);
        self.read(reg::FIFO_DATA, n * FIFO_PACKET_LEN).await?;
        for (i, p) in out.iter_mut().take(n).enumerate() {
            let at = 1 + i * FIFO_PACKET_LEN;
            *p = FifoPacket::from_bytes(&self.buf[at..at + FIFO_PACKET_LEN]);
        }
        Ok(())
    }
}

/// Average one group of FIFO packets (normally [`DECIMATION`]) into an
/// ICD-001 `ImuSample` in body frame.
///
/// - `gyro_b` and `accel_b`: mean of the group, rotated, bias subtracted from
///   the gyro.
/// - `gyro_raw_b`: the newest packet's gyro, rotated, bias not subtracted.
/// - `t_us`: the caller passes the window's midpoint.
/// - `clip_count`: packets in the group with any axis at full scale.
/// - `valid`: false unless every packet is a valid packet 3.
pub fn decimate(
    group: &[FifoPacket],
    r_b_s: &Mat3,
    gyro_bias_b: Vec3,
    t_us: TimeUs,
    instance: u8,
) -> ImuSample {
    let Some(newest) = group.last() else {
        return ImuSample {
            t_us,
            instance,
            ..Default::default()
        };
    };
    let mut acc = [0i32; 3];
    let mut gyr = [0i32; 3];
    let mut temp = 0i32;
    let mut clipped = 0u16;
    for p in group {
        for k in 0..3 {
            acc[k] += i32::from(p.accel[k]);
            gyr[k] += i32::from(p.gyro[k]);
        }
        temp += i32::from(p.temp);
        clipped += u16::from(
            p.accel
                .iter()
                .chain(&p.gyro)
                .any(|&v| v == i16::MAX || v == i16::MIN + 1),
        );
    }
    let n = group.len() as f32;
    let accel_s = acc.map(|v| v as f32 / n * (G0 / ACCEL_LSB_PER_G));
    let gyro_s = gyr.map(|v| v as f32 / n * (DEG_TO_RAD / GYRO_LSB_PER_DPS));
    let gyro_new_s = newest
        .gyro
        .map(|v| v as f32 * (DEG_TO_RAD / GYRO_LSB_PER_DPS));
    let gyro_mean_b = r_b_s.apply(gyro_s);
    let valid = group.iter().all(FifoPacket::is_valid);

    ImuSample {
        t_us,
        gyro_b: [
            gyro_mean_b[0] - gyro_bias_b[0],
            gyro_mean_b[1] - gyro_bias_b[1],
            gyro_mean_b[2] - gyro_bias_b[2],
        ],
        accel_b: r_b_s.apply(accel_s),
        gyro_raw_b: r_b_s.apply(gyro_new_s),
        temp_c: temp as f32 / n / FIFO_TEMP_LSB_PER_C + 25.0,
        clip_count: if valid { clipped } else { 0 },
        valid,
        instance,
    }
}
