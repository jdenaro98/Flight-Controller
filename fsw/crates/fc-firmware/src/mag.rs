//! Compass path (FW-1 WP6): the QMC5883L inside the WS-M181 GPS, on I2C1
//! shared with the BMP388.
//!
//! The chip runs continuously at 100 Hz. The task polls it at 200 Hz and
//! publishes a `MagSample` each time a new sample is ready, so the topic runs
//! at the chip's rate. Runs on the thread-mode executor: 100 Hz of small I2C
//! transfers is far from anything that could delay the IMU path.
//!
//! `t_us` is the time of the poll that found the sample, so it lags the
//! measurement by up to one poll period (5 ms) plus the chip's conversion.
//! ICD-001 allows 5 ms for `MagSample`; the estimator can treat it as a fixed
//! delay.
//!
//! If no new sample arrives for [`STALE`] the task publishes an invalid
//! sample. If the chip stays silent or the bus keeps failing (the GPS module
//! is powered separately and can drop out), it resets and configures the chip
//! again.
//!
//! Hard and soft iron are taken out with the stored calibration (`cal.mag_*`,
//! M7); without one the field is the chip's.
//!
//! Sign checks for `board::MAG_ROT` (field points north and, in the northern
//! hemisphere, down), board level, away from magnets and the USB cable:
//! - nose north: `field_b` x is the largest positive component, z positive;
//! - nose east: y negative; nose west: y positive;
//! - turning the board in yaw leaves z unchanged and |B| roughly constant.

use crate::board::I2c1Device;
use crate::memory;
use crate::BUS;
use defmt::{error, info, warn};
use embassy_time::{Delay, Duration, Instant, Ticker, Timer};
use fc_calib::Affine;
use fc_drivers::qmc5883l::{self, status, Qmc5883l, BUF_LEN};
use fc_hal::rotation::Mat3;
use fc_msgs::MagSample;

/// Poll period: twice the chip's ODR, so no sample waits more than 5 ms.
const POLL: Duration = Duration::from_millis(5);
/// No new sample for this long (5 chip periods): publish an invalid sample.
const STALE: Duration = Duration::from_millis(50);
/// After this many stale periods or I2C errors in a row, configure the chip again.
const REINIT_AFTER: u32 = 4;

#[embassy_executor::task]
pub async fn mag_task(i2c: I2c1Device, r_b_s: Mat3, cal: Affine) {
    let buf = memory::dma_buffer!([u8; BUF_LEN] = [0; BUF_LEN]);
    let mut mag = Qmc5883l::new(i2c, buf);
    let mut stats = Stats::default();

    'init: loop {
        match mag.init(&mut Delay).await {
            Ok(()) => info!("mag: QMC5883L up, {} Hz, +/-8 G", qmc5883l::ODR_HZ),
            Err(e) => {
                error!("mag: init failed: {}", defmt::Debug2Format(&e));
                Timer::after_millis(500).await;
                continue 'init;
            }
        }

        let mut ticker = Ticker::every(POLL);
        let mut last_new = Instant::now();
        let mut failures = 0u32;

        loop {
            ticker.next().await;
            let now = Instant::now();
            match mag.poll().await {
                Ok(Some(raw)) => {
                    let mut sample = qmc5883l::to_sample(&raw, &r_b_s, now.as_micros(), 0);
                    sample.field_b = cal.apply(sample.field_b);
                    BUS.mag.publish(sample);
                    stats.record(&sample, raw.status);
                    last_new = now;
                    failures = 0;
                }
                Ok(None) => {
                    if now - last_new >= STALE {
                        stats.stale += 1;
                        failures += 1;
                        BUS.mag.publish(invalid(now.as_micros()));
                        last_new = now;
                    }
                }
                Err(_) => {
                    stats.i2c_errors += 1;
                    failures += 1;
                }
            }
            if failures >= REINIT_AFTER {
                warn!("mag: no data from the QMC5883L, configuring again");
                continue 'init;
            }
            if now - stats.since >= Duration::from_secs(1) {
                stats.log();
                stats = Stats::default();
            }
        }
    }
}

fn invalid(t_us: u64) -> MagSample {
    MagSample {
        t_us,
        valid: false,
        ..Default::default()
    }
}

/// Once-a-second health summary.
struct Stats {
    since: Instant,
    samples: u32,
    /// Samples with an axis out of range (`OVL`): a magnet nearby.
    overflows: u32,
    /// Chip samples skipped because the previous wasn't read in time (`DOR`).
    skipped: u32,
    stale: u32,
    i2c_errors: u32,
    last: MagSample,
}

impl Default for Stats {
    fn default() -> Self {
        Self {
            since: Instant::now(),
            samples: 0,
            overflows: 0,
            skipped: 0,
            stale: 0,
            i2c_errors: 0,
            last: MagSample::default(),
        }
    }
}

impl Stats {
    fn record(&mut self, s: &MagSample, st: u8) {
        self.samples += 1;
        self.overflows += u32::from(st & status::OVL != 0);
        self.skipped += u32::from(st & status::DOR != 0);
        self.last = *s;
    }

    fn log(&self) {
        let f = self.last.field_b;
        info!(
            "mag: {} samples, {} overflow, {} skipped, {} stale, {} I2C errors, field_b [{} {} {}] mG",
            self.samples,
            self.overflows,
            self.skipped,
            self.stale,
            self.i2c_errors,
            f[0] * 1e3,
            f[1] * 1e3,
            f[2] * 1e3
        );
    }
}
