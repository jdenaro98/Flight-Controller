//! IMU path (FW-1 WP4 Stage A): ICM-42688-P on SPI1, data-ready on INT1.
//!
//! Runs on the IMU executor (interrupt mode, `prio::IMU_EXECUTOR`). Each INT1
//! rising edge wakes the task, which timestamps the sample, reads it in one
//! DMA burst and publishes an `ImuSample` on the bus.
//!
//! `t_us` is taken when the task wakes after the edge, a few µs after the
//! actual sample. WP8 measures that delay; capturing the time inside the EXTI
//! interrupt itself is the upgrade if it turns out to matter.
//!
//! For the first second the board must sit still: the static gyro bias is
//! measured then, and samples are published with `valid = false` until it is
//! known.

use crate::board::{self, ImuBus};
use crate::memory;
use crate::BUS;
use defmt::{error, info, warn};
use embassy_time::{with_timeout, Delay, Duration, Instant, Timer};
use embedded_hal_bus::spi::ExclusiveDevice;
use fc_drivers::gyro_bias::GyroBias;
use fc_drivers::icm42688::{self, Icm42688, BUF_LEN};
use fc_hal::rotation::sensor_to_body;

/// No INT1 edge for this long means the chip stopped (3 missed samples).
const INT_TIMEOUT: Duration = Duration::from_millis(3);
/// After this many timeouts in a row, reset and reconfigure the chip.
const REINIT_AFTER: u32 = 10;
/// Bias: 1 s of samples, restart if any axis moves more than ~1.7 °/s peak to peak.
const BIAS_SAMPLES: u32 = 1000;
const BIAS_MAX_SPREAD_RADPS: f32 = 0.03;

#[embassy_executor::task]
pub async fn imu_task(bus: ImuBus) {
    let ImuBus { spi, cs, mut int1 } = bus;
    let buf = memory::dma_buffer!([u8; BUF_LEN] = [0; BUF_LEN]);
    let dev = defmt::unwrap!(ExclusiveDevice::new_no_delay(spi, cs));
    let mut imu = Icm42688::new(dev, buf);
    let r_b_s = sensor_to_body(board::ROT_B_BRD, board::IMU_ROT);

    let mut bias = GyroBias::new(BIAS_SAMPLES, BIAS_MAX_SPREAD_RADPS);
    let mut stats = Stats::default();

    'init: loop {
        match imu.init(&mut Delay).await {
            Ok(()) => info!("imu: ICM-42688-P up, 1 kHz, keep still for bias"),
            Err(e) => {
                error!("imu: init failed: {}", defmt::Debug2Format(&e));
                Timer::after_millis(500).await;
                continue 'init;
            }
        }
        let mut timeouts = 0u32;
        let mut last_t: Option<u64> = None;

        loop {
            if with_timeout(INT_TIMEOUT, int1.wait_for_rising_edge())
                .await
                .is_err()
            {
                stats.timeouts += 1;
                timeouts += 1;
                BUS.imu.publish(invalid(Instant::now().as_micros()));
                if timeouts >= REINIT_AFTER {
                    warn!("imu: INT1 silent for {} periods, re-initialising", timeouts);
                    continue 'init;
                }
                continue;
            }
            timeouts = 0;
            let t_us = Instant::now().as_micros();

            let mut sample = match imu.read_raw().await {
                Ok(raw) => {
                    icm42688::to_sample(&raw, &r_b_s, bias.bias().unwrap_or([0.0; 3]), t_us, 0)
                }
                Err(_) => {
                    stats.spi_errors += 1;
                    invalid(t_us)
                }
            };

            if bias.bias().is_none() && sample.valid {
                if let Some(b) = bias.add(sample.gyro_raw_b) {
                    info!(
                        "imu: gyro bias [{} {} {}] mrad/s after {} restarts",
                        b[0] * 1e3,
                        b[1] * 1e3,
                        b[2] * 1e3,
                        bias.restarts()
                    );
                }
                sample.gyro_b = sample.gyro_raw_b;
                sample.valid = false; // not bias-corrected yet
            }

            BUS.imu.publish(sample);

            let done_us = Instant::now().as_micros();
            stats.record(t_us, last_t, done_us, &sample);
            last_t = Some(t_us);
            if stats.samples == 1000 {
                stats.log();
                stats = Stats::default();
            }
        }
    }
}

fn invalid(t_us: u64) -> fc_msgs::ImuSample {
    fc_msgs::ImuSample {
        t_us,
        valid: false,
        ..Default::default()
    }
}

/// Once-a-second health and timing summary (early WP8 numbers).
#[derive(Default)]
struct Stats {
    samples: u32,
    invalid: u32,
    clipped: u32,
    timeouts: u32,
    spi_errors: u32,
    /// Largest change in period from one sample to the next, µs. Not the
    /// distance from 1000 µs: the chip's clock is a few % off the MCU's, a
    /// steady offset (logged as the mean period), not jitter.
    worst_jitter_us: u64,
    prev_period_us: Option<u64>,
    first_t_us: Option<u64>,
    last_t_us: u64,
    /// Largest wake-to-published time, µs.
    worst_latency_us: u64,
}

impl Stats {
    fn record(&mut self, t_us: u64, last_t: Option<u64>, done_us: u64, s: &fc_msgs::ImuSample) {
        self.samples += 1;
        self.invalid += u32::from(!s.valid);
        self.clipped += u32::from(s.clip_count);
        if let Some(prev) = last_t {
            let period = t_us - prev;
            if let Some(pp) = self.prev_period_us {
                self.worst_jitter_us = self.worst_jitter_us.max(period.abs_diff(pp));
            }
            self.prev_period_us = Some(period);
        }
        self.first_t_us.get_or_insert(t_us);
        self.last_t_us = t_us;
        self.worst_latency_us = self.worst_latency_us.max(done_us - t_us);
    }

    fn log(&self) {
        let span = self.last_t_us - self.first_t_us.unwrap_or(self.last_t_us);
        let mean_period_us = span as f32 / (self.samples.max(2) - 1) as f32;
        info!(
            "imu: 1000 samples, period {} us, {} invalid, {} clipped, {} INT timeouts, {} SPI errors, jitter {} us, read+publish {} us",
            mean_period_us,
            self.invalid,
            self.clipped,
            self.timeouts,
            self.spi_errors,
            self.worst_jitter_us,
            self.worst_latency_us
        );
    }
}
