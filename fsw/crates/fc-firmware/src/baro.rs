//! Barometer path (FW-1 WP6b): the BMP388 breakout on I2C1, shared with the
//! compass.
//!
//! The chip runs in normal mode at 50 Hz with its IIR filter on. The task
//! polls it at 100 Hz and publishes a `BaroSample` each time pressure and
//! temperature are both new. Runs on the thread-mode executor.
//!
//! `t_us` is the time of the poll that found the sample: up to 10 ms after the
//! conversion ended, inside ICD-001's 10 ms budget for `BaroSample`. The IIR
//! filter adds its own group delay on top (a design quantity, not transport).
//!
//! If no new sample arrives for [`STALE`] the task publishes an invalid
//! sample; if the chip stays silent or the bus keeps failing, it resets and
//! configures the chip again.
//!
//! Bench checks (FW-1 "Done when" item 4): still on a desk, `pressure_pa`
//! within ±100 Pa of the local weather station's *station* pressure (not the
//! sea-level number); lifting the board 1 m lowers it by about 12 Pa.

use crate::board::I2c1Device;
use crate::memory;
use crate::BUS;
use defmt::{error, info, warn};
use embassy_time::{Delay, Duration, Instant, Ticker, Timer};
use fc_drivers::bmp388::{self, Bmp388, BUF_LEN};
use fc_msgs::BaroSample;

/// Poll period: twice the chip's ODR.
const POLL: Duration = Duration::from_millis(10);
/// No new sample for this long (5 chip periods): publish an invalid sample.
const STALE: Duration = Duration::from_millis(100);
/// After this many stale periods or I2C errors in a row, configure the chip again.
const REINIT_AFTER: u32 = 4;

#[embassy_executor::task]
pub async fn baro_task(i2c: I2c1Device) {
    let buf = memory::dma_buffer!([u8; BUF_LEN] = [0; BUF_LEN]);
    let mut baro = Bmp388::new(i2c, buf);
    let mut stats = Stats::default();

    'init: loop {
        match baro.init(&mut Delay).await {
            Ok(()) => info!("baro: BMP388 up, {} Hz, pressure x8, IIR 3", bmp388::ODR_HZ),
            Err(e) => {
                error!("baro: init failed: {}", defmt::Debug2Format(&e));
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
            match baro.poll().await {
                Ok(Some(raw)) => {
                    let sample = bmp388::to_sample(&raw, baro.calib(), now.as_micros());
                    BUS.baro.publish(sample);
                    stats.record(&sample);
                    last_new = now;
                    failures = 0;
                }
                Ok(None) => {
                    if now - last_new >= STALE {
                        stats.stale += 1;
                        failures += 1;
                        BUS.baro.publish(invalid(now.as_micros()));
                        last_new = now;
                    }
                }
                Err(_) => {
                    stats.i2c_errors += 1;
                    failures += 1;
                }
            }
            if failures >= REINIT_AFTER {
                warn!("baro: no data from the BMP388, configuring again");
                continue 'init;
            }
            if now - stats.since >= Duration::from_secs(1) {
                stats.log();
                stats = Stats::default();
            }
        }
    }
}

fn invalid(t_us: u64) -> BaroSample {
    BaroSample {
        t_us,
        valid: false,
        ..Default::default()
    }
}

/// Once-a-second health summary.
struct Stats {
    since: Instant,
    samples: u32,
    invalid: u32,
    stale: u32,
    i2c_errors: u32,
    last: BaroSample,
}

impl Default for Stats {
    fn default() -> Self {
        Self {
            since: Instant::now(),
            samples: 0,
            invalid: 0,
            stale: 0,
            i2c_errors: 0,
            last: BaroSample::default(),
        }
    }
}

impl Stats {
    fn record(&mut self, s: &BaroSample) {
        self.samples += 1;
        self.invalid += u32::from(!s.valid);
        self.last = *s;
    }

    fn log(&self) {
        info!(
            "baro: {} samples, {} invalid, {} stale, {} I2C errors, {} Pa, {} C",
            self.samples,
            self.invalid,
            self.stale,
            self.i2c_errors,
            self.last.pressure_pa,
            self.last.temp_c
        );
    }
}
