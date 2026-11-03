//! IMU path (FW-1 WP4 Stage A): ICM-42688-P on SPI1, data-ready on INT1.
//!
//! Runs on the IMU executor (interrupt mode, `prio::IMU_EXECUTOR`). Each INT1
//! rising edge wakes the task, which reads the sample in one DMA burst and
//! publishes an `ImuSample` on the bus.
//!
//! `t_us` is the time of the INT1 edge (FW-1 WP8): the EXTI interrupt stamps
//! the edge with the cycle counter (`timing::ImuEdgeStamp`), and the task
//! subtracts the edge-to-wake delay from its wake time. If the stamp is
//! missing (it shouldn't be), the wake time is used and counted.
//!
//! WP8 timing, all from the cycle counter and logged once a second, with a
//! run-long summary every 10 s:
//! - period and period jitter between INT1 edges (the chip's clock as the MCU
//!   sees it, plus interrupt latency),
//! - edge → task wake and edge → published latency (ICD-001: ≤ 250 µs),
//! - gaps: chip samples that never raised INT1 or were never read.
//!
//! For the first second the board must sit still: the static gyro bias is
//! measured then, and samples are published with `valid = false` until it is
//! known.

use crate::board::{self, ImuBus};
use crate::memory;
use crate::timing;
use crate::BUS;
use defmt::{error, info, warn};
use embassy_time::{with_timeout, Delay, Duration, Instant, Timer};
use embedded_hal_bus::spi::ExclusiveDevice;
use fc_drivers::gyro_bias::GyroBias;
use fc_drivers::icm42688::{self, Icm42688, BUF_LEN};
use fc_hal::rotation::sensor_to_body;
use fc_platform::timing::{cycles_to_us, Periods, Window};

/// No INT1 edge for this long means the chip stopped (3 missed samples).
const INT_TIMEOUT: Duration = Duration::from_millis(3);
/// After this many timeouts in a row, reset and reconfigure the chip.
const REINIT_AFTER: u32 = 10;
/// Bias: 1 s of samples, restart if any axis moves more than ~1.7 °/s peak to peak.
const BIAS_SAMPLES: u32 = 1000;
const BIAS_MAX_SPREAD_RADPS: f32 = 0.03;
/// An edge-to-edge period longer than this means at least one chip sample
/// was lost (nominal ~1.02 ms with the ICM's clock).
const GAP_CYCLES: u32 = timing::CPU_HZ / 1000 * 3 / 2;
/// Nominal chip period in cycles, for counting how many samples a gap lost.
const NOMINAL_CYCLES: u32 = timing::CPU_HZ / 1000;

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
        stats.periods.restart();
        let (mut last_seq, _) = timing::imu_edge();

        loop {
            if with_timeout(INT_TIMEOUT, int1.wait_for_rising_edge())
                .await
                .is_err()
            {
                stats.timeouts += 1;
                stats.periods.restart();
                timeouts += 1;
                BUS.imu.publish(invalid(Instant::now().as_micros()));
                if timeouts >= REINIT_AFTER {
                    warn!("imu: INT1 silent for {} periods, re-initialising", timeouts);
                    continue 'init;
                }
                continue;
            }
            timeouts = 0;
            let wake = timing::now();
            let wake_us = Instant::now().as_micros();
            let (seq, edge) = timing::imu_edge();
            let edge = if seq != last_seq {
                last_seq = seq;
                stats.edge(edge, wake);
                Some(edge)
            } else {
                stats.no_stamp += 1;
                None
            };
            let t_us = match edge {
                Some(e) => wake_us - u64::from(timing::cycles_to_us(wake.wrapping_sub(e))),
                None => wake_us,
            };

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

            let done = timing::now();
            stats.record(edge.map(|e| done.wrapping_sub(e)), &sample);
            if stats.samples == 1000 {
                stats.log();
                stats.next_window();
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

/// Once-a-second health and timing summary, plus run-long worst cases.
#[derive(Default)]
struct Stats {
    samples: u32,
    invalid: u32,
    clipped: u32,
    timeouts: u32,
    spi_errors: u32,
    /// Wakes with no fresh edge stamp (should stay 0).
    no_stamp: u32,
    /// Chip samples lost: from edge-to-edge periods over [`GAP_CYCLES`].
    gaps: u32,
    periods: Periods,
    /// INT1 edge → task running, cycles.
    wake_latency: Window,
    /// INT1 edge → `ImuSample` published, cycles (ICD-001 transport delay).
    publish_latency: Window,
    run: RunTotals,
}

/// Since boot, logged every 10 s; the WP8 10-minute numbers come from here.
#[derive(Default)]
struct RunTotals {
    windows: u32,
    samples: u64,
    gaps: u32,
    timeouts: u32,
    no_stamp: u32,
    period: Window,
    worst_step: u32,
    wake_latency: Window,
    publish_latency: Window,
}

impl Stats {
    fn edge(&mut self, edge: u32, wake: u32) {
        self.periods.event(edge);
        if let Some(p) = self.periods.last_period() {
            if p > GAP_CYCLES {
                self.gaps += (p + NOMINAL_CYCLES / 2) / NOMINAL_CYCLES - 1;
            }
        }
        self.wake_latency.add(wake.wrapping_sub(edge));
    }

    fn record(&mut self, publish_latency: Option<u32>, s: &fc_msgs::ImuSample) {
        self.samples += 1;
        self.invalid += u32::from(!s.valid);
        self.clipped += u32::from(s.clip_count);
        if let Some(l) = publish_latency {
            self.publish_latency.add(l);
        }
    }

    fn next_window(&mut self) {
        let r = &mut self.run;
        r.windows += 1;
        r.samples += u64::from(self.samples);
        r.gaps += self.gaps;
        r.timeouts += self.timeouts;
        r.no_stamp += self.no_stamp;
        r.period.merge(&self.periods.period);
        r.worst_step = r.worst_step.max(self.periods.worst_step);
        r.wake_latency.merge(&self.wake_latency);
        r.publish_latency.merge(&self.publish_latency);
        if r.windows.is_multiple_of(10) {
            self.log_run();
        }

        self.samples = 0;
        self.invalid = 0;
        self.clipped = 0;
        self.timeouts = 0;
        self.spi_errors = 0;
        self.no_stamp = 0;
        self.gaps = 0;
        self.periods.new_window();
        self.wake_latency = Window::default();
        self.publish_latency = Window::default();
    }

    fn log(&self) {
        let us = |c: u32| cycles_to_us(c, timing::CPU_HZ);
        let p = &self.periods.period;
        info!(
            "imu: 1000 samples, period {} us ({}..{}), jitter {} us, edge->wake {}/{} us, edge->publish {}/{} us (mean/max), {} gaps, {} invalid, {} clipped, {} INT timeouts, {} SPI errors, {} unstamped",
            us(p.mean() as u32),
            us(p.min),
            us(p.max),
            us(self.periods.worst_step),
            us(self.wake_latency.mean() as u32),
            us(self.wake_latency.max),
            us(self.publish_latency.mean() as u32),
            us(self.publish_latency.max),
            self.gaps,
            self.invalid,
            self.clipped,
            self.timeouts,
            self.spi_errors,
            self.no_stamp
        );
    }

    fn log_run(&self) {
        let us = |c: u32| cycles_to_us(c, timing::CPU_HZ);
        let r = &self.run;
        info!(
            "imu run: {} samples, {} gaps, {} INT timeouts, {} unstamped, period {}..{} us, worst jitter {} us, worst edge->wake {} us, worst edge->publish {} us",
            r.samples,
            r.gaps,
            r.timeouts,
            r.no_stamp,
            us(r.period.min),
            us(r.period.max),
            us(r.worst_step),
            us(r.wake_latency.max),
            us(r.publish_latency.max)
        );
    }
}
