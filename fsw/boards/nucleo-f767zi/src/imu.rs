//! IMU path (FW-1 WP4 Stage B): ICM-42688-P on SPI1 at 8 kHz through its
//! FIFO, INT1 at 1 kHz when 8 packets are waiting.
//!
//! Runs on the IMU executor (interrupt mode, `prio::IMU_EXECUTOR`). Each INT1
//! rising edge wakes the task, which reads the FIFO count and then the 8
//! packets in one DMA burst, averages them into one `ImuSample`
//! (`icm42688::decimate`) and publishes it on the bus. If the interrupt was
//! serviced late and 16 packets are waiting, both groups are published, in
//! order. More than 16 is an overrun: the FIFO is flushed and restarted.
//!
//! `t_us` is the midpoint of the 8-sample window (ICD-001): the INT1 edge
//! time, which is when the 8th packet landed, minus 437 µs. The edge time
//! comes from the cycle-counter stamp in the EXTI interrupt (FW-1 WP8,
//! `timing::ImuEdgeStamp`); if the stamp is missing (it shouldn't be), the
//! wake time is used and counted.
//!
//! WP8 timing, all from the cycle counter and logged once a second, with a
//! run-long summary every 10 s. The IMU task only hands a copy of its
//! counters to [`imu_log`], which prints them from thread mode (FW-2 WP2): a
//! defmt line on the IMU executor took ~100 µs and showed up as the worst
//! INT1 edge → command latency once a second.
//! - period and period jitter between INT1 edges (the chip's clock as the MCU
//!   sees it, plus interrupt latency),
//! - edge → task wake and edge → published latency (ICD-001: ≤ 250 µs),
//! - gaps: chip samples that never raised INT1 or were never read.
//!
//! For the first second the board must sit still: the static gyro bias is
//! measured then, and samples are published with `valid = false` until it is
//! known. The accelerometer's calibration and the level trim are stored
//! parameters (`cal.*`, M7).

use crate::board::ImuBus;
use crate::memory;
use crate::timing;
use crate::BUS;
use defmt::{error, info, warn};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{with_timeout, Delay, Duration, Instant, Timer};
use embedded_hal_bus::spi::ExclusiveDevice;
use fc_calib::Correction;
use fc_drivers::gyro_bias::GyroBias;
use fc_drivers::icm42688::{
    self, FifoPacket, Icm42688, BUF_LEN, DECIMATION, MAX_FIFO_PACKETS, WINDOW_MID_US,
};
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

/// The last finished 1000-sample window, for [`imu_log`]. A window the log
/// task hasn't printed yet is overwritten by the next one.
static REPORT: Signal<CriticalSectionRawMutex, Stats> = Signal::new();

#[embassy_executor::task]
pub async fn imu_task(bus: ImuBus, cal: Correction) {
    let ImuBus { spi, cs, mut int1 } = bus;
    let buf = memory::dma_buffer!([u8; BUF_LEN] = [0; BUF_LEN]);
    let dev = defmt::unwrap!(ExclusiveDevice::new_no_delay(spi, cs));
    let mut imu = Icm42688::new(dev, buf);
    let r_b_s = cal.imu_r_b_s;

    let mut bias = GyroBias::new(BIAS_SAMPLES, BIAS_MAX_SPREAD_RADPS);
    let mut stats = Stats::default();

    'init: loop {
        match imu.init_fifo(&mut Delay).await {
            Ok(()) => {
                info!("imu: ICM-42688-P up, 8 kHz FIFO averaged to 1 kHz, keep still for bias")
            }
            Err(e) => {
                error!("imu: init failed: {}", defmt::Debug2Format(&e));
                Timer::after_millis(500).await;
                continue 'init;
            }
        }
        let mut timeouts = 0u32;
        stats.periods.restart();
        let (mut last_seq, _) = timing::imu_edge();
        let mut packets = [FifoPacket::default(); MAX_FIFO_PACKETS];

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
            let edge_us = match edge {
                Some(e) => wake_us - u64::from(timing::cycles_to_us(wake.wrapping_sub(e))),
                None => wake_us,
            };

            let count = match imu.fifo_count().await {
                Ok(c) => usize::from(c),
                Err(_) => {
                    stats.spi_errors += 1;
                    BUS.imu.publish(invalid(edge_us - WINDOW_MID_US));
                    continue;
                }
            };
            if count > MAX_FIFO_PACKETS {
                stats.overruns += 1;
                warn!("imu: FIFO overrun ({} packets), flushing", count);
                if imu.restart_fifo().await.is_err() {
                    stats.spi_errors += 1;
                }
                BUS.imu.publish(invalid(edge_us - WINDOW_MID_US));
                continue;
            }
            let groups = count / DECIMATION;
            if groups == 0 {
                stats.short += 1; // INT1 with fewer than 8 waiting: nothing to do
                continue;
            }
            stats.late += (groups - 1) as u32;
            let read_ok = imu
                .read_fifo(groups * DECIMATION, &mut packets)
                .await
                .is_ok();
            if !read_ok {
                stats.spi_errors += 1;
            }

            for g in 0..groups {
                // Older groups ended one 1 ms window earlier each.
                let newest_us = edge_us - 1000 * (groups - 1 - g) as u64;
                let t_us = newest_us - WINDOW_MID_US;
                let mut sample = if read_ok {
                    let group = &packets[g * DECIMATION..(g + 1) * DECIMATION];
                    let mut s = icm42688::decimate(
                        group,
                        &r_b_s,
                        bias.bias().unwrap_or([0.0; 3]),
                        t_us,
                        0,
                    );
                    s.accel_b = cal.accel.apply(s.accel_b);
                    s
                } else {
                    invalid(t_us)
                };

                if bias.bias().is_none() && sample.valid {
                    // Without a bias yet, gyro_b is the plain 8-sample mean.
                    if let Some(b) = bias.add(sample.gyro_b) {
                        info!(
                            "imu: gyro bias [{} {} {}] mrad/s after {} restarts",
                            b[0] * 1e3,
                            b[1] * 1e3,
                            b[2] * 1e3,
                            bias.restarts()
                        );
                    }
                    sample.valid = false; // not bias-corrected yet
                }

                BUS.imu.publish(sample);

                let done = timing::now();
                stats.record(edge.map(|e| done.wrapping_sub(e)), &sample);
                if stats.samples == 1000 {
                    stats.close_window();
                    REPORT.signal(stats);
                    stats.reset_window();
                }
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

/// Prints the IMU task's once-a-second summary and, every 10 s, the run-long
/// totals. Thread mode, so the formatting never delays the IMU executor.
#[embassy_executor::task]
pub async fn imu_log() {
    loop {
        let s = REPORT.wait().await;
        s.log();
        if s.run.windows.is_multiple_of(10) {
            s.log_run();
        }
    }
}

/// Once-a-second health and timing summary, plus run-long worst cases.
#[derive(Clone, Copy, Default)]
struct Stats {
    samples: u32,
    invalid: u32,
    clipped: u32,
    timeouts: u32,
    spi_errors: u32,
    /// Wakes with no fresh edge stamp (should stay 0).
    no_stamp: u32,
    /// INT1 with fewer than 8 packets waiting.
    short: u32,
    /// Extra groups found waiting (INT1 serviced more than 1 ms late).
    late: u32,
    /// More than 16 packets waiting: FIFO flushed, samples lost.
    overruns: u32,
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
#[derive(Clone, Copy, Default)]
struct RunTotals {
    windows: u32,
    samples: u64,
    gaps: u32,
    timeouts: u32,
    no_stamp: u32,
    short: u32,
    late: u32,
    overruns: u32,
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

    /// Fold the finished window into the run totals.
    fn close_window(&mut self) {
        let r = &mut self.run;
        r.windows += 1;
        r.samples += u64::from(self.samples);
        r.gaps += self.gaps;
        r.timeouts += self.timeouts;
        r.no_stamp += self.no_stamp;
        r.short += self.short;
        r.late += self.late;
        r.overruns += self.overruns;
        r.period.merge(&self.periods.period);
        r.worst_step = r.worst_step.max(self.periods.worst_step);
        r.wake_latency.merge(&self.wake_latency);
        r.publish_latency.merge(&self.publish_latency);
    }

    /// Start the next window (run totals stay).
    fn reset_window(&mut self) {
        self.samples = 0;
        self.invalid = 0;
        self.clipped = 0;
        self.timeouts = 0;
        self.spi_errors = 0;
        self.no_stamp = 0;
        self.short = 0;
        self.late = 0;
        self.overruns = 0;
        self.gaps = 0;
        self.periods.new_window();
        self.wake_latency = Window::default();
        self.publish_latency = Window::default();
    }

    fn log(&self) {
        let us = |c: u32| cycles_to_us(c, timing::CPU_HZ);
        let p = &self.periods.period;
        info!(
            "imu: 1000 samples, period {} us ({}..{}), jitter {} us, edge->wake {}/{} us, edge->publish {}/{} us (mean/max), {} gaps, {} invalid, {} clipped, {} INT timeouts, {} SPI errors, {} unstamped, FIFO {} short/{} late/{} overruns",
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
            self.no_stamp,
            self.short,
            self.late,
            self.overruns
        );
    }

    fn log_run(&self) {
        let us = |c: u32| cycles_to_us(c, timing::CPU_HZ);
        let r = &self.run;
        info!(
            "imu run: {} samples, {} gaps, {} INT timeouts, {} unstamped, FIFO {} short/{} late/{} overruns, period {}..{} us, worst jitter {} us, worst edge->wake {} us, worst edge->publish {} us",
            r.samples,
            r.gaps,
            r.timeouts,
            r.no_stamp,
            r.short,
            r.late,
            r.overruns,
            us(r.period.min),
            us(r.period.max),
            us(r.worst_step),
            us(r.wake_latency.max),
            us(r.publish_latency.max)
        );
    }
}
