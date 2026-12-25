//! The firmware every board runs: all tasks, the link, stored parameters and
//! the startup order. One copy for all boards.
//!
//! What differs lives in two places, both fixed at compile time, so there is
//! no lookup in the control path:
//! - `chip/`: one module per chip family (core clock, DMA memory, reset
//!   flags, flash), picked by the feature `f767` or `h723`;
//! - `boards/<name>`: pins, buses, DMA streams, clock tree and sensor
//!   mounting. It hands them over as a [`Board`] and a [`BoardConfig`] and
//!   calls [`run`].
//!
//! Adding a board on a chip we already support means adding a board folder.
//!
//! Boot order: clocks (embassy init) → board pins, buses and interrupt
//! priorities → stored parameters → MPU and caches → executors.
//!
//! Two executors (FW-1 WP1):
//! - the IMU executor, an `InterruptExecutor` at `prio::IMU_EXECUTOR`, for the
//!   IMU path and the control loop (FW-2 WP1, `control.rs`);
//! - the board's thread-mode executor from `#[embassy_executor::main]`, for
//!   GPS, mag, baro, telemetry and housekeeping.
//!
//! Timing (FW-1 WP8, `timing.rs`): the DWT cycle counter stamps every IMU
//! INT1 edge and the executor trace hooks measure CPU load; `imu.rs` logs
//! period, jitter and latency, the `cpu_load` task logs load.
//!
//! Tasks: the ICM-42688-P driver on the IMU executor (`imu.rs`, FW-1 WP4)
//! publishing `ImuSample` at 1 kHz on the topic bus; the u-blox M10 driver
//! (`gps.rs`, WP5) publishing `GpsFix` at 10 Hz, plus a PPS logger; the
//! QMC5883L compass (`mag.rs`, WP6) publishing `MagSample` at 100 Hz from the
//! shared I2C1; the BMP388 barometer (`baro.rs`, WP6b) publishing `BaroSample`
//! at 50 Hz on the same bus; a thread-mode subscriber that counts IMU samples;
//! and the LED blink. The engineering link (FW-1 WP7) streams every
//! `ImuSample`, `GpsFix`, `MagSample` and `BaroSample` plus a 1 Hz `LinkStatus`
//! and `LoopStatus` over the ST-LINK VCP, by DMA from the non-cacheable
//! region; `tools/fc-link` on the PC records it.
//!
//! Control loop (FW-2 WP1, `control.rs`): one flight-core step per
//! `ImuSample` on the IMU executor, publishing an `ActuatorCommand` (always
//! disarmed until WP4) and a 1 Hz `LoopStatus`; it also feeds the IWDG
//! watchdog while the thread-mode `heartbeat` task keeps running.
//!
//! Motor output (FW-2 WP2, `motors.rs`): DShot600 on TIM1 CH1-4, sent by the
//! IMU executor right after each control step. Disarmed commands, a stale
//! command or a reset all mean motor stop.
//!
//! RC input (FW-2 WP3, `rc.rs`): an ELRS receiver speaking CRSF,
//! published as `RcInput` on the bus and streamed on the link at up to 50 Hz.
//! No channels for 100 ms publishes `valid = false`.
//!
//! Bench arming (FW-2 WP4): the control task runs `fc_core::bench`, which
//! arms on the RC arm switch only after a props-off acknowledgement from
//! `fc-link`. Since FW-3 WP8 it sits in front of the flight core: armed, the
//! motors get the core's command while mode logic is armed too, or a
//! single-motor test commanded over the link (FW-2's RC throttle passthrough
//! is still in `fc_core::bench` but unused).
//!
//! Flight core (FW-3 WP8): estimator, mode logic, position, attitude, rate
//! and allocation on every IMU sample, fed from the bus; its outputs are
//! streamed on the link (`VehicleState`, `FlightMode`, `ModeLogicStatus`,
//! controller statuses) and summarised in the defmt log (`core_log`). The uplink
//! (`uplink.rs`) receives those commands; `BenchStatus` goes
//! back on the link and to the defmt log (`bench_log`). Props off.
//!
//! Parameters (M7, `params.rs`): the vehicle configuration (ICD-005) comes
//! from flash at boot and can be read and changed over the link.

#![no_std]
// HIL builds (M6) leave the sensor and RC drivers unspawned; their code stays
// compiled (and type-checked) but unused.
#![cfg_attr(feature = "hil", allow(dead_code))]

mod baro;
mod board;
mod chip;
mod control;
mod gps;
#[cfg(feature = "hil")]
mod hil;
mod imu;
mod mag;
mod memory;
mod motors;
mod params;
mod rc;
mod timing;
mod uplink;

pub use board::*;
pub use chip::{MotorDma, Watchdog};
pub use control::{log_reset_cause, WATCHDOG_TIMEOUT_US};
pub use motors::{OUTPUTS as MOTOR_OUTPUTS, SPEED as DSHOT_SPEED};
pub use timing::ImuEdgeStamp;

#[cfg(all(feature = "f767", feature = "h723"))]
compile_error!("one chip per build: build each board from its own folder");
#[cfg(not(any(feature = "f767", feature = "h723")))]
compile_error!("pick a chip feature (f767 or h723); build from a board folder");

use defmt::{info, unwrap};
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_futures::select::{
    select, select3, select4, select6, Either, Either3, Either4, Either6,
};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::mode::Async;
use embassy_stm32::usart::UartTx;
use embassy_time::{Duration, Instant, Ticker, Timer};
use fc_msgs::{BenchEvent, BenchState, LinkStatus, Message};
use fc_platform::decimate::Decimator;
use fc_platform::Bus;

/// Runs on CEC, whose peripheral no board uses.
static IMU_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

/// The topic bus (FW-1 WP2). Drivers publish here, everything else subscribes.
pub(crate) static BUS: Bus = Bus::new();

#[interrupt]
unsafe fn CEC() {
    unsafe { IMU_EXECUTOR.on_interrupt() }
}

/// Starts everything once the board is set up. Call it from the board's main
/// task, right after building the [`Board`].
pub fn run(spawner: Spawner, board: Board, config: &BoardConfig) {
    // Before `params::load`: its cache maintenance steals SCB, and `take`
    // returns `None` after that.
    let mut cp = cortex_m::Peripherals::take().unwrap();
    // Before the caches, the watchdog and the executors: it may erase a flash
    // sector, which stalls the CPU for a second or more.
    let params = params::load(board.flash, config);
    let vehicle = params.in_use();

    memory::init(&mut cp.SCB, &mut cp.CPUID, &mut cp.MPU);
    timing::init(&mut cp.DCB, &mut cp.DWT);

    info!("{} up", config.name);
    #[cfg(feature = "hil")]
    defmt::warn!(
        "HIL build (M6): sensors and RC come from the PC, DShot is always 0. Not flight firmware."
    );

    // Priority must be set before start(), which unmasks the vector.
    interrupt::CEC.set_priority(prio::IMU_EXECUTOR);
    let imu_spawner = IMU_EXECUTOR.start(interrupt::CEC);
    #[cfg(not(feature = "hil"))]
    let mag_r_b_s = rotation(vehicle.board.mag_rot).matrix();
    #[cfg(not(feature = "hil"))]
    let correction = fc_calib::Correction::new(
        &vehicle.cal,
        &fc_hal::rotation::sensor_to_body(
            rotation(vehicle.board.rot_b_brd),
            rotation(vehicle.board.imu_rot),
        ),
        // On the GPS mast, so relative to the body directly.
        &mag_r_b_s,
    );
    #[cfg(not(feature = "hil"))]
    imu_spawner.spawn(unwrap!(imu::imu_task(board.imu, correction)));
    imu_spawner.spawn(unwrap!(control::control_task(board.watchdog, vehicle)));
    imu_spawner.spawn(unwrap!(motors::motor_task(board.motors)));
    spawner.spawn(unwrap!(control::heartbeat()));

    #[cfg(not(feature = "hil"))]
    {
        spawner.spawn(unwrap!(gps::gps_task(board.gps.uart)));
        spawner.spawn(unwrap!(gps::pps_task(board.gps.pps)));
        spawner.spawn(unwrap!(rc::rc_task(board.rc, vehicle.core.ml.rc_map)));

        // I2C1 is shared by the compass and the BMP388. Each device gets an
        // I2cDevice on the one mutex.
        let i2c1: &'static board::I2c1Bus = unwrap!(cortex_m::singleton!(
            : board::I2c1Bus = embassy_sync::mutex::Mutex::new(board.i2c1)
        ));
        spawner.spawn(unwrap!(mag::mag_task(
            board::I2c1Device::new(i2c1),
            mag_r_b_s,
            correction.mag
        )));
        spawner.spawn(unwrap!(baro::baro_task(board::I2c1Device::new(i2c1))));
        spawner.spawn(unwrap!(imu::imu_log()));
    }
    // HIL: the PC is the sensors and the receiver (uplink.rs, hil.rs). The
    // peripherals are set up by the board but left alone.
    #[cfg(feature = "hil")]
    {
        let _ = (board.imu, board.gps, board.rc, board.i2c1);
        spawner.spawn(unwrap!(hil::hil_status()));
    }
    spawner.spawn(unwrap!(motors::motor_log()));
    spawner.spawn(unwrap!(imu_monitor()));
    spawner.spawn(unwrap!(loop_log()));
    spawner.spawn(unwrap!(cpu_load()));
    spawner.spawn(unwrap!(link(board.link_tx)));
    spawner.spawn(unwrap!(uplink::uplink_task(board.link_rx)));
    spawner.spawn(unwrap!(params::param_task(params)));
    spawner.spawn(unwrap!(bench_log()));
    spawner.spawn(unwrap!(core_log()));
    spawner.spawn(unwrap!(blink(board.leds)));
}

/// An ICD-005 `ROT_*` value. The parameter table only lets known ones in.
#[cfg(not(feature = "hil"))]
fn rotation(v: u8) -> fc_hal::Rotation {
    unwrap!(fc_hal::Rotation::try_from(v).ok())
}

/// Thread-mode subscriber to the IMU topic: once a second, logs how many
/// samples arrived and how many were overwritten before it read them. With
/// nothing else running, missed should stay 0.
#[embassy_executor::task]
async fn imu_monitor() {
    let mut imu = unwrap!(BUS.imu.subscribe());
    let (mut got, mut missed) = (0u32, 0u32);
    loop {
        let update = imu.next().await;
        got += 1;
        missed += update.missed;
        if got == 1000 {
            info!(
                "imu topic: 1000 received, {} missed, last t_us {}",
                missed, update.msg.t_us
            );
            got = 0;
            missed = 0;
        }
    }
}

/// Prints the control loop's 1 Hz `LoopStatus` (FW-2 WP1) from thread mode,
/// so the IMU executor never spends time in defmt. A run-long line every 10 s
/// gives the totals for a long test.
#[embassy_executor::task]
async fn loop_log() {
    let mut rx = unwrap!(BUS.loop_status.subscribe());
    let mut n = 0u32;
    loop {
        let s = rx.next().await.msg;
        let st = s.stage_max_us;
        info!(
            "loop: {} Hz, step {}/{} us (mean/max), edge->cmd max {} us, stages max est {} ml {} pos {} att {} rate {} alloc {} us",
            s.rate_hz,
            s.step_mean_us,
            s.step_max_us,
            s.latency_max_us,
            st[0],
            st[1],
            st[2],
            st[3],
            st[4],
            st[5]
        );
        n += 1;
        if n.is_multiple_of(10) {
            info!(
                "loop run: {} steps, {} missed, {} overruns (> {} us), {} IMU timeouts, {} dt rejects, worst step {} us",
                s.steps,
                s.missed,
                s.overruns,
                control::STEP_BUDGET_US,
                s.imu_timeouts,
                s.dt_rejects,
                s.run_step_max_us
            );
        }
    }
}

/// Engineering link (FW-1 WP7, ICD-007): every `ImuSample`, `GpsFix`, `MagSample`, `BaroSample`,
/// `LoopStatus` and `BenchStatus` from the bus, every `ACTUATOR_LINK_DIV`th `ActuatorCommand`,
/// `RcInput` at up to 50 Hz, and a `LinkStatus` once a second, framed by `fc-frame` and sent over
/// the ST-LINK VCP by DMA from `.dma_buffers`. Record it with `tools/fc-link`.
///
/// Flight-core telemetry (FW-3 WP8): every `VehicleState`, `FlightMode`,
/// `ModeLogicStatus`, `HomePosition` and controller status the control task
/// publishes (it already decimates them, see `fc_core::telemetry`). They
/// are served after everything else.
///
/// `RcInput` is decimated because its 83-byte frame at ELRS's 150-500 Hz
/// would take a big share of the link for nothing a 50 Hz log doesn't show.
/// A change of `valid` or `failsafe` is always sent at once.
///
/// HIL builds (M6, ICD-007 "HIL"): no `ImuSample` echo (the PC made it),
/// every `ActuatorCommand` (the lockstep reply), and `HilStatus`.
///
/// One frame is in flight at a time. IMU samples and actuator commands are
/// served before any other frame (FW-2 WP6). If the UART is still busy when
/// the next IMU sample or actuator command arrives, the bus keeps only the
/// newest and the skipped ones are counted in `LinkStatus::imu_missed` /
/// `actuator_missed`.
#[embassy_executor::task]
async fn link(mut tx: UartTx<'static, Async>) {
    const N: usize = fc_frame::MAX_WIRE_LEN;
    let buf = memory::dma_buffer!([u8; N] = [0; N]);
    let mut imu = unwrap!(BUS.imu.subscribe());
    let mut gps = unwrap!(BUS.gps.subscribe());
    let mut mag = unwrap!(BUS.mag.subscribe());
    let mut baro = unwrap!(BUS.baro.subscribe());
    let mut loop_status = unwrap!(BUS.loop_status.subscribe());
    let mut rc = unwrap!(BUS.rc.subscribe());
    let mut bench = unwrap!(BUS.bench.subscribe());
    // Only `hil` builds publish it.
    let mut hil = unwrap!(BUS.hil.subscribe());
    let mut actuator = unwrap!(BUS.actuator.subscribe());
    let mut state = unwrap!(BUS.state.subscribe());
    let mut home = unwrap!(BUS.home.subscribe());
    let mut mode = unwrap!(BUS.mode.subscribe());
    let mut ml_status = unwrap!(BUS.ml_status.subscribe());
    let mut rate_status = unwrap!(BUS.rate_status.subscribe());
    let mut att_status = unwrap!(BUS.att_status.subscribe());
    let mut pos_status = unwrap!(BUS.pos_status.subscribe());
    let mut alloc_status = unwrap!(BUS.alloc_status.subscribe());
    let mut actuator_div = Decimator::new(ACTUATOR_LINK_DIV);
    let mut rc_sent: Option<(Instant, bool, bool)> = None;
    let mut status_tick = Ticker::every(Duration::from_secs(1));
    let mut status = LinkStatus::default();

    loop {
        // Priority order, fixed by `select` polling its first future first:
        // the per-step streams (IMU, actuator) before everything else. The
        // bus keeps only the newest value, so a stream is lost only if the
        // link spends a whole control period (~1 ms) on other frames while
        // two of its values arrive. Serving IMU and actuator first bounds that
        // to one other frame (the largest, a 125-byte `VehicleState` since
        // FW-3 WP8, is ~0.63 ms at 2 Mbaud).
        // Before WP6 the actuator stream came last, and the 1 Hz burst
        // (LinkStatus + LoopStatus + mag + RC, all within ~1 ms of each whole
        // second) lost 2 commands in the WP5 run.
        let per_step = select(imu.next(), actuator.next());
        let rest = select6(
            gps.next(),
            mag.next(),
            baro.next(),
            loop_status.next(),
            status_tick.next(),
            select3(rc.next(), bench.next(), hil.next()),
        );
        let core = select4(
            state.next(),
            select(mode.next(), ml_status.next()),
            select4(
                rate_status.next(),
                att_status.next(),
                pos_status.next(),
                alloc_status.next(),
            ),
            home.next(),
        );
        // Parameter answers (M7) go last: a listing uses what is left over.
        let rest = match select4(per_step, rest, core, params::REPLIES.receive()).await {
            Either4::Fourth(reply) => {
                match reply {
                    params::Reply::Status(m) => send(&mut tx, buf, &m, &mut status).await,
                    params::Reply::Info(m) => send(&mut tx, buf, &m, &mut status).await,
                    params::Reply::Value(m) => send(&mut tx, buf, &m, &mut status).await,
                    params::Reply::Ack(m) => send(&mut tx, buf, &m, &mut status).await,
                }
                continue;
            }
            Either4::Third(core) => {
                match core {
                    Either4::First(u) => send(&mut tx, buf, &u.msg, &mut status).await,
                    Either4::Second(Either::First(u)) => {
                        send(&mut tx, buf, &u.msg, &mut status).await
                    }
                    Either4::Second(Either::Second(u)) => {
                        send(&mut tx, buf, &u.msg, &mut status).await
                    }
                    Either4::Third(Either4::First(u)) => {
                        send(&mut tx, buf, &u.msg, &mut status).await
                    }
                    Either4::Third(Either4::Second(u)) => {
                        send(&mut tx, buf, &u.msg, &mut status).await
                    }
                    Either4::Third(Either4::Third(u)) => {
                        send(&mut tx, buf, &u.msg, &mut status).await
                    }
                    Either4::Third(Either4::Fourth(u)) => {
                        send(&mut tx, buf, &u.msg, &mut status).await
                    }
                    Either4::Fourth(u) => send(&mut tx, buf, &u.msg, &mut status).await,
                }
                continue;
            }
            Either4::First(Either::First(update)) => {
                if !cfg!(feature = "hil") {
                    status.imu_missed = status.imu_missed.wrapping_add(update.missed);
                    send(&mut tx, buf, &update.msg, &mut status).await;
                }
                continue;
            }
            Either4::First(Either::Second(update)) => {
                let d = actuator_div.on_message(update.missed);
                status.actuator_missed = status.actuator_missed.wrapping_add(d.lost);
                if d.send {
                    send(&mut tx, buf, &update.msg, &mut status).await;
                }
                continue;
            }
            Either4::Second(rest) => rest,
        };
        match rest {
            Either6::First(update) => send(&mut tx, buf, &update.msg, &mut status).await,
            Either6::Second(update) => send(&mut tx, buf, &update.msg, &mut status).await,
            Either6::Third(update) => send(&mut tx, buf, &update.msg, &mut status).await,
            Either6::Fourth(update) => send(&mut tx, buf, &update.msg, &mut status).await,
            Either6::Fifth(()) => {
                let msg = LinkStatus {
                    t_us: Instant::now().as_micros(),
                    ..status
                };
                send(&mut tx, buf, &msg, &mut status).await;
            }
            Either6::Sixth(Either3::First(update)) => {
                let m = update.msg;
                let due = rc_sent.is_none_or(|(t, valid, failsafe)| {
                    Instant::now() - t >= RC_LINK_PERIOD
                        || valid != m.valid
                        || failsafe != m.failsafe
                });
                if due {
                    rc_sent = Some((Instant::now(), m.valid, m.failsafe));
                    send(&mut tx, buf, &m, &mut status).await;
                }
            }
            Either6::Sixth(Either3::Second(update)) => {
                send(&mut tx, buf, &update.msg, &mut status).await;
            }
            Either6::Sixth(Either3::Third(update)) => {
                send(&mut tx, buf, &update.msg, &mut status).await;
            }
        }
    }
}

/// Logs the bench gate (FW-2 WP4) from thread mode: every event, and the
/// state once a second while armed, so a bench session reads as a story.
#[embassy_executor::task]
async fn bench_log() {
    let mut rx = unwrap!(BUS.bench.subscribe());
    let mut events = 0u32;
    let mut last_line = Instant::now();
    loop {
        let s = rx.next().await.msg;
        let state = s.state().unwrap_or(BenchState::Disarmed);
        if s.events != events {
            events = s.events;
            let e = s.event().unwrap_or(BenchEvent::None);
            if matches!(
                e,
                BenchEvent::ArmRefusedThrottle
                    | BenchEvent::ArmRefusedPropsOff
                    | BenchEvent::ArmRefusedOverrun
                    | BenchEvent::ArmRefusedParams
                    | BenchEvent::DisarmedRcLost
                    | BenchEvent::DisarmedOverrun
                    | BenchEvent::DisarmedLinkTimeout
                    | BenchEvent::DisarmedImuTimeout
                    | BenchEvent::TestRefusedDisarmed
                    | BenchEvent::TestRefusedMotor
                    | BenchEvent::TestRefusedThrottle
            ) {
                defmt::warn!("bench: {} (now {})", e, state);
            } else {
                info!("bench: {} (now {})", e, state);
            }
        } else if state != BenchState::Disarmed
            && Instant::now() - last_line >= Duration::from_secs(1)
        {
            last_line = Instant::now();
            info!(
                "bench: {}, throttle {} -> motors {}, test motor {} at {} ({} ms left)",
                state, s.throttle, s.passthrough, s.test_motor, s.test_value, s.test_left_ms
            );
        }
    }
}

/// Logs the flight core (FW-3 WP8) from thread mode for the props-off bench
/// checks: every mode change at once, and attitude, mode and arming checks
/// once a second.
#[embassy_executor::task]
async fn core_log() {
    let mut state = unwrap!(BUS.state.subscribe());
    let mut mode = unwrap!(BUS.mode.subscribe());
    let mut last: Option<(u8, bool, u8)> = None;
    let mut next_line = Instant::now();
    let mut vs = fc_msgs::VehicleState::default();
    let mut fm = fc_msgs::FlightMode::default();
    loop {
        match select(state.next(), mode.next()).await {
            Either::First(u) => vs = u.msg,
            Either::Second(u) => {
                fm = u.msg;
                let key = (fm.mode, fm.armed, fm.failsafe_reason);
                if last != Some(key) {
                    last = Some(key);
                    let checks = BUS.ml_status.latest().map_or(0, |s| s.arm_checks);
                    info!(
                        "core: mode {} armed {} failsafe {} (arm checks {=u16:#06x})",
                        fm.mode, fm.armed, fm.failsafe_reason, checks
                    );
                }
            }
        }
        if Instant::now() >= next_line {
            next_line = Instant::now() + Duration::from_secs(1);
            let (r, p, y) = euler_deg(&vs.q_nb);
            let checks = BUS.ml_status.latest().map_or(0, |s| s.arm_checks);
            info!(
                "core: roll {} pitch {} yaw {} deg, att_valid {} alt_valid {} pos_valid {}, mode {} armed {}, checks {=u16:#06x}",
                r, p, y, vs.att_valid, vs.alt_valid, vs.pos_valid, fm.mode, fm.armed, checks
            );
        }
    }
}

/// ZYX Euler angles (roll, pitch, yaw) in degrees from `q_nb`.
fn euler_deg(q: &[f32; 4]) -> (f32, f32, f32) {
    let (r, p, y) = fc_core::math::quat_to_euler(*q);
    let d = 180.0 / core::f32::consts::PI;
    (r * d, p * d, y * d)
}

/// The link sends every `ACTUATOR_LINK_DIV`th `ActuatorCommand` (FW-2 WP5).
/// 2 (~489 Hz) since FW-3 WP8: the flight-core telemetry took ~12 % of the
/// link, and every command at ~978 Hz would put the worst case at ~72 % of
/// 2 Mbaud, over the 65 % limit (ICD-007 "Link budget"). 4 (~250 Hz) is the
/// fallback if the link has to go back to 921600 baud.
#[cfg(not(feature = "hil"))]
const ACTUATOR_LINK_DIV: u32 = 2;
/// HIL: every command is a lockstep reply; with no `ImuSample` echo the link
/// has room (ICD-007 "HIL", 45 %).
#[cfg(feature = "hil")]
const ACTUATOR_LINK_DIV: u32 = 1;

/// Shortest time between `RcInput` frames on the link (50 Hz).
const RC_LINK_PERIOD: Duration = Duration::from_millis(20);

/// Encode and send one frame, counting the outcome in `status`.
async fn send<M: Message>(
    tx: &mut UartTx<'static, Async>,
    buf: &mut [u8],
    msg: &M,
    status: &mut LinkStatus,
) {
    let sent = match fc_frame::encode(msg, buf) {
        Ok(n) => tx.write(&buf[..n]).await.is_ok().then_some(n),
        Err(_) => None,
    };
    if let Some(n) = sent {
        status.frames_sent = status.frames_sent.wrapping_add(1);
        status.bytes_sent = status.bytes_sent.wrapping_add(n as u32);
    } else {
        status.tx_errors = status.tx_errors.wrapping_add(1);
    }
}

/// CPU load (FW-1 WP8) once a second: the share of time either executor was
/// polling, and the IMU executor's part of it, with the worst second since
/// boot. From the executor trace hooks in `timing.rs`.
#[embassy_executor::task]
async fn cpu_load() {
    use fc_platform::timing::percent;
    let mut tick = Ticker::every(Duration::from_secs(1));
    let mut last = timing::now();
    let _ = timing::take_busy();
    let (mut worst_all, mut worst_imu) = (0.0f32, 0.0f32);
    loop {
        tick.next().await;
        let now = timing::now();
        let (all, imu) = timing::take_busy();
        let span = now.wrapping_sub(last);
        last = now;
        let (all, imu) = (percent(all, span), percent(imu, span));
        worst_all = worst_all.max(all);
        worst_imu = worst_imu.max(imu);
        info!(
            "cpu: {} % busy, IMU executor {} % (worst {} % / {} %)",
            all, imu, worst_all, worst_imu
        );
    }
}

#[embassy_executor::task]
async fn blink(mut leds: Leds) {
    // HIL: red alone, fast, so a HIL board is never mistaken for a flight one.
    #[cfg(feature = "hil")]
    loop {
        leds.red.set_high();
        Timer::after_millis(100).await;
        leds.red.set_low();
        Timer::after_millis(100).await;
    }
    #[cfg(not(feature = "hil"))]
    loop {
        for led in [&mut leds.green, &mut leds.yellow, &mut leds.red] {
            led.set_high();
            Timer::after_millis(200).await;
            led.set_low();
        }
    }
}
