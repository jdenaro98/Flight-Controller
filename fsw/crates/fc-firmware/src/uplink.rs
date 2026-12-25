//! Engineering-link uplink (FW-2 WP4, ICD-007 "PC → board"): commands from
//! `tools/fc-link` on USART3 RX (PD9), the ST-LINK VCP's other direction.
//!
//! Same frame as the downlink (`fc-frame`: COBS, CRC-16, ICD major). The
//! bytes come in through a DMA ring buffer in `.dma_buffers` with idle-line
//! detection, like the GPS and RC. Each good frame becomes a
//! [`LinkCommand`] stamped with its arrival time and goes to the control task
//! through [`COMMANDS`]; the control task hands it to the bench arming gate
//! (`fc_core::bench`) at the start of its next step. Any good frame counts as
//! link activity, which is what keeps a motor test alive.
//!
//! Runs in thread mode. A thread-mode stall can't leave a motor test running:
//! no commands reach the gate, so its link timeout disarms it, and a longer
//! stall trips the watchdog anyway (`control.rs`).
//!
//! HIL builds (M6, `hil` feature): the sim's ICD-001 frames and `HilControl`
//! arrive here too. [`hil_frame`] publishes the sensor frames on the topic
//! bus while a session runs (`hil.rs`), which is how the control task gets
//! its samples; the ring is larger for the 1 kHz `ImuSample` stream.

use crate::memory;
use crate::params::Request;
use defmt::info;
use embassy_stm32::mode::Async;
use embassy_stm32::usart::UartRx;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{with_timeout, Duration, Instant};
use fc_core::bench::LinkCommand;
use fc_frame::{Deframer, Frame, UPLINK_WIRE_LEN};
use fc_msgs::{
    LinkHeartbeat, Message, MotorTest, MotorTestStop, ParamCommand, ParamRequest, ParamWrite,
    PropsOffAck, TimeUs,
};

/// Uplink commands for the control task, with their arrival time. Deep
/// enough for a burst of frames between two control steps (~1 ms).
pub static COMMANDS: Channel<CriticalSectionRawMutex, (LinkCommand, TimeUs), 8> = Channel::new();

/// DMA ring: uplink frames are tiny and rare (heartbeats at 10 Hz).
#[cfg(not(feature = "hil"))]
const RX_RING: usize = 128;
/// HIL: a whole step (≤ ~250 B at the worst) several times over, so a
/// thread-mode delay of a few ms loses nothing.
#[cfg(feature = "hil")]
const RX_RING: usize = 2048;
/// Bytes taken from the ring per read.
#[cfg(not(feature = "hil"))]
const READ_CHUNK: usize = 64;
#[cfg(feature = "hil")]
const READ_CHUNK: usize = 256;
/// Longest a read waits, so the stats line comes out on time.
const POLL: Duration = Duration::from_millis(100);
const LOG_EVERY: Duration = Duration::from_secs(5);

#[embassy_executor::task]
pub async fn uplink_task(rx: UartRx<'static, Async>) {
    let ring = memory::dma_buffer!([u8; RX_RING] = [0; RX_RING]);
    let mut rx = rx.into_ring_buffered(ring);
    let mut deframer: Deframer<{ UPLINK_WIRE_LEN - 1 }> = Deframer::new();
    let mut stats = Stats::default();
    let mut buf = [0u8; READ_CHUNK];
    let mut next_log = Instant::now() + LOG_EVERY;
    info!(
        "uplink: USART3 RX (ST-LINK VCP), frames up to {} bytes",
        UPLINK_WIRE_LEN
    );

    loop {
        let n = match with_timeout(POLL, rx.read(&mut buf)).await {
            Ok(Ok(n)) => n,
            Ok(Err(_)) => {
                stats.rx_errors += 1;
                0
            }
            Err(_) => 0,
        };
        let t_us = Instant::now().as_micros();
        for &b in &buf[..n] {
            match deframer.push(b) {
                None => {}
                Some(Ok(f)) => {
                    #[cfg(feature = "hil")]
                    if let Some(ok) = hil_frame(&f) {
                        if ok {
                            stats.frames += 1;
                        } else {
                            stats.bad_payloads += 1;
                        }
                        continue;
                    }
                    if let Some(r) = param_request(&f) {
                        stats.frames += 1;
                        if crate::params::REQUESTS.try_send(r).is_err() {
                            stats.dropped += 1;
                        }
                        // Like every good frame, it shows the link is alive.
                        let _ = COMMANDS.try_send((LinkCommand::Heartbeat, t_us));
                        continue;
                    }
                    match command(&f) {
                        Some(cmd) => {
                            stats.frames += 1;
                            log_command(&cmd);
                            if COMMANDS.try_send((cmd, t_us)).is_err() {
                                stats.dropped += 1;
                            }
                        }
                        None => {
                            stats.bad_payloads += 1;
                            #[cfg(feature = "hil")]
                            crate::hil::bad_frame();
                        }
                    }
                }
                Some(Err(_)) => {
                    stats.bad_frames += 1;
                    #[cfg(feature = "hil")]
                    crate::hil::bad_frame();
                }
            }
        }

        if Instant::now() >= next_log {
            next_log += LOG_EVERY;
            if stats != Stats::default() {
                info!(
                    "uplink: {} frames, {} bad frames, {} bad payloads, {} dropped, {} rx errors (last {} s)",
                    stats.frames,
                    stats.bad_frames,
                    stats.bad_payloads,
                    stats.dropped,
                    stats.rx_errors,
                    LOG_EVERY.as_secs()
                );
            }
            stats = Stats::default();
        }
    }
}

/// HIL (M6): handle the sim's frames. `None` if `f` isn't one (it may still
/// be a bench command), `Some(true)` if it was taken (published, or dropped
/// because no session runs), `Some(false)` if it didn't decode.
#[cfg(feature = "hil")]
fn hil_frame(f: &Frame<'_>) -> Option<bool> {
    use crate::hil::{self, Control};
    use crate::BUS;
    use fc_msgs::{BaroSample, BatteryStatus, GpsFix, HilControl, ImuSample, MagSample, RcInput};

    /// Publish a sensor frame while a session runs.
    fn sensor<M: Message>(f: &Frame<'_>, publish: impl FnOnce(M)) -> bool {
        let Ok(m) = f.parse::<M>() else {
            hil::bad_frame();
            return false;
        };
        if hil::running() {
            publish(m);
        } else {
            hil::dropped();
        }
        true
    }

    Some(match f.id {
        ImuSample::ID => sensor(f, |m: ImuSample| {
            hil::imu_in(m.t_us);
            BUS.imu.publish(m);
        }),
        MagSample::ID => sensor(f, |m: MagSample| {
            hil::other_in();
            BUS.mag.publish(m);
        }),
        BaroSample::ID => sensor(f, |m: BaroSample| {
            hil::other_in();
            BUS.baro.publish(m);
        }),
        GpsFix::ID => sensor(f, |m: GpsFix| {
            hil::other_in();
            BUS.gps.publish(m);
        }),
        RcInput::ID => sensor(f, |m: RcInput| {
            hil::other_in();
            BUS.rc.publish(m);
        }),
        BatteryStatus::ID => sensor(f, |m: BatteryStatus| {
            hil::other_in();
            BUS.battery.publish(m);
        }),
        HilControl::ID => match f.parse::<HilControl>() {
            Ok(c) if c.is_valid() => {
                let c = if c.command == HilControl::START {
                    Control::Start
                } else {
                    Control::Stop
                };
                info!("uplink: HIL {}", c);
                hil::control(c);
                true
            }
            _ => {
                hil::bad_frame();
                false
            }
        },
        _ => return None,
    })
}

/// A parameter frame (M7), for `params.rs`; `None` for anything else.
fn param_request(f: &Frame<'_>) -> Option<Request> {
    match f.id {
        ParamRequest::ID => f.parse().ok().map(Request::Read),
        ParamWrite::ID => f.parse().ok().map(Request::Write),
        ParamCommand::ID => f.parse().ok().map(Request::Command),
        _ => None,
    }
}

/// A checked frame as a gate command; `None` if it isn't a known uplink
/// message, doesn't decode, or is a `PropsOffAck` without the magic.
fn command(f: &Frame<'_>) -> Option<LinkCommand> {
    match f.id {
        MotorTest::ID => f.parse::<MotorTest>().ok().map(LinkCommand::MotorTest),
        MotorTestStop::ID => f
            .parse::<MotorTestStop>()
            .ok()
            .map(|_| LinkCommand::MotorTestStop),
        PropsOffAck::ID => f
            .parse::<PropsOffAck>()
            .ok()
            .filter(PropsOffAck::is_valid)
            .map(|_| LinkCommand::PropsOffAck),
        LinkHeartbeat::ID => f
            .parse::<LinkHeartbeat>()
            .ok()
            .map(|_| LinkCommand::Heartbeat),
        _ => None,
    }
}

/// Everything but heartbeats goes to the defmt log, so a bench session reads
/// as a story.
fn log_command(cmd: &LinkCommand) {
    match cmd {
        LinkCommand::Heartbeat => {}
        LinkCommand::PropsOffAck => info!("uplink: props-off acknowledged"),
        LinkCommand::MotorTestStop => info!("uplink: motor test stop"),
        LinkCommand::MotorTest(t) => info!(
            "uplink: motor test, motor {} at {} for {} ms",
            t.motor, t.value, t.duration_ms
        ),
    }
}

#[derive(Default, PartialEq)]
struct Stats {
    frames: u32,
    bad_frames: u32,
    bad_payloads: u32,
    dropped: u32,
    rx_errors: u32,
}
