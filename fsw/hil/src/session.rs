//! One HIL session: start, lockstep steps, stop, and what the link and the
//! board reported meanwhile.

use crate::port::Port;
use crate::{params, Error, Result};
use fc_core::control_loop::CoreParams;
use fc_frame::{Deframer, Frame, MAX_WIRE_LEN};
use fc_msgs::{
    ActuatorCommand, BaroSample, BatteryStatus, BenchStatus, FlightMode, GpsFix, HilControl,
    HilStatus, ImuSample, LinkStatus, LoopStatus, MagSample, Message, PropsOffAck, RcInput,
};
use std::time::{Duration, Instant};

/// ICD-007: give up on a step after this long.
pub const REPLY_TIMEOUT: Duration = Duration::from_millis(100);
/// How long the board gets to confirm a start.
const START_TIMEOUT: Duration = Duration::from_secs(2);
/// ICD-007 `RcInput` rule: on a change, at most this often ...
const RC_MIN_GAP_US: u64 = 2_000;
/// ... and at least this often.
const RC_MAX_GAP_US: u64 = 20_000;
/// ICD-007 `BatteryStatus`: on a change, and at least this often.
const BATTERY_MAX_GAP_US: u64 = 100_000;

/// Everything the flight core reads on one step. The slow sensors hold their
/// last sample between new ones, as the simulator's outputs do.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Inputs {
    pub imu: ImuSample,
    pub mag: MagSample,
    pub baro: BaroSample,
    pub gps: GpsFix,
    pub rc: RcInput,
    pub battery: BatteryStatus,
}

/// Link and board health over a session.
#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub steps: u64,
    /// Step sent → its command decoded, µs, one per step.
    pub round_trip_us: Vec<u32>,
    pub bytes_up: u64,
    pub bytes_down: u64,
    /// Frames from the board that failed COBS, CRC or decoding.
    pub bad_frames_down: u64,
    /// Bytes the board sent that never arrived.
    pub lost_bytes_down: Option<u64>,
    /// Newest of each status.
    pub hil: Option<HilStatus>,
    pub bench: Option<BenchStatus>,
    /// Control steps over budget, and samples the board never stepped on.
    pub overruns: u32,
    pub missed: u32,
    /// Worst control step the board measured during the session, µs.
    pub step_max_us: f32,
}

/// The last frame of each kind, to know what is due. Kept encoded: that
/// compares bit for bit, where a NaN field (`BatteryStatus.current_a` from the
/// sim) would make `==` see a change on every step.
#[derive(Default)]
struct Sent {
    mag: Vec<u8>,
    baro: Vec<u8>,
    gps: Vec<u8>,
    /// Content without `t_us`, and the step it went out on.
    rc: Option<(Vec<u8>, u64)>,
    battery: Option<(Vec<u8>, u64)>,
}

fn wire<M: Message>(m: &M) -> Vec<u8> {
    let mut buf = [0u8; MAX_WIRE_LEN];
    // Every uplink message is below MAX_WIRE_LEN (fc-frame's tests).
    let n = fc_frame::encode(m, &mut buf).expect("uplink message fits a frame");
    buf[..n].to_vec()
}

pub struct Session {
    port: Box<dyn Port>,
    rx: Receiver,
    sent: Sent,
    tx: Vec<u8>,
    running: bool,
    pub reply_timeout: Duration,
}

/// Decodes what the board sends.
#[derive(Default)]
struct Receiver {
    deframer: Deframer,
    stats: Stats,
    /// Newest command.
    command: Option<ActuatorCommand>,
    /// `FlightMode`s since they were last taken, oldest first.
    modes: Vec<FlightMode>,
    /// First `LoopStatus` of the session, the base for its counters.
    loop_base: Option<LoopStatus>,
    /// The last `LinkStatus` and the bytes received since.
    link: Option<(LinkStatus, u64)>,
    frames: u64,
}

impl Receiver {
    fn feed(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.stats.bytes_down += 1;
            if let Some((_, n)) = self.link.as_mut() {
                *n += 1;
            }
            // Owned, so `self` is free while the frame is handled.
            let msg = match self.deframer.push(b) {
                None => continue,
                Some(Ok(f)) => Down::parse(&f),
                Some(Err(_)) => None,
            };
            match msg {
                Some(m) => self.handle(m),
                None => self.stats.bad_frames_down += 1,
            }
        }
    }

    fn handle(&mut self, m: Down) {
        self.frames += 1;
        match m {
            Down::Command(c) => self.command = Some(c),
            Down::Mode(m) => self.modes.push(m),
            Down::Hil(h) => self.stats.hil = Some(h),
            Down::Bench(b) => self.stats.bench = Some(b),
            Down::Loop(l) => {
                let base = *self.loop_base.get_or_insert(l);
                self.stats.overruns = l.overruns.wrapping_sub(base.overruns);
                self.stats.missed = l.missed.wrapping_sub(base.missed);
                self.stats.step_max_us = self.stats.step_max_us.max(l.step_max_us);
            }
            Down::Link(l) => {
                // `bytes_sent` excludes the LinkStatus frame itself, so
                // compare up to the end of the previous one with up to the
                // start of this one.
                let own = own_len(&l);
                if let Some((prev, got)) = self.link {
                    let sent = u64::from(l.bytes_sent.wrapping_sub(prev.bytes_sent));
                    let got = got - own + own_len(&prev);
                    *self.stats.lost_bytes_down.get_or_insert(0) += sent.saturating_sub(got);
                }
                self.link = Some((l, 0));
            }
            Down::Other => {}
        }
    }
}

fn own_len(l: &LinkStatus) -> u64 {
    wire(l).len() as u64
}

enum Down {
    Command(ActuatorCommand),
    Mode(FlightMode),
    Hil(HilStatus),
    Loop(LoopStatus),
    Link(LinkStatus),
    Bench(BenchStatus),
    /// Telemetry this side doesn't use.
    Other,
}

impl Down {
    fn parse(f: &Frame<'_>) -> Option<Down> {
        match f.id {
            ActuatorCommand::ID => f.parse().ok().map(Down::Command),
            FlightMode::ID => f.parse().ok().map(Down::Mode),
            HilStatus::ID => f.parse().ok().map(Down::Hil),
            LoopStatus::ID => f.parse().ok().map(Down::Loop),
            LinkStatus::ID => f.parse().ok().map(Down::Link),
            BenchStatus::ID => f.parse().ok().map(Down::Bench),
            _ => Some(Down::Other),
        }
    }
}

impl Session {
    pub fn new(port: Box<dyn Port>) -> Self {
        Self {
            port,
            rx: Receiver::default(),
            sent: Sent::default(),
            tx: Vec::with_capacity(512),
            running: false,
            reply_timeout: REPLY_TIMEOUT,
        }
    }

    /// [`Session::start`] on a board that flies `p`: uploads what differs
    /// first (M7).
    pub fn start_with(&mut self, p: &CoreParams) -> Result<()> {
        // Ends a session an earlier program left running, armed perhaps, and
        // shows that this is HIL firmware: a flight build must not get the
        // simulator's parameters.
        self.port.write_all(&[0])?;
        self.rx = Receiver::default();
        self.send(&HilControl::stop())?;
        self.wait_hil(|h| !h.running)?;
        params::upload(&mut *self.port, p)?;
        self.start()
    }

    /// Put the board's flight core in its boot state and let it take sensor
    /// frames. Fails if nothing answers, or the firmware isn't a `hil` build.
    pub fn start(&mut self) -> Result<()> {
        // A delimiter first: ends whatever half frame an aborted run left in
        // the board's deframer.
        self.port.write_all(&[0])?;
        self.rx = Receiver::default();
        self.send(&HilControl::start())?;
        self.wait_hil(|h| h.running && h.imu_frames == 0)?;
        // Counted from here: whatever was in flight before the start isn't
        // this session's.
        let hil = self.rx.stats.hil;
        self.rx.stats = Stats {
            hil,
            ..Stats::default()
        };
        self.rx.command = None;
        self.rx.modes.clear();
        self.sent = Sent::default();
        self.running = true;
        self.send(&PropsOffAck::new())
    }

    /// Wait for a `HilStatus` that satisfies `ok`.
    fn wait_hil(&mut self, ok: impl Fn(&HilStatus) -> bool) -> Result<()> {
        let deadline = Instant::now() + START_TIMEOUT;
        loop {
            self.poll()?;
            if self.rx.stats.hil.as_ref().is_some_and(&ok) {
                return Ok(());
            }
            if Instant::now() > deadline {
                return Err(Error::NoBoard(if self.rx.frames > 0 {
                    "the board is sending, but it isn't HIL firmware: flash it with \
                     `cargo run --release --features hil` in fsw/boards/nucleo-f767zi"
                        .into()
                } else {
                    "nothing is answering on the link: is the board powered, and is another \
                     program (fc-link) using the port?"
                        .into()
                }));
            }
        }
    }

    /// One lockstep step. Returns the board's command for it.
    pub fn step(&mut self, i: &Inputs) -> Result<ActuatorCommand> {
        self.queue_slow(i);
        self.queue(&i.imu);
        let t0 = Instant::now();
        self.flush()?;
        let cmd = self.wait_command(i.imu.t_us, self.reply_timeout)?;
        self.rx.stats.steps += 1;
        self.rx
            .stats
            .round_trip_us
            .push(t0.elapsed().as_micros() as u32);
        Ok(cmd)
    }

    /// Wait for the command that echoes `t_us`.
    pub fn wait_command(&mut self, t_us: u64, timeout: Duration) -> Result<ActuatorCommand> {
        let deadline = Instant::now() + timeout;
        loop {
            self.poll()?;
            if let Some(c) = self.rx.command.filter(|c| c.t_us == t_us) {
                return Ok(c);
            }
            if Instant::now() > deadline {
                return Err(Error::NoReply { t_us });
            }
        }
    }

    /// End the session: the board commands the motors off.
    pub fn stop(&mut self) -> Result<()> {
        if !std::mem::take(&mut self.running) {
            return Ok(());
        }
        self.send(&HilControl::stop())?;
        // Its final HilStatus.
        let deadline = Instant::now() + Duration::from_millis(500);
        while self.rx.stats.hil.is_none_or(|h| h.running) && Instant::now() < deadline {
            self.poll()?;
        }
        Ok(())
    }

    /// Forget the session without telling the board, as if the PC had died.
    pub fn abandon(&mut self) {
        self.running = false;
    }

    /// Read and decode what has arrived.
    pub fn poll(&mut self) -> Result<()> {
        let mut buf = [0u8; 4096];
        let n = self.port.read(&mut buf)?;
        self.rx.feed(&buf[..n]);
        Ok(())
    }

    /// Send bytes as they are (fault injection).
    pub fn send_raw(&mut self, bytes: &[u8]) -> Result<()> {
        self.rx.stats.bytes_up += bytes.len() as u64;
        Ok(self.port.write_all(bytes)?)
    }

    pub fn send<M: Message>(&mut self, m: &M) -> Result<()> {
        self.queue(m);
        self.flush()
    }

    pub fn stats(&self) -> &Stats {
        &self.rx.stats
    }

    /// Newest command, whatever step it belongs to.
    pub fn last_command(&self) -> Option<ActuatorCommand> {
        self.rx.command
    }

    /// `FlightMode`s that arrived since the last call. The board sends them on
    /// a change (at most every 10 ms) and every 100 ms, after the command of
    /// their step; `t_us` says which step that was.
    pub fn take_modes(&mut self) -> Vec<FlightMode> {
        std::mem::take(&mut self.rx.modes)
    }

    fn queue<M: Message>(&mut self, m: &M) {
        self.tx.extend_from_slice(&wire(m));
    }

    fn flush(&mut self) -> Result<()> {
        let tx = std::mem::take(&mut self.tx);
        let r = self.send_raw(&tx);
        self.tx = tx;
        self.tx.clear();
        r
    }

    /// The slow sensor, RC and battery frames that are due (ICD-007).
    fn queue_slow(&mut self, i: &Inputs) {
        for (last, new) in [
            (&mut self.sent.mag, wire(&i.mag)),
            (&mut self.sent.baro, wire(&i.baro)),
            (&mut self.sent.gps, wire(&i.gps)),
        ] {
            if *last != new {
                self.tx.extend_from_slice(&new);
                *last = new;
            }
        }
        let now = i.imu.t_us;
        let rc = wire(&RcInput { t_us: 0, ..i.rc });
        let rc_due = self.sent.rc.as_ref().is_none_or(|(last, at)| {
            let gap = now.saturating_sub(*at);
            gap >= RC_MAX_GAP_US || (*last != rc && gap >= RC_MIN_GAP_US)
        });
        if rc_due {
            self.sent.rc = Some((rc, now));
            self.queue(&i.rc);
        }
        let battery = wire(&BatteryStatus {
            t_us: 0,
            ..i.battery
        });
        let battery_due = self.sent.battery.as_ref().is_none_or(|(last, at)| {
            *last != battery || now.saturating_sub(*at) >= BATTERY_MAX_GAP_US
        });
        if battery_due {
            self.sent.battery = Some((battery, now));
            self.queue(&i.battery);
        }
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        let _ = self.stop();
    }
}
