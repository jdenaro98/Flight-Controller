//! What the board does when the PC side misbehaves (M6 WP7), mid-flight.
//! Every case flies the built-in plant to an armed hover first, because a
//! motors-off check means nothing on a disarmed vehicle.

use crate::fly::{Loop, STEP_US};
use crate::port::{self, VIRTUAL};
use crate::session::{Inputs, Session};
use crate::{Error, Result};
use fc_msgs::ActuatorCommand;
use std::time::{Duration, Instant};

/// Sim time of each fault, s: armed since 10 s, climbing since 11 s.
const FAULT_AT_S: f64 = 13.5;
/// The board's timeout (`hil::HIL_TIMEOUT`), and what its answer may take on
/// top: the control task's 5 ms poll, the frame, USB.
const HIL_TIMEOUT: Duration = Duration::from_millis(500);
const MARGIN: Duration = Duration::from_millis(60);
/// A damaged step gets no answer; long enough to be sure, well inside the
/// timeout.
const NO_REPLY: Duration = Duration::from_millis(100);

pub struct Outcome {
    pub name: &'static str,
    pub passed: bool,
    pub detail: String,
}

pub fn run_all(port: &str, baud: u32) -> Result<Vec<Outcome>> {
    let mut out = Vec::new();
    {
        let mut s = Session::new(port::open(port, baud)?);
        out.push(sim_stops(&mut s)?);
        out.push(corrupt_frame(&mut s)?);
        out.push(dropped_step(&mut s)?);
        out.push(garbage(&mut s)?);
    }
    // Closing the port throws a virtual board away, so there is nothing to
    // ask afterwards.
    if port != VIRTUAL {
        out.push(port_closes(port, baud)?);
    }
    Ok(out)
}

/// Fly until the fault, armed and with the motors running.
fn hover(s: &mut Session) -> Result<Loop> {
    let mut l = Loop::new();
    s.start_with(l.params())?;
    let mut last = ActuatorCommand::default();
    for _ in 0..(FAULT_AT_S * 1e6) as u64 / STEP_US {
        last = step(s, &mut l)?;
    }
    if !(last.armed && last.motor[..4].iter().all(|&m| m > 0.0)) {
        return Err(Error::Setup(format!(
            "not flying at {FAULT_AT_S} s: {last:?}"
        )));
    }
    Ok(l)
}

fn step(s: &mut Session, l: &mut Loop) -> Result<ActuatorCommand> {
    let (i, _) = l.sense();
    let c = s.step(&i)?;
    l.plant.advance(&c);
    Ok(c)
}

/// The board's HIL counters as of now: it reports once a second.
fn fresh_status(s: &mut Session) -> Result<fc_msgs::HilStatus> {
    let before = s.stats().hil.map(|h| h.t_us);
    let deadline = Instant::now() + Duration::from_secs(3);
    loop {
        s.poll()?;
        match s.stats().hil {
            Some(h) if Some(h.t_us) != before => return Ok(h),
            _ if Instant::now() > deadline => {
                return Err(Error::NoBoard("no HilStatus for 3 s".into()))
            }
            _ => {}
        }
    }
}

/// [`fresh_status`] without letting the board time out meanwhile: a step every
/// 100 ms keeps it flying, and hardly moves sim time.
fn status_in_flight(s: &mut Session, l: &mut Loop) -> Result<fc_msgs::HilStatus> {
    let before = s.stats().hil.map(|h| h.t_us);
    for _ in 0..30 {
        let until = Instant::now() + HIL_TIMEOUT / 5;
        while Instant::now() < until {
            s.poll()?;
            if let Some(h) = s.stats().hil.filter(|h| Some(h.t_us) != before) {
                return Ok(h);
            }
        }
        step(s, l)?;
    }
    Err(Error::NoBoard("no HilStatus for 3 s".into()))
}

/// Send nothing: motors off after the HIL timeout, counted once, and they
/// stay off when the samples come back.
fn sim_stops(s: &mut Session) -> Result<Outcome> {
    let mut l = hover(s)?;
    let silent = Instant::now();
    let mut off_after = None;
    while silent.elapsed() < HIL_TIMEOUT * 2 {
        s.poll()?;
        if s.last_command().is_some_and(|c| !c.armed) {
            off_after = Some(silent.elapsed());
            break;
        }
    }
    let timeouts = fresh_status(s)?.timeouts;
    let mut rearmed = false;
    for _ in 0..1_000 {
        rearmed |= step(s, &mut l)?.armed;
    }
    s.stop()?;
    let in_time = off_after.is_some_and(|t| t >= HIL_TIMEOUT - MARGIN && t <= HIL_TIMEOUT + MARGIN);
    Ok(Outcome {
        name: "simulator stops",
        passed: in_time && timeouts == 1 && !rearmed,
        detail: format!(
            "motors off after {}, {timeouts} timeout(s) counted, {}",
            off_after.map_or("never".into(), |t| format!("{} ms", t.as_millis())),
            if rearmed {
                "RE-ARMED when samples came back"
            } else {
                "stayed off afterwards"
            }
        ),
    })
}

/// A frame damaged on the wire: dropped and counted, no command for it, and
/// the flight goes on when it is sent again.
fn corrupt_frame(s: &mut Session) -> Result<Outcome> {
    let mut l = hover(s)?;
    let bad_before = status_in_flight(s, &mut l)?.bad_frames;
    let (i, _) = l.sense();
    let mut buf = [0u8; fc_frame::MAX_WIRE_LEN];
    let n = fc_frame::encode(&i.imu, &mut buf).expect("ImuSample fits a frame");
    // Flip a bit mid-frame without making a delimiter.
    buf[n / 2] ^= if buf[n / 2] == 0x10 { 0x20 } else { 0x10 };
    s.send_raw(&buf[..n])?;
    let answered = s.wait_command(i.imu.t_us, NO_REPLY).is_ok();
    let armed = resend(s, &mut l, &i)?;
    let counted = status_in_flight(s, &mut l)?
        .bad_frames
        .wrapping_sub(bad_before);
    s.stop()?;
    Ok(Outcome {
        name: "corrupt ImuSample",
        passed: !answered && armed && counted == 1,
        detail: format!(
            "{}, {counted} bad frame(s) counted, {} after a resend",
            if answered { "ANSWERED" } else { "not answered" },
            still(armed)
        ),
    })
}

fn resend(s: &mut Session, l: &mut Loop, i: &Inputs) -> Result<bool> {
    let c = s.step(i)?;
    l.plant.advance(&c);
    fly_on(s, l)
}

fn still(armed: bool) -> &'static str {
    if armed {
        "still flying"
    } else {
        "DISARMED"
    }
}

/// 200 more steps, armed throughout.
fn fly_on(s: &mut Session, l: &mut Loop) -> Result<bool> {
    let mut armed = true;
    for _ in 0..200 {
        armed &= step(s, l)?.armed;
    }
    Ok(armed)
}

/// Whole steps lost: the core sees a longer `dt` and keeps flying.
fn dropped_step(s: &mut Session) -> Result<Outcome> {
    let mut l = hover(s)?;
    let mut armed = true;
    for _ in 0..20 {
        let hold = step(s, &mut l)?;
        let _ = l.sense();
        l.plant.advance(&hold);
        armed &= step(s, &mut l)?.armed;
    }
    armed &= fly_on(s, &mut l)?;
    s.stop()?;
    Ok(Outcome {
        name: "20 dropped steps",
        passed: armed && l.plant.tilt() < 0.5,
        detail: format!(
            "{}, tilt {:.1} deg",
            still(armed),
            l.plant.tilt().to_degrees()
        ),
    })
}

/// Noise longer than any frame, delimiters included.
fn garbage(s: &mut Session) -> Result<Outcome> {
    let mut l = hover(s)?;
    let bad_before = status_in_flight(s, &mut l)?.bad_frames;
    let mut x = 0x1234_5678u32;
    let mut noise: Vec<u8> = (0..1_000)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x as u8
        })
        .collect();
    noise.push(0);
    s.send_raw(&noise)?;
    let armed = fly_on(s, &mut l)?;
    let counted = status_in_flight(s, &mut l)?
        .bad_frames
        .wrapping_sub(bad_before);
    s.stop()?;
    Ok(Outcome {
        name: "1000 bytes of noise",
        passed: armed && counted > 0,
        detail: format!("{counted} bad frame(s) counted, {}", still(armed)),
    })
}

/// The PC program dies: to the board the same as the port closing. Reopen
/// without starting a session and ask what happened.
fn port_closes(port: &str, baud: u32) -> Result<Outcome> {
    let mut s = Session::new(port::open(port, baud)?);
    hover(&mut s)?;
    s.abandon();
    drop(s);
    std::thread::sleep(HIL_TIMEOUT + MARGIN);
    let mut s = Session::new(port::open(port, baud)?);
    let h = fresh_status(&mut s)?;
    s.send(&fc_msgs::HilControl::stop())?;
    Ok(Outcome {
        name: "port closed mid-flight",
        passed: h.running && h.timeouts == 1,
        detail: format!(
            "{} timeout(s) counted while nobody was connected",
            h.timeouts
        ),
    })
}
