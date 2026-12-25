//! The PC side of ICD-007 "Parameters" (M7), for any byte link: `fc-link`
//! uses it on the serial port, `fc-hil` to upload the simulated vehicle, and
//! a configurator can use it over whatever it connects with ([`Link`]).
//!
//! It knows no parameter by itself: names, ranges and defaults come from the
//! board. Lost frames are asked for again, so a noisy or slow link only makes
//! it slower.

pub mod file;

use fc_frame::{Deframer, Frame, MAX_WIRE_LEN};
use fc_msgs::{
    Message, ParamAck, ParamCommand, ParamInfo, ParamRequest, ParamResult, ParamStatus, ParamValue,
    ParamWrite,
};
use std::time::{Duration, Instant};

/// No answer for this long: ask again.
const RETRY_AFTER: Duration = Duration::from_millis(300);
/// How often to ask before giving up.
const TRIES: usize = 5;

/// Where the bytes go.
pub trait Link {
    /// Read what has arrived, waiting some ms at most. `Ok(0)`: nothing.
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize>;
    fn write_all(&mut self, bytes: &[u8]) -> std::io::Result<()>;
}

#[derive(Debug)]
pub enum Error {
    Io(std::io::Error),
    /// The board doesn't answer parameter requests.
    NoAnswer,
    /// No parameter has this name.
    NoSuchParameter(String),
    /// Wrong number of values for a parameter.
    Length {
        name: String,
        want: usize,
        got: usize,
    },
    /// The board said no. `about` is the parameter concerned, if one is.
    Refused {
        why: Option<ParamResult>,
        about: Option<String>,
    },
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Io(e) => write!(f, "link: {e}"),
            Error::NoAnswer => f.write_str(
                "the board doesn't answer parameter requests: is it connected, and is its \
                 firmware from M7 or later?",
            ),
            Error::NoSuchParameter(n) => write!(f, "no parameter is called {n}"),
            Error::Length { name, want, got } => {
                write!(f, "{name} takes {want} value(s), not {got}")
            }
            Error::Refused { why, about } => {
                if let Some(a) = about {
                    write!(f, "{a}: ")?;
                }
                f.write_str(explain(*why))
            }
        }
    }
}

impl std::error::Error for Error {}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Io(e)
    }
}

fn explain(r: Option<ParamResult>) -> &'static str {
    use ParamResult as R;
    match r {
        Some(R::Ok) => "ok",
        Some(R::WrongTable) => "the board restarted with another firmware; connect again",
        Some(R::Unknown) => "the board doesn't know this parameter, element or command",
        Some(R::NotANumber) => "not a usable number (whole numbers only for this parameter?)",
        Some(R::OutOfRange) => "out of range",
        Some(R::Conflict) => "doesn't fit together with the other values",
        Some(R::Armed) => "not while armed",
        Some(R::NotApplied) => "there are staged changes; apply or discard them first",
        Some(R::FlashError) => "writing the flash failed; what was saved before is still there",
        Some(R::FlashFull) => "no room for another save until the board restarts",
        Some(R::NoStorage) => "this firmware build doesn't store parameters",
        Some(R::Busy) => "the control loop didn't take the new values",
        None => "refused for a reason this program doesn't know",
    }
}

pub type Result<T> = std::result::Result<T, Error>;

/// Element type (ICD-007 `ParamInfo.kind`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    F32,
    F64,
    U8,
    Bool,
    /// From a newer firmware.
    Other(u8),
}

/// One parameter as the board describes it, with its values.
#[derive(Clone, Debug, PartialEq)]
pub struct Param {
    pub index: u16,
    pub name: String,
    pub unit: String,
    pub kind: Kind,
    /// Takes effect at the next boot.
    pub needs_reboot: bool,
    pub min: f64,
    pub max: f64,
    /// The staged values: what the next apply makes the vehicle fly.
    pub values: Vec<f64>,
    pub defaults: Vec<f64>,
}

impl Param {
    pub fn is_default(&self) -> bool {
        self.values == self.defaults
    }
}

/// A connected board.
pub struct Client<L> {
    link: L,
    rx: Deframer,
    status: ParamStatus,
    infos: Vec<ParamInfo>,
}

enum Down {
    Status(ParamStatus),
    Info(ParamInfo),
    Value(ParamValue),
    Ack(ParamAck),
}

impl<L: Link> Client<L> {
    /// Ask for the board's parameter table.
    pub fn connect(mut link: L) -> Result<Self> {
        // A delimiter first: ends whatever half frame is in the board's
        // deframer.
        link.write_all(&[0])?;
        let mut c = Self {
            link,
            rx: Deframer::new(),
            status: ParamStatus::default(),
            infos: Vec::new(),
        };
        let n = usize::from(c.status()?.count);
        c.infos = c
            .collect(
                n,
                ParamRequest::INFO,
                |have: &mut [Option<ParamInfo>], d| match d {
                    Down::Info(i) => {
                        let slot = have.get_mut(usize::from(i.index));
                        slot.is_some_and(|s| s.replace(i).is_none())
                    }
                    _ => false,
                },
            )?
            .into_iter()
            .collect();
        Ok(c)
    }

    /// Ask for the board's current state.
    pub fn status(&mut self) -> Result<ParamStatus> {
        let ask = ParamRequest {
            what: ParamRequest::STATUS,
            ..Default::default()
        };
        self.status = self.ask(&ask, TRIES, |d| match d {
            Down::Status(s) => Some(s),
            _ => None,
        })?;
        Ok(self.status)
    }

    /// Every parameter with its staged values.
    pub fn params(&mut self) -> Result<Vec<Param>> {
        let lens: Vec<usize> = self.infos.iter().map(|i| usize::from(i.len)).collect();
        let values = self.collect(
            lens.len(),
            ParamRequest::VALUES,
            |have: &mut [Option<Partial>], d| {
                let Down::Value(v) = d else { return false };
                let i = usize::from(v.index);
                let (Some(slot), Some(&len)) = (have.get_mut(i), lens.get(i)) else {
                    return false;
                };
                slot.get_or_insert_with(|| Partial(vec![None; len])).put(v)
            },
        )?;
        Ok(self
            .infos
            .iter()
            .zip(values)
            .map(|(i, v)| Param {
                index: i.index,
                name: text(&i.name),
                unit: text(&i.unit),
                kind: match i.kind {
                    0 => Kind::F32,
                    1 => Kind::F64,
                    2 => Kind::U8,
                    3 => Kind::Bool,
                    k => Kind::Other(k),
                },
                needs_reboot: i.flags & 1 != 0,
                min: i.min,
                max: i.max,
                values: v.0.iter().flatten().map(|x| x.value).collect(),
                defaults: v.0.iter().flatten().map(|x| x.default).collect(),
            })
            .collect())
    }

    /// Stage new values for one parameter, all elements.
    pub fn stage(&mut self, name: &str, values: &[f64]) -> Result<()> {
        let (index, len) = self
            .infos
            .iter()
            .find(|i| text(&i.name) == name)
            .map(|i| (i.index, usize::from(i.len)))
            .ok_or_else(|| Error::NoSuchParameter(name.into()))?;
        if values.len() != len {
            return Err(Error::Length {
                name: name.into(),
                want: len,
                got: values.len(),
            });
        }
        for (e, &value) in values.iter().enumerate() {
            let w = ParamWrite {
                table: self.status.table,
                index,
                element: e as u8,
                value,
            };
            let a = self.ask(&w, TRIES, |d| match d {
                Down::Ack(a) if (a.op, a.index, a.element) == (0, index, w.element) => Some(a),
                _ => None,
            })?;
            self.accepted(&a)?;
        }
        Ok(())
    }

    /// Fly the staged set from now on.
    pub fn apply(&mut self) -> Result<()> {
        self.command(ParamCommand::APPLY)
    }

    /// Keep the applied set across power cycles.
    pub fn save(&mut self) -> Result<()> {
        self.command(ParamCommand::SAVE)
    }

    /// Drop the staged changes.
    pub fn discard(&mut self) -> Result<()> {
        self.command(ParamCommand::DISCARD)
    }

    /// Stage the firmware's defaults.
    pub fn stage_defaults(&mut self) -> Result<()> {
        self.command(ParamCommand::DEFAULTS)
    }

    /// Restart the board. This client is of no use afterwards.
    pub fn reboot(mut self) -> Result<()> {
        self.command(ParamCommand::REBOOT)
    }

    fn command(&mut self, op: u8) -> Result<()> {
        let c = ParamCommand {
            table: self.status.table,
            op,
        };
        // Repeating any of these does no harm but a second reboot.
        let tries = if op == ParamCommand::REBOOT { 1 } else { TRIES };
        let a = self.ask(&c, tries, |d| match d {
            Down::Ack(a) if a.op == op => Some(a),
            _ => None,
        })?;
        self.accepted(&a)
    }

    fn accepted(&self, a: &ParamAck) -> Result<()> {
        let why = ParamResult::from_u8(a.result);
        if why == Some(ParamResult::Ok) {
            return Ok(());
        }
        Err(Error::Refused {
            why,
            about: self.infos.get(usize::from(a.index)).map(|i| text(&i.name)),
        })
    }

    /// Send `m` until `answer` picks something out of what comes back.
    fn ask<M: Message, T>(
        &mut self,
        m: &M,
        tries: usize,
        mut answer: impl FnMut(Down) -> Option<T>,
    ) -> Result<T> {
        for _ in 0..tries {
            self.send(m)?;
            let until = Instant::now() + RETRY_AFTER;
            let mut found = None;
            while found.is_none() && Instant::now() < until {
                self.receive(|d| {
                    if found.is_none() {
                        found = answer(d);
                    }
                })?;
            }
            if let Some(t) = found {
                return Ok(t);
            }
        }
        Err(Error::NoAnswer)
    }

    /// Request `n` entries and ask again for those that don't arrive. `take`
    /// puts an answer in its slot and says whether it was new.
    fn collect<T: Entry>(
        &mut self,
        n: usize,
        what: u8,
        mut take: impl FnMut(&mut [Option<T>], Down) -> bool,
    ) -> Result<Vec<T>> {
        let mut have: Vec<Option<T>> = std::iter::repeat_with(|| None).take(n).collect();
        let missing = |have: &[Option<T>]| {
            let gap = |s: &Option<T>| !s.as_ref().is_some_and(T::complete);
            let first = have.iter().position(gap)?;
            let count = have[first..].iter().take_while(|s| gap(s)).count();
            Some((first as u16, count as u16))
        };
        let mut tries = 0;
        while let Some((first, count)) = missing(&have) {
            if tries == TRIES {
                return Err(Error::NoAnswer);
            }
            tries += 1;
            self.send(&ParamRequest { what, first, count })?;
            let mut last_new = Instant::now();
            while missing(&have).is_some() && last_new.elapsed() < RETRY_AFTER {
                let mut new = false;
                self.receive(|d| new |= take(&mut have, d))?;
                if new {
                    last_new = Instant::now();
                    tries = 0;
                }
            }
        }
        Ok(have.into_iter().flatten().collect())
    }

    fn send<M: Message>(&mut self, m: &M) -> Result<()> {
        let mut buf = [0u8; MAX_WIRE_LEN];
        // Every message fits MAX_WIRE_LEN (fc-frame's tests).
        let n = fc_frame::encode(m, &mut buf).expect("message fits a frame");
        Ok(self.link.write_all(&buf[..n])?)
    }

    /// Hand over whatever frames have arrived, of any kind: the board's
    /// ordinary messages, for calibration (`fc-calib`) or a display.
    pub fn listen(&mut self, mut each: impl FnMut(&Frame)) -> Result<()> {
        let mut buf = [0u8; 4096];
        let n = self.link.read(&mut buf)?;
        for &b in &buf[..n] {
            if let Some(Ok(f)) = self.rx.push(b) {
                each(&f);
            }
        }
        Ok(())
    }

    fn receive(&mut self, mut each: impl FnMut(Down)) -> Result<()> {
        self.listen(|f| {
            let d = match f.id {
                ParamStatus::ID => f.parse().map(Down::Status),
                ParamInfo::ID => f.parse().map(Down::Info),
                ParamValue::ID => f.parse().map(Down::Value),
                ParamAck::ID => f.parse().map(Down::Ack),
                _ => return,
            };
            if let Ok(d) = d {
                each(d);
            }
        })
    }
}

/// Something [`Client::collect`] gathers, possibly from several frames.
trait Entry {
    fn complete(&self) -> bool;
}

impl Entry for ParamInfo {
    fn complete(&self) -> bool {
        true
    }
}

struct Partial(Vec<Option<ParamValue>>);

impl Partial {
    fn put(&mut self, v: ParamValue) -> bool {
        let slot = self.0.get_mut(usize::from(v.element));
        slot.is_some_and(|s| s.replace(v).is_none())
    }
}

impl Entry for Partial {
    fn complete(&self) -> bool {
        self.0.iter().all(Option::is_some)
    }
}

/// A zero-padded ASCII field.
fn text(b: &[u8]) -> String {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    String::from_utf8_lossy(&b[..end]).into_owned()
}
