//! Hardware in the loop, PC side (M6 WP3/WP4). Specified in
//! `docs/icd/ICD-007-engineering-link.md`, "HIL".
//!
//! [`session::Session`] flies the board's `hil` firmware in lockstep: each
//! step sends the due sensor frames, the `ImuSample` last, and waits for the
//! `ActuatorCommand` that echoes its time. On top of it:
//! - [`replay`]: the Simulink closed-loop vectors against the board;
//! - [`fly`]: a small built-in plant closes the loop without MATLAB, with the
//!   same core running on the PC as the reference;
//! - [`faults`]: what the board does when the PC stops, or frames are damaged;
//! - [`ffi`]: the C interface Simulink's HIL variant calls (`fc_hil.h`).
//!
//! [`virtual_board`] is a stand-in for the board that runs the same core
//! behind the same frames, so all of this is tested without hardware. Use it
//! anywhere a port is asked for with the name `virtual`.

pub mod faults;
pub mod ffi;
pub mod fly;
pub mod params;
pub mod port;
pub mod replay;
pub mod report;
pub mod session;
pub mod virtual_board;

pub type Result<T> = std::result::Result<T, Error>;

#[derive(Debug)]
pub enum Error {
    Io(std::io::Error),
    /// No usable port, or it can't be opened.
    Port(String),
    /// The board didn't confirm the session start.
    NoBoard(String),
    /// No `ActuatorCommand` for a step within the reply timeout.
    NoReply {
        t_us: u64,
    },
    /// Missing vectors, wrong parameters.
    Setup(String),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Io(e) => write!(f, "link: {e}"),
            Error::Port(s) | Error::NoBoard(s) | Error::Setup(s) => f.write_str(s),
            Error::NoReply { t_us } => write!(
                f,
                "the board didn't answer the step at sim time {:.3} s",
                *t_us as f64 * 1e-6
            ),
        }
    }
}

impl std::error::Error for Error {}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Io(e)
    }
}
