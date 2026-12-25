//! Where the bytes go: the board's ST-LINK serial port, or the virtual board.

use crate::virtual_board::VirtualBoard;
use crate::{Error, Result};
use std::io::{ErrorKind, Read, Write};
use std::time::{Duration, Instant};

/// Same as the firmware's `board::LINK_BAUD`.
pub const LINK_BAUD: u32 = 2_000_000;
/// The port name that selects [`VirtualBoard`].
pub const VIRTUAL: &str = "virtual";
/// ST's USB vendor ID.
const ST_VID: u16 = 0x0483;
/// Longest a read blocks with nothing arriving.
const READ_TIMEOUT: Duration = Duration::from_millis(5);

pub trait Port: Send {
    /// Read what has arrived, waiting a few ms at most. `Ok(0)`: nothing.
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize>;
    fn write_all(&mut self, bytes: &[u8]) -> std::io::Result<()>;
}

struct Serial(Box<dyn serialport::SerialPort>);

impl Port for Serial {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        match self.0.read(buf) {
            Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::Interrupted) => Ok(0),
            r => r,
        }
    }

    fn write_all(&mut self, bytes: &[u8]) -> std::io::Result<()> {
        self.0.write_all(bytes)
    }
}

/// Open `name`: a serial port, `virtual`, or empty for the one ST-LINK found.
pub fn open(name: &str, baud: u32) -> Result<Box<dyn Port>> {
    if name == VIRTUAL {
        return Ok(Box::new(VirtualBoard::new()));
    }
    let name = if name.is_empty() {
        find_stlink()?
    } else {
        name.to_string()
    };
    let mut port = serialport::new(&name, baud)
        .timeout(READ_TIMEOUT)
        .open()
        .map_err(|e| Error::Port(format!("can't open {name}: {e}")))?;
    // The ST-LINK keeps its own buffer and hands it over after a clear (see
    // tools/fc-link), so read and discard for a moment too.
    let _ = port.clear(serialport::ClearBuffer::Input);
    let until = Instant::now() + Duration::from_millis(100);
    let mut junk = [0u8; 4096];
    while Instant::now() < until {
        let _ = port.read(&mut junk);
    }
    Ok(Box::new(Serial(port)))
}

fn find_stlink() -> Result<String> {
    let ports = serialport::available_ports().map_err(|e| Error::Port(e.to_string()))?;
    let mut st: Vec<String> = ports
        .into_iter()
        .filter(
            |p| matches!(&p.port_type, serialport::SerialPortType::UsbPort(u) if u.vid == ST_VID),
        )
        .map(|p| p.port_name)
        // macOS lists each port twice; the cu.* one doesn't wait for carrier.
        .filter(|n| !n.starts_with("/dev/tty.usbmodem"))
        .collect();
    match st.len() {
        1 => Ok(st.remove(0)),
        0 => Err(Error::Port(
            "no ST-LINK serial port found; plug in the Nucleo or name the port".into(),
        )),
        _ => Err(Error::Port(format!(
            "several ST-LINK ports, name one: {st:?}"
        ))),
    }
}
