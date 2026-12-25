//! `fc-link param`: read and change the board's stored parameters (M7,
//! ICD-005, ICD-007 "Parameters").

use crate::Result;
use clap::Subcommand;
use fc_msgs::{ParamStatus, ParamStored};
use fc_param_client::{file, Client, Link, Param};
use std::io::ErrorKind;
use std::path::PathBuf;
use std::time::{Duration, Instant};

#[derive(Subcommand)]
pub enum ParamCmd {
    /// Show parameters, `*` marks those changed from the firmware's default.
    List {
        /// Only names containing this.
        filter: Option<String>,
        /// Only parameters that differ from the default.
        #[arg(long, short)]
        changed: bool,
    },
    /// Change one parameter and use it at once (disarmed only). Give every
    /// element: `fc-link param set rate.kp 0.19 0.19 0.4`.
    Set {
        name: String,
        #[arg(required = true, allow_negative_numbers = true)]
        values: Vec<String>,
        /// Also keep it across power cycles.
        #[arg(long)]
        save: bool,
    },
    /// Keep the parameters in use across power cycles.
    Save,
    /// Go back to the firmware's defaults. That includes the sensor calibration:
    /// `export` first to keep it.
    Defaults {
        /// Also forget what is stored.
        #[arg(long)]
        save: bool,
    },
    /// Write the board's parameters to a file.
    Export {
        file: PathBuf,
        /// Every parameter, not only those changed from the default.
        #[arg(long)]
        all: bool,
    },
    /// Load a file written by `export` (or by hand). Parameters it doesn't
    /// mention keep their values. All of it is used, or nothing.
    Import {
        file: PathBuf,
        /// Start from the defaults, so the board ends up as the file says.
        #[arg(long)]
        reset: bool,
        /// Also keep them across power cycles.
        #[arg(long)]
        save: bool,
    },
    /// What the board has stored, applied and waiting.
    Status,
    /// Restart the board, for parameters that take effect at boot.
    Reboot,
}

pub struct Serial(Box<dyn serialport::SerialPort>);

impl Link for Serial {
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

pub fn run(port: &str, baud: u32, cmd: &ParamCmd) -> Result<()> {
    execute(connect(port, baud)?, cmd)
}

pub fn connect(port: &str, baud: u32) -> Result<Client<Serial>> {
    let mut port = serialport::new(port, baud)
        .timeout(Duration::from_millis(5))
        .open()
        .map_err(|e| format!("can't open {port}: {e}"))?;
    // The ST-LINK hands over old bytes after opening; an old answer must not
    // pass for a new one.
    let until = Instant::now() + Duration::from_millis(100);
    let mut junk = [0u8; 4096];
    while Instant::now() < until {
        let _ = port.read(&mut junk);
    }
    Ok(Client::connect(Serial(port))?)
}

fn execute<L: Link>(mut board: Client<L>, cmd: &ParamCmd) -> Result<()> {
    match cmd {
        ParamCmd::List { filter, changed } => {
            for p in board.params()? {
                let wanted = filter.as_ref().is_none_or(|f| p.name.contains(f.as_str()));
                if wanted && !(*changed && p.is_default()) {
                    println!("{}", line(&p));
                }
            }
        }
        ParamCmd::Set { name, values, save } => {
            let values = file::parse_values(&values.join(","))?;
            change(&mut board, *save, |b| Ok(b.stage(name, &values)?))?;
        }
        ParamCmd::Save => board.save()?,
        ParamCmd::Defaults { save } => {
            change(&mut board, *save, |b| Ok(b.stage_defaults()?))?;
        }
        ParamCmd::Export { file, all } => {
            let params = board.params()?;
            let text = file::write(params.iter().filter(|p| *all || !p.is_default()));
            std::fs::write(file, &text)?;
            println!("{} parameters in {}", text.lines().count(), file.display());
            return Ok(());
        }
        ParamCmd::Import { file, reset, save } => {
            let text = std::fs::read_to_string(file)?;
            let entries = file::read(&text).map_err(|e| format!("{}: {e}", file.display()))?;
            change(&mut board, *save, |b| {
                if *reset {
                    b.stage_defaults()?;
                }
                for (name, values) in &entries {
                    b.stage(name, values)?;
                }
                Ok(())
            })?;
            println!("{} parameters from {}", entries.len(), file.display());
        }
        ParamCmd::Status => {}
        ParamCmd::Reboot => {
            board.reboot()?;
            println!("the board is restarting");
            return Ok(());
        }
    }
    for l in describe(&board.status()?) {
        println!("{l}");
    }
    Ok(())
}

/// Stage with `edit`, apply, and save if asked. If anything is refused the
/// staged changes are dropped, so the board is as before.
fn change<L: Link>(
    board: &mut Client<L>,
    save: bool,
    edit: impl FnOnce(&mut Client<L>) -> Result<()>,
) -> Result<()> {
    let staged = edit(board).and_then(|()| Ok(board.apply()?));
    if let Err(e) = staged {
        let _ = board.discard();
        return Err(format!("{e}. Nothing was changed").into());
    }
    if save {
        board
            .save()
            .map_err(|e| format!("in use now, but not saved: {e}"))?;
    }
    Ok(())
}

fn line(p: &Param) -> String {
    let mark = if p.is_default() { ' ' } else { '*' };
    let mut l = format!(
        "{mark} {:24} {:32} {}",
        p.name,
        file::values_text(p.kind, &p.values),
        p.unit
    );
    if !p.is_default() {
        l += &format!("  (default {})", file::values_text(p.kind, &p.defaults));
    }
    if p.needs_reboot {
        l += "  [at boot]";
    }
    l.trim_end().to_string()
}

fn describe(s: &ParamStatus) -> Vec<String> {
    let mut out = Vec::new();
    match s.stored() {
        Some(ParamStored::None) => out.push("stored: nothing, the firmware's defaults".into()),
        Some(ParamStored::Loaded) => out.push("stored: ok".into()),
        Some(ParamStored::Partly) => out.push(format!(
            "stored: only partly usable ({} dropped), or a save was cut short",
            s.skipped
        )),
        Some(ParamStored::Unusable) => {
            out.push("stored: not usable, flying the firmware's defaults".into());
        }
        None => out.push("stored: unknown state, newer firmware than this program".into()),
    }
    if s.staged {
        out.push("some changes are staged but not in use".into());
    }
    if s.unsaved {
        out.push("in use but not saved: a power cycle undoes it (fc-link param save)".into());
    }
    if s.reboot_needed {
        out.push("some changes wait for a restart: save, then fc-link param reboot".into());
    }
    if s.arming_blocked {
        out.push(
            "THE BOARD WON'T ARM: check the values (fc-link param list), then fc-link param save"
                .into(),
        );
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_says_what_to_do() {
        let ok = ParamStatus {
            stored: ParamStored::Loaded as u8,
            ..Default::default()
        };
        assert_eq!(describe(&ok), ["stored: ok"]);
        let bad = ParamStatus {
            stored: ParamStored::Partly as u8,
            skipped: 2,
            arming_blocked: true,
            unsaved: true,
            ..Default::default()
        };
        let t = describe(&bad).join("\n");
        assert!(t.contains("2 dropped") && t.contains("WON'T ARM") && t.contains("not saved"));
    }
}
