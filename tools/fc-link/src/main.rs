//! `fc-link`: records the flight controller's engineering link (FW-1 WP7,
//! ICD-007) from the ST-LINK virtual COM port into one CSV per message type,
//! ready for `readtable` in MATLAB. Prints link health and load once a
//! second, and writes the CSVs out every second, so they survive a run that
//! doesn't end with Ctrl-C.
//!
//! ```text
//! fc-link                          # find the ST-LINK port, record until Ctrl-C
//! fc-link --duration 600 --raw     # 10 minutes, also keep the raw bytes
//! fc-link --replay logs/run-1/raw.bin --out logs/replayed
//! fc-link --list
//! fc-link --props-off              # also let the board arm (RC throttle passthrough)
//! fc-link motor-test               # motors 1-4, Enter for each, 10 % for 3 s
//! fc-link motor-test -m 3 -v 0.12  # motor 3 only, 12 %
//! fc-link rtt                      # link round trip vs the link_rtt example (M6 WP0)
//! fc-link rtt --rate 1000          # 1 kHz stream instead of lockstep
//! fc-link param list rate          # stored parameters (M7): show, change, keep
//! fc-link param set rate.kp 0.2 0.2 0.4 --save
//! fc-link param export quad.toml   # and `import` puts it on a board
//! fc-link cal accel                # calibrate (M7): then `cal level`, `cal mag`
//! fc-link cal check                # how well the calibration fits
//! ```
//!
//! Bench arming (FW-2 WP4): with `--props-off` or `motor-test` the tool also
//! talks back to the board (ICD-007 uplink): it confirms the props are off,
//! sends a heartbeat every 100 ms, and runs motor tests. The board arms only
//! on the RC arm switch, and stops a motor test if this tool stops.

mod bench;
mod cal;
mod csv;
mod param;
mod record;
mod rtt;

use clap::{Parser, Subcommand};
use record::{DirSink, Recorder, Stats};
use std::io::{Read, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// ST's USB vendor ID; the Nucleo's ST-LINK V3 VCP enumerates under it.
const ST_VID: u16 = 0x0483;

#[derive(Parser)]
#[command(version, about)]
struct Args {
    /// Serial port. Default: the one ST-LINK port found (macOS/Windows).
    #[arg(long, short)]
    port: Option<String>,
    /// Must match the firmware's `LINK_BAUD` (2 Mbaud since FW-2 WP5).
    #[arg(long, short, default_value_t = 2_000_000)]
    baud: u32,
    /// Output directory. Default: logs/run-<unix time>.
    #[arg(long, short)]
    out: Option<PathBuf>,
    /// Stop after this many seconds. Default: until Ctrl-C.
    #[arg(long, short)]
    duration: Option<f64>,
    /// Also save the raw byte stream as raw.bin, for --replay.
    #[arg(long)]
    raw: bool,
    /// Decode a raw.bin capture instead of reading a port.
    #[arg(long, conflicts_with_all = ["port", "raw"])]
    replay: Option<PathBuf>,
    /// Expected IMU rate, for counting gaps in t_us.
    #[arg(long, default_value_t = 1000)]
    imu_hz: u32,
    /// No once-a-second status lines.
    #[arg(long, short)]
    quiet: bool,
    /// List serial ports and exit.
    #[arg(long)]
    list: bool,
    /// Confirm the props are OFF, so the board may arm on the RC switch
    /// (FW-2 WP4 bench arming: throttle passthrough, capped at 20 %).
    #[arg(long, conflicts_with = "replay")]
    props_off: bool,
    #[command(subcommand)]
    cmd: Option<Cmd>,
}

#[derive(Subcommand)]
enum Cmd {
    /// Spin motors one at a time, PROPS OFF. Arm with the RC switch (throttle
    /// low) when asked, then press Enter to spin each motor (the others stay
    /// stopped), `r` + Enter to spin the last one again, `q` + Enter to quit.
    /// The board caps a test at 15 % and 3 s.
    MotorTest {
        /// ICD-005 motor number: 1 FR, 2 RL, 3 FL, 4 RR. Default: 1, 2, 3, 4 in turn.
        #[arg(long, short, value_parser = clap::value_parser!(u8).range(1..=4))]
        motor: Option<u8>,
        /// Motor command, 0..0.15 (before the ESC idle offset).
        #[arg(long, short, default_value_t = 0.10)]
        value: f32,
        /// Seconds per motor, at most 3.
        #[arg(long, short, default_value_t = 3.0)]
        seconds: f32,
    },
    /// Read and change the board's stored parameters (ICD-005).
    #[command(subcommand)]
    Param(param::ParamCmd),
    /// Calibrate the accelerometer and the compass (ICD-005 `cal.*`).
    #[command(subcommand)]
    Cal(cal::CalCmd),
    /// Link round trip (M6 WP0) against the board's `link_rtt` example
    /// (`cargo run --release --example link_rtt`). Not for the main firmware.
    Rtt {
        /// Requests per second; 0 = lockstep (next request when the reply arrives).
        #[arg(long, short, default_value_t = 0)]
        rate: u32,
        /// Request size in bytes, delimiter included. 61 = worst-case `ImuSample`.
        #[arg(long, default_value_t = 61)]
        size: usize,
        /// Reply size in bytes, delimiter included. 50 = worst-case `ActuatorCommand`.
        #[arg(long, default_value_t = 50)]
        reply: usize,
        /// Length of the run.
        #[arg(long, short, default_value_t = 30.0)]
        seconds: f64,
        /// Write every round trip (seq, sent_us, rtt_us) to this CSV.
        #[arg(long)]
        csv: Option<PathBuf>,
    },
}

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn main() -> Result<()> {
    let args = Args::parse();
    if args.list {
        return list_ports();
    }
    if let Some(Cmd::Rtt {
        rate,
        size,
        reply,
        seconds,
        csv,
    }) = &args.cmd
    {
        let port = match &args.port {
            Some(p) => p.clone(),
            None => find_stlink()?,
        };
        return rtt::run(&rtt::Options {
            port,
            baud: args.baud,
            rate: *rate,
            size: *size,
            reply: *reply,
            seconds: *seconds,
            csv: csv.clone(),
        });
    }

    if let Some(Cmd::Param(cmd)) = &args.cmd {
        let port = match &args.port {
            Some(p) => p.clone(),
            None => find_stlink()?,
        };
        return param::run(&port, args.baud, cmd);
    }
    if let Some(Cmd::Cal(cmd)) = &args.cmd {
        let port = match &args.port {
            Some(p) => p.clone(),
            None => find_stlink()?,
        };
        return cal::run(&port, args.baud, cmd);
    }

    let out = args.out.clone().unwrap_or_else(|| {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs();
        PathBuf::from(format!("logs/run-{now}"))
    });
    let plan = match &args.cmd {
        Some(Cmd::MotorTest {
            motor,
            value,
            seconds,
        }) => {
            if !(0.0..=0.15).contains(value) {
                return Err("--value must be 0..0.15".into());
            }
            if !(0.1..=3.0).contains(seconds) {
                return Err("--seconds must be 0.1..3".into());
            }
            Some(bench::TestPlan {
                motors: motor.map_or_else(|| vec![1, 2, 3, 4], |m| vec![m]),
                value: *value,
                duration: Duration::from_secs_f32(*seconds),
            })
        }
        Some(Cmd::Rtt { .. } | Cmd::Param(_) | Cmd::Cal(_)) | None => None,
    };
    if args.replay.is_some() && plan.is_some() {
        return Err("motor-test needs a board, not --replay".into());
    }
    let motor_test = plan.is_some();
    let mut uplink = if plan.is_some() || args.props_off {
        if !args.props_off && !confirm_props_off()? {
            return Err("not confirmed; nothing sent".into());
        }
        Some(bench::Uplink::new(plan))
    } else {
        None
    };

    let mut rec = Recorder::new(DirSink::new(out.clone())?, args.imu_hz);

    if let Some(path) = &args.replay {
        let bytes = std::fs::read(path)?;
        rec.feed(&bytes, 0.0)?;
        rec.flush()?;
        summary(&rec, None, &out, args.baud, None);
        return Ok(());
    }

    let port_name = match &args.port {
        Some(p) => p.clone(),
        None => find_stlink()?,
    };
    let mut port = serialport::new(&port_name, args.baud)
        .timeout(Duration::from_millis(50))
        .open()
        .map_err(|e| format!("can't open {port_name}: {e}"))?;
    // Drop whatever queued up before we started, so the first rows aren't
    // stale frames from the last run. Clearing the OS buffer isn't enough:
    // the ST-LINK keeps its own buffer and hands it over after the clear
    // (bench 2026-11-03: five old samples, a false 82 s gap). So read and
    // throw away for a moment, then clear once more.
    let _ = port.clear(serialport::ClearBuffer::Input);
    let drain_until = Instant::now() + Duration::from_millis(100);
    let mut junk = [0u8; 4096];
    while Instant::now() < drain_until {
        let _ = port.read(&mut junk);
    }
    let _ = port.clear(serialport::ClearBuffer::Input);

    let mut raw = if args.raw {
        Some(std::io::BufWriter::new(std::fs::File::create(
            out.join("raw.bin"),
        )?))
    } else {
        None
    };

    let stop = Arc::new(AtomicBool::new(false));
    {
        let stop = stop.clone();
        ctrlc::set_handler(move || stop.store(true, Ordering::SeqCst))?;
    }

    // Motor test: the operator answers prompts on stdin, one line each. A
    // thread blocks on stdin so the read loop never does.
    let keys = motor_test.then(|| {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            for line in std::io::stdin().lines() {
                let Ok(line) = line else { break };
                match bench::Key::parse(&line) {
                    Some(k) => {
                        if tx.send(k).is_err() {
                            break;
                        }
                    }
                    None => eprintln!("(Enter = spin, r = again, q = quit)"),
                }
            }
        });
        rx
    });
    // The 1 Hz status line would bury the prompts.
    let quiet = args.quiet || motor_test;

    eprintln!(
        "fc-link: {port_name} at {} baud -> {}  (Ctrl-C to stop)",
        args.baud,
        out.display()
    );
    let start = Instant::now();
    let mut next_print = start + Duration::from_secs(1);
    let mut load = Load::default();
    let mut buf = [0u8; 4096];

    while !stop.load(Ordering::SeqCst) {
        if let Some(d) = args.duration {
            if start.elapsed().as_secs_f64() >= d {
                break;
            }
        }
        match port.read(&mut buf) {
            Ok(0) => {}
            Ok(n) => {
                let pc_s = start.elapsed().as_secs_f64();
                if let Some(w) = raw.as_mut() {
                    w.write_all(&buf[..n])?;
                }
                rec.feed(&buf[..n], pc_s)?;
            }
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) => {
                eprintln!("\nfc-link: read failed: {e}");
                break;
            }
        }
        if let Some(u) = uplink.as_mut() {
            let key = keys.as_ref().and_then(|k| k.try_recv().ok());
            let t = u.tick(start.elapsed(), rec.last_bench.as_ref(), key);
            for w in &t.send {
                if let Err(e) = port.write_all(w) {
                    eprintln!("\nfc-link: write failed: {e}");
                }
            }
            for line in &t.say {
                println!("{:6.1} s  {line}", start.elapsed().as_secs_f64());
            }
            if t.finished {
                // Give the last frames a moment, then stop recording.
                let _ = port.flush();
                break;
            }
        }
        if Instant::now() >= next_print {
            let window = rec.take_window();
            load.add(window.bytes);
            if !quiet {
                status_line(&rec, &window, start.elapsed(), args.baud);
            }
            // Write the CSVs out every second, so a run that ends any other
            // way than Ctrl-C (terminal closed, USB pulled) keeps its data.
            rec.flush()?;
            if let Some(w) = raw.as_mut() {
                w.flush()?;
            }
            next_print += Duration::from_secs(1);
        }
    }
    if uplink.is_some() {
        // Ctrl-C or the end of a run: stop any motor test before going.
        let _ = port.write_all(&bench::stop());
        let _ = port.flush();
    }

    rec.flush()?;
    if let Some(mut w) = raw {
        w.flush()?;
    }
    summary(&rec, Some(start.elapsed()), &out, args.baud, Some(&load));
    Ok(())
}

/// Link load per one-second window (FW-2 WP5).
#[derive(Default)]
struct Load {
    seconds: u64,
    bytes: u64,
    peak: u64,
}

impl Load {
    fn add(&mut self, bytes: u64) {
        // The first window includes the start-up drain; skip it.
        if self.seconds > 0 {
            self.bytes += bytes;
            self.peak = self.peak.max(bytes);
        }
        self.seconds += 1;
    }
}

/// Share of the link `bytes_per_s` takes at `baud`, 8N1 (10 bits a byte).
fn load_pct(bytes_per_s: f64, baud: u32) -> f64 {
    bytes_per_s * 10.0 * 100.0 / f64::from(baud)
}

fn status_line(rec: &Recorder<DirSink>, w: &Stats, t: Duration, baud: u32) {
    let imu = w.frames.get("ImuSample").copied().unwrap_or(0);
    let act = w.frames.get("ActuatorCommand").copied().unwrap_or(0);
    let errors = w.bad_frames + w.overflows + w.bad_payloads + w.icd_mismatches;
    let mut line = format!(
        "{:6.0} s  link {:5.1} kB/s {:3.0} %  imu {imu:4}/s  act {act:4}/s  gaps {}  board missed {}/{}  lost bytes {}  wire errors {errors}",
        t.as_secs_f64(),
        w.bytes as f64 / 1000.0,
        load_pct(w.bytes as f64, baud),
        w.imu_gap_samples,
        rec.board_imu_missed().map_or("-".into(), |m| m.to_string()),
        rec.board_actuator_missed()
            .map_or("-".into(), |m| m.to_string()),
        rec.link_bytes_lost().map_or("-".into(), |m| m.to_string()),
    );
    if let Some(m) = &rec.last_imu {
        line += &format!(
            "  accel [{:6.2} {:6.2} {:6.2}]  gyro [{:6.3} {:6.3} {:6.3}]{}",
            m.accel_b[0],
            m.accel_b[1],
            m.accel_b[2],
            m.gyro_b[0],
            m.gyro_b[1],
            m.gyro_b[2],
            if m.valid { "" } else { "  (invalid)" }
        );
    }
    if let Some(g) = &rec.last_gps {
        let n = w.frames.get("GpsFix").copied().unwrap_or(0);
        line += &format!(
            "  gps {n:2}/s fix {} sats {:2} hAcc {:.1} m{}",
            g.fix_type,
            g.num_sats,
            g.h_acc_m,
            if g.valid { "" } else { " (no fix)" }
        );
    }
    if let Some(m) = &rec.last_mag {
        let n = w.frames.get("MagSample").copied().unwrap_or(0);
        let f = m.field_b;
        let norm = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt();
        line += &format!(
            "  mag {n:3}/s [{:5.2} {:5.2} {:5.2}] |B| {norm:.2} G{}",
            f[0],
            f[1],
            f[2],
            if m.valid { "" } else { " (invalid)" }
        );
    }
    if let Some(b) = &rec.last_baro {
        let n = w.frames.get("BaroSample").copied().unwrap_or(0);
        line += &format!(
            "  baro {n:2}/s {:.1} Pa {:.2} C{}",
            b.pressure_pa,
            b.temp_c,
            if b.valid { "" } else { " (invalid)" }
        );
    }
    if let Some(l) = &rec.last_loop {
        line += &format!(
            "  loop {:.0} Hz step {:.1}/{:.1} us lat {:.1} us missed {} overruns {} timeouts {}",
            l.rate_hz,
            l.step_mean_us,
            l.step_max_us,
            l.latency_max_us,
            l.missed,
            l.overruns,
            l.imu_timeouts
        );
    }
    if let Some(b) = &rec.last_bench {
        line += &format!("  {}", bench::summary(b));
    }
    if w.icd_mismatches > 0 {
        line += "  ICD VERSION MISMATCH: rebuild fc-link from the firmware's commit";
    }
    println!("{line}");
}

fn summary(
    rec: &Recorder<DirSink>,
    elapsed: Option<Duration>,
    out: &std::path::Path,
    baud: u32,
    load: Option<&Load>,
) {
    let t = rec.totals();
    eprintln!();
    if let Some(e) = elapsed {
        eprintln!("recorded {:.1} s", e.as_secs_f64());
    }
    if let Some(l) = load.filter(|l| l.seconds > 1) {
        let mean = l.bytes as f64 / (l.seconds - 1) as f64;
        eprintln!(
            "link load at {baud} baud: mean {:.1} kB/s ({:.1} %), peak second {:.1} kB/s ({:.1} %)",
            mean / 1000.0,
            load_pct(mean, baud),
            l.peak as f64 / 1000.0,
            load_pct(l.peak as f64, baud)
        );
    }
    for (name, n) in &t.frames {
        eprintln!("  {name:14} {n}");
    }
    eprintln!(
        "  board actuator missed {}\n  link bytes lost      {}",
        rec.board_actuator_missed()
            .map_or("-".into(), |m| m.to_string()),
        rec.link_bytes_lost().map_or("-".into(), |m| m.to_string()),
    );
    eprintln!(
        "  IMU gaps (t_us)      {}\n  board IMU missed     {}\n  bad frames (CRC/COBS) {}\n  overflows            {}\n  bad payloads         {}\n  ICD mismatches       {}\n  unknown IDs          {}",
        t.imu_gap_samples,
        rec.board_imu_missed().map_or("-".into(), |m| m.to_string()),
        t.bad_frames,
        t.overflows,
        t.bad_payloads,
        t.icd_mismatches,
        t.unknown_ids
    );
    eprintln!("CSV files in {}", out.display());
}

/// Ask on the terminal. Only an exact "props off" counts.
fn confirm_props_off() -> Result<bool> {
    eprint!("Motors may spin. Are ALL PROPS OFF? Type 'props off' to continue: ");
    std::io::stderr().flush()?;
    let mut line = String::new();
    std::io::stdin().read_line(&mut line)?;
    Ok(line.trim().eq_ignore_ascii_case("props off"))
}

fn list_ports() -> Result<()> {
    for p in serialport::available_ports()? {
        match p.port_type {
            serialport::SerialPortType::UsbPort(u) => println!(
                "{}  USB {:04x}:{:04x} {}{}",
                p.port_name,
                u.vid,
                u.pid,
                u.product.unwrap_or_default(),
                if u.vid == ST_VID { "  <- ST-LINK" } else { "" }
            ),
            _ => println!("{}", p.port_name),
        }
    }
    Ok(())
}

fn find_stlink() -> Result<String> {
    let mut st: Vec<String> = serialport::available_ports()?
        .into_iter()
        .filter(
            |p| matches!(&p.port_type, serialport::SerialPortType::UsbPort(u) if u.vid == ST_VID),
        )
        .map(|p| p.port_name)
        .collect();
    // macOS lists each port twice; the cu.* one doesn't wait for carrier.
    st.retain(|n| !n.starts_with("/dev/tty.usbmodem"));
    match st.len() {
        1 => Ok(st.remove(0)),
        0 => Err(
            "no ST-LINK serial port found; plug in the Nucleo or pass --port (see --list)".into(),
        ),
        _ => Err(format!("several ST-LINK ports: {st:?}; pick one with --port").into()),
    }
}
