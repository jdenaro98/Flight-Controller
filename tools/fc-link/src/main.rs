//! `fc-link`: records the flight controller's engineering link (FW-1 WP7,
//! ICD-007) from the ST-LINK virtual COM port into one CSV per message type,
//! ready for `readtable` in MATLAB. Prints link health once a second.
//!
//! ```text
//! fc-link                          # find the ST-LINK port, record until Ctrl-C
//! fc-link --duration 600 --raw     # 10 minutes, also keep the raw bytes
//! fc-link --replay logs/run-1/raw.bin --out logs/replayed
//! fc-link --list
//! ```

mod csv;
mod record;

use clap::Parser;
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
    /// Must match the firmware's `LINK_BAUD`.
    #[arg(long, short, default_value_t = 921_600)]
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
}

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn main() -> Result<()> {
    let args = Args::parse();
    if args.list {
        return list_ports();
    }

    let out = args.out.clone().unwrap_or_else(|| {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs();
        PathBuf::from(format!("logs/run-{now}"))
    });
    let mut rec = Recorder::new(DirSink::new(out.clone())?, args.imu_hz);

    if let Some(path) = &args.replay {
        let bytes = std::fs::read(path)?;
        rec.feed(&bytes, 0.0)?;
        rec.flush()?;
        summary(&rec, None, &out);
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

    eprintln!(
        "fc-link: {port_name} at {} baud -> {}  (Ctrl-C to stop)",
        args.baud,
        out.display()
    );
    let start = Instant::now();
    let mut next_print = start + Duration::from_secs(1);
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
        if Instant::now() >= next_print {
            let window = rec.take_window();
            if !args.quiet {
                status_line(&rec, &window, start.elapsed());
            }
            next_print += Duration::from_secs(1);
        }
    }

    rec.flush()?;
    if let Some(mut w) = raw {
        w.flush()?;
    }
    summary(&rec, Some(start.elapsed()), &out);
    Ok(())
}

fn status_line(rec: &Recorder<DirSink>, w: &Stats, t: Duration) {
    let imu = w.frames.get("ImuSample").copied().unwrap_or(0);
    let errors = w.bad_frames + w.overflows + w.bad_payloads + w.icd_mismatches;
    let mut line = format!(
        "{:6.0} s  imu {imu:4}/s  gaps {}  board missed {}  wire errors {errors}",
        t.as_secs_f64(),
        w.imu_gap_samples,
        rec.board_imu_missed().map_or("-".into(), |m| m.to_string()),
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
    if w.icd_mismatches > 0 {
        line += "  ICD VERSION MISMATCH: rebuild fc-link from the firmware's commit";
    }
    println!("{line}");
}

fn summary(rec: &Recorder<DirSink>, elapsed: Option<Duration>, out: &std::path::Path) {
    let t = rec.totals();
    eprintln!();
    if let Some(e) = elapsed {
        eprintln!("recorded {:.1} s", e.as_secs_f64());
    }
    for (name, n) in &t.frames {
        eprintln!("  {name:14} {n}");
    }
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
