//! `fc-link rtt` (M6 WP0): round trip of the engineering link, against the
//! board's `link_rtt` example (`fsw/boards/nucleo-h723zg/examples/link_rtt.rs`,
//! which documents the echo protocol). Decides whether lockstep HIL can run
//! on the ST-LINK VCP.
//!
//! Two modes:
//! - lockstep (`--rate 0`, default): send a request, wait for its reply, send
//!   the next. The step rate this reaches is the fastest lockstep HIL can go
//!   on this transport (real-time factor = steps/s / 1000).
//! - stream (`--rate N`): N requests per second regardless of replies, as a
//!   real-time paced HIL would send them; shows latency under load and drops.

use crate::Result;
use serialport::SerialPort;
use std::io::{Read, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// A request with no reply after this long counts as lost.
const LOST_AFTER: Duration = Duration::from_millis(100);
/// seq (8 hex) + reply length (4 hex).
const HEADER: usize = 12;
/// Same as the example's `MAX_FRAME`.
const MAX_FRAME: usize = 256;

pub struct Options {
    pub port: String,
    pub baud: u32,
    pub rate: u32,
    pub size: usize,
    pub reply: usize,
    pub seconds: f64,
    pub csv: Option<PathBuf>,
}

pub fn run(o: &Options) -> Result<()> {
    if !(HEADER + 1..=MAX_FRAME).contains(&o.size) {
        return Err(format!("--size must be {}..={MAX_FRAME}", HEADER + 1).into());
    }
    if !(9..=MAX_FRAME).contains(&o.reply) {
        return Err(format!("--reply must be 9..={MAX_FRAME}").into());
    }
    let mut port = open(&o.port, o.baud)?;
    let mode = if o.rate == 0 {
        "lockstep".to_string()
    } else {
        format!("stream at {} Hz", o.rate)
    };
    eprintln!(
        "rtt: {} on {} at {} baud, {} B requests, {} B replies, {} s",
        mode, o.port, o.baud, o.size, o.reply, o.seconds
    );

    let r = if o.rate == 0 {
        lockstep(&mut *port, o)?
    } else {
        stream(port, o)?
    };
    report(&r, o)?;
    Ok(())
}

/// One reply: request number, when it was sent and its round trip (µs since
/// the start of the run).
struct Sample {
    seq: u32,
    sent_us: u64,
    rtt_us: u64,
}

struct Run {
    sent: u32,
    samples: Vec<Sample>,
    bad: u32,
    elapsed: Duration,
}

fn open(name: &str, baud: u32) -> Result<Box<dyn SerialPort>> {
    let mut port = serialport::new(name, baud)
        .timeout(Duration::from_millis(5))
        .open()
        .map_err(|e| format!("can't open {name}: {e}"))?;
    // Same drain as the recorder: the ST-LINK hands over its own buffer
    // after a clear.
    let _ = port.clear(serialport::ClearBuffer::Input);
    let until = Instant::now() + Duration::from_millis(100);
    let mut junk = [0u8; 4096];
    while Instant::now() < until {
        let _ = port.read(&mut junk);
    }
    let _ = port.clear(serialport::ClearBuffer::Input);
    Ok(port)
}

fn request(seq: u32, size: usize, reply: usize) -> Vec<u8> {
    let mut f = format!("{seq:08x}{reply:04x}").into_bytes();
    f.resize(size - 1, b'p');
    f.push(0);
    f
}

/// Collects reply frames out of the byte stream.
#[derive(Default)]
struct Replies {
    frame: Vec<u8>,
}

impl Replies {
    /// Feed bytes; calls `on` with the sequence number of each reply (or
    /// `None` for a frame that isn't one).
    fn feed(&mut self, bytes: &[u8], mut on: impl FnMut(Option<u32>)) {
        for &b in bytes {
            if b != 0 {
                self.frame.push(b);
                continue;
            }
            let seq = (self.frame.len() >= 8)
                .then(|| std::str::from_utf8(&self.frame[..8]).ok())
                .flatten()
                .and_then(|s| u32::from_str_radix(s, 16).ok());
            on(seq);
            self.frame.clear();
        }
    }
}

fn lockstep(port: &mut dyn SerialPort, o: &Options) -> Result<Run> {
    let start = Instant::now();
    let end = start + Duration::from_secs_f64(o.seconds);
    let mut run = Run {
        sent: 0,
        samples: Vec::new(),
        bad: 0,
        elapsed: Duration::ZERO,
    };
    let mut rx = Replies::default();
    let mut buf = [0u8; 4096];
    let mut seq = 0u32;
    while Instant::now() < end {
        let req = request(seq, o.size, o.reply);
        let t0 = Instant::now();
        port.write_all(&req)?;
        run.sent += 1;
        let deadline = t0 + LOST_AFTER;
        let mut got = false;
        while !got && Instant::now() < deadline {
            let n = match port.read(&mut buf) {
                Ok(n) => n,
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => 0,
                Err(e) => return Err(e.into()),
            };
            let now = Instant::now();
            rx.feed(&buf[..n], |s| match s {
                Some(s) if s == seq => {
                    got = true;
                    run.samples.push(Sample {
                        seq,
                        sent_us: (t0 - start).as_micros() as u64,
                        rtt_us: (now - t0).as_micros() as u64,
                    });
                }
                // A late reply to an earlier (lost) request: ignore.
                Some(_) => {}
                None => run.bad += 1,
            });
        }
        seq = seq.wrapping_add(1);
    }
    run.elapsed = start.elapsed();
    Ok(run)
}

fn stream(mut port: Box<dyn SerialPort>, o: &Options) -> Result<Run> {
    let total = (o.seconds * o.rate as f64).ceil() as usize;
    // Send time of each request, ns since start + 1 (0 = not sent yet).
    let sent_at: Arc<Vec<AtomicU64>> = Arc::new((0..total).map(|_| AtomicU64::new(0)).collect());
    let done = Arc::new(AtomicBool::new(false));
    let start = Instant::now();

    let mut writer = port.try_clone()?;
    let writer_thread = {
        let sent_at = Arc::clone(&sent_at);
        let done = Arc::clone(&done);
        let (size, reply, rate) = (o.size, o.reply, o.rate);
        std::thread::spawn(move || -> std::io::Result<u32> {
            let period = Duration::from_secs_f64(1.0 / rate as f64);
            for (i, slot) in sent_at.iter().enumerate() {
                let due = start + period * i as u32;
                // Sleep most of the wait, spin the last bit for a steady rate.
                loop {
                    let now = Instant::now();
                    if now >= due {
                        break;
                    }
                    let left = due - now;
                    if left > Duration::from_micros(1500) {
                        std::thread::sleep(left - Duration::from_millis(1));
                    } else {
                        std::hint::spin_loop();
                    }
                }
                let req = request(i as u32, size, reply);
                slot.store(start.elapsed().as_nanos() as u64 + 1, Ordering::Release);
                writer.write_all(&req)?;
            }
            done.store(true, Ordering::Release);
            Ok(sent_at.len() as u32)
        })
    };

    let mut run = Run {
        sent: 0,
        samples: Vec::with_capacity(total),
        bad: 0,
        elapsed: Duration::ZERO,
    };
    let mut rx = Replies::default();
    let mut buf = [0u8; 4096];
    let mut drain_until: Option<Instant> = None;
    loop {
        if drain_until.is_none() && done.load(Ordering::Acquire) {
            drain_until = Some(Instant::now() + LOST_AFTER);
        }
        if drain_until.is_some_and(|t| Instant::now() >= t) {
            break;
        }
        let n = match port.read(&mut buf) {
            Ok(n) => n,
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => 0,
            Err(e) => return Err(e.into()),
        };
        let now_ns = start.elapsed().as_nanos() as u64;
        rx.feed(&buf[..n], |s| {
            let sent = s.and_then(|s| sent_at.get(s as usize).map(|t| (s, t)));
            match sent {
                Some((seq, t)) => {
                    let t = t.load(Ordering::Acquire);
                    if t == 0 {
                        run.bad += 1;
                    } else {
                        let sent_ns = t - 1;
                        run.samples.push(Sample {
                            seq,
                            sent_us: sent_ns / 1000,
                            rtt_us: now_ns.saturating_sub(sent_ns) / 1000,
                        });
                    }
                }
                None => run.bad += 1,
            }
        });
    }
    run.sent = writer_thread
        .join()
        .map_err(|_| "writer thread panicked")??;
    run.elapsed = start.elapsed() - LOST_AFTER;
    Ok(run)
}

fn report(r: &Run, o: &Options) -> Result<()> {
    let mut rtt: Vec<u64> = r.samples.iter().map(|s| s.rtt_us).collect();
    rtt.sort_unstable();
    let got = rtt.len() as u32;
    let lost = r.sent.saturating_sub(got);
    println!(
        "sent {}  replies {}  lost {}  bad frames {}  in {:.1} s",
        r.sent,
        got,
        lost,
        r.bad,
        r.elapsed.as_secs_f64()
    );
    if rtt.is_empty() {
        println!("no replies: is the board running the link_rtt example?");
        return Ok(());
    }
    let pct = |p: f64| rtt[((rtt.len() - 1) as f64 * p).round() as usize];
    let mean = rtt.iter().sum::<u64>() as f64 / rtt.len() as f64;
    println!(
        "round trip µs: min {}  mean {:.0}  p50 {}  p90 {}  p99 {}  p99.9 {}  max {}",
        rtt[0],
        mean,
        pct(0.5),
        pct(0.9),
        pct(0.99),
        pct(0.999),
        rtt[rtt.len() - 1]
    );
    let edges_us = [250, 500, 1000, 2000, 5000, 10_000, 20_000];
    let mut line = String::from("histogram:");
    let mut lo = 0;
    for &e in &edges_us {
        let n = rtt.iter().filter(|&&v| v >= lo && v < e).count();
        line += &format!("  <{:.2} ms {}", e as f64 / 1000.0, n);
        lo = e;
    }
    line += &format!("  >={} ms {}", lo / 1000, rtt.iter().filter(|&&v| v >= lo).count());
    println!("{line}");
    if o.rate == 0 {
        let steps = got as f64 / r.elapsed.as_secs_f64();
        println!(
            "lockstep: {:.0} steps/s = {:.2}x real time at 1 kHz",
            steps,
            steps / 1000.0
        );
    } else {
        let late = rtt.iter().filter(|&&v| v > 1000).count();
        println!(
            "stream: {} of {} replies ({:.2} %) took longer than one 1 ms step",
            late,
            got,
            100.0 * late as f64 / got as f64
        );
    }
    if let Some(path) = &o.csv {
        let mut w = std::io::BufWriter::new(std::fs::File::create(path)?);
        writeln!(w, "seq,sent_us,rtt_us")?;
        for s in &r.samples {
            writeln!(w, "{},{},{}", s.seq, s.sent_us, s.rtt_us)?;
        }
        w.flush()?;
        println!("samples in {}", path.display());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn request_layout() {
        let r = request(0x1a, 20, 50);
        assert_eq!(r.len(), 20);
        assert_eq!(&r[..12], b"0000001a0032");
        assert_eq!(*r.last().unwrap(), 0);
        assert!(r[..19].iter().all(|&b| b != 0));
    }

    #[test]
    fn replies_split_on_delimiter() {
        let mut rx = Replies::default();
        let mut seen = Vec::new();
        rx.feed(b"0000002arrr\0", |s| seen.push(s));
        rx.feed(b"000000", |s| seen.push(s));
        rx.feed(b"2brr\0xx\0", |s| seen.push(s));
        assert_eq!(seen, vec![Some(0x2a), Some(0x2b), None]);
    }
}
