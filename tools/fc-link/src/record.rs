//! Turns the raw byte stream into CSV rows and link statistics. No I/O of
//! its own beyond the [`Sink`], so it is tested without a board.

use crate::csv::CsvRow;
use fc_frame::{Deframer, Error, Frame};
use fc_msgs::{
    ActuatorCommand, AllocationStatus, AttCtrlStatus, BaroSample, BatteryStatus, BenchStatus,
    FlightMode, GpsFix, HilStatus, HomePosition, ImuSample, LinkStatus, LoopStatus, MagSample, Message,
    ModeLogicStatus, ParamAck, ParamInfo, ParamStatus, ParamValue, PosCtrlStatus, RateCtrlStatus, RcInput, VehicleState,
};
use std::collections::BTreeMap;
use std::io::{self, Write};

/// Where CSV files go. Creating a file writes its header.
pub trait Sink {
    fn file(&mut self, name: &'static str, header: &str) -> io::Result<&mut dyn Write>;
    fn flush(&mut self) -> io::Result<()>;
}

/// Counts for one stretch of the recording. [`Recorder::take_window`] hands
/// out the counts since the last call; [`Recorder::totals`] keeps everything.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stats {
    /// Good frames per message name.
    pub frames: BTreeMap<&'static str, u64>,
    /// Frames that failed COBS, length or CRC checks (corrupted on the wire).
    pub bad_frames: u64,
    /// Frames longer than any message: lost delimiter or noise.
    pub overflows: u64,
    /// Good frames with an ICD version this tool doesn't know.
    pub icd_mismatches: u64,
    /// Good frames that failed to decode as their message.
    pub bad_payloads: u64,
    /// Good frames with an ID this tool doesn't know.
    pub unknown_ids: u64,
    /// IMU samples missing between consecutive `t_us`, from the gaps.
    pub imu_gap_samples: u64,
    /// Bytes received, good or not (FW-2 WP5 link load).
    pub bytes: u64,
}

pub struct Recorder<S: Sink> {
    sink: S,
    deframer: Deframer,
    line: String,
    imu_period_us: u64,
    last_imu_t: Option<u64>,
    window: Stats,
    totals: Stats,
    /// Newest of each, for the live display.
    pub last_imu: Option<ImuSample>,
    pub last_status: Option<LinkStatus>,
    pub last_gps: Option<GpsFix>,
    pub last_mag: Option<MagSample>,
    pub last_baro: Option<BaroSample>,
    pub last_loop: Option<LoopStatus>,
    pub last_bench: Option<BenchStatus>,
    pub last_rc: Option<RcInput>,
    /// Flight core (FW-3 WP8).
    pub last_state: Option<VehicleState>,
    pub last_mode: Option<FlightMode>,
    pub last_ml: Option<ModeLogicStatus>,
    /// The first `LinkStatus` seen, so the board's counters are taken from
    /// the start of this recording, not from its boot.
    first_status: Option<LinkStatus>,
    /// Bytes received before the frame being decoded, and before the first
    /// and newest `LinkStatus` frames: compared with the board's
    /// `bytes_sent` to find bytes lost on the way.
    rx_pos: u64,
    frame_start: u64,
    first_status_pos: u64,
    last_status_pos: u64,
    /// A delimiter has been seen. Until then the bytes are the tail of a
    /// frame sent before the recording started, so a failure isn't an error.
    synced: bool,
}

impl<S: Sink> Recorder<S> {
    /// `imu_rate_hz`: expected IMU rate, used to count gaps in `t_us`.
    pub fn new(sink: S, imu_rate_hz: u32) -> Self {
        Self {
            sink,
            deframer: Deframer::new(),
            line: String::with_capacity(256),
            imu_period_us: 1_000_000 / u64::from(imu_rate_hz.max(1)),
            last_imu_t: None,
            window: Stats::default(),
            totals: Stats::default(),
            last_imu: None,
            last_status: None,
            last_gps: None,
            last_mag: None,
            last_baro: None,
            last_loop: None,
            last_bench: None,
            last_state: None,
            last_mode: None,
            last_ml: None,
            last_rc: None,
            first_status: None,
            rx_pos: 0,
            frame_start: 0,
            first_status_pos: 0,
            last_status_pos: 0,
            synced: false,
        }
    }

    /// Process bytes as they arrive. `pc_s`: receive time, s since start.
    pub fn feed(&mut self, bytes: &[u8], pc_s: f64) -> io::Result<()> {
        let n = bytes.len() as u64;
        self.count(|s| s.bytes += n);
        for &b in bytes {
            self.rx_pos += 1;
            let joined_mid_frame = !self.synced;
            self.synced |= b == 0;
            // Copy the frame out so `self` is free for handling it.
            let frame = match self.deframer.push(b) {
                None => continue,
                Some(Ok(f)) => Ok((f.id, f.icd_major, f.payload.to_vec())),
                Some(Err(e)) => Err(e),
            };
            // `frame_start` is where this frame began until it is handled,
            // then where the next one begins.
            let start = std::mem::replace(&mut self.frame_start, self.rx_pos);
            match frame {
                Ok((id, icd_major, payload)) => {
                    let f = Frame {
                        id,
                        icd_major,
                        payload: &payload,
                    };
                    self.dispatch(&f, start, pc_s)?;
                }
                Err(_) if joined_mid_frame => {}
                Err(Error::Overflow) => self.count(|s| s.overflows += 1),
                Err(_) => self.count(|s| s.bad_frames += 1),
            }
        }
        Ok(())
    }

    fn count(&mut self, f: impl Fn(&mut Stats)) {
        f(&mut self.window);
        f(&mut self.totals);
    }

    fn dispatch(&mut self, f: &Frame<'_>, start: u64, pc_s: f64) -> io::Result<()> {
        match f.id {
            ImuSample::ID => {
                if let Some(m) = self.record::<ImuSample>(f, pc_s)? {
                    if let Some(prev) = self.last_imu_t {
                        let dt = m.t_us.saturating_sub(prev);
                        // Round to whole periods: jitter isn't a gap.
                        let periods = (dt + self.imu_period_us / 2) / self.imu_period_us;
                        let missing = periods.saturating_sub(1);
                        self.count(|s| s.imu_gap_samples += missing);
                    }
                    self.last_imu_t = Some(m.t_us);
                    self.last_imu = Some(m);
                }
            }
            LinkStatus::ID => {
                if let Some(m) = self.record::<LinkStatus>(f, pc_s)? {
                    if self.first_status.is_none() {
                        self.first_status = Some(m);
                        self.first_status_pos = start;
                    }
                    self.last_status = Some(m);
                    self.last_status_pos = start;
                }
            }
            MagSample::ID => {
                if let Some(m) = self.record::<MagSample>(f, pc_s)? {
                    self.last_mag = Some(m);
                }
            }
            BaroSample::ID => {
                if let Some(m) = self.record::<BaroSample>(f, pc_s)? {
                    self.last_baro = Some(m);
                }
            }
            GpsFix::ID => {
                if let Some(m) = self.record::<GpsFix>(f, pc_s)? {
                    self.last_gps = Some(m);
                }
            }
            LoopStatus::ID => {
                if let Some(m) = self.record::<LoopStatus>(f, pc_s)? {
                    self.last_loop = Some(m);
                }
            }
            ActuatorCommand::ID => drop(self.record::<ActuatorCommand>(f, pc_s)?),
            RcInput::ID => {
                if let Some(m) = self.record::<RcInput>(f, pc_s)? {
                    self.last_rc = Some(m);
                }
            }
            BenchStatus::ID => {
                if let Some(m) = self.record::<BenchStatus>(f, pc_s)? {
                    self.last_bench = Some(m);
                }
            }
            BatteryStatus::ID => drop(self.record::<BatteryStatus>(f, pc_s)?),
            HilStatus::ID => drop(self.record::<HilStatus>(f, pc_s)?),
            VehicleState::ID => {
                if let Some(m) = self.record::<VehicleState>(f, pc_s)? {
                    self.last_state = Some(m);
                }
            }
            FlightMode::ID => {
                if let Some(m) = self.record::<FlightMode>(f, pc_s)? {
                    self.last_mode = Some(m);
                }
            }
            ModeLogicStatus::ID => {
                if let Some(m) = self.record::<ModeLogicStatus>(f, pc_s)? {
                    self.last_ml = Some(m);
                }
            }
            HomePosition::ID => drop(self.record::<HomePosition>(f, pc_s)?),
            RateCtrlStatus::ID => drop(self.record::<RateCtrlStatus>(f, pc_s)?),
            AttCtrlStatus::ID => drop(self.record::<AttCtrlStatus>(f, pc_s)?),
            PosCtrlStatus::ID => drop(self.record::<PosCtrlStatus>(f, pc_s)?),
            AllocationStatus::ID => drop(self.record::<AllocationStatus>(f, pc_s)?),
            // Answers to `fc-link param` or a configurator, not a recording.
            ParamStatus::ID | ParamInfo::ID | ParamValue::ID | ParamAck::ID => {}
            _ => self.count(|s| s.unknown_ids += 1),
        }
        Ok(())
    }

    /// Decode, count and write one message; `None` if it didn't decode.
    fn record<M: Message + CsvRow>(&mut self, f: &Frame<'_>, pc_s: f64) -> io::Result<Option<M>> {
        let msg = match f.parse::<M>() {
            Ok(m) => m,
            Err(Error::IcdMismatch { .. }) => {
                self.count(|s| s.icd_mismatches += 1);
                return Ok(None);
            }
            Err(_) => {
                self.count(|s| s.bad_payloads += 1);
                return Ok(None);
            }
        };
        self.count(|s| *s.frames.entry(M::NAME).or_default() += 1);

        self.line.clear();
        use std::fmt::Write as _;
        write!(self.line, "{pc_s:.6},").unwrap();
        msg.row(&mut self.line);
        self.line.push('\n');
        let header = format!("pc_s,{}\n", M::header());
        self.sink
            .file(M::FILE, &header)?
            .write_all(self.line.as_bytes())?;
        Ok(Some(msg))
    }

    /// Counts since the previous call.
    pub fn take_window(&mut self) -> Stats {
        std::mem::take(&mut self.window)
    }

    pub fn totals(&self) -> &Stats {
        &self.totals
    }

    /// IMU samples the board says it skipped since this recording started.
    pub fn board_imu_missed(&self) -> Option<u32> {
        let first = self.first_status?;
        Some(self.last_status?.imu_missed.wrapping_sub(first.imu_missed))
    }

    /// `ActuatorCommand`s the board meant to send but skipped since this
    /// recording started (FW-2 WP5).
    pub fn board_actuator_missed(&self) -> Option<u32> {
        let first = self.first_status?;
        Some(
            self.last_status?
                .actuator_missed
                .wrapping_sub(first.actuator_missed),
        )
    }

    /// Bytes the board sent between the first and the newest `LinkStatus`
    /// that never arrived here (ST-LINK buffer overrun, USB), FW-2 WP5.
    /// Negative would mean extra bytes: noise, or a board reset mid-recording.
    /// `None` until two `LinkStatus` frames have arrived.
    pub fn link_bytes_lost(&self) -> Option<i64> {
        let (first, last) = (self.first_status?, self.last_status?);
        if self.last_status_pos == self.first_status_pos {
            return None;
        }
        let sent = last.bytes_sent.wrapping_sub(first.bytes_sent);
        let got = self.last_status_pos - self.first_status_pos;
        Some(i64::from(sent) - got as i64)
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.sink.flush()
    }
}

/// Files in a directory, buffered.
pub struct DirSink {
    dir: std::path::PathBuf,
    files: BTreeMap<&'static str, io::BufWriter<std::fs::File>>,
}

impl DirSink {
    pub fn new(dir: std::path::PathBuf) -> io::Result<Self> {
        std::fs::create_dir_all(&dir)?;
        Ok(Self {
            dir,
            files: BTreeMap::new(),
        })
    }
}

impl Sink for DirSink {
    fn file(&mut self, name: &'static str, header: &str) -> io::Result<&mut dyn Write> {
        if !self.files.contains_key(name) {
            let mut w = io::BufWriter::new(std::fs::File::create(self.dir.join(name))?);
            w.write_all(header.as_bytes())?;
            self.files.insert(name, w);
        }
        Ok(self.files.get_mut(name).unwrap())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.files.values_mut().try_for_each(|w| w.flush())
    }
}

/// In memory, for tests.
#[cfg(test)]
#[derive(Default)]
pub struct MemSink {
    pub files: BTreeMap<&'static str, Vec<u8>>,
}

#[cfg(test)]
impl Sink for MemSink {
    fn file(&mut self, name: &'static str, header: &str) -> io::Result<&mut dyn Write> {
        Ok(self
            .files
            .entry(name)
            .or_insert_with(|| header.as_bytes().to_vec()))
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fc_frame::{encode, MAX_WIRE_LEN};

    fn frame<M: Message>(m: &M) -> Vec<u8> {
        let mut b = [0u8; MAX_WIRE_LEN];
        let n = encode(m, &mut b).unwrap();
        b[..n].to_vec()
    }

    fn imu(t_us: u64) -> ImuSample {
        ImuSample {
            t_us,
            accel_b: [0.0, 0.0, -9.81],
            valid: true,
            ..Default::default()
        }
    }

    fn text(r: &Recorder<MemSink>, name: &str) -> String {
        String::from_utf8(r.sink.files[name].clone()).unwrap()
    }

    #[test]
    fn writes_imu_csv_with_header() {
        let mut r = Recorder::new(MemSink::default(), 1000);
        r.feed(&frame(&imu(1000)), 0.5).unwrap();
        r.feed(&frame(&imu(2000)), 0.501).unwrap();
        let csv = text(&r, "imu.csv");
        let lines: Vec<_> = csv.lines().collect();
        assert_eq!(
            lines[0],
            "pc_s,t_us,gyro_b_x,gyro_b_y,gyro_b_z,accel_b_x,accel_b_y,accel_b_z,\
             gyro_raw_b_x,gyro_raw_b_y,gyro_raw_b_z,temp_c,clip_count,valid,instance"
        );
        assert_eq!(lines[1], "0.500000,1000,0,0,0,0,0,-9.81,0,0,0,0,0,1,0");
        assert_eq!(lines.len(), 3);
        // Every row has as many columns as the header.
        let cols = lines[0].split(',').count();
        assert!(lines.iter().all(|l| l.split(',').count() == cols));
    }

    #[test]
    fn every_message_type_gets_a_consistent_file() {
        let mut r = Recorder::new(MemSink::default(), 1000);
        let mut s = Vec::new();
        s.extend(frame(&imu(1)));
        s.extend(frame(&MagSample::default()));
        s.extend(frame(&BaroSample::default()));
        s.extend(frame(&GpsFix {
            lat_rad: 0.738_123_456_789_012_3,
            ..Default::default()
        }));
        s.extend(frame(&RcInput::default()));
        s.extend(frame(&BatteryStatus {
            current_a: f32::NAN,
            ..Default::default()
        }));
        s.extend(frame(&LinkStatus::default()));
        s.extend(frame(&LoopStatus::default()));
        s.extend(frame(&ActuatorCommand::default()));
        s.extend(frame(&BenchStatus::default()));
        s.extend(frame(&HilStatus::default()));
        s.extend(frame(&VehicleState {
            q_nb: [1.0, 0.0, 0.0, 0.0],
            ..Default::default()
        }));
        s.extend(frame(&HomePosition::default()));
        s.extend(frame(&FlightMode::default()));
        s.extend(frame(&ModeLogicStatus::default()));
        s.extend(frame(&RateCtrlStatus::default()));
        s.extend(frame(&AttCtrlStatus::default()));
        s.extend(frame(&PosCtrlStatus::default()));
        s.extend(frame(&AllocationStatus::default()));
        r.feed(&s, 0.0).unwrap();
        assert_eq!(r.sink.files.len(), 19);
        assert!(r.last_state.is_some() && r.last_mode.is_some() && r.last_ml.is_some());
        assert!(text(&r, "state.csv").contains(",0.000,0.000,0.000"));
        assert!(text(&r, "bench.csv").contains(",Disarmed,"));
        assert!(r.last_bench.is_some());
        for name in r.sink.files.keys() {
            let csv = text(&r, name);
            let lines: Vec<_> = csv.lines().collect();
            assert_eq!(lines.len(), 2, "{name}");
            assert_eq!(
                lines[0].split(',').count(),
                lines[1].split(',').count(),
                "{name}: header and row differ"
            );
        }
        assert!(
            text(&r, "gps.csv").contains("0.7381234567890123"),
            "full f64"
        );
        assert!(text(&r, "battery.csv").contains("NaN"));
    }

    #[test]
    fn counts_gaps_bad_frames_and_board_misses() {
        let mut r = Recorder::new(MemSink::default(), 1000);
        let mut s = frame(&LinkStatus {
            imu_missed: 7,
            ..Default::default()
        });
        s.extend(frame(&imu(1_000)));
        s.extend(frame(&imu(2_040))); // jitter, not a gap
        s.extend(frame(&imu(5_000))); // 2 missing
        let mut bad = frame(&imu(6_000));
        bad[4] ^= 0x10;
        s.extend(bad);
        s.extend([0x42; 200]); // noise longer than any frame
        s.push(0);
        s.extend(frame(&imu(7_000))); // 6_000 lost to corruption: 1 missing
        s.extend(frame(&LinkStatus {
            imu_missed: 9,
            ..Default::default()
        }));
        r.feed(&s, 0.0).unwrap();

        let t = r.totals().clone();
        assert_eq!(t.frames["ImuSample"], 4);
        assert_eq!(t.frames["LinkStatus"], 2);
        assert_eq!(t.imu_gap_samples, 3);
        assert_eq!(t.bad_frames, 1);
        assert_eq!(t.overflows, 1);
        assert_eq!(r.board_imu_missed(), Some(2));
        assert_eq!(r.take_window(), t);
        assert_eq!(r.take_window(), Stats::default());
    }

    #[test]
    fn link_load_and_lost_bytes() {
        let mut r = Recorder::new(MemSink::default(), 1000);
        let imus: Vec<u8> = (1..=3).flat_map(|i| frame(&imu(i * 1000))).collect();
        let first = frame(&LinkStatus {
            bytes_sent: 5_000,
            actuator_missed: 1,
            ..Default::default()
        });
        // The board sent the first status and the IMU frames, then the
        // second status, which counts them all.
        let sent = (first.len() + imus.len()) as u32;
        let second = |bytes_sent| {
            frame(&LinkStatus {
                bytes_sent,
                actuator_missed: 4,
                ..Default::default()
            })
        };
        let mut s = vec![0x11, 0x22, 0x00]; // tail of an earlier frame
        s.extend(&first);
        s.extend(&imus);
        s.extend(second(5_000 + sent));
        r.feed(&s, 0.0).unwrap();
        assert_eq!(r.totals().bytes, s.len() as u64);
        assert_eq!(r.link_bytes_lost(), Some(0));
        assert_eq!(r.board_actuator_missed(), Some(3));

        // Same again, but 7 bytes of an IMU frame vanish on the way: the frame
        // is lost (bad frame) and the count shows the bytes.
        let mut r = Recorder::new(MemSink::default(), 1000);
        let mut s = first.clone();
        s.extend(&imus[..10]);
        s.extend(&imus[17..]);
        s.extend(second(5_000 + sent));
        r.feed(&s, 0.0).unwrap();
        assert_eq!(r.link_bytes_lost(), Some(7));
        assert_eq!(r.totals().bad_frames, 1);
    }

    #[test]
    fn partial_frame_at_start_is_not_an_error() {
        let mut r = Recorder::new(MemSink::default(), 1000);
        let f = frame(&imu(1000));
        let mut s = f[f.len() / 2..].to_vec(); // joined mid-frame
        s.extend(frame(&imu(2000)));
        r.feed(&s, 0.0).unwrap();
        assert_eq!(r.totals().bad_frames, 0);
        assert_eq!(r.totals().frames["ImuSample"], 1);
        // After that, a damaged frame does count.
        let mut bad = frame(&imu(3000));
        bad[2] ^= 0x01;
        r.feed(&bad, 0.0).unwrap();
        assert_eq!(r.totals().bad_frames, 1);
    }

    #[test]
    fn split_reads_and_unknown_ids() {
        let mut r = Recorder::new(MemSink::default(), 1000);
        let mut s = frame(&imu(1));
        s.extend(frame(&imu(1001)));
        for chunk in s.chunks(5) {
            r.feed(chunk, 0.0).unwrap();
        }
        assert_eq!(r.totals().frames["ImuSample"], 2);

        // A valid frame for an ID nobody defined yet.
        let mut raw = vec![0x7E, 0x00];
        let crc = crc_check(&raw);
        raw.extend(crc.to_le_bytes());
        let mut enc = vec![0u8; 16];
        let n = cobs_encode(&raw, &mut enc);
        enc.truncate(n);
        enc.push(0);
        r.feed(&enc, 0.0).unwrap();
        assert_eq!(r.totals().unknown_ids, 1);
    }

    // Small helpers so the unknown-ID test builds a frame by hand, the way a
    // newer firmware would.
    fn cobs_encode(src: &[u8], dst: &mut [u8]) -> usize {
        let mut out = 1;
        let mut code_at = 0;
        let mut code = 1u8;
        for &b in src {
            if b == 0 {
                dst[code_at] = code;
                code_at = out;
                out += 1;
                code = 1;
            } else {
                dst[out] = b;
                out += 1;
                code += 1;
            }
        }
        dst[code_at] = code;
        out
    }

    /// CRC-16/IBM-3740, bitwise, to cross-check fc-frame's table version.
    fn crc_check(data: &[u8]) -> u16 {
        let mut crc = 0xFFFFu16;
        for &b in data {
            crc ^= u16::from(b) << 8;
            for _ in 0..8 {
                crc = if crc & 0x8000 != 0 {
                    (crc << 1) ^ 0x1021
                } else {
                    crc << 1
                };
            }
        }
        crc
    }
}
