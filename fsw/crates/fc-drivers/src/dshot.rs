//! DShot, the digital ESC protocol (FW-2 WP2): frame encoding, the ICD-004
//! throttle mapping, the timer-DMA buffer layout, and a decoder for captured
//! edges (the on-board loopback self-test, later bidirectional DShot).
//!
//! A frame is 16 bits, sent MSB first:
//!
//! ```text
//!  15 ........ 5   4     3 .. 0
//! [ value (11) ] [tlm] [ crc (4) ]
//! ```
//!
//! - `value` 0 is "disarmed / motor stop", 1-47 are special commands
//!   ([`Command`]), 48-2047 is throttle.
//! - `tlm` asks the ESC for a telemetry reply (serial or, with bidirectional
//!   DShot, on the signal wire). Commands that change settings need it set.
//! - `crc` is the XOR of the three nibbles of `value << 1 | tlm`. Bidirectional
//!   DShot sends it inverted ([`Crc::Inverted`]), which is also how the ESC
//!   tells the two modes apart.
//!
//! Each bit is one timer period: high for 3/4 of it for a 1, 3/8 for a 0
//! (DShot600: 1.667 µs period, 1.25 µs / 0.625 µs high). The board drives all
//! motors at once with one timer: an update-event DMA burst writes every
//! channel's compare register for the next bit ([`fill_burst`]).
//!
//! Nothing here touches hardware; the board crate owns the timer and DMA.

/// Lowest throttle value. 1..=47 are [`Command`]s.
pub const THROTTLE_MIN: u16 = 48;
/// Highest value an 11-bit frame carries.
pub const THROTTLE_MAX: u16 = 2047;
/// Bits per frame.
pub const FRAME_BITS: usize = 16;
/// Idle rows (compare 0, line low) before the 16 data bits. See
/// [`fill_burst`] for why the burst can't start on bit 0.
pub const LEAD_BITS: usize = 1;
/// Compare values after the 16 data bits, all 0, so the line returns low and
/// stays low until the next frame.
pub const PAD_BITS: usize = 2;
/// Timer periods (DMA bursts) per frame.
pub const BURST_LEN: usize = LEAD_BITS + FRAME_BITS + PAD_BITS;

/// Bit rates. The number is kbit/s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Speed {
    DShot150,
    DShot300,
    DShot600,
}

impl Speed {
    pub const fn bit_rate_hz(self) -> u32 {
        match self {
            Speed::DShot150 => 150_000,
            Speed::DShot300 => 300_000,
            Speed::DShot600 => 600_000,
        }
    }

    /// Nominal bit period, ns.
    pub const fn bit_ns(self) -> u32 {
        1_000_000_000 / self.bit_rate_hz()
    }
}

/// CRC variant. Normal DShot uses [`Crc::Normal`]; bidirectional DShot
/// (inverted signal, eRPM reply) uses [`Crc::Inverted`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Crc {
    Normal,
    Inverted,
}

/// The 4-bit checksum of a 12-bit packet (`value << 1 | tlm`).
pub const fn crc(packet: u16, kind: Crc) -> u16 {
    let c = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0xF;
    match kind {
        Crc::Normal => c,
        Crc::Inverted => !c & 0xF,
    }
}

/// The 16-bit frame for `value` (masked to 11 bits) and the telemetry bit.
pub const fn frame(value: u16, telemetry: bool, kind: Crc) -> u16 {
    let packet = ((value & 0x7FF) << 1) | telemetry as u16;
    (packet << 4) | crc(packet, kind)
}

/// A frame split back into its fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Fields {
    pub value: u16,
    pub telemetry: bool,
    pub crc: u16,
    /// `crc` matches the packet for the CRC variant asked for.
    pub crc_ok: bool,
}

/// Split a received frame and check its CRC.
pub const fn parse(frame: u16, kind: Crc) -> Fields {
    let packet = frame >> 4;
    let c = frame & 0xF;
    Fields {
        value: packet >> 1,
        telemetry: packet & 1 != 0,
        crc: c,
        crc_ok: crc(packet, kind) == c,
    }
}

/// ICD-004 driver mapping for one motor.
///
/// Disarmed: 0 (motor stop), whatever `u` is. Armed: `u` (0..1, clamped; NaN
/// counts as 0) goes through u_esc = `idle` + (1 − `idle`)·u and then linearly
/// onto 48..2047, so u = 0 gives the idle throttle 48 + idle·1999 and u = 1
/// gives 2047. `idle` is ICD-005 `prop.idle` (clamped to 0..1).
pub fn throttle(u: f32, idle: f32, armed: bool) -> u16 {
    if !armed {
        return 0;
    }
    let u = if u.is_nan() { 0.0 } else { u.clamp(0.0, 1.0) };
    let idle = if idle.is_nan() {
        0.0
    } else {
        idle.clamp(0.0, 1.0)
    };
    let u_esc = idle + (1.0 - idle) * u;
    let span = f32::from(THROTTLE_MAX - THROTTLE_MIN);
    // Round to nearest; u_esc is in 0..1 so this stays in 48..=2047.
    let v = f32::from(THROTTLE_MIN) + u_esc * span + 0.5;
    (v as u16).min(THROTTLE_MAX)
}

/// DShot special commands (values 1-47). ESCs act on them only while the
/// motors are stopped. The settings commands (direction, 3D, save) must be
/// sent [`Command::repeats`] times in a row with the telemetry bit set, as
/// [`Command::frame`] does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u16)]
pub enum Command {
    MotorStop = 0,
    Beep1 = 1,
    Beep2 = 2,
    Beep3 = 3,
    Beep4 = 4,
    Beep5 = 5,
    EscInfo = 6,
    SpinDirection1 = 7,
    SpinDirection2 = 8,
    Mode3dOff = 9,
    Mode3dOn = 10,
    SettingsRequest = 11,
    SaveSettings = 12,
    ExtendedTelemetryEnable = 13,
    ExtendedTelemetryDisable = 14,
    SpinDirectionNormal = 20,
    SpinDirectionReversed = 21,
}

impl Command {
    pub const fn value(self) -> u16 {
        self as u16
    }

    /// Settings commands only take effect after this many frames in a row.
    pub const fn repeats(self) -> u8 {
        match self {
            Command::SpinDirection1
            | Command::SpinDirection2
            | Command::Mode3dOff
            | Command::Mode3dOn
            | Command::SaveSettings
            | Command::ExtendedTelemetryEnable
            | Command::ExtendedTelemetryDisable
            | Command::SpinDirectionNormal
            | Command::SpinDirectionReversed => 6,
            _ => 1,
        }
    }

    /// The command's frame. The telemetry bit is set for every command but
    /// motor stop, which settings commands require and the rest ignore.
    pub const fn frame(self, kind: Crc) -> u16 {
        frame(self.value(), !matches!(self, Command::MotorStop), kind)
    }
}

/// Compare values that give a 0 bit and a 1 bit for a timer whose period is
/// `period` counts (ARR + 1): 3/8 and 3/4 of it, rounded to nearest.
pub const fn bit_compare(period: u32) -> (u16, u16) {
    let zero = (period * 3 + 4) / 8;
    let one = (period * 3 + 2) / 4;
    (zero as u16, one as u16)
}

/// Lay out `frames` for a timer update DMA burst over `N` consecutive
/// compare channels: [`LEAD_BITS`] rows of 0, then entry
/// `(LEAD_BITS + bit) * N + ch` is channel `ch`'s compare value for that bit,
/// MSB first, then [`PAD_BITS`] rows of 0. `buf` needs at least
/// `BURST_LEN * N` entries; returns how many were written.
///
/// Why the leading idle row: embassy's `waveform_up_multi_channel` sets the
/// timer's update DMA enable (UDE) before it starts the DMA stream. An update
/// event in that gap latches a request, and on the F767 (bench, 2026-12-05)
/// that made the first row go out for two bit periods in a few % of frames.
/// With bit 0 in the first row, the line carried 17 bits: the frame shifted
/// right by one, often still with a valid CRC, so an ESC would have taken it
/// as about half the commanded throttle. With an idle row first, the race only
/// lengthens the low gap before the frame.
pub fn fill_burst<const N: usize>(
    frames: &[u16; N],
    zero: u16,
    one: u16,
    buf: &mut [u16],
) -> usize {
    let len = BURST_LEN * N;
    assert!(buf.len() >= len, "DShot burst buffer too small");
    let data = LEAD_BITS * N;
    buf[..data].fill(0);
    for bit in 0..FRAME_BITS {
        let mask = 1u16 << (FRAME_BITS - 1 - bit);
        for (ch, f) in frames.iter().enumerate() {
            buf[data + bit * N + ch] = if f & mask != 0 { one } else { zero };
        }
    }
    buf[data + FRAME_BITS * N..len].fill(0);
    len
}

/// Timing tolerances for [`decode_edges`], as fractions of the nominal
/// value. The defaults are tighter than what ESCs accept (they slice at about
/// half a bit), so a pass means the waveform is right, not just usable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tolerance {
    /// Bit period (rising edge to rising edge).
    pub period: f32,
    /// High time of a 0 bit and of a 1 bit.
    pub high: f32,
}

impl Default for Tolerance {
    fn default() -> Self {
        Self {
            period: 0.03,
            high: 0.10,
        }
    }
}

/// What a captured frame looked like on the wire. Times in ns.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Decoded {
    pub frame: u16,
    pub fields: Fields,
    /// Rising edge to rising edge over bits 0-14 (bit 15 has no next edge).
    pub period_min_ns: u32,
    pub period_max_ns: u32,
    /// High times of the 0 bits; 0 if the frame has none.
    pub t0h_min_ns: u32,
    pub t0h_max_ns: u32,
    /// High times of the 1 bits; 0 if the frame has none.
    pub t1h_min_ns: u32,
    pub t1h_max_ns: u32,
    /// Every bit inside [`Tolerance`] of the nominal timing for the speed.
    pub timing_ok: bool,
}

impl Decoded {
    /// CRC good and timing inside tolerance.
    pub fn ok(&self) -> bool {
        self.fields.crc_ok && self.timing_ok
    }
}

/// Why a capture couldn't be read as a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DecodeError {
    /// Fewer than 32 edges (16 rising + 16 falling).
    TooFewEdges(usize),
    /// Edge times went backwards, or two edges were 0 ticks apart.
    NotMonotonic(usize),
    /// A gap between bits far longer than a bit: the capture didn't start at
    /// the first bit of a frame.
    Gap(usize),
}

/// Decode one frame from timer input-capture timestamps.
///
/// `edges` are counter values at alternating rising and falling edges,
/// starting with the frame's first rising edge (capture both edges on an
/// idle-low line). The counter ticks at `tick_hz` and may wrap at 2^32 (the
/// differences use wrapping arithmetic). Only the first 32 edges are used.
///
/// A bit is a 1 if its high time is more than half its period; the last bit,
/// which has no following rising edge, is compared with the mean period.
pub fn decode_edges(
    edges: &[u32],
    tick_hz: u32,
    speed: Speed,
    kind: Crc,
    tol: Tolerance,
) -> Result<Decoded, DecodeError> {
    const EDGES: usize = 2 * FRAME_BITS;
    if edges.len() < EDGES {
        return Err(DecodeError::TooFewEdges(edges.len()));
    }
    let to_ns =
        |ticks: u32| -> u32 { (u64::from(ticks) * 1_000_000_000 / u64::from(tick_hz)) as u32 };
    let nominal = speed.bit_ns() as f32;
    let (t0_nom, t1_nom) = (nominal * 3.0 / 8.0, nominal * 3.0 / 4.0);

    let mut highs = [0u32; FRAME_BITS];
    let mut periods = [0u32; FRAME_BITS - 1];
    for i in 0..FRAME_BITS {
        let rise = edges[2 * i];
        let fall = edges[2 * i + 1];
        let h = fall.wrapping_sub(rise);
        if h == 0 || h > u32::MAX / 2 {
            return Err(DecodeError::NotMonotonic(2 * i + 1));
        }
        highs[i] = to_ns(h);
        if i + 1 < FRAME_BITS {
            let next = edges[2 * i + 2];
            let p = next.wrapping_sub(rise);
            let low = next.wrapping_sub(fall);
            if low == 0 || low > u32::MAX / 2 {
                return Err(DecodeError::NotMonotonic(2 * i + 2));
            }
            let p_ns = to_ns(p);
            if p_ns as f32 > 2.0 * nominal {
                return Err(DecodeError::Gap(i));
            }
            periods[i] = p_ns;
        }
    }

    let mean_period = periods.iter().map(|&p| p as f32).sum::<f32>() / periods.len() as f32;
    let mut frame = 0u16;
    let (mut t0_min, mut t0_max, mut t1_min, mut t1_max) = (u32::MAX, 0, u32::MAX, 0);
    let mut timing_ok = true;
    for (i, &h) in highs.iter().enumerate() {
        let period = if i < periods.len() {
            periods[i] as f32
        } else {
            mean_period
        };
        let one = h as f32 > period / 2.0;
        frame = (frame << 1) | u16::from(one);
        let nom = if one { t1_nom } else { t0_nom };
        timing_ok &= (h as f32 - nom).abs() <= tol.high * nom;
        if one {
            t1_min = t1_min.min(h);
            t1_max = t1_max.max(h);
        } else {
            t0_min = t0_min.min(h);
            t0_max = t0_max.max(h);
        }
    }
    let (p_min, p_max) = periods
        .iter()
        .fold((u32::MAX, 0), |(lo, hi), &p| (lo.min(p), hi.max(p)));
    timing_ok &= periods
        .iter()
        .all(|&p| (p as f32 - nominal).abs() <= tol.period * nominal);
    let none_to_zero = |lo: u32, hi: u32| if hi == 0 { (0, 0) } else { (lo, hi) };
    let (t0_min, t0_max) = none_to_zero(t0_min, t0_max);
    let (t1_min, t1_max) = none_to_zero(t1_min, t1_max);

    Ok(Decoded {
        frame,
        fields: parse(frame, kind),
        period_min_ns: p_min,
        period_max_ns: p_max,
        t0h_min_ns: t0_min,
        t0h_max_ns: t0_max,
        t1h_min_ns: t1_min,
        t1h_max_ns: t1_max,
        timing_ok,
    })
}

/// True if `map` sends every flight-core motor to a different output below
/// `N` (ICD-005 `esc.motor_map`). Check it at compile time:
/// `const _: () = assert!(dshot::motor_map_ok(&MAP));`
pub const fn motor_map_ok<const N: usize>(map: &[u8; N]) -> bool {
    let mut i = 0;
    while i < N {
        if map[i] as usize >= N {
            return false;
        }
        let mut j = i + 1;
        while j < N {
            if map[i] == map[j] {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    true
}

/// Bench motor test (FW-2 WP4): every output except the one motor `keep`
/// (flight-core index) maps to gets DShot 0, so only that motor turns instead
/// of the rest idling. `keep` outside the map stops everything.
pub fn stop_all_but<const N: usize>(frames: &mut [u16; N], map: &[u8; N], keep: usize) {
    let keep_out = map.get(keep).map(|&o| usize::from(o));
    for (out, f) in frames.iter_mut().enumerate() {
        if Some(out) != keep_out {
            *f = frame(0, false, Crc::Normal);
        }
    }
}

/// The frame for each of `N` physical outputs from one `ActuatorCommand`
/// (ICD-004): flight-core motor `i` (below `num_motors`) goes to output
/// `map[i]` at [`throttle`]`(motor[i], idle, armed)`. Outputs no motor maps to
/// get 0, so a disarmed command, or an output beyond `num_motors`, is
/// "motor stop". Telemetry bit clear, normal CRC.
pub fn command_frames<const N: usize>(
    cmd: &fc_msgs::ActuatorCommand,
    map: &[u8; N],
    idle: f32,
) -> [u16; N] {
    let mut out = [frame(0, false, Crc::Normal); N];
    let n = usize::from(cmd.num_motors);
    for (&u, &to) in cmd.motor.iter().zip(map).take(n) {
        if let Some(slot) = out.get_mut(usize::from(to)) {
            *slot = frame(throttle(u, idle, cmd.armed), false, Crc::Normal);
        }
    }
    out
}
