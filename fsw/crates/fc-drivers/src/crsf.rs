//! CRSF (Crossfire / ExpressLRS serial) receiver protocol (FW-2 WP3): frame
//! parser, channel unpacking, and the conversion to ICD-001 `RcInput`.
//!
//! Pure functions and a byte-at-a-time parser, no I/O, like [`crate::ubx`]:
//! the board feeds it whatever the UART DMA ring hands over, in any split, and
//! host tests feed it synthetic streams.
//!
//! Wire format (420000 baud, 8N1, not inverted):
//!
//! | Byte | Field |
//! |---|---|
//! | 0 | Address / sync, `0xC8` (flight controller) from a receiver |
//! | 1 | Length `n` = type + payload + CRC, 2..=62 |
//! | 2 | Frame type |
//! | 3..n+1 | Payload |
//! | n+1 | CRC-8/DVB-S2 over type and payload |
//!
//! Frames used here: `RC_CHANNELS_PACKED` (0x16, 16 channels × 11 bits, LSB
//! first) and `LINK_STATISTICS` (0x14). ExpressLRS sends channels at the
//! packet rate and link statistics a few times a second. On a lost link an
//! ELRS receiver simply stops sending channels, so [`RcTracker`]'s timeout is
//! the main failsafe signal; a link-statistics frame with 0 % uplink quality
//! also counts as the receiver reporting failsafe.

use fc_msgs::{RcInput, TimeUs};

/// Address byte a receiver puts on frames to the flight controller.
pub const ADDR_FC: u8 = 0xC8;
/// Older Crossfire firmware and some bridges start frames with this instead.
pub const ADDR_TX_MODULE: u8 = 0xEE;

/// Largest whole frame (address + length + 62).
pub const MAX_FRAME: usize = 64;
/// Smallest and largest legal length byte.
const LEN_MIN: usize = 2;
const LEN_MAX: usize = MAX_FRAME - 2;

pub mod frame_type {
    pub const LINK_STATISTICS: u8 = 0x14;
    pub const RC_CHANNELS_PACKED: u8 = 0x16;
}

pub const CHANNELS: usize = 16;
const CHANNELS_PAYLOAD: usize = 22;
const LINK_STATS_PAYLOAD: usize = 10;

/// Channel values on the wire. 172..1811 is the radio's −100..+100 %
/// (988..2012 µs), 992 is centre.
pub const CH_MIN: u16 = 172;
pub const CH_MAX: u16 = 1811;
pub const CH_MID: f32 = (CH_MIN as f32 + CH_MAX as f32) / 2.0;
const CH_HALF_SPAN: f32 = (CH_MAX as f32 - CH_MIN as f32) / 2.0;

/// CRC-8/DVB-S2: poly 0xD5, init 0, no reflection, no final XOR. Check value
/// for `"123456789"` is 0xBC.
pub fn crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in bytes {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0xD5
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Unpack 16 × 11-bit channels, LSB first.
pub fn unpack_channels(p: &[u8; CHANNELS_PAYLOAD]) -> [u16; CHANNELS] {
    let mut ch = [0u16; CHANNELS];
    let mut acc = 0u32;
    let mut bits = 0;
    let mut i = 0;
    for &b in p {
        acc |= (b as u32) << bits;
        bits += 8;
        while bits >= 11 && i < CHANNELS {
            ch[i] = (acc & 0x7FF) as u16;
            acc >>= 11;
            bits -= 11;
            i += 1;
        }
    }
    ch
}

/// Pack 16 channels (each masked to 11 bits). The inverse of [`unpack_channels`].
pub fn pack_channels(ch: &[u16; CHANNELS]) -> [u8; CHANNELS_PAYLOAD] {
    let mut p = [0u8; CHANNELS_PAYLOAD];
    let mut acc = 0u32;
    let mut bits = 0;
    let mut n = 0;
    for &c in ch {
        acc |= ((c & 0x7FF) as u32) << bits;
        bits += 11;
        while bits >= 8 {
            p[n] = acc as u8;
            acc >>= 8;
            bits -= 8;
            n += 1;
        }
    }
    p
}

/// Write one frame (address [`ADDR_FC`]) into `out`; returns its length, or
/// `None` if the payload is too long or `out` too short. Used by the tests and,
/// later, for telemetry to the radio.
pub fn encode(ty: u8, payload: &[u8], out: &mut [u8]) -> Option<usize> {
    let len = payload.len() + 2;
    let n = len + 2;
    if len > LEN_MAX || n > out.len() {
        return None;
    }
    out[0] = ADDR_FC;
    out[1] = len as u8;
    out[2] = ty;
    out[3..3 + payload.len()].copy_from_slice(payload);
    out[n - 1] = crc8(&out[2..n - 1]);
    Some(n)
}

/// `LINK_STATISTICS` payload. RSSI values are dBm as positive numbers
/// (the wire carries −dBm), quality in %.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LinkStats {
    pub uplink_rssi_1: u8,
    pub uplink_rssi_2: u8,
    /// Uplink (radio → receiver) packet success rate, %.
    pub uplink_lq: u8,
    pub uplink_snr: i8,
    pub active_antenna: u8,
    pub rf_mode: u8,
    pub uplink_tx_power: u8,
    pub downlink_rssi: u8,
    pub downlink_lq: u8,
    pub downlink_snr: i8,
}

impl LinkStats {
    pub fn parse(p: &[u8]) -> Option<Self> {
        if p.len() < LINK_STATS_PAYLOAD {
            return None;
        }
        Some(Self {
            uplink_rssi_1: p[0],
            uplink_rssi_2: p[1],
            uplink_lq: p[2],
            uplink_snr: p[3] as i8,
            active_antenna: p[4],
            rf_mode: p[5],
            uplink_tx_power: p[6],
            downlink_rssi: p[7],
            downlink_lq: p[8],
            downlink_snr: p[9] as i8,
        })
    }

    pub fn to_payload(&self) -> [u8; LINK_STATS_PAYLOAD] {
        [
            self.uplink_rssi_1,
            self.uplink_rssi_2,
            self.uplink_lq,
            self.uplink_snr as u8,
            self.active_antenna,
            self.rf_mode,
            self.uplink_tx_power,
            self.downlink_rssi,
            self.downlink_lq,
            self.downlink_snr as u8,
        ]
    }
}

/// A checked frame the flight controller uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Packet {
    /// Raw 11-bit channel values, channel 1 first.
    Channels([u16; CHANNELS]),
    LinkStats(LinkStats),
    /// Any other frame type with a good CRC (device info, ...), ignored.
    Other(u8),
}

impl Packet {
    fn decode(ty: u8, p: &[u8]) -> Option<Packet> {
        match ty {
            frame_type::RC_CHANNELS_PACKED => {
                let p: &[u8; CHANNELS_PAYLOAD] = p.try_into().ok()?;
                Some(Packet::Channels(unpack_channels(p)))
            }
            frame_type::LINK_STATISTICS => LinkStats::parse(p).map(Packet::LinkStats),
            _ => Some(Packet::Other(ty)),
        }
    }
}

/// Parser health counters, cumulative, for the 1 Hz log.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ParserStats {
    pub frames: u32,
    pub bad_crc: u32,
    /// Frames of a known type whose payload had the wrong length.
    pub bad_payload: u32,
    /// Bytes dropped while hunting for a frame start (noise, a false start,
    /// the tail of a frame cut off at boot).
    pub skipped: u32,
}

/// Byte-at-a-time CRSF parser.
///
/// A byte that looks like a frame start may sit inside a payload. When a
/// candidate frame fails (bad length or CRC), the parser drops only its first
/// byte and searches the bytes it already holds again, so a real frame that
/// started inside the false one is still found.
pub struct Parser {
    buf: [u8; MAX_FRAME],
    n: usize,
    pub stats: ParserStats,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

fn is_addr(b: u8) -> bool {
    b == ADDR_FC || b == ADDR_TX_MODULE
}

impl Parser {
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_FRAME],
            n: 0,
            stats: ParserStats {
                frames: 0,
                bad_crc: 0,
                bad_payload: 0,
                skipped: 0,
            },
        }
    }

    /// Drop the first `k` buffered bytes.
    fn consume(&mut self, k: usize) {
        self.buf.copy_within(k..self.n, 0);
        self.n -= k;
    }

    /// Drop one byte as not-a-frame-start.
    fn skip(&mut self) {
        self.consume(1);
        self.stats.skipped += 1;
    }

    /// Feed one byte. Returns a packet when this byte completes a valid frame.
    ///
    /// At most one packet comes out per byte. In the rare case that a false
    /// start hid a whole frame, that frame comes out with the next byte.
    pub fn push(&mut self, x: u8) -> Option<Packet> {
        if self.n == MAX_FRAME {
            // Can't happen (a candidate is resolved by 64 bytes), but never
            // index past the buffer.
            self.skip();
        }
        self.buf[self.n] = x;
        self.n += 1;

        loop {
            if self.n == 0 {
                return None;
            }
            if !is_addr(self.buf[0]) {
                self.skip();
                continue;
            }
            if self.n < 2 {
                return None;
            }
            let len = self.buf[1] as usize;
            if !(LEN_MIN..=LEN_MAX).contains(&len) {
                self.skip();
                continue;
            }
            let total = len + 2;
            if self.n < total {
                return None;
            }
            let body = &self.buf[2..total - 1];
            if crc8(body) != self.buf[total - 1] {
                self.stats.bad_crc += 1;
                self.skip();
                continue;
            }
            let packet = Packet::decode(body[0], &body[1..]);
            self.consume(total);
            return match packet {
                Some(p) => {
                    self.stats.frames += 1;
                    Some(p)
                }
                None => {
                    self.stats.bad_payload += 1;
                    None
                }
            };
        }
    }
}

// ---------------------------------------------------------------------------
// RcInput
// ---------------------------------------------------------------------------

/// A raw channel value as −1..+1 (172 → −1, 992 → 0, 1811 → +1), clipped.
/// ELRS's extended limits (±120 %) clip to ±1.
pub fn normalize(raw: u16) -> f32 {
    ((raw as f32 - CH_MID) / CH_HALF_SPAN).clamp(-1.0, 1.0)
}

/// Turns CRSF packets into ICD-001 `RcInput` and watches for a lost link.
///
/// Channels stay in receiver order (channel 1 = `channels[0]`); the mode logic
/// picks roll, pitch, ... through ICD-005 `rc.map`. The driver uses the map
/// only to find the throttle channel, which it scales to 0..1. Every other
/// channel is −1..+1.
pub struct RcTracker {
    /// 0-based index of the throttle channel, from `rc.map[3]`; `None` if the
    /// map has no valid throttle.
    throttle: Option<usize>,
    timeout_us: u64,
    last: RcInput,
    /// Time of the last channels frame, `None` before the first.
    last_frame_us: Option<TimeUs>,
    /// Time an invalid `RcInput` was last handed out, so a lost link repeats
    /// it every timeout period instead of every call.
    last_lost_us: Option<TimeUs>,
}

impl RcTracker {
    /// `rc_map` is ICD-005 `rc.map` (1-based channels for roll, pitch, yaw,
    /// throttle, arm, mode, RTL). `timeout_us`: no channels for this long
    /// makes the input invalid.
    pub fn new(rc_map: &[u8; 7], timeout_us: u64) -> Self {
        let thr = rc_map[3] as usize;
        Self {
            throttle: (1..=CHANNELS).contains(&thr).then(|| thr - 1),
            timeout_us,
            last: RcInput::default(),
            last_frame_us: None,
            last_lost_us: None,
        }
    }

    /// The last `RcInput` handed out (default before any).
    pub fn last(&self) -> &RcInput {
        &self.last
    }

    /// Take one packet received at `t_us` (the time its last byte arrived).
    /// Returns the `RcInput` to publish for a channels frame; link statistics
    /// only update `rssi` and `failsafe` for the next one.
    pub fn on_packet(&mut self, p: &Packet, t_us: TimeUs) -> Option<RcInput> {
        match p {
            Packet::Channels(raw) => {
                let mut channels = raw.map(normalize);
                if let Some(t) = self.throttle {
                    channels[t] = (channels[t] + 1.0) * 0.5;
                }
                self.last.t_us = t_us;
                self.last.channels = channels;
                self.last.valid = true;
                self.last_frame_us = Some(t_us);
                self.last_lost_us = None;
                Some(self.last)
            }
            Packet::LinkStats(s) => {
                self.last.rssi = s.uplink_lq.min(100);
                self.last.failsafe = s.uplink_lq == 0;
                None
            }
            Packet::Other(_) => None,
        }
    }

    /// Call periodically. Once no channels frame has arrived for the timeout
    /// (counted from time 0 if none ever has), returns an `RcInput` with
    /// `valid` false that holds the last channels, and repeats it every
    /// timeout period while the link stays down.
    pub fn check_timeout(&mut self, now_us: TimeUs) -> Option<RcInput> {
        let since = self.last_lost_us.or(self.last_frame_us).unwrap_or(0);
        if now_us.saturating_sub(since) < self.timeout_us {
            return None;
        }
        self.last.t_us = now_us;
        self.last.valid = false;
        self.last_lost_us = Some(now_us);
        Some(self.last)
    }
}
