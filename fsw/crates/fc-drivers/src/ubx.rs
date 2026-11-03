//! u-blox UBX protocol (FW-1 WP5): frame parser, message builder, M10
//! configuration, and `NAV-PVT` → ICD-001 `GpsFix`.
//!
//! Pure functions and a byte-at-a-time state machine, no I/O: the board feeds
//! it whatever the UART DMA ring hands over, in any split, and host tests feed
//! it recorded or synthetic streams.
//!
//! References: u-blox M10 SPG 5.10 Interface Description (UBX-21035062),
//! sections 3.2 (frame), 3.4 (checksum), 3.10.2 (CFG-VALSET), 3.15.13
//! (NAV-PVT), and the configuration key list in chapter 4.

use fc_msgs::{FixType, GpsFix, TimeUs};

pub const SYNC1: u8 = 0xB5;
pub const SYNC2: u8 = 0x62;

/// Largest payload the parser keeps. NAV-PVT is 92 bytes; anything longer
/// (e.g. MON-VER, NAV-SAT) is skipped and counted, not parsed.
pub const MAX_PAYLOAD: usize = 128;
/// Largest whole frame [`encode`] writes: header 6 + payload + checksum 2.
pub const MAX_FRAME: usize = 6 + MAX_PAYLOAD + 2;

pub mod class {
    pub const NAV: u8 = 0x01;
    pub const ACK: u8 = 0x05;
    pub const CFG: u8 = 0x06;
}
pub mod msg {
    pub const NAV_PVT: (u8, u8) = (super::class::NAV, 0x07);
    pub const ACK_NAK: (u8, u8) = (super::class::ACK, 0x00);
    pub const ACK_ACK: (u8, u8) = (super::class::ACK, 0x01);
    pub const CFG_VALSET: (u8, u8) = (super::class::CFG, 0x8A);
}

/// 8-bit Fletcher over class, id, length and payload.
pub fn checksum(bytes: &[u8]) -> (u8, u8) {
    let (mut a, mut b) = (0u8, 0u8);
    for &x in bytes {
        a = a.wrapping_add(x);
        b = b.wrapping_add(a);
    }
    (a, b)
}

/// Write one UBX frame into `out`; returns its length, or `None` if it
/// doesn't fit.
pub fn encode(class: u8, id: u8, payload: &[u8], out: &mut [u8]) -> Option<usize> {
    let n = 6 + payload.len() + 2;
    if n > out.len() || payload.len() > u16::MAX as usize {
        return None;
    }
    let len = (payload.len() as u16).to_le_bytes();
    out[..6].copy_from_slice(&[SYNC1, SYNC2, class, id, len[0], len[1]]);
    out[6..6 + payload.len()].copy_from_slice(payload);
    let (a, b) = checksum(&out[2..6 + payload.len()]);
    out[n - 2] = a;
    out[n - 1] = b;
    Some(n)
}

/// A checked frame, borrowed from the parser until the next `push`.
#[derive(Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    pub class: u8,
    pub id: u8,
    pub payload: &'a [u8],
}

impl Frame<'_> {
    pub fn is(&self, (class, id): (u8, u8)) -> bool {
        self.class == class && self.id == id
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Sync1,
    Sync2,
    Class,
    Id,
    Len1,
    Len2,
    Payload,
    CkA,
    CkB,
}

/// Parser health counters, for the 1 Hz log.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ParserStats {
    pub frames: u32,
    pub bad_checksum: u32,
    /// Frames with a payload over [`MAX_PAYLOAD`], skipped whole.
    pub too_long: u32,
}

/// Byte-at-a-time UBX frame parser. Anything that isn't UBX (NMEA, noise) is
/// skipped while it hunts for `B5 62`.
pub struct Parser {
    state: State,
    class: u8,
    id: u8,
    len: usize,
    n: usize,
    ck: (u8, u8),
    ck_a: u8,
    buf: [u8; MAX_PAYLOAD],
    pub stats: ParserStats,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    pub const fn new() -> Self {
        Self {
            state: State::Sync1,
            class: 0,
            id: 0,
            len: 0,
            n: 0,
            ck: (0, 0),
            ck_a: 0,
            buf: [0; MAX_PAYLOAD],
            stats: ParserStats {
                frames: 0,
                bad_checksum: 0,
                too_long: 0,
            },
        }
    }

    fn ck(&mut self, x: u8) {
        self.ck.0 = self.ck.0.wrapping_add(x);
        self.ck.1 = self.ck.1.wrapping_add(self.ck.0);
    }

    /// Feed one byte. Returns a frame when this byte completes a valid one.
    pub fn push(&mut self, x: u8) -> Option<Frame<'_>> {
        use State::*;
        match self.state {
            Sync1 => {
                if x == SYNC1 {
                    self.state = Sync2;
                }
            }
            Sync2 => {
                self.state = match x {
                    SYNC2 => {
                        self.ck = (0, 0);
                        Class
                    }
                    SYNC1 => Sync2,
                    _ => Sync1,
                }
            }
            Class => {
                self.ck(x);
                self.class = x;
                self.state = Id;
            }
            Id => {
                self.ck(x);
                self.id = x;
                self.state = Len1;
            }
            Len1 => {
                self.ck(x);
                self.len = x as usize;
                self.state = Len2;
            }
            Len2 => {
                self.ck(x);
                self.len |= (x as usize) << 8;
                self.n = 0;
                self.state = if self.len == 0 { CkA } else { Payload };
            }
            Payload => {
                self.ck(x);
                if self.n < MAX_PAYLOAD {
                    self.buf[self.n] = x;
                }
                self.n += 1;
                if self.n == self.len {
                    self.state = CkA;
                }
            }
            CkA => {
                self.ck_a = x;
                self.state = CkB;
            }
            CkB => {
                self.state = Sync1;
                if (self.ck_a, x) != self.ck {
                    self.stats.bad_checksum += 1;
                } else if self.len > MAX_PAYLOAD {
                    self.stats.too_long += 1;
                } else {
                    self.stats.frames += 1;
                    return Some(Frame {
                        class: self.class,
                        id: self.id,
                        payload: &self.buf[..self.len],
                    });
                }
            }
        }
        None
    }
}

// ---------------------------------------------------------------------------
// Configuration (CFG-VALSET, M10 configuration keys)
// ---------------------------------------------------------------------------

/// A configuration key and its value. The key's size bits (28-30) say how
/// many value bytes go on the wire.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KeyVal(pub u32, pub u32);

impl KeyVal {
    /// Value size in bytes, from the key's size field.
    pub fn size(self) -> usize {
        match (self.0 >> 28) & 0x7 {
            1 | 2 => 1, // L (bool) and U1/E1/X1
            3 => 2,
            4 => 4,
            5 => 8,
            _ => 0,
        }
    }
}

/// Configuration keys used here (Interface Description chapter 4).
pub mod key {
    pub const UART1_BAUDRATE: u32 = 0x4052_0001;
    pub const UART1INPROT_UBX: u32 = 0x1073_0001;
    pub const UART1INPROT_NMEA: u32 = 0x1073_0002;
    pub const UART1OUTPROT_UBX: u32 = 0x1074_0001;
    pub const UART1OUTPROT_NMEA: u32 = 0x1074_0002;
    pub const MSGOUT_UBX_NAV_PVT_UART1: u32 = 0x2091_0007;
    pub const RATE_MEAS: u32 = 0x3021_0001;
    pub const RATE_NAV: u32 = 0x3021_0002;
    pub const NAVSPG_DYNMODEL: u32 = 0x2011_0021;
    pub const SIGNAL_GPS_ENA: u32 = 0x1031_001F;
    pub const SIGNAL_GAL_ENA: u32 = 0x1031_0021;
    pub const SIGNAL_BDS_ENA: u32 = 0x1031_0022;
    pub const SIGNAL_GLO_ENA: u32 = 0x1031_0025;
}

/// `CFG-NAVSPG-DYNMODEL` value for "airborne, < 4 g".
pub const DYNMODEL_AIRBORNE_4G: u32 = 8;

/// Layer bit for RAM: the setting lasts until power-off. The firmware
/// re-applies it every boot, so the receiver's flash is never touched.
pub const LAYER_RAM: u8 = 0x01;

/// What the flight controller wants from the receiver (FW-1 WP5): UBX only,
/// `NAV-PVT` at 10 Hz, airborne < 4 g, and GPS + Galileo + BeiDou (GLONASS
/// off, because all four at 10 Hz is over the M10's limit).
///
/// The baud rate isn't here: it's set on its own first, see
/// [`baud_valset`], because the reply to it arrives at the new rate.
pub const M10_CONFIG: [KeyVal; 12] = [
    KeyVal(key::UART1INPROT_UBX, 1),
    KeyVal(key::UART1INPROT_NMEA, 0),
    KeyVal(key::UART1OUTPROT_UBX, 1),
    KeyVal(key::UART1OUTPROT_NMEA, 0),
    KeyVal(key::MSGOUT_UBX_NAV_PVT_UART1, 1),
    KeyVal(key::RATE_MEAS, 100), // ms
    KeyVal(key::RATE_NAV, 1),
    KeyVal(key::NAVSPG_DYNMODEL, DYNMODEL_AIRBORNE_4G),
    KeyVal(key::SIGNAL_GPS_ENA, 1),
    KeyVal(key::SIGNAL_GAL_ENA, 1),
    KeyVal(key::SIGNAL_BDS_ENA, 1),
    KeyVal(key::SIGNAL_GLO_ENA, 0),
];

/// Build a `CFG-VALSET` frame (version 0, the given layers) into `out`.
/// Returns the frame length, or `None` if it doesn't fit.
pub fn valset(layers: u8, items: &[KeyVal], out: &mut [u8]) -> Option<usize> {
    let mut p = [0u8; MAX_PAYLOAD];
    p[..4].copy_from_slice(&[0x00, layers, 0, 0]);
    let mut n = 4;
    for kv in items {
        let size = kv.size();
        if size == 0 || size > 4 || n + 4 + size > p.len() {
            return None;
        }
        p[n..n + 4].copy_from_slice(&kv.0.to_le_bytes());
        p[n + 4..n + 4 + size].copy_from_slice(&kv.1.to_le_bytes()[..size]);
        n += 4 + size;
    }
    encode(msg::CFG_VALSET.0, msg::CFG_VALSET.1, &p[..n], out)
}

/// `CFG-VALSET` that moves UART1 to `baud` (RAM only).
pub fn baud_valset(baud: u32, out: &mut [u8]) -> Option<usize> {
    valset(LAYER_RAM, &[KeyVal(key::UART1_BAUDRATE, baud)], out)
}

/// What an ACK frame says about a message we sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Ack {
    Ack,
    Nak,
}

/// If `f` is an ACK-ACK or ACK-NAK for message `(class, id)`, say which.
pub fn ack_for(f: &Frame, (class, id): (u8, u8)) -> Option<Ack> {
    let about_it = f.payload.len() == 2 && f.payload[0] == class && f.payload[1] == id;
    match () {
        _ if about_it && f.is(msg::ACK_ACK) => Some(Ack::Ack),
        _ if about_it && f.is(msg::ACK_NAK) => Some(Ack::Nak),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// NAV-PVT
// ---------------------------------------------------------------------------

pub const NAV_PVT_LEN: usize = 92;

/// The `NAV-PVT` fields the flight controller uses, in u-blox units.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct NavPvt {
    /// GPS time of week, ms.
    pub itow_ms: u32,
    /// 0 none, 1 dead reckoning, 2 2D, 3 3D, 4 GNSS + DR, 5 time only.
    pub fix_type: u8,
    /// `flags`: bit 0 gnssFixOK, bit 1 diffSoln, bits 6-7 carrSoln.
    pub flags: u8,
    pub num_sv: u8,
    /// 1e-7 deg.
    pub lon: i32,
    pub lat: i32,
    /// Height above ellipsoid, mm.
    pub height_mm: i32,
    /// Height above mean sea level, mm (not on the bus; logged only).
    pub hmsl_mm: i32,
    pub h_acc_mm: u32,
    pub v_acc_mm: u32,
    /// NED velocity, mm/s.
    pub vel_mm_s: [i32; 3],
    pub s_acc_mm_s: u32,
    /// `flags3` bit 0: lat/lon/height are invalid.
    pub invalid_llh: bool,
}

impl NavPvt {
    pub fn parse(p: &[u8]) -> Option<NavPvt> {
        if p.len() != NAV_PVT_LEN {
            return None;
        }
        let u32_at = |i: usize| u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
        let i32_at = |i: usize| u32_at(i) as i32;
        Some(NavPvt {
            itow_ms: u32_at(0),
            fix_type: p[20],
            flags: p[21],
            num_sv: p[23],
            lon: i32_at(24),
            lat: i32_at(28),
            height_mm: i32_at(32),
            hmsl_mm: i32_at(36),
            h_acc_mm: u32_at(40),
            v_acc_mm: u32_at(44),
            vel_mm_s: [i32_at(48), i32_at(52), i32_at(56)],
            s_acc_mm_s: u32_at(68),
            invalid_llh: p[78] & 0x01 != 0,
        })
    }

    pub fn gnss_fix_ok(&self) -> bool {
        self.flags & 0x01 != 0
    }

    /// ICD-001 fix type. Dead reckoning and time-only count as no fix;
    /// GNSS + DR counts as 3D. A 3D fix is upgraded to DGPS / RTK from the
    /// `diffSoln` and `carrSoln` flags.
    pub fn icd_fix(&self) -> FixType {
        if !self.gnss_fix_ok() {
            return FixType::None;
        }
        match self.fix_type {
            2 => FixType::Fix2d,
            3 | 4 => match (self.flags >> 6) & 0x3 {
                2 => FixType::RtkFixed,
                1 => FixType::RtkFloat,
                _ if self.flags & 0x02 != 0 => FixType::Dgps,
                _ => FixType::Fix3d,
            },
            _ => FixType::None,
        }
    }

    /// The ICD-001 message. `t_us` is the receive time the board measured.
    /// `valid` needs gnssFixOK, at least a 2D fix and a valid position.
    pub fn to_fix(&self, t_us: TimeUs) -> GpsFix {
        const DEG_E7_TO_RAD: f64 = core::f64::consts::PI / 180.0 / 1e7;
        let fix = self.icd_fix();
        GpsFix {
            t_us,
            lat_rad: self.lat as f64 * DEG_E7_TO_RAD,
            lon_rad: self.lon as f64 * DEG_E7_TO_RAD,
            alt_m: self.height_mm as f32 / 1000.0,
            vel_n: self.vel_mm_s.map(|v| v as f32 / 1000.0),
            h_acc_m: self.h_acc_mm as f32 / 1000.0,
            v_acc_m: self.v_acc_mm as f32 / 1000.0,
            s_acc_mps: self.s_acc_mm_s as f32 / 1000.0,
            num_sats: self.num_sv,
            fix_type: fix as u8,
            valid: fix != FixType::None && !self.invalid_llh,
        }
    }
}

// ---------------------------------------------------------------------------
// Baud detection
// ---------------------------------------------------------------------------

/// Watches raw bytes at a trial baud rate and says whether a GNSS receiver is
/// talking: one checked UBX frame, or two NMEA sentence starts (`$G?`) after a
/// line break. At the wrong baud neither shows up.
#[derive(Default)]
pub struct BaudProbe {
    parser: Parser,
    nmea: u8,
    tail: [u8; 3],
}

impl BaudProbe {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, x: u8) {
        let _ = self.parser.push(x);
        self.tail = [self.tail[1], self.tail[2], x];
        if self.tail == *b"\n$G" {
            self.nmea = self.nmea.saturating_add(1);
        }
    }

    pub fn found(&self) -> bool {
        self.parser.stats.frames > 0 || self.nmea >= 2
    }
}
