//! Frame format of the engineering link (FW-1 WP7) and, later, the HIL link
//! (M6). Specified in `docs/icd/ICD-007-engineering-link.md`.
//!
//! On the wire every frame is
//!
//! ```text
//! COBS( msg_id u8 | icd_major u8 | postcard payload | CRC-16 LE ) 0x00
//! ```
//!
//! COBS removes every zero byte from the frame, so `0x00` only ever appears
//! as the delimiter: a receiver that joins mid-stream, or loses bytes, is back
//! in sync at the next zero. The CRC (CRC-16/IBM-3740, also called
//! CCITT-FALSE: poly 0x1021, init 0xFFFF) covers the ID, the ICD version and
//! the payload, and is sent little-endian.
//!
//! `no_std` and allocation-free, so the firmware and the PC tool share it.
#![no_std]

use crc::{Crc, CRC_16_IBM_3740};
use fc_msgs::{
    ActuatorCommand, AllocationStatus, AttCtrlStatus, BaroSample, BatteryStatus, BenchStatus,
    FlightMode, GpsFix, HilControl, HilStatus, HomePosition, ImuSample, LinkHeartbeat, LinkStatus, LoopStatus, MagSample,
    MaxSize, Message, ModeLogicStatus, MotorTest, ParamAck, ParamCommand, ParamInfo, ParamRequest, ParamStatus,
    ParamValue, ParamWrite, PosCtrlStatus, PropsOffAck, RateCtrlStatus,
    RcInput, VehicleState,
};

const CRC16: Crc<u16> = Crc::<u16>::new(&CRC_16_IBM_3740);

/// `msg_id` + `icd_major`.
pub const HEADER_LEN: usize = 2;
/// CRC-16 trailer.
pub const CRC_LEN: usize = 2;

/// Unencoded frame length (header + payload + CRC) for a payload of `payload` bytes.
pub const fn raw_len(payload: usize) -> usize {
    HEADER_LEN + payload + CRC_LEN
}

/// Worst-case bytes on the wire, delimiter included, for a payload of up to
/// `payload` bytes.
pub const fn wire_len(payload: usize) -> usize {
    cobs::max_encoding_length(raw_len(payload)) + 1
}

/// Worst-case bytes on the wire for one `M`. Size `encode` buffers with it.
pub const fn frame_len<M: Message>() -> usize {
    wire_len(M::POSTCARD_MAX_SIZE)
}

const fn max(a: usize, b: usize) -> usize {
    if a > b {
        a
    } else {
        b
    }
}

const fn max_of(sizes: &[usize]) -> usize {
    let mut m = 0;
    let mut i = 0;
    while i < sizes.len() {
        m = max(m, sizes[i]);
        i += 1;
    }
    m
}

/// Largest payload of any board → PC message. Add new messages here.
pub const MAX_PAYLOAD: usize = max_of(&[
    ImuSample::POSTCARD_MAX_SIZE,
    MagSample::POSTCARD_MAX_SIZE,
    BaroSample::POSTCARD_MAX_SIZE,
    GpsFix::POSTCARD_MAX_SIZE,
    RcInput::POSTCARD_MAX_SIZE,
    BatteryStatus::POSTCARD_MAX_SIZE,
    LinkStatus::POSTCARD_MAX_SIZE,
    ActuatorCommand::POSTCARD_MAX_SIZE,
    LoopStatus::POSTCARD_MAX_SIZE,
    BenchStatus::POSTCARD_MAX_SIZE,
    HilStatus::POSTCARD_MAX_SIZE,
    // Flight-core telemetry (FW-3 WP8). `VehicleState` is the largest frame.
    VehicleState::POSTCARD_MAX_SIZE,
    HomePosition::POSTCARD_MAX_SIZE,
    FlightMode::POSTCARD_MAX_SIZE,
    ModeLogicStatus::POSTCARD_MAX_SIZE,
    RateCtrlStatus::POSTCARD_MAX_SIZE,
    AttCtrlStatus::POSTCARD_MAX_SIZE,
    PosCtrlStatus::POSTCARD_MAX_SIZE,
    AllocationStatus::POSTCARD_MAX_SIZE,
    // Parameters (M7).
    ParamStatus::POSTCARD_MAX_SIZE,
    ParamInfo::POSTCARD_MAX_SIZE,
    ParamValue::POSTCARD_MAX_SIZE,
    ParamAck::POSTCARD_MAX_SIZE,
]);

/// Largest PC → board (uplink) payload. The board's uplink deframer only
/// needs [`UPLINK_WIRE_LEN`] bytes. `MotorTestStop` has no payload. Since M6
/// the uplink also carries the sim's sensor, RC and battery messages (HIL
/// builds act on them; `RcInput` is the largest) and `HilControl`.
pub const UPLINK_MAX_PAYLOAD: usize = max_of(&[
    MotorTest::POSTCARD_MAX_SIZE,
    PropsOffAck::POSTCARD_MAX_SIZE,
    LinkHeartbeat::POSTCARD_MAX_SIZE,
    HilControl::POSTCARD_MAX_SIZE,
    ImuSample::POSTCARD_MAX_SIZE,
    MagSample::POSTCARD_MAX_SIZE,
    BaroSample::POSTCARD_MAX_SIZE,
    GpsFix::POSTCARD_MAX_SIZE,
    RcInput::POSTCARD_MAX_SIZE,
    BatteryStatus::POSTCARD_MAX_SIZE,
    ParamRequest::POSTCARD_MAX_SIZE,
    ParamWrite::POSTCARD_MAX_SIZE,
    ParamCommand::POSTCARD_MAX_SIZE,
]);

/// Largest uplink frame on the wire, delimiter included.
pub const UPLINK_WIRE_LEN: usize = wire_len(UPLINK_MAX_PAYLOAD);

/// Largest frame on the wire, delimiter included. A [`Deframer`] needs
/// `MAX_WIRE_LEN - 1` bytes of buffer.
pub const MAX_WIRE_LEN: usize = wire_len(MAX_PAYLOAD);

const MAX_RAW_LEN: usize = raw_len(MAX_PAYLOAD);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The output buffer can't hold the frame.
    BufferTooSmall,
    /// The message is bigger than [`MAX_PAYLOAD`] (not listed there?).
    TooLarge,
    /// The bytes between two delimiters aren't valid COBS.
    Cobs,
    /// Too short to hold a header and a CRC.
    Short,
    /// The CRC doesn't match: corrupted on the wire.
    Crc,
    /// More bytes than [`Deframer`] can hold before a delimiter.
    Overflow,
    /// [`Frame::parse`] was asked for a different message than this frame holds.
    WrongId { got: u8, want: u8 },
    /// Same message, different ICD major version: the layout can't be trusted.
    IcdMismatch { got: u8, want: u8 },
    /// The payload doesn't decode as the message, or has bytes left over.
    Payload,
}

/// Encode `msg` as one complete frame, delimiter included, into `out`.
/// Returns the number of bytes to send.
pub fn encode<M: Message>(msg: &M, out: &mut [u8]) -> Result<usize, Error> {
    let mut raw = [0u8; MAX_RAW_LEN];
    raw[0] = M::ID;
    raw[1] = M::ICD_MAJOR;
    let n = postcard::to_slice(msg, &mut raw[HEADER_LEN..MAX_RAW_LEN - CRC_LEN])
        .map_err(|_| Error::TooLarge)?
        .len();
    let body = HEADER_LEN + n;
    let crc = CRC16.checksum(&raw[..body]);
    raw[body..body + CRC_LEN].copy_from_slice(&crc.to_le_bytes());

    let len = cobs::try_encode(&raw[..body + CRC_LEN], out).map_err(|_| Error::BufferTooSmall)?;
    *out.get_mut(len).ok_or(Error::BufferTooSmall)? = 0;
    Ok(len + 1)
}

/// A checked frame: its CRC matched. The payload is not decoded yet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    pub id: u8,
    pub icd_major: u8,
    pub payload: &'a [u8],
}

impl Frame<'_> {
    /// Decode the payload as `M`, checking the ID and the ICD major version.
    pub fn parse<M: Message>(&self) -> Result<M, Error> {
        if self.id != M::ID {
            return Err(Error::WrongId {
                got: self.id,
                want: M::ID,
            });
        }
        if self.icd_major != M::ICD_MAJOR {
            return Err(Error::IcdMismatch {
                got: self.icd_major,
                want: M::ICD_MAJOR,
            });
        }
        match postcard::take_from_bytes(self.payload) {
            Ok((msg, [])) => Ok(msg),
            _ => Err(Error::Payload),
        }
    }
}

/// Check one frame. `encoded` is the bytes between two delimiters (neither
/// delimiter included); it is decoded in place.
pub fn decode(encoded: &mut [u8]) -> Result<Frame<'_>, Error> {
    let n = cobs::decode_in_place(encoded).map_err(|_| Error::Cobs)?;
    if n < HEADER_LEN + CRC_LEN {
        return Err(Error::Short);
    }
    let raw = &encoded[..n];
    let (body, crc) = raw.split_at(n - CRC_LEN);
    if CRC16.checksum(body) != u16::from_le_bytes([crc[0], crc[1]]) {
        return Err(Error::Crc);
    }
    Ok(Frame {
        id: body[0],
        icd_major: body[1],
        payload: &body[HEADER_LEN..],
    })
}

/// Splits a byte stream into frames. Feed it bytes in any chunking; it
/// resynchronises at the next delimiter after garbage or a lost byte.
pub struct Deframer<const N: usize = { MAX_WIRE_LEN - 1 }> {
    buf: [u8; N],
    len: usize,
    overflow: bool,
}

impl<const N: usize> Deframer<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
            overflow: false,
        }
    }

    /// Feed one byte. Returns a result when `byte` was a delimiter that ended
    /// a frame; empty frames (two delimiters in a row) are skipped.
    pub fn push(&mut self, byte: u8) -> Option<Result<Frame<'_>, Error>> {
        if byte != 0 {
            if self.len < N {
                self.buf[self.len] = byte;
                self.len += 1;
            } else {
                self.overflow = true;
            }
            return None;
        }
        let len = core::mem::take(&mut self.len);
        if core::mem::take(&mut self.overflow) {
            return Some(Err(Error::Overflow));
        }
        if len == 0 {
            return None;
        }
        Some(decode(&mut self.buf[..len]))
    }
}

impl<const N: usize> Default for Deframer<N> {
    fn default() -> Self {
        Self::new()
    }
}
