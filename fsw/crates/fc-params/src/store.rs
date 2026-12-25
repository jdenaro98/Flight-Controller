//! Parameter storage in the MCU's own flash (M7, ICD-005 "Storage").
//!
//! Two flash sectors hold a series of **images**. A save appends a new image
//! behind the last one and never touches the old ones, so a power cut in the
//! middle of a save leaves the previous image in force. When a sector is
//! full the next image goes to the other one, which [`Store::prepare`] keeps
//! erased. Erasing stalls the CPU for a second or more on these chips, so it
//! only ever happens there, at boot before the watchdog runs, and never
//! during a save.
//!
//! An image holds only the values that differ from the firmware's defaults,
//! each under a hash of its name. A firmware update can therefore add, drop
//! or reorder parameters without losing the rest, and an untouched parameter
//! follows a new default.
//!
//! ```text
//! image  = header | entry... | zero padding to a multiple of 32 bytes
//! header = magic u32 | version u16 | entries u16 | sequence u32
//!        | body length u32 | CRC-32 u32 | reserved [u8; 12]
//! entry  = name hash u32 | kind u8 | elements u8 | elements, little-endian
//! ```
//! All little-endian. The CRC (CRC-32/ISO-HDLC) covers the header up to
//! itself, then the body.

use crate::set::VehicleParams;
use crate::table::{Kind, ParamDef, TABLE};
use crc::{Crc, CRC_32_ISO_HDLC};
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};

const CRC32: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);

/// "FCPM".
const MAGIC: u32 = 0x4D50_4346;
const VERSION: u16 = 1;
const HEADER: usize = 32;
/// Header bytes the CRC covers.
const HEADER_CRC: usize = 16;
/// Images start and end on this. The coarsest write size in use (H7: 256 bit).
const ALIGN: usize = 32;
const ENTRY_HEADER: usize = 6;

const fn round_up(n: usize) -> usize {
    n.div_ceil(ALIGN) * ALIGN
}

/// Largest image: every parameter changed.
pub const IMAGE_MAX: usize = {
    let mut n = HEADER;
    let mut i = 0;
    while i < TABLE_LEN {
        n += ENTRY_HEADER + ENTRY_BYTES[i];
        i += 1;
    }
    round_up(n)
};
const TABLE_LEN: usize = crate::table::TABLE.len();
const ENTRY_BYTES: [usize; TABLE_LEN] = {
    let mut out = [0; TABLE_LEN];
    let mut i = 0;
    while i < TABLE_LEN {
        out[i] = TABLE[i].kind.size() * TABLE[i].len as usize;
        i += 1;
    }
    out
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StoreError {
    /// The flash driver reported an error.
    Flash,
    /// What was written doesn't read back.
    Verify,
    /// Both sectors are in use; the next boot frees one.
    Full,
}

/// What [`Store::load`] found.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Loaded {
    /// An image was found and its CRC is good.
    pub found: bool,
    /// Parameters taken from it.
    pub applied: u16,
    /// Stored parameters this firmware can't take: unknown name, another
    /// type or size, or a value that is out of range now. They keep their
    /// defaults.
    pub skipped: u16,
    /// There is data behind the image that was used (or data and no image at
    /// all) that isn't a good image: a save was cut short, or the flash was
    /// written by a firmware with another format.
    pub damaged: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Image {
    sector: usize,
    /// From the start of the sector.
    offset: usize,
    len: usize,
    sequence: u32,
}

/// The two sectors. Offsets are the flash driver's.
pub struct Store<F> {
    flash: F,
    sectors: [u32; 2],
    size: usize,
    /// Where the next image can start in each sector (`size` = full).
    free: [usize; 2],
    newest: Option<Image>,
}

impl<F: NorFlash> Store<F> {
    /// Look through both sectors. `size` is one sector's size.
    pub fn open(flash: F, sectors: [u32; 2], size: usize) -> Result<Self, StoreError> {
        let mut s = Self {
            flash,
            sectors,
            size,
            free: [0; 2],
            newest: None,
        };
        for i in 0..2 {
            s.scan(i)?;
        }
        Ok(s)
    }

    /// Erase the sector the next change-over needs, if it isn't blank.
    /// Returns whether it erased. Takes seconds and stalls the CPU: call it
    /// at boot, before anything time-critical (or a watchdog) runs.
    pub fn prepare(&mut self) -> Result<bool, StoreError> {
        let stale = match self.newest {
            Some(n) => 1 - n.sector,
            // No image anywhere: only a problem once neither sector has room.
            None if self.free.iter().all(|&f| f + IMAGE_MAX > self.size) => 0,
            None => return Ok(false),
        };
        if self.free_in(stale) == 0 {
            return Ok(false);
        }
        let from = self.base(stale);
        self.flash
            .erase(from, from + self.size as u32)
            .map_err(|_| StoreError::Flash)?;
        self.scan(stale)?;
        Ok(true)
    }

    /// The newest image's values on top of `p` (the defaults).
    pub fn load(&mut self, p: &mut VehicleParams) -> Result<Loaded, StoreError> {
        let Some(n) = self.newest else {
            return Ok(Loaded {
                damaged: self.free != [0; 2],
                ..Default::default()
            });
        };
        let mut buf = [0u8; IMAGE_MAX];
        // An image from a firmware with more parameters may be longer; its
        // CRC was checked by `scan`, so the entries can be walked in pieces.
        let mut out = Loaded {
            found: true,
            damaged: self.free_in(n.sector) > n.offset + n.len,
            ..Default::default()
        };
        let mut at = HEADER;
        while at + ENTRY_HEADER <= n.len {
            let want = (n.len - at).min(buf.len());
            let chunk = buf.get_mut(..want).ok_or(StoreError::Flash)?;
            self.read(n.sector, n.offset + at, chunk)?;
            let used = read_entries(chunk, p, &mut out);
            if used == 0 {
                break;
            }
            at += used;
        }
        Ok(out)
    }

    /// Store `p`, as differences from `defaults`. Blocks for the writing (some
    /// ms) but never erases.
    pub fn save(&mut self, p: &VehicleParams, defaults: &VehicleParams) -> Result<(), StoreError> {
        let mut buf = [0u8; IMAGE_MAX];
        let sequence = self.newest.map_or(1, |n| n.sequence.wrapping_add(1));
        let len = encode(p, defaults, sequence, &mut buf);
        let image = buf.get(..len).ok_or(StoreError::Full)?;

        let first = self.newest.map_or(0, |n| n.sector);
        let sector = [first, 1 - first]
            .into_iter()
            .find(|&s| self.free_in(s) + len <= self.size)
            .ok_or(StoreError::Full)?;
        let offset = self.free_in(sector);
        // Taken even if the write fails: those cells aren't blank any more.
        self.set_free(sector, offset + len);
        let at = self.base(sector) + offset as u32;
        self.flash.write(at, image).map_err(|_| StoreError::Flash)?;

        let mut back = [0u8; ALIGN];
        for (i, want) in image.chunks(ALIGN).enumerate() {
            self.read(sector, offset + i * ALIGN, &mut back)?;
            if back.get(..want.len()) != Some(want) {
                return Err(StoreError::Verify);
            }
        }
        self.newest = Some(Image {
            sector,
            offset,
            len,
            sequence,
        });
        Ok(())
    }

    /// Give the flash driver back.
    pub fn release(self) -> F {
        self.flash
    }

    fn base(&self, sector: usize) -> u32 {
        self.sectors.get(sector).copied().unwrap_or_default()
    }

    fn free_in(&self, sector: usize) -> usize {
        self.free.get(sector).copied().unwrap_or(self.size)
    }

    fn set_free(&mut self, sector: usize, to: usize) {
        if let Some(f) = self.free.get_mut(sector) {
            *f = to;
        }
    }

    fn read(&mut self, sector: usize, offset: usize, out: &mut [u8]) -> Result<(), StoreError> {
        let at = self.base(sector) + offset as u32;
        ReadNorFlash::read(&mut self.flash, at, out).map_err(|_| StoreError::Flash)
    }

    /// Find a sector's good images and the end of everything written in it.
    fn scan(&mut self, sector: usize) -> Result<(), StoreError> {
        let mut used = 0;
        let mut at = 0;
        let mut block = [0u8; ALIGN];
        while at + ALIGN <= self.size {
            self.read(sector, at, &mut block)?;
            if block.iter().any(|&b| b != 0xFF) {
                used = at + ALIGN;
            }
            match self.check(sector, at, &block)? {
                Some(image) => {
                    used = at + image.len;
                    at = used;
                    if self.newest.is_none_or(|n| image.sequence > n.sequence) {
                        self.newest = Some(image);
                    }
                }
                // Blank, or the remains of an interrupted write: look for the
                // next image at every place one can start.
                None => at += ALIGN,
            }
        }
        self.set_free(sector, used);
        Ok(())
    }

    /// The image whose header is `header`, if it is complete.
    fn check(
        &mut self,
        sector: usize,
        offset: usize,
        header: &[u8; HEADER],
    ) -> Result<Option<Image>, StoreError> {
        let word = |at: usize| le_u32(header, at);
        if word(0) != MAGIC || word(4) & 0xFFFF != u32::from(VERSION) {
            return Ok(None);
        }
        let body = word(12) as usize;
        if body > self.size - offset - HEADER {
            return Ok(None);
        }
        let mut digest = CRC32.digest();
        digest.update(header.get(..HEADER_CRC).unwrap_or_default());
        let mut buf = [0u8; 64];
        let mut done = 0;
        while done < body {
            let n = (body - done).min(buf.len());
            let part = buf.get_mut(..n).unwrap_or_default();
            self.read(sector, offset + HEADER + done, part)?;
            digest.update(part);
            done += n;
        }
        Ok((digest.finalize() == word(HEADER_CRC)).then_some(Image {
            sector,
            offset,
            len: round_up(HEADER + body),
            sequence: word(8),
        }))
    }
}

fn le_u32(b: &[u8], at: usize) -> u32 {
    b.get(at..at + 4)
        .and_then(|s| s.try_into().ok())
        .map_or(0, u32::from_le_bytes)
}

/// Append to a buffer that is known to be big enough ([`IMAGE_MAX`]).
struct Writer<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl Writer<'_> {
    fn put(&mut self, bytes: &[u8]) {
        if let Some(to) = self.buf.get_mut(self.len..self.len + bytes.len()) {
            to.copy_from_slice(bytes);
            self.len += bytes.len();
        }
    }
}

/// The image of `p` into `buf`; returns its padded length.
fn encode(
    p: &VehicleParams,
    defaults: &VehicleParams,
    sequence: u32,
    buf: &mut [u8; IMAGE_MAX],
) -> usize {
    buf.fill(0);
    let mut entries = 0u16;
    let mut w = Writer {
        buf: buf.as_mut_slice(),
        len: HEADER,
    };
    for d in TABLE.iter().filter(|d| d.differs(p, defaults)) {
        entries += 1;
        w.put(&d.hash.to_le_bytes());
        w.put(&[d.kind as u8, d.len]);
        for i in 0..usize::from(d.len) {
            let v = d.get(p, i);
            match d.kind {
                Kind::F32 => w.put(&(v as f32).to_le_bytes()),
                Kind::F64 => w.put(&v.to_le_bytes()),
                Kind::U8 | Kind::Bool => w.put(&[v as u8]),
            }
        }
    }
    let end = w.len;
    w.len = 0;
    w.put(&MAGIC.to_le_bytes());
    w.put(&VERSION.to_le_bytes());
    w.put(&entries.to_le_bytes());
    w.put(&sequence.to_le_bytes());
    w.put(&((end - HEADER) as u32).to_le_bytes());
    let mut digest = CRC32.digest();
    digest.update(w.buf.get(..HEADER_CRC).unwrap_or_default());
    digest.update(w.buf.get(HEADER..end).unwrap_or_default());
    w.put(&digest.finalize().to_le_bytes());
    round_up(end)
}

/// Apply the whole entries in `bytes`; returns how many bytes they took. The
/// zero padding reads as an entry with no elements and ends the walk.
fn read_entries(bytes: &[u8], p: &mut VehicleParams, out: &mut Loaded) -> usize {
    let mut at = 0;
    while let Some(&[kind, len]) = bytes
        .get(at + 4..at + ENTRY_HEADER)
        .and_then(|s| s.first_chunk::<2>())
    {
        let Some(kind_ok) = Kind::from_u8(kind).filter(|_| len > 0) else {
            break;
        };
        let size = kind_ok.size() * usize::from(len);
        let Some(data) = bytes.get(at + ENTRY_HEADER..at + ENTRY_HEADER + size) else {
            break;
        };
        let hash = le_u32(bytes, at);
        let def = TABLE
            .iter()
            .find(|d| d.hash == hash && d.kind == kind_ok && d.len == len);
        if def.is_some_and(|d| read_values(d, data, p)) {
            out.applied += 1;
        } else {
            out.skipped += 1;
        }
        at += ENTRY_HEADER + size;
    }
    at
}

/// All elements or none.
fn read_values(d: &ParamDef, data: &[u8], p: &mut VehicleParams) -> bool {
    let mut new = *p;
    for (i, raw) in data.chunks_exact(d.kind.size()).enumerate() {
        let v = match d.kind {
            Kind::F32 => raw.try_into().map(f32::from_le_bytes).map(f64::from),
            Kind::F64 => raw.try_into().map(f64::from_le_bytes),
            Kind::U8 | Kind::Bool => Ok(raw.first().map_or(0.0, |&b| f64::from(b))),
        };
        if !v.is_ok_and(|v| d.set(&mut new, i, v).is_ok()) {
            return false;
        }
    }
    *p = new;
    true
}
