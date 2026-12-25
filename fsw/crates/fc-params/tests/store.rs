//! Parameter storage (M7) on a simulated flash that behaves like the real
//! one: writes only clear bits, erases whole sectors, and can lose power
//! after any number of bytes.

use embedded_storage::nor_flash::{
    ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash,
};
use fc_params::store::{Loaded, Store, StoreError, IMAGE_MAX};
use fc_params::table::{index_of, TABLE};
use fc_params::VehicleParams;

const SECTOR: usize = 16 * 1024;
const SECTORS: [u32; 2] = [0x4000, 0x8000];

#[derive(Debug)]
struct Cut;
impl NorFlashError for Cut {
    fn kind(&self) -> NorFlashErrorKind {
        NorFlashErrorKind::Other
    }
}

struct Flash {
    mem: Vec<u8>,
    /// Bytes that can still be written before the power goes.
    power: usize,
    erases: usize,
}

impl Flash {
    fn new() -> Self {
        Self {
            mem: vec![0xFF; 0xC000],
            power: usize::MAX,
            erases: 0,
        }
    }
}

impl ErrorType for Flash {
    type Error = Cut;
}
impl ReadNorFlash for Flash {
    const READ_SIZE: usize = 1;
    fn read(&mut self, at: u32, out: &mut [u8]) -> Result<(), Cut> {
        let at = at as usize;
        out.copy_from_slice(&self.mem[at..at + out.len()]);
        Ok(())
    }
    fn capacity(&self) -> usize {
        self.mem.len()
    }
}
impl NorFlash for Flash {
    const WRITE_SIZE: usize = 32;
    const ERASE_SIZE: usize = SECTOR;
    fn erase(&mut self, from: u32, to: u32) -> Result<(), Cut> {
        assert!(from as usize % SECTOR == 0 && to as usize % SECTOR == 0);
        assert!(from >= 0x4000, "erased the firmware");
        self.mem[from as usize..to as usize].fill(0xFF);
        self.erases += 1;
        Ok(())
    }
    fn write(&mut self, at: u32, bytes: &[u8]) -> Result<(), Cut> {
        assert!(at as usize % 32 == 0 && bytes.len() % 32 == 0);
        for (i, &b) in bytes.iter().enumerate() {
            if self.power == 0 {
                return Err(Cut);
            }
            self.power -= 1;
            let cell = &mut self.mem[at as usize + i];
            assert_eq!(*cell, 0xFF, "wrote a cell twice without an erase");
            *cell = b;
        }
        Ok(())
    }
}

fn open(f: Flash) -> Store<Flash> {
    Store::open(f, SECTORS, SECTOR).unwrap()
}

/// A reboot: scan, free the other sector, load over the defaults.
fn boot(f: Flash) -> (Store<Flash>, VehicleParams, Loaded) {
    let mut s = open(f);
    s.prepare().unwrap();
    let mut p = VehicleParams::default();
    let l = s.load(&mut p).unwrap();
    (s, p, l)
}

fn with_kp(kp: f32) -> VehicleParams {
    let mut p = VehicleParams::default();
    p.core.rate.kp[0] = kp;
    p
}

const DEFAULTS: fn() -> VehicleParams = VehicleParams::default;

#[test]
fn blank_flash_gives_the_defaults() {
    let (s, p, l) = boot(Flash::new());
    assert_eq!((p, l), (DEFAULTS(), Loaded::default()));
    assert_eq!(s.release().erases, 0);
}

#[test]
fn every_parameter_survives_a_reboot() {
    let mut want = DEFAULTS();
    for d in TABLE {
        for i in 0..usize::from(d.len) {
            let v = if d.get(&want, i) == d.max {
                d.min
            } else {
                d.max
            };
            d.set(&mut want, i, v).unwrap();
        }
    }
    let (mut s, _, _) = boot(Flash::new());
    s.save(&want, &DEFAULTS()).unwrap();
    let (_, got, l) = boot(s.release());
    assert_eq!(got, want);
    let all = Loaded {
        found: true,
        applied: TABLE.len() as u16,
        ..Default::default()
    };
    assert_eq!(l, all);
}

#[test]
fn only_changes_are_stored() {
    let (mut s, _, _) = boot(Flash::new());
    s.save(&with_kp(0.3), &DEFAULTS()).unwrap();
    // A later firmware with another default for a parameter never touched.
    let mut p = DEFAULTS();
    p.core.att.kp[0] = 25.0;
    let l = open(s.release()).load(&mut p).unwrap();
    assert_eq!(l.applied, 1);
    assert_eq!((p.core.rate.kp[0], p.core.att.kp[0]), (0.3, 25.0));
}

/// Power lost after any number of bytes of a save: the previous set is still
/// in force, the interruption is reported, and saving works again.
#[test]
fn a_power_cut_keeps_the_previous_set() {
    // The image's length, from a complete save.
    let (mut s, _, _) = boot(Flash::new());
    s.save(&with_kp(0.2), &DEFAULTS()).unwrap();
    let len = s.release().mem.iter().rposition(|&b| b != 0xFF).unwrap() + 1 - 0x4000;
    for cut in 0..len.next_multiple_of(32) {
        let (mut s, _, _) = boot(Flash::new());
        s.save(&with_kp(0.2), &DEFAULTS()).unwrap();
        let mut f = s.release();
        f.power = cut;
        let mut s = open(f);
        assert_eq!(s.save(&with_kp(0.4), &DEFAULTS()), Err(StoreError::Flash));
        let mut f = s.release();
        f.power = usize::MAX;
        let (mut s, p, l) = boot(f);
        // The last bytes are padding: once the CRC'd part is in, the new set
        // counts.
        let kp = p.core.rate.kp[0];
        assert!(kp == 0.2 || (kp == 0.4 && cut > 32), "cut {cut}: {kp}");
        assert!(l.found && l.skipped == 0);
        assert_eq!(l.damaged, kp == 0.2 && cut > 0, "cut {cut}");
        s.save(&with_kp(0.5), &DEFAULTS()).unwrap();
        let (_, p, l) = boot(s.release());
        assert_eq!((p.core.rate.kp[0], l.damaged), (0.5, false));
    }
}

/// Thousands of saves: the newest always wins, the sectors take turns, and a
/// save never erases.
#[test]
fn sectors_take_turns() {
    let mut f = Flash::new();
    for n in 0..1500 {
        let want = with_kp(0.001 * (n + 1) as f32);
        let (mut s, _, _) = boot(f);
        s.save(&want, &DEFAULTS()).unwrap();
        f = s.release();
        let mut p = DEFAULTS();
        let mut s = open(f);
        s.load(&mut p).unwrap();
        assert_eq!(p, want, "save {n}");
        f = s.release();
    }
    assert!((2..12).contains(&f.erases), "{} erases", f.erases);
}

/// Without a reboot in between the store runs out instead of erasing in
/// flight, and the next boot frees a sector.
#[test]
fn full_until_the_next_boot() {
    let (mut s, _, _) = boot(Flash::new());
    let mut saves = 0;
    let err = loop {
        match s.save(&with_kp(0.001 * (saves + 1) as f32), &DEFAULTS()) {
            Ok(()) => saves += 1,
            Err(e) => break e,
        }
    };
    assert_eq!(err, StoreError::Full);
    assert_eq!(saves, 2 * SECTOR / 64);
    let (mut s, p, _) = boot(s.release());
    assert_eq!(p, with_kp(0.001 * saves as f32));
    s.save(&with_kp(1.0), &DEFAULTS()).unwrap();
}

#[test]
fn flipped_bits_are_noticed() {
    let (mut s, _, _) = boot(Flash::new());
    s.save(&with_kp(0.2), &DEFAULTS()).unwrap();
    s.save(&with_kp(0.4), &DEFAULTS()).unwrap();
    let good = s.release().mem;
    for bit in 0..(20 + 6 + 12) * 8 {
        let mut f = Flash::new();
        f.mem = good.clone();
        f.mem[0x4000 + 64 + if bit / 8 < 20 { bit / 8 } else { bit / 8 + 12 }] ^= 1 << (bit % 8);
        let (_, p, l) = boot(f);
        assert_eq!((p.core.rate.kp[0], l.damaged), (0.2, true), "bit {bit}");
    }
}

/// Stored by another firmware: names it doesn't know, a type that changed,
/// a value now out of range.
#[test]
fn unknown_and_impossible_values_are_skipped_and_counted() {
    let (mut s, _, _) = boot(Flash::new());
    let mut p = with_kp(0.3);
    p.core.ml.rtl_alt = 40.0;
    p.core.est.kp_acc = 2.0;
    p.core.alloc.idle = 0.9; // beyond the table's limit, not set through it
    s.save(&p, &DEFAULTS()).unwrap();
    let mut f = s.release();
    let hash = TABLE[index_of("ml.rtl_alt").unwrap()].hash.to_le_bytes();
    let at = f.mem.windows(4).position(|w| w == hash).unwrap();
    f.mem[at] ^= 0xFF; // a name this firmware doesn't have
    fix_crc(&mut f.mem);
    let (_, p, l) = boot(f);
    assert_eq!((l.applied, l.skipped), (2, 2));
    assert_eq!(p.core.rate.kp[0], 0.3);
    assert_eq!(p.core.est.kp_acc, 2.0);
    assert_eq!(p.core.ml.rtl_alt, DEFAULTS().core.ml.rtl_alt);
    assert_eq!(p.core.alloc.idle, DEFAULTS().core.alloc.idle);
}

#[test]
fn foreign_data_is_reported_not_used() {
    let mut f = Flash::new();
    f.mem[0x4000..0x4100].fill(0x5A);
    let (mut s, p, l) = boot(f);
    assert_eq!(p, DEFAULTS());
    assert!(!l.found && l.damaged);
    s.save(&with_kp(0.3), &DEFAULTS()).unwrap();
    let (_, p, l) = boot(s.release());
    assert!(l.found && !l.damaged);
    assert_eq!(p, with_kp(0.3));
}

#[test]
fn an_image_is_small_enough_for_the_real_sectors() {
    // 128 KB on the H723, 256 KB on the F767.
    assert!(IMAGE_MAX * 32 < 128 * 1024, "{IMAGE_MAX}");
}

/// Recompute the first image's CRC after editing its body.
fn fix_crc(mem: &mut [u8]) {
    let i = 0x4000;
    let body = u32::from_le_bytes(mem[i + 12..i + 16].try_into().unwrap()) as usize;
    let c = crc::Crc::<u32>::new(&crc::CRC_32_ISO_HDLC);
    let mut d = c.digest();
    d.update(&mem[i..i + 16]);
    d.update(&mem[i + 32..i + 32 + body]);
    let v = d.finalize().to_le_bytes();
    mem[i + 16..i + 20].copy_from_slice(&v);
}
