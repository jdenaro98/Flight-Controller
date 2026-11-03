//! Host tests for the UBX parser, the M10 configuration frames and the
//! NAV-PVT → GpsFix conversion.

use fc_drivers::ubx::{
    ack_for, baud_valset, checksum, encode, key, msg, valset, Ack, BaudProbe, KeyVal, NavPvt,
    Parser, M10_CONFIG, MAX_FRAME, NAV_PVT_LEN,
};
use fc_msgs::FixType;

/// Feed a byte stream; collect (class, id, payload) of every frame.
fn parse_all(p: &mut Parser, bytes: &[u8]) -> Vec<(u8, u8, Vec<u8>)> {
    let mut out = Vec::new();
    for &b in bytes {
        if let Some(f) = p.push(b) {
            out.push((f.class, f.id, f.payload.to_vec()));
        }
    }
    out
}

fn frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let mut buf = [0u8; 512];
    let n = encode(class, id, payload, &mut buf).unwrap();
    buf[..n].to_vec()
}

#[test]
fn checksum_matches_known_frames() {
    // Well-known frames from u-blox documentation and tools.
    assert_eq!(
        frame(0x06, 0x08, &[]),
        [0xB5, 0x62, 0x06, 0x08, 0, 0, 0x0E, 0x30]
    ); // CFG-RATE poll
    assert_eq!(
        frame(0x0A, 0x04, &[]),
        [0xB5, 0x62, 0x0A, 0x04, 0, 0, 0x0E, 0x34]
    ); // MON-VER poll
    assert_eq!(
        frame(0x05, 0x01, &[0x06, 0x00]), // ACK-ACK for CFG-PRT
        [0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x00, 0x0E, 0x37]
    );
    assert_eq!(
        checksum(&[0x05, 0x01, 0x02, 0x00, 0x06, 0x00]),
        (0x0E, 0x37)
    );
}

#[test]
fn parser_finds_frames_among_nmea_and_noise() {
    let mut s = b"$GNGGA,,,,,,0,00,99.99,,,,,,*56\r\n".to_vec();
    s.extend([0xB5, 0xB5, 0x00, 0x62]); // false starts
    s.extend(frame(0x05, 0x01, &[0x06, 0x8A]));
    s.extend(b"$GNRMC,,V,,,,,,,,,,N*4D\r\n");
    s.extend(frame(0x01, 0x07, &[7u8; NAV_PVT_LEN]));
    let mut p = Parser::new();
    let got = parse_all(&mut p, &s);
    assert_eq!(got.len(), 2);
    assert_eq!(
        (got[0].0, got[0].1, got[0].2.as_slice()),
        (0x05, 0x01, &[0x06, 0x8A][..])
    );
    assert_eq!(
        (got[1].0, got[1].1, got[1].2.len()),
        (0x01, 0x07, NAV_PVT_LEN)
    );
    assert_eq!(p.stats.bad_checksum, 0);
}

#[test]
fn frames_split_at_every_point_still_parse() {
    let f = frame(0x01, 0x07, &(0..NAV_PVT_LEN as u8).collect::<Vec<_>>());
    let stream: Vec<u8> = [f.clone(), f.clone(), f].concat();
    for cut in 0..stream.len() {
        let mut p = Parser::new();
        let mut got = parse_all(&mut p, &stream[..cut]);
        got.extend(parse_all(&mut p, &stream[cut..]));
        assert_eq!(got.len(), 3, "cut at {cut}");
    }
}

#[test]
fn bad_checksum_is_dropped_and_parser_recovers() {
    let mut bad = frame(0x05, 0x01, &[0x06, 0x8A]);
    let n = bad.len();
    bad[n - 1] ^= 0xFF;
    let mut s = bad;
    s.extend(frame(0x05, 0x00, &[0x06, 0x8A]));
    let mut p = Parser::new();
    let got = parse_all(&mut p, &s);
    assert_eq!(got.len(), 1);
    assert_eq!((got[0].0, got[0].1), (0x05, 0x00));
    assert_eq!(p.stats.bad_checksum, 1);
}

#[test]
fn long_frames_are_skipped_whole() {
    let mut s = frame(0x0A, 0x04, &[0x41; 200]); // MON-VER sized
    s.extend(frame(0x05, 0x01, &[0x06, 0x8A]));
    let mut p = Parser::new();
    let got = parse_all(&mut p, &s);
    assert_eq!(got.len(), 1);
    assert_eq!(p.stats.too_long, 1);
}

#[test]
fn key_sizes() {
    assert_eq!(KeyVal(key::UART1OUTPROT_NMEA, 0).size(), 1); // L
    assert_eq!(KeyVal(key::NAVSPG_DYNMODEL, 8).size(), 1); // E1
    assert_eq!(KeyVal(key::MSGOUT_UBX_NAV_PVT_UART1, 1).size(), 1); // U1
    assert_eq!(KeyVal(key::RATE_MEAS, 100).size(), 2); // U2
    assert_eq!(KeyVal(key::UART1_BAUDRATE, 115_200).size(), 4); // U4
}

#[test]
fn valset_layout() {
    let mut out = [0u8; MAX_FRAME];
    let n = valset(
        0x01,
        &[
            KeyVal(key::RATE_MEAS, 100),
            KeyVal(key::UART1OUTPROT_NMEA, 0),
        ],
        &mut out,
    )
    .unwrap();
    let mut p = Parser::new();
    let got = parse_all(&mut p, &out[..n]);
    assert_eq!(got.len(), 1, "valid frame");
    let (class, id, payload) = &got[0];
    assert_eq!((*class, *id), msg::CFG_VALSET);
    assert_eq!(
        payload.as_slice(),
        [
            0x00, 0x01, 0x00, 0x00, // version, layers RAM, reserved
            0x01, 0x00, 0x21, 0x30, 100, 0, // CFG-RATE-MEAS = 100 (U2)
            0x02, 0x00, 0x74, 0x10, 0, // CFG-UART1OUTPROT-NMEA = 0 (L)
        ]
    );
}

#[test]
fn m10_config_fits_and_says_what_wp5_wants() {
    let mut out = [0u8; MAX_FRAME];
    assert!(valset(0x01, &M10_CONFIG, &mut out).is_some());
    let get = |k| M10_CONFIG.iter().find(|kv| kv.0 == k).unwrap().1;
    assert_eq!(get(key::UART1OUTPROT_NMEA), 0, "NMEA off");
    assert_eq!(get(key::UART1OUTPROT_UBX), 1);
    assert_eq!(
        get(key::MSGOUT_UBX_NAV_PVT_UART1),
        1,
        "NAV-PVT every solution"
    );
    assert_eq!(get(key::RATE_MEAS), 100, "10 Hz");
    assert_eq!(get(key::NAVSPG_DYNMODEL), 8, "airborne <4g");
    assert_eq!(get(key::SIGNAL_GLO_ENA), 0, "GLONASS off for 10 Hz");

    let n = baud_valset(115_200, &mut out).unwrap();
    assert_eq!(
        &out[10..18],
        &[0x01, 0x00, 0x52, 0x40, 0x00, 0xC2, 0x01, 0x00]
    );
    assert_eq!(n, 6 + 12 + 2);
}

#[test]
fn ack_matching() {
    let mut p = Parser::new();
    let ack = frame(0x05, 0x01, &[0x06, 0x8A]);
    let nak = frame(0x05, 0x00, &[0x06, 0x8A]);
    let other = frame(0x05, 0x01, &[0x06, 0x00]);
    for (bytes, want) in [(ack, Some(Ack::Ack)), (nak, Some(Ack::Nak)), (other, None)] {
        let mut got = None;
        for b in bytes {
            if let Some(f) = p.push(b) {
                got = ack_for(&f, msg::CFG_VALSET);
            }
        }
        assert_eq!(got, want);
    }
}

/// A NAV-PVT payload with the given fields set.
fn pvt(fix_type: u8, flags: u8, lat_e7: i32, lon_e7: i32) -> [u8; NAV_PVT_LEN] {
    let mut p = [0u8; NAV_PVT_LEN];
    let put = |p: &mut [u8; NAV_PVT_LEN], at: usize, v: u32| {
        p[at..at + 4].copy_from_slice(&v.to_le_bytes())
    };
    put(&mut p, 0, 123_456_000); // iTOW
    p[20] = fix_type;
    p[21] = flags;
    p[23] = 14; // numSV
    put(&mut p, 24, lon_e7 as u32);
    put(&mut p, 28, lat_e7 as u32);
    put(&mut p, 32, 52_345); // height, mm
    put(&mut p, 36, 10_000); // hMSL
    put(&mut p, 40, 1_500); // hAcc, mm
    put(&mut p, 44, 2_500); // vAcc
    put(&mut p, 48, 1_000); // velN, mm/s
    put(&mut p, 52, (-2_000i32) as u32); // velE
    put(&mut p, 56, 300); // velD
    put(&mut p, 68, 400); // sAcc
    p
}

#[test]
fn nav_pvt_to_gps_fix() {
    let lat = 422_906_789; // 42.2906789°
    let lon = -712_345_678; // -71.2345678°
    let raw = NavPvt::parse(&pvt(3, 0x01, lat, lon)).unwrap();
    assert_eq!(raw.itow_ms, 123_456_000);
    let f = raw.to_fix(777);
    let deg = core::f64::consts::PI / 180.0;
    assert_eq!(f.t_us, 777);
    assert!((f.lat_rad - 42.290_678_9 * deg).abs() < 1e-12);
    assert!((f.lon_rad + 71.234_567_8 * deg).abs() < 1e-12);
    assert!((f.alt_m - 52.345).abs() < 1e-4);
    assert_eq!(f.vel_n, [1.0, -2.0, 0.3]);
    assert_eq!((f.h_acc_m, f.v_acc_m, f.s_acc_mps), (1.5, 2.5, 0.4));
    assert_eq!(f.num_sats, 14);
    assert_eq!(f.fix(), Some(FixType::Fix3d));
    assert!(f.valid);
}

#[test]
fn fix_type_mapping() {
    let fix = |t, flags, flags3: u8| {
        let mut p = pvt(t, flags, 0, 0);
        p[78] = flags3;
        let f = NavPvt::parse(&p).unwrap().to_fix(0);
        (f.fix(), f.valid)
    };
    assert_eq!(fix(0, 0x00, 0), (Some(FixType::None), false));
    assert_eq!(
        fix(3, 0x00, 0),
        (Some(FixType::None), false),
        "no gnssFixOK"
    );
    assert_eq!(fix(1, 0x01, 0), (Some(FixType::None), false), "DR only");
    assert_eq!(fix(5, 0x01, 0), (Some(FixType::None), false), "time only");
    assert_eq!(fix(2, 0x01, 0), (Some(FixType::Fix2d), true));
    assert_eq!(fix(4, 0x01, 0), (Some(FixType::Fix3d), true), "GNSS + DR");
    assert_eq!(fix(3, 0x03, 0), (Some(FixType::Dgps), true));
    assert_eq!(fix(3, 0x41, 0), (Some(FixType::RtkFloat), true));
    assert_eq!(fix(3, 0x81, 0), (Some(FixType::RtkFixed), true));
    assert_eq!(fix(3, 0x01, 1), (Some(FixType::Fix3d), false), "invalidLlh");
    assert!(
        NavPvt::parse(&[0u8; 84]).is_none(),
        "old 84-byte layout refused"
    );
}

#[test]
fn baud_probe() {
    let mut p = BaudProbe::new();
    for &b in b"$GNGGA,,,*56\r\n$GNRMC,,V*4D\r\n" {
        p.push(b);
    }
    assert!(!p.found(), "first sentence has no line break before it");
    for &b in b"$GNVTG,,*2C\r\n" {
        p.push(b);
    }
    assert!(p.found());

    let mut p = BaudProbe::new();
    for b in frame(0x01, 0x07, &[0; NAV_PVT_LEN]) {
        p.push(b);
    }
    assert!(p.found());

    // Garbage, as at the wrong baud.
    let mut p = BaudProbe::new();
    let mut x = 0x1234_5678u32;
    for _ in 0..5000 {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        p.push(x as u8);
    }
    assert!(!p.found());
}
