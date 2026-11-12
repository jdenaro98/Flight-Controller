//! Host tests for the CRSF parser, channel packing and the RcInput tracker.

use fc_drivers::crsf::{
    crc8, encode, frame_type, normalize, pack_channels, unpack_channels, LinkStats, Packet, Parser,
    RcTracker, ADDR_FC, CHANNELS, CH_MAX, CH_MIN, MAX_FRAME,
};

fn frame(ty: u8, payload: &[u8]) -> Vec<u8> {
    let mut buf = [0u8; MAX_FRAME];
    let n = encode(ty, payload, &mut buf).unwrap();
    buf[..n].to_vec()
}

fn channels_frame(ch: &[u16; CHANNELS]) -> Vec<u8> {
    frame(frame_type::RC_CHANNELS_PACKED, &pack_channels(ch))
}

fn stats_frame(lq: u8) -> Vec<u8> {
    let s = LinkStats {
        uplink_rssi_1: 60,
        uplink_rssi_2: 62,
        uplink_lq: lq,
        uplink_snr: -3,
        active_antenna: 1,
        rf_mode: 4,
        uplink_tx_power: 2,
        downlink_rssi: 55,
        downlink_lq: 100,
        downlink_snr: 7,
    };
    frame(frame_type::LINK_STATISTICS, &s.to_payload())
}

fn parse_all(p: &mut Parser, bytes: &[u8]) -> Vec<Packet> {
    bytes.iter().filter_map(|&b| p.push(b)).collect()
}

fn ramp() -> [u16; CHANNELS] {
    core::array::from_fn(|i| CH_MIN + 100 * i as u16)
}

#[test]
fn crc8_dvb_s2_check_value() {
    assert_eq!(crc8(b"123456789"), 0xBC);
    assert_eq!(crc8(&[]), 0);
}

#[test]
fn channel_packing_by_hand() {
    // Channel 1 all ones fills byte 0 and the low 3 bits of byte 1.
    let mut ch = [0u16; CHANNELS];
    ch[0] = 0x7FF;
    let p = pack_channels(&ch);
    assert_eq!(&p[..3], &[0xFF, 0x07, 0x00]);
    // Channel 2 = 1 is bit 11: byte 1, bit 3.
    let mut ch = [0u16; CHANNELS];
    ch[1] = 1;
    assert_eq!(pack_channels(&ch)[1], 0x08);
    // Channel 16 = 0x7FF is the top 11 bits: bytes 20 (high 3 bits) and 21.
    let mut ch = [0u16; CHANNELS];
    ch[15] = 0x7FF;
    let p = pack_channels(&ch);
    assert_eq!(&p[19..], &[0x00, 0xE0, 0xFF]);
    assert!(p[..19].iter().all(|&b| b == 0));
}

#[test]
fn channel_packing_round_trips() {
    let ch: [u16; CHANNELS] = core::array::from_fn(|i| (i as u16 * 131 + 7) & 0x7FF);
    assert_eq!(unpack_channels(&pack_channels(&ch)), ch);
}

#[test]
fn rc_channels_frame_layout() {
    let f = channels_frame(&[992; CHANNELS]);
    assert_eq!(f.len(), 26);
    assert_eq!(&f[..3], &[ADDR_FC, 24, 0x16]);
    assert_eq!(f[25], crc8(&f[2..25]));
}

#[test]
fn parses_channels_and_link_stats() {
    let mut s = channels_frame(&ramp());
    s.extend(stats_frame(97));
    let mut p = Parser::new();
    let got = parse_all(&mut p, &s);
    assert_eq!(got.len(), 2);
    assert_eq!(got[0], Packet::Channels(ramp()));
    match got[1] {
        Packet::LinkStats(ls) => {
            assert_eq!(ls.uplink_lq, 97);
            assert_eq!(ls.uplink_snr, -3);
            assert_eq!(ls.uplink_rssi_1, 60);
        }
        ref other => panic!("{other:?}"),
    }
    assert_eq!(p.stats.frames, 2);
    assert_eq!(p.stats.skipped, 0);
}

#[test]
fn any_split_gives_the_same_packets() {
    let mut s = Vec::new();
    for i in 0..5 {
        let mut ch = ramp();
        ch[0] = 1000 + i;
        s.extend(channels_frame(&ch));
        s.extend(stats_frame(100));
    }
    let whole = parse_all(&mut Parser::new(), &s);
    assert_eq!(whole.len(), 10);
    // Feeding is byte by byte anyway; check a parser reused across chunks of
    // every size keeps its state.
    for chunk in 1..s.len() {
        let mut p = Parser::new();
        let mut got = Vec::new();
        for c in s.chunks(chunk) {
            got.extend(parse_all(&mut p, c));
        }
        assert_eq!(got, whole, "chunk {chunk}");
    }
}

#[test]
fn skips_noise_and_a_cut_frame_at_start() {
    let f = channels_frame(&ramp());
    let mut s = vec![0x00, 0x55, 0xFF];
    s.extend(&f[10..]); // tail of a frame cut off at boot
    s.extend(&f);
    let mut p = Parser::new();
    let got = parse_all(&mut p, &s);
    assert_eq!(got, vec![Packet::Channels(ramp())]);
    assert!(p.stats.skipped > 0);
}

#[test]
fn bad_crc_is_dropped_and_the_next_frame_still_parses() {
    let mut bad = channels_frame(&ramp());
    bad[10] ^= 0x01;
    let mut s = bad;
    s.extend(channels_frame(&[992; CHANNELS]));
    let mut p = Parser::new();
    let got = parse_all(&mut p, &s);
    assert_eq!(got, vec![Packet::Channels([992; CHANNELS])]);
    assert_eq!(p.stats.bad_crc, 1);
}

#[test]
fn false_start_inside_a_payload_does_not_hide_the_real_frame() {
    // A stray 0xC8 followed by a large length swallows the next frame as its
    // "payload"; the CRC fails and the parser must rescan what it holds.
    let mut s = vec![ADDR_FC, 40];
    s.extend(channels_frame(&ramp()));
    s.extend(vec![0u8; 20]); // enough bytes to complete the false candidate
    let mut p = Parser::new();
    let got = parse_all(&mut p, &s);
    assert_eq!(got, vec![Packet::Channels(ramp())]);
}

#[test]
fn bad_length_bytes_are_skipped() {
    let mut s = vec![ADDR_FC, 0, ADDR_FC, 1, ADDR_FC, 63, ADDR_FC, 200];
    s.extend(stats_frame(50));
    let mut p = Parser::new();
    let got = parse_all(&mut p, &s);
    assert_eq!(got.len(), 1);
    assert!(matches!(got[0], Packet::LinkStats(ls) if ls.uplink_lq == 50));
}

#[test]
fn other_types_pass_and_short_payloads_are_counted() {
    let mut s = frame(0x29, &[1, 2, 3]); // device info, ignored
    s.extend(frame(frame_type::RC_CHANNELS_PACKED, &[0u8; 10])); // wrong length
    s.extend(frame(frame_type::LINK_STATISTICS, &[0u8; 4])); // too short
    let mut p = Parser::new();
    let got = parse_all(&mut p, &s);
    assert_eq!(got, vec![Packet::Other(0x29)]);
    assert_eq!(p.stats.bad_payload, 2);
}

#[test]
fn largest_frame_parses() {
    let payload = [0xA5u8; MAX_FRAME - 4];
    let f = frame(0x7F, &payload);
    assert_eq!(f.len(), MAX_FRAME);
    let got = parse_all(&mut Parser::new(), &f);
    assert_eq!(got, vec![Packet::Other(0x7F)]);
    let mut out = [0u8; 128];
    assert!(encode(0x7F, &[0u8; MAX_FRAME - 3], &mut out).is_none());
}

#[test]
fn normalize_endpoints() {
    assert_eq!(normalize(CH_MIN), -1.0);
    assert_eq!(normalize(CH_MAX), 1.0);
    assert!(normalize(992).abs() < 2e-3);
    assert_eq!(normalize(0), -1.0); // clipped
    assert_eq!(normalize(2047), 1.0);
}

const MAP: [u8; 7] = [1, 2, 4, 3, 5, 6, 7]; // AETR: throttle on channel 3

#[test]
fn tracker_scales_throttle_only() {
    let mut t = RcTracker::new(&MAP, 100_000);
    let mut raw = [992u16; CHANNELS];
    raw[2] = CH_MIN; // throttle low
    raw[4] = CH_MAX; // arm switch high
    let rc = t.on_packet(&Packet::Channels(raw), 5_000).unwrap();
    assert_eq!(rc.t_us, 5_000);
    assert!(rc.valid);
    assert_eq!(rc.channels[2], 0.0);
    assert_eq!(rc.channels[4], 1.0);
    assert!(rc.channels[0].abs() < 2e-3);
    raw[2] = CH_MAX;
    let rc = t.on_packet(&Packet::Channels(raw), 6_000).unwrap();
    assert_eq!(rc.channels[2], 1.0);
    raw[2] = 992;
    let rc = t.on_packet(&Packet::Channels(raw), 7_000).unwrap();
    assert!((rc.channels[2] - 0.5).abs() < 1e-3);
}

#[test]
fn tracker_without_throttle_map_leaves_all_bipolar() {
    let mut t = RcTracker::new(&[1, 2, 3, 0, 5, 6, 7], 100_000);
    let rc = t
        .on_packet(&Packet::Channels([CH_MIN; CHANNELS]), 1)
        .unwrap();
    assert!(rc.channels.iter().all(|&c| c == -1.0));
}

#[test]
fn tracker_link_stats_set_rssi_and_failsafe() {
    let mut t = RcTracker::new(&MAP, 100_000);
    let ls = |lq| {
        Packet::LinkStats(LinkStats {
            uplink_lq: lq,
            ..Default::default()
        })
    };
    assert!(t.on_packet(&ls(87), 0).is_none());
    let rc = t.on_packet(&Packet::Channels([992; CHANNELS]), 10).unwrap();
    assert_eq!((rc.rssi, rc.failsafe), (87, false));
    t.on_packet(&ls(0), 20);
    let rc = t.on_packet(&Packet::Channels([992; CHANNELS]), 30).unwrap();
    assert_eq!((rc.rssi, rc.failsafe, rc.valid), (0, true, true));
}

#[test]
fn tracker_times_out_and_repeats_while_lost() {
    let mut t = RcTracker::new(&MAP, 100_000);
    // Nothing yet: invalid once 100 ms after boot.
    assert!(t.check_timeout(99_999).is_none());
    let rc = t.check_timeout(100_000).unwrap();
    assert!(!rc.valid);

    let mut raw = [992u16; CHANNELS];
    raw[0] = CH_MAX;
    t.on_packet(&Packet::Channels(raw), 200_000).unwrap();
    assert!(t.check_timeout(299_999).is_none());
    let lost = t.check_timeout(300_000).unwrap();
    assert!(!lost.valid);
    assert_eq!(lost.t_us, 300_000);
    assert_eq!(lost.channels[0], 1.0, "holds the last channels");
    // Not again until another timeout period passes.
    assert!(t.check_timeout(350_000).is_none());
    assert!(t.check_timeout(400_000).is_some());
    // A frame brings it back.
    assert!(t.on_packet(&Packet::Channels(raw), 410_000).unwrap().valid);
    assert!(t.check_timeout(450_000).is_none());
    assert!(t.last().valid);
}
