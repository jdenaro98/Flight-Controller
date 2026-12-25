//! Host tests for DShot: hand-worked frames, the ICD-004 throttle mapping,
//! special commands, the DMA burst layout, and the loopback edge decoder.

use fc_drivers::dshot::{
    bit_compare, command_frames, crc, decode_edges, fill_burst, frame, motor_map_ok, parse,
    stop_all_but, throttle, Command, Crc, DecodeError, Speed, Tolerance, BURST_LEN, FRAME_BITS,
    LEAD_BITS, PAD_BITS, THROTTLE_MAX, THROTTLE_MIN,
};

#[test]
fn hand_worked_frames() {
    // value 1046, no telemetry: packet 0x82C, crc 8^2^C = 6 → 0x82C6, the
    // usual worked example of the protocol.
    assert_eq!(frame(1046, false, Crc::Normal), 0x82C6);
    // value 0 (disarmed): everything 0. Inverted CRC: 0xF.
    assert_eq!(frame(0, false, Crc::Normal), 0x0000);
    assert_eq!(frame(0, false, Crc::Inverted), 0x000F);
    // value 1 + telemetry: packet 0x003, crc 3.
    assert_eq!(frame(1, true, Crc::Normal), 0x0033);
    // value 48: packet 0x060, crc 0^6^0 = 6.
    assert_eq!(frame(THROTTLE_MIN, false, Crc::Normal), 0x0606);
    // value 2047 + telemetry: packet 0xFFF, crc F^F^F = F; inverted 0.
    assert_eq!(frame(THROTTLE_MAX, true, Crc::Normal), 0xFFFF);
    assert_eq!(frame(THROTTLE_MAX, true, Crc::Inverted), 0xFFF0);
    // Values above 11 bits are masked, not carried into the telemetry bit.
    assert_eq!(
        frame(0x800 | 5, false, Crc::Normal),
        frame(5, false, Crc::Normal)
    );
}

#[test]
fn crc_variants_are_complements() {
    for packet in 0..0x1000u16 {
        assert_eq!(crc(packet, Crc::Normal) ^ crc(packet, Crc::Inverted), 0xF);
    }
}

#[test]
fn parse_round_trips_every_value() {
    for kind in [Crc::Normal, Crc::Inverted] {
        for value in 0..=THROTTLE_MAX {
            for tlm in [false, true] {
                let f = parse(frame(value, tlm, kind), kind);
                assert_eq!((f.value, f.telemetry, f.crc_ok), (value, tlm, true));
            }
        }
    }
}

#[test]
fn parse_catches_single_bit_errors() {
    let good = frame(1046, false, Crc::Normal);
    for bit in 0..16 {
        let bad = good ^ (1 << bit);
        assert!(!parse(bad, Crc::Normal).crc_ok, "bit {bit} flip not caught");
    }
    // The wrong CRC variant is rejected too.
    assert!(!parse(good, Crc::Inverted).crc_ok);
}

#[test]
fn throttle_follows_icd_004() {
    // Disarmed is 0 whatever the command.
    assert_eq!(throttle(0.7, 0.05, false), 0);
    assert_eq!(throttle(f32::NAN, 0.05, false), 0);
    // Armed, no idle: 0 → 48, 1 → 2047, half way → 1048 (48 + 999.5, rounded).
    assert_eq!(throttle(0.0, 0.0, true), THROTTLE_MIN);
    assert_eq!(throttle(1.0, 0.0, true), THROTTLE_MAX);
    assert_eq!(throttle(0.5, 0.0, true), 1048);
    // ICD-005 default idle 0.05: u = 0 gives 48 + 0.05 * 1999 = 147.95 → 148.
    assert_eq!(throttle(0.0, 0.05, true), 148);
    assert_eq!(throttle(1.0, 0.05, true), THROTTLE_MAX);
    // Out of range and NaN clamp instead of wrapping.
    assert_eq!(throttle(-3.0, 0.05, true), 148);
    assert_eq!(throttle(7.0, 0.05, true), THROTTLE_MAX);
    assert_eq!(throttle(f32::NAN, 0.05, true), 148);
    assert_eq!(throttle(0.5, f32::NAN, true), 1048);
    // Monotonic across the range.
    let mut last = 0;
    for i in 0..=1000 {
        let v = throttle(i as f32 / 1000.0, 0.05, true);
        assert!(v >= last && (THROTTLE_MIN..=THROTTLE_MAX).contains(&v));
        last = v;
    }
}

#[test]
fn commands() {
    assert_eq!(Command::MotorStop.frame(Crc::Normal), 0x0000);
    // Beep1 = 1 with telemetry: same as the hand-worked 0x0033.
    assert_eq!(Command::Beep1.frame(Crc::Normal), 0x0033);
    for c in [
        Command::SpinDirectionNormal,
        Command::SpinDirectionReversed,
        Command::SaveSettings,
    ] {
        assert_eq!(c.repeats(), 6);
        let f = parse(c.frame(Crc::Normal), Crc::Normal);
        assert!(f.telemetry && f.crc_ok);
        assert_eq!(f.value, c.value());
        assert!(f.value < THROTTLE_MIN);
    }
    assert_eq!(Command::Beep3.repeats(), 1);
    assert_eq!(
        (
            Command::SpinDirectionNormal.value(),
            Command::SpinDirectionReversed.value()
        ),
        (20, 21)
    );
}

#[test]
fn bit_compare_for_dshot600_on_tim1() {
    // TIM1 at 260 MHz, 600 kbit/s: 433 counts per bit (ARR 432).
    let (zero, one) = bit_compare(433);
    assert_eq!((zero, one), (162, 325)); // 0.623 µs, 1.250 µs
    assert_eq!(bit_compare(800), (300, 600));
}

#[test]
fn burst_layout_is_bit_major() {
    let frames = [0x8000u16, 0x0001, 0xFFFF, 0x0000];
    let mut buf = [0xAAAAu16; BURST_LEN * 4 + 3];
    let n = fill_burst(&frames, 10, 20, &mut buf);
    assert_eq!(n, BURST_LEN * 4);
    assert_eq!((LEAD_BITS, PAD_BITS, BURST_LEN), (1, 2, 19));
    // One idle row first, so a doubled first burst only stretches the gap.
    let d = LEAD_BITS * 4;
    assert_eq!(&buf[..d], &[0; 4]);
    // Bit 0 (the MSB) of each motor, then bit 1, ...
    assert_eq!(&buf[d..d + 4], &[20, 10, 20, 10]);
    assert_eq!(&buf[d + 4..d + 8], &[10, 10, 20, 10]);
    assert_eq!(&buf[d + 15 * 4..d + 16 * 4], &[10, 20, 20, 10]);
    // Padding rows are 0 so every line ends low; nothing past them is touched.
    assert!(buf[d + FRAME_BITS * 4..n].iter().all(|&v| v == 0));
    assert_eq!(&buf[n..], &[0xAAAA; 3]);
    // Each motor's column reads back as its frame.
    for (ch, &f) in frames.iter().enumerate() {
        let back = (0..16).fold(0u16, |acc, bit| {
            (acc << 1) | u16::from(buf[d + bit * 4 + ch] == 20)
        });
        assert_eq!(back, f);
    }
}

/// Capture timestamps for `frame` as TIM2 would record them: 260 MHz ticks,
/// `period` per bit, `zero`/`one` high counts, starting at `t0`.
fn edges_for(frame: u16, t0: u32, period: u32, zero: u32, one: u32) -> Vec<u32> {
    let mut e = Vec::new();
    let mut t = t0;
    for bit in 0..16 {
        let high = if frame & (0x8000 >> bit) != 0 {
            one
        } else {
            zero
        };
        e.push(t);
        e.push(t.wrapping_add(high));
        t = t.wrapping_add(period);
    }
    e
}

const TICK: u32 = 260_000_000;

#[test]
fn decoder_reads_back_the_encoder() {
    let (zero, one) = bit_compare(433);
    for value in [0u16, 1, 48, 148, 1046, 1999, 2047] {
        for tlm in [false, true] {
            let f = frame(value, tlm, Crc::Normal);
            // Start near the counter's wrap to exercise wrapping differences.
            let e = edges_for(f, u32::MAX - 3000, 433, u32::from(zero), u32::from(one));
            let d =
                decode_edges(&e, TICK, Speed::DShot600, Crc::Normal, Tolerance::default()).unwrap();
            assert_eq!(d.frame, f);
            assert_eq!((d.fields.value, d.fields.telemetry), (value, tlm));
            assert!(d.ok(), "{value}/{tlm}: {d:?}");
            assert_eq!((d.period_min_ns, d.period_max_ns), (1665, 1665));
        }
    }
}

#[test]
fn decoder_reports_timing_per_bit_type() {
    let (zero, one) = bit_compare(433);
    let f = frame(1046, false, Crc::Normal);
    let d = decode_edges(
        &edges_for(f, 1000, 433, u32::from(zero), u32::from(one)),
        TICK,
        Speed::DShot600,
        Crc::Normal,
        Tolerance::default(),
    )
    .unwrap();
    assert_eq!((d.t0h_min_ns, d.t0h_max_ns), (623, 623));
    assert_eq!((d.t1h_min_ns, d.t1h_max_ns), (1250, 1250));

    // All-zero frame: no 1 bits, reported as 0.
    let d = decode_edges(
        &edges_for(0, 0, 433, u32::from(zero), u32::from(one)),
        TICK,
        Speed::DShot600,
        Crc::Normal,
        Tolerance::default(),
    )
    .unwrap();
    assert_eq!((d.frame, d.t1h_min_ns, d.t1h_max_ns), (0, 0, 0));
    assert!(d.ok());
}

#[test]
fn decoder_flags_bad_timing_and_bad_crc() {
    let (zero, one) = bit_compare(433);
    let f = frame(1046, false, Crc::Normal);
    // A 5 % slow bit clock decodes but fails the 3 % period tolerance.
    let slow = edges_for(f, 0, 455, u32::from(zero), u32::from(one));
    let d = decode_edges(
        &slow,
        TICK,
        Speed::DShot600,
        Crc::Normal,
        Tolerance::default(),
    )
    .unwrap();
    assert_eq!(d.frame, f);
    assert!(d.fields.crc_ok && !d.timing_ok);
    // Short 1 bits (60 % instead of 75 %) still read as 1 but fail the high
    // time tolerance.
    let soft = edges_for(f, 0, 433, u32::from(zero), 260);
    let d = decode_edges(
        &soft,
        TICK,
        Speed::DShot600,
        Crc::Normal,
        Tolerance::default(),
    )
    .unwrap();
    assert_eq!(d.frame, f);
    assert!(!d.timing_ok);
    // Corrupted bit: timing fine, CRC not.
    let e = edges_for(f ^ 0x0100, 0, 433, u32::from(zero), u32::from(one));
    let d = decode_edges(&e, TICK, Speed::DShot600, Crc::Normal, Tolerance::default()).unwrap();
    assert!(d.timing_ok && !d.fields.crc_ok && !d.ok());
}

#[test]
fn decoder_rejects_captures_that_are_not_one_frame() {
    let (zero, one) = bit_compare(433);
    let f = frame(1046, false, Crc::Normal);
    let mut e = edges_for(f, 0, 433, u32::from(zero), u32::from(one));
    let tol = Tolerance::default();
    assert_eq!(
        decode_edges(&e[..31], TICK, Speed::DShot600, Crc::Normal, tol),
        Err(DecodeError::TooFewEdges(31))
    );
    // Two edges at the same tick.
    let mut same = e.clone();
    same[5] = same[4];
    assert_eq!(
        decode_edges(&same, TICK, Speed::DShot600, Crc::Normal, tol),
        Err(DecodeError::NotMonotonic(5))
    );
    // A long pause after bit 7: the capture spans two frames.
    for t in e.iter_mut().skip(16) {
        *t += 10_000;
    }
    assert_eq!(
        decode_edges(&e, TICK, Speed::DShot600, Crc::Normal, tol),
        Err(DecodeError::Gap(7))
    );
}

fn cmd(motor: [f32; 4], num_motors: u8, armed: bool) -> fc_msgs::ActuatorCommand {
    let mut m = [0.0; 8];
    m[..4].copy_from_slice(&motor);
    fc_msgs::ActuatorCommand {
        t_us: 1,
        motor: m,
        num_motors,
        armed,
    }
}

#[test]
fn command_frames_apply_arming_map_and_count() {
    let id = [0u8, 1, 2, 3];
    let v = |u: f32| frame(throttle(u, 0.05, true), false, Crc::Normal);
    // Disarmed: every output is motor stop, whatever the motors say.
    assert_eq!(command_frames(&cmd([1.0; 4], 4, false), &id, 0.05), [0; 4]);
    // Armed, identity map.
    let c = cmd([0.0, 0.25, 0.5, 1.0], 4, true);
    assert_eq!(
        command_frames(&c, &id, 0.05),
        [v(0.0), v(0.25), v(0.5), v(1.0)]
    );
    // Motor 0 wired to output 2 and so on.
    let map = [2u8, 0, 3, 1];
    assert_eq!(
        command_frames(&c, &map, 0.05),
        [v(0.25), v(1.0), v(0.0), v(0.5)]
    );
    // Outputs past num_motors stay stopped.
    assert_eq!(
        command_frames(&cmd([0.5; 4], 2, true), &id, 0.05),
        [v(0.5), v(0.5), 0, 0]
    );
    // The default command (what the topic holds before the loop runs) is all stop.
    assert_eq!(
        command_frames(&fc_msgs::ActuatorCommand::default(), &id, 0.05),
        [0; 4]
    );
}

#[test]
fn stop_all_but_keeps_only_the_motor_under_test() {
    let v = |u: f32| frame(throttle(u, 0.05, true), false, Crc::Normal);
    // Motor test on motor 3 (index 2): the command spins it, the rest at 0,
    // which the driver turns into armed idle until stop_all_but stops them.
    let c = cmd([0.0, 0.0, 0.1, 0.0], 4, true);
    // Identity map: output 2 keeps its frame.
    let id = [0u8, 1, 2, 3];
    let mut f = command_frames(&c, &id, 0.05);
    stop_all_but(&mut f, &id, 2);
    assert_eq!(f, [0, 0, v(0.1), 0]);
    // Motor 0 -> output 2, 1 -> 0, 2 -> 3, 3 -> 1: motor 2 is on output 3.
    let map = [2u8, 0, 3, 1];
    let mut f = command_frames(&c, &map, 0.05);
    assert_eq!(f, [v(0.0), v(0.0), v(0.0), v(0.1)]);
    stop_all_but(&mut f, &map, 2);
    assert_eq!(f, [0, 0, 0, v(0.1)]);
    // A motor outside the map stops everything.
    let mut f = command_frames(&c, &id, 0.05);
    stop_all_but(&mut f, &id, 7);
    assert_eq!(f, [0; 4]);
}

#[test]
fn motor_map_check() {
    assert!(motor_map_ok(&[0u8, 1, 2, 3]));
    assert!(motor_map_ok(&[3u8, 2, 1, 0]));
    assert!(!motor_map_ok(&[0u8, 1, 1, 3]));
    assert!(!motor_map_ok(&[0u8, 1, 2, 4]));
}
