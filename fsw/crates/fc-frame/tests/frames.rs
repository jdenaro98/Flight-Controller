//! Host tests for the link frame: round trips, size bounds, corruption,
//! resynchronisation and version checks.

use fc_frame::{decode, encode, frame_len, Deframer, Error, Frame, MAX_WIRE_LEN, UPLINK_WIRE_LEN};
use fc_msgs::{
    ActuatorCommand, AllocationStatus, AttCtrlStatus, BaroSample, BatteryStatus, BenchStatus,
    FlightMode, GpsFix, HilControl, HilStatus, HomePosition, ImuSample, LinkHeartbeat, LinkStatus, LoopStatus, MagSample, Message,
    ModeLogicStatus, MotorTest, MotorTestStop, ParamAck, ParamInfo, ParamStatus, ParamValue,
    ParamWrite, PosCtrlStatus, PropsOffAck, RateCtrlStatus, RcInput,
    VehicleState,
};

fn imu(t_us: u64) -> ImuSample {
    ImuSample {
        t_us,
        gyro_b: [0.01, -0.02, 0.0],
        accel_b: [0.0, 0.0, -9.81],
        gyro_raw_b: [0.01, -0.02, 0.0],
        temp_c: 30.0,
        clip_count: 0,
        valid: true,
        instance: 0,
    }
}

fn worst_imu() -> ImuSample {
    ImuSample {
        t_us: u64::MAX,
        clip_count: u16::MAX,
        ..imu(0)
    }
}

/// Encode then split off the delimiter.
fn wire<M: Message>(msg: &M) -> Vec<u8> {
    let mut out = vec![0u8; frame_len::<M>()];
    let n = encode(msg, &mut out).unwrap();
    out.truncate(n);
    out
}

/// Feed `bytes` through a deframer, collecting frames as (id, payload) or errors.
fn deframe(bytes: &[u8]) -> Vec<Result<(u8, Vec<u8>), Error>> {
    let mut d: Deframer = Deframer::new();
    let mut out = Vec::new();
    for &b in bytes {
        if let Some(r) = d.push(b) {
            out.push(r.map(|f| (f.id, f.payload.to_vec())));
        }
    }
    out
}

fn parse_one<M: Message>(bytes: &[u8]) -> M {
    let mut d: Deframer = Deframer::new();
    let mut got = None;
    for &b in bytes {
        if let Some(r) = d.push(b) {
            assert!(got.is_none(), "more than one frame");
            got = Some(r.unwrap().parse::<M>().unwrap());
        }
    }
    got.expect("no frame")
}

#[test]
fn every_message_roundtrips_within_its_bound() {
    fn check<M: Message + PartialEq + core::fmt::Debug>(msg: M) {
        let w = wire(&msg);
        assert!(w.len() <= frame_len::<M>(), "{} over its bound", M::NAME);
        assert!(w.len() <= MAX_WIRE_LEN, "{} over MAX_WIRE_LEN", M::NAME);
        assert_eq!(*w.last().unwrap(), 0, "ends with the delimiter");
        assert!(
            !w[..w.len() - 1].contains(&0),
            "{}: zero byte inside the frame",
            M::NAME
        );
        assert_eq!(parse_one::<M>(&w), msg);
    }
    check(imu(1_234_567));
    check(worst_imu());
    check(GpsFix {
        t_us: u64::MAX,
        lat_rad: 0.7,
        lon_rad: -1.3,
        num_sats: 255,
        ..Default::default()
    });
    check(RcInput {
        channels: [-1.0; 16],
        ..Default::default()
    });
    check(BaroSample::default());
    check(LinkStatus {
        t_us: 1,
        frames_sent: u32::MAX,
        imu_missed: u32::MAX,
        tx_errors: u32::MAX,
        actuator_missed: u32::MAX,
        bytes_sent: u32::MAX,
    });
    check(ActuatorCommand {
        t_us: u64::MAX,
        motor: [1.0; 8],
        num_motors: 8,
        armed: true,
    });
    check(LoopStatus {
        t_us: u64::MAX,
        steps: u32::MAX,
        missed: u32::MAX,
        overruns: u32::MAX,
        imu_timeouts: u32::MAX,
        dt_rejects: u32::MAX,
        ..Default::default()
    });
    check(HilStatus {
        t_us: u64::MAX,
        running: true,
        sim_t_us: u64::MAX,
        imu_frames: u32::MAX,
        other_frames: u32::MAX,
        bad_frames: u32::MAX,
        dropped: u32::MAX,
        timeouts: u32::MAX,
        in_to_cmd_mean_us: 12.5,
        in_to_cmd_max_us: f32::MAX,
    });
    check(BenchStatus {
        t_us: u64::MAX,
        state: 255,
        events: u32::MAX,
        last_event: 255,
        test_left_ms: u16::MAX,
        ..Default::default()
    });
}

/// The uplink messages round-trip through a deframer sized for them only,
/// the way the board receives them.
#[test]
fn uplink_frames_fit_the_board_deframer() {
    fn check<M: Message + PartialEq + core::fmt::Debug>(msg: M) {
        let w = wire(&msg);
        assert!(
            w.len() <= UPLINK_WIRE_LEN,
            "{} over UPLINK_WIRE_LEN",
            M::NAME
        );
        let mut d: Deframer<{ UPLINK_WIRE_LEN - 1 }> = Deframer::new();
        let mut got = None;
        for &b in &w {
            if let Some(r) = d.push(b) {
                got = Some(r.unwrap().parse::<M>().unwrap());
            }
        }
        assert_eq!(got, Some(msg));
    }
    check(MotorTest {
        motor: 255,
        value: f32::MAX,
        duration_ms: u16::MAX,
    });
    check(MotorTestStop {});
    check(PropsOffAck::new());
    check(LinkHeartbeat { pc_ms: u32::MAX });
    // M6 HIL: the sim's messages and the session control.
    check(HilControl::start());
    check(HilControl::stop());
    check(worst_imu());
    check(MagSample {
        t_us: u64::MAX,
        instance: u8::MAX,
        ..Default::default()
    });
    check(BaroSample {
        t_us: u64::MAX,
        ..Default::default()
    });
    check(GpsFix {
        t_us: u64::MAX,
        num_sats: u8::MAX,
        ..Default::default()
    });
    check(RcInput {
        t_us: u64::MAX,
        channels: [-1.0; 16],
        ..Default::default()
    });
    check(BatteryStatus {
        t_us: u64::MAX,
        ..Default::default()
    });
}

/// HIL (M6): the sim's stream, PC → board, at worst-case frame sizes and
/// the sim's sensor rates (ICD-000), with the ICD-007 65 % rule. `RcInput`
/// goes up when it changes, at most every 2 ms (mode logic's period) and at
/// least every 20 ms (ICD-007 "HIL"); every step would be 74 %.
#[test]
fn hil_uplink_fits_the_link() {
    let per_s = 1000 * frame_len::<ImuSample>()
        + 100 * frame_len::<MagSample>()
        + 50 * frame_len::<BaroSample>()
        + 10 * frame_len::<GpsFix>()
        + 500 * frame_len::<RcInput>()
        + 10 * frame_len::<BatteryStatus>();
    let pct = per_s * 100 / (2_000_000 / 10);
    println!("worst-case HIL uplink: {per_s} B/s = {pct}% of 2 Mbaud");
    assert!(pct <= 65, "the HIL uplink uses {pct}% of 2 Mbaud");
}

/// HIL (M6): the board → PC stream of a `hil` build: no `ImuSample` echo
/// (the sim made it), `ActuatorCommand` every step (the lockstep reply), the
/// sensor echoes the link already sends, the FW-3 WP8 telemetry, and
/// `HilStatus` at 1 Hz.
#[test]
fn hil_downlink_fits_the_link() {
    let per_s = 1000 * frame_len::<ActuatorCommand>()
        + 10 * frame_len::<GpsFix>()
        + 100 * frame_len::<MagSample>()
        + 50 * frame_len::<BaroSample>()
        + 50 * frame_len::<RcInput>()
        + 10 * frame_len::<BenchStatus>()
        + frame_len::<LoopStatus>()
        + frame_len::<LinkStatus>()
        + frame_len::<HilStatus>()
        + 100 * frame_len::<VehicleState>()
        + 100 * (frame_len::<FlightMode>() + frame_len::<ModeLogicStatus>())
        + 50 * (frame_len::<RateCtrlStatus>()
            + frame_len::<AttCtrlStatus>()
            + frame_len::<PosCtrlStatus>()
            + frame_len::<AllocationStatus>())
        + frame_len::<HomePosition>();
    let pct = per_s * 100 / (2_000_000 / 10);
    println!("worst-case HIL downlink: {per_s} B/s = {pct}% of 2 Mbaud");
    assert!(pct <= 65, "the HIL downlink uses {pct}% of 2 Mbaud");
}

/// Everything the board streams at its worst-case frame size must fit the
/// link with room to spare (FW-2 WP5): 2 Mbaud, 8N1 = 200 kB/s. Rates are
/// the nominal ones from ICD-007 "What the firmware sends"; the IMU at
/// 1 kHz (the ICM runs ~2 % slower, so this is high). FW-3 WP8 added the
/// flight core's telemetry (rates from `fc_core::telemetry`, mode on change
/// counted at its 100 Hz cap) and halved the actuator stream to make room.
#[test]
fn full_stream_fits_the_link() {
    let per_s = 1000 * frame_len::<ImuSample>()
        + 500 * frame_len::<ActuatorCommand>()
        + 10 * frame_len::<GpsFix>()
        + 100 * frame_len::<MagSample>()
        + 50 * frame_len::<BaroSample>()
        + 50 * frame_len::<RcInput>()
        + 10 * frame_len::<BenchStatus>()
        + frame_len::<LoopStatus>()
        + frame_len::<LinkStatus>()
        + 100 * frame_len::<VehicleState>()
        + 100 * (frame_len::<FlightMode>() + frame_len::<ModeLogicStatus>())
        + 50 * (frame_len::<RateCtrlStatus>()
            + frame_len::<AttCtrlStatus>()
            + frame_len::<PosCtrlStatus>()
            + frame_len::<AllocationStatus>())
        + frame_len::<HomePosition>();
    let capacity = 2_000_000 / 10;
    let pct = per_s * 100 / capacity;
    println!("worst-case stream: {per_s} B/s = {pct}% of 2 Mbaud");
    assert!(pct <= 65, "the stream uses {pct}% of 2 Mbaud");
}

/// Every downlink message fits a `MAX_WIRE_LEN` buffer (the board's link
/// buffer and `fc-link`'s deframer).
#[test]
fn every_downlink_message_fits_max_wire_len() {
    for n in [
        frame_len::<VehicleState>(),
        frame_len::<HomePosition>(),
        frame_len::<FlightMode>(),
        frame_len::<ModeLogicStatus>(),
        frame_len::<RateCtrlStatus>(),
        frame_len::<AttCtrlStatus>(),
        frame_len::<PosCtrlStatus>(),
        frame_len::<AllocationStatus>(),
        frame_len::<RcInput>(),
        frame_len::<ParamStatus>(),
        frame_len::<ParamInfo>(),
        frame_len::<ParamValue>(),
        frame_len::<ParamAck>(),
    ] {
        assert!(n <= MAX_WIRE_LEN, "{n} > {MAX_WIRE_LEN}");
    }
    assert_eq!(MAX_WIRE_LEN, frame_len::<VehicleState>());
}

/// Parameter frames (M7) as the board and the PC send them, and the uplink
/// ones within the board's receive buffer.
#[test]
fn parameter_frames_roundtrip() {
    let info = ParamInfo {
        index: u16::MAX,
        name: [b'x'; 24],
        unit: [b'y'; 12],
        kind: 3,
        len: 24,
        flags: 1,
        min: -1.0,
        max: 1.0,
    };
    assert_eq!(parse_one::<ParamInfo>(&wire(&info)), info);
    let value = ParamValue {
        index: 300,
        element: 23,
        value: -2.135_087_718_461_342_4,
        default: 0.1,
    };
    assert_eq!(parse_one::<ParamValue>(&wire(&value)), value);
    let write = ParamWrite {
        table: u32::MAX,
        index: u16::MAX,
        element: u8::MAX,
        value: f64::MIN,
    };
    let w = wire(&write);
    assert!(w.len() <= UPLINK_WIRE_LEN);
    assert_eq!(parse_one::<ParamWrite>(&w), write);
}

/// Pins the byte layout, so the ICD example and any non-Rust decoder (the
/// MATLAB side, a logic analyser script) can be checked against it.
#[test]
fn golden_frame() {
    let msg = LinkStatus {
        t_us: 1_000_000,
        frames_sent: 1000,
        imu_missed: 0,
        tx_errors: 0,
        actuator_missed: 0,
        bytes_sent: 50_000,
    };
    let w = wire(&msg);
    // id F0, icd 00, varint t_us C0 84 3D, varint 1000 E8 07, 00, 00, 00,
    // varint 50000 D0 86 03, CRC LE.
    let mut raw = w[..w.len() - 1].to_vec();
    let n = cobs::decode_in_place(&mut raw).unwrap();
    assert_eq!(
        &raw[..n - 2],
        &[0xF0, 0x00, 0xC0, 0x84, 0x3D, 0xE8, 0x07, 0x00, 0x00, 0x00, 0xD0, 0x86, 0x03]
    );
    // CRC-16/IBM-3740 check value from the catalogue, so a decoder written
    // elsewhere can confirm it uses the same variant.
    let crc = crc::Crc::<u16>::new(&crc::CRC_16_IBM_3740);
    assert_eq!(crc.checksum(b"123456789"), 0x29B1);
    assert_eq!(
        u16::from_le_bytes([raw[n - 2], raw[n - 1]]),
        crc.checksum(&raw[..n - 2])
    );
}

#[test]
fn every_single_bit_flip_is_caught() {
    let w = wire(&imu(42));
    let body = w.len() - 1;
    for i in 0..body {
        for bit in 0..8 {
            let mut bad = w.clone();
            bad[i] ^= 1 << bit;
            for r in deframe(&bad) {
                assert!(r.is_err(), "flip at byte {i} bit {bit} went undetected");
            }
        }
    }
}

#[test]
fn resyncs_after_garbage_and_lost_bytes() {
    let a = wire(&imu(1));
    let b = wire(&imu(2));
    let c = wire(&imu(3));
    let mut stream = vec![0x55, 0x13, 0xFF, 0x00]; // noise, then a delimiter
    stream.extend_from_slice(&a[3..]); // joined mid-frame
    stream.extend_from_slice(&b);
    stream.extend_from_slice(&c[..c.len() - 1]);
    stream.remove(stream.len() - 5); // one byte lost inside c
    stream.push(0);
    stream.extend_from_slice(&a);

    let out = deframe(&stream);
    let good: Vec<_> = out.iter().filter_map(|r| r.as_ref().ok()).collect();
    assert_eq!(good.len(), 2, "b and the final a survive: {out:?}");
    assert!(
        out.len() >= 4,
        "noise, partial a and damaged c are reported"
    );
}

#[test]
fn any_chunking_gives_the_same_frames() {
    let mut stream = Vec::new();
    for t in 0..50 {
        stream.extend_from_slice(&wire(&imu(t)));
    }
    let mut d: Deframer = Deframer::new();
    let mut ts = Vec::new();
    // Uneven chunks, the way a serial read returns them.
    for chunk in stream.chunks(7) {
        for &b in chunk {
            if let Some(r) = d.push(b) {
                ts.push(r.unwrap().parse::<ImuSample>().unwrap().t_us);
            }
        }
    }
    assert_eq!(ts, (0..50).collect::<Vec<_>>());
}

#[test]
fn back_to_back_delimiters_are_ignored() {
    let w = wire(&imu(5));
    let mut s = vec![0, 0, 0];
    s.extend_from_slice(&w);
    s.extend_from_slice(&[0, 0]);
    assert_eq!(deframe(&s).len(), 1);
}

#[test]
fn overflow_is_reported_then_recovers() {
    let mut s = vec![0x01; MAX_WIRE_LEN * 2];
    s.push(0);
    s.extend_from_slice(&wire(&imu(9)));
    let out = deframe(&s);
    assert_eq!(out[0], Err(Error::Overflow));
    assert!(out[1].is_ok());
}

#[test]
fn wrong_id_and_icd_version_are_rejected() {
    let mut w = wire(&imu(1));
    w.pop();
    let f = decode(&mut w).unwrap();
    assert_eq!(
        f.parse::<GpsFix>(),
        Err(Error::WrongId {
            got: ImuSample::ID,
            want: GpsFix::ID
        })
    );

    let future = Frame {
        icd_major: ImuSample::ICD_MAJOR + 1,
        ..f
    };
    assert_eq!(
        future.parse::<ImuSample>(),
        Err(Error::IcdMismatch {
            got: ImuSample::ICD_MAJOR + 1,
            want: ImuSample::ICD_MAJOR
        })
    );
}

#[test]
fn trailing_payload_bytes_are_rejected() {
    let mut w = wire(&imu(1));
    w.pop();
    let f = decode(&mut w).unwrap();
    let mut longer = f.payload.to_vec();
    longer.push(0x01);
    let f2 = Frame {
        payload: &longer,
        ..f
    };
    assert_eq!(f2.parse::<ImuSample>(), Err(Error::Payload));
}

#[test]
fn short_and_small_buffers() {
    let mut tiny = [0u8; 4];
    assert_eq!(encode(&imu(1), &mut tiny), Err(Error::BufferTooSmall));
    let mut two = [0x03, 0x01];
    assert!(matches!(decode(&mut two), Err(Error::Short | Error::Cobs)));
}
