//! Host tests: every message survives a postcard round trip, fits in its
//! `POSTCARD_MAX_SIZE`, and has a unique ID in the right range.

use fc_msgs::{
    id, ActuatorCommand, ActuatorFeedback, BaroSample, BatteryStatus, BenchEvent, BenchState,
    BenchStatus, FixType, GpsFix, HilControl, HilStatus, ImuSample, LinkHeartbeat, LinkStatus, LoopStatus, MagSample,
    HomePosition, MaxSize, Message, MotorTest, MotorTestStop, ParamAck, ParamCommand, ParamInfo,
    ParamRequest, ParamStatus, ParamValue, ParamWrite, PropsOffAck, RcInput, VehicleState,
};

/// Encode, check the size bound, decode, compare.
fn roundtrip<M: Message + PartialEq + core::fmt::Debug>(msg: &M) -> usize {
    let mut buf = [0u8; 256];
    assert!(
        M::POSTCARD_MAX_SIZE <= buf.len(),
        "{} bigger than test buffer",
        M::NAME
    );
    let used = postcard::to_slice(msg, &mut buf).unwrap().len();
    assert!(
        used <= M::POSTCARD_MAX_SIZE,
        "{}: encoded {} bytes, MaxSize says {}",
        M::NAME,
        used,
        M::POSTCARD_MAX_SIZE
    );
    let back: M = postcard::from_bytes(&buf[..used]).unwrap();
    assert_eq!(&back, msg, "{} changed in the round trip", M::NAME);
    used
}

fn imu() -> ImuSample {
    ImuSample {
        t_us: 123_456_789_012,
        gyro_b: [0.01, -0.02, 3.5],
        accel_b: [0.1, -0.2, -9.81],
        gyro_raw_b: [0.011, -0.021, 3.49],
        temp_c: 31.25,
        clip_count: 2,
        valid: true,
        instance: 1,
    }
}

fn gps() -> GpsFix {
    GpsFix {
        t_us: u64::MAX,
        lat_rad: 0.738_123_456_789_012_3,
        lon_rad: -1.291_987_654_321_098_7,
        alt_m: 123.4,
        vel_n: [1.5, -0.25, 0.1],
        h_acc_m: 1.2,
        v_acc_m: 2.3,
        s_acc_mps: 0.2,
        num_sats: 17,
        fix_type: FixType::Fix3d.into(),
        valid: true,
    }
}

#[test]
fn imu_sample_roundtrip() {
    roundtrip(&imu());
    roundtrip(&ImuSample::default());
}

#[test]
fn mag_sample_roundtrip() {
    roundtrip(&MagSample {
        t_us: 42,
        field_b: [0.21, -0.05, 0.43],
        valid: true,
        instance: 0,
    });
}

#[test]
fn baro_sample_roundtrip() {
    roundtrip(&BaroSample {
        t_us: 1_000_000,
        pressure_pa: 101_325.0,
        temp_c: 22.5,
        valid: true,
    });
}

#[test]
fn gps_fix_roundtrip_keeps_f64_precision() {
    let fix = gps();
    roundtrip(&fix);
    // Bit-exact: f64 lat/lon must not pass through f32 anywhere.
    let bytes = postcard::to_allocvec(&fix).unwrap();
    let back: GpsFix = postcard::from_bytes(&bytes).unwrap();
    assert_eq!(back.lat_rad.to_bits(), fix.lat_rad.to_bits());
    assert_eq!(back.lon_rad.to_bits(), fix.lon_rad.to_bits());
}

#[test]
fn rc_input_roundtrip() {
    let mut channels = [0.0f32; 16];
    for (i, c) in channels.iter_mut().enumerate() {
        *c = -1.0 + i as f32 / 7.5;
    }
    roundtrip(&RcInput {
        t_us: 7,
        channels,
        rssi: 87,
        failsafe: false,
        valid: true,
    });
}

#[test]
fn battery_status_nan_current_survives() {
    let msg = BatteryStatus {
        t_us: 5,
        voltage_v: 16.8,
        current_a: f32::NAN,
        valid: true,
    };
    let bytes = postcard::to_allocvec(&msg).unwrap();
    assert!(bytes.len() <= BatteryStatus::POSTCARD_MAX_SIZE);
    let back: BatteryStatus = postcard::from_bytes(&bytes).unwrap();
    assert!(back.current_a.is_nan());
    assert_eq!(back.voltage_v, msg.voltage_v);
}

#[test]
fn link_status_roundtrip() {
    roundtrip(&LinkStatus {
        t_us: 3_000_000,
        frames_sent: u32::MAX,
        imu_missed: 12,
        tx_errors: 0,
        actuator_missed: 3,
        bytes_sent: u32::MAX,
    });
}

#[test]
fn actuator_command_roundtrip() {
    roundtrip(&ActuatorCommand {
        t_us: 4_000_123,
        motor: [0.0, 0.25, 0.5, 1.0, 0.0, 0.0, 0.0, 0.0],
        num_motors: 4,
        armed: true,
    });
    let off = ActuatorCommand::disarmed(7, 4);
    assert!(!off.armed);
    assert_eq!(off.motor, [0.0; 8]);
    assert_eq!((off.t_us, off.num_motors), (7, 4));
}

#[test]
fn actuator_feedback_roundtrip() {
    roundtrip(&ActuatorFeedback {
        t_us: 4_000_456,
        rpm: [12_345.5, 0.0, 30_000.0, 8_000.25, 0.0, 0.0, 0.0, 0.0],
        valid: [true, false, true, true, false, false, false, false],
    });
    let none = ActuatorFeedback::default();
    assert_eq!(none.valid, [false; 8]);
    roundtrip(&none);
}

#[test]
fn loop_status_roundtrip() {
    roundtrip(&LoopStatus {
        t_us: 5_000_000,
        steps: 4_890,
        missed: 0,
        overruns: 1,
        imu_timeouts: 2,
        dt_rejects: 1,
        rate_hz: 978.3,
        step_mean_us: 3.5,
        step_max_us: 9.0,
        latency_max_us: 21.0,
        run_step_max_us: 12.5,
        stage_max_us: [1.0, 0.5, 0.25, 0.5, 1.5, 2.0],
    });
}

#[test]
fn uplink_roundtrip() {
    roundtrip(&MotorTest {
        motor: 3,
        value: 0.12,
        duration_ms: 2_500,
    });
    assert_eq!(roundtrip(&MotorTestStop {}), 0, "no payload");
    roundtrip(&PropsOffAck::new());
    roundtrip(&LinkHeartbeat { pc_ms: u32::MAX });
    roundtrip(&HilControl::start());
    roundtrip(&HilControl::stop());
}

#[test]
fn hil_status_roundtrip() {
    roundtrip(&HilStatus {
        t_us: u64::MAX,
        running: true,
        sim_t_us: 72_000_000,
        imu_frames: u32::MAX,
        other_frames: 9,
        bad_frames: 1,
        dropped: 2,
        timeouts: 3,
        in_to_cmd_mean_us: 40.5,
        in_to_cmd_max_us: 95.0,
    });
}

#[test]
fn hil_control_needs_the_magic_and_a_known_command() {
    assert!(HilControl::start().is_valid());
    assert!(HilControl::stop().is_valid());
    assert!(!HilControl::default().is_valid());
    assert!(!HilControl {
        command: HilControl::START,
        magic: 1
    }
    .is_valid());
    assert!(!HilControl {
        command: 3,
        magic: HilControl::MAGIC
    }
    .is_valid());
}

#[test]
fn props_off_ack_needs_the_magic() {
    assert!(PropsOffAck::new().is_valid());
    assert!(!PropsOffAck::default().is_valid());
    assert!(!PropsOffAck { magic: 1 }.is_valid());
}

#[test]
fn bench_status_roundtrip_and_codes() {
    let s = BenchStatus {
        t_us: 9_000_000,
        state: BenchState::MotorTest.into(),
        props_off_ack: true,
        rc_ok: true,
        arm_switch: true,
        throttle: 0.02,
        passthrough: 0.0,
        test_motor: 2,
        test_value: 0.1,
        test_left_ms: 1_200,
        last_event: BenchEvent::TestStarted.into(),
        events: 7,
    };
    roundtrip(&s);
    assert_eq!(s.state(), Some(BenchState::MotorTest));
    assert_eq!(s.event(), Some(BenchEvent::TestStarted));
    for &e in BenchEvent::ALL {
        assert_eq!(BenchEvent::try_from(u8::from(e)), Ok(e));
    }
    for st in [
        BenchState::Disarmed,
        BenchState::Passthrough,
        BenchState::MotorTest,
        BenchState::FlightCore,
    ] {
        assert_eq!(BenchState::try_from(u8::from(st)), Ok(st));
    }
    assert_eq!(BenchEvent::try_from(255), Err(255));
    assert_eq!(BenchState::try_from(4), Err(4));
    // Default is disarmed with no event.
    assert_eq!(BenchStatus::default().state(), Some(BenchState::Disarmed));
    assert_eq!(BenchStatus::default().event(), Some(BenchEvent::None));
}

#[test]
fn truncated_frame_is_an_error_not_a_panic() {
    let bytes = postcard::to_allocvec(&imu()).unwrap();
    for len in 0..bytes.len() {
        assert!(postcard::from_bytes::<ImuSample>(&bytes[..len]).is_err());
    }
}

#[test]
fn default_messages_are_invalid() {
    assert!(!ImuSample::default().valid);
    assert!(!MagSample::default().valid);
    assert!(!BaroSample::default().valid);
    assert!(!GpsFix::default().valid);
    assert!(!RcInput::default().valid);
    assert!(!BatteryStatus::default().valid);
    assert!(!ActuatorCommand::default().armed);
    assert_eq!(GpsFix::default().fix(), Some(FixType::None));
}

#[test]
fn fix_type_matches_icd_values() {
    let all = [
        (FixType::None, 0),
        (FixType::Fix2d, 2),
        (FixType::Fix3d, 3),
        (FixType::Dgps, 4),
        (FixType::RtkFloat, 5),
        (FixType::RtkFixed, 6),
    ];
    for (f, v) in all {
        assert_eq!(u8::from(f), v);
        assert_eq!(FixType::try_from(v), Ok(f));
    }
    assert_eq!(FixType::try_from(1), Err(1));
    assert_eq!(FixType::try_from(7), Err(7));
    assert_eq!(gps().fix(), Some(FixType::Fix3d));
}

#[test]
fn vehicle_state_roundtrip() {
    roundtrip(&VehicleState {
        t_us: 42_000_001,
        q_nb: [0.9, 0.1, -0.2, 0.3],
        rate_b: [0.1, -0.2, 0.3],
        ang_accel_b: [0.0; 3],
        accel_n: [0.5, -0.5, 0.01],
        vel_n: [1.0, 2.0, -0.3],
        pos_n: [10.0, -20.0, -5.0],
        gyro_bias_b: [1e-3, -2e-3, 3e-4],
        att_valid: true,
        vel_valid: false,
        pos_valid: true,
        alt_valid: true,
        att_std_rad: 0.01,
        pos_std_m: [1.5, 1.5, 0.3],
        on_ground: true,
    });
    roundtrip(&VehicleState::default());
}

#[test]
fn home_position_keeps_f64_precision() {
    let home = HomePosition {
        t_us: 7,
        lat_rad: 0.830_886_563_291_416_1,
        lon_rad: -2.135_087_718_461_342_4,
        alt_m: 27.59,
        valid: true,
    };
    roundtrip(&home);
}

#[test]
fn ids_unique_and_in_their_ranges() {
    let sensors = [
        (ImuSample::ID, ImuSample::NAME),
        (MagSample::ID, MagSample::NAME),
        (BaroSample::ID, BaroSample::NAME),
        (GpsFix::ID, GpsFix::NAME),
        (RcInput::ID, RcInput::NAME),
    ];
    for (i, (a, name)) in sensors.iter().enumerate() {
        assert!(id::SENSORS.contains(a), "{name} outside the sensor range");
        for (b, other) in &sensors[i + 1..] {
            assert_ne!(a, b, "{name} and {other} share an ID");
        }
    }
    assert!(id::STATE_CONTROL.contains(&VehicleState::ID));
    assert!(id::STATE_CONTROL.contains(&HomePosition::ID));
    assert_ne!(VehicleState::ID, HomePosition::ID);
    assert!(id::POWER.contains(&BatteryStatus::ID));
    assert!(id::LINK.contains(&LinkStatus::ID));
    assert!(id::ACTUATORS.contains(&ActuatorCommand::ID));
    assert!(id::ACTUATORS.contains(&ActuatorFeedback::ID));
    assert_ne!(ActuatorCommand::ID, ActuatorFeedback::ID);
    assert!(id::SYSTEM.contains(&LoopStatus::ID));
    assert!(id::SYSTEM.contains(&BenchStatus::ID));
    assert!(id::SYSTEM.contains(&HilStatus::ID));
    assert_ne!(LoopStatus::ID, BenchStatus::ID);
    assert_ne!(HilStatus::ID, BenchStatus::ID);
    assert_ne!(HilStatus::ID, LoopStatus::ID);
    let params = [
        LoopStatus::ID,
        BenchStatus::ID,
        HilStatus::ID,
        ParamStatus::ID,
        ParamInfo::ID,
        ParamValue::ID,
        ParamAck::ID,
    ];
    for (i, a) in params.iter().enumerate() {
        assert!(id::SYSTEM.contains(a));
        assert!(!params[i + 1..].contains(a), "system ID {a:#x} used twice");
    }
    let link = [
        LinkStatus::ID,
        MotorTest::ID,
        MotorTestStop::ID,
        PropsOffAck::ID,
        LinkHeartbeat::ID,
        HilControl::ID,
        ParamRequest::ID,
        ParamWrite::ID,
        ParamCommand::ID,
    ];
    for (i, a) in link.iter().enumerate() {
        assert!(id::LINK.contains(a));
        assert!(!link[i + 1..].contains(a), "link ID {a:#x} used twice");
    }
    assert_eq!(ImuSample::NAME, "ImuSample");
}

#[test]
fn ranges_do_not_overlap() {
    let ranges = [
        id::SENSORS,
        id::STATE_CONTROL,
        id::ACTUATORS,
        id::POWER,
        id::NAVIGATION,
        id::SYSTEM,
        id::LINK,
    ];
    for (i, a) in ranges.iter().enumerate() {
        for b in &ranges[i + 1..] {
            assert!(a.end() < b.start() || b.end() < a.start());
        }
    }
    // 0x00 stays unused so a zeroed frame never decodes as a real message.
    assert!(ranges.iter().all(|r| !r.contains(&0)));
}
