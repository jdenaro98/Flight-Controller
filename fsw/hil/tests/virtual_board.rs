//! The PC side of HIL against the virtual board: same frames and flight core
//! as the firmware, no hardware.

use fc_core::control_loop::CoreParams;
use fc_hil::fly::{self, Loop};
use fc_hil::port::{self, LINK_BAUD, VIRTUAL};
use fc_hil::replay::{self, Vectors};
use fc_hil::session::Session;
use fc_hil::{faults, ffi, report};
use fc_msgs::{ActuatorCommand, FlightMode};
use std::ffi::CString;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::ptr::null;

fn session() -> Session {
    Session::new(port::open(VIRTUAL, LINK_BAUD).unwrap())
}

#[test]
fn flies_the_script_and_matches_the_pc_core() {
    let mut s = session();
    let f = fly::fly(&mut s, fly::FLIGHT_S, None).unwrap();
    println!("{f:?}");
    assert_eq!(f.steps, 45_000);
    assert_eq!(f.motor_worst, 0.0);
    assert_eq!((f.armed_differs, f.modes_differ), (0, 0));
    assert!(f.modes_seen > 400, "10 Hz at least");
    // It has to be a flight for the comparison to mean anything.
    assert!(f.max_altitude_m > 3.0 && f.max_altitude_m < 12.0);
    assert!(f.max_tilt_rad > 0.1 && f.max_tilt_rad < 0.8);
    assert!(!f.armed_at_end, "RTL landed and disarmed");
    assert!(f.landing_dist_m < 2.0);

    let st = s.stats();
    assert_eq!(st.bad_frames_down, 0);
    assert_eq!(st.round_trip_us.len(), 45_000);
    let h = st.hil.unwrap();
    assert!(!h.running);
    assert_eq!(
        (h.imu_frames, h.bad_frames, h.dropped, h.timeouts),
        (45_000, 0, 0, 0)
    );
}

/// ICD-007's rates, measured: a battery message with a NaN current, or a held
/// stick, must not go out on every step.
#[test]
fn slow_frames_go_out_at_their_rates() {
    let mut s = session();
    fly::fly(&mut s, 5.0, None).unwrap();
    let other = s.stats().hil.unwrap().other_frames;
    // Mag 100, baro 50, GPS 10, RC 50, battery 10 per second.
    assert!((1_095..=1_105).contains(&other), "{other}");
    let (_, healthy) = report::health(s.stats(), 5.0, 5.0);
    assert!(healthy, "within the link budget");
}

#[test]
fn every_run_starts_from_boot_state() {
    let mut s = session();
    let a = fly::fly(&mut s, 12.0, None).unwrap();
    assert!(a.armed_steps > 0, "ends in the air");
    let b = fly::fly(&mut s, 12.0, None).unwrap();
    assert_eq!(b.motor_worst, 0.0);
    assert_eq!((b.armed_differs, b.modes_differ), (0, 0));
}

#[test]
fn faults_are_survived() {
    let all = faults::run_all(VIRTUAL, LINK_BAUD).unwrap();
    assert_eq!(all.len(), 4);
    for o in &all {
        println!("{}: {}", o.name, o.detail);
        assert!(o.passed, "{}: {}", o.name, o.detail);
    }
}

/// Fly the PC core on the built-in plant and write it as a vector set in the
/// harness's format, so the replay is tested without MATLAB.
fn write_vectors(
    dir: &Path,
    steps: usize,
    spoil: impl Fn(usize, &mut ActuatorCommand, &mut FlightMode),
) {
    let mut l = Loop::new();
    let files = [
        "imu",
        "mag",
        "baro",
        "gps",
        "rc",
        "battery",
        "flight_mode",
        "actuator_cmd",
    ];
    let mut csv: Vec<String> = [
        "t_us,gyro_b_0,gyro_b_1,gyro_b_2,accel_b_0,accel_b_1,accel_b_2,gyro_raw_b_0,gyro_raw_b_1,gyro_raw_b_2,temp_c,clip_count,valid,instance",
        "t_us,field_b_0,field_b_1,field_b_2,valid,instance",
        "t_us,pressure_pa,temp_c,valid",
        "t_us,lat_rad,lon_rad,alt_m,vel_n_0,vel_n_1,vel_n_2,h_acc_m,v_acc_m,s_acc_mps,num_sats,fix_type,valid",
        "t_us,channels_0,channels_1,channels_2,channels_3,channels_4,channels_5,channels_6,channels_7,channels_8,channels_9,channels_10,channels_11,channels_12,channels_13,channels_14,channels_15,rssi,failsafe,valid",
        "t_us,voltage_v,current_a,valid",
        "t_us,mode,armed,flags,failsafe_reason",
        "t_us,motor_0,motor_1,motor_2,motor_3,motor_4,motor_5,motor_6,motor_7,num_motors,armed",
    ]
    .iter()
    .map(|h| format!("{h}\n"))
    .collect();
    let v = |x: &[f32]| {
        x.iter()
            .map(|x| x.to_string())
            .collect::<Vec<_>>()
            .join(",")
    };
    for k in 0..steps {
        let (i, cmd) = l.sense();
        l.plant.advance(&cmd);
        let mut out = cmd;
        let mut m = *l.mode_at(i.imu.t_us).unwrap();
        spoil(k, &mut out, &mut m);
        let a = i.imu;
        let _ = writeln!(
            csv[0],
            "{},{},{},{},{},{},{},{}",
            a.t_us,
            v(&a.gyro_b),
            v(&a.accel_b),
            v(&a.gyro_raw_b),
            a.temp_c,
            a.clip_count,
            a.valid as u8,
            a.instance
        );
        let g = i.mag;
        let _ = writeln!(
            csv[1],
            "{},{},{},{}",
            g.t_us,
            v(&g.field_b),
            g.valid as u8,
            g.instance
        );
        let b = i.baro;
        let _ = writeln!(
            csv[2],
            "{},{},{},{}",
            b.t_us, b.pressure_pa, b.temp_c, b.valid as u8
        );
        let g = i.gps;
        let _ = writeln!(
            csv[3],
            "{},{},{},{},{},{},{},{},{},{},{}",
            g.t_us,
            g.lat_rad,
            g.lon_rad,
            g.alt_m,
            v(&g.vel_n),
            g.h_acc_m,
            g.v_acc_m,
            g.s_acc_mps,
            g.num_sats,
            g.fix_type,
            g.valid as u8
        );
        if k % 2 == 0 {
            let r = i.rc;
            let _ = writeln!(
                csv[4],
                "{},{},{},{},{}",
                r.t_us,
                v(&r.channels),
                r.rssi,
                r.failsafe as u8,
                r.valid as u8
            );
            let b = i.battery;
            let _ = writeln!(
                csv[5],
                "{},{},{},{}",
                b.t_us, b.voltage_v, b.current_a, b.valid as u8
            );
            let _ = writeln!(
                csv[6],
                "{},{},{},{},{}",
                m.t_us, m.mode, m.armed as u8, m.flags, m.failsafe_reason
            );
        }
        let _ = writeln!(
            csv[7],
            "{},{},{},{}",
            out.t_us,
            v(&out.motor),
            out.num_motors,
            out.armed as u8
        );
    }
    for (f, text) in files.iter().zip(csv) {
        std::fs::write(dir.join(format!("t_{f}.csv")), text).unwrap();
    }
}

fn vectors(
    name: &str,
    steps: usize,
    spoil: impl Fn(usize, &mut ActuatorCommand, &mut FlightMode),
) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("fc-hil-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    write_vectors(&dir, steps, spoil);
    dir
}

/// [`replay::replay`] without the parameter file: the vectors are the
/// firmware's own vehicle.
fn run_replay(dir: &Path) -> replay::Replay {
    let v = Vectors::with_params(dir, "t", CoreParams::hil_quad_x_7in()).unwrap();
    let r = replay::replay(&mut session(), v, None, None).unwrap();
    std::fs::remove_dir_all(dir).unwrap();
    println!("{r:?}");
    r
}

#[test]
fn replay_passes_on_matching_vectors() {
    let r = run_replay(&vectors("ok", 20_000, |_, _, _| {}));
    assert!(r.passed());
    assert_eq!(r.steps, 20_000);
    // The CSV text round-trips an f32.
    assert_eq!((r.reference_worst, r.vector_worst), (0.0, 0.0));
}

#[test]
fn replay_catches_a_wrong_motor_mode_and_missed_mode() {
    let r = run_replay(&vectors("motor", 16_000, |k, c, _| {
        if k == 15_001 {
            c.motor[2] += 0.02;
        }
    }));
    assert!(!r.passed());
    assert_eq!(r.vector_worst_step, 15_001);

    let r = run_replay(&vectors("mode", 16_000, |k, _, m| {
        if (12_000..12_400).contains(&k) {
            m.mode += 1;
        }
    }));
    assert!(!r.passed());
    assert!(r.modes_differ > 0 && r.modes_missing > 0);
}

/// The path Simulink takes: arrays through `fc_hil_step`, on the environment
/// it sets.
#[test]
fn c_interface_flies_and_matches() {
    let port = CString::new(VIRTUAL).unwrap();
    let h = unsafe { ffi::fc_hil_open(port.as_ptr()) };
    assert!(!h.is_null());
    let mut l = Loop::new();
    let mut last_mode = 0.0;
    for _ in 0..14_000 {
        let (i, want) = l.sense();
        let f3 = |v: [f32; 3]| v.map(f64::from);
        let mut imu = [0.0; fc_sil::IMU_LEN];
        imu[0] = i.imu.t_us as f64;
        imu[1..4].copy_from_slice(&f3(i.imu.gyro_b));
        imu[4..7].copy_from_slice(&f3(i.imu.accel_b));
        imu[7..10].copy_from_slice(&f3(i.imu.gyro_raw_b));
        imu[10] = i.imu.temp_c.into();
        imu[12] = 1.0;
        let [mx, my, mz] = f3(i.mag.field_b);
        let mag = [i.mag.t_us as f64, mx, my, mz, 1.0, 0.0];
        let baro = [
            i.baro.t_us as f64,
            i.baro.pressure_pa.into(),
            i.baro.temp_c.into(),
            1.0,
        ];
        let g = i.gps;
        let [vn, ve, vd] = f3(g.vel_n);
        let mut gps = [0.0; fc_sil::GPS_LEN];
        gps[..13].copy_from_slice(&[
            g.t_us as f64,
            g.lat_rad,
            g.lon_rad,
            g.alt_m.into(),
            vn,
            ve,
            vd,
            g.h_acc_m.into(),
            g.v_acc_m.into(),
            g.s_acc_mps.into(),
            g.num_sats.into(),
            g.fix_type.into(),
            1.0,
        ]);
        let mut rc = [0.0; fc_sil::RC_LEN];
        rc[0] = i.rc.t_us as f64;
        for (o, c) in rc[1..17].iter_mut().zip(i.rc.channels) {
            *o = c.into();
        }
        (rc[17], rc[19]) = (i.rc.rssi.into(), 1.0);
        let battery = [
            i.battery.t_us as f64,
            i.battery.voltage_v.into(),
            f64::NAN,
            1.0,
        ];
        let (mut cmd, mut mode) = ([0.0; fc_sil::CMD_LEN], [0.0; fc_sil::MODE_LEN]);
        let ret = unsafe {
            ffi::fc_hil_step(
                h,
                imu.as_ptr(),
                mag.as_ptr(),
                baro.as_ptr(),
                gps.as_ptr(),
                rc.as_ptr(),
                battery.as_ptr(),
                cmd.as_mut_ptr(),
                mode.as_mut_ptr(),
            )
        };
        assert_eq!(ret, 0);
        assert_eq!(cmd[0], imu[0]);
        assert_eq!(cmd[1..9], want.motor.map(f64::from));
        assert_eq!((cmd[9], cmd[10] != 0.0), (4.0, want.armed));
        last_mode = mode[2];
        l.plant.advance(&want);
    }
    assert_eq!(last_mode, 1.0, "FlightMode.armed made it through");
    unsafe { ffi::fc_hil_close(h) };
}

#[test]
fn c_interface_fails_cleanly() {
    let port = CString::new("/nonexistent/port").unwrap();
    assert!(unsafe { ffi::fc_hil_open(port.as_ptr()) }.is_null());
    let (mut cmd, mut mode) = ([0.0; fc_sil::CMD_LEN], [0.0; fc_sil::MODE_LEN]);
    let ret = unsafe {
        ffi::fc_hil_step(
            std::ptr::null_mut(),
            null(),
            null(),
            null(),
            null(),
            null(),
            null(),
            cmd.as_mut_ptr(),
            mode.as_mut_ptr(),
        )
    };
    assert_eq!(ret, -1);
    unsafe { ffi::fc_hil_close(std::ptr::null_mut()) };
}

/// The real vectors, when MATLAB has written them.
#[test]
fn simulink_vectors_on_the_virtual_board() {
    const REGEN: &str = "models/harness/run_harness_closed_loop_tests.m (test 9)";
    let Some(dir) = fc_vectors::set_dir("closed_loop", "quad_est_fsw_params.json", REGEN) else {
        return;
    };
    let v = Vectors::load(&dir, "quad_est").unwrap();
    let r = replay::replay(&mut session(), v, None, None).unwrap();
    println!("{r:?}");
    assert!(r.passed());
}
