//! FW-3 WP8 bench checks, on the host first: the whole flight core, armed in
//! ANGLE through mode logic, with the board tilted or turned (as IMU samples
//! a still board would give), must speed up the motors the bench procedure
//! (`docs/bench-flight-core.md` step 5) says, in the ICD-005 motor order:
//! 1 front right CCW, 2 rear left CCW, 3 front left CW, 4 rear right CW.

use fc_core::control_loop::ControlLoop;
use fc_core::math::{euler_to_quat, mul_mtv, quat_to_dcm, quat_to_euler};
use fc_msgs::{ActuatorCommand, ImuSample, MagSample, RcInput};

const G: f32 = 9.80665;
const STEP_US: u64 = 1_000;

struct Bench {
    cl: ControlLoop,
    t: u64,
}

impl Bench {
    fn new() -> Self {
        Self {
            cl: ControlLoop::new(4),
            t: 0,
        }
    }

    /// Model default `rc_map` (AERT, arm 5, mode 6, nav 7): mode low =
    /// ANGLE, nav low = none.
    fn rc(&mut self, throttle: f32, arm: bool) {
        let mut channels = [0.0; 16];
        channels[3] = throttle;
        channels[4] = if arm { 1.0 } else { -1.0 };
        channels[5] = -1.0;
        channels[6] = -1.0;
        self.cl.inputs.rc = RcInput {
            t_us: self.t,
            channels,
            rssi: 100,
            failsafe: false,
            valid: true,
        };
    }

    /// `ms` of the board at `roll`/`pitch` (rad), turning at `rates` (rad/s,
    /// body; the caller keeps them consistent with the angles).
    fn run_at(&mut self, ms: u32, roll: f32, pitch: f32, rates: [f32; 3]) -> ActuatorCommand {
        let c_nb = quat_to_dcm(euler_to_quat(roll, pitch, 0.0));
        let accel_b = mul_mtv(&c_nb, [0.0, 0.0, -G]);
        // Earth field, G, N frame (roughly the bench's 0.46 G).
        let field_b = mul_mtv(&c_nb, [0.2, 0.0, 0.41]);
        let mut cmd = ActuatorCommand::default();
        for _ in 0..ms {
            self.t += STEP_US;
            if self.t.is_multiple_of(10_000) {
                self.cl.inputs.mag = MagSample {
                    t_us: self.t,
                    field_b,
                    valid: true,
                    ..Default::default()
                };
            }
            let imu = ImuSample {
                t_us: self.t,
                gyro_b: rates,
                accel_b,
                gyro_raw_b: rates,
                valid: true,
                ..Default::default()
            };
            cmd = self.cl.step(&imu, |_| {}).0;
        }
        cmd
    }

    /// `ms` of a still board at `roll`/`pitch`, or turning at `yaw_rate`
    /// (rad/s about body z, which is N down when level).
    fn run(&mut self, ms: u32, roll: f32, pitch: f32, yaw_rate: f32) -> ActuatorCommand {
        self.run_at(ms, roll, pitch, [0.0, 0.0, yaw_rate])
    }

    /// Tilt from level to `roll`/`pitch` over 250 ms, as a hand would (the
    /// gyro sees the motion, so the estimator follows at once), then hold.
    fn tilt(&mut self, roll: f32, pitch: f32, hold_ms: u32) -> ActuatorCommand {
        const RAMP_MS: u32 = 250;
        let k = 1000.0 / RAMP_MS as f32;
        for i in 1..=RAMP_MS {
            let f = i as f32 / RAMP_MS as f32;
            self.run_at(1, f * roll, f * pitch, [k * roll, k * pitch, 0.0]);
        }
        self.run(hold_ms, roll, pitch, 0.0)
    }

    /// Armed in ANGLE, flat, throttle at 30 % for a moment (mode logic sees
    /// takeoff, airmode on).
    fn armed_angle() -> Self {
        let mut b = Self::new();
        b.rc(0.0, false);
        b.run(3_000, 0.0, 0.0, 0.0);
        b.rc(0.0, true);
        b.run(100, 0.0, 0.0, 0.0);
        let m = b.cl.outputs().mode;
        assert!(
            m.armed && m.mode == 2,
            "{m:?} checks {:#x}",
            b.cl.outputs().ml_status.arm_checks
        );
        b.rc(0.3, true);
        b.run(500, 0.0, 0.0, 0.0);
        b
    }
}

/// Motors (1-based ICD-005 numbers) that went up most against the level run.
fn faster(level: &ActuatorCommand, tilted: &ActuatorCommand) -> [f32; 4] {
    core::array::from_fn(|i| tilted.motor[i] - level.motor[i])
}

fn check(d: [f32; 4], up: [usize; 2], what: &str) {
    let down: Vec<usize> = (1..=4).filter(|m| !up.contains(m)).collect();
    for &u in &up {
        for &w in &down {
            assert!(
                d[u - 1] > d[w - 1] + 1e-3,
                "{what}: motor {u} vs {w}: {d:?}"
            );
        }
    }
}

#[test]
fn arming_refused_tilted_or_throttle_up() {
    let mut b = Bench::new();
    b.rc(0.0, false);
    b.run(3_000, 0.7, 0.0, 0.0); // 40° roll
    b.rc(0.0, true);
    b.run(100, 0.7, 0.0, 0.0);
    assert!(!b.cl.outputs().mode.armed);
    assert_ne!(b.cl.outputs().ml_status.arm_checks & 8, 0, "tilt bit");

    let mut b = Bench::new();
    b.rc(0.5, false);
    b.run(3_000, 0.0, 0.0, 0.0);
    b.rc(0.5, true);
    b.run(100, 0.0, 0.0, 0.0);
    assert!(!b.cl.outputs().mode.armed);
    assert_ne!(b.cl.outputs().ml_status.arm_checks & 2, 0, "throttle bit");
}

#[test]
fn angle_low_side_motors_speed_up() {
    let tilt = 0.25; // ~15°
    for (roll, pitch, up, what) in [
        (tilt, 0.0, [1, 4], "roll right"),
        (-tilt, 0.0, [2, 3], "roll left"),
        (0.0, -tilt, [1, 3], "nose down"),
        (0.0, tilt, [2, 4], "nose up"),
    ] {
        let mut b = Bench::armed_angle();
        let level = b.run(1, 0.0, 0.0, 0.0);
        let tilted = b.tilt(roll, pitch, 50);
        let (r, p, _) = quat_to_euler(b.cl.outputs().state.q_nb);
        assert!(
            (r - roll).abs() < 0.05 && (p - pitch).abs() < 0.05,
            "{what}: estimate {r} {p}"
        );
        check(faster(&level, &tilted), up, what);
    }
}

#[test]
fn turning_clockwise_speeds_up_the_cw_motors() {
    let mut b = Bench::armed_angle();
    let level = b.run(1, 0.0, 0.0, 0.0);
    let turning = b.run(50, 0.0, 0.0, 1.0);
    check(faster(&level, &turning), [3, 4], "nose right");
}
