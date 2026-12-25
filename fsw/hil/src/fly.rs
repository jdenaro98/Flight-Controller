//! A flight without MATLAB: a small quad-X plant closes the loop around the
//! board, and the same core runs beside it on the PC with the same inputs.
//! The board's commands fly the plant; the PC core's are the reference, so
//! any difference is the target's arithmetic, its scheduling or the link.
//!
//! The plant is a smoke test, not a second truth model: rigid body, motor
//! lag, quadratic thrust, linear ground contact, light sensor noise, using
//! the numbers of `plant_params('7in')`, `propulsion_params('quad_x_7in')`
//! and `environment_params`. Flight performance is judged in Simulink (WP6).

use crate::session::{Inputs, Session};
use crate::{Error, Result};
use fc_core::control_loop::{ControlLoop, CoreParams};
use fc_msgs::{ActuatorCommand, FlightMode};
use fc_params::{AllocParams, EstParams};

/// Control step, s and µs.
const DT: f64 = 1e-3;
pub const STEP_US: u64 = 1_000;
/// Plant steps per control step.
const SUBSTEPS: usize = 4;

const G: f64 = 9.80665;
const MASS: f64 = 1.0;
const INERTIA: [f64; 3] = [7e-3, 7e-3, 13e-3];
const MOTOR_TAU: f64 = 0.045;
/// Thrust of one motor at full command, N (see `CoreParams::hil_quad_x_7in`).
const THRUST_MAX: f64 = 15.7940;
const DRAG: f64 = 0.15;
/// Contact stiffness is `mass * CONTACT_WN^2`, critically damped.
const CONTACT_WN: f64 = 2.0 * std::f64::consts::PI * 30.0;
/// Home above mean sea level, for the barometer.
const HOME_MSL_M: f64 = 50.0;
const EARTH_RADIUS_M: f64 = 6.371e6;

type V3 = [f64; 3];

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Body → NED for a scalar-first quaternion.
fn dcm(q: [f64; 4]) -> [V3; 3] {
    let [w, x, y, z] = q;
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
        ],
        [
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
        ],
        [
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

fn to_body(r: &[V3; 3], v: V3) -> V3 {
    std::array::from_fn(|i| (0..3).map(|k| r[k][i] * v[k]).sum())
}

fn to_ned(r: &[V3; 3], v: V3) -> V3 {
    std::array::from_fn(|i| (0..3).map(|k| r[i][k] * v[k]).sum())
}

/// Repeatable sensor noise, roughly Gaussian with unit variance.
struct Noise(u64);

impl Noise {
    fn uniform(&mut self) -> f64 {
        // xorshift64*
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn next(&mut self) -> f64 {
        (0..12).map(|_| self.uniform()).sum::<f64>() - 6.0
    }

    fn v3(&mut self, v: V3, sigma: f64) -> [f32; 3] {
        v.map(|x| (x + sigma * self.next()) as f32)
    }
}

pub struct Plant {
    est: EstParams,
    frame: AllocParams,
    step: u64,
    pub pos_n: V3,
    pub vel_n: V3,
    q_nb: [f64; 4],
    rate_b: V3,
    /// Motor speed as a fraction of full.
    motor: [f64; 4],
    /// Specific force of the last plant step, body.
    force_b: V3,
    /// Added to the height the baro sees, m: weather.
    pub baro_bias_m: f64,
    noise: Noise,
    inputs: Inputs,
}

impl Plant {
    pub fn new() -> Self {
        let p = CoreParams::hil_quad_x_7in();
        Self {
            est: p.est,
            frame: p.alloc,
            step: 0,
            pos_n: [0.0; 3],
            vel_n: [0.0; 3],
            q_nb: [1.0, 0.0, 0.0, 0.0],
            rate_b: [0.0; 3],
            motor: [0.0; 4],
            force_b: [0.0, 0.0, -G],
            baro_bias_m: 0.0,
            noise: Noise(0x9E37_79B9_7F4A_7C15),
            inputs: Inputs::default(),
        }
    }

    /// Sensor messages for this step (ICD-001), with the pilot's sticks.
    pub fn sense(&mut self) -> Inputs {
        let t_us = self.step * STEP_US;
        let t = self.step as f64 * DT;
        let r = dcm(self.q_nb);
        let i = &mut self.inputs;
        i.imu.t_us = t_us;
        i.imu.gyro_b = self.noise.v3(self.rate_b, 2e-3);
        i.imu.gyro_raw_b = i.imu.gyro_b;
        i.imu.accel_b = self.noise.v3(self.force_b, 0.03);
        i.imu.temp_c = 25.0;
        i.imu.valid = true;
        if self.step.is_multiple_of(10) {
            let field = self.est.mag_ref_n.map(f64::from);
            i.mag.t_us = t_us;
            i.mag.field_b = self.noise.v3(to_body(&r, field), 2e-3);
            i.mag.valid = true;
        }
        if self.step.is_multiple_of(20) {
            let h = HOME_MSL_M - self.pos_n[2] + self.baro_bias_m;
            let (t0, lapse) = (f64::from(self.est.isa_t0), f64::from(self.est.isa_lapse));
            let exp = G / (lapse * f64::from(self.est.isa_r));
            let p = f64::from(self.est.isa_p0) * (1.0 - lapse * h / t0).powf(exp);
            i.baro.t_us = t_us;
            i.baro.pressure_pa = (p + 1.0 * self.noise.next()) as f32;
            i.baro.temp_c = 25.0;
            i.baro.valid = true;
        }
        if self.step.is_multiple_of(100) {
            let lat0 = self.est.home_lat_rad;
            i.gps.t_us = t_us;
            i.gps.lat_rad = lat0 + self.pos_n[0] / EARTH_RADIUS_M;
            i.gps.lon_rad = self.est.home_lon_rad + self.pos_n[1] / (EARTH_RADIUS_M * lat0.cos());
            i.gps.alt_m = (f64::from(self.est.home_alt_m) - self.pos_n[2]) as f32;
            i.gps.vel_n = self.noise.v3(self.vel_n, 0.03);
            i.gps.h_acc_m = 0.8;
            i.gps.v_acc_m = 1.2;
            i.gps.s_acc_mps = 0.1;
            i.gps.num_sats = 14;
            i.gps.fix_type = 3;
            i.gps.valid = true;
        }
        if self.step.is_multiple_of(20) {
            i.rc.t_us = t_us;
            i.rc.channels = sticks(t);
            i.rc.rssi = 100;
            i.rc.valid = true;
        }
        i.battery.t_us = t_us;
        i.battery.voltage_v = 24.0;
        i.battery.current_a = f32::NAN; // as the Simulink harness sends it
        i.battery.valid = true;
        *i
    }

    /// Fly one control step on `cmd`.
    pub fn advance(&mut self, cmd: &ActuatorCommand) {
        let h = DT / SUBSTEPS as f64;
        for _ in 0..SUBSTEPS {
            let mut thrust = 0.0;
            let mut torque = [0.0; 3];
            for m in 0..4 {
                let idle = f64::from(self.frame.idle);
                let target = if cmd.armed {
                    idle + (1.0 - idle) * f64::from(cmd.motor[m]).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                self.motor[m] += (target - self.motor[m]) * h / MOTOR_TAU;
                let f = THRUST_MAX * self.motor[m] * self.motor[m];
                let p = self.frame.motor_pos_b[m].map(f64::from);
                thrust += f;
                let arm = cross(p, [0.0, 0.0, -f]);
                torque[0] += arm[0];
                torque[1] += arm[1];
                // The airframe turns against the prop: a CCW prop yaws it
                // clockwise, which is + in FRD.
                torque[2] +=
                    f64::from(self.frame.motor_dir[m]) * f64::from(self.frame.kq_over_kt) * f;
            }
            let r = dcm(self.q_nb);
            let mut force_n = to_ned(&r, [0.0, 0.0, -thrust]);
            for (f, v) in force_n.iter_mut().zip(self.vel_n) {
                *f -= DRAG * v * v.abs();
            }
            if self.pos_n[2] > 0.0 {
                let c = 2.0 * MASS * CONTACT_WN;
                let push = MASS * CONTACT_WN * CONTACT_WN * self.pos_n[2] + c * self.vel_n[2];
                force_n[2] -= push.max(0.0);
                force_n[0] -= c * self.vel_n[0];
                force_n[1] -= c * self.vel_n[1];
                // The landing gear levels the vehicle and stops it turning.
                let up = to_body(&r, [0.0, 0.0, -1.0]);
                let tilt = cross([0.0, 0.0, -1.0], up);
                for k in 0..3 {
                    let i = INERTIA[k];
                    torque[k] += i * CONTACT_WN * CONTACT_WN * tilt[k]
                        - 2.0 * i * CONTACT_WN * self.rate_b[k];
                }
            }
            self.force_b = to_body(&r, force_n.map(|f| f / MASS));
            for k in 0..3 {
                let a = force_n[k] / MASS + if k == 2 { G } else { 0.0 };
                self.vel_n[k] += a * h;
                self.pos_n[k] += self.vel_n[k] * h;
            }
            let l: V3 = std::array::from_fn(|k| INERTIA[k] * self.rate_b[k]);
            let gyro = cross(self.rate_b, l);
            for k in 0..3 {
                self.rate_b[k] += (torque[k] - gyro[k]) / INERTIA[k] * h;
            }
            let [w, x, y, z] = self.q_nb;
            let [p, q, s] = self.rate_b.map(|v| 0.5 * h * v);
            let next = [
                w - x * p - y * q - z * s,
                x + w * p + y * s - z * q,
                y + w * q + z * p - x * s,
                z + w * s + x * q - y * p,
            ];
            let n = next.iter().map(|v| v * v).sum::<f64>().sqrt();
            self.q_nb = next.map(|v| v / n);
        }
        self.step += 1;
    }

    pub fn altitude(&self) -> f64 {
        -self.pos_n[2]
    }

    /// Angle between the body's and the world's down axis, rad.
    pub fn tilt(&self) -> f64 {
        dcm(self.q_nb)[2][2].clamp(-1.0, 1.0).acos()
    }
}

impl Default for Plant {
    fn default() -> Self {
        Self::new()
    }
}

/// Length of the scripted flight, s.
pub const FLIGHT_S: f64 = 45.0;

/// The scripted pilot, on the models' channel order (roll, pitch, yaw,
/// throttle, arm, mode, nav), in the manner of `closed_loop_mission.m`:
/// arm at 10 s, climb in ALT_HOLD, POS_HOLD, ANGLE roll and pitch steps,
/// POS_HOLD with a north step, then RTL.
fn sticks(t: f64) -> [f32; 16] {
    const EVENTS: &[(f64, usize, f32)] = &[
        (0.0, 4, -1.0),
        (0.0, 6, -1.0),
        (10.0, 4, 1.0),
        (11.0, 3, 0.8),
        (13.0, 3, 0.5),
        (14.0, 5, 1.0),
        (16.0, 5, -1.0),
        (16.5, 0, 0.3),
        (17.5, 0, 0.0),
        (18.0, 1, 0.3),
        (19.0, 1, 0.0),
        (19.5, 5, 1.0),
        (20.0, 1, 0.6),
        (22.0, 1, 0.0),
        (24.0, 6, 1.0),
    ];
    let mut ch = [0.0; 16];
    for &(at, i, v) in EVENTS {
        if t >= at - 1e-9 {
            ch[i] = v;
        }
    }
    ch
}

/// What a flight showed.
#[derive(Clone, Debug, Default)]
pub struct Flight {
    pub steps: u64,
    /// Largest motor difference, board against PC, 0..1, and where.
    pub motor_worst: f32,
    pub motor_worst_step: u64,
    /// Steps where board and PC disagreed about being armed.
    pub armed_differs: u64,
    /// `FlightMode`s received, and those that differ from the PC's.
    pub modes_seen: u64,
    pub modes_differ: u64,
    pub max_altitude_m: f64,
    pub max_tilt_rad: f64,
    pub armed_steps: u64,
    /// Horizontal distance from home at the end, m.
    pub landing_dist_m: f64,
    pub armed_at_end: bool,
    /// Steps sent later than their wall-clock slot (paced runs).
    pub late_steps: u64,
    pub wall_s: f64,
}

/// The plant and the reference core, stepped together.
pub struct Loop {
    pub plant: Plant,
    reference: ControlLoop,
    /// Reference `FlightMode` of every step, to match the board's by time.
    modes: Vec<FlightMode>,
}

impl Loop {
    pub fn new() -> Self {
        Self::with_params(CoreParams::hil_quad_x_7in()).expect("the quad has a mixer")
    }

    pub fn with_params(p: CoreParams) -> Result<Self> {
        Ok(Self {
            plant: Plant::new(),
            reference: ControlLoop::with_params(p)
                .map_err(|e| Error::Setup(format!("no mixer for these parameters: {e:?}")))?,
            modes: Vec::new(),
        })
    }

    /// What the reference core flies, for the board to fly too.
    pub fn params(&self) -> &CoreParams {
        self.reference.params()
    }

    /// Inputs for the next step and the reference command for them.
    pub fn sense(&mut self) -> (Inputs, ActuatorCommand) {
        let i = self.plant.sense();
        let r = &mut self.reference.inputs;
        (r.mag, r.baro, r.gps, r.rc, r.battery) = (i.mag, i.baro, i.gps, i.rc, i.battery);
        let (cmd, _) = self.reference.step(&i.imu, |_| {});
        self.modes.push(self.reference.outputs().mode);
        (i, cmd)
    }

    pub fn mode_at(&self, t_us: u64) -> Option<&FlightMode> {
        self.modes.get((t_us / STEP_US) as usize)
    }
}

impl Default for Loop {
    fn default() -> Self {
        Self::new()
    }
}

/// Fly the script for `seconds` of sim time. `pace_hz` holds the steps to the
/// wall clock (1000 = real time); `None` runs in lockstep, as fast as the
/// board answers.
pub fn fly(s: &mut Session, seconds: f64, pace_hz: Option<f64>) -> Result<Flight> {
    fly_with(s, CoreParams::hil_quad_x_7in(), seconds, pace_hz)
}

/// [`fly`] with other flight software parameters, uploaded first. The plant
/// stays the quad.
pub fn fly_with(
    s: &mut Session,
    p: CoreParams,
    seconds: f64,
    pace_hz: Option<f64>,
) -> Result<Flight> {
    let mut l = Loop::with_params(p)?;
    let mut f = Flight::default();
    let mut pacer = Pacer::new(pace_hz);
    s.start_with(l.params())?;
    let start = std::time::Instant::now();
    for k in 0..(seconds / DT).round() as u64 {
        let (inputs, want) = l.sense();
        f.late_steps += u64::from(pacer.wait());
        let got = s.step(&inputs)?;
        f.steps += 1;
        f.armed_steps += u64::from(got.armed);
        f.armed_differs += u64::from(got.armed != want.armed);
        for (g, w) in got.motor.iter().zip(&want.motor) {
            // Not `max`: a NaN from the board must show.
            let e = (g - w).abs();
            if e > f.motor_worst || e.is_nan() {
                (f.motor_worst, f.motor_worst_step) = (e, k);
            }
        }
        compare_modes(s, &l, &mut f);
        l.plant.advance(&got);
        f.max_altitude_m = f.max_altitude_m.max(l.plant.altitude());
        f.max_tilt_rad = f.max_tilt_rad.max(l.plant.tilt());
        f.armed_at_end = got.armed;
    }
    f.wall_s = start.elapsed().as_secs_f64();
    s.stop()?;
    compare_modes(s, &l, &mut f);
    f.landing_dist_m = l.plant.pos_n[0].hypot(l.plant.pos_n[1]);
    Ok(f)
}

fn compare_modes(s: &mut Session, l: &Loop, f: &mut Flight) {
    for m in s.take_modes() {
        f.modes_seen += 1;
        f.modes_differ += u64::from(l.mode_at(m.t_us) != Some(&m));
    }
}

/// Holds steps to the wall clock.
pub struct Pacer {
    period: Option<std::time::Duration>,
    next: Option<std::time::Instant>,
}

impl Pacer {
    pub fn new(hz: Option<f64>) -> Self {
        Self {
            period: hz.map(|h| std::time::Duration::from_secs_f64(1.0 / h)),
            next: None,
        }
    }

    /// Wait for the next slot. True if it had already passed by more than a
    /// tenth of a period: the step before took too long. A late step isn't
    /// skipped, so the run catches up when it can.
    pub fn wait(&mut self) -> bool {
        let Some(period) = self.period else {
            return false;
        };
        let now = std::time::Instant::now();
        let due = *self.next.get_or_insert(now);
        self.next = Some(due + period);
        if now > due + period / 10 {
            return true;
        }
        // Sleeping overshoots by up to a millisecond, so spin.
        while std::time::Instant::now() < due {
            std::hint::spin_loop();
        }
        false
    }
}
