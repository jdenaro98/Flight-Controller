//! Stage-1 estimator (FW-3 WP2): the Rust port of Simulink model 5,
//! `fsw_estimator` (`models/fsw/estimator_step.m` and the `est_*.m`
//! functions it calls). Complementary filters, no EKF:
//!
//! - **Attitude**: Mahony filter with a gyro-bias integral. Tilt is
//!   corrected towards a GPS acceleration reference while GPS shows a real
//!   horizontal acceleration, otherwise towards gravity, down-weighted when
//!   |f| is away from g or the tilt error it implies is large. Heading comes
//!   from the magnetometer only (horizontal projection), gated on field
//!   strength and dip.
//! - **Vertical**: baro + accel, 3rd order (altitude, climb rate, accel bias).
//! - **Horizontal**: GPS + accel, 2nd order, with GPS latency compensation
//!   from a ring buffer of past predictions.
//! - **Status**: heuristic uncertainties, validity flags, landed detector.
//!
//! The `.m` files are the specification: this file follows them line by line
//! (same order of operations, same state), and
//! `tests/estimator_vectors.rs` checks it against the model's exported
//! vectors. Change the model first, then this.
//!
//! The one deliberate difference is `dt`: the model reads `est.dt` (1 ms),
//! [`Estimator::step`] takes it as an argument, so the board can pass the
//! measured step (~1.022 ms, the ICM-42688's clock) and the vector replay
//! passes `est.dt`.
//!
//! Taking home on arming ([`Estimator::request_home`]) is firmware only. The
//! models fly with a fixed home (`home_source` = 1), where it does nothing.

use crate::math::{
    self, add, cross, div, mul_mtv, mul_mv, neg, norm, quat_to_dcm, scale, sub, NedFrame, Quat, V3,
};
use fc_msgs::{BaroSample, GpsFix, HomePosition, ImuSample, MagSample, TimeUs, VehicleState};
use fc_params::EstParams;

/// Length of the horizontal prediction ring buffer (1 kHz steps).
const HOR_BUF: usize = 256;
/// Length of the INS velocity history (10 ms ticks, 1.28 s).
const VINS_BUF: usize = 128;
/// Length of the GPS fix history.
const GPS_HIST: usize = 16;
/// "Last seen" time stamp before the first sample.
const NONE_US: TimeUs = u64::MAX;

/// Ring-buffer slot `k` (any integer, taken modulo the buffer length, as
/// MATLAB's `mod(k, L) + 1`). The one place the rings are indexed.
#[allow(clippy::indexing_slicing)] // rem_euclid(L) is in 0..L
fn ring<T, const L: usize>(buf: &[T; L], k: i64) -> &T {
    &buf[k.rem_euclid(L as i64) as usize]
}

#[allow(clippy::indexing_slicing)] // rem_euclid(L) is in 0..L
fn ring_mut<T, const L: usize>(buf: &mut [T; L], k: i64) -> &mut T {
    &mut buf[k.rem_euclid(L as i64) as usize]
}
/// Age of an aiding sensor that has never been seen, s.
const NEVER_S: f32 = 1e3;

/// Validity flags from the status update.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EstFlags {
    pub att_valid: bool,
    pub vel_valid: bool,
    pub pos_valid: bool,
    pub alt_valid: bool,
    pub on_ground: bool,
}

/// The whole estimator state (the model's `EstimatorState` bus,
/// `estimator_state_init.m`). Public so tests and telemetry can look inside.
#[derive(Clone, Debug)]
pub struct Estimator {
    // Attitude
    pub att_ok: bool,
    pub q: Quat,
    pub bias: V3,
    pub att_std: f32,
    pub boost: f32,
    pub clip_hold: f32,
    pub mag_ok: bool,
    pub acc_err_t: f32,

    // Latest aiding samples
    pub mag_us: TimeUs,
    pub mag_b: V3,
    pub mag_age: f32,
    pub baro_us: TimeUs,
    pub baro_alt: f32,
    pub baro_dt: f32,
    pub baro_age: f32,
    pub gps_us: TimeUs,
    pub gps_dt: f32,
    pub gps_age: f32,

    // Vertical (up positive)
    pub alt_ok: bool,
    pub h: f32,
    pub vh: f32,
    pub ab: f32,
    pub baro_off: f32,

    // Horizontal (N, E) and the prediction ring buffer [p_n, p_e, v_n, v_e]
    pub hor_ok: bool,
    pub p_ne: [f32; 2],
    pub v_ne: [f32; 2],
    pub buf: [[f32; 4]; HOR_BUF],
    pub buf_k: u32,

    // GPS acceleration reference
    pub v_ins: V3,
    pub vins_buf: [V3; VINS_BUF],
    pub vins_k: u32,
    pub gv_hist: [V3; GPS_HIST],
    pub gt_hist: [TimeUs; GPS_HIST],
    pub g_k: u32,
    pub e_gps_n: V3,
    pub e_gps_age: f32,
    pub a_gps_h: f32,

    // Home
    pub home_ok: bool,
    pub home_us: TimeUs,
    pub home_lat: f64,
    pub home_lon: f64,
    pub home_alt: f32,
    /// The local frame the filters work in, set with the first fix. It stays
    /// put; `home_ne` and `home_h` say where home is in it.
    pub home_frame: Option<NedFrame>,
    pub home_ne: [f32; 2],
    pub home_h: f32,
    /// `h` when home was asked for, while waiting for the fix to take it from.
    pub home_wait: Option<f32>,
    /// Home was taken on an arming since the start.
    pub home_taken: bool,
    /// The last step moved home by this much, m, in N.
    pub home_moved: Option<V3>,

    // Uncertainty and landed detector
    pub pos_std: V3,
    pub og_timer: f32,
}

impl Estimator {
    /// `estimator_state_init.m`.
    pub fn new(p: &EstParams) -> Self {
        Self {
            att_ok: false,
            q: [1.0, 0.0, 0.0, 0.0],
            bias: [0.0; 3],
            att_std: p.att_std_max,
            boost: 0.0,
            clip_hold: 0.0,
            mag_ok: false,
            acc_err_t: 0.0,
            mag_us: NONE_US,
            mag_b: [0.0; 3],
            mag_age: NEVER_S,
            baro_us: NONE_US,
            baro_alt: 0.0,
            baro_dt: 0.0,
            baro_age: NEVER_S,
            gps_us: NONE_US,
            gps_dt: 0.0,
            gps_age: NEVER_S,
            alt_ok: false,
            h: 0.0,
            vh: 0.0,
            ab: 0.0,
            baro_off: 0.0,
            hor_ok: false,
            p_ne: [0.0; 2],
            v_ne: [0.0; 2],
            buf: [[0.0; 4]; HOR_BUF],
            buf_k: 0,
            v_ins: [0.0; 3],
            vins_buf: [[0.0; 3]; VINS_BUF],
            vins_k: 0,
            gv_hist: [[0.0; 3]; GPS_HIST],
            gt_hist: [0; GPS_HIST],
            g_k: 0,
            e_gps_n: [0.0; 3],
            e_gps_age: NEVER_S,
            a_gps_h: 0.0,
            home_ok: false,
            home_us: 0,
            home_lat: 0.0,
            home_lon: 0.0,
            home_alt: 0.0,
            home_frame: None,
            home_ne: [0.0; 2],
            home_h: 0.0,
            home_wait: None,
            home_taken: false,
            home_moved: None,
            pos_std: [p.pos_std_max; 3],
            og_timer: 0.0,
        }
    }

    /// The vehicle was armed: take home from the next good fix, at the height
    /// it has now. With `home_every_arm` off, only until that worked once.
    pub fn request_home(&mut self, p: &EstParams) {
        if p.home_source != 1 && (p.home_every_arm || !self.home_taken) {
            self.home_wait = Some(self.h);
        }
    }

    /// Disarmed: stop waiting for a fix.
    pub fn cancel_home(&mut self) {
        self.home_wait = None;
    }

    /// One step (`estimator_step.m`). `mag`, `baro` and `gps` are the latest
    /// messages received, held between arrivals: a new sample is detected by
    /// `t_us` changing with `valid` set. `dt` is the step in seconds.
    pub fn step(
        &mut self,
        imu: &ImuSample,
        mag: &MagSample,
        baro: &BaroSample,
        gps: &GpsFix,
        p: &EstParams,
        dt: f32,
    ) -> (VehicleState, HomePosition) {
        let x = self;

        // New aiding samples
        let new_mag = mag.valid && mag.t_us != x.mag_us;
        if new_mag {
            x.mag_us = mag.t_us;
            x.mag_b = mag.field_b;
            x.mag_age = 0.0;
        } else {
            x.mag_age += dt;
        }
        let new_baro = baro.valid && baro.t_us != x.baro_us;
        if new_baro {
            if x.baro_us != NONE_US {
                x.baro_dt = (baro.t_us.saturating_sub(x.baro_us) as f64 * 1e-6) as f32;
            }
            x.baro_us = baro.t_us;
            x.baro_alt = baro_altitude(baro.pressure_pa, p);
            x.baro_age = 0.0;
        } else {
            x.baro_age += dt;
        }
        let new_gps = gps.valid && gps.fix_type >= 3 && gps.t_us != x.gps_us;
        if new_gps {
            if x.gps_us != NONE_US {
                x.gps_dt = (gps.t_us.saturating_sub(x.gps_us) as f64 * 1e-6) as f32;
            }
            x.gps_us = gps.t_us;
            x.gps_age = 0.0;
        } else {
            x.gps_age += dt;
        }

        // Home: from the parameters, or from the first good 3D fix until the
        // vehicle is armed
        if !x.home_ok {
            if p.home_source == 1 {
                x.home_ok = true;
                x.home_us = imu.t_us;
                x.home_lat = p.home_lat_rad;
                x.home_lon = p.home_lon_rad;
                x.home_alt = p.home_alt_m;
            } else if new_gps {
                x.home_ok = true;
                x.home_us = gps.t_us;
                x.home_lat = gps.lat_rad;
                x.home_lon = gps.lon_rad;
                x.home_alt = gps.alt_m;
            }
        }

        // Attitude
        let gyro = imu.gyro_b;
        let accel = imu.accel_b;
        if imu.clip_count > 0 {
            x.clip_hold = p.clip_hold_s;
            x.boost = p.boost_s;
            x.att_std += p.att_std_clip;
        } else {
            x.clip_hold = (x.clip_hold - dt).max(0.0);
        }
        if !x.att_ok {
            if imu.valid && x.mag_age < p.mag_timeout_s {
                x.q = attitude_init(accel, x.mag_b, p);
                x.att_ok = true;
                x.att_std = 2.0 * p.att_std_min;
            }
        } else {
            x.attitude_update(gyro, accel, p, dt);
        }
        let r = quat_to_dcm(x.q);
        let accel_n = add(mul_mv(&r, accel), [0.0, 0.0, p.g]);

        // GPS acceleration reference (used by the next attitude steps)
        x.gps_accel_ref(new_gps, gps.vel_n, gps.t_us, imu.t_us, accel_n, p, dt);

        // Vertical and horizontal
        x.vertical_update(-accel_n[2], new_baro, p, dt);
        let mut gps_p = [0.0f32; 2];
        let mut gps_v = [0.0f32; 2];
        let mut delay_s = 0.0f32;
        if new_gps && x.home_ok {
            let home = x.home_frame.get_or_insert_with(|| {
                NedFrame::new(x.home_lat, x.home_lon, x.home_alt as f64)
            });
            let pn = home.ned(gps.lat_rad, gps.lon_rad, gps.alt_m as f64);
            gps_p = [pn[0] as f32, pn[1] as f32];
            gps_v = [gps.vel_n[0], gps.vel_n[1]];
            delay_s = ((imu.t_us - gps.t_us.min(imu.t_us)) as f64 * 1e-6) as f32;
        }
        x.horizontal_update(
            [accel_n[0], accel_n[1]],
            new_gps && x.home_ok,
            gps_p,
            gps_v,
            delay_s,
            p,
            dt,
        );

        // Uncertainty, validity, landed detector
        let rate_b = sub(gyro, x.bias);
        let flags = x.status_update(rate_b, accel, new_gps, gps.h_acc_m, p, dt);

        // Home on arming: this fix. Everything below is relative to it from
        // here on; the filters don't notice.
        x.home_moved = None;
        if let (Some(arm_h), true) = (x.home_wait, new_gps && flags.pos_valid) {
            x.home_moved = Some([
                gps_p[0] - x.home_ne[0],
                gps_p[1] - x.home_ne[1],
                x.home_h - arm_h,
            ]);
            x.home_ne = gps_p;
            x.home_h = arm_h;
            x.home_us = gps.t_us;
            x.home_lat = gps.lat_rad;
            x.home_lon = gps.lon_rad;
            // The fix may have come after takeoff; home is on the ground.
            x.home_alt = gps.alt_m - (x.h - arm_h);
            x.home_wait = None;
            x.home_taken = true;
        }

        let vs = VehicleState {
            t_us: imu.t_us,
            q_nb: x.q,
            rate_b,
            ang_accel_b: [0.0; 3],
            accel_n,
            vel_n: [x.v_ne[0], x.v_ne[1], -x.vh],
            pos_n: [
                x.p_ne[0] - x.home_ne[0],
                x.p_ne[1] - x.home_ne[1],
                x.home_h - x.h,
            ],
            gyro_bias_b: x.bias,
            att_valid: flags.att_valid,
            vel_valid: flags.vel_valid,
            pos_valid: flags.pos_valid,
            alt_valid: flags.alt_valid,
            att_std_rad: x.att_std,
            pos_std_m: x.pos_std,
            on_ground: flags.on_ground,
        };
        let home = HomePosition {
            t_us: x.home_us,
            lat_rad: x.home_lat,
            lon_rad: x.home_lon,
            alt_m: x.home_alt,
            valid: x.home_ok,
        };
        (vs, home)
    }

    /// One Mahony step (`est_attitude_update.m`).
    #[allow(clippy::indexing_slicing)] // axis loops 0..3 / 0..4 over fixed-size arrays
    fn attitude_update(&mut self, gyro_b: V3, accel_b: V3, p: &EstParams, dt: f32) {
        let x = self;
        let g = p.g;
        let r = quat_to_dcm(x.q);

        let mut e_acc = [0.0f32; 3];
        let mut w_acc = 0.0f32;
        let nf = norm(accel_b);
        if p.acc_gps_comp
            && x.e_gps_age < p.acc_ref_max_age_s
            && x.a_gps_h > p.acc_ref_min_mps2
            && x.boost <= 0.0
        {
            // GPS reference (computed in N at the last fix).
            w_acc = 1.0;
            e_acc = mul_mtv(&r, x.e_gps_n);
        } else if nf > 0.1 * g {
            // Gravity reference: measured down (−f/|f|) against predicted
            // down (row 3 of R_NB).
            w_acc = 1.0;
            if p.acc_gating {
                w_acc = (1.0 - (nf - g).abs() / (p.acc_gate * g)).max(0.0);
            }
            let e_g = cross(div(neg(accel_b), nf), r[2]);
            if p.acc_err_gating && x.boost <= 0.0 {
                let s_lo = math::sin(p.acc_err_lo);
                let s_hi = math::sin(p.acc_err_hi);
                let mut w_err = ((s_hi - norm(e_g)) / (s_hi - s_lo)).max(0.0).min(1.0);
                if w_err < 1.0 {
                    x.acc_err_t += dt;
                } else {
                    x.acc_err_t = 0.0;
                }
                if x.acc_err_t > p.acc_err_hold_s {
                    w_err = 1.0;
                }
                w_acc *= w_err;
            }
            e_acc = scale(e_g, w_acc);
        }

        // Mag: heading only, from the horizontal projections in N.
        let mut e_mag = [0.0f32; 3];
        x.mag_ok = false;
        if x.mag_age < p.mag_timeout_s {
            let m_n = mul_mv(&r, x.mag_b);
            let rf = p.mag_ref_n;
            let nm = norm(m_n);
            let nr = norm(rf);
            if nm > 0.0
                && (nm - nr).abs() <= p.mag_norm_gate * nr
                && (math::asin(m_n[2] / nm) - math::asin(rf[2] / nr)).abs() <= p.mag_dip_gate
            {
                let mh = [m_n[0], m_n[1], 0.0];
                let rh = [rf[0], rf[1], 0.0];
                e_mag = mul_mtv(&r, cross(div(mh, norm(mh)), div(rh, norm(rh))));
                x.mag_ok = true;
            }
        }

        let mut kp = p.kp_acc;
        if x.boost > 0.0 {
            kp = p.boost_kp;
            x.boost = (x.boost - dt).max(0.0);
        }
        let w = add(add(sub(gyro_b, x.bias), scale(e_acc, kp)), scale(e_mag, p.kp_mag));
        // Anti-windup: a large error is attitude error, not bias.
        let e = add(e_acc, e_mag);
        if norm(e) < p.ki_err_max {
            for i in 0..3 {
                x.bias[i] = (x.bias[i] - p.ki * e[i] * dt).max(-p.bias_max).min(p.bias_max);
            }
        }
        let dq = math::qmul(x.q, [0.0, w[0], w[1], w[2]]);
        for i in 0..4 {
            x.q[i] += 0.5 * dq[i] * dt;
        }
        x.q = math::qnormalize(x.q);

        // Tilt uncertainty: shrinks towards att_std_min with accel aiding,
        // grows without (w_acc = 0).
        x.att_std = x.att_std + p.att_std_growth * dt * (1.0 - w_acc)
            - (x.att_std - p.att_std_min) * w_acc * dt / p.att_std_tau;
    }

    /// GPS acceleration reference (`est_gps_accel_ref.m`).
    #[allow(clippy::too_many_arguments)]
    fn gps_accel_ref(
        &mut self,
        new_gps: bool,
        gps_vel_n: V3,
        gps_t_us: TimeUs,
        imu_t_us: TimeUs,
        accel_n: V3,
        p: &EstParams,
        dt: f32,
    ) {
        let x = self;
        let nb = VINS_BUF as i64;
        x.v_ins = add(x.v_ins, scale(accel_n, dt));
        x.vins_k = x.vins_k.wrapping_add(1);
        if x.vins_k.is_multiple_of(10) {
            *ring_mut(&mut x.vins_buf, (x.vins_k / 10) as i64) = x.v_ins;
        }
        x.e_gps_age += dt;
        if !new_gps {
            return;
        }
        x.g_k = x.g_k.wrapping_add(1);
        *ring_mut(&mut x.gv_hist, x.g_k as i64) = gps_vel_n;
        *ring_mut(&mut x.gt_hist, x.g_k as i64) = gps_t_us;
        let w = p.acc_ref_fixes as u32;
        if x.g_k <= w {
            return;
        }
        let j = (x.g_k - w) as i64;
        let t_j = *ring(&x.gt_hist, j);
        let v_j = *ring(&x.gv_hist, j);
        let tick = (x.vins_k / 10) as i64; // newest stored 10 ms tick
        let back_k = round_half_away((imu_t_us - gps_t_us.min(imu_t_us)) as f64 * 1e-4) as i64;
        let back_j = round_half_away((imu_t_us - t_j.min(imu_t_us)) as f64 * 1e-4) as i64;
        if back_j >= nb - 1 {
            return; // window older than the buffer
        }
        let vins_k = *ring(&x.vins_buf, tick - back_k);
        let vins_j = *ring(&x.vins_buf, tick - back_j);
        let t = (gps_t_us.saturating_sub(t_j) as f64 * 1e-6) as f32;
        let g_t = [0.0, 0.0, p.g * t];
        let f_true = sub(sub(gps_vel_n, v_j), g_t);
        let f_meas = sub(sub(vins_k, vins_j), g_t);
        x.e_gps_n = cross(div(f_meas, norm(f_meas)), div(f_true, norm(f_true)));
        x.e_gps_age = 0.0;
        let dh = [gps_vel_n[0] - v_j[0], gps_vel_n[1] - v_j[1]];
        x.a_gps_h = math::sqrt(dh[0] * dh[0] + dh[1] * dh[1]) / t;
    }

    /// Baro + accel altitude (`est_vertical_update.m`).
    fn vertical_update(&mut self, a_up: f32, new_baro: bool, p: &EstParams, dt: f32) {
        let x = self;
        if !x.alt_ok {
            if x.baro_age < p.baro_timeout_s {
                x.baro_off = x.baro_alt;
                x.h = 0.0;
                x.vh = 0.0;
                x.ab = 0.0;
                x.alt_ok = true;
            }
            return;
        }
        x.h += x.vh * dt;
        x.vh += (a_up - x.ab) * dt;
        if new_baro && x.baro_dt > 0.0 {
            let w = p.alt_omega;
            let db = x.baro_dt;
            let e = (x.baro_alt - x.baro_off) - x.h;
            x.h += 3.0 * w * e * db;
            x.vh += 3.0 * (w * w) * e * db;
            x.ab -= (w * w * w) * e * db;
        }
    }

    /// GPS + accel N/E with latency compensation (`est_horizontal_update.m`).
    #[allow(clippy::too_many_arguments)]
    #[allow(clippy::indexing_slicing)] // axis loops 0..2 over fixed-size arrays
    fn horizontal_update(
        &mut self,
        a_ne: [f32; 2],
        new_gps: bool,
        gps_p: [f32; 2],
        gps_v: [f32; 2],
        delay_s: f32,
        p: &EstParams,
        dt: f32,
    ) {
        let x = self;
        if x.hor_ok {
            for i in 0..2 {
                x.p_ne[i] = x.p_ne[i] + x.v_ne[i] * dt + 0.5 * a_ne[i] * (dt * dt);
                x.v_ne[i] += a_ne[i] * dt;
            }
        }
        if new_gps {
            if !x.hor_ok {
                x.p_ne = gps_p;
                x.v_ne = gps_v;
                x.hor_ok = true;
                x.buf = [[x.p_ne[0], x.p_ne[1], x.v_ne[0], x.v_ne[1]]; HOR_BUF];
            } else {
                // Slot buf_k holds the state one step ago, so the state j
                // steps ago is in slot buf_k − j + 1.
                let mut steps: i32 = 0;
                if p.gps_delay_comp && delay_s <= p.gps_max_delay_s {
                    steps = (round_half_away((delay_s / dt) as f64) as i32).min(HOR_BUF as i32 - 1);
                }
                let mut past = [x.p_ne[0], x.p_ne[1], x.v_ne[0], x.v_ne[1]];
                if steps > 0 {
                    past = *ring(&x.buf, x.buf_k as i64 - i64::from(steps) + 1);
                }
                let kp = x.gps_dt / p.hor_tau_p;
                let kv = x.gps_dt / p.hor_tau_v;
                let dp = [kp * (gps_p[0] - past[0]), kp * (gps_p[1] - past[1])];
                let dv = [kv * (gps_v[0] - past[2]), kv * (gps_v[1] - past[3])];
                // `steps` is an i32 because the FPU converts it to f32 itself;
                // from an i64 that is a slow library call per slot.
                for j in 1..=steps {
                    let age = (steps - j) as f32 * dt;
                    let b = ring_mut(&mut x.buf, x.buf_k as i64 - i64::from(j) + 1);
                    b[0] += dp[0] + dv[0] * age;
                    b[1] += dp[1] + dv[1] * age;
                    b[2] += dv[0];
                    b[3] += dv[1];
                }
                for i in 0..2 {
                    x.p_ne[i] = x.p_ne[i] + dp[i] + dv[i] * steps as f32 * dt;
                    x.v_ne[i] += dv[i];
                }
            }
        }
        x.buf_k = x.buf_k.wrapping_add(1);
        *ring_mut(&mut x.buf, x.buf_k as i64) =
            [x.p_ne[0], x.p_ne[1], x.v_ne[0], x.v_ne[1]];
    }

    /// Uncertainty, validity flags, landed detector (`est_status_update.m`).
    #[allow(clippy::indexing_slicing)] // axis loop 0..2 over fixed-size arrays
    fn status_update(
        &mut self,
        rate_b: V3,
        accel_b: V3,
        new_gps: bool,
        gps_h_acc: f32,
        p: &EstParams,
        dt: f32,
    ) -> EstFlags {
        let x = self;
        if new_gps {
            let s = gps_h_acc / math::sqrt(2.0);
            x.pos_std[0] = s;
            x.pos_std[1] = s;
        } else {
            for i in 0..2 {
                x.pos_std[i] += p.pos_std_acc * x.gps_age * dt;
            }
        }
        if x.baro_age < p.baro_timeout_s {
            x.pos_std[2] = p.alt_std;
        } else {
            x.pos_std[2] += p.alt_std_growth * dt;
        }
        for v in x.pos_std.iter_mut() {
            *v = v.min(1e4);
        }

        let flags = EstFlags {
            att_valid: x.att_ok && x.att_std < p.att_std_max && x.clip_hold <= 0.0,
            vel_valid: x.hor_ok && x.gps_age < p.gps_vel_timeout_s,
            pos_valid: x.hor_ok
                && x.gps_age < p.gps_pos_timeout_s
                && x.pos_std[0].max(x.pos_std[1]) < p.pos_std_max,
            alt_valid: x.alt_ok && x.baro_age < p.baro_timeout_s,
            on_ground: false,
        };

        let max_rate = rate_b[0].abs().max(rate_b[1].abs()).max(rate_b[2].abs());
        let still = (norm(accel_b) - p.g).abs() < p.og_acc_tol
            && max_rate < p.og_rate_tol
            && x.vh.abs() < p.og_vz_tol
            && x.h - x.home_h < p.og_alt_tol;
        if still {
            x.og_timer = (x.og_timer + dt).min(p.og_time_s);
        } else {
            x.og_timer = 0.0;
        }
        EstFlags {
            on_ground: x.og_timer >= p.og_time_s,
            ..flags
        }
    }
}

/// Attitude from one accel and one mag sample, at rest
/// (`est_attitude_init.m`).
fn attitude_init(f: V3, mag_b: V3, p: &EstParams) -> Quat {
    let roll = math::atan2(-f[1], -f[2]);
    let pitch = math::atan2(f[0], math::sqrt(f[1] * f[1] + f[2] * f[2]));
    let r_level = quat_to_dcm(math::euler_to_quat(roll, pitch, 0.0));
    let m = mul_mv(&r_level, mag_b);
    let rf = p.mag_ref_n;
    let yaw = math::atan2(rf[1], rf[0]) - math::atan2(m[1], m[0]);
    math::euler_to_quat(roll, pitch, yaw)
}

/// ISA pressure altitude, m (`baro_altitude.m`).
pub fn baro_altitude(pressure_pa: f32, p: &EstParams) -> f32 {
    // Sensitive: 1 ulp of the power is ~3 mm of altitude, and MATLAB's
    // single `^` and libm's `powf` differ by 1 ulp on some pressures, so the
    // vertical channel matches the model to ~1e-3, not to single precision
    // (tests/estimator_vectors.rs, TOL_VERT).
    p.isa_t0 / p.isa_lapse * (1.0 - math::powf(pressure_pa / p.isa_p0, p.isa_lapse * p.isa_r / p.g))
}

/// MATLAB `round`: halves away from zero.
fn round_half_away(v: f64) -> f64 {
    libm::round(v)
}
