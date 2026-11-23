//! Position/velocity controller (FW-3 WP4): the Rust port of Simulink model
//! 8, `fsw_pos_ctrl` (`models/fsw/pos_ctrl_step.m`). 50 Hz.
//!
//! Per N axis: a finite `pos_n` setpoint is position control,
//! `vel_sp = kp·e_p + vel_n` (feed-forward, NaN = 0); a NaN `pos_n` makes
//! `vel_n` the setpoint. `vel_sp` is clamped (horizontal by norm, separate
//! climb/descent limits), then `acc_sp = vel_kp·e_v + I + accel_n − vel_kd·
//! LPF(measured accel_n)`. The specific force `f = acc_sp − [0, 0, g]` is
//! limited vertical first (collective within thrust_min..max), then its
//! horizontal part shrinks to the tilt and total-thrust limits. The thrust
//! axis is `−f/|f|`, the heading `yaw_rad` (or the held/integrated heading
//! while it is NaN), and the collective `hover_thrust·|f|/g`.

use crate::math::{self, cross, quat_to_dcm, Quat, M3, V3};
use fc_msgs::control::flags;
use fc_msgs::{AttitudeSetpoint, FlightMode, PosCtrlStatus, PositionSetpoint, VehicleState};
use fc_params::PosParams;

const G: f32 = 9.80665;

/// Controller state (`pos_ctrl_state_init.m`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PosCtrl {
    pub initialized: bool,
    /// Velocity integrator, m/s², N.
    pub integ: V3,
    /// Filtered `VehicleState.accel_n` (D-term).
    pub acc_f: V3,
    /// Held/integrated heading while `yaw_rad` is NaN, rad.
    pub yaw_hold: f32,
    pub yaw_holding: bool,
    pub nonfinite_count: u32,
}

/// Level attitude at heading `psi`.
fn yaw_quat(psi: f32) -> Quat {
    [math::cos(psi / 2.0), 0.0, 0.0, math::sin(psi / 2.0)]
}

impl PosCtrl {
    pub const fn new() -> Self {
        Self {
            initialized: false,
            integ: [0.0; 3],
            acc_f: [0.0; 3],
            yaw_hold: 0.0,
            yaw_holding: false,
            nonfinite_count: 0,
        }
    }

    /// One step (`pos_ctrl_step.m`). `dt` in s.
    #[allow(clippy::indexing_slicing)] // axis loops 0..3 over fixed-size arrays
    pub fn step(
        &mut self,
        sp: &PositionSetpoint,
        vs: &VehicleState,
        mode: &FlightMode,
        p: &PosParams,
        dt: f32,
    ) -> (AttitudeSetpoint, PosCtrlStatus) {
        // Hover collective: mode logic's estimate if usable, else the parameter.
        let mut hover = sp.hover_thrust;
        if !(hover.is_finite() && hover >= p.thrust_min && hover <= p.thrust_max) {
            hover = p.hover_thrust;
        }

        let mut status = PosCtrlStatus {
            t_us: vs.t_us,
            integ: self.integ,
            nonfinite_count: self.nonfinite_count,
            ..Default::default()
        };

        let q = vs.q_nb;
        let nq = math::qnorm(q);
        let mut psi = 0.0f32;
        let r: M3 = if q.iter().all(|v| v.is_finite()) && nq > 0.5 {
            let r = quat_to_dcm([q[0] / nq, q[1] / nq, q[2] / nq, q[3] / nq]);
            psi = math::atan2(r[1][0], r[0][0]);
            r
        } else {
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        };

        // Neutral output: level at the current heading, zero collective.
        let mut out = AttitudeSetpoint {
            t_us: vs.t_us,
            q_nb_sp: yaw_quat(psi),
            yaw_rate_ff: 0.0,
            thrust: 0.0,
        };

        // Gate: disarmed or velocity control disabled -> reset.
        if !(mode.armed && mode.has(flags::VEL_CTRL)) {
            *self = PosCtrl {
                nonfinite_count: self.nonfinite_count,
                ..PosCtrl::new()
            };
            return (out, status);
        }
        let pos_enabled = mode.has(flags::POS_CTRL);
        let freeze_all = mode.has(flags::INTEGRATORS_FROZEN);

        // Guard: a non-finite input skips the step (level, hover collective).
        let p_sp = sp.pos_n;
        let v_sp_in = sp.vel_n;
        let mut a_ff = sp.accel_n;
        let yaw_in = sp.yaw_rad;
        let mut yaw_rate = sp.yaw_rate;
        let pm = vs.pos_n;
        let v = vs.vel_n;
        let a_meas = vs.accel_n;
        let sp_inf = p_sp
            .iter()
            .chain(v_sp_in.iter())
            .chain(a_ff.iter())
            .chain([yaw_in, yaw_rate].iter())
            .any(|x| x.is_infinite());
        let both_nan = (0..3).any(|i| p_sp[i].is_nan() && v_sp_in[i].is_nan());
        let state_bad = !q
            .iter()
            .chain(pm.iter())
            .chain(v.iter())
            .chain(a_meas.iter())
            .all(|x| x.is_finite());
        if sp_inf || both_nan || state_bad || !(nq > 0.5) {
            self.nonfinite_count += 1;
            status.nonfinite_count = self.nonfinite_count;
            if self.yaw_holding {
                out.q_nb_sp = yaw_quat(self.yaw_hold);
            }
            out.thrust = hover;
            return (out, status);
        }
        for a in a_ff.iter_mut() {
            if a.is_nan() {
                *a = 0.0;
            }
        }
        if yaw_rate.is_nan() {
            yaw_rate = 0.0;
        }
        status.active = true;

        // First enabled step: seed the filter and the heading hold.
        if !self.initialized {
            self.initialized = true;
            self.integ = [0.0; 3];
            self.acc_f = a_meas;
            self.yaw_holding = false;
        }

        // Position -> velocity setpoint.
        let pos_ok = [vs.pos_valid, vs.pos_valid, vs.alt_valid];
        let vel_ok = [vs.vel_valid, vs.vel_valid, true]; // vel_n[2] is baro + accel
        let mut pos_ctrl = [false; 3];
        let mut v_sp = [0.0f32; 3];
        for i in 0..3 {
            pos_ctrl[i] = pos_enabled && !p_sp[i].is_nan() && pos_ok[i];
            status.degraded[i] = (pos_enabled && !p_sp[i].is_nan() && !pos_ok[i]) || !vel_ok[i];
            let v_ff = if v_sp_in[i].is_nan() { 0.0 } else { v_sp_in[i] };
            v_sp[i] = if pos_ctrl[i] {
                p.kp[i] * (p_sp[i] - pm[i]) + v_ff
            } else {
                v_ff
            };
        }
        let v_raw = v_sp;
        let vxy = math::sqrt(v_sp[0] * v_sp[0] + v_sp[1] * v_sp[1]);
        if vxy > p.vel_max_xy {
            let k = p.vel_max_xy / vxy;
            v_sp[0] *= k;
            v_sp[1] *= k;
        }
        v_sp[2] = v_sp[2].max(-p.vel_max_up).min(p.vel_max_down);
        for i in 0..3 {
            status.vel_limited[i] = v_sp[i] != v_raw[i];
        }

        // Velocity PID -> acceleration setpoint.
        let mut e = [0.0f32; 3];
        let alpha = dt / (dt + 1.0 / (2.0 * core::f32::consts::PI * p.vel_d_lpf_hz));
        let mut u = [0.0f32; 3];
        for i in 0..3 {
            e[i] = if vel_ok[i] { v_sp[i] - v[i] } else { 0.0 };
            self.acc_f[i] += alpha * (a_meas[i] - self.acc_f[i]);
            u[i] = p.vel_kp[i] * e[i] + self.integ[i] + a_ff[i] - p.vel_kd[i] * self.acc_f[i];
            if !vel_ok[i] {
                u[i] = a_ff[i]; // no horizontal velocity: feed-forward only
            }
        }

        // Limits: vertical first, then horizontal (tilt, total thrust).
        let mut u_lim = u;
        let axy = math::sqrt(u[0] * u[0] + u[1] * u[1]);
        if axy > p.acc_max_xy {
            let k = p.acc_max_xy / axy;
            u_lim[0] = u[0] * k;
            u_lim[1] = u[1] * k;
        }
        let mut f = [u_lim[0], u_lim[1], u_lim[2] - G];
        let f_min = G * p.thrust_min / hover;
        let f_max = G * p.thrust_max / hover;
        f[2] = -((-f[2]).max(f_min).min(f_max));
        let fxy = math::sqrt(f[0] * f[0] + f[1] * f[1]);
        let fxy_max = (-f[2] * math::tan(p.tilt_max))
            .min(math::sqrt((f_max * f_max - f[2] * f[2]).max(0.0)));
        if fxy > fxy_max {
            let k = fxy_max / fxy;
            f[0] *= k;
            f[1] *= k;
        }
        let u_lim = [f[0], f[1], f[2] + G];
        let mut excess = [0.0f32; 3];
        for i in 0..3 {
            excess[i] = u[i] - u_lim[i];
            status.acc_limited[i] = excess[i].abs() > 1e-6 * u[i].abs().max(1.0);
        }

        // Integrator with anti-windup.
        let mut frozen = [false; 3];
        for i in 0..3 {
            frozen[i] = freeze_all
                || !vel_ok[i]
                || (p.vel_aw > 0.0 && status.acc_limited[i] && e[i] * excess[i] > 0.0);
            if !frozen[i] {
                self.integ[i] = (self.integ[i] + p.vel_ki[i] * e[i] * dt)
                    .max(-p.vel_i_limit[i])
                    .min(p.vel_i_limit[i]);
            }
        }

        // Heading.
        let yaw_sp = if yaw_in.is_finite() {
            self.yaw_holding = false;
            yaw_in
        } else {
            if !self.yaw_holding {
                self.yaw_hold = psi; // latch the current heading
                self.yaw_holding = true;
            }
            self.yaw_hold = math::wrap_pi(self.yaw_hold + yaw_rate * dt);
            self.yaw_hold
        };

        // Attitude and collective from the specific force.
        let fn_ = math::norm(f);
        let zb = [-f[0] / fn_, -f[1] / fn_, -f[2] / fn_];
        let yc = [-math::sin(yaw_sp), math::cos(yaw_sp), 0.0];
        let mut xb = cross(yc, zb);
        let nx = math::norm(xb);
        let yb;
        if nx < 1e-3 {
            // Thrust axis along yc (90° roll, past tilt_max): use the x-axis.
            let y = cross(zb, [math::cos(yaw_sp), math::sin(yaw_sp), 0.0]);
            let ny = math::norm(y);
            yb = [y[0] / ny, y[1] / ny, y[2] / ny];
            xb = cross(yb, zb);
        } else {
            xb = [xb[0] / nx, xb[1] / nx, xb[2] / nx];
            yb = cross(zb, xb);
        }
        // Columns are the body axes in N.
        let rd: M3 = [
            [xb[0], yb[0], zb[0]],
            [xb[1], yb[1], zb[1]],
            [xb[2], yb[2], zb[2]],
        ];
        out.q_nb_sp = dcm_to_quat(&rd);
        out.yaw_rate_ff = yaw_rate;
        let mut thrust = hover * fn_ / G;
        if p.thrust_proj > 0.0 {
            let c = zb[0] * r[0][2] + zb[1] * r[1][2] + zb[2] * r[2][2];
            thrust *= c.max(0.0);
        }
        out.thrust = thrust.max(p.thrust_min).min(p.thrust_max);

        status.vel_sp = v_sp;
        status.acc_sp = u_lim;
        status.integ = self.integ;
        status.pos_ctrl = pos_ctrl;
        status.frozen = frozen;
        status.tilt_rad = math::acos(zb[2].max(-1.0).min(1.0));
        (out, status)
    }
}

/// Rotation matrix (N←B) to a unit quaternion, scalar first and ≥ 0
/// (Shepperd's method, `dcmToQuat` in `pos_ctrl_step.m`).
pub fn dcm_to_quat(r: &M3) -> Quat {
    let tr = r[0][0] + r[1][1] + r[2][2];
    let d = [tr, r[0][0], r[1][1], r[2][2]];
    // MATLAB max: the first index of the largest.
    let (mut k, mut d_k) = (0, d[0]);
    for (i, &d_i) in d.iter().enumerate().skip(1) {
        if d_i > d_k {
            (k, d_k) = (i, d_i);
        }
    }
    let mut q = match k {
        0 => {
            let w = math::sqrt(1.0 + tr) / 2.0;
            [
                w,
                (r[2][1] - r[1][2]) / (4.0 * w),
                (r[0][2] - r[2][0]) / (4.0 * w),
                (r[1][0] - r[0][1]) / (4.0 * w),
            ]
        }
        1 => {
            let x = math::sqrt(1.0 + 2.0 * r[0][0] - tr) / 2.0;
            [
                (r[2][1] - r[1][2]) / (4.0 * x),
                x,
                (r[0][1] + r[1][0]) / (4.0 * x),
                (r[0][2] + r[2][0]) / (4.0 * x),
            ]
        }
        2 => {
            let y = math::sqrt(1.0 + 2.0 * r[1][1] - tr) / 2.0;
            [
                (r[0][2] - r[2][0]) / (4.0 * y),
                (r[0][1] + r[1][0]) / (4.0 * y),
                y,
                (r[1][2] + r[2][1]) / (4.0 * y),
            ]
        }
        _ => {
            let z = math::sqrt(1.0 + 2.0 * r[2][2] - tr) / 2.0;
            [
                (r[1][0] - r[0][1]) / (4.0 * z),
                (r[0][2] + r[2][0]) / (4.0 * z),
                (r[1][2] + r[2][1]) / (4.0 * z),
                z,
            ]
        }
    };
    if q[0] < 0.0 {
        q = q.map(|v| -v);
    }
    math::qnormalize(q)
}
