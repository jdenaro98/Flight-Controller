//! Attitude controller (FW-3 WP4): the Rust port of Simulink model 7,
//! `fsw_attitude_ctrl` (`models/fsw/att_ctrl_step.m`). 500 Hz.
//!
//! Tilt first, yaw second (Brescianini, Hehn and D'Andrea, 2013): `q_red`
//! is the shortest rotation taking the body z-axis onto the setpoint's, so
//! `q_red ⊗ q_nb` has the right tilt and the current heading. Only a
//! fraction `yaw_w = kp[2]/kp[0]` of the remaining yaw is added back and the
//! yaw gain is divided by `yaw_w`, so small errors see exactly `kp` per axis
//! while a big yaw error no longer bends the tilt path. Then
//! `rate_b_sp = k·2·vec(q_e) + yaw_rate_ff·(N down in B)`, clamped per axis.

use crate::math::{self, cross, qconj, qmul, quat_to_dcm, Quat};
use fc_msgs::control::flags;
use fc_msgs::{AttCtrlStatus, AttitudeSetpoint, FlightMode, RateSetpoint, VehicleState};
use fc_params::AttParams;

/// The controller's only state is its non-finite input count.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AttCtrl {
    pub nonfinite_count: u32,
}

fn dot4(a: Quat, b: Quat) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
}

/// Fraction of the yaw error kept after the tilt correction.
fn yaw_weight(kp: [f32; 3]) -> f32 {
    (kp[2] / kp[0].max(1e-6)).max(0.0).min(1.0)
}

impl AttCtrl {
    pub const fn new() -> Self {
        Self { nonfinite_count: 0 }
    }

    /// One step (`att_ctrl_step.m`).
    #[allow(clippy::indexing_slicing)] // axis loops 0..3 / 0..4 over fixed-size arrays
    pub fn step(
        &mut self,
        sp: &AttitudeSetpoint,
        vs: &VehicleState,
        mode: &FlightMode,
        p: &AttParams,
    ) -> (RateSetpoint, AttCtrlStatus) {
        let mut out = RateSetpoint {
            t_us: vs.t_us,
            rate_b_sp: [0.0; 3],
            thrust: sp.thrust,
        };
        let mut status = AttCtrlStatus {
            t_us: vs.t_us,
            nonfinite_count: self.nonfinite_count,
            ..Default::default()
        };

        // Gate: disarmed or disabled -> zero rate (thrust passes through).
        if !(mode.armed && mode.has(flags::ATT_CTRL)) {
            return (out, status);
        }

        // Guard: a non-finite input skips the step.
        let mut q = vs.q_nb;
        let mut q_sp = sp.q_nb_sp;
        let yaw_ff = sp.yaw_rate_ff;
        if !out.thrust.is_finite() {
            out.thrust = 0.0;
        }
        let nq = math::sqrt(dot4(q, q));
        let nq_sp = math::sqrt(dot4(q_sp, q_sp));
        let finite = q.iter().chain(q_sp.iter()).all(|v| v.is_finite()) && yaw_ff.is_finite();
        // `!(x >= 0.5)` also catches a NaN norm, like MATLAB's `nq < 0.5`
        // after the isfinite check.
        if !finite || nq < 0.5 || nq_sp < 0.5 {
            self.nonfinite_count += 1;
            status.nonfinite_count = self.nonfinite_count;
            return (out, status);
        }
        for i in 0..4 {
            q[i] /= nq;
            q_sp[i] /= nq_sp;
        }
        status.active = true;

        // Reduced attitude: align the thrust axis first.
        let r = quat_to_dcm(q);
        let r_sp = quat_to_dcm(q_sp);
        let ez = [r[0][2], r[1][2], r[2][2]];
        let ez_sp = [r_sp[0][2], r_sp[1][2], r_sp[2][2]];
        let cz = math::dot(ez, ez_sp);
        let yaw_w = yaw_weight(p.kp);
        let q_d = if cz < -0.9999 {
            // 180° tilt error: no unique shortest axis; go to the setpoint.
            q_sp
        } else {
            let cr = cross(ez, ez_sp);
            let mut q_red = [1.0 + cz, cr[0], cr[1], cr[2]];
            let n = math::sqrt(dot4(q_red, q_red));
            for v in q_red.iter_mut() {
                *v /= n;
            }
            let q_d_red = qmul(q_red, q);
            let mut q_mix = qmul(qconj(q_d_red), q_sp);
            if q_mix[0] < 0.0 {
                q_mix = q_mix.map(|v| -v);
            }
            let half_psi = math::atan2(q_mix[3], q_mix[0]);
            qmul(
                q_d_red,
                [math::cos(yaw_w * half_psi), 0.0, 0.0, math::sin(yaw_w * half_psi)],
            )
        };

        // Error and P law.
        let mut q_e = qmul(qconj(q), q_d);
        if q_e[0] < 0.0 {
            q_e = q_e.map(|v| -v);
        }
        let err = [2.0 * q_e[1], 2.0 * q_e[2], 2.0 * q_e[3]];
        let mut k = p.kp;
        if yaw_w > 1e-4 {
            k[2] /= yaw_w;
        }
        for i in 0..3 {
            let w = k[i] * err[i] + yaw_ff * r[2][i];
            let lim = p.rate_limit[i];
            out.rate_b_sp[i] = w.max(-lim).min(lim);
            status.limited[i] = w.abs() > lim;
        }
        status.err_b = err;
        (out, status)
    }
}
