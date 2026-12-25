//! Body-rate controller (FW-3 WP3): the Rust port of Simulink model 6,
//! `fsw_rate_ctrl` (`models/fsw/rate_ctrl_step.m`).
//!
//! Per axis `u = kp·e + I − kd·d(rate)/dt + kff·d(sp)/dt`, clamped to ±1,
//! with `e = sp − rate`. D acts on the measured rate (no kick on a setpoint
//! step); both derivatives pass a first-order low-pass. The FF term is
//! clamped to `±ff_max` while the attitude loop drives the setpoint
//! (`flags` bit1). The integrator holds `ki·e·dt` sums, is clamped to
//! `±i_limit`, and is frozen on an axis that allocation reported saturated
//! while the error pushes further into it, or on every axis while
//! `flags` bit4 (on the ground) is set.

use fc_msgs::control::flags;
use fc_msgs::{AllocationStatus, FlightMode, RateCtrlStatus, RateSetpoint, TorqueThrustDemand, VehicleState};
use fc_params::RateParams;

/// Controller state (`rate_ctrl_state_init.m`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RateCtrl {
    /// `rate_prev`/`sp_prev` seeded from the inputs.
    pub initialized: bool,
    pub integ: [f32; 3],
    pub rate_prev: [f32; 3],
    pub d_f: [f32; 3],
    pub sp_prev: [f32; 3],
    pub ff_f: [f32; 3],
    /// Last unclamped output (anti-windup direction).
    pub u_prev: [f32; 3],
    pub nonfinite_count: u32,
}

impl RateCtrl {
    pub const fn new() -> Self {
        Self {
            initialized: false,
            integ: [0.0; 3],
            rate_prev: [0.0; 3],
            d_f: [0.0; 3],
            sp_prev: [0.0; 3],
            ff_f: [0.0; 3],
            u_prev: [0.0; 3],
            nonfinite_count: 0,
        }
    }

    /// One step (`rate_ctrl_step.m`). `alloc` is the previous step's
    /// allocation result. `dt` in s.
    #[allow(clippy::indexing_slicing)] // axis loop 0..3 over fixed-size arrays
    pub fn step(
        &mut self,
        sp: &RateSetpoint,
        vs: &VehicleState,
        mode: &FlightMode,
        alloc: &AllocationStatus,
        p: &RateParams,
        dt: f32,
    ) -> (TorqueThrustDemand, RateCtrlStatus) {
        let mut out = TorqueThrustDemand {
            t_us: vs.t_us,
            torque_b: [0.0; 3],
            thrust: sp.thrust,
        };
        let mut status = RateCtrlStatus {
            t_us: vs.t_us,
            nonfinite_count: self.nonfinite_count,
            ..Default::default()
        };

        // Gate: disarmed or disabled -> reset, zero torque, thrust passes.
        if !(mode.armed && mode.has(flags::RATE_CTRL)) {
            *self = RateCtrl {
                nonfinite_count: status.nonfinite_count,
                ..RateCtrl::new()
            };
            return (out, status);
        }

        // Guard: a non-finite input skips the step, state untouched.
        let w = vs.rate_b;
        let w_sp = sp.rate_b_sp;
        if !w.iter().chain(w_sp.iter()).all(|v| v.is_finite()) {
            self.nonfinite_count += 1;
            status.nonfinite_count = self.nonfinite_count;
            if !out.thrust.is_finite() {
                out.thrust = 0.0;
            }
            return (out, status);
        }
        if !out.thrust.is_finite() {
            out.thrust = 0.0;
        }
        status.active = true;

        if !self.initialized {
            // First step after a reset: no derivative history, no kick.
            self.rate_prev = w;
            self.sp_prev = w_sp;
            self.initialized = true;
        }

        let two_pi = core::f32::consts::TAU;
        let wd = two_pi * p.dterm_lpf_hz * dt;
        let wf = two_pi * p.ff_lpf_hz * dt;
        let freeze_all = mode.has(flags::INTEGRATORS_FROZEN);
        let clamp_ff = mode.has(flags::ATT_CTRL);
        let mut u = [0.0f32; 3];
        for k in 0..3 {
            let e = w_sp[k] - w[k];
            let pk = p.kp[k] * e;

            self.d_f[k] += wd / (1.0 + wd) * ((w[k] - self.rate_prev[k]) / dt - self.d_f[k]);
            let dk = -p.kd[k] * self.d_f[k];

            self.ff_f[k] += wf / (1.0 + wf) * ((w_sp[k] - self.sp_prev[k]) / dt - self.ff_f[k]);
            let mut ffk = p.kff[k] * self.ff_f[k];
            if clamp_ff {
                ffk = ffk.max(-p.ff_max).min(p.ff_max);
            }

            let pushing = alloc.saturated[k] && e * self.u_prev[k] > 0.0;
            let frozen = freeze_all || pushing;
            if !frozen {
                self.integ[k] = (self.integ[k] + p.ki[k] * e * dt)
                    .max(-p.i_limit[k])
                    .min(p.i_limit[k]);
            }

            u[k] = pk + self.integ[k] + dk + ffk;
            status.p[k] = pk;
            status.d[k] = dk;
            status.ff[k] = ffk;
            status.frozen[k] = frozen;
            status.clamped[k] = u[k].abs() > 1.0;
            out.torque_b[k] = u[k].max(-1.0).min(1.0);
        }
        self.u_prev = u;
        self.rate_prev = w;
        self.sp_prev = w_sp;
        status.i = self.integ;
        (out, status)
    }
}
