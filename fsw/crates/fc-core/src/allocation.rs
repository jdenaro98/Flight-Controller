//! Control allocation (FW-3 WP3): the Rust port of Simulink model 9,
//! `fsw_allocation` (`models/fsw/alloc_init.m`, `alloc_step.m`).
//!
//! [`Mixer::new`] builds the normalized effectiveness matrix `B` and its
//! pseudo-inverse `M` from the frame geometry (no hard-coded mixer: the same
//! code serves quad-X, hex-X, ...). [`Allocation::step`] turns a
//! torque/thrust demand into motor commands with roll/pitch-priority
//! desaturation and airmode, then inverts the thrust curve. See the `.m`
//! files for the derivation; this follows them line by line.

use fc_msgs::actuators::MAX_MOTORS;
use fc_msgs::control::flags;
use fc_msgs::{ActuatorCommand, AllocLog, AllocationStatus, FlightMode, TorqueThrustDemand};
use fc_params::AllocParams;

const N: usize = MAX_MOTORS;

/// Derived from the geometry at boot or on a parameter change.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mixer {
    /// 4×8 normalized effectiveness: `[thrust; roll; pitch; yaw]` per unit
    /// of each motor's thrust_norm.
    pub b: [[f32; N]; 4],
    /// 8×4 mixer, `Bᵀ(BBᵀ)⁻¹`. Column 0 is the pure-collective direction.
    pub m: [[f32; 4]; N],
    /// thrust_norm at command 0 (idle, on the thrust curve).
    pub tn_min: f32,
}

/// Why a geometry gives no usable mixer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MixerError {
    /// Fewer than 4 motors, no net thrust, or no authority on an axis.
    Degenerate,
    /// `BBᵀ` is (nearly) singular.
    RankDeficient,
    /// A motor would lose thrust when the collective rises.
    NegativeCollective,
}

impl Mixer {
    /// `alloc_init.m`. An error means the caller must not fly.
    #[allow(clippy::indexing_slicing)] // motor loops 0..n, n <= N, and 0..4 over fixed-size arrays
    pub fn new(p: &AllocParams) -> Result<Mixer, MixerError> {
        let n = (p.num_motors as usize).min(N);
        let e = p.thrust_expo;
        let tn_min = (1.0 - e) * p.idle + e * (p.idle * p.idle);

        // Per-motor force along body −z and moment per newton of thrust
        // (motor_wrench with unit thrust and kq/kt drag torque).
        let mut fz = [0.0f32; N];
        let mut mo = [[0.0f32; N]; 3];
        for i in 0..n {
            let a = p.motor_axis_b[i];
            let r = p.motor_pos_b[i];
            let q = p.motor_dir[i] * p.kq_over_kt;
            let m = [
                (r[1] * a[2] - r[2] * a[1]) - q * a[0],
                (r[2] * a[0] - r[0] * a[2]) - q * a[1],
                (r[0] * a[1] - r[1] * a[0]) - q * a[2],
            ];
            fz[i] = -a[2];
            for k in 0..3 {
                mo[k][i] = m[k];
            }
        }
        let mut tau_per_t = [0.0f32; 3];
        for k in 0..3 {
            let mut sum = 0.0;
            for i in 0..n {
                sum += mo[k][i].abs();
            }
            tau_per_t[k] = 0.5 * sum;
        }
        let fz_sum: f32 = fz.iter().take(n).sum();
        if n < 4 || fz_sum <= 0.0 || tau_per_t.iter().any(|&t| t <= 0.0) {
            return Err(MixerError::Degenerate);
        }
        let mut b = [[0.0f32; N]; 4];
        for i in 0..n {
            b[0][i] = fz[i] / fz_sum;
            for k in 0..3 {
                b[k + 1][i] = mo[k][i] / tau_per_t[k];
            }
        }
        // G = B Bᵀ (4×4), in f64 so the inverse is as good as MATLAB's
        // single-precision solve or better.
        let mut g = [[0.0f64; 4]; 4];
        for r in 0..4 {
            for c in 0..4 {
                g[r][c] = (0..n).map(|i| b[r][i] as f64 * b[c][i] as f64).sum();
            }
        }
        let gi = inv4(&g).ok_or(MixerError::RankDeficient)?;
        if 1.0 / (norm1(&g) * norm1(&gi)) <= 1e-6 {
            return Err(MixerError::RankDeficient);
        }
        let mut m = [[0.0f32; 4]; N];
        for i in 0..n {
            for c in 0..4 {
                m[i][c] = (0..4).map(|r| b[r][i] as f64 * gi[r][c]).sum::<f64>() as f32;
            }
        }
        if m.iter().take(n).any(|row| row[0] <= 0.0) {
            return Err(MixerError::NegativeCollective);
        }
        Ok(Mixer { b, m, tn_min })
    }
}

/// 4×4 inverse by Gauss-Jordan with partial pivoting.
#[allow(clippy::indexing_slicing)] // row/column loops 0..4 over [[f64; 4]; 4]
fn inv4(a: &[[f64; 4]; 4]) -> Option<[[f64; 4]; 4]> {
    let mut m = *a;
    let mut inv = [[0.0f64; 4]; 4];
    for (i, row) in inv.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for col in 0..4 {
        let piv = (col..4).max_by(|&x, &y| m[x][col].abs().total_cmp(&m[y][col].abs()))?;
        if m[piv][col].abs() < 1e-300 {
            return None;
        }
        m.swap(col, piv);
        inv.swap(col, piv);
        let d = m[col][col];
        for c in 0..4 {
            m[col][c] /= d;
            inv[col][c] /= d;
        }
        for r in 0..4 {
            if r != col {
                let f = m[r][col];
                for c in 0..4 {
                    m[r][c] -= f * m[col][c];
                    inv[r][c] -= f * inv[col][c];
                }
            }
        }
    }
    Some(inv)
}

/// Matrix 1-norm (largest column sum), for the condition check.
#[allow(clippy::indexing_slicing)] // row/column loops 0..4 over [[f64; 4]; 4]
fn norm1(a: &[[f64; 4]; 4]) -> f64 {
    (0..4)
        .map(|c| (0..4).map(|r| a[r][c].abs()).sum::<f64>())
        .fold(0.0, f64::max)
}

/// Allocation state (`alloc_state_init.m`) plus the mixer it runs with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Allocation {
    pub mixer: Mixer,
    /// Last motor commands (repeated on a non-finite demand).
    pub u_prev: [f32; N],
    pub nonfinite_count: u32,
}

impl Allocation {
    pub fn new(mixer: Mixer) -> Self {
        Self {
            mixer,
            u_prev: [0.0; N],
            nonfinite_count: 0,
        }
    }

    /// One step (`alloc_step.m`).
    #[allow(clippy::indexing_slicing)] // motor loops 0..N and 0..4 over fixed-size arrays
    pub fn step(
        &mut self,
        demand: &TorqueThrustDemand,
        mode: &FlightMode,
        p: &AllocParams,
    ) -> (ActuatorCommand, AllocationStatus, AllocLog) {
        let mx = &self.mixer;
        let n = usize::from(p.num_motors).min(N); // the rest stay at 0
        let tol = 1e-6f32;

        let mut cmd = ActuatorCommand {
            t_us: demand.t_us,
            motor: [0.0; N],
            num_motors: p.num_motors,
            armed: mode.armed,
        };
        let mut status = AllocationStatus {
            t_us: demand.t_us,
            saturated: [false; 4],
        };
        let mut log = AllocLog {
            t_us: demand.t_us,
            rp_scale: 1.0,
            yaw_scale: 1.0,
            airmode: mode.has(flags::AIRMODE),
            nonfinite_count: self.nonfinite_count,
            ..Default::default()
        };

        // Gate: disarmed -> reset, zero commands.
        if !mode.armed {
            self.u_prev = [0.0; N];
            return (cmd, status, log);
        }

        // Guard: a non-finite demand repeats the last commands.
        let v = [demand.thrust, demand.torque_b[0], demand.torque_b[1], demand.torque_b[2]];
        if !v.iter().all(|x| x.is_finite()) {
            self.nonfinite_count += 1;
            log.nonfinite_count = self.nonfinite_count;
            cmd.motor = self.u_prev;
            status.saturated = [true; 4];
            return (cmd, status, log);
        }
        log.active = true;
        let airmode = log.airmode;
        let lo = mx.tn_min;
        let hi = 1.0f32;
        let d: [f32; N] = core::array::from_fn(|i| mx.m[i][0]);

        // 1. Collective that fits on its own.
        let mut c_lo = 0.0f32;
        let mut c_hi = 1.0f32;
        for i in 0..n {
            c_lo = larger(c_lo, lo / d[i]);
            c_hi = smaller(c_hi, hi / d[i]);
        }
        let th = v[0].max(c_lo).min(c_hi);
        let mut t: [f32; N] = core::array::from_fn(|i| th * d[i]);

        // 2. Roll/pitch, then yaw, each scaled to fit.
        let mut s_max = if airmode { f32::INFINITY } else { 0.0 };
        let v_rp: [f32; N] = core::array::from_fn(|i| mx.m[i][1] * v[1] + mx.m[i][2] * v[2]);
        let k_rp = desat_gain(&t, &v_rp, &d, lo, hi, s_max, n);
        for i in 0..n {
            t[i] += k_rp * v_rp[i];
        }
        if airmode {
            s_max = shift_range(&t, &d, lo, hi, n).0.max(0.0);
        }
        let v_y: [f32; N] = core::array::from_fn(|i| mx.m[i][3] * v[3]);
        let k_y = desat_gain(&t, &v_y, &d, lo, hi, s_max, n);
        for i in 0..n {
            t[i] += k_y * v_y[i];
        }

        // 3. Smallest collective shift that fits every motor.
        let (s_lo, s_hi) = shift_range(&t, &d, lo, hi, n);
        let shift = 0.0f32.max(s_lo).min(s_hi.min(s_max));
        for i in 0..n {
            t[i] = (t[i] + shift * d[i]).max(lo).min(hi);
        }
        for v in t.iter_mut().skip(n) {
            *v = 0.0;
        }

        // 4. Inverse thrust curve and idle offset.
        let e = p.thrust_expo;
        let mut u = [0.0f32; N];
        for i in 0..n {
            let one_e = 1.0 - e;
            let den = one_e + crate::math::sqrt(one_e * one_e + 4.0 * e * t[i]);
            let x = 2.0 * t[i] / den.max(f32::EPSILON);
            u[i] = ((x - p.idle) / (1.0 - p.idle)).max(0.0).min(1.0);
        }
        cmd.motor = u;
        self.u_prev = u;

        status.saturated = [
            k_rp < 1.0 && v[1] != 0.0,
            k_rp < 1.0 && v[2] != 0.0,
            k_y < 1.0 && v[3] != 0.0,
            th != v[0] || shift.abs() > tol,
        ];
        log.thrust_norm = t;
        for r in 0..4 {
            let mut a = 0.0f32;
            for i in 0..n {
                a += mx.b[r][i] * t[i];
            }
            log.achieved[r] = a;
        }
        log.rp_scale = k_rp;
        log.yaw_scale = k_y;
        log.thrust_shift = shift;
        (cmd, status, log)
    }
}

/// `a.max(b)` for a running maximum `a`: a NaN `b` keeps `a`. Cheaper on the
/// FPU than `f32::max`, which also has to allow for a NaN `a`.
#[inline]
fn larger(a: f32, b: f32) -> f32 {
    if b > a {
        b
    } else {
        a
    }
}

/// `a.min(b)` for a running minimum `a`; see [`larger`].
#[inline]
fn smaller(a: f32, b: f32) -> f32 {
    if b < a {
        b
    } else {
        a
    }
}

/// Largest k in [0, 1] for which `t + k·v + shift·d` fits `[lo, hi]` on
/// every active motor for some shift ≤ `s_max` (`desatGain` in
/// `alloc_step.m`).
#[allow(clippy::indexing_slicing)] // motor loops 0..n, n <= N, over [f32; N]
fn desat_gain(
    t: &[f32; N],
    v: &[f32; N],
    d: &[f32; N],
    lo: f32,
    hi: f32,
    s_max: f32,
    n: usize,
) -> f32 {
    // Quotients once per motor, not once per pair: this is the most expensive
    // loop of the 1 kHz step on the F767.
    let mut up = [0.0f32; N];
    let mut down = [0.0f32; N];
    let mut ratio = [0.0f32; N];
    for i in 0..n {
        up[i] = (hi - t[i]) / d[i];
        down[i] = (lo - t[i]) / d[i];
        ratio[i] = v[i] / d[i];
    }
    let mut k = 1.0f32;
    for i in 0..n {
        for j in 0..n {
            let a = ratio[i] - ratio[j];
            if a > 0.0 {
                k = smaller(k, larger(0.0, (up[i] - down[j]) / a));
            }
        }
        if s_max.is_finite() && v[i] < 0.0 {
            k = smaller(k, larger(0.0, (t[i] - lo + s_max * d[i]) / (-v[i])));
        }
    }
    k
}

/// Collective shifts that bring every active motor of `t + shift·d` into
/// `[lo, hi]` (`shiftRange`). Empty if `s_lo > s_hi`.
#[allow(clippy::indexing_slicing)] // motor loops 0..n, n <= N, over [f32; N]
fn shift_range(
    t: &[f32; N],
    d: &[f32; N],
    lo: f32,
    hi: f32,
    n: usize,
) -> (f32, f32) {
    let mut s_lo = f32::NEG_INFINITY;
    let mut s_hi = f32::INFINITY;
    for i in 0..n {
        s_lo = larger(s_lo, (lo - t[i]) / d[i]);
        s_hi = smaller(s_hi, (hi - t[i]) / d[i]);
    }
    (s_lo, s_hi)
}
