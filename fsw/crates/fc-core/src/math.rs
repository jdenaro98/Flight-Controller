//! Small fixed-size vector and quaternion helpers for the flight core, the
//! same operations as `models/lib/quat/*.m` and the MATLAB built-ins the
//! FSW models use. Everything is `f32` like the models; `libm` provides the
//! transcendental functions in `no_std`.
//!
//! The operation order inside each helper follows the MATLAB expression it
//! replaces, so the results round the same way as the model's in most steps.

pub type V3 = [f32; 3];
/// Quaternion, Hamilton, scalar first `[w, x, y, z]`.
pub type Quat = [f32; 4];
/// 3×3 matrix, row-major (`m[row][col]`).
pub type M3 = [[f32; 3]; 3];

/// The FPU's square root on the boards: `libm` computes it in software on Arm.
/// Both are correctly rounded, so the results are the same.
#[inline]
pub fn sqrt(x: f32) -> f32 {
    #[cfg(all(target_arch = "arm", target_os = "none", target_abi = "eabihf"))]
    {
        let y: f32;
        // SAFETY: every bare-metal `eabihf` target has a single-precision
        // FPU, and the instruction only touches the two named registers.
        unsafe {
            core::arch::asm!(
                "vsqrt.f32 {y}, {x}",
                x = in(sreg) x,
                y = lateout(sreg) y,
                options(pure, nomem, nostack, preserves_flags)
            );
        }
        y
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none", target_abi = "eabihf")))]
    libm::sqrtf(x)
}
#[inline]
pub fn sin(x: f32) -> f32 {
    libm::sinf(x)
}
#[inline]
pub fn cos(x: f32) -> f32 {
    libm::cosf(x)
}
#[inline]
pub fn asin(x: f32) -> f32 {
    libm::asinf(x)
}
#[inline]
pub fn acos(x: f32) -> f32 {
    libm::acosf(x)
}
#[inline]
pub fn tan(x: f32) -> f32 {
    libm::tanf(x)
}
#[inline]
pub fn atan2(y: f32, x: f32) -> f32 {
    libm::atan2f(y, x)
}
#[inline]
pub fn powf(x: f32, y: f32) -> f32 {
    libm::powf(x, y)
}

/// MATLAB `min`/`max` on finite numbers (NaN handling isn't needed where
/// these are used: every input is checked or comes from the state).
#[inline]
pub fn clamp(x: f32, lo: f32, hi: f32) -> f32 {
    x.max(lo).min(hi)
}

#[inline]
pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
/// `k * a`.
#[inline]
pub fn scale(a: V3, k: f32) -> V3 {
    [k * a[0], k * a[1], k * a[2]]
}
/// `a / k`, element by element (MATLAB `a/k`).
#[inline]
pub fn div(a: V3, k: f32) -> V3 {
    [a[0] / k, a[1] / k, a[2] / k]
}
#[inline]
pub fn neg(a: V3) -> V3 {
    [-a[0], -a[1], -a[2]]
}
#[inline]
pub fn dot(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
pub fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
#[inline]
pub fn norm(a: V3) -> f32 {
    sqrt(dot(a, a))
}
#[inline]
pub fn is_finite3(a: V3) -> bool {
    a.iter().all(|v| v.is_finite())
}

/// `M * v`.
#[inline]
pub fn mul_mv(m: &M3, v: V3) -> V3 {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}
/// `Mᵀ * v`.
#[inline]
pub fn mul_mtv(m: &M3, v: V3) -> V3 {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
pub fn qnorm(q: Quat) -> f32 {
    sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
}

/// `q / norm(q)`.
#[inline]
pub fn qnormalize(q: Quat) -> Quat {
    let n = qnorm(q);
    [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
}

/// Hamilton product `p ⊗ q` (`quat_mul.m`).
pub fn qmul(p: Quat, q: Quat) -> Quat {
    let pv = [p[1], p[2], p[3]];
    let qv = [q[1], q[2], q[3]];
    let c = cross(pv, qv);
    [
        p[0] * q[0] - dot(pv, qv),
        p[0] * qv[0] + q[0] * pv[0] + c[0],
        p[0] * qv[1] + q[0] * pv[1] + c[1],
        p[0] * qv[2] + q[0] * pv[2] + c[2],
    ]
}

/// Conjugate (the inverse of a unit quaternion).
#[inline]
pub fn qconj(q: Quat) -> Quat {
    [q[0], -q[1], -q[2], -q[3]]
}

/// `R_NB` from `q_nb` (`quat_to_dcm.m`), normalizing first.
pub fn quat_to_dcm(q_nb: Quat) -> M3 {
    let q = qnormalize(q_nb);
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]
}

/// `q_nb` from ZYX Euler angles (`euler_to_quat.m`).
pub fn euler_to_quat(roll: f32, pitch: f32, yaw: f32) -> Quat {
    let (cr, sr) = (cos(roll / 2.0), sin(roll / 2.0));
    let (cp, sp) = (cos(pitch / 2.0), sin(pitch / 2.0));
    let (cy, sy) = (cos(yaw / 2.0), sin(yaw / 2.0));
    [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]
}

/// ZYX Euler angles `(roll, pitch, yaw)`, rad, from `q_nb`: the inverse of
/// [`euler_to_quat`], for logs and bench displays (FW-3 WP8). Pitch is
/// clamped at ±90°.
pub fn quat_to_euler(q_nb: Quat) -> (f32, f32, f32) {
    let [w, x, y, z] = q_nb;
    let roll = atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    let pitch = asin(clamp(2.0 * (w * y - z * x), -1.0, 1.0));
    let yaw = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    (roll, pitch, yaw)
}

/// WGS-84 geodetic to ECEF, f64 (`lla_to_ecef.m`).
pub fn lla_to_ecef(lat_rad: f64, lon_rad: f64, alt_m: f64) -> [f64; 3] {
    let a = 6378137.0;
    let f = 1.0 / 298.257223563;
    let e2 = f * (2.0 - f);
    let (sl, cl) = (libm::sin(lat_rad), libm::cos(lat_rad));
    let n = a / libm::sqrt(1.0 - e2 * (sl * sl));
    [
        (n + alt_m) * cl * libm::cos(lon_rad),
        (n + alt_m) * cl * libm::sin(lon_rad),
        (n * (1.0 - e2) + alt_m) * sl,
    ]
}

/// A local NED frame at a WGS-84 position, f64: the part of `lla_to_ned.m`
/// that only depends on home, kept so that a GPS fix costs half the f64 trig.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NedFrame {
    ecef: [f64; 3],
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
}

impl NedFrame {
    pub fn new(lat_rad: f64, lon_rad: f64, alt_m: f64) -> Self {
        Self {
            ecef: lla_to_ecef(lat_rad, lon_rad, alt_m),
            sin_lat: libm::sin(lat_rad),
            cos_lat: libm::cos(lat_rad),
            sin_lon: libm::sin(lon_rad),
            cos_lon: libm::cos(lon_rad),
        }
    }

    /// A geodetic position in this frame.
    pub fn ned(&self, lat_rad: f64, lon_rad: f64, alt_m: f64) -> [f64; 3] {
        let p = lla_to_ecef(lat_rad, lon_rad, alt_m);
        let h = &self.ecef;
        let d = [p[0] - h[0], p[1] - h[1], p[2] - h[2]];
        let (sl, cl) = (self.sin_lat, self.cos_lat);
        let (so, co) = (self.sin_lon, self.cos_lon);
        // R_EN columns are N, E, D in ECEF; pos_n = R_ENᵀ d.
        [
            -sl * co * d[0] + -sl * so * d[1] + cl * d[2],
            -so * d[0] + co * d[1] + 0.0 * d[2],
            -cl * co * d[0] + -cl * so * d[1] + -sl * d[2],
        ]
    }
}

/// WGS-84 geodetic to local NED about home, f64 (`lla_to_ned.m`).
pub fn lla_to_ned(
    lat_rad: f64,
    lon_rad: f64,
    alt_m: f64,
    home_lat: f64,
    home_lon: f64,
    home_alt: f64,
) -> [f64; 3] {
    NedFrame::new(home_lat, home_lon, home_alt).ned(lat_rad, lon_rad, alt_m)
}

/// Angle wrapped to (−π, π] (`atan2(sin a, cos a)`, as the models do it).
pub fn wrap_pi(a: f32) -> f32 {
    atan2(sin(a), cos(a))
}
