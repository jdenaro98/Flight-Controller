//! `quat_to_euler` (FW-3 WP8) against its inverse.

use fc_core::math::{euler_to_quat, quat_to_euler};

#[test]
fn euler_round_trip() {
    for &(r, p, y) in &[
        (0.0, 0.0, 0.0),
        (0.3, -0.2, 1.0),
        (-1.2, 0.8, -2.9),
        (0.1, 1.4, 3.0),
    ] {
        let (r2, p2, y2) = quat_to_euler(euler_to_quat(r, p, y));
        assert!(
            (r - r2).abs() < 1e-5 && (p - p2).abs() < 1e-5 && (y - y2).abs() < 1e-5,
            "{r} {p} {y} -> {r2} {p2} {y2}"
        );
    }
}

#[test]
fn signs_match_the_bench_checks() {
    // Roll right is +roll, nose down is -pitch, nose right (clockwise from
    // above, N down) is +yaw.
    assert!(quat_to_euler(euler_to_quat(0.2, 0.0, 0.0)).0 > 0.0);
    assert!(quat_to_euler(euler_to_quat(0.0, -0.2, 0.0)).1 < 0.0);
    assert!(quat_to_euler(euler_to_quat(0.0, 0.0, 0.5)).2 > 0.0);
    // Gimbal lock doesn't give NaN.
    let (r, p, y) = quat_to_euler([
        core::f32::consts::FRAC_1_SQRT_2,
        0.0,
        core::f32::consts::FRAC_1_SQRT_2,
        0.0,
    ]);
    assert!(r.is_finite() && p.is_finite() && y.is_finite());
}
