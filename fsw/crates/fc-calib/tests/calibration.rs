//! From a bent sensor, through the firmware's correction, to a fit and back.

use fc_calib::fit::accel::{level_trim, Rest, SixSides};
use fc_calib::fit::mag::{MagError, MagFit};
use fc_calib::fit::{tilt, Raw, G0};
use fc_calib::Correction;
use fc_hal::rotation::{sensor_to_body, Mat3};
use fc_hal::Rotation;
use fc_params::CalParams;

type V3 = [f64; 3];

/// Repeatable noise, about unit variance.
struct Noise(u64);

impl Noise {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn next(&mut self) -> f64 {
        (0..12).map(|_| self.unit()).sum::<f64>() - 6.0
    }
    fn direction(&mut self) -> V3 {
        let v = [self.next(), self.next(), self.next()];
        let n = len(v);
        v.map(|x| x / n)
    }
}

fn len(v: V3) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn small(v: V3) -> [f32; 3] {
    v.map(|x| x as f32)
}

fn wide(v: [f32; 3]) -> V3 {
    v.map(f64::from)
}

fn close(a: V3, b: V3, tol: f64) {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    assert!(len(d) <= tol, "{a:?} vs {b:?}");
}

fn mounted() -> (Mat3, Mat3) {
    // Justin's enclosure: IMU pitched 180°, and an odd one for the compass.
    (
        sensor_to_body(Rotation::None, Rotation::Roll180Yaw180),
        Rotation::Yaw90.matrix(),
    )
}

fn some_cal() -> CalParams {
    CalParams {
        accel_bias: [0.12, -0.2, 0.3],
        accel_scale: [1.01, 0.99, 1.02],
        board_level: [-0.055, -0.04],
        mag_offset: [0.08, 0.51, -0.1],
        mag_softiron: [[1.1, 0.05, 0.0], [0.05, 0.95, -0.03], [0.0, -0.03, 1.0]],
    }
}

/// The board with default parameters behaves to the last bit as it did
/// before calibration existed.
#[test]
fn defaults_change_nothing() {
    let v = [0.123, -4.56, 9.87];
    for rot in Rotation::ALL {
        let c = Correction::new(&CalParams::default(), &rot.matrix(), &rot.matrix());
        assert_eq!(c.imu_r_b_s, rot.matrix());
        assert_eq!(c.accel.apply(v), v);
        assert_eq!(c.mag.apply(v), v);
    }
}

#[test]
fn raw_undoes_the_correction() {
    let (imu, mag) = mounted();
    let cal = some_cal();
    let c = Correction::new(&cal, &imu, &mag);
    let raw = Raw::new(&cal, &imu, &mag).unwrap();
    let v = [0.3, -0.2, 0.5];
    let sent = c.accel.apply(c.imu_r_b_s.apply(v));
    close(raw.accel(sent), wide(v), 1e-6);
    let sent = c.mag.apply(mag.apply(v));
    close(raw.mag(sent), wide(v), 1e-6);
}

/// Chip reading for a true specific force, for a chip that `cal` corrects.
fn bent_accel(cal: &CalParams, f_chip: V3) -> [f32; 3] {
    let mut out = [0.0; 3];
    for i in 0..3 {
        out[i] = f_chip[i] / f64::from(cal.accel_scale[i]) + f64::from(cal.accel_bias[i]);
    }
    small(out)
}

#[test]
fn six_sides_find_bias_and_scale() {
    let (imu, mag) = mounted();
    let truth = some_cal();
    // The board already runs on another calibration, which must not matter.
    let present = CalParams {
        accel_bias: [-0.1, 0.05, 0.02],
        board_level: [0.02, 0.03],
        ..Default::default()
    };
    let c = Correction::new(&present, &imu, &mag);
    let raw = Raw::new(&present, &imu, &mag).unwrap();
    let mut noise = Noise(7);
    let mut six = SixSides::default();
    let mut rest = Rest::default();
    // Propped up by hand, so up to some 10° off.
    let sides: [V3; 6] = [
        [1.0, 0.1, 0.05],
        [-1.0, 0.05, 0.15],
        [0.1, 1.0, -0.1],
        [0.02, -1.0, 0.1],
        [0.1, -0.05, 1.0],
        [0.0, 0.1, -1.0],
    ];
    for (n, up) in sides.into_iter().enumerate() {
        assert!(!six.complete());
        let mut got = None;
        for _ in 0..2000 {
            let f = up.map(|x| x / len(up) * G0 + 0.03 * noise.next());
            let sent = c.accel.apply(c.imu_r_b_s.apply(bent_accel(&truth, f)));
            let gyro = small([0.002, 0.002, 0.002].map(|s| s * noise.next()));
            got = got.or(rest.add(raw.accel(sent), gyro));
        }
        assert_eq!(six.add(got.expect("it rested")), Some(n));
    }
    let fit = six.fit().unwrap();
    close(fit.bias, wide(truth.accel_bias), 0.01);
    close(fit.scale, wide(truth.accel_scale), 0.001);
}

#[test]
fn moving_or_tilted_is_no_side() {
    let mut rest = Rest::default();
    for i in 0..10_000 {
        let slow = 0.2 * (f64::from(i) * 1e-3).sin();
        let got = rest.add([0.0, slow * G0, -G0], [0.0, 0.0, 0.0]);
        assert_eq!(got, None);
    }
    let mut six = SixSides::default();
    assert_eq!(six.add([6.0, 0.0, -7.7]), None);
    assert!(six.fit().is_err());
}

#[test]
fn the_level_trim_makes_level_read_level() {
    let (imu, mag) = mounted();
    // The board sits 3.2° left side down and 2.3° nose down in a level airframe.
    let (roll, pitch) = (-3.2f64.to_radians(), -2.3f64.to_radians());
    let on_board = [
        G0 * pitch.sin(),
        -G0 * roll.sin() * pitch.cos(),
        -G0 * roll.cos() * pitch.cos(),
    ];
    let [r, p] = tilt(on_board);
    assert!((r - roll).abs() < 1e-12 && (p - pitch).abs() < 1e-12);

    // Chip axes from the mounting, then the board with an older trim.
    let chip = imu.transpose().apply(small(on_board));
    let mut cal = CalParams {
        board_level: [0.1, -0.1],
        ..Default::default()
    };
    let sent = |cal: &CalParams| {
        let c = Correction::new(cal, &imu, &mag);
        c.accel.apply(c.imu_r_b_s.apply(chip))
    };
    let raw = Raw::new(&cal, &imu, &mag).unwrap();
    let trim = level_trim(raw.untrimmed(sent(&cal)));
    cal.board_level = trim.map(|x| x as f32);
    close(wide(sent(&cal)), [0.0, 0.0, -G0], 1e-4);
    assert!((trim[0] - roll).abs() < 1e-5 && (trim[1] - pitch).abs() < 1e-5);
}

const FIELD: f64 = 0.526;

/// Compass samples while the vehicle is turned through the directions `keep`
/// lets by: chip axes, from a compass that `cal` corrects.
fn turned(cal: &CalParams, n: usize, sd: f64, keep: impl Fn(V3) -> bool) -> MagFit {
    // Undoing the correction of a true field gives what that compass measures.
    let raw = Raw::new(cal, &Mat3::IDENTITY, &Mat3::IDENTITY).unwrap();
    let mut noise = Noise(3);
    let mut fit = MagFit::default();
    for _ in 0..n {
        let u = noise.direction();
        if keep(u) {
            let clean = raw.mag(small(u.map(|x| x * FIELD)));
            fit.add(clean.map(|x| x + sd * noise.next()));
        }
    }
    fit
}

#[test]
fn turning_finds_hard_and_soft_iron() {
    let truth = some_cal();
    let fit = turned(&truth, 3000, 0.004, |_| true).fit(FIELD).unwrap();
    close(fit.offset, wide(truth.mag_offset), 0.004);
    for (row, want) in fit.softiron.iter().zip(truth.mag_softiron) {
        close(*row, wide(want), 0.015);
    }
    assert_eq!(fit.cells, 24);
    assert!(fit.residual < 0.02);
}

/// A hard iron exactly as strong as Earth's field puts the ellipsoid through
/// zero, where the textbook equation breaks down. The enclosure measured
/// about 0.5 G.
#[test]
fn hard_iron_as_strong_as_the_field() {
    let truth = CalParams {
        mag_offset: [0.0, FIELD as f32, 0.0],
        ..Default::default()
    };
    let fit = turned(&truth, 3000, 0.004, |_| true).fit(FIELD).unwrap();
    close(fit.offset, wide(truth.mag_offset), 0.004);
}

#[test]
fn half_the_directions_are_not_enough() {
    let c = some_cal();
    let fit = turned(&c, 6000, 0.004, |u| u[2] > -0.1).fit(FIELD);
    assert!(matches!(fit, Err(MagError::NeedMore { .. })), "{fit:?}");
    // Turned on the table only: a flat ring.
    let fit = turned(&c, 60_000, 0.004, |u| u[2].abs() < 0.02).fit(FIELD);
    assert!(matches!(fit, Err(MagError::NeedMore { .. })), "{fit:?}");
}

#[test]
fn a_disturbed_or_wrong_field_is_refused() {
    let c = some_cal();
    let fit = turned(&c, 3000, 0.06, |_| true).fit(FIELD);
    assert!(matches!(fit, Err(MagError::Residual(_))), "{fit:?}");
    let fit = turned(&c, 3000, 0.004, |_| true).fit(2.0 * FIELD);
    assert!(matches!(fit, Err(MagError::Strength(_))), "{fit:?}");
}
