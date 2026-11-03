//! Host tests for the BMP388 driver: the exact I2C traffic of init and a poll
//! (embedded-hal-mock), calibration decoding, and the compensation formulas,
//! checked analytically and against an f64 copy of the datasheet's reference.

use embassy_futures::block_on;
use embedded_hal_mock::eh1::delay::{CheckedDelay, NoopDelay, Transaction as D};
use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as T};
use fc_drivers::bmp388::{
    reg, status, to_sample, Bmp388, Calib, Error, NvmPar, Raw, ADDR, BUF_LEN, CHIP_ID_VALUE,
    CONFIG, NO_DATA, ODR_HZ, PWR_CTRL_NORMAL, SOFT_RESET,
};

/// Calibration in the range real BMP388s report.
const NVM: NvmPar = NvmPar {
    t1: 27_600,
    t2: 19_300,
    t3: -7,
    p1: -1_200,
    p2: -3_100,
    p3: 35,
    p4: 0,
    p5: 25_300,
    p6: 30_500,
    p7: 3,
    p8: -9,
    p9: 15_400,
    p10: 9,
    p11: -60,
};

fn nvm_bytes(n: &NvmPar) -> Vec<u8> {
    let mut b = Vec::new();
    b.extend(n.t1.to_le_bytes());
    b.extend(n.t2.to_le_bytes());
    b.push(n.t3 as u8);
    b.extend(n.p1.to_le_bytes());
    b.extend(n.p2.to_le_bytes());
    b.push(n.p3 as u8);
    b.push(n.p4 as u8);
    b.extend(n.p5.to_le_bytes());
    b.extend(n.p6.to_le_bytes());
    b.push(n.p7 as u8);
    b.push(n.p8 as u8);
    b.extend(n.p9.to_le_bytes());
    b.push(n.p10 as u8);
    b.push(n.p11 as u8);
    b
}

fn read(r: u8, v: Vec<u8>) -> T {
    T::write_read(ADDR, vec![r], v)
}

fn write(r: u8, v: u8) -> T {
    T::write(ADDR, vec![r, v])
}

fn init_traffic(err_reg: u8, pwr_readback: u8) -> Vec<T> {
    let mut t = vec![
        read(reg::CHIP_ID, vec![CHIP_ID_VALUE]),
        write(reg::CMD, SOFT_RESET),
        read(reg::NVM_PAR_T1, nvm_bytes(&NVM)),
    ];
    for (r, v) in CONFIG {
        t.push(write(r, v));
    }
    for (r, v) in CONFIG {
        t.push(read(r, vec![v]));
    }
    t.push(write(reg::PWR_CTRL, PWR_CTRL_NORMAL));
    t.push(read(reg::ERR_REG, vec![err_reg]));
    if err_reg == 0 {
        t.push(read(reg::PWR_CTRL, vec![pwr_readback]));
    }
    t
}

#[test]
fn init_sends_the_documented_sequence_and_keeps_the_calibration() {
    let mut i2c = I2cMock::new(&init_traffic(0, PWR_CTRL_NORMAL));
    let mut delay = CheckedDelay::new(&[D::async_delay_ms(5)]);
    let mut buf = [0u8; BUF_LEN];
    let mut baro = Bmp388::new(i2c.clone(), &mut buf);
    block_on(baro.init(&mut delay)).unwrap();
    assert_eq!(*baro.calib(), Calib::new(&NVM));
    i2c.done();
    delay.done();
}

#[test]
fn config_values_match_the_datasheet() {
    let get = |r| CONFIG.iter().find(|(a, _)| *a == r).unwrap().1;
    assert_eq!(get(reg::OSR) & 0x07, 0b011, "pressure ×8");
    assert_eq!((get(reg::OSR) >> 3) & 0x07, 0b000, "temperature ×1");
    assert_eq!(get(reg::ODR), 0x02, "50 Hz");
    assert_eq!(ODR_HZ, 50);
    assert_eq!((get(reg::CONFIG) >> 1) & 0x07, 0b010, "IIR coefficient 3");
    assert_eq!(PWR_CTRL_NORMAL, 0x33, "press_en, temp_en, normal mode");
    // Datasheet 3.9.2: conversion time must fit in the ODR period.
    let t_us = 234 + (392 + 8 * 2020) + (163 + 2020);
    assert!(t_us < 1_000_000 / ODR_HZ, "{t_us} us");
}

#[test]
fn wrong_chip_is_reported() {
    for id in [0x00, 0x60, 0xFF] {
        let mut i2c = I2cMock::new(&[read(reg::CHIP_ID, vec![id])]);
        let mut buf = [0u8; BUF_LEN];
        let mut baro = Bmp388::new(i2c.clone(), &mut buf);
        assert_eq!(block_on(baro.init(&mut NoopDelay)), Err(Error::ChipId(id)));
        i2c.done();
    }
}

#[test]
fn config_error_is_reported() {
    let mut i2c = I2cMock::new(&init_traffic(0x04, 0));
    let mut buf = [0u8; BUF_LEN];
    let mut baro = Bmp388::new(i2c.clone(), &mut buf);
    assert_eq!(
        block_on(baro.init(&mut NoopDelay)),
        Err(Error::Config(0x04))
    );
    i2c.done();
}

#[test]
fn chip_falling_back_to_sleep_is_reported() {
    let mut i2c = I2cMock::new(&init_traffic(0, 0x03));
    let mut buf = [0u8; BUF_LEN];
    let mut baro = Bmp388::new(i2c.clone(), &mut buf);
    assert_eq!(
        block_on(baro.init(&mut NoopDelay)),
        Err(Error::Readback {
            reg: reg::PWR_CTRL,
            wrote: PWR_CTRL_NORMAL,
            read: 0x03
        })
    );
    i2c.done();
}

#[test]
fn poll_is_one_burst_and_needs_both_ready_bits() {
    let data = |st: u8| vec![st, 0x01, 0x02, 0x63, 0x0A, 0x0B, 0x7C];
    let ready = status::DRDY_PRESS | status::DRDY_TEMP | status::CMD_RDY;
    let mut i2c = I2cMock::new(&[
        read(reg::STATUS, data(ready)),
        read(reg::STATUS, data(status::DRDY_PRESS)),
    ]);
    let mut buf = [0u8; BUF_LEN];
    let mut baro = Bmp388::new(i2c.clone(), &mut buf);
    assert_eq!(
        block_on(baro.poll()),
        Ok(Some(Raw {
            pressure: 0x63_0201,
            temperature: 0x7C_0B0A,
            status: ready
        }))
    );
    assert_eq!(block_on(baro.poll()), Ok(None));
    i2c.done();
}

#[test]
fn calibration_bytes_decode() {
    let b: [u8; 21] = nvm_bytes(&NVM).try_into().unwrap();
    assert_eq!(NvmPar::from_bytes(&b), NVM);
}

#[test]
fn temperature_is_zero_at_t1_and_linear_in_t2() {
    let n = NvmPar {
        t1: 27_000,
        t2: 16_384, // par_t2 = 2^-16 °C per LSB
        t3: 0,
        ..NVM
    };
    let c = Calib::new(&n);
    assert_eq!(c.temperature(27_000 * 256), 0.0);
    assert_eq!(c.temperature(27_000 * 256 + 65_536 * 25), 25.0);
}

#[test]
fn pressure_terms_scale_as_the_datasheet_says() {
    // Only p5: pressure = P5 · 8.
    let zero = NvmPar {
        p1: 16_384,
        p2: 16_384,
        p3: 0,
        p4: 0,
        p5: 12_500,
        p6: 0,
        p7: 0,
        p8: 0,
        p9: 0,
        p10: 0,
        p11: 0,
        ..NVM
    };
    let c = Calib::new(&zero);
    assert_eq!(c.pressure(5_000_000, 20.0), 100_000.0);
    // Plus p6: P6 / 64 Pa per °C.
    let c = Calib::new(&NvmPar { p6: 640, ..zero });
    assert_eq!(c.pressure(5_000_000, 20.0), 100_200.0);
    // Plus p1: up · (P1 − 2^14) / 2^20.
    let c = Calib::new(&NvmPar {
        p1: 16_384 + 1,
        ..zero
    });
    assert_eq!(c.pressure(1 << 20, 20.0), 100_001.0);
}

/// The datasheet's compensation (section 9) in f64, as Bosch's reference
/// code computes it.
fn reference(n: &NvmPar, up: u32, ut: u32) -> (f64, f64) {
    let p = |x: f64, e: i32| x / 2f64.powi(e);
    let (t1, t2, t3) = (p(n.t1 as f64, -8), p(n.t2 as f64, 30), p(n.t3 as f64, 48));
    let d1 = ut as f64 - t1;
    let t = d1 * t2 + d1 * d1 * t3;
    let p1 = p(n.p1 as f64 - 16_384.0, 20);
    let p2 = p(n.p2 as f64 - 16_384.0, 29);
    let (p3, p4) = (p(n.p3 as f64, 32), p(n.p4 as f64, 37));
    let (p5, p6) = (p(n.p5 as f64, -3), p(n.p6 as f64, 6));
    let (p7, p8) = (p(n.p7 as f64, 8), p(n.p8 as f64, 15));
    let (p9, p10, p11) = (p(n.p9 as f64, 48), p(n.p10 as f64, 48), p(n.p11 as f64, 65));
    let up = up as f64;
    let out1 = p5 + p6 * t + p7 * t * t + p8 * t * t * t;
    let out2 = up * (p1 + p2 * t + p3 * t * t + p4 * t * t * t);
    let out3 = up * up * (p9 + p10 * t) + up * up * up * p11;
    (out1 + out2 + out3, t)
}

#[test]
fn f32_compensation_matches_the_f64_reference() {
    let c = Calib::new(&NVM);
    let mut worst = (0.0f64, 0.0f64);
    // Temperatures from about 0 to 45 °C, the full 24-bit pressure span in use.
    for ut in (7_100_000..=9_500_000).step_by(100_000) {
        for up in (3_000_000..=9_000_000).step_by(250_000) {
            let (p, t) = c.compensate(up, ut);
            let (pr, tr) = reference(&NVM, up, ut);
            worst.0 = worst.0.max((p as f64 - pr).abs());
            worst.1 = worst.1.max((t as f64 - tr).abs());
        }
    }
    // The chip's own noise at ×8 oversampling is ~1.5 Pa RMS before the IIR.
    assert!(worst.0 < 0.5, "pressure error {} Pa", worst.0);
    assert!(worst.1 < 1e-3, "temperature error {} °C", worst.1);
}

#[test]
fn realistic_reading_is_valid_and_sane() {
    let c = Calib::new(&NVM);
    let raw = Raw {
        pressure: 6_500_000,
        temperature: 8_400_000,
        status: status::DRDY_PRESS | status::DRDY_TEMP,
    };
    let s = to_sample(&raw, &c, 7);
    assert!(s.valid, "{s:?}");
    assert_eq!(s.t_us, 7);
    assert!((15.0..35.0).contains(&s.temp_c), "{s:?}");
    assert!((80_000.0..110_000.0).contains(&s.pressure_pa), "{s:?}");
}

#[test]
fn no_data_and_out_of_range_are_invalid() {
    let c = Calib::new(&NVM);
    let ok = Raw {
        pressure: 6_500_000,
        temperature: 8_400_000,
        status: 0x60,
    };
    assert!(
        !to_sample(
            &Raw {
                pressure: NO_DATA,
                ..ok
            },
            &c,
            0
        )
        .valid
    );
    assert!(
        !to_sample(
            &Raw {
                temperature: NO_DATA,
                ..ok
            },
            &c,
            0
        )
        .valid
    );
    assert!(!to_sample(&Raw { pressure: 0, ..ok }, &c, 0).valid);
}
