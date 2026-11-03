//! Host tests for the QMC5883L driver: the exact I2C traffic of init and a
//! poll (embedded-hal-mock), decoding, scaling, rotation and validity.

use embassy_futures::block_on;
use embedded_hal_mock::eh1::delay::{CheckedDelay, NoopDelay, Transaction as D};
use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as T};
use fc_drivers::qmc5883l::{
    reg, status, to_sample, Error, Qmc5883l, Raw, ADDR, BUF_LEN, CHIP_ID_VALUE, CONTROL1_VALUE,
    LSB_PER_GAUSS, ODR_HZ,
};
use fc_hal::rotation::sensor_to_body;
use fc_hal::{Mat3, Rotation};

fn identity() -> Mat3 {
    Rotation::None.matrix()
}

fn read(r: u8, v: Vec<u8>) -> T {
    T::write_read(ADDR, vec![r], v)
}

fn init_traffic(chip_id: u8, control1_readback: u8) -> Vec<T> {
    let mut t = vec![read(reg::CHIP_ID, vec![chip_id])];
    if chip_id != CHIP_ID_VALUE {
        return t;
    }
    t.push(T::write(ADDR, vec![reg::CONTROL2, 0x80]));
    t.push(T::write(ADDR, vec![reg::SET_RESET_PERIOD, 0x01]));
    t.push(T::write(ADDR, vec![reg::CONTROL1, CONTROL1_VALUE]));
    t.push(read(reg::CONTROL1, vec![control1_readback]));
    t
}

#[test]
fn init_sends_the_documented_sequence() {
    let mut i2c = I2cMock::new(&init_traffic(CHIP_ID_VALUE, CONTROL1_VALUE));
    let mut delay = CheckedDelay::new(&[D::async_delay_ms(10)]);
    let mut buf = [0u8; BUF_LEN];
    let mut mag = Qmc5883l::new(i2c.clone(), &mut buf);
    block_on(mag.init(&mut delay)).unwrap();
    i2c.done();
    delay.done();
}

#[test]
fn control1_is_100hz_8g_osr512_continuous() {
    assert_eq!(CONTROL1_VALUE >> 6, 0b00, "OSR 512");
    assert_eq!((CONTROL1_VALUE >> 4) & 0b11, 0b01, "±8 G");
    assert_eq!((CONTROL1_VALUE >> 2) & 0b11, 0b10, "ODR 100 Hz");
    assert_eq!(CONTROL1_VALUE & 0b11, 0b01, "continuous");
    assert_eq!(ODR_HZ, 100);
    assert_eq!(LSB_PER_GAUSS, 3000.0, "±8 G scale");
}

#[test]
fn wrong_chip_is_reported() {
    for id in [0x00, 0x80, 0x33] {
        let mut i2c = I2cMock::new(&init_traffic(id, 0));
        let mut buf = [0u8; BUF_LEN];
        let mut mag = Qmc5883l::new(i2c.clone(), &mut buf);
        assert_eq!(block_on(mag.init(&mut NoopDelay)), Err(Error::ChipId(id)));
        i2c.done();
    }
}

#[test]
fn bad_readback_is_reported() {
    let mut i2c = I2cMock::new(&init_traffic(CHIP_ID_VALUE, 0x00));
    let mut buf = [0u8; BUF_LEN];
    let mut mag = Qmc5883l::new(i2c.clone(), &mut buf);
    assert_eq!(
        block_on(mag.init(&mut NoopDelay)),
        Err(Error::Readback {
            wrote: CONTROL1_VALUE,
            read: 0x00
        })
    );
    i2c.done();
}

#[test]
fn poll_without_drdy_reads_only_status() {
    let mut i2c = I2cMock::new(&[read(reg::STATUS, vec![0x00])]);
    let mut buf = [0u8; BUF_LEN];
    let mut mag = Qmc5883l::new(i2c.clone(), &mut buf);
    assert_eq!(block_on(mag.poll()), Ok(None));
    i2c.done();
}

#[test]
fn poll_with_drdy_reads_status_then_data() {
    // X = 1500, Y = -3000, Z = 0x1234, little-endian.
    let data = vec![0xDC, 0x05, 0x48, 0xF4, 0x34, 0x12];
    let st = status::DRDY | status::DOR;
    let mut i2c = I2cMock::new(&[read(reg::STATUS, vec![st]), read(reg::DATA_X_L, data)]);
    let mut buf = [0u8; BUF_LEN];
    let mut mag = Qmc5883l::new(i2c.clone(), &mut buf);
    assert_eq!(
        block_on(mag.poll()),
        Ok(Some(Raw {
            field: [1500, -3000, 0x1234],
            status: st
        }))
    );
    i2c.done();
}

#[test]
fn scaling_is_gauss() {
    let raw = Raw {
        field: [1500, -3000, 3000],
        status: status::DRDY,
    };
    let s = to_sample(&raw, &identity(), 42, 0);
    assert_eq!(s.field_b, [0.5, -1.0, 1.0]);
    assert_eq!(s.t_us, 42);
    assert!(s.valid);
    assert_eq!(s.instance, 0);
}

#[test]
fn overflow_is_invalid() {
    let raw = Raw {
        field: [32767, 0, 0],
        status: status::DRDY | status::OVL,
    };
    assert!(!to_sample(&raw, &identity(), 0, 0).valid);
}

#[test]
fn rotation_is_applied() {
    // Compass rotated 90° in yaw on the mast: its x points to the body's right.
    let r = sensor_to_body(Rotation::None, Rotation::Yaw90);
    let raw = Raw {
        field: [3000, 0, 1500],
        status: status::DRDY,
    };
    let s = to_sample(&raw, &r, 0, 0);
    let close = |a: f32, b: f32| (a - b).abs() < 1e-6;
    assert!(close(s.field_b[0], 0.0), "{:?}", s.field_b);
    assert!(close(s.field_b[1], 1.0), "{:?}", s.field_b);
    assert!(close(s.field_b[2], 0.5), "{:?}", s.field_b);
}
