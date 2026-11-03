//! Host tests for the ICM-42688-P driver: the exact SPI traffic of init and a
//! sample read (embedded-hal-mock), decoding, scaling, rotation, clipping,
//! validity, and the boot gyro bias.

use embassy_futures::block_on;
use embedded_hal_mock::eh1::delay::{CheckedDelay, NoopDelay, Transaction as D};
use embedded_hal_mock::eh1::spi::{Mock as SpiMock, Transaction as T};
use fc_drivers::gyro_bias::GyroBias;
use fc_drivers::icm42688::{
    decimate, reg, to_sample, Error, FifoPacket, Icm42688, Raw, ACCEL_LSB_PER_G, BUF_LEN, CONFIG,
    CONFIG_FIFO, DECIMATION, FIFO_FLUSH, FIFO_PACKET_LEN, FIFO_STREAM, G0, GYRO_LSB_PER_DPS,
    MAX_FIFO_PACKETS, PWR_MGMT0_LN, WHO_AM_I_VALUE,
};
use fc_hal::rotation::sensor_to_body;
use fc_hal::{Mat3, Rotation};

const DEG: f32 = core::f32::consts::PI / 180.0;

fn write(r: u8, v: u8) -> Vec<T<u8>> {
    vec![
        T::transaction_start(),
        T::write_vec(vec![r, v]),
        T::transaction_end(),
    ]
}

fn read(r: u8, v: u8) -> Vec<T<u8>> {
    vec![
        T::transaction_start(),
        T::transfer_in_place(vec![r | 0x80, 0], vec![0, v]),
        T::transaction_end(),
    ]
}

/// The whole init conversation with a healthy chip.
fn init_traffic(who_am_i: u8) -> Vec<T<u8>> {
    let mut t = Vec::new();
    t.extend(write(reg::REG_BANK_SEL, 0));
    t.extend(write(reg::DEVICE_CONFIG, 0x01));
    t.extend(write(reg::DRIVE_CONFIG, 0x03));
    t.extend(read(reg::WHO_AM_I, who_am_i));
    if who_am_i != WHO_AM_I_VALUE {
        return t;
    }
    for (r, v) in CONFIG {
        t.extend(write(r, v));
    }
    for (r, v) in CONFIG {
        t.extend(read(r, v));
    }
    t.extend(write(reg::PWR_MGMT0, PWR_MGMT0_LN));
    t.extend(read(reg::PWR_MGMT0, PWR_MGMT0_LN));
    t
}

#[test]
fn init_sends_the_documented_sequence() {
    let mut spi = SpiMock::new(&init_traffic(WHO_AM_I_VALUE));
    let mut delay = CheckedDelay::new(&[D::async_delay_ms(2), D::async_delay_ms(45)]);
    let mut buf = [0u8; BUF_LEN];
    let mut imu = Icm42688::new(spi.clone(), &mut buf);
    block_on(imu.init(&mut delay)).unwrap();
    spi.done();
    delay.done();
}

#[test]
fn config_values_match_the_datasheet() {
    let get = |r| CONFIG.iter().find(|(a, _)| *a == r).unwrap().1;
    assert_eq!(get(reg::GYRO_CONFIG0) >> 5, 0, "±2000 dps");
    assert_eq!(get(reg::GYRO_CONFIG0) & 0x0F, 0x06, "gyro 1 kHz");
    assert_eq!(get(reg::ACCEL_CONFIG0) >> 5, 0, "±16 g");
    assert_eq!(get(reg::ACCEL_CONFIG0) & 0x0F, 0x06, "accel 1 kHz");
    assert_eq!(get(reg::DRIVE_CONFIG) & 0x07, 0b011, "SPI slew 4-12 ns");
    assert_eq!(
        get(reg::INT_CONFIG) & 0x07,
        0b011,
        "INT1 pulsed, push-pull, active high"
    );
    assert_eq!(get(reg::INT_CONFIG1) & 0x10, 0, "INT_ASYNC_RESET cleared");
    assert_eq!(get(reg::INT_SOURCE0), 0x08, "data ready on INT1");
    assert_eq!(
        CONFIG[0].0,
        reg::DRIVE_CONFIG,
        "slew fixed before anything is read back"
    );
}

#[test]
fn wrong_chip_is_reported() {
    for id in [0x00, 0xFF, 0x4C] {
        let mut spi = SpiMock::new(&init_traffic(id));
        let mut buf = [0u8; BUF_LEN];
        let mut imu = Icm42688::new(spi.clone(), &mut buf);
        assert_eq!(block_on(imu.init(&mut NoopDelay)), Err(Error::WhoAmI(id)));
        spi.done();
    }
}

#[test]
fn bad_readback_is_reported() {
    let mut t = init_traffic(WHO_AM_I_VALUE);
    // Make the GYRO_CONFIG0 readback come back wrong; stop there.
    let idx = t
        .iter()
        .position(|x| *x == T::transfer_in_place(vec![reg::GYRO_CONFIG0 | 0x80, 0], vec![0, 0x06]))
        .unwrap();
    t[idx] = T::transfer_in_place(vec![reg::GYRO_CONFIG0 | 0x80, 0], vec![0, 0x66]);
    t.truncate(idx + 2);
    let mut spi = SpiMock::new(&t);
    let mut buf = [0u8; BUF_LEN];
    let mut imu = Icm42688::new(spi.clone(), &mut buf);
    assert_eq!(
        block_on(imu.init(&mut NoopDelay)),
        Err(Error::Readback {
            reg: reg::GYRO_CONFIG0,
            wrote: 0x06,
            read: 0x66
        })
    );
    spi.done();
}

#[test]
fn sample_is_one_burst_read() {
    let data = [
        0x01, 0x02, // temp
        0x08, 0x00, 0xF8, 0x00, 0x00, 0x10, // accel x y z
        0x00, 0xA4, 0xFF, 0x5C, 0x7F, 0xFF, // gyro x y z
    ];
    let mut expected = vec![reg::TEMP_DATA1 | 0x80];
    expected.extend([0u8; 14]);
    let mut response = vec![0u8];
    response.extend(data);
    let mut spi = SpiMock::new(&[
        T::transaction_start(),
        T::transfer_in_place(expected, response),
        T::transaction_end(),
    ]);
    let mut buf = [0u8; BUF_LEN];
    let mut imu = Icm42688::new(spi.clone(), &mut buf);
    let raw = block_on(imu.read_raw()).unwrap();
    assert_eq!(
        raw,
        Raw {
            temp: 0x0102,
            accel: [2048, -2048, 16],
            gyro: [164, -164, i16::MAX],
        }
    );
    spi.done();
}

fn close(a: [f32; 3], b: [f32; 3]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-4)
}

#[test]
fn scaling_to_si() {
    let raw = Raw {
        temp: 0,
        accel: [ACCEL_LSB_PER_G as i16, 0, -(ACCEL_LSB_PER_G as i16)],
        gyro: [(GYRO_LSB_PER_DPS * 100.0) as i16, 0, 0],
    };
    let s = to_sample(&raw, &Mat3::IDENTITY, [0.0; 3], 123, 2);
    assert!(close(s.accel_b, [G0, 0.0, -G0]));
    assert!(close(s.gyro_b, [100.0 * DEG, 0.0, 0.0]));
    assert_eq!(s.temp_c, 25.0);
    assert_eq!(
        (s.t_us, s.instance, s.valid, s.clip_count),
        (123, 2, true, 0)
    );
}

/// The ICD-000 sign checks, done on paper for the bench mounting: chip face
/// up, its x arrow pointing forward, so R_Brd_S = Roll180 and the board is
/// level in the airframe (R_B_Brd = None).
#[test]
fn flat_and_still_reads_minus_g_on_body_z() {
    let r = sensor_to_body(Rotation::None, Rotation::Roll180);
    // Chip flat, face up: it reads +1 g on its own z.
    let raw = Raw {
        accel: [0, 0, ACCEL_LSB_PER_G as i16],
        ..Default::default()
    };
    let s = to_sample(&raw, &r, [0.0; 3], 0, 0);
    assert!(close(s.accel_b, [0.0, 0.0, -G0]), "{:?}", s.accel_b);
}

#[test]
fn body_rate_signs() {
    let r = sensor_to_body(Rotation::None, Rotation::Roll180);
    let rate = |g: [i16; 3]| {
        to_sample(
            &Raw {
                gyro: g,
                ..Default::default()
            },
            &r,
            [0.0; 3],
            0,
            0,
        )
        .gyro_b
    };
    // Right wing down = rotation about +x (forward), same axis for chip and body: +p.
    assert!(rate([164, 0, 0])[0] > 0.0);
    // Nose up = +q about body y (right). Chip y points left, so the chip sees -y.
    assert!(rate([0, -164, 0])[1] > 0.0);
    // Nose right = +r about body z (down). Chip z points up, so the chip sees -z.
    assert!(rate([0, 0, -164])[2] > 0.0);
}

#[test]
fn bias_is_subtracted_from_gyro_b_only() {
    let raw = Raw {
        gyro: [164, 0, 0],
        ..Default::default()
    };
    let s = to_sample(&raw, &Mat3::IDENTITY, [10.0 * DEG, 0.0, 0.0], 0, 0);
    assert!(close(s.gyro_raw_b, [10.0 * DEG, 0.0, 0.0]));
    assert!(close(s.gyro_b, [0.0; 3]));
}

#[test]
fn clipping_and_invalid_data() {
    let at = |accel: [i16; 3], gyro: [i16; 3]| {
        let s = to_sample(
            &Raw {
                temp: 0,
                accel,
                gyro,
            },
            &Mat3::IDENTITY,
            [0.0; 3],
            0,
            0,
        );
        (s.valid, s.clip_count)
    };
    assert_eq!(at([0; 3], [0; 3]), (true, 0));
    assert_eq!(at([i16::MAX, 0, 0], [0; 3]), (true, 1));
    assert_eq!(at([0; 3], [0, -32767, 0]), (true, 1));
    assert_eq!(
        at([i16::MAX; 3], [i16::MAX; 3]),
        (true, 1),
        "one per sample"
    );
    // -32768 is the chip's "no data" marker.
    assert_eq!(at([i16::MIN, 0, 0], [0; 3]), (false, 0));
    assert_eq!(at([0; 3], [i16::MIN; 3]), (false, 0));
}

#[test]
fn gyro_bias_averages_while_still() {
    let mut b = GyroBias::new(100, 0.02);
    let mut out = None;
    for i in 0..100 {
        let noise = if i % 2 == 0 { 0.001 } else { -0.001 };
        out = b.add([0.01 + noise, -0.02, 0.003]);
    }
    let bias = out.expect("done after 100 samples");
    assert!(close(bias, [0.01, -0.02, 0.003]));
    assert_eq!(b.restarts(), 0);
    assert_eq!(b.add([5.0; 3]), Some(bias), "fixed once known");
}

#[test]
fn gyro_bias_restarts_on_motion() {
    let mut b = GyroBias::new(100, 0.02);
    for _ in 0..50 {
        assert_eq!(b.add([0.0; 3]), None);
    }
    assert_eq!(b.add([0.5, 0.0, 0.0]), None, "picked up");
    assert_eq!(b.restarts(), 1);
    for _ in 0..99 {
        assert_eq!(b.add([0.1, 0.0, 0.0]), None);
    }
    assert!(close(b.add([0.1, 0.0, 0.0]).unwrap(), [0.1, 0.0, 0.0]));
}

// ---------------------------------------------------------------------------
// Stage B: FIFO at 8 kHz.

fn fifo_init_traffic() -> Vec<T<u8>> {
    let mut t = Vec::new();
    t.extend(write(reg::REG_BANK_SEL, 0));
    t.extend(write(reg::DEVICE_CONFIG, 0x01));
    t.extend(write(reg::DRIVE_CONFIG, 0x03));
    t.extend(read(reg::WHO_AM_I, WHO_AM_I_VALUE));
    for (r, v) in CONFIG_FIFO {
        t.extend(write(r, v));
    }
    for (r, v) in CONFIG_FIFO {
        t.extend(read(r, v));
    }
    t.extend(write(reg::PWR_MGMT0, PWR_MGMT0_LN));
    t.extend(read(reg::PWR_MGMT0, PWR_MGMT0_LN));
    t.extend(write(reg::FIFO_CONFIG, 0x00));
    t.extend(write(reg::SIGNAL_PATH_RESET, FIFO_FLUSH));
    t.extend(write(reg::FIFO_CONFIG, FIFO_STREAM));
    t
}

#[test]
fn fifo_init_sends_the_documented_sequence() {
    let mut spi = SpiMock::new(&fifo_init_traffic());
    let mut delay = CheckedDelay::new(&[D::async_delay_ms(2), D::async_delay_ms(45)]);
    let mut buf = [0u8; BUF_LEN];
    let mut imu = Icm42688::new(spi.clone(), &mut buf);
    block_on(imu.init_fifo(&mut delay)).unwrap();
    spi.done();
    delay.done();
}

#[test]
fn fifo_config_values_match_the_datasheet() {
    let get = |r| CONFIG_FIFO.iter().find(|(a, _)| *a == r).unwrap().1;
    assert_eq!(
        CONFIG_FIFO[0],
        (reg::DRIVE_CONFIG, 0x03),
        "slew fixed first"
    );
    assert_eq!(get(reg::GYRO_CONFIG0), 0x03, "±2000 dps, 8 kHz");
    assert_eq!(get(reg::ACCEL_CONFIG0), 0x03, "±16 g, 8 kHz");
    assert_eq!(get(reg::INTF_CONFIG0) & 0x40, 0x40, "FIFO count in records");
    assert_eq!(
        get(reg::INTF_CONFIG0) & 0x30,
        0x30,
        "big-endian count and data"
    );
    let c1 = get(reg::FIFO_CONFIG1);
    assert_eq!(c1 & 0x07, 0x07, "accel + gyro + temp: packet 3");
    assert_eq!(c1 & 0x10, 0, "not the 20-byte high-res packet");
    assert_eq!(c1 & 0x20, 0x20, "watermark while count >= threshold");
    assert_eq!(get(reg::FIFO_CONFIG2), 8, "watermark 8 packets");
    assert_eq!(get(reg::FIFO_CONFIG3), 0);
    assert_eq!(get(reg::INT_SOURCE0), 0x04, "FIFO threshold on INT1");
    assert_eq!(get(reg::FIFO_CONFIG), 0x00, "bypassed until flushed");
    assert_eq!(FIFO_STREAM >> 6, 0b01, "stream-to-FIFO");
    assert_eq!(BUF_LEN, 1 + MAX_FIFO_PACKETS * FIFO_PACKET_LEN);
}

fn packet_bytes(header: u8, accel: [i16; 3], gyro: [i16; 3], temp: i8) -> Vec<u8> {
    let mut b = vec![header];
    for v in accel.iter().chain(&gyro) {
        b.extend(v.to_be_bytes());
    }
    b.push(temp as u8);
    b.extend([0x12, 0x34]); // timestamp, unused
    b
}

#[test]
fn fifo_count_and_burst_read() {
    let mut data = Vec::new();
    data.extend(packet_bytes(0x68, [1, 2, 3], [4, 5, 6], 7));
    data.extend(packet_bytes(0x6C, [-1, -2, -3], [-4, -5, -6], -7));
    let mut req = vec![reg::FIFO_DATA | 0x80];
    req.extend(vec![0u8; data.len()]);
    let mut resp = vec![0u8];
    resp.extend(&data);
    let mut spi = SpiMock::new(&[
        T::transaction_start(),
        T::transfer_in_place(vec![reg::FIFO_COUNTH | 0x80, 0, 0], vec![0, 0x00, 0x09]),
        T::transaction_end(),
        T::transaction_start(),
        T::transfer_in_place(req, resp),
        T::transaction_end(),
    ]);
    let mut buf = [0u8; BUF_LEN];
    let mut imu = Icm42688::new(spi.clone(), &mut buf);
    assert_eq!(block_on(imu.fifo_count()).unwrap(), 9);
    let mut out = [FifoPacket::default(); MAX_FIFO_PACKETS];
    block_on(imu.read_fifo(2, &mut out)).unwrap();
    assert_eq!(
        out[0],
        FifoPacket {
            header: 0x68,
            accel: [1, 2, 3],
            gyro: [4, 5, 6],
            temp: 7
        }
    );
    assert_eq!(out[1].gyro, [-4, -5, -6]);
    assert_eq!(out[1].temp, -7);
    assert!(out[0].is_valid() && out[1].is_valid());
    spi.done();
}

#[test]
fn packet_header_validity() {
    let p = |header: u8| FifoPacket {
        header,
        ..Default::default()
    };
    assert!(p(0x60).is_valid());
    assert!(p(0x6F).is_valid(), "timestamp/ODR-change bits don't matter");
    assert!(!p(0x80).is_valid(), "FIFO empty");
    assert!(!p(0xFF).is_valid());
    assert!(!p(0x40).is_valid(), "accel only");
    assert!(!p(0x70).is_valid(), "20-byte packet");
    let mut q = p(0x60);
    q.gyro[1] = i16::MIN;
    assert!(!q.is_valid(), "-32768 = no data");
}

fn group(accel: [i16; 3], gyro: [i16; 3]) -> Vec<FifoPacket> {
    vec![
        FifoPacket {
            header: 0x60,
            accel,
            gyro,
            temp: 0,
        };
        DECIMATION
    ]
}

#[test]
fn decimate_averages_and_scales() {
    let mut g = group([0; 3], [0; 3]);
    // Gyro x alternates 0 / 2 × 100 °/s: the mean is 100 °/s, the newest 200 °/s.
    let lsb100 = (GYRO_LSB_PER_DPS * 100.0) as i16;
    for (i, p) in g.iter_mut().enumerate() {
        p.gyro[0] = if i % 2 == 0 { 0 } else { 2 * lsb100 };
        p.accel[2] = ACCEL_LSB_PER_G as i16;
        p.temp = 21; // 21 / 2.07 + 25 ≈ 35.1 °C
    }
    let s = decimate(&g, &Mat3::IDENTITY, [0.0; 3], 99, 1);
    assert!(close(s.gyro_b, [100.0 * DEG, 0.0, 0.0]), "{:?}", s.gyro_b);
    assert!(
        close(s.gyro_raw_b, [200.0 * DEG, 0.0, 0.0]),
        "newest packet"
    );
    assert!(close(s.accel_b, [0.0, 0.0, G0]));
    assert!((s.temp_c - (21.0 / 2.07 + 25.0)).abs() < 1e-3);
    assert_eq!(
        (s.t_us, s.instance, s.valid, s.clip_count),
        (99, 1, true, 0)
    );
}

#[test]
fn decimate_rotates_and_subtracts_bias_from_gyro_b_only() {
    let r = sensor_to_body(Rotation::None, Rotation::Roll180);
    let g = group([0, 0, ACCEL_LSB_PER_G as i16], [164, 0, 0]);
    let s = decimate(&g, &r, [10.0 * DEG, 0.0, 0.0], 0, 0);
    assert!(
        close(s.accel_b, [0.0, 0.0, -G0]),
        "flat and still: -g on body z"
    );
    assert!(close(s.gyro_raw_b, [10.0 * DEG, 0.0, 0.0]));
    assert!(close(s.gyro_b, [0.0; 3]));
}

#[test]
fn decimate_counts_clipped_packets_and_rejects_bad_ones() {
    let mut g = group([0; 3], [0; 3]);
    g[2].accel[0] = i16::MAX;
    g[5].gyro[2] = -32767;
    g[5].accel[1] = i16::MAX; // same packet: counts once
    let s = decimate(&g, &Mat3::IDENTITY, [0.0; 3], 0, 0);
    assert_eq!((s.valid, s.clip_count), (true, 2));

    let mut bad = group([0; 3], [0; 3]);
    bad[7].header = 0x80;
    assert!(!decimate(&bad, &Mat3::IDENTITY, [0.0; 3], 0, 0).valid);
    assert!(!decimate(&[], &Mat3::IDENTITY, [0.0; 3], 5, 0).valid);
}
