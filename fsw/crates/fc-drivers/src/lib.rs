//! Sensor and actuator drivers (ICM-42688, u-blox GPS, QMC5883L, BMP388, DShot, CRSF, ...) written against the
//! embedded-hal traits, so they work on any chip that provides those traits.
//!
//! Each driver splits into the bus part (async, talks to the chip) and pure
//! functions that turn raw readings into ICD-001 messages, which carry the
//! tests: scaling, rotation into body frame, clipping and validity.
#![no_std]

pub mod bmp388;
pub mod crsf;
pub mod dshot;
pub mod gyro_bias;
pub mod icm42688;
pub mod qmc5883l;
pub mod ubx;
