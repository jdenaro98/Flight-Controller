//! The contract between the flight software and a board: the traits a board
//! crate implements (IMU, GPS, compass, motor outputs, ...). The flight
//! software only ever talks to hardware through these.
//!
//! FW-1 WP3 keeps this thin on purpose: the sensor rotation type now, board
//! traits when a second board shows up. Drivers take `embedded-hal-async`
//! traits directly.
#![no_std]

pub mod rotation;

pub use rotation::{Mat3, Rotation};
