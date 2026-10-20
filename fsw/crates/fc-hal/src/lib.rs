//! The contract between the flight software and a board: the traits a board
//! crate implements (IMU, GPS, compass, motor outputs, ...). The flight
//! software only ever talks to hardware through these.
#![no_std]
