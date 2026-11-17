//! Flight software apps: state estimation, control, mixing and flight modes.
//! Pure logic with no hardware access, so it builds and is unit-tested on the
//! host and runs in the SIL harness against the Simulink models.
#![no_std]

pub mod bench;
pub mod control_loop;
pub mod estimator;
pub mod math;
