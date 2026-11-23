//! Flight software apps: state estimation, control, mixing and flight modes.
//! Pure logic with no hardware access, so it builds and is unit-tested on the
//! host and runs in the SIL harness against the Simulink models.
#![no_std]
// The ported models keep MATLAB's shape on purpose, so a line can be checked
// against its `.m` source: `x.max(lo).min(hi)` (MATLAB min/max; unlike
// `f32::clamp` it never panics and turns a NaN input into a bound), indexed
// loops over the axes, and `!(a > b)` where a NaN must take the safe branch.
#![allow(clippy::manual_clamp, clippy::needless_range_loop, clippy::neg_cmp_op_on_partial_ord)]

pub mod allocation;
pub mod bench;
pub mod control;
pub mod control_loop;
pub mod estimator;
pub mod math;
pub mod modes;
pub mod telemetry;
