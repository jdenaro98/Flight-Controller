//! Runtime parameters: airframe layout, sensor orientation, gains. This is
//! what lets the same firmware fly different hardware without recompiling.
//!
//! FW-3 (M5): one struct per ICD-005 parameter group, with the Simulink
//! models' values as defaults (`models/fsw/*_params.m`, the 7" quad-X
//! placeholders). The vector tests in `fc-core` check every default against
//! the params JSON the models export, so the two can't drift silently.
//! Persistent storage and the single-source generator are M7.
#![no_std]

pub mod alloc;
pub mod att;
pub mod est;
pub mod ml;
pub mod pos;
pub mod rate;

pub use alloc::AllocParams;
pub use att::AttParams;
pub use est::EstParams;
pub use ml::MlParams;
pub use pos::PosParams;
pub use rate::RateParams;
