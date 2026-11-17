//! Helpers shared by the vector tests.
#![allow(dead_code)]

use fc_core::allocation::Mixer;
use fc_vectors::Params;
pub use fc_vectors::params::*;

pub fn mixer(j: &Params) -> Mixer {
    let b = j.nums("B");
    let m = j.nums("M");
    Mixer {
        b: core::array::from_fn(|r| core::array::from_fn(|i| b[r * 8 + i] as f32)),
        m: core::array::from_fn(|i| core::array::from_fn(|c| m[i * 4 + c] as f32)),
        tn_min: j.f32("tn_min"),
    }
}
