//! Put this board's `memory.x` where the linker looks for it.
//!
//! cortex-m-rt's `link.x` does `INCLUDE memory.x`, and rustc runs the linker
//! from the workspace root, so the file has to be on the link search path.

use std::{env, fs, path::PathBuf};

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy("memory.x", out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");
}
