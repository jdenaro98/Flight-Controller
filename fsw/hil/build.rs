//! macOS records a library's path in whatever links to it. Point that at
//! `target/<profile>/`, where cargo leaves the finished library, so Simulink's
//! simulation target finds it without a search path.

use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CARGO_TARGET_DIR");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("macos") {
        return;
    }
    let var = |k| std::env::var(k).expect("set by cargo");
    let target = std::env::var("CARGO_TARGET_DIR").map_or_else(
        |_| PathBuf::from(var("CARGO_MANIFEST_DIR")).join("../target"),
        PathBuf::from,
    );
    let target = target.canonicalize().unwrap_or(target);
    println!(
        "cargo:rustc-cdylib-link-arg=-Wl,-install_name,{}/{}/libfc_hil.dylib",
        target.display(),
        var("PROFILE")
    );
}
