//! What differs between the chip families, one module each, picked by feature.
//! Each has the same items:
//!
//! - `CPU_HZ`: core clock. The board's `config()` must set up this rate.
//! - `DMA_REGION_BASE`, `DMA_REGION_SIZE`: the RAM for DMA buffers. Must match
//!   the board's `memory.x`.
//! - `Watchdog`: the watchdog peripheral.
//! - `MotorDma`, `MotorIrqs`: the DMA stream for the TIM1 update burst (DShot),
//!   with its interrupt.
//! - `PARAM_STORAGE`, `PARAM_SECTOR`: whether parameters are stored in flash,
//!   and the sector size there.
//! - `param_flash_ok()`: whether the flash is laid out as expected.
//! - `init_memory()`: runs before the MPU and the caches are turned on.
//! - `take_reset_cause()`: reads and clears the reset flags.

#[cfg(feature = "f767")]
mod f767;
#[cfg(feature = "f767")]
pub use f767::*;

#[cfg(feature = "h723")]
mod h723;
#[cfg(feature = "h723")]
pub use h723::*;

/// Why the chip last reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetCause {
    Watchdog,
    Software,
    Pin,
    PowerOn,
    Other,
}
