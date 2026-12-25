//! STM32F76x/F77x.

use super::ResetCause;
use embassy_stm32::{bind_interrupts, dma, pac, peripherals};

/// The F767's maximum.
pub const CPU_HZ: u32 = 216_000_000;

/// SRAM2.
pub const DMA_REGION_BASE: u32 = 0x2007_C000;
pub const DMA_REGION_SIZE: u32 = 16 * 1024;

pub type Watchdog = peripherals::IWDG;

/// The F7 has no DMAMUX: TIM1_UP is wired to this stream only (RM0410 Table 28).
pub type MotorDma = peripherals::DMA2_CH5;
bind_interrupts!(pub struct MotorIrqs {
    DMA2_STREAM5 => dma::InterruptHandler<peripherals::DMA2_CH5>;
});

pub const PARAM_STORAGE: bool = true;
/// The sectors at the end of the flash, in single-bank mode.
pub const PARAM_SECTOR: usize = 256 * 1024;

/// Sector numbers mean other addresses in dual-bank mode, so an erase would
/// hit the wrong place. embassy doesn't check this on the F7.
pub fn param_flash_ok() -> bool {
    pac::FLASH.optcr().read().n_dbank()
}

/// Turn on the flash's ART accelerator and prefetch. They serve the ITCM
/// interface, where the code runs. The SRAMs are always clocked.
pub fn init_memory() {
    enable_flash_accelerator();
}

/// After `embassy_stm32::init`, which rewrites the whole of FLASH_ACR when it
/// sets the wait states. The ART cache may only be reset while it is off.
fn enable_flash_accelerator() {
    let acr = pac::FLASH.acr();
    acr.modify(|w| w.set_arten(false));
    acr.modify(|w| w.set_artrst(true));
    acr.modify(|w| w.set_artrst(false));
    acr.modify(|w| {
        w.set_prften(true);
        w.set_arten(true);
    });
}

pub fn take_reset_cause() -> ResetCause {
    // The F7 keeps the reset flags in RCC_CSR (RCC_RSR on the H7).
    let csr = pac::RCC.csr().read();
    // IWDGRSTF and PINRSTF; the metapac names them `wdgrstf` and `padrstf`.
    let cause = if csr.wdgrstf() {
        ResetCause::Watchdog
    } else if csr.sftrstf() {
        ResetCause::Software
    } else if csr.padrstf() && !csr.porrstf() {
        ResetCause::Pin
    } else if csr.porrstf() {
        ResetCause::PowerOn
    } else {
        ResetCause::Other
    };
    pac::RCC.csr().modify(|w| w.set_rmvf(true));
    cause
}
