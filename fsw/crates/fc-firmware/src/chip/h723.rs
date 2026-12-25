//! STM32H72x/H73x.

use super::ResetCause;
use embassy_stm32::{bind_interrupts, dma, pac, peripherals};

pub const CPU_HZ: u32 = 520_000_000;

/// D2 SRAM1+2. DMA1 and DMA2 can't reach DTCM, where the stack is.
pub const DMA_REGION_BASE: u32 = 0x3000_0000;
pub const DMA_REGION_SIZE: u32 = 32 * 1024;

pub type Watchdog = peripherals::IWDG1;

/// Any stream would do (DMAMUX).
pub type MotorDma = peripherals::DMA2_CH0;
bind_interrupts!(pub struct MotorIrqs {
    DMA2_STREAM0 => dma::InterruptHandler<peripherals::DMA2_CH0>;
});

/// Off until it has been tested on a board. Parameters can be changed over the
/// link but not saved, so they are back at the defaults after a reset.
/// To turn it on:
/// - reserve two sectors in `memory.x` (one so far), so one can be erased
///   while the other still holds the current set;
/// - make the reads survive a save cut off by a power loss. The H7's flash
///   has ECC, and reading a half-written word raises a bus fault, at every
///   boot.
pub const PARAM_STORAGE: bool = false;
pub const PARAM_SECTOR: usize = 128 * 1024;

pub fn param_flash_ok() -> bool {
    true
}

/// SRAM1/2 clocks. embassy doesn't enable them, and the reset handler never
/// touches `.dma_buffers` (NOLOAD), so nothing reads them before this.
pub fn init_memory() {
    pac::RCC.ahb2enr().modify(|w| {
        w.set_sram1en(true);
        w.set_sram2en(true);
    });
    // Read back so the enable has reached the RCC before the first access.
    let _ = pac::RCC.ahb2enr().read();
    cortex_m::asm::dsb();
}

pub fn take_reset_cause() -> ResetCause {
    let rsr = pac::RCC.rsr().read();
    let cause = if rsr.iwdg1rstf() {
        ResetCause::Watchdog
    } else if rsr.sftrstf() {
        ResetCause::Software
    } else if rsr.pinrstf() && !rsr.porrstf() {
        ResetCause::Pin
    } else if rsr.porrstf() {
        ResetCause::PowerOn
    } else {
        ResetCause::Other
    };
    pac::RCC.rsr().modify(|w| w.set_rmvf(true));
    cause
}
