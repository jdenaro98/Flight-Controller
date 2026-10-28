//! Memory setup that has to happen before the first DMA transfer: D2 SRAM
//! clocks, MPU regions, then the caches. Layout is in `memory.x`.
//!
//! embassy-stm32 does no cache maintenance for DMA. Rather than cleaning and
//! invalidating around every transfer, every DMA buffer lives in D2 SRAM1+2,
//! which the MPU marks non-cacheable. Get buffers with [`dma_buffer!`].

use core::sync::atomic::{AtomicBool, Ordering};

use cortex_m::peripheral::{CPUID, MPU, SCB};

/// D2 SRAM1+2, the `.dma_buffers` region. Must match `memory.x` and MPU region 1
/// in `hw/nucleo-h723zg/FlightController.ioc`.
pub const DMA_REGION_BASE: u32 = 0x3000_0000;
pub const DMA_REGION_SIZE: u32 = 32 * 1024;

/// Set once SRAM1/2 are clocked and the MPU is on. `dma_buffer!` checks it.
pub static DMA_REGION_READY: AtomicBool = AtomicBool::new(false);

// MPU_CTRL
const CTRL_ENABLE: u32 = 1 << 0;
const CTRL_PRIVDEFENA: u32 = 1 << 2; // default memory map wherever no region applies

// MPU_RASR fields
const RASR_ENABLE: u32 = 1 << 0;
const fn rasr_size(log2_bytes: u32) -> u32 {
    (log2_bytes - 1) << 1
}
const fn rasr_srd(mask: u8) -> u32 {
    (mask as u32) << 8
}
const RASR_B: u32 = 1 << 16;
const RASR_C: u32 = 1 << 17;
const RASR_S: u32 = 1 << 18;
const fn rasr_tex(tex: u32) -> u32 {
    tex << 19
}
const RASR_AP_NONE: u32 = 0b000 << 24;
const RASR_AP_FULL: u32 = 0b011 << 24;
const RASR_XN: u32 = 1 << 28;

/// Region 0: ST's default background region. 4 GB, no access, but with
/// subregions 0, 1, 2 and 7 disabled (0x87), so code, SRAM, peripherals and
/// the system area fall through to the default map. What's left (0x6000_0000
/// to 0xDFFF_FFFF, the FMC/OCTOSPI windows) faults instead of letting the
/// M7 speculatively read external memory that isn't there.
const REGION0_RASR: u32 =
    RASR_XN | RASR_AP_NONE | rasr_tex(0) | RASR_S | rasr_srd(0x87) | rasr_size(32) | RASR_ENABLE;

/// Region 1: D2 SRAM1+2, 32 KB. Normal memory, non-cacheable (TEX=1, C=0,
/// B=0), shareable, full access, no execution.
const REGION1_RASR: u32 =
    RASR_XN | RASR_AP_FULL | rasr_tex(1) | RASR_S | rasr_size(15) | RASR_ENABLE;

const _: () = assert!(
    DMA_REGION_SIZE == 1 << 15,
    "rasr_size(15) in REGION1_RASR assumes a 32 KB region"
);
const _: () = assert!(
    DMA_REGION_BASE.is_multiple_of(DMA_REGION_SIZE),
    "an MPU region must be aligned to its size"
);
// Keep the explicit "cacheable/bufferable off" visible to readers.
const _: () = assert!(REGION1_RASR & (RASR_C | RASR_B) == 0);

/// Clock the D2 SRAMs, program the MPU, then turn on the I- and D-caches.
/// Call once, after `embassy_stm32::init` and before any DMA transfer.
pub fn init(scb: &mut SCB, cpuid: &mut CPUID, mpu: &mut MPU) {
    // SRAM1/2 clocks. embassy doesn't enable them, and the reset handler
    // never touches `.dma_buffers` (NOLOAD), so nothing reads them before this.
    embassy_stm32::pac::RCC.ahb2enr().modify(|w| {
        w.set_sram1en(true);
        w.set_sram2en(true);
    });
    // Read back so the enable has reached the RCC before the first access.
    let _ = embassy_stm32::pac::RCC.ahb2enr().read();
    cortex_m::asm::dsb();

    configure_mpu(mpu);

    scb.enable_icache();
    scb.enable_dcache(cpuid);

    DMA_REGION_READY.store(true, Ordering::Release);
}

fn configure_mpu(mpu: &mut MPU) {
    cortex_m::asm::dmb();
    // SAFETY: the MPU is off while regions are written, and the regions only
    // restrict addresses this firmware never uses (region 0) or relax the
    // cache policy of RAM nothing has touched yet (region 1).
    unsafe {
        mpu.ctrl.write(0);

        mpu.rnr.write(0);
        mpu.rbar.write(0x0000_0000);
        mpu.rasr.write(REGION0_RASR);

        mpu.rnr.write(1);
        mpu.rbar.write(DMA_REGION_BASE);
        mpu.rasr.write(REGION1_RASR);

        mpu.ctrl.write(CTRL_ENABLE | CTRL_PRIVDEFENA);
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
}

/// A `&'static mut` buffer in the non-cacheable DMA region, initialised to
/// `$init`. Each expansion site hands out its buffer once; a second call
/// panics. Use only after [`init`].
///
/// ```ignore
/// let rx: &'static mut [u8; 64] = dma_buffer!([u8; 64] = [0; 64]);
/// ```
macro_rules! dma_buffer {
    ($ty:ty = $init:expr) => {{
        use core::mem::MaybeUninit;
        use core::sync::atomic::{AtomicBool, Ordering};

        #[link_section = ".dma_buffers"]
        static mut BUF: MaybeUninit<$ty> = MaybeUninit::uninit();
        // In normal RAM: `.dma_buffers` isn't zeroed at reset, so a flag in it
        // would start as garbage.
        static TAKEN: AtomicBool = AtomicBool::new(false);

        assert!(
            $crate::memory::DMA_REGION_READY.load(Ordering::Acquire),
            "dma_buffer! used before memory::init"
        );
        assert!(
            !TAKEN.swap(true, Ordering::AcqRel),
            "dma_buffer! taken twice"
        );

        // SAFETY: TAKEN guarantees this is the only reference ever created.
        let buf: &'static mut MaybeUninit<$ty> = unsafe { &mut *core::ptr::addr_of_mut!(BUF) };
        let addr = buf.as_ptr() as u32;
        debug_assert!(
            ($crate::memory::DMA_REGION_BASE
                ..$crate::memory::DMA_REGION_BASE + $crate::memory::DMA_REGION_SIZE)
                .contains(&addr),
            "dma_buffer! landed outside the DMA region; check memory.x"
        );
        buf.write($init)
    }};
}
pub(crate) use dma_buffer;
