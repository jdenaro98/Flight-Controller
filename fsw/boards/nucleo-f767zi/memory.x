/* NUCLEO-F767ZI memory map (STM32F767ZI, single-bank flash: nDBANK = 1, the
 * factory default).
 *
 * Same layout idea as the H723 board:
 * - Stack in DTCM: never cached, and an overflow faults off the bottom of it
 *   instead of silently overwriting .bss.
 * - Code runs through the flash's ITCM interface (0x0020_0000 is the same
 *   flash as 0x0800_0000), where the ART accelerator and prefetch work
 *   (src/memory.rs). Through the normal interface the 16 KB I-cache can't
 *   hold a control step, and the worst step took 124 us instead of 94.
 *   Constants stay on the normal interface: DMA can't read the ITCM one.
 * - DMA buffers in `.dma_buffers`, here SRAM2 (16 KB), which the MPU makes
 *   non-cacheable (src/memory.rs), so DMA and the D-cache never disagree.
 *   Unlike the H7, the F7's DMA can reach every RAM, DTCM included; SRAM2 is
 *   used so the "DMA buffers live in one non-cacheable region" rule stays.
 */
MEMORY
{
    /* 2 MB flash: 4 x 32 KB, 1 x 128 KB, 7 x 256 KB sectors. The last two
       256 KB sectors hold the stored parameters (M7, src/params.rs), out of
       the linker's reach. Two, so one can be erased while the other still
       holds the current set. */
    FLASH  : ORIGIN = 0x08000000, LENGTH = 256K  /* vectors, constants, .data's image */
    CODE   : ORIGIN = 0x00240000, LENGTH = 1280K /* .code, as the CPU fetches it */
    CODE_LOAD : ORIGIN = 0x08040000, LENGTH = 1280K /* the same flash, as it is programmed */
    /* Only ever read here, not through ITCM: ART would keep old contents. */
    PARAMS : ORIGIN = 0x08180000, LENGTH = 512K

    ITCM   : ORIGIN = 0x00000000, LENGTH = 16K
    DTCM   : ORIGIN = 0x20000000, LENGTH = 128K  /* stack; fastest, never cached */
    RAM    : ORIGIN = 0x20020000, LENGTH = 368K  /* SRAM1: .data, .bss, .uninit */
    SRAM2  : ORIGIN = 0x2007C000, LENGTH = 16K   /* .dma_buffers, non-cacheable */
}

/* Stack at the top of DTCM, growing down. */
_stack_start = ORIGIN(DTCM) + LENGTH(DTCM);
_stack_end = ORIGIN(DTCM);

/* Start and size of the two parameter sectors, for src/params.rs. */
_params_start = ORIGIN(PARAMS);
_params_size = LENGTH(PARAMS);

SECTIONS
{
    /* All code but the reset handler. CODE and CODE_LOAD start at the same
       flash address, so running and programmed addresses stay in step. */
    .code : ALIGN(8)
    {
        *(.text .text.*);
        . = ALIGN(8);
    } > CODE AT> CODE_LOAD
}
INSERT BEFORE .text;

ASSERT(ADDR(.code) - 0x00200000 == LOADADDR(.code) - 0x08000000,
    "memory.x: .code must run where it is programmed");

SECTIONS
{
    /* NOLOAD: the reset handler doesn't touch it. Contents start undefined;
       use the `dma_buffer!` macro, which initialises each buffer. Inserted
       after .uninit so cortex-m-rt's .bss zeroing never reaches it. */
    .dma_buffers (NOLOAD) : ALIGN(32)
    {
        *(.dma_buffers .dma_buffers.*);
        . = ALIGN(32);
    } > SRAM2
}
INSERT AFTER .uninit;
