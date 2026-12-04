/* NUCLEO-F767ZI memory map (STM32F767ZI, single-bank flash: nDBANK = 1, the
 * factory default).
 *
 * Same layout idea as the H723 board:
 * - Stack in DTCM: never cached, and an overflow faults off the bottom of it
 *   instead of silently overwriting .bss.
 * - DMA buffers in `.dma_buffers`, here SRAM2 (16 KB), which the MPU makes
 *   non-cacheable (src/memory.rs), so DMA and the D-cache never disagree.
 *   Unlike the H7, the F7's DMA can reach every RAM, DTCM included; SRAM2 is
 *   used so the "DMA buffers live in one non-cacheable region" rule stays.
 */
MEMORY
{
    /* 2 MB flash: 4 x 32 KB, 1 x 128 KB, 7 x 256 KB sectors. The last 256 KB
       sector is kept out of the linker's reach for parameter storage (M7). */
    FLASH  : ORIGIN = 0x08000000, LENGTH = 1792K
    PARAMS : ORIGIN = 0x081C0000, LENGTH = 256K

    ITCM   : ORIGIN = 0x00000000, LENGTH = 16K
    DTCM   : ORIGIN = 0x20000000, LENGTH = 128K  /* stack; fastest, never cached */
    RAM    : ORIGIN = 0x20020000, LENGTH = 368K  /* SRAM1: .data, .bss, .uninit */
    SRAM2  : ORIGIN = 0x2007C000, LENGTH = 16K   /* .dma_buffers, non-cacheable */
}

/* Stack at the top of DTCM, growing down. */
_stack_start = ORIGIN(DTCM) + LENGTH(DTCM);
_stack_end = ORIGIN(DTCM);

/* Start and size of the reserved parameter sector, for fc-params later. */
_params_start = ORIGIN(PARAMS);
_params_size = LENGTH(PARAMS);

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
