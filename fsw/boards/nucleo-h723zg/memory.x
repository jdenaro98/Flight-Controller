/* NUCLEO-H723ZG memory map (STM32H723ZG, default TCM/AXI option bytes).
 *
 * Replaces the one embassy-stm32 generates with its `memory-x` feature, which
 * put the stack, .data and .bss all in cacheable AXI SRAM. See FW-1 WP1.
 *
 * Rules:
 * - DMA1/DMA2 cannot reach DTCM. Never hand DMA a stack buffer.
 * - DMA buffers go in `.dma_buffers` (D2 SRAM1+2). The MPU makes that region
 *   non-cacheable (src/memory.rs), so DMA and the D-cache never disagree.
 * - SPI6, I2C4, LPUART1 and ADC3 use the BDMA, which only reaches SRAM4.
 *   The pin plan avoids them, so SRAM4 is unused for now.
 */
MEMORY
{
    /* 1 MB flash, 8 x 128 KB sectors. The last sector is kept out of the
       linker's reach so parameter storage (M7) never has to be carved out. */
    FLASH  : ORIGIN = 0x08000000, LENGTH = 896K
    PARAMS : ORIGIN = 0x080E0000, LENGTH = 128K

    ITCM   : ORIGIN = 0x00000000, LENGTH = 64K
    DTCM   : ORIGIN = 0x20000000, LENGTH = 128K  /* stack; fastest, never cached, no DMA */
    RAM    : ORIGIN = 0x24000000, LENGTH = 320K  /* AXI SRAM: .data, .bss, .uninit */
    SRAM12 : ORIGIN = 0x30000000, LENGTH = 32K   /* D2 SRAM1+2: .dma_buffers, non-cacheable */
    SRAM4  : ORIGIN = 0x38000000, LENGTH = 16K   /* D3, BDMA-reachable; unused */
}

/* Stack at the top of DTCM, growing down. Overflowing it runs off the bottom
   of DTCM into unmapped space and faults, instead of silently overwriting
   .bss the way a stack at the top of RAM would. */
_stack_start = ORIGIN(DTCM) + LENGTH(DTCM);
_stack_end = ORIGIN(DTCM);

/* Start and size of the reserved parameter sector, for fc-params later. */
_params_start = ORIGIN(PARAMS);
_params_size = LENGTH(PARAMS);

SECTIONS
{
    /* NOLOAD: the reset handler doesn't touch it, because the SRAM1/2 clocks
       are only switched on in main (memory::init). Contents start undefined;
       use the `dma_buffer!` macro, which initialises each buffer.
       Inserted after .uninit, not .bss: cortex-m-rt sets __ebss right after
       .bss, so a section there makes the reset handler zero everything from
       AXI SRAM up to 0x3000_0000 and bus-fault on the gap. */
    .dma_buffers (NOLOAD) : ALIGN(32)
    {
        *(.dma_buffers .dma_buffers.*);
        . = ALIGN(32);
    } > SRAM12
}
INSERT AFTER .uninit;
