/* STM32H743 memory map (RM0433, "Memory map and register boundary addresses"). */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 2048K
  /* DTCM: the stack alone, from its top down. An overflow runs off its bottom into reserved
     space and faults at once, instead of overwriting statics. */
  DTCM  : ORIGIN = 0x20000000, LENGTH = 128K
  /* AXI SRAM: statics (.data, .bss, RTIC's resources). The DMA controllers reach it; they
     don't reach DTCM. */
  RAM   : ORIGIN = 0x24000000, LENGTH = 512K
}

_stack_start = ORIGIN(DTCM) + LENGTH(DTCM);
_stack_end = ORIGIN(DTCM);
