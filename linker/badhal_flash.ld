/*
 * BadHAL linker script - STM32H750xB, execute from internal FLASH.
 *
 * Memory map (per ST RM0433 / DS12556):
 *   FLASH    0x08000000  128K   code + rodata, init images of everything below
 *   NULLPAGE 0x00000000    1K   vector table (ISR_VECT); first KiB of ITCM
 *   ITCMRAM  0x00000400   63K   FAST_CODE
 *   DTCMRAM  0x20000000  128K   FAST_DATA / FAST_BSS / stack (if BAD_STACK_DTCM)
 *   RAM_D1   0x24000000  512K   .data / .bss / heap / stack (default)
 *   RAM_D2   0x30000000  288K   (unused by default)
 *   RAM_D3   0x38000000   64K   (unused by default)
 *
 * Stack placement: top of RAM_D1, or top of DTCM when BAD_STACK_DTCM is
 * defined on the linker command line (see badhal_set_stack() in CMake).
 */

MEMORY
{
  FLASH    (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
  NULLPAGE (rw)  : ORIGIN = 0x00000000, LENGTH = 1K
  ITCMRAM  (xrw) : ORIGIN = 0x00000400, LENGTH = 63K
  DTCMRAM  (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
  RAM_D1   (xrw) : ORIGIN = 0x24000000, LENGTH = 512K
  RAM_D2   (xrw) : ORIGIN = 0x30000000, LENGTH = 288K
  RAM_D3   (xrw) : ORIGIN = 0x38000000, LENGTH = 64K
}
 
/* Memory region bounds */
badld_itcm_wnullpage_start = ORIGIN(ITCMRAM); /* ITCM without the null page */

badld_itcm_start   = ORIGIN(NULLPAGE);
badld_itcm_end     = ORIGIN(ITCMRAM) + LENGTH(ITCMRAM);
badld_dtcm_start   = ORIGIN(DTCMRAM);
badld_dtcm_end     = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);
badld_ram_d1_start = ORIGIN(RAM_D1);
badld_ram_d1_end   = ORIGIN(RAM_D1) + LENGTH(RAM_D1);
badld_ram_d2_start = ORIGIN(RAM_D2);
badld_ram_d2_end   = ORIGIN(RAM_D2) + LENGTH(RAM_D2);
badld_ram_d3_start = ORIGIN(RAM_D3);
badld_ram_d3_end   = ORIGIN(RAM_D3) + LENGTH(RAM_D3);

ENTRY(Reset_Handler)

/* Top of stack = top of RAM_D1 or DTCM */
_estack = DEFINED(BAD_STACK_DTCM) ? badld_dtcm_end : badld_ram_d1_end;

/* Minimum heap/stack the linker should reserve before complaining */
_Min_Heap_Size  = 0x200;
_Min_Stack_Size = 0x400;

SECTIONS
{
  /*
   * ISR_VECT: must stay first, so that its load address is the start of FLASH.
   * The core boots from that copy; startup then copies it into the null page.
   */
  .isr_vector :
  {
    _svectors = .;
    KEEP(*(.isr_vector))
    . = ALIGN(4);
    _evectors = .;
  } > NULLPAGE AT> FLASH

  _sivectors = LOADADDR(.isr_vector);
  ASSERT(_sivectors == ORIGIN(FLASH), "vector table must be first in FLASH")

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } > FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } > FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    KEEP(*(.data))
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > RAM_D1 AT> FLASH

  /* FAST_CODE */
  .fast_code :
  {
    . = ALIGN(8);
    _sfast_code = .;
    *(.fast_code)
    *(.fast_code.*)
    . = ALIGN(8);
    _efast_code = .;
  } > ITCMRAM AT> FLASH

  _sifast_code = LOADADDR(.fast_code);

  /* FAST_DATA */
  .fast_data :
  {
    . = ALIGN(8);
    _sfast_data = .;
    *(.fast_data)
    *(.fast_data.*)
    . = ALIGN(8);
    _efast_data = .;
  } > DTCMRAM AT> FLASH

  _sifast_data = LOADADDR(.fast_data);

  /* FAST_BSS; must come before .bss, which would match it too */
  .fast_bss (NOLOAD) :
  {
    . = ALIGN(8);
    _sfast_bss = .;
    *(.bss..fast)
    . = ALIGN(8);
    _efast_bss = .;
  } > DTCMRAM

  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } > RAM_D1

  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + (DEFINED(BAD_STACK_DTCM) ? 0 : _Min_Stack_Size);
    . = ALIGN(8);
  } > RAM_D1

  ASSERT(!DEFINED(BAD_STACK_DTCM) || _efast_bss + _Min_Stack_Size <= _estack,
         "FAST_DATA/FAST_BSS leave no room for the stack in DTCM")

  /DISCARD/ :
  {
    libc.a ( * )
    libm.a ( * )
    libgcc.a ( * )

    /* Unwind info; nothing uses it (gdb has .debug_frame). Don't leave it
     * unplaced: lld puts it after the vector table, breaking the .bin */
    *(.ARM.exidx*)
    *(.ARM.extab*)
  }

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
