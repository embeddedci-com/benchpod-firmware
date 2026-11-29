/* The first-stage loader (loader/loader.c, src/fw_image.h): internal flash sectors 0..2. Its RAM
   is the bottom of SRAM, far below the app's .noinit records (boot guard, fault record, the DFU
   flag), which survive the loader untouched: the app's linker script asserts it. */
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 24K
  RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 24K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } >FLASH
  .fw_info (ORIGIN(FLASH) + 0x400) : { KEEP(*(.fw_info)) } >FLASH
  ASSERT(SIZEOF(.fw_info) == 16, "loader fw_info block missing or resized")
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } >FLASH
  .ARM.exidx : { *(.ARM.exidx*) } >FLASH
  _sidata = LOADADDR(.data);
  .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } >RAM AT> FLASH
  .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } >RAM
  ASSERT(_ebss + 0x1800 <= _estack, "loader: less than 6 KB of stack left")
  /DISCARD/ : { *(.ARM.attributes) *(.comment) }
}
