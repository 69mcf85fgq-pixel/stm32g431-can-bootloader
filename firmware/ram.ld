/* STM32G431CBU6: 16 KiB SRAM1 + 6 KiB SRAM2. No mapped Flash. */
ENTRY(Reset_Handler)
MEMORY {
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 22K
  CCM (rw)  : ORIGIN = 0x10000000, LENGTH = 10K
}
PHDRS { code PT_LOAD FLAGS(5); ram PT_LOAD FLAGS(6); }
SECTIONS {
  .vectors : { KEEP(*(.isr_vector)) } >RAM :code
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } >RAM :code
  .data : { *(.data*) . = ALIGN(4); } >RAM :ram
  .bss (NOLOAD) : { . = ALIGN(8); __bss_start = .; *(.bss*) *(COMMON) . = ALIGN(8); __bss_end = .; } >RAM :ram
  ASSERT(. <= 0x20004F00, "image too large for SRAM test")
  .diag 0x20004F00 (NOLOAD) : { KEEP(*(.diag)) } >RAM :ram
  ASSERT(. <= 0x20005000, "diagnostic area overflow")
  __stack_top = ORIGIN(RAM) + LENGTH(RAM);
  .staging (NOLOAD) : { KEEP(*(.staging)) } >CCM :NONE
  ASSERT(SIZEOF(.staging) == 10240, "CCM size mismatch")
  /DISCARD/ : { *(.comment) *(.ARM.exidx*) *(.ARM.extab*) }
}
