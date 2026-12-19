/* --defsym=ORIGIN_CODE supplied per target. SRAM1 is retained across
 * software reset for the transfer, SRAM2 holds normal data and stack. */
ENTRY(Reset_Handler)
MEMORY {
 ROM (rx) : ORIGIN = ORIGIN_CODE, LENGTH = 16K
 DATA (rw) : ORIGIN = 0x20004000, LENGTH = 4K
 STAGE (rw) : ORIGIN = 0x20000000, LENGTH = 16K
 CCM (rw) : ORIGIN = 0x10000000, LENGTH = 10K
 DIAG (rw) : ORIGIN = 0x20005000, LENGTH = 256
}
SECTIONS {
 .vectors : { KEEP(*(.isr_vector)) } >ROM
 .header ORIGIN_CODE+0x200 : { KEEP(*(.app_header)) } >ROM
 .text : { *(.text*) *(.rodata*) . = ALIGN(4); } >ROM
 .data : { . = ALIGN(4); __data_start = .; *(.data*) . = ALIGN(4); __data_end = .; } >DATA AT>ROM
 __data_load = LOADADDR(.data);
 .bss (NOLOAD) : { . = ALIGN(8); __bss_start = .; *(.bss*) *(COMMON) . = ALIGN(8); __bss_end = .; } >DATA
 .diag (NOLOAD) : { KEEP(*(.diag)) } >DIAG
 .staging (NOLOAD) : { KEEP(*(.staging)) } >STAGE
 .sense_stack (NOLOAD) : { KEEP(*(.sense_stack)) } >CCM
 __stack_top = 0x20005800;
 ASSERT(SIZEOF(.vectors) <= 512, "vector table exceeds reservation")
 ASSERT(__bss_end <= 0x20005000, "RAM overflow")
 ASSERT(ORIGIN_CODE == 0x08000000 || (SIZEOF(.header)==16 && SIZEOF(.staging)==16384), "missing app structures")
 /DISCARD/ : { *(.comment) *(.ARM.exidx*) *(.ARM.extab*) }
}
