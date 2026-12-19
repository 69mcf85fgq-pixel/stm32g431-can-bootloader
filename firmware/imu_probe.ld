MEMORY { RAM (rx) : ORIGIN = 0x20000000, LENGTH = 8K }
SECTIONS {
 .vectors : { KEEP(*(.isr_vector)) } >RAM
 .text : { *(.text*) *(.rodata*) . = ALIGN(4); } >RAM
 .unused : { *(.data*) *(.bss*) *(COMMON) } >RAM
 ASSERT(SIZEOF(.unused)==0, "probe requires static initialization")
 /DISCARD/ : { *(.comment) *(.ARM.exidx*) *(.ARM.extab*) }
}
