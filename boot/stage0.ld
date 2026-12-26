/* stage0.c: the entry runs from flash, everything else is copied to RAM. */
ENTRY(_start)
MEMORY
{
	FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 4K
	RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 2K	/* the application's .highcode is larger */
}
_stack_top = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS
{
	.init : { KEEP(*(.init)) . = ALIGN(4); _ram_lma = .; } >FLASH
	.text : { _ram_start = .; *(.text .text.* .rodata .rodata.* .srodata .srodata.*) . = ALIGN(4); _ram_end = .; } >RAM AT>FLASH
	.data : { *(.data .data.* .sdata .sdata.* .bss .bss.* .sbss .sbss.* COMMON) } >RAM
	ASSERT(SIZEOF(.data) == 0, "stage-0 has no .data / .bss set-up")
	ASSERT(_ram_end <= ORIGIN(RAM) + 512, "stage-0: 1 KB CRC table + stack need the rest")
}
