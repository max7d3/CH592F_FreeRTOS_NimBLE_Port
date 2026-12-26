/*
 * CH592 linker script, derived from WCH's Ld/Link.ld in the CH592 EVT.
 *
 * Memory map, shared by stage-0, the application and the DFU app (boot/image.h):
 *   0x00000000    4K  stage-0
 *   0x00001000  316K  application slot: 64-byte header, code, 40-byte trailer
 *   0x00050000  128K  DFU app, no header
 *   0x00070000   32K  DataFlash, not linked into, reached with flash commands (device/hal/wch_df.c)
 *   0x20000000   26K  RAM
 *
 * RAM, from the bottom: .highcode, .data, .bss, .noinit, free, interrupt stack (its bottom holds
 * the overlay). .highcode is stored in flash and copied by startup_CH592.S. It holds what must be
 * fast, because code in flash runs 3-7 times slower, or must run while the flash is busy or off:
 *   - the vector table and the default handlers,
 *   - every __HIGH_CODE function,
 *   - NimBLE's RX -> TX helpers (nimble_hot.ld),
 *   - the kernel functions of the interrupt entry, the context switch and the tick.
 */

ENTRY( _start )

/*
 * Interrupt stack at the top of RAM; the link fails if .bss or .noinit runs into it. main() runs on
 * it until the scheduler starts (peak 828 B, in nimble_port_init()). From then on every peripheral
 * handler and the scheduler run on it (264 B measured, ~530 B in the deepest path). Its bottom also
 * holds the overlay (below). Task stacks are separate (xTaskCreateStatic).
 */
__stack_size = 1280;

PROVIDE( _stack_size = __stack_size );

/*
 * FLASH: the application slot without the 64-byte header and the 40-byte trailer, which
 * tools/build.py adds. With DFU_SLOT (dfu_app/project.toml) the DFU app's slot, up to the end of the
 * code flash. Stage-0 checks the application's header and starts the code at its first byte.
 */
MEMORY
{
	FLASH (rx)  : ORIGIN = DEFINED(DFU_SLOT) ? 0x50000 : 0x1040, LENGTH = DEFINED(DFU_SLOT) ? 128K : 0x50000 - 0x1040 - 40
	RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 26K
}

SECTIONS
{
	/* _start: must stay at the first address of FLASH, stage-0 jumps there. */
	.init :
	{
		_sinit = .;
		. = ALIGN(4);
		KEEP(*(SORT_NONE(.init)))
		. = ALIGN(4);
		_einit = .;
	} >FLASH AT>FLASH

	/* Load address of .highcode */
	.highcodelalign :
	{
		. = ALIGN(4);
		PROVIDE(_highcode_lma = .);
	} >FLASH AT>FLASH

	/* Copied from flash to RAM by handle_reset */
	.highcode :
	{
		. = ALIGN(4);
		PROVIDE(_highcode_vma_start = .);
		KEEP(*(.vector))
		KEEP(*(SORT_NONE(.vector_handler)))
		*(.highcode)
		*(.highcode.*)
		*(.text.vTaskSwitchContext)
		*(.text.xTaskIncrementTick)
		/* wakes the NimBLE task from the radio and RTC interrupts (npl_freertos.c) */
		*(.text.vTaskGenericNotifyGiveFromISR)
		INCLUDE nimble_hot.ld
		. = ALIGN(4);
		PROVIDE(_highcode_vma_end = .);
	} >RAM AT>FLASH

	.text :
	{
		. = ALIGN(4);
		KEEP(*(SORT_NONE(.handle_reset)))
		*(.text)
		*(.text.*)
		*(.rodata)
		*(.rodata*)
		*(.sdata2.*)
		*(.gnu.linkonce.t.*)
		. = ALIGN(4);
	} >FLASH AT>FLASH

	.fini :
	{
		KEEP(*(SORT_NONE(.fini)))
		. = ALIGN(4);
	} >FLASH AT>FLASH

	PROVIDE( _etext = . );
	PROVIDE( _eitcm = . );

	/*
	 * .preinit_array and .init_array share one output section: the startup code walks both with one
	 * loop, __preinit_array_start to __init_array_end.
	 */
	.init_array :
	{
		. = ALIGN(4);
		PROVIDE_HIDDEN (__preinit_array_start = .);
		KEEP (*(.preinit_array))
		PROVIDE_HIDDEN (__preinit_array_end = .);
		PROVIDE_HIDDEN (__init_array_start = .);
		KEEP (*(SORT_BY_INIT_PRIORITY(.init_array.*) SORT_BY_INIT_PRIORITY(.ctors.*)))
		KEEP (*(.init_array EXCLUDE_FILE (*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o ) .ctors))
		PROVIDE_HIDDEN (__init_array_end = .);
	} >FLASH AT>FLASH

	.fini_array :
	{
		PROVIDE_HIDDEN (__fini_array_start = .);
		KEEP (*(SORT_BY_INIT_PRIORITY(.fini_array.*) SORT_BY_INIT_PRIORITY(.dtors.*)))
		KEEP (*(.fini_array EXCLUDE_FILE (*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o ) .dtors))
		PROVIDE_HIDDEN (__fini_array_end = .);
	} >FLASH AT>FLASH

	.ctors :
	{
		KEEP (*crtbegin.o(.ctors))
		KEEP (*crtbegin?.o(.ctors))
		KEEP (*(EXCLUDE_FILE (*crtend.o *crtend?.o ) .ctors))
		KEEP (*(SORT(.ctors.*)))
		KEEP (*(.ctors))
	} >FLASH AT>FLASH

	.dtors :
	{
		KEEP (*crtbegin.o(.dtors))
		KEEP (*crtbegin?.o(.dtors))
		KEEP (*(EXCLUDE_FILE (*crtend.o *crtend?.o ) .dtors))
		KEEP (*(SORT(.dtors.*)))
		KEEP (*(.dtors))
	} >FLASH AT>FLASH

	/*
	 * Only .highcode may be in the first 2 KB of RAM, even if it is smaller: stage-0 runs there
	 * (boot/stage0.ld) and would overwrite .noinit.
	 */
	.highcode_pad (NOLOAD) :
	{
		. = ORIGIN(RAM) + MAX(0x800, SIZEOF(.highcode));
	} >RAM

	/* Load address of .data */
	.dlalign :
	{
		. = ALIGN(4);
		PROVIDE(_data_lma = .);
	} >FLASH AT>FLASH

	.data :
	{
		. = ALIGN(4);
		PROVIDE(_data_vma = .);
		*(.gnu.linkonce.r.*)
		*(.data .data.*)
		*(.gnu.linkonce.d.*)
		. = ALIGN(8);
		PROVIDE( __global_pointer$ = . + 0x800 );
		*(.sdata .sdata.*)
		*(.gnu.linkonce.s.*)
		. = ALIGN(8);
		*(.srodata.cst16)
		*(.srodata.cst8)
		*(.srodata.cst4)
		*(.srodata.cst2)
		*(.srodata .srodata.*)
		. = ALIGN(4);
		PROVIDE( _edata = .);
	} >RAM AT>FLASH

	.bss (NOLOAD) :
	{
		. = ALIGN(4);
		PROVIDE( _sbss = .);
		*(.sbss*)
		*(.gnu.linkonce.sb.*)
		*(.bss*)
		*(.gnu.linkonce.b.*)
		*(COMMON*)
		. = ALIGN(4);
		PROVIDE( _ebss = .);
	} >RAM

	/* Not cleared by the startup code: survives a watchdog or software reset, not a power cycle. */
	.noinit (NOLOAD) :
	{
		. = ALIGN(4);
		*(.noinit .noinit.*)
		. = ALIGN(4);
	} >RAM

	PROVIDE( _end = _ebss );
	PROVIDE( end = . );

	/*
	 * The interrupt stack, __stack_size bytes in two parts:
	 *   OVERLAY      at the bottom: RAM code used only at boot or with every interrupt off, the
	 *                clock switch (.ovl_clk, SystemInit) and the DataFlash commands (.ovl_df,
	 *                device/hal/wch_df.c), both at one address. system_ovl_load() copies one in
	 *                from flash before each use, system_ovl_unload() restores the stack fill.
	 *   .stack_rest  the rest, up to the top of RAM
	 *
	 * With every interrupt off, no handler and no context switch is on this stack while the overlay
	 * is in use. Before the scheduler, main()'s frames must leave it free: 512 B at most in
	 * SystemInit() and in every wch_df call. nimble_port_init() goes deeper: no wch_df call there.
	 */
	_susrstack = ORIGIN(RAM) + LENGTH(RAM) - __stack_size;
	PROVIDE( _heap_end = _susrstack );

	/*
	 * At an explicit address: the linker drops an empty section placed before the overlay, and the
	 * overlay would land at the location counter. It still reports a .bss or .noinit that overlaps.
	 */
	OVERLAY _susrstack : NOCROSSREFS
	{
		.ovl_clk { *(.ovl_clk .ovl_clk.*) . = ALIGN(4); }
		.ovl_df  { *(.ovl_df .ovl_df.*) . = ALIGN(4); }
	} >RAM AT>FLASH

	PROVIDE( _ovl_vma = ADDR(.ovl_clk) );
	PROVIDE( _ovl_end = ADDR(.ovl_clk) + MAX(SIZEOF(.ovl_clk), SIZEOF(.ovl_df)) );

	.stack_rest (_susrstack + MAX(SIZEOF(.ovl_clk), SIZEOF(.ovl_df))) (NOLOAD) :
	{
		. = . + (__stack_size - MAX(SIZEOF(.ovl_clk), SIZEOF(.ovl_df)));
		PROVIDE( _eusrstack = . );
	} >RAM

	ASSERT( _eusrstack == ORIGIN(RAM) + LENGTH(RAM), "stack: the parts do not add up to __stack_size" )
	ASSERT( _ovl_vma == _susrstack, "overlay: not at the bottom of the interrupt stack" )
	ASSERT( MAX(SIZEOF(.ovl_clk), SIZEOF(.ovl_df)) <= 768, "overlay: over 768 B, too close to main()'s frames" )
}
