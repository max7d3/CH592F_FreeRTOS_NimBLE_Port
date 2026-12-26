/*
 * CH592 startup for FreeRTOS, derived from WCH's Startup/startup_CH592.S (V1.0.0, 2021/02/25) and
 * Startup_CH592_FreeRTOS.S (V1.0.1, 2023/10/25).
 * Copyright (c) 2021-2023 Nanjing Qinheng Microelectronics Co., Ltd.
 *
 * Boot sequence:
 *   1. Stage-0 jumps to _start, the first word of the image, and _start to handle_reset.
 *   2. gp and sp are set, .highcode and .data copied from flash to RAM, .bss cleared.
 *   3. Pipeline and branch prediction on, hardware interrupt stacking (HPE) on, interrupt nesting
 *      off, mtvec = the vector table in RAM.
 *   4. Every peripheral interrupt gets priority 0xC0, kernel aware (device/FreeRTOS/README.md).
 *   5. C++ static constructors.
 *   6. mret into main() with interrupts off. They come on with the first task.
 *
 * Interrupts:
 *   - Every peripheral vector (16-35) points at freertos_irq_entry (portASM.S), which switches to
 *     the interrupt stack and calls the handler from irq_handler_table as a plain C function.
 *   - The core vectors (NMI, HardFault, ecall, ebreak, SysTick) and VTF fast interrupts are entered
 *     directly. A C handler for them needs __INTERRUPT_DIRECT (system_ch592.h).
 *   - SW_Handler is the FreeRTOS context switch, TMR3_IRQHandler the tick (port.c). SysTick runs
 *     free, without an interrupt.
 *   - Every handler is weak. The default spins.
 */

	.section	.init, "ax", @progbits
	.global	_start
	.align	1
_start:
	j	handle_reset

	/* Vector table, in RAM (.highcode). mtvec mode 3: one absolute address per entry. */
	.section	.vector, "ax", @progbits
	.align	1
_vector_base:
	.option	norvc;

	.word	0
	.word	0
	.word	NMI_Handler                 /* 2 */
	.word	HardFault_Handler           /* 3 */
	.word	0xF5F9BDA9                  /* marker word of every WCH image, keep it */
	.word	Ecall_M_Mode_Handler        /* 5: ecall from M mode */
	.word	0
	.word	0
	.word	Ecall_U_Mode_Handler        /* 8: ecall from U mode */
	.word	Break_Point_Handler         /* 9: ebreak */
	.word	0
	.word	0
	.word	SysTick_Handler             /* 12: not used, SysTick runs free */
	.word	0
	.word	SW_Handler                  /* 14: software interrupt, the FreeRTOS context switch */
	.word	0
	/* 16-35: peripheral interrupts */
	.rept	20
	.word	freertos_irq_entry
	.endr

	/*
	 * The peripheral handlers, IRQ 16-35 (IRQn_Type in CH592SFR.h), in RAM too. freertos_irq_entry
	 * indexes the table with mcause.
	 */
	.global	irq_handler_table
irq_handler_table:
	.word	TMR0_IRQHandler             /* 16 */
	.word	GPIOA_IRQHandler            /* 17 */
	.word	GPIOB_IRQHandler            /* 18 */
	.word	SPI0_IRQHandler             /* 19 */
	/*
	 * 20: BLE baseband. Its handler, BB_IRQHandler, is a VTF fast interrupt and ends in mret.
	 * Called from here, it would leave freertos_irq_entry in the middle: task sp in mscratch,
	 * nesting on. This entry is used only if the VTF channel is not taken; src/fatal.c resets the
	 * chip then.
	 */
	.word	BB_ViaTable_IRQHandler
	.word	LLE_IRQHandler              /* 21: BLE link layer (ble_phy.c) */
	.word	USB_IRQHandler              /* 22 */
	.word	Default_IRQHandler          /* 23: reserved */
	.word	TMR1_IRQHandler             /* 24 */
	.word	TMR2_IRQHandler             /* 25 */
	.word	UART0_IRQHandler            /* 26 */
	.word	UART1_IRQHandler            /* 27 */
	.word	RTC_IRQHandler              /* 28 */
	.word	ADC_IRQHandler              /* 29 */
	.word	I2C_IRQHandler              /* 30 */
	.word	PWMX_IRQHandler             /* 31 */
	.word	TMR3_IRQHandler             /* 32: the FreeRTOS tick (port.c) */
	.word	UART2_IRQHandler            /* 33 */
	.word	UART3_IRQHandler            /* 34 */
	.word	WDOG_BAT_IRQHandler         /* 35: watchdog, battery low */

	.option	rvc;

	.section	.vector_handler, "ax", @progbits
	.weak	NMI_Handler
	.weak	HardFault_Handler
	.weak	Ecall_M_Mode_Handler
	.weak	Ecall_U_Mode_Handler
	.weak	Break_Point_Handler
	.weak	SysTick_Handler
	.weak	SW_Handler
	.weak	TMR0_IRQHandler
	.weak	GPIOA_IRQHandler
	.weak	GPIOB_IRQHandler
	.weak	SPI0_IRQHandler
	.weak	BB_IRQHandler
	.weak	BB_ViaTable_IRQHandler
	.weak	LLE_IRQHandler
	.weak	USB_IRQHandler
	.weak	TMR1_IRQHandler
	.weak	TMR2_IRQHandler
	.weak	UART0_IRQHandler
	.weak	UART1_IRQHandler
	.weak	RTC_IRQHandler
	.weak	ADC_IRQHandler
	.weak	I2C_IRQHandler
	.weak	PWMX_IRQHandler
	.weak	TMR3_IRQHandler
	.weak	UART2_IRQHandler
	.weak	UART3_IRQHandler
	.weak	WDOG_BAT_IRQHandler
	.weak	Default_IRQHandler

NMI_Handler:
HardFault_Handler:
Ecall_M_Mode_Handler:
Ecall_U_Mode_Handler:
Break_Point_Handler:
SysTick_Handler:
SW_Handler:
TMR0_IRQHandler:
GPIOA_IRQHandler:
GPIOB_IRQHandler:
SPI0_IRQHandler:
BB_IRQHandler:
BB_ViaTable_IRQHandler:
LLE_IRQHandler:
USB_IRQHandler:
TMR1_IRQHandler:
TMR2_IRQHandler:
UART0_IRQHandler:
UART1_IRQHandler:
RTC_IRQHandler:
ADC_IRQHandler:
I2C_IRQHandler:
PWMX_IRQHandler:
TMR3_IRQHandler:
UART2_IRQHandler:
UART3_IRQHandler:
WDOG_BAT_IRQHandler:
Default_IRQHandler:
1:
	j	1b

	.section	.handle_reset, "ax", @progbits
	.weak	handle_reset
	.align	1
handle_reset:
.option	push
.option	norelax
	la	gp, __global_pointer$
.option	pop
	la	sp, _eusrstack

	/* Copy .highcode from flash to RAM */
	la	a0, _highcode_lma
	la	a1, _highcode_vma_start
	la	a2, _highcode_vma_end
	bgeu	a1, a2, 2f
1:
	lw	t0, (a0)
	sw	t0, (a1)
	addi	a0, a0, 4
	addi	a1, a1, 4
	bltu	a1, a2, 1b
2:
	/* Copy .data from flash to RAM */
	la	a0, _data_lma
	la	a1, _data_vma
	la	a2, _edata
	bgeu	a1, a2, 2f
1:
	lw	t0, (a0)
	sw	t0, (a1)
	addi	a0, a0, 4
	addi	a1, a1, 4
	bltu	a1, a2, 1b
2:
	/* Clear .bss */
	la	a0, _sbss
	la	a1, _ebss
	bgeu	a0, a1, 2f
1:
	sw	zero, (a0)
	addi	a0, a0, 4
	bltu	a0, a1, 1b
2:
	/* corecfgr (0xbc0): pipeline and dynamic branch prediction on */
	li	t0, 0x1f
	csrw	0xbc0, t0

	/*
	 * intsyscr (0x804): bit 0 = 1, hardware prologue/epilogue (HPE) on; bit 1 = 0, interrupt
	 * nesting off. freertos_irq_entry turns nesting on when it is on the interrupt stack.
	 */
	li	t0, 0x1
	csrw	0x804, t0

	/* mtvec: mode 3 = vectored, absolute addresses */
	la	t0, _vector_base
	ori	t0, t0, 3
	csrw	mtvec, t0

	/*
	 * PFIC_IPRIOR (one byte per IRQ): priority 0xC0, kernel aware, so that a handler enabled
	 * without a priority may call the FreeRTOS FromISR functions. The reset value 0x00 is zero
	 * latency: such an interrupt preempts the kernel and must not call it.
	 */
	li	t0, 0xE000E400 + 16
	li	t1, 0xE000E400 + 36
	li	t2, 0xC0
1:
	sb	t2, 0(t0)
	addi	t0, t0, 1
	bltu	t0, t1, 1b

	/* C++ static constructors. With -nostartfiles nothing else runs them. */
	la	s0, __preinit_array_start
	la	s1, __init_array_end
	bgeu	s0, s1, 2f
1:
	lw	t0, (s0)
	jalr	t0
	addi	s0, s0, 4
	bltu	s0, s1, 1b
2:
	/* mstatus: MPP = machine mode, MPIE = 0, so main() runs with interrupts off */
	li	t0, 0x1800
	csrw	mstatus, t0

	la	t0, main
	csrw	mepc, t0
	mret
