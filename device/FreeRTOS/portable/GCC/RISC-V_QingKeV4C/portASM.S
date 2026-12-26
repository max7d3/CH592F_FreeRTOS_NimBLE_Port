/*
 * portASM.S: FreeRTOS port for the CH592's QingKe V4C core: the context switch, the first task, the
 * entry of every peripheral interrupt, and the wait for an interrupt.
 *
 * Derived from WCH's port in the CH592 EVT (FreeRTOS/portable/GCC/RISC-V/
 * portASM.S and Startup/Startup_CH592_FreeRTOS.S, V1.0, 2023/10/25; Copyright
 * (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd., SPDX-License-Identifier:
 * Apache-2.0). Changes: see device/FreeRTOS/README.md.
 *
 * Two features of the core shape this file (QingKeV4 Processor Manual, ch. 3):
 *   - HPE, the hardware prologue/epilogue (intsyscr bit 0, set by the startup code): on interrupt
 *     entry the core saves the 16 caller-saved registers to an internal stack, 2 levels deep, and
 *     restores them on mret. So handlers are plain C functions, and nothing lands on the task's
 *     stack.
 *   - mstatus.MIE stays 1 inside handlers: only the PFIC decides whether an interrupt preempts
 *     another (nesting, intsyscr bit 1, and the preemption bit 7 of the priority).
 *
 * Saved task frame (32 words, see port.c): 0 mepc, 1 x1, 2-4 x5-x7, 5-6 x8-x9, 7-14 x10-x17,
 * 15-24 x18-x27, 25-28 x28-x31, 29 x4, 30 mstatus (the task's own), 31 unused.
 */

#include "FreeRTOSConfig.h"         /* configPORT_CRUMBS (__ASSEMBLER__ part) */

#define portCONTEXT_SIZE    (32 * 4)

/* xPortCrumbs_t (portmacro.h; port.c checks the offsets) */
#define PORT_CRUMB_IN_SWITCH        0
#define PORT_CRUMB_LAST_IRQ         4
#define PORT_CRUMB_IRQ_L1           8
#define PORT_CRUMB_IRQ_L2           12
#define PORT_CRUMB_IRQ_COUNT        16
#define PORT_CRUMB_SWITCH_COUNT     20
#define PORT_CRUMB_TCB              24
#define PORT_CRUMB_NEST_MAX         28
#define PORT_CRUMB_NEST_MAX_IRQ     32
#define PORT_CRUMB_NEST_DEEP        36

#define PFIC_ITHRESDR_ADDR          0xE000E040
#define PFIC_GISR_ADDR              0xE000E04C  /* bits 7:0 NESTSTA */

    .global SW_Handler
    .global vPortWaitForInterrupt
    .global xPortStartFirstTask
    .global freertos_irq_entry
    .extern pxCurrentTCB
    .extern vTaskSwitchContext
    .extern _eusrstack              /* top of the interrupt stack (Link.ld) */
    .extern irq_handler_table
#if configPORT_CRUMBS
    .extern xPortCrumbs
#endif

/*
 * Context switch: the software interrupt, pended by portYIELD(), entered directly from the vector
 * table. It has the lowest priority, so it is taken only from task level, never on top of another
 * handler. Nothing preempts it: nesting is off at task level (see freertos_irq_entry).
 */
    .section .highcode.SW_Handler, "ax", @progbits
    .align 2
    .func
SW_Handler:
    addi sp, sp, -portCONTEXT_SIZE
    sw x1, 1 * 4(sp)
    sw x5, 2 * 4(sp)
    sw x6, 3 * 4(sp)
    sw x7, 4 * 4(sp)
    sw x8, 5 * 4(sp)
    sw x9, 6 * 4(sp)
    sw x10, 7 * 4(sp)
    sw x11, 8 * 4(sp)
    sw x12, 9 * 4(sp)
    sw x13, 10 * 4(sp)
    sw x14, 11 * 4(sp)
    sw x15, 12 * 4(sp)
    sw x16, 13 * 4(sp)
    sw x17, 14 * 4(sp)
    sw x18, 15 * 4(sp)
    sw x19, 16 * 4(sp)
    sw x20, 17 * 4(sp)
    sw x21, 18 * 4(sp)
    sw x22, 19 * 4(sp)
    sw x23, 20 * 4(sp)
    sw x24, 21 * 4(sp)
    sw x25, 22 * 4(sp)
    sw x26, 23 * 4(sp)
    sw x27, 24 * 4(sp)
    sw x28, 25 * 4(sp)
    sw x29, 26 * 4(sp)
    sw x30, 27 * 4(sp)
    sw x31, 28 * 4(sp)
    sw x4, 29 * 4(sp)

    /*
     * This task's own mstatus: MPIE = its MIE when the switch was taken. That is 0 if the switch
     * came in the pipeline shadow of the task's own "interrupts off" (a NimBLE critical section's
     * csrrc). The task must get MIE = 0 back, and the next task must not inherit it.
     */
    csrr t0, mstatus
    sw t0, 30 * 4(sp)

#if configPORT_CRUMBS
    /* breadcrumbs (port.c): in the switch, one more switch */
    la t0, xPortCrumbs
    li t1, 1
    sw t1, PORT_CRUMB_IN_SWITCH(t0)
    lw t1, PORT_CRUMB_SWITCH_COUNT(t0)
    addi t1, t1, 1
    sw t1, PORT_CRUMB_SWITCH_COUNT(t0)
#endif

    /*
     * intsyscr bit 5 (GIHWSTKNEN): interrupts off, and no HPE restore at this mret, because the
     * registers come from the new task's frame. The hardware clears it at mret.
     */
    addi a1, x0, 0x20
    csrs 0x804, a1

    lw t0, pxCurrentTCB             /* save sp in the first TCB member */
    sw sp, 0(t0)

    csrr a1, mepc                   /* where this task resumes */
    sw a1, 0(sp)

    /*
     * Pick the next task on the interrupt stack, so that task stacks need no room for
     * vTaskSwitchContext. The stack is free: no other handler is active when the SWI is taken.
     */
    la sp, _eusrstack
    jal vTaskSwitchContext

    lw t1, pxCurrentTCB             /* the new task's sp */
    lw sp, 0(t1)

#if configPORT_CRUMBS
    la t0, xPortCrumbs              /* breadcrumb: the task that runs next */
    sw t1, PORT_CRUMB_TCB(t0)
#endif

    lw t1, 0(sp)
    csrw mepc, t1

    lw t1, 30 * 4(sp)               /* the new task's mstatus (MPIE = its MIE), */
    andi t1, t1, -9                 /* MIE 0 until the mret (GIHWSTKNEN holds them off anyway) */
    csrw mstatus, t1

#if configPORT_CRUMBS
    sw x0, PORT_CRUMB_IN_SWITCH(t0) /* breadcrumb: out of the switch */
#endif

    lw x1, 1 * 4(sp)
    lw x5, 2 * 4(sp)
    lw x6, 3 * 4(sp)
    lw x7, 4 * 4(sp)
    lw x8, 5 * 4(sp)
    lw x9, 6 * 4(sp)
    lw x10, 7 * 4(sp)
    lw x11, 8 * 4(sp)
    lw x12, 9 * 4(sp)
    lw x13, 10 * 4(sp)
    lw x14, 11 * 4(sp)
    lw x15, 12 * 4(sp)
    lw x16, 13 * 4(sp)
    lw x17, 14 * 4(sp)
    lw x18, 15 * 4(sp)
    lw x19, 16 * 4(sp)
    lw x20, 17 * 4(sp)
    lw x21, 18 * 4(sp)
    lw x22, 19 * 4(sp)
    lw x23, 20 * 4(sp)
    lw x24, 21 * 4(sp)
    lw x25, 22 * 4(sp)
    lw x26, 23 * 4(sp)
    lw x27, 24 * 4(sp)
    lw x28, 25 * 4(sp)
    lw x29, 26 * 4(sp)
    lw x30, 27 * 4(sp)
    lw x31, 28 * 4(sp)
    lw x4, 29 * 4(sp)

    addi sp, sp, portCONTEXT_SIZE
    mret
    .endfunc

/*
 * Starts the first task, from xPortStartScheduler() (main's context, MIE = 0). Not an interrupt
 * return: the task is entered with ret, and writing its mstatus with MIE set turns interrupts on.
 */
    .section .text.xPortStartFirstTask, "ax", @progbits
    .align 2
    .func
xPortStartFirstTask:
    lw sp, pxCurrentTCB
    lw sp, 0(sp)

    lw x1, 0 * 4(sp)                /* ret goes to the task's entry (mepc slot) */
    lw x6, 3 * 4(sp)
    lw x7, 4 * 4(sp)
    lw x8, 5 * 4(sp)
    lw x9, 6 * 4(sp)
    lw x10, 7 * 4(sp)               /* the task's parameter */
    lw x11, 8 * 4(sp)
    lw x12, 9 * 4(sp)
    lw x13, 10 * 4(sp)
    lw x14, 11 * 4(sp)
    lw x15, 12 * 4(sp)
    lw x16, 13 * 4(sp)
    lw x17, 14 * 4(sp)
    lw x18, 15 * 4(sp)
    lw x19, 16 * 4(sp)
    lw x20, 17 * 4(sp)
    lw x21, 18 * 4(sp)
    lw x22, 19 * 4(sp)
    lw x23, 20 * 4(sp)
    lw x24, 21 * 4(sp)
    lw x25, 22 * 4(sp)
    lw x26, 23 * 4(sp)
    lw x27, 24 * 4(sp)
    lw x28, 25 * 4(sp)
    lw x29, 26 * 4(sp)
    lw x30, 27 * 4(sp)
    lw x31, 28 * 4(sp)
    lw x4, 29 * 4(sp)

    lw x5, 30 * 4(sp)               /* the task's mstatus, plus MIE */
    addi x5, x5, 0x08
    csrw mstatus, x5                /* interrupts on from here */
    lw x5, 2 * 4(sp)

    addi sp, sp, portCONTEXT_SIZE
    ret
    .endfunc

/*
 * Entry of every peripheral interrupt (vector table entries 16-35): calls the handler from
 * irq_handler_table (startup_CH592.S) as a plain function on the interrupt stack. This is WCH's
 * unified_interrupt_entry with ENABLE_INTERRUPT_NEST = 1, except for its exit.
 *
 * Nesting is off at task level (intsyscr bit 1 = 0), so nothing preempts this before the stack is
 * switched. Nesting is then on while the handler runs: a zero-latency interrupt (0x00-0x60) may
 * preempt it. That one comes through here too, sees that it is nested, and calls its handler on
 * the current stack. The outer level turns nesting off before it goes back to the task's stack.
 * Two levels at most, the depth of the HPE.
 *
 * mscratch holds the task's sp meanwhile: application code must not use it.
 */
    .section .highcode.freertos_irq_entry, "ax", @progbits
    .align 2
    .func
freertos_irq_entry:
#if configPORT_CRUMBS
    /* breadcrumbs (port.c): the last mcause (kept in a2), one more entry */
    csrr a2, mcause
    la t0, xPortCrumbs
    sw a2, PORT_CRUMB_LAST_IRQ(t0)
    lw t1, PORT_CRUMB_IRQ_COUNT(t0)
    addi t1, t1, 1
    sw t1, PORT_CRUMB_IRQ_COUNT(t0)

    /* the nesting level at this entry: the deepest one, and entries past the HPE's 2 levels */
    li t1, PFIC_GISR_ADDR
    lw t1, 0(t1)
    andi t1, t1, 0xFF
    mv a3, t1                       /* a3 keeps NESTSTA: 0x01 on a task, more if nested */
    lw a1, PORT_CRUMB_NEST_MAX(t0)
    bgeu a1, t1, 2f
    sw t1, PORT_CRUMB_NEST_MAX(t0)
    sw a2, PORT_CRUMB_NEST_MAX_IRQ(t0)
2:
    sltiu t1, t1, 0x04              /* NESTSTA 0x07 and up: level 3 or deeper */
    bnez t1, 3f
    lw t1, PORT_CRUMB_NEST_DEEP(t0)
    addi t1, t1, 1
    sw t1, PORT_CRUMB_NEST_DEEP(t0)
3:
#else
    csrr a2, mcause
    li t1, PFIC_GISR_ADDR
    lw a3, 0(t1)
    andi a3, a3, 0xFF               /* a3 keeps NESTSTA: 0x01 on a task, more if nested */
#endif
    slli a1, a2, 2                  /* drops mcause bit 31: IRQ n -> n * 4 */
    la a0, irq_handler_table - 16 * 4
    add a0, a0, a1
    lw a0, 0(a0)                    /* the handler */

    /*
     * Nested or not: NESTSTA 0x01 = this is the only active interrupt. intsyscr.INESTEN cannot
     * tell: an interrupt taken in the pipeline shadow of the exit below, where nesting is being
     * turned off, reads 0 there and would switch stacks on top of the outer handler.
     */
    addi t1, a3, -1
    bnez t1, 1f                     /* level 2: preempted a handler */

    csrw mscratch, sp
    la sp, _eusrstack               /* an address, not a load from flash */
#if configPORT_CRUMBS
    sw a2, PORT_CRUMB_IRQ_L1(t0)    /* breadcrumb: this handler runs on a task */
#endif
    csrs 0x804, 0x02                /* nesting on */

    jalr x1, 0(a0)

#if configPORT_CRUMBS
    la t0, xPortCrumbs              /* breadcrumb: done (the handler used t0) */
    sw x0, PORT_CRUMB_IRQ_L1(t0)
#endif

    /*
     * Nesting off first, and MIE untouched. WCH's unified_interrupt_entry clears MIE here, with
     * nesting still on. That is not safe: the core takes interrupts for a few instructions after
     * that write (the 3-stage pipeline), and a zero-latency one taken there enters with MIE = 0.
     * Entry copies MIE to MPIE, so this level's MPIE, the task's MIE that the mret below restores,
     * is lost, and the task runs on with every interrupt off for good. With nesting off nothing
     * preempts this level. An interrupt taken in the shadow of this write nests normally (MIE = 1)
     * and sees NESTSTA 0x03 above.
     */
    csrc 0x804, 0x02                /* nesting off */
    nop                             /* the 3-stage pipeline, as WCH */
    nop
    nop

    /* Interrupted in vPortWaitForInterrupt() before its wfi: return behind the wfi */
    csrr t0, mepc
    la t1, vPortWaitForInterrupt
    bltu t0, t1, 4f
    la t1, vPortWaitForInterruptDone
    bgeu t0, t1, 4f
    csrw mepc, t1
4:
    csrr sp, mscratch
    mret

1:
#if configPORT_CRUMBS
    sw a2, PORT_CRUMB_IRQ_L2(t0)    /* breadcrumb: this handler is nested */
    jalr x1, 0(a0)
    la t0, xPortCrumbs
    sw x0, PORT_CRUMB_IRQ_L2(t0)
#else
    jalr x1, 0(a0)
#endif
    mret
    .endfunc

/*
 * void vPortWaitForInterrupt(void): every interrupt on (threshold 0, MIE set), then wfi. Returns
 * with the interrupts on.
 *
 * The core does not leave WFI on a pending interrupt while MIE is off, so the interrupts are on
 * before the wfi. The caller checks for work with interrupts off or masked. An interrupt that
 * became pending after that check is taken here before the wfi, and the wfi would then wait for
 * the next one. freertos_irq_entry prevents it: it moves a return address inside this function to
 * vPortWaitForInterruptDone. Interrupts that bypass that entry (VTF) do not skip the wfi; they
 * cannot make a task ready.
 *
 * In RAM: wch_pwr_sleep() calls it with the flash about to lose its power.
 */
    .section .highcode.vPortWaitForInterrupt, "ax", @progbits
    .align 2
    .func
vPortWaitForInterrupt:
    li t0, PFIC_ITHRESDR_ADDR
    sw x0, 0(t0)
    li t0, 0x88
    csrs 0x800, t0                  /* gintenr: MIE and MPIE */
    nop                             /* a pending interrupt is taken here, not after the wfi */
    nop
    nop
    wfi
vPortWaitForInterruptDone:
    nop
    nop
    ret
    .endfunc
