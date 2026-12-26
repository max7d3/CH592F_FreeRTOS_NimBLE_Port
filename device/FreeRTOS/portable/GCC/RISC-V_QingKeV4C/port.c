/*
 * port.c: FreeRTOS port for the CH592's QingKe V4C core: the tick, critical sections, the first
 * task's stack frame.
 *
 * Derived from WCH's port in the CH592 EVT (FreeRTOS/portable/GCC/RISC-V,
 * V1.0, 2023/10/25; Copyright (c) 2021 Nanjing Qinheng Microelectronics Co.,
 * Ltd., SPDX-License-Identifier: Apache-2.0). Changes: see
 * device/FreeRTOS/README.md.
 *
 * The tick is TMR3, which belongs to the kernel once the scheduler starts. SysTick counts freely at
 * the core clock and is never reloaded: delay_us() and the BLE port use it as a time base.
 */
#include "FreeRTOS.h"
#include "task.h"

/*
 * Top of the interrupt stack (Link.ld). main() runs on this stack until the scheduler starts and
 * never returns; then every peripheral interrupt (freertos_irq_entry) and the scheduler
 * (SW_Handler) use it, so task stacks hold only their own task.
 */
extern uint32_t _eusrstack[];

/* Breadcrumbs, written by portASM.S (portmacro.h). .noinit: they survive a watchdog reset. */
#if (configPORT_CRUMBS == 1)
volatile xPortCrumbs_t xPortCrumbs __attribute__((section(".noinit")));

/* portASM.S uses these offsets */
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulInSwitch) == 0, "PORT_CRUMB_IN_SWITCH");
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulLastIrq) == 4, "PORT_CRUMB_LAST_IRQ");
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulIrqL1) == 8, "PORT_CRUMB_IRQ_L1");
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulIrqL2) == 12, "PORT_CRUMB_IRQ_L2");
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulIrqCount) == 16, "PORT_CRUMB_IRQ_COUNT");
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulSwitchCount) == 20, "PORT_CRUMB_SWITCH_COUNT");
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulCurrentTcb) == 24, "PORT_CRUMB_TCB");
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulNestMax) == 28, "PORT_CRUMB_NEST_MAX");
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulNestMaxIrq) == 32, "PORT_CRUMB_NEST_MAX_IRQ");
_Static_assert(__builtin_offsetof(xPortCrumbs_t, ulNestDeep) == 36, "PORT_CRUMB_NEST_DEEP");
#endif

/*
 * Nesting count of the critical sections. Not 0 until the scheduler starts, so that a critical
 * section in main() does not drop the threshold that vTaskStartScheduler() raised.
 */
static UBaseType_t uxCriticalNesting = 0xAAAAAAAAu;

/*
 * Stack frame of a task that is not running (portASM.S saves and restores it), in words from the
 * saved sp. 32 words keep sp 16-byte aligned.
 */
#define FRAME_WORDS     32
#define FRAME_MEPC      0       /* where the task resumes */
#define FRAME_RA        1       /* x1; x5-x31 follow in 2..28 */
#define FRAME_A0        7       /* x10: the task's parameter */
#define FRAME_TP        29      /* x4 */
#define FRAME_MSTATUS   30      /* the task's mstatus: SW_Handler saves and restores it */

/*
 * mstatus of a new task: MPP = machine mode, MPIE = 1. The first task gets MIE in
 * xPortStartFirstTask(), every other one from MPIE in the mret of SW_Handler.
 */
#define TASK_MSTATUS    0x1880u

extern void xPortStartFirstTask(void);

static void prvTaskExitError(void)
{
    /* A task function returned: it must loop forever or call vTaskDelete(NULL). */
    configASSERT(0);
    for (;;)
    {
    }
}

StackType_t *pxPortInitialiseStack(StackType_t *pxTopOfStack, TaskFunction_t pxCode,
                                   void *pvParameters)
{
    /*
     * The kernel passes the last word of the stack, aligned down to 16 bytes. The frame goes below
     * it, so sp is 16-byte aligned when the task runs.
     */
    StackType_t *sp = pxTopOfStack - FRAME_WORDS;

    for (int i = 0; i < FRAME_WORDS; i++)
    {
        sp[i] = 0;
    }

    sp[FRAME_MEPC]    = (StackType_t)pxCode;
    sp[FRAME_RA]      = (StackType_t)prvTaskExitError;
    sp[FRAME_A0]      = (StackType_t)pvParameters;
    sp[FRAME_MSTATUS] = TASK_MSTATUS;

    return sp;
}

/*
 * The tick: TMR3 counts the core clock, with a period of exactly CNT_END cycles. The order of the
 * writes is that of WCH's TMR3_TimerInit() (end count, clear, run), TMR3_ClearITFlag() and
 * TMR3_ITCfg().
 */
static void prvSetupTimerInterrupt(void)
{
    R32_TMR3_CNT_END = SystemCoreClock / configTICK_RATE_HZ;
    R8_TMR3_CTRL_MOD = RB_TMR_ALL_CLEAR;
    R8_TMR3_CTRL_MOD = RB_TMR_COUNT_EN;
    R8_TMR3_INT_FLAG = RB_TMR_IF_CYC_END;
    R8_TMR3_INTER_EN |= RB_TMR_IE_CYC_END;

    PFIC->IPRIOR[TMR3_IRQn] = configKERNEL_INTERRUPT_PRIORITY;
    PFIC->IENR[TMR3_IRQn >> 5] = 1u << (TMR3_IRQn & 0x1F);
}

#if (configPORT_CRITICAL_STATS == 1)
/* The longest tick handler, core cycles. It holds off the other kernel-aware handlers. */
volatile uint32_t ulPortTickMaxCycles;
#endif

/* The tick. A plain function: freertos_irq_entry (portASM.S) calls it on the interrupt stack. */
__HIGH_CODE
void TMR3_IRQHandler(void)
{
#if (configPORT_CRITICAL_STATS == 1)
    uint32_t ulStart = *(volatile uint32_t *)&SysTick->CNT;
    uint32_t ulCycles;
#endif

    R8_TMR3_INT_FLAG = RB_TMR_IF_CYC_END;

    if (xTaskIncrementTick() != pdFALSE)
    {
        portYIELD();
    }

#if (configPORT_CRITICAL_STATS == 1)
    ulCycles = *(volatile uint32_t *)&SysTick->CNT - ulStart;

    if (ulCycles > ulPortTickMaxCycles)
    {
        ulPortTickMaxCycles = ulCycles;
    }
#endif
}

BaseType_t xPortStartScheduler(void)
{
    uint32_t mtvec;

    /*
     * Vectored mode with absolute addresses (mtvec[1:0] = 3), set by the startup code: portASM.S
     * and the vector table rely on it.
     */
    __asm volatile("csrr %0, mtvec" : "=r"(mtvec));
    configASSERT((mtvec & 0x03u) == 0x03u);
    configASSERT(((uint32_t)_eusrstack & portBYTE_ALIGNMENT_MASK) == 0);

    /* the context switch: only when no other interrupt is active */
    PFIC->IPRIOR[SWI_IRQn] = configKERNEL_INTERRUPT_PRIORITY;
    PFIC->IENR[0] = 1u << SWI_IRQn;

    prvSetupTimerInterrupt();

    /*
     * vTaskStartScheduler() raised the threshold, and mstatus.MIE is still 0 (main() runs with
     * interrupts off): xPortStartFirstTask() sets it.
     */
    uxCriticalNesting = 0;
    PFIC->ITHRESDR = 0;

    xPortStartFirstTask();

    /* not reached */
    return pdFAIL;
}

void vPortEndScheduler(void)
{
    /* not supported */
    configASSERT(0);
}

#if (configPORT_CRITICAL_STATS == 1)
/*
 * The longest task-level critical section, core cycles (ch592_port_stats_t). It is part of the
 * latency of every kernel-aware interrupt, the BLE port's LLE and RTC included.
 */
volatile uint32_t ulPortCriticalMaxCycles;
static uint32_t ulCriticalStart;
#endif

#if (configPORT_STALL_HOOK == 1)
/*
 * The application's hook, called at the start of every outermost task-level critical section, with
 * the threshold raised (no task switch in it). Every kernel loop passes here, also in a task that
 * spins because no interrupt is taken any more, so the hook can detect a stopped tick.
 */
extern void vPortStallHook(void);
#endif

__HIGH_CODE
void vPortEnterCritical(void)
{
    portDISABLE_INTERRUPTS();
#if (configPORT_STALL_HOOK == 1)
    if (uxCriticalNesting == 0)
    {
        vPortStallHook();
    }
#endif
#if (configPORT_CRITICAL_STATS == 1)
    if (uxCriticalNesting == 0)
    {
        ulCriticalStart = *(volatile uint32_t *)&SysTick->CNT;
    }
#endif
    uxCriticalNesting++;
}

__HIGH_CODE
void vPortExitCritical(void)
{
    configASSERT(uxCriticalNesting);
    uxCriticalNesting--;

    if (uxCriticalNesting == 0)
    {
#if (configPORT_CRITICAL_STATS == 1)
        uint32_t ulCycles = *(volatile uint32_t *)&SysTick->CNT - ulCriticalStart;

        if (ulCycles > ulPortCriticalMaxCycles)
        {
            ulPortCriticalMaxCycles = ulCycles;
        }
#endif
        portENABLE_INTERRUPTS();
    }
}

#if (configASSERT_DEFINED == 1)
/*
 * Called by every FromISR function (portASSERT_IF_INTERRUPT_PRIORITY_INVALID). A zero-latency
 * interrupt (priority below configMAX_SYSCALL_INTERRUPT_PRIORITY) must not call the kernel, because
 * the kernel's critical sections do not hold it off. The PFIC's active bits show every interrupt
 * being handled; mcause shows only the innermost one.
 */
void vPortValidateInterruptPriority(void)
{
    for (uint32_t w = 0; w < 2; w++)
    {
        uint32_t active = PFIC->IACTR[w];

        while (active != 0)
        {
            uint32_t irq = (w * 32u) + (uint32_t)__builtin_ctz(active);

            active &= active - 1u;
            configASSERT(PFIC->IPRIOR[irq] >= configMAX_SYSCALL_INTERRUPT_PRIORITY);
        }
    }
}
#endif
