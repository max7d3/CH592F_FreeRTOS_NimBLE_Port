/*
 * portmacro.h: FreeRTOS port for the CH592's QingKe V4C core.
 *
 * Derived from WCH's port in the CH592 EVT (FreeRTOS/portable/GCC/RISC-V,
 * V1.0, 2023/10/25; Copyright (c) 2021 Nanjing Qinheng Microelectronics Co.,
 * Ltd., SPDX-License-Identifier: Apache-2.0). Changes, with reasons: see
 * device/FreeRTOS/README.md. In short:
 *   - critical sections raise the PFIC's priority threshold instead of clearing mstatus.MIE, so the
 *     kernel never holds off the zero-latency interrupts;
 *   - the FROM_ISR mask macros mask (WCH's are empty);
 *   - FromISR calls check the caller's priority when configASSERT is on.
 *
 * Interrupt priorities (PFIC_IPRIOR, bits 7:5; the V4C has one preemption bit, bit 7):
 *   0x00-0x60  zero latency: preempt everything below, never masked by the kernel. Must NOT call
 *              any FreeRTOS function.
 *   0x80-0xE0  kernel aware: may call the ...FromISR() functions. They never preempt each other;
 *              the value only orders the pending ones. 0xE0 = the tick (TMR3) and the context
 *              switch (SWI).
 */
#ifndef PORTMACRO_H
#define PORTMACRO_H

#include <stdint.h>
#include "system_ch592.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Types */
#define portSTACK_TYPE   uint32_t
#define portBASE_TYPE    int32_t
#define portUBASE_TYPE   uint32_t
#define portPOINTER_SIZE_TYPE uint32_t

typedef portSTACK_TYPE StackType_t;
typedef portBASE_TYPE  BaseType_t;
typedef portUBASE_TYPE UBaseType_t;

#if (configTICK_TYPE_WIDTH_IN_BITS == TICK_TYPE_WIDTH_32_BITS)
typedef uint32_t TickType_t;
#define portMAX_DELAY ((TickType_t)0xFFFFFFFFUL)
#else
#error "this port supports 32-bit ticks only (configTICK_TYPE_WIDTH_IN_BITS)"
#endif

/* a 32-bit tick is read in one instruction: no critical section needed */
#define portTICK_TYPE_IS_ATOMIC 1

/* Architecture */
#define portSTACK_GROWTH     (-1)
#define portTICK_PERIOD_MS   ((TickType_t)1000 / configTICK_RATE_HZ)
#define portBYTE_ALIGNMENT   16

/*
 * A context switch is the software interrupt (SW_Handler in portASM.S). Pended from a task, it
 * switches at once; from an interrupt, when that interrupt returns (it has the lowest priority).
 */
#define portYIELD()                         (PFIC->IPSR[0] = 1u << SWI_IRQn)
#define portEND_SWITCHING_ISR(xSwitchRequired) \
    do { if (xSwitchRequired) portYIELD(); } while (0)
#define portYIELD_FROM_ISR(x)               portEND_SWITCHING_ISR(x)

/*
 * Critical sections: PFIC_ITHRESDR holds off every interrupt whose priority value is >= the
 * threshold, i.e. all kernel-aware ones; 0 turns it off. The read back makes sure the PFIC has the
 * new value before the next instruction, the nops cover the pipeline.
 */
static inline __attribute__((always_inline)) uint32_t xPortRaiseThreshold(void)
{
    uint32_t prev = PFIC->ITHRESDR;

    PFIC->ITHRESDR = configMAX_SYSCALL_INTERRUPT_PRIORITY;
    (void)PFIC->ITHRESDR;
    __asm volatile("nop\n nop\n nop" ::: "memory");
    return prev;
}

static inline __attribute__((always_inline)) void vPortRestoreThreshold(uint32_t prev)
{
    __asm volatile("" ::: "memory");
    PFIC->ITHRESDR = prev;
}

#define portDISABLE_INTERRUPTS()   ((void)xPortRaiseThreshold())
#define portENABLE_INTERRUPTS()    vPortRestoreThreshold(0)

/* Interrupts on and wfi, without losing an interrupt taken just before the wfi (portASM.S) */
extern void vPortWaitForInterrupt(void);

extern void vPortEnterCritical(void);
extern void vPortExitCritical(void);
#define portENTER_CRITICAL()       vPortEnterCritical()
#define portEXIT_CRITICAL()        vPortExitCritical()

/*
 * No effect inside a kernel-aware interrupt (they cannot preempt each other); needed when a task
 * calls a FromISR function.
 */
#define portSET_INTERRUPT_MASK_FROM_ISR()        xPortRaiseThreshold()
#define portCLEAR_INTERRUPT_MASK_FROM_ISR(x)     vPortRestoreThreshold(x)

/*
 * 1: port.c records the longest task-level critical section and the longest tick handler, core
 * cycles. Write 0 to the variables to start again.
 */
#ifndef configPORT_CRITICAL_STATS
#define configPORT_CRITICAL_STATS 0
#endif
/* 1: vPortEnterCritical() calls the application's vPortStallHook() (port.c) */
#ifndef configPORT_STALL_HOOK
#define configPORT_STALL_HOOK 0
#endif
#if (configPORT_CRITICAL_STATS == 1)
extern volatile uint32_t ulPortCriticalMaxCycles;
extern volatile uint32_t ulPortTickMaxCycles;
#endif

/*
 * 1: breadcrumbs in .noinit RAM. They survive a watchdog reset, so the next boot sees where the
 * core was. portASM.S writes them by offset (PORT_CRUMB_* there): keep the order.
 */
#ifndef configPORT_CRUMBS
#define configPORT_CRUMBS 0
#endif
typedef struct
{
    uint32_t ulInSwitch;            /*  0: 1 while SW_Handler runs (every interrupt off) */
    uint32_t ulLastIrq;             /*  4: mcause of the last freertos_irq_entry */
    uint32_t ulIrqL1;               /*  8: mcause of the handler running on a task (0: none) */
    uint32_t ulIrqL2;               /* 12: mcause of the handler nested in it (0: none) */
    uint32_t ulIrqCount;            /* 16: freertos_irq_entry entries */
    uint32_t ulSwitchCount;         /* 20: context switches */
    uint32_t ulCurrentTcb;          /* 24: pxCurrentTCB after the last switch */
    uint32_t ulNestMax;             /* 28: deepest NESTSTA at an entry (0x01 level 1, 0x03 level 2) */
    uint32_t ulNestMaxIrq;          /* 32: the mcause of that entry */
    uint32_t ulNestDeep;            /* 36: entries deeper than level 2 (V4C's HPE holds 2) */
} xPortCrumbs_t;

#if (configPORT_CRUMBS == 1)
extern volatile xPortCrumbs_t xPortCrumbs;
#endif

#if (configASSERT_DEFINED == 1)
extern void vPortValidateInterruptPriority(void);
#define portASSERT_IF_INTERRUPT_PRIORITY_INVALID() vPortValidateInterruptPriority()
#endif

/* the optimised task selection needs clz, which RV32IMAC does not have */
#ifndef configUSE_PORT_OPTIMISED_TASK_SELECTION
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#endif
#if (configUSE_PORT_OPTIMISED_TASK_SELECTION == 1)
#error "configUSE_PORT_OPTIMISED_TASK_SELECTION is not supported by this port"
#endif

#define portTASK_FUNCTION_PROTO(vFunction, pvParameters) void vFunction(void *pvParameters)
#define portTASK_FUNCTION(vFunction, pvParameters)       void vFunction(void *pvParameters)

#define portNOP()            __asm volatile("nop")
#define portINLINE           __inline
#ifndef portFORCE_INLINE
#define portFORCE_INLINE     inline __attribute__((always_inline))
#endif
#define portMEMORY_BARRIER() __asm volatile("" ::: "memory")

#ifdef __cplusplus
}
#endif

#endif /* PORTMACRO_H */
