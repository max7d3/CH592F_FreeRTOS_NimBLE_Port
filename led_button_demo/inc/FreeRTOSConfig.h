/*
 * FreeRTOSConfig.h: the application's FreeRTOS settings. The kernel and the CH592 port are in
 * device/FreeRTOS (see its README.md). Reference: https://www.freertos.org/a00110.html
 *
 * portASM.S includes this file too: outside the __ASSEMBLER__ guards, plain #defines only.
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include "syscfg/syscfg.h"

#ifndef __ASSEMBLER__
#include "system_ch592.h"
#endif

/* Scheduler */
#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configTICK_RATE_HZ                      1000        /* TMR3; 1 ms ticks */
#define configTICK_TYPE_WIDTH_IN_BITS           TICK_TYPE_WIDTH_32_BITS
#define configCPU_CLOCK_HZ                      SYSTEM_CORE_CLOCK_HZ
/*
 * 5 NimBLE (link layer and host, ch592_port.h), 4 the timer task if it is turned on, 1-3 the
 * application, 0 idle. Each priority costs a 20-byte ready list.
 */
#define configMAX_PRIORITIES                    6
#define configMAX_TASK_NAME_LEN                 8
#define configIDLE_SHOULD_YIELD                 1

/*
 * Low power (ch592_port.h): 0 none (the idle task spins), 1 WFI in the idle task, 2 tickless idle
 * with WFI, 3 tickless idle with the chip's Sleep mode between radio events.
 */
#ifndef CH592_PORT_SLEEP
#define CH592_PORT_SLEEP                        3
#endif

#if (CH592_PORT_SLEEP >= 2)
#define configUSE_TICKLESS_IDLE                 2           /* the port's own: ch592_port_sleep() */
#define portSUPPRESS_TICKS_AND_SLEEP(x)         ch592_port_sleep(x)
#ifndef __ASSEMBLER__
void ch592_port_sleep(uint32_t idle_ticks);
#endif
#else
#define configUSE_TICKLESS_IDLE                 0
#endif

/*
 * Memory: static only, no heap (pvPortMalloc is not linked). Create tasks, queues and semaphores
 * with the ...Static() functions. The kernel provides the idle and timer tasks' memory itself.
 */
#define configSUPPORT_STATIC_ALLOCATION         1
#define configSUPPORT_DYNAMIC_ALLOCATION        0
#define configKERNEL_PROVIDED_STATIC_MEMORY     1

/*
 * Stacks are in words (4 bytes). Interrupts and the scheduler run on the interrupt stack
 * (__stack_size in Link.ld), so a task needs its own calls plus the 128-byte saved frame.
 * The idle task: 448 bytes when it runs the tickless sleep (ch592_port_sleep() down to
 * wch_df_flash_idle()), else 256 bytes, enough for the idle loop and the WFI hook. A larger idle
 * hook needs more.
 */
#if (CH592_PORT_SLEEP >= 2)
#define configMINIMAL_STACK_SIZE                112
#else
#define configMINIMAL_STACK_SIZE                64
#endif
#define configCHECK_FOR_STACK_OVERFLOW          2           /* the hook is in src/fatal.c */

/*
 * Interrupt priorities (PFIC_IPRIOR values, bits 7:5; see portmacro.h):
 *   0x00-0x60  zero latency: never masked, must not call FreeRTOS
 *   0x80-0xE0  kernel aware: may call ...FromISR(). The startup code puts every peripheral
 *              interrupt at 0xC0.
 */
#define configKERNEL_INTERRUPT_PRIORITY         0xE0        /* tick and context switch */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    0x80

/*
 * Features. NimBLE's porting layer (npl_freertos.c) has its own mutex and semaphore and uses task
 * notification index 1; index 0 and the FreeRTOS mutexes are the application's.
 */
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_TASK_NOTIFICATIONS            1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES   2
#define configQUEUE_REGISTRY_SIZE               0
#define configUSE_QUEUE_SETS                    0
#define configUSE_IDLE_HOOK                     (CH592_PORT_SLEEP == 1)    /* src/main.c: WFI */
#define configUSE_TICK_HOOK                     0
#define configUSE_MALLOC_FAILED_HOOK            0
#define configUSE_TRACE_FACILITY                0
#define configGENERATE_RUN_TIME_STATS           0
#define configUSE_CO_ROUTINES                   0
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0           /* no clz on RV32IMAC */

/*
 * Software timers: off; NimBLE's callouts run on the RTC. If turned on, the timer task must stay
 * below the NimBLE task (priority 5).
 */
#define configUSE_TIMERS                        0
#define configTIMER_TASK_PRIORITY               4
#define configTIMER_QUEUE_LENGTH                4
#define configTIMER_TASK_STACK_DEPTH            128         /* timer callbacks run here */

/*
 * Development options of the port (portmacro.h):
 *   CRITICAL_STATS  measures the longest task-level critical section and tick handler, which hold
 *                   off the BLE port's LLE and RTC interrupts (ch592_port_get_stats())
 *   STALL_HOOK      calls the application's vPortStallHook() at every outermost critical section
 *   CRUMBS          records interrupts and context switches in .noinit RAM (xPortCrumbs)
 */
#define configPORT_CRITICAL_STATS               0
#define configPORT_STALL_HOOK                   0
#define configPORT_CRUMBS                       0

/* API functions */
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetIdleTaskHandle          1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_xTaskGetSchedulerState          1           /* NimBLE NPL: ble_npl_os_started() */
#define INCLUDE_eTaskGetState                   1
#define INCLUDE_xTimerPendFunctionCall          0

#ifndef __ASSEMBLER__
/* The application defines vAssertCalled() (src/fatal.c). */
void vAssertCalled(const char *file, int line);
#define configASSERT(x)     do { if ((x) == 0) vAssertCalled(__FILE__, __LINE__); } while (0)
#endif

#endif /* FREERTOS_CONFIG_H */
