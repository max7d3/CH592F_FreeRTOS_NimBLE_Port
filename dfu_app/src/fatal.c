// fatal.c: every fatal path ends in a reset (fatal.h)

#include "fatal.h"

#include "FreeRTOS.h"
#include "task.h"

#include "system_ch592.h"
#include "ch592_port.h"

void fatal_error(void)
{
    ch592_port_panic(NULL, NULL, 0, 0);
}

// newlib's assert(), used by NimBLE and the application
void __assert_func(const char *file, int line, const char *func, const char *expr)
{
    (void)file;
    (void)line;
    (void)func;
    (void)expr;

    fatal_error();
}

// configASSERT() (FreeRTOSConfig.h)
void vAssertCalled(const char *file, int line)
{
    (void)file;
    (void)line;

    fatal_error();
}

// Called at a context switch if the stack pointer or the stack's last 16 bytes show an overflow
void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;
    (void)task_name;

    fatal_error();
}

// The BB interrupt came through the vector table, not its VTF channel. Called by freertos_irq_entry.
void BB_ViaTable_IRQHandler(void)
{
    fatal_error();
}

// ---- CPU exceptions ----

/*
 * A core vector, entered directly on whatever stack was current. That stack may be the cause of the
 * fault, so the handler uses none: interrupts off, sp to the top of the interrupt stack, then
 * system_reset().
 */
__attribute__((naked, noreturn)) void HardFault_Handler(void)
{
    __asm__ volatile(
        "csrc 0x800, %0\n"
        "la   sp, _eusrstack\n"
        "j    system_reset\n"
        : : "r"(0x88u));
}

/*
 * The other core vectors, which would otherwise spin in the startup code's default handler. Vector
 * table slots: NMI 2, ecall 5 (from M mode) and 8 (from U mode), ebreak 9. GCC emits c.ebreak on
 * paths that it proves to fault, for example the use of a pointer after a NULL check.
 */
void NMI_Handler(void) __attribute__((alias("HardFault_Handler"), noreturn));
void Ecall_M_Mode_Handler(void) __attribute__((alias("HardFault_Handler"), noreturn));
void Ecall_U_Mode_Handler(void) __attribute__((alias("HardFault_Handler"), noreturn));
void Break_Point_Handler(void) __attribute__((alias("HardFault_Handler"), noreturn));
