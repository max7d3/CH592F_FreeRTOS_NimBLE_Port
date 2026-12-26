#pragma once

/*
 * fatal: errors that the firmware cannot handle end in a chip reset through the watchdog, ~0.56 s
 * later. The board then boots and advertises again. No record of the cause is kept.
 *
 * Covered (fatal.c):
 * - fatal_error(), for the application's own errors;
 * - assert() (NimBLE, the application) and configASSERT() (FreeRTOS);
 * - a task's stack overflow, checked at each context switch;
 * - CPU exceptions: HardFault (illegal instruction, jump to a bad address), NMI, ecall, ebreak.
 *   These reset without stopping the radio first;
 * - the radio's BB interrupt arriving through the vector table instead of its VTF channel, a set-up
 *   error of the port.
 *
 * Not covered: bad data addresses. The CH592 raises no fault for a load or store to an unmapped
 * address, a store through NULL (ignored) or a misaligned store, so the code runs on with wrong
 * data. A hang with every interrupt off needs the watchdog (watchdog.h).
 */

// Stops the radio and resets the chip. May be called before ch592_port_init().
__attribute__((noreturn)) void fatal_error(void);
