# FreeRTOS for the CH592 (QingKe V4C)

* **Kernel:** FreeRTOS Kernel V11.3.0 (MIT), unmodified, as in the FreeRTOS
  example of WCH's CH592 EVT.
* **Port:** `portable/GCC/RISC-V_QingKeV4C/`, derived from WCH's port in that
  example (Apache-2.0, Copyright (c) 2021 Nanjing Qinheng Microelectronics).
  The changes are listed below.

| | |
|---|---|
| `*.c`, `include/` | the kernel: tasks, queues, lists, timers, event groups, stream buffers |
| `portable/GCC/RISC-V_QingKeV4C/portmacro.h` | types, critical sections, yield, interrupt priority rules |
| `portable/GCC/RISC-V_QingKeV4C/port.c` | the tick (TMR3), the scheduler start, a new task's stack frame, the FromISR priority check |
| `portable/GCC/RISC-V_QingKeV4C/portASM.S` | the context switch (`SW_Handler`), the first task, the entry of every peripheral interrupt (`freertos_irq_entry`) |

The application's settings are in `inc/FreeRTOSConfig.h`, not here. The port
also needs two other files of the project:

- `device/startup/startup_CH592.S`: the vector table (every peripheral vector
  points at `freertos_irq_entry`), `irq_handler_table`, interrupt nesting off,
  the default priorities, and `main()` entered with interrupts off;
- `device/linker/Link.ld`: `_eusrstack` (the interrupt stack), with the hot
  kernel functions in `.highcode`.

Not included:
- `croutine.c`: co-routines are off.
- The `MemMang` heaps: allocation is static only (no heap). If a project
  wants `xTaskCreate()`, copy `heap_4.c` from WCH's example into
  `portable/MemMang/` and set `configSUPPORT_DYNAMIC_ALLOCATION 1`.

## How it works

**Tick: TMR3, 1 kHz** (`configTICK_RATE_HZ`).
- TMR3 counts the core clock and wraps at `SystemCoreClock / 1000`. Its
  handler, `TMR3_IRQHandler` in `port.c`, overrides the weak one in the startup
  file.
- WCH's port uses SysTick (`SysTick_Config()`, reload and interrupt every
  tick). That cannot work here: SysTick is the free-running time base of
  `delay_us()` and of the whole BLE port. The BLE port uses it for:
  - the PHY's precise TX/RX start waits;
  - the RTC rate measurement;
  - the RNG's timestamps and the statistics.

  These read `SysTick->CNT` and subtract, assuming it never reloads.
- TMR3 belongs to the kernel; TMR0-TMR2 are free for the application.

**Context switch: the software interrupt.**
- `portYIELD()` pends the SWI, which has the lowest priority (0xE0). It is
  taken only when no handler is active, so always from task level.
- `SW_Handler` saves the task's 32-word frame on the task's stack. It then
  runs `vTaskSwitchContext` on the interrupt stack and restores the next task.
- It sets intsyscr bit 5 (GIHWSTKNEN): interrupts stay off until its `mret`,
  and that `mret` skips the HPE restore.

**Interrupt entry: `freertos_irq_entry`.**
- Vectors 16-35 all point at it. It looks up the real handler in
  `irq_handler_table` by `mcause`, switches to the interrupt stack (the old sp
  waits in `mscratch`), and calls the handler as a plain function.
- The hardware prologue/epilogue (HPE) has already saved the caller-saved
  registers to its internal stack. So nothing lands on the task's stack, and
  task stacks only need their own calls plus the 128-byte frame.
- Interrupt nesting (intsyscr bit 1) is off at task level, so nothing can
  preempt the entry before it has switched stacks. It turns nesting on while
  the handler runs and off again on the way out.
- A nested (zero-latency) interrupt sees nesting on: it is already on the
  interrupt stack and calls its handler directly.
- This is WCH's `unified_interrupt_entry` with `ENABLE_INTERRUPT_NEST=1`. Two
  levels at most, which is what V4C's HPE holds.

**Priorities.**
- V4C has 3 priority bits (`PFIC_IPRIOR` bits 7:5). Bit 7 is the only
  preemption bit, so there are two groups:

  | `IPRIOR` | group | may call FreeRTOS | preempted by |
  |---|---|---|---|
  | 0x00-0x60 | zero latency | **no** | nothing (one level) |
  | 0x80-0xE0 | kernel aware | `...FromISR()` only | zero latency |

  Within a group, interrupts never preempt each other; the priority only
  decides which pending one goes first. So a kernel-aware handler never
  interrupts another kernel-aware one. The tick and the SWI are 0xE0.
- The reset value of `IPRIOR` is 0x00, which would make every interrupt zero
  latency. The startup code therefore sets IRQ 16-35 to **0xC0** (kernel
  aware); set a lower value only on purpose.
- When configASSERT is on, every FromISR call checks that no zero-latency
  interrupt is active (`vPortValidateInterruptPriority`, from `PFIC_IACTR`).

**Critical sections: the priority threshold.**
- `taskENTER_CRITICAL()` writes `PFIC_ITHRESDR = 0x80`, which holds off every
  kernel-aware interrupt. The zero-latency group keeps running.
  `taskEXIT_CRITICAL()` writes 0 at the outermost level.
- WCH's port clears mstatus.MIE instead, which holds off everything.
- `taskDISABLE_INTERRUPTS()` is the same threshold. Truly global off is
  `csrc mstatus, 8`. Do not use `__disable_irq()`/`__enable_irq()` around
  kernel calls.
- `SystemInit()`'s protected-register writes still turn all interrupts off
  for their few cycles.

**Start-up.**
- `main()` runs with interrupts off (`mstatus.MIE = 0`); the first task
  starts with them on.
- Before the scheduler, `main()` runs on the same stack that later becomes the
  interrupt stack (`__stack_size` in `Link.ld`, 1280 B).
- Polled code such as `delay_us()` works before the scheduler starts;
  interrupt handlers do not run.

## Rules for application code

- **Peripheral handlers are plain functions** (`void UART1_IRQHandler(void)`,
  no attribute). Mark them `__HIGH_CODE` (RAM).
  - `__INTERRUPT` is empty here, so bare-metal code builds as it is.
  - **Directly entered handlers need `__INTERRUPT_DIRECT`**: the core vectors
    (NMI, HardFault, ecall, ebreak) and VTF fast interrupts (`PFIC_VTFADDR`).
    They run on the current stack, which may be a task's.
- **To wait for an interrupt** after a check made with interrupts off, call
  `vPortWaitForInterrupt()`, not `__WFI()`: an interrupt that comes between the check
  and the `wfi` skips the `wfi`.
- **Leave alone:** TMR3, the SWI, `mscratch`, intsyscr, `PFIC_ITHRESDR`, and
  SysTick's configuration (reading `SysTick->CNT` is fine).
- **To wake a task from a handler:** use `...FromISR()` plus
  `portYIELD_FROM_ISR()`, at a priority of 0x80 or higher (the default).
- **A zero-latency handler (0x00-0x60):** short, no FreeRTOS calls. It
  passes work on by pending a kernel-aware interrupt (`PFIC->IPSR`).
- **Stacks are in words.** `configCHECK_FOR_STACK_OVERFLOW 2` calls
  `vApplicationStackOverflowHook()` (in `src/fatal.c`).

## Changes against WCH's port

| | WCH | here | why |
|---|---|---|---|
| tick | SysTick, reloaded, 500 Hz | TMR3, 1 kHz | SysTick must run free (delays, BLE port) |
| critical sections | `mstatus.MIE = 0` | `PFIC_ITHRESDR = 0x80` | zero-latency interrupts (the radio's BB) are not held off |
| `portSET_INTERRUPT_MASK_FROM_ISR` | empty | raises the threshold | correct when a task calls a FromISR function |
| FromISR priority check | none | `vPortValidateInterruptPriority` | catches a zero-latency handler that calls the kernel |
| `vTaskSwitchContext` | on the task's stack | on the interrupt stack | tasks need no room for the scheduler |
| new task's frame | 30 words built, 32 restored: sp ends 8 bytes above the frame, not 16-aligned, and can step past the stack array's end; slot 29 (mstatus) is loaded into tp | 32 words, sp 16-aligned, mstatus in slot 30 | an off-by-two in WCH's `pxPortInitialiseStack` |
| peripheral vectors | through the entry, except LLE (direct, for WCH's BLE library) | all through `freertos_irq_entry` | one rule for every handler |
| interrupt nesting | optional (`ENABLE_INTERRUPT_NEST`, off by default) | on | the zero-latency group needs it |
| default `IPRIOR` | 0x00 (reset) | 0xC0 | a handler enabled without a priority may use FromISR |
| ISR stack pointer | loaded from a const (`xISRStackTop`, in flash) | `la sp, _eusrstack` | a flash data load costs ~32 cycles here |
| VTF for SWI and SysTick | yes | no (vector table) | SWI only; a few cycles |
| allocation | heap (`heap_4`, 8 KiB) | static only | no heap |
| interrupt exit (level 1) | `csrc mstatus, 8`, nops, nesting off, `mret` | nesting off, nops, `mret` (MIE untouched) | a zero-latency interrupt taken in the pipeline shadow of the MIE clear enters with MIE = 0 and destroys the level's MPIE: the task resumes with MIE = 0 for good (board, 2026-11-02) |
| "nested?" in the entry | `intsyscr.INESTEN` | PFIC_GISR.NESTSTA != 0x01 | INESTEN already reads 0 in the shadow of the exit's nesting-off write |
| task mstatus | not saved (slot 29 of 30 loaded into tp) | saved and restored per task by `SW_Handler` (slot 30) | a switch taken in the shadow of a task's own MIE clear passed MIE = 0 on to the next task |
| breadcrumbs | none | `xPortCrumbs` in `.noinit` (portmacro.h): inside `SW_Handler`, the last mcause, the handler running at each nesting level, entry and switch counts, the last `pxCurrentTCB`; ~10 instructions per entry and per switch. Only with `configPORT_CRUMBS 1` (`FreeRTOSConfig.h`) | development: they survive a watchdog reset, so the next boot sees where a hang with every interrupt off was |

## Checked on the board

With a separate test project on the same kernel and port (not in this repository):
- a critical section holds off a 0xC0 interrupt, and it runs on exit;
- a 0x40 interrupt runs inside a critical section and preempts a 0xC0
  handler;
- a 0x80 interrupt waits for a 0xC0 handler (same group);
- handlers run on the interrupt stack, and a nested one stays on it;
- FromISR from a handler wakes a task;
- threshold and nesting are clean afterwards at task level;
- the TMR3 period is `SystemCoreClock / 1000` (1000.03-1000.09 ticks/s
  against a PC);
- the interrupt stack peak was 88 bytes.
