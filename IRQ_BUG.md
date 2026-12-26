On a standard RISC-V core, starting an interrupt clears MIE. Nothing can interrupt the handler until software
saves the state and turns interrupts on again.

WCH's QingKe V4 core has nesting in hardware. It **leaves MIE at 1** inside a handler, and the interrupt
controller decides by priority who may interrupt whom. That is fast and needs little code. But there is only
one MPIE bit for all levels, and each nested interrupt overwrites it. Normally nobody notices, because
it overwrites a 1 with a 1.

### The bug

This is the end of the interrupt entry in WCH's FreeRTOS example, with nesting enabled. The port had copied it:

```asm
    csrc mstatus, 8       # MIE = 0: interrupts off
    nop                   # wait for the 3-stage pipeline
    nop
    nop
    csrc 0x804, 0x02      # nesting off
    nop
    csrr sp, mscratch
    mret                  # MIE = MPIE
```

It looks careful. But the core can still accept an interrupt for a few instructions **after** MIE is
cleared, which is why the `nop`s are there. They protect the code that follows, not MPIE:

| Step | MIE | MPIE |
|---|---|---|
| A task is running | 1 | |
| Interrupt A starts | 1 | 1 |
| A is finished and clears MIE | 0 | 1 |
| Interrupt B, with a higher priority, still gets in and copies MIE | 0 | **0** |
| B ends: MIE = MPIE | 0 | 0 |
| A ends: MIE = MPIE | **0** | 0 |
| The task continues, with interrupts off for good | 0 | 0 |

There is no fault and no wrong address. The task simply continues, and nothing ever interrupts it again. The
window is about three instructions long. With the interrupt rates of the test, an estimate gave one hit every
few minutes, which fits what was seen.

### The fix

Turn nesting off first, and leave MIE alone:

```asm
    csrc 0x804, 0x02      # nesting off, MIE stays 1
    nop
    nop
    nop
    csrr sp, mscratch
    mret
```

An interrupt that slips in now copies a 1, as it should. Three other places needed a change:

- **The "am I nested?" test.** WCH reads the nesting-enable bit, which is already 0 in the new window. The
  port asks the interrupt controller for the active level instead.
- **The context switch.** A switch in the same kind of window could hand "interrupts off" to the next task.
  Each task now saves and restores its own `mstatus`.
- **Short "interrupts off" sections** that restore only MIE. Inside a handler they can lose MPIE the same way,
  so they now restore both bits (`0x88`).

### Does it affect other WCH chips?

Probably, but **only the CH592F (QingKe V4C) was tested.** What is known:

- WCH's manual describes the MIE behaviour for the whole V4 series: V4A, V4B, V4C, V4F and V4J. The other core
  families were not checked.
- The late interrupt itself was not isolated in a small test program. The cause was worked out from the
  register record and the code, and the fix confirmed it.

Code on such a core is at risk when all three are true:

1. interrupt nesting is on, and interrupts with different preemption levels are used;
2. code that runs **inside a handler** clears MIE;
3. it does not restore MPIE afterwards.

WCH's `sys_safe_access_enable()` / `sys_safe_access_disable()` for the CH59x match points 2 and 3 when they
are called from a handler. This follows from reading the code; it was not seen to fail on the board.

The safe patterns are to clear and restore MIE and MPIE **together** (`0x88` in CSR `0x800`), or not to touch
MIE in a handler at all. A typical sign of the bug is a board that freezes at random without any fault, with
`mstatus` showing MIE and MPIE both 0 in normal code.
