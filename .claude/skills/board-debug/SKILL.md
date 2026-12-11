---
name: board-debug
description: Find why stable-flight firmware misbehaves on the ARK FPV with no debug probe attached (dark LEDs, no USB device, a hang or a fault). Covers bisecting by features, LED markers, a fault record read back over DFU, and stack frame sizes from the ELF.
---

# Board debug without a probe

The board's facts (LED pins, DFU, memory map) are in the
[spec sheet](../../../docs/hardware/ark-fpv.md); this is the procedure. Each step costs the
maintainer a DFU cycle (hold BOOT0, tap NRST, release BOOT0; NRST after the flash), so say what
each LED state will mean before asking for it.

## Rules

- Throwaway builds only, in a scratch worktree with its own `CARGO_TARGET_DIR`: markers, fault
  handlers, and patched dependencies never land. The fix lands with a check that fails without
  it (AGENTS.md, **Testing**).
- Signal with green and blue only. Red can't be told from the power LED at a distance.
- Flash a scratch binary with `dfu-util -a 0 -s 0x08000000 -D <bin>`. Wait for the DFU device
  (`dfu-util -l | grep 0483:df11`) in a loop instead of asking twice.

## Steps

1. **Read the LEDs** on the build that fails ([firmware README](../../../firmware/ark-fpv/README.md#leds)).
   Green not toggling within a second means the firmware never reached its LED task: a hang or
   a fault before it, or a task at the LED task's priority that never yields.
2. **Bisect by features:** `just fw-flash <features>` with the suspect feature off (for the
   USB link, `bench-armed`). If that build blinks, the fault is in what the feature adds.
3. **Size the stack** before anything slower: `just fw-size` prints the largest frames and the
   stack's headroom. A frame near the stack's size corrupts statics or faults (#829). A big
   `init` frame can be a large `Local` field copied through it (RTIC moves `Local` by value):
   build it into an `#[init(local)]` slot and hold a `&'static mut` (#828).
4. **LED markers:** write GPIOE's BSRR directly (`0x5802_1018`; PE4 green, PE5 blue, active
   low) at each step of the suspect path, each step a distinct steady state. For code inside a
   dependency, copy the crate into the scratch worktree and point `[patch.crates-io]` at it.
   Add a `#[cortex_m_rt::exception] HardFault` that blinks green fast, so a fault reads apart
   from a hang. A steady state means a hang there; the fast blink, a fault somewhere after the
   last marker.
5. **Fault record:** the ROM bootloader won't upload RAM, so have the scratch `HardFault`
   handler write the stacked PC, LR, xPSR, CFSR (`0xE000_ED28`), HFSR, MMFAR, BFAR, SP, and
   r0–r3 to an unused flash sector (bank 2 sector 7, `0x081E_0000`: unlock `FLASH_KEYR2`, erase
   the sector, program 256-bit words). After the fault, reset into DFU and read it:
   `dfu-util -a 0 -s 0x081E0000:64 -U fault.bin`, then `xxd -e -c 4 fault.bin`. Wait for the
   board to leave DFU and come back before reading, or you read the last record.
6. **Map the record:** `llvm-nm` for the symbol an address falls in (statics, RTIC resources),
   `llvm-objdump -d -C` for the code at the PC. A PC in RAM with CFSR INVSTATE is a return
   through a corrupted stack; an SP below the statics' end is an overflow.

`llvm-nm` and `llvm-objdump` come with the `llvm-tools` component:
`$(rustc --print sysroot)/lib/rustlib/<host>/bin/`.
