# The ARK FPV's ROM DFU leave never runs the firmware; the watchdog does

**Measured:** 2026-12-11, ARK FPV (STM32H743) on USB to a Mac, dfu-util 0.11 (#840).

## What was measured

Scratch firmware recorded registers to flash (bank 2 sector 7) at the first instruction
(`__pre_init`), at RTIC's `init`, and in the default and hard-fault handlers, and lit an LED
from assembly before touching the stack. The records were read back over DFU
(`dfu-util -U`), the LEDs read by eye.

| Exit from DFU | LEDs | Records |
|---|---|---|
| Power-on, no BOOT0 | boots | `__pre_init`, then `init` |
| `dfu-util -s 0x08000000:leave` after a flash (×4) | dark, no USB device | none |
| `dfu-util -e -R` (detach, USB reset) | dark, no USB device | none |
| DfuSe `SET_ADDRESS 0x08000299` (`Reset`) + zero-length `DNLOAD` | dark, no USB device | none |

Not one instruction of the firmware runs after any DFU leave, so no startup code can recover
from it.

A software jump to the ROM bootloader (its vector table at `0x1FF0_9800`, AN2606), from `init`
before any clock setup, brings up `0483:df11`. With the independent watchdog armed before the
jump (/256, reload 4095, its longest: ~33 s on the 32 kHz LSI):

| Case | Result |
|---|---|
| DFU left idle | reset 36 s after arming, every time (3 cycles) |
| One dfu-util call writing 231 KB | cut off by the watchdog at 89%, 40 s into the call |
| One call per 128 KB sector, the last with `:leave` (5 rounds, A/B images) | sector 0: 23–24 s, sector 1: 17–18 s; the watchdog reset the board 20–21 s after the leave; each round's marker read back as the image just flashed |

The ROM doesn't feed the watchdog while DFU idles, but something in each download call
restarts its countdown, most likely the erase dfu-util asks for first. Writes run at about
6 KB/s.

## What follows

- Flash one 128 KB sector per dfu-util call, the last with `:leave`, inside the watchdog's
  ~35 s window; a sector near 30 s is close to being cut off. `just fw-flash` does this.
- Enter DFU from the firmware with the watchdog armed: the watchdog, not the leave, boots the
  new firmware, and boots the old one again when nobody flashes.
- A DFU entered with BOOT0 arms no watchdog: after flashing, replug.
- A mark in AXI SRAM's `.uninit` that asks the next boot for DFU must be one aligned 64-bit
  word: a 4-byte-aligned `[u32; 2]` mark didn't survive the reset (the board booted the
  firmware), and the 8-byte-aligned word did. AXI SRAM's ECC holds a write narrower than its
  64-bit word in a buffer that a reset drops. The firmware keeps its mark in an RTC backup
  register instead, which carries no ECC: at power-on, an ECC word nothing has written can
  read as an uncorrectable error (AN5342).
