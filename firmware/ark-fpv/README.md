# ark-fpv

Stable Flight firmware for the [ARK FPV](https://arkelectron.com/product/ark-fpv/) flight
controller (STM32H743, Cortex-M7), on [RTIC 2](https://rtic.rs/2/book/en/). Pins, buses, clocks,
memory map, flashing, and bench quirks: the [ARK FPV spec sheet](../../docs/hardware/ark-fpv.md).

RTIC owns scheduling and `embassy-stm32` the hardware, without the Embassy executor
([board runtime](../../docs/architecture/flight-loop.md#board-runtime)). Embassy's interrupts (DMA,
`embassy-time` on TIM12) run one NVIC level above the flight task.

**Status: stub.** It runs the core `FlightLoop` (`CopterGuidance` → `CopterStabilizer` →
`TableMixer::quad_x`) at 250 Hz on the SysTick monotonic (I-cache on), with placeholder components
in `src/stub.rs`:

| Component | Stub | Replaced by ([`ark-fpv` milestone](https://github.com/wboayue/stable-flight/milestone/3)) |
|---|---|---|
| Commander | `HoldCommander`: zero throttle, level, disarmed (armed with `bench-armed`) | receiver input |
| State source | `Fused<HeldSensors, FusionNav>`: the board estimator (core's `fusion-nav`) on readings held level, at rest | the board's IMU, barometer, and magnetometer ([#133](https://github.com/wboayue/stable-flight/issues/133)) |
| Actuator | `NullActuator`: discards motor commands | ESC output (PWM/DShot) |
| Telemetry | `()` | USB telemetry |

No sensors are read and no motors are driven. The estimator is the one the board will fly on,
so its flash and timing are real: it adds 64.3 KB of flash (46.6 KB to 110.9 KB) and 6 KB of
RAM, and fusion-nav measures its worst IMU step on this board at 280 µs, against the 4 ms tick.

## Build

This is a nested workspace, excluded from the repo root. Build it from this directory so
`.cargo/config.toml` (target `thumbv7em-none-eabihf`, linker script) applies. Running with
`--manifest-path` from the root would target the host instead. From the repo root, the `just`
recipes handle this:

```bash
just fw-build   # release build
just fw-size    # flash/RAM usage (cargo install cargo-binutils; rustup component add llvm-tools)
```

`just fw-build bench-armed` (or `cargo build --release --features bench-armed` here) arms
`HoldCommander`, so each tick runs guidance, the stabilizer, and the mixer instead of the
disarmed short path; use it to check loop timing on the board (blue LED). Flash is the same
either way. Never ship it with real ESC output.

The release profile is size-tuned (`opt-level = "s"`, LTO). CI builds the firmware and prints
its size, so a core change that breaks the link fails the PR and flash growth shows in the log.

## Flash

The stub has no USB, so enter the ROM bootloader by hand: hold **BOOT0**, tap **NRST**, release
**BOOT0**, then:

```bash
just fw-flash   # objcopy → dfu-util to 0x08000000 (needs dfu-util); fails unless the download completes
```

Press **NRST** afterwards to boot cleanly, or unplug and replug USB.

## Verification

Run the board suite after a firmware or driver change and before any flight: `just
board-check` checks the board, each sensor, and the outputs with props off, over the link
([#820](https://github.com/wboayue/stable-flight/issues/820), planned; until then the LEDs
below). Flight logic itself is verified on the host
([verification](../../docs/architecture/verification.md)).

## LEDs

| LED | Meaning |
|---|---|
| Green | Toggles every second: firmware alive |
| Blue | Last second: the loop ran 250 ± 1 ticks, none overran its 4 ms slot |
| Red (green toggling) | Last second: the loop rate was off or a tick overran |
| Red alone, green stopped | Panic: interrupts off, firmware halted |

A dim red lit whenever the board has power isn't one of these ([spec sheet](../../docs/hardware/ark-fpv.md#observed)).
