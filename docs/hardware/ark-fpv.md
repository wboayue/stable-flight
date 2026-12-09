# ARK FPV

Flight controller: [ARK FPV](https://arkelectron.com/product/ark-fpv/). Firmware:
[`firmware/ark-fpv`](../../firmware/ark-fpv/README.md).

## Identity

| Item | Value | Source |
|---|---|---|
| MCU | STM32H743 (`stm32h743vi`), Cortex-M7 | ark-fpv-discovery |
| Flash | 2 MB at `0x08000000` | `firmware/ark-fpv/memory.x` |
| RAM used | 128 KB at `0x20000000` (DTCM) | `firmware/ark-fpv/memory.x` |

## Connections

| Function | Part | Bus / pin | Source |
|---|---|---|---|
| Status LEDs | red, green, blue | PE3, PE4, PE5; active low | ark-fpv-discovery; bench 2026-12-08 |
| IMU | IIM-42653 | SPI1, data-ready interrupt | ark-fpv-discovery (#130) |
| Barometer | BMP3xx | I2C2 | ark-fpv-discovery (#131) |
| Magnetometer | LIS2MDL | I2C4 | ark-fpv-discovery (#132) |
| GPS port | 6-pin JST-GH (Pixhawk standard): 5V, RX, TX, SCL, SDA, GND | UART and I2C: unknown | [ARK SAM GPS docs](https://docs.arkelectron.com/products/gps/ark-sam-gps/hardware) (#129) |
| USB | USB OTG, DFU bootloader `0483:df11` | | bench |

## Configuration

| Item | Setting | Source |
|---|---|---|
| System clock | HSI 64 MHz / 4 × 50 = 800 MHz VCO, P / 2 = 400 MHz, VOS1; AHB 200 MHz, APB 100 MHz | `firmware/ark-fpv/src/main.rs` (`embassy_config`); bench 2026-12-08 (#261) |
| SPI1 kernel clock | PLL1_Q, VCO / 8 = 100 MHz | `embassy_config` |
| USB clock | HSI48, CRS-trimmed from USB start-of-frame | `embassy_config` |
| CSI | on: the I/O compensation cell needs it | embassy-stm32 `rcc/h.rs` |
| Flashing | hold BOOT0, tap NRST, release BOOT0; `dfu-util` to `0x08000000`; then NRST or a USB replug | ark-fpv-discovery; bench |

## Observed

- A dim red LED stays lit whenever the board has power, apart from the status red: it stays on
  while the firmware holds PE3 off, and the status red shows as a brighter red (bench
  2026-12-08, a scratch firmware cycling PE3/PE4/PE5).
- dfu-util's `:leave` doesn't reliably start the firmware; boot with NRST or a USB replug (bench).

## Open

- GPS port UART and I2C bus: PX4 `boards/ark/fpv` (#129).
- RC receiver UART and pins (#134); ESC outputs and their timers (#135).
