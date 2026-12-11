# Hardware

One spec sheet per board or peripheral: the facts needed to configure it, written down when we
learn them (from a datasheet, a vendor page, another stack's board config, or the bench). The
firmware reads like the sheet: a pin, bus, address, clock, or setting in code matches a row here.

Each sheet:

- **Identity:** the part and its key chips, with a link to the vendor's page.
- **Connections:** connectors and pinouts, buses, pins, addresses, interrupt lines.
- **Configuration:** clocks, modes, protocols, baud rates, init sequences: what must be set and to what.
- **Observed:** behavior seen on the bench that docs don't state (an LED always lit, a quirk).
- **Open:** what isn't known yet, and where to look.

Every row cites its source: a vendor doc, a datasheet section, another flight stack's board
config (PX4 `boards/<vendor>/<board>`, by path; no line numbers), `ark-fpv-discovery`, or
**bench** with the date. A fact from docs that the bench confirms says both. What the firmware
does with the hardware (LED meanings, task rates) stays in the board's firmware README.

| Sheet | What |
|---|---|
| [ARK FPV](ark-fpv.md) | Flight controller (STM32H743) |
| [IIM-42653](iim-42653.md) | IMU (gyro and accelerometer), on the ARK FPV |
| [BMP388 / BMP390](bmp3xx.md) | Barometer, on the ARK FPV |
| [LIS2MDL / IIS2MDC](lis2mdl.md) | Magnetometer, on the ARK FPV and the ARK SAM GPS |
| [ARK SAM GPS](ark-sam-gps.md) | GNSS (u-blox SAM-M10Q) and magnetometer (IIS2MDC) |
