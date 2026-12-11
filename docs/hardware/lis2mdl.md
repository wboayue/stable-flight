# LIS2MDL / IIS2MDC

ST 3-axis magnetometers: the [ARK FPV](ark-fpv.md)'s onboard magnetometer, and the [ARK SAM
GPS](ark-sam-gps.md)'s IIS2MDC. Driver: `stable-flight-drivers::lis2mdl` (#132).

## Identity

| Item | Value | Source |
|---|---|---|
| Parts | LIS2MDL (Betaflight's name) and IIS2MDC (ArduPilot's): same die and register map | ST datasheets |
| WHO_AM_I (0x4F) | 0x40 for both: the ID can't tell them apart | ST `lis2mdl-pid` `lis2mdl_reg.h` |
| I2C address | 0x1E, fixed | datasheet |

## Configuration

| Register | Value | Why | Source |
|---|---|---|---|
| CFG_REG_A (0x60) | SOFT_RST (bit 5), then poll until the chip clears it | configuring before it clears lets the reset wipe the mode back to idle | ark-fpv-discovery's driver |
| CFG_REG_C (0x62) | 0x10: block data update | a value's two bytes come from one conversion | datasheet |
| CFG_REG_B (0x61) | 0x02: offset cancellation | | datasheet; ST `lis2mdl-pid` example |
| CFG_REG_A (0x60) | COMP_TEMP_EN (bit 7), ODR bits 3:2 (10, 20, 50, 100 Hz), MD 00 continuous; written last, read back | | datasheet |
| Data, 0x68..0x6D | X, Y, Z, each little-endian `i16`; 1.5 mG (0.15 µT) a count | | ST `lis2mdl-pid` `lis2mdl_from_lsb_to_mgauss` |
| Axes | left-handed as the datasheet draws them: the driver negates Z for a right-handed frame | a rotation can't map a mirror image onto the body | PX4 `iis2mdc` and ArduPilot `AP_Compass_IIS2MDC`, both negating Z alone |

## Observed

- The first continuous-mode write after a reset often doesn't take: MD reads back idle and the
  outputs freeze. Writing it again until it reads back continuous works (ark-fpv-discovery's
  driver); the driver gives up after 10 tries.
