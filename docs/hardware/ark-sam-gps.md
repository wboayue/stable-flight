# ARK SAM GPS

GNSS and magnetometer module: [ARK SAM GPS](https://docs.arkelectron.com/products/gps/ark-sam-gps)
(also the MINI). Driver: #129.

## Identity

| Item | Value | Source |
|---|---|---|
| GNSS | u-blox SAM-M10Q, 4 concurrent GNSS, spoofing and jamming detection | ARK docs |
| Magnetometer | ST IIS2MDC | ARK docs |
| LED | one, "GPS fix" | ARK docs |
| Power | 5 V, 15 mA average, 20 mA max | ARK docs |
| Size | 36 × 36 × 8 mm, 11 g (MINI: 32.25 × 16 × 8 mm, 8 g) | ARK docs |

## Connections

6-pin JST-GH, Pixhawk standard, to the flight controller's GPS port (ARK FPV: its GPS port,
GPS 1 in PX4; [ARK FPV](ark-fpv.md)).

| Pin | Signal | Level |
|---|---|---|
| 1 | 5V | 5.0 V |
| 2 | RX (GNSS UART in; from FC TX) | 3.3 V |
| 3 | TX (GNSS UART out; to FC RX) | 3.3 V |
| 4 | SCL (IIS2MDC) | 3.3 V |
| 5 | SDA (IIS2MDC) | 3.3 V |
| 6 | GND | |

Source: [ARK SAM GPS hardware](https://docs.arkelectron.com/products/gps/ark-sam-gps/hardware).

## Configuration

| Item | Setting | Source |
|---|---|---|
| Magnetometer axes (Betaflight) | Betaflight's driver flips X, so connector forward is +X there | ARK docs (Betaflight notes) |

## Open

- Power-on protocol and baud rate of the SAM-M10Q UART: u-blox M10 integration manual and
  interface description (#129).
- Navigation rate with 4 constellations (#129).
- IIS2MDC I2C address: ST datasheet (0x1E for the onboard part of the same family, [ARK FPV](ark-fpv.md)).
- IIS2MDC rotation for our firmware: no driver reads it yet (#129 leaves it out).
