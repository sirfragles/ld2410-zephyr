# LD2410 basic sample

Reads the firmware version and settings of the sensor, then prints one report
per second using the driver's callback API. It does not change any setting.

## Hardware

- Seeed XIAO BLE (nRF52840)
- Seeed 24GHz mmWave for XIAO, or a HiLink LD2410 / LD2410B / LD2410C module

The Seeed board plugs onto the XIAO and uses the pins below. A bare module
needs 5 V on VCC.

| XIAO pin | nRF pin | LD2410 pin | Function        |
|----------|---------|------------|-----------------|
| D2       | P0.28   | TX         | UART RX         |
| D3       | P0.29   | RX         | UART TX         |
| D10      | P1.15   | OUT        | GPIO (optional) |
| 5V       | -       | VCC        | Power           |
| GND      | -       | GND        | Ground          |

The overlay expects the sensor at **9600 baud**. See "Baud rate" in the
[main README](../../README.md) if yours still uses the factory 256000.

## Building and flashing

From the west workspace root, with the module at `modules/lib/ld2410`:

```bash
west build -b xiao_ble modules/lib/ld2410/samples/basic
```

Double-click RESET on the XIAO to enter the UF2 bootloader, then:

```bash
west flash
```

Once one of these samples runs on the board, sending the letter `b` on its
USB serial port restarts it into the bootloader, so RESET is not needed.

## Output

```
<inf> app: Firmware V2.44.25070917
<inf> app: Max gate: moving 3, stationary 3; unoccupied after 5 s
<inf> app: [stationary] moving 58 cm (E0), stationary 58 cm (E100), OUT pin 1
```
