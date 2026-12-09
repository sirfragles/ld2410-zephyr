# LD2410 diagnostics sample

A hardware check to run when a sensor does not answer, or after wiring a new
one. Hardware, wiring and build steps are the same as for the
[basic sample](../basic/README.md); build `samples/diagnostics` instead.

Each cycle it:

1. searches for the baud rate the sensor uses (needs a UART driver with
   runtime configuration),
2. runs every read command and prints the result,
3. writes the settings it read back unchanged,
4. checks engineering mode and the Zephyr sensor API,
5. opens 50 configuration sessions while reports are streaming.

The sensor configuration is left as it was.

## Changing the baud rate of the sensor

Build with the rate you want, for example to move a sensor to 115200:

```bash
west build -b xiao_ble modules/lib/ld2410/samples/diagnostics -- -DCONFIG_DIAG_SET_SENSOR_BAUD=115200
```

The sample finds the sensor at its current rate, tells it to switch, restarts
it and follows with the host UART. The sensor keeps the new rate: update
`current-speed` in your devicetree afterwards.

If the host UART cannot do the new rate (an nRF52 refuses 256000), the sample
says so, and the next cycle searches for the closest rate that works. On a
XIAO nRF52840 that is 250000; see the main README for the measurement.

## Output

```
===== LD2410 diagnostics, cycle 1 =====
baud 9600: sensor answers
PASS  sensor answers on UART (ret=0)
PASS  reports received (about 10 per second) (ret=20)
...
PASS  50 config sessions while reports are streaming (ret=0)
RESULT cycle 1: 24 passed, 0 failed
```
