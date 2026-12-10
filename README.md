<!--
  SPDX-License-Identifier: Apache-2.0
-->

# LD2410 Zephyr Driver Module

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)
[![Zephyr](https://img.shields.io/badge/Zephyr-4.4-brightgreen.svg)](https://www.zephyrproject.org)

Out-of-tree Zephyr RTOS driver module for the **HiLink LD2410** family of
24 GHz FMCW mmWave human presence sensors.

Tested on Zephyr 4.4.2 with a Seeed XIAO nRF52840 and the Seeed 24GHz mmWave
for XIAO board (LD2410B, firmware V2.44). Older Zephyr releases (before 4.0)
are not supported; see [CHANGELOG.md](CHANGELOG.md).

## Features

- Zephyr sensor API (`sensor_sample_fetch()` / `sensor_channel_get()`)
- Settings as sensor attributes (`sensor_attr_set()` / `sensor_attr_get()`)
- OUT pin as a sensor trigger (`sensor_trigger_set()`)
- Settings in the devicetree, written to the sensor only when they differ
- Callback API with every report, including engineering mode (per-gate energy)
- All serial configuration commands of the LD2410 / LD2410B / LD2410C
- Devicetree binding with optional OUT pin GPIO, multi-instance
- Safe to use from several threads
- Recovers from the sensor's habit of cutting a report short to send an ACK,
  and retries commands the sensor missed
- Baud rate search and change from the host (`samples/diagnostics`)
- Unit tests for the protocol and for the driver on an emulated UART

## Supported hardware

| Module                            | Bluetooth | Light sensor | OUT pin config      |
|-----------------------------------|-----------|--------------|---------------------|
| LD2410                            | No        | No           | Fixed (active-high) |
| LD2410B                           | Yes       | Yes          | Configurable        |
| LD2410C                           | Yes       | Yes          | Configurable        |
| Seeed 24GHz mmWave for XIAO       | Yes       | Yes          | Configurable        |

> The **LD2410S** is **not supported**. It shares the frame delimiters but
> uses a different protocol.

## Installation

Add the module to your `west.yml` manifest and run `west update`:

```yaml
manifest:
  projects:
    - name: ld2410
      url: https://github.com/sirfragles/ld2410-zephyr
      revision: main
      path: modules/lib/ld2410
```

Or point a single build at a checkout:

```bash
west build -b <board> <app> -- -DZEPHYR_EXTRA_MODULES=/path/to/ld2410-zephyr
```

## Quick start

### 1. Devicetree

Add the sensor as a child of a UART node. The driver is enabled
automatically when such a node exists.

```dts
&uart1 {
    status = "okay";
    current-speed = <9600>;  /* must match the sensor, see "Baud rate" */

    ld2410: ld2410 {
        compatible = "hilink,ld2410";
        out-gpios = <&gpio1 15 GPIO_ACTIVE_HIGH>;  /* optional */
    };
};
```

A complete overlay for the XIAO BLE, including pin control, is in
[samples/basic/boards/xiao_ble.overlay](samples/basic/boards/xiao_ble.overlay).

### 2. Configuration

Nothing is required in `prj.conf`: the driver selects the UART
interrupt-driven API, the ring buffer, the sensor subsystem and, when
`out-gpios` is used, GPIO.

### 3a. Sensor API

```c
#include <zephyr/drivers/sensor.h>
#include <ld2410/ld2410.h>

const struct device *sensor = DEVICE_DT_GET_ANY(hilink_ld2410);
struct sensor_value presence, distance;

if (sensor_sample_fetch(sensor) == 0) {
    sensor_channel_get(sensor, SENSOR_CHAN_PROX, &presence);      /* 0 or 1 */
    sensor_channel_get(sensor, SENSOR_CHAN_DISTANCE, &distance);  /* metres */
}
```

### 3b. Callback API

```c
#include <ld2410/ld2410.h>

static void on_data(const struct ld2410_frame *frame, void *ctx)
{
    /* Runs in the driver's RX thread, about ten times per second */
}

static int setup(const struct device *dev, void *ctx)
{
    /* Runs in configuration mode */
    return ld2410_set_max_gate_and_duration(dev, 6, 6, 10);
}

ld2410_register_callback(sensor, on_data, NULL);
ld2410_configure(sensor, setup, NULL);
```

### 3c. Settings as attributes

```c
struct sensor_value v = { .val1 = 30 };

/* stationary targets in gate 4: one configuration session, blocks */
sensor_attr_set(sensor, SENSOR_CHAN_ALL, LD2410_ATTR_STATIC_SENSITIVITY(4), &v);
sensor_attr_get(sensor, SENSOR_CHAN_ALL,
                (enum sensor_attribute)LD2410_ATTR_NO_ONE_DURATION, &v);
```

| Attribute | `val1` |
|-----------|--------|
| `LD2410_ATTR_MAX_MOVING_GATE`, `LD2410_ATTR_MAX_STATIC_GATE` | 2 to 8 |
| `LD2410_ATTR_NO_ONE_DURATION` | seconds, 0 to 65535 |
| `LD2410_ATTR_MOVING_SENSITIVITY(gate)`, `LD2410_ATTR_STATIC_SENSITIVITY(gate)` | 0 to 100, one attribute for each gate 0 to 8 |
| `LD2410_ATTR_DISTANCE_RESOLUTION` | 20 or 75 (cm per gate); takes effect after `ld2410_restart()` |
| `LD2410_ATTR_ENGINEERING_MODE` | 0 or 1; read from the type of the latest report |

The channel must be `SENSOR_CHAN_ALL`. A write changes one value: the
driver reads the configuration first, because the sensor takes the gates
and the duration in one command, and both sensitivities of a gate in
another. Each call is a configuration session of its own; inside
`ld2410_config_enable()` / `ld2410_config_end()` of the same thread it uses
that session, which is faster for several attributes.

### 3d. OUT pin as a trigger

With `out-gpios` in the devicetree and `CONFIG_LD2410_TRIGGER_GLOBAL_THREAD=y`
or `CONFIG_LD2410_TRIGGER_OWN_THREAD=y`:

```c
static void on_presence(const struct device *dev, const struct sensor_trigger *trig)
{
    /* thread context: called when presence begins and when it ends */
    printk("presence: %d\n", ld2410_out_pin_read(dev));
}

static const struct sensor_trigger trig = {
    .type = SENSOR_TRIG_NEAR_FAR,
    .chan = SENSOR_CHAN_PROX,
};

sensor_trigger_set(sensor, &trig, on_presence);
```

A `NULL` handler turns the trigger off. The trigger and
`ld2410_out_pin_set_interrupt()` share the interrupt of the pin: use one of
them, not both.

### 3e. Settings in the devicetree

```dts
ld2410: ld2410 {
    compatible = "hilink,ld2410";
    max-moving-gate = <6>;
    max-static-gate = <4>;
    no-one-duration = <30>;
    moving-sensitivity = <50 50 40 30 20 15 15 15 15>;
    static-sensitivity = <0 0 40 40 30 30 20 20 20>;
    distance-resolution-cm = <75>;
    engineering-mode;
};
```

All of these are optional, and a property that is absent leaves the sensor
as it is. About a second after start-up the driver reads the configuration
of the sensor and writes only what differs, so an unchanged devicetree
costs no write to the flash of the sensor. This runs on the work queue of
the driver: `main()` does not wait for it, and a sensor that does not
answer is logged after three attempts while the device keeps working. A
changed `distance-resolution-cm` restarts the sensor. Set
`CONFIG_LD2410_DT_SETTINGS_AT_BOOT=n` to call `ld2410_apply_dt_settings()`
yourself; it returns the number of writes.

## Samples

| Sample                                      | What it shows                                    |
|---------------------------------------------|--------------------------------------------------|
| [samples/basic](samples/basic)              | Callback API, reading firmware version and settings |
| [samples/sensor_api](samples/sensor_api)    | The generic Zephyr sensor API                    |
| [samples/diagnostics](samples/diagnostics)  | Hardware check, baud rate search and change      |

## Baud rate

The factory default of the LD2410 is **256000 baud**. Not every UART driver
offers that rate: the Zephyr driver for the nRF52 UARTE, for one, rejects it
(`-ENOTSUP`). The module used for testing had already been set to 9600.

To move a sensor to another rate:

- with the HLKRadarTool phone app over Bluetooth
  ([Android](https://play.google.com/store/apps/details?id=com.hlk.hlkradartool),
  [iOS](https://apps.apple.com/us/app/hlkradartool/id1638651152)):
  More > Settings > serial port baud rate, or
- with [samples/diagnostics](samples/diagnostics) and
  `CONFIG_DIAG_SET_SENSOR_BAUD`, from any board that can talk to the sensor
  at its current rate. Switching between 9600 and 115200 this way was tested.

An nRF52 can still talk to a sensor at 256000: set `current-speed = <250000>`
(2.3 % off). This was measured on a XIAO nRF52840 with the Seeed mmWave
module (LD2410B, firmware V2.44.25070917): the sensor was set to 256000, the
host stayed at 250000, and three cycles of the diagnostics sample passed 24
of 24 checks each, including 50 configuration sessions per cycle while
reports were streaming. Other boards and sensor batches were not measured;
the diagnostics sample tries 250000 by itself when 256000 is refused.

### Leaving configuration mode at low baud rates

At 9600 baud the tested sensor does not always send a clean ACK to "end
configuration". In about 1 % of the sessions it either sent no ACK at all, or
put the last ACK byte and the first byte of the next report on the line as
one byte. The driver handles both: the parser accepts the merged byte, and
`ld2410_config_end()` takes a report that arrives while it waits as proof
that the sensor has left configuration mode. Measured after the fix: 1550
back-to-back sessions without a failure (about 14 failed in 1500 before).

The same test at every rate the sensor offers, 300 back-to-back sessions
each, after the fix:

| Sensor rate | Host rate | Failed sessions |
|-------------|-----------|-----------------|
| 9600        | 9600      | 0 of 300        |
| 19200       | 19200     | 0 of 300        |
| 38400       | 38400     | 0 of 300        |
| 57600       | 57600     | 0 of 300        |
| 115200      | 115200    | 0 of 300        |
| 230400      | 230400    | 0 of 300        |
| 256000      | 250000    | 0 of 300        |
| 460800      | 460800    | 0 of 300        |

One board and one sensor (XIAO nRF52840, LD2410B firmware V2.44.25070917).

### Restart at low baud rates

The sensor restarts while it still sends the ACK to "restart". At 9600 baud
the 14-byte ACK takes about 15 ms and was cut short after 10 to 13 bytes in
up to half of the restarts (20 of 50 in one run); at 115200 baud it always
arrived whole. In configuration mode the sensor only answers commands, so
`ld2410_restart()` called inside a session takes a sensor that sends again
on its own as proof of the restart: a report, or a run of unreadable bytes
when the baud rate was changed. Measured after the fix: 100 restarts at
9600, 19200, 115200 and 230400 baud, half of them with a baud rate change,
all successful; 7 of them had a cut ACK.

In your own code the sequence is `ld2410_set_baud_rate()`, `ld2410_restart()`
(both in configuration mode), then `ld2410_set_host_baud_rate()` with
`CONFIG_UART_USE_RUNTIME_CONFIGURE=y`, or a new `current-speed`.

## Kconfig options

| Option                             | Default | Description                              |
|------------------------------------|---------|------------------------------------------|
| `CONFIG_LD2410_RX_BUF_SIZE`        | 256     | UART receive ring buffer (bytes)         |
| `CONFIG_LD2410_CMD_TIMEOUT_MS`     | 200     | ACK timeout, from the end of the command |
| `CONFIG_LD2410_CMD_RETRIES`        | 2       | Retries of an unanswered command         |
| `CONFIG_LD2410_END_REPORT_WAIT_MS` | 250     | Wait for a report after an unanswered end of configuration |
| `CONFIG_LD2410_RESTART_WAIT_MS`    | 2500    | Wait for the sensor to send again after an unanswered restart |
| `CONFIG_LD2410_RESTART_RX_BYTES`   | 16      | Bytes that show a restarted sensor at another baud rate |
| `CONFIG_LD2410_ASYNC`              | n       | Adds `ld2410_configure_async()` and its work queue thread |
| `CONFIG_LD2410_ASYNC_STACK_SIZE`   | 2048    | Stack of that thread                     |
| `CONFIG_LD2410_ASYNC_THREAD_PRIORITY` | 7    | Priority of that thread                  |
| `CONFIG_LD2410_DT_SETTINGS_AT_BOOT` | y with settings in the devicetree | Apply them after start-up; selects `CONFIG_LD2410_ASYNC` |
| `CONFIG_LD2410_DT_SETTINGS_DELAY_MS` | 1000  | Delay before they are applied, and before another attempt |
| `CONFIG_LD2410_TRIGGER_NONE` / `_GLOBAL_THREAD` / `_OWN_THREAD` | none | Where the handler of `sensor_trigger_set()` runs |
| `CONFIG_LD2410_TRIGGER_THREAD_STACK_SIZE` | 1024 | Stack of the trigger thread         |
| `CONFIG_LD2410_TRIGGER_THREAD_PRIORITY` | 10 | Priority of the trigger thread           |
| `CONFIG_LD2410_REPORT_TIMEOUT_MS`  | 2000    | Age after which a report is stale        |
| `CONFIG_LD2410_THREAD_STACK_SIZE`  | 1024    | RX thread stack                          |
| `CONFIG_LD2410_THREAD_PRIORITY`    | 5       | RX thread priority                       |
| `CONFIG_LD2410_INIT_PRIORITY`      | 90      | Driver initialization priority           |
| `CONFIG_LD2410_LOG_LEVEL_*`        | INF     | Log level                                |

### How long a command takes

A command blocks the calling thread until the complete ACK has arrived. The
thread sleeps meanwhile: the command is sent from the UART interrupt and the
ACK is received by the driver's thread. Time from the end of the command to
the complete ACK, measured on the test hardware over 60 sessions of twelve
commands at each rate:

| Sensor rate | Typical (ms) | Longest (ms) |
|-------------|--------------|--------------|
| 9600        | 18 to 45     | 52           |
| 19200       | 10 to 24     | 33           |
| 38400       | 7 to 14      | 29           |
| 57600       | 5 to 13      | 28           |
| 115200      | 4 to 11      | 24           |
| 230400      | 4 to 10      | 27           |
| 256000      | 3 to 10      | 26           |
| 460800      | 3 to 12      | 26           |

The longest answer is always "read parameters", 38 bytes. The default
`CONFIG_LD2410_CMD_TIMEOUT_MS` of 200 ms is nearly four times the longest
time measured. "Factory reset" and the Bluetooth password commands were not
measured. A sensor that does not answer costs
`(CONFIG_LD2410_CMD_RETRIES + 1) * CONFIG_LD2410_CMD_TIMEOUT_MS`, 0.6 s by
default, plus the time the command takes on the line.

A thread that must not wait can hand the whole sequence to the driver with
`ld2410_configure_async()` (needs `CONFIG_LD2410_ASYNC=y`):

```c
static void done(const struct device *dev, int result, void *user_data)
{
	/* runs on the driver's work queue thread */
}

ld2410_configure_async(sensor, setup, NULL, done, NULL); /* returns at once */
```

## API reference

The full documentation is in [include/ld2410/ld2410.h](include/ld2410/ld2410.h).

### Reports

| Function                        | Description                                  |
|---------------------------------|----------------------------------------------|
| `sensor_sample_fetch()` / `sensor_channel_get()` | Zephyr sensor API           |
| `ld2410_register_callback()`    | Callback for every report                    |
| `ld2410_get_latest_frame()`     | Copy of the most recent report               |
| `ld2410_out_pin_read()`         | State of the OUT pin (needs `out-gpios`)     |
| `ld2410_out_pin_set_interrupt()`| GPIO callback on both edges of the OUT pin   |
| `sensor_trigger_set()`          | `SENSOR_TRIG_NEAR_FAR` on both edges of the OUT pin |
| `sensor_attr_set()` / `sensor_attr_get()` | Settings, see "Settings as attributes" |
| `ld2410_apply_dt_settings()`    | Write the devicetree settings that differ    |

### Configuration commands

All of these must run in configuration mode: between
`ld2410_config_enable()` and `ld2410_config_end()`, or inside
`ld2410_configure()`. The sensor sends no reports while in configuration
mode. The thread that enabled it owns the sensor until it ends the session.

| Function                              | Cmd    | Description                              |
|---------------------------------------|--------|------------------------------------------|
| `ld2410_config_enable()`              | 0x00FF | Enter configuration mode                 |
| `ld2410_config_end()`                 | 0x00FE | Leave configuration mode                 |
| `ld2410_configure()`                  | -      | Enable, run a function, end              |
| `ld2410_configure_async()`            | -      | The same on the driver's work queue, result in a callback |
| `ld2410_set_max_gate_and_duration()`  | 0x0060 | Max detection gates, unoccupied delay    |
| `ld2410_read_config()`                | 0x0061 | Read gates, sensitivities, delay         |
| `ld2410_engineering_mode_enable()`    | 0x0062 | Per-gate energy in reports               |
| `ld2410_engineering_mode_disable()`   | 0x0063 | Back to basic reports                    |
| `ld2410_set_gate_sensitivity()`       | 0x0064 | Sensitivity of one gate or all           |
| `ld2410_read_firmware_version()`      | 0x00A0 | Firmware version                         |
| `ld2410_set_baud_rate()`              | 0x00A1 | Sensor baud rate (after restart)         |
| `ld2410_factory_reset()`              | 0x00A2 | Factory defaults (after restart)         |
| `ld2410_restart()`                    | 0x00A3 | Restart; also ends the session           |
| `ld2410_bluetooth_set()`              | 0x00A4 | Bluetooth on/off (B/C)                   |
| `ld2410_get_mac_address()`            | 0x00A5 | Bluetooth MAC address (B/C)              |
| `ld2410_bluetooth_authenticate()`     | 0x00A8 | Bluetooth authentication (B/C)           |
| `ld2410_bluetooth_set_password()`     | 0x00A9 | Bluetooth password (B/C)                 |
| `ld2410_set_distance_resolution()`    | 0x00AA | 0.75 m or 0.20 m per gate (B/C)          |
| `ld2410_get_distance_resolution()`    | 0x00AB | Current resolution (B/C)                 |
| `ld2410_set_aux_control()`            | 0x00AD | OUT polarity, light-sense gating (B/C)   |
| `ld2410_get_aux_control()`            | 0x00AE | Current auxiliary control (B/C)          |

### Host side and helpers

| Function                        | Description                                  |
|---------------------------------|----------------------------------------------|
| `ld2410_set_host_baud_rate()`   | Change the rate of the host UART             |
| `ld2410_baud_rate_to_bps()`     | Baud selection to bits per second            |
| `ld2410_gate_to_cm()`           | Gate index to distance                       |
| `ld2410_target_state_str()`     | Target state as text                         |

## Repository layout

```
├── zephyr/module.yml            module definition
├── drivers/sensor/ld2410/       driver, protocol layer, Kconfig
├── include/ld2410/ld2410.h      public API
├── dts/bindings/                devicetree binding, vendor prefix
├── samples/                     basic, sensor_api, diagnostics
└── tests/                       protocol (unit), driver (emulated UART)
```

## Running the tests

From the west workspace root:

```bash
west twister -T modules/lib/ld2410/tests -p native_sim/native/64
```

Add `--extra-args ZEPHYR_EXTRA_MODULES=/path/to/ld2410-zephyr` when the
module is not part of the workspace manifest.

## Protocol references

- HLK-LD2410 Serial Communication Protocol V1.02
- HLK-LD2410B Serial Communication Protocol V1.06
- 24GHz mmWave Sensor for XIAO User Manual V1.00

## License

Apache-2.0. See [LICENSE](LICENSE).
