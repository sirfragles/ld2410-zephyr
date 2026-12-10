# sensor_api sample source

## Overview

Application code of the `sensor_api` sample. It reads the LD2410 through the
generic Zephyr sensor API only (`sensor_sample_fetch` and
`sensor_channel_get`) and prints one line per second. The directory holds one
file, `main.c`, and exports no symbols other than the Zephyr entry point.

## Interface

- `int main(void)` [main.c:main] - application entry point. Gets the device
  with `DEVICE_DT_GET_ANY(hilink_ld2410)`, returns 0 after printing
  `LD2410 sensor not ready` if the device is `NULL` or not ready, otherwise
  never returns.
- Sensor channels read [main.c:main]: `SENSOR_CHAN_PROX`,
  `SENSOR_CHAN_DISTANCE`, and the driver-specific `LD2410_CHAN_TARGET_STATE`
  and `LD2410_CHAN_STATIC_ENERGY`, each cast to `enum sensor_channel`.
- Attribute read once at start [main.c:main]: `LD2410_ATTR_NO_ONE_DURATION`
  through `sensor_attr_get` on `SENSOR_CHAN_ALL`; printed on success.
- Trigger [main.c:main], [main.c:on_presence]: `sensor_trigger_set` with
  `SENSOR_TRIG_NEAR_FAR` on `SENSOR_CHAN_PROX`. The handler prints the state
  of the OUT pin read with `ld2410_out_pin_read`. A failure (`-ENOTSUP`
  without `out-gpios`) is printed and the sample goes on. `prj.conf` sets
  `CONFIG_LD2410_TRIGGER_GLOBAL_THREAD=y`.
- Driver API consumed [main.c:main]: `ld2410_target_state_str` and the two
  `LD2410_CHAN_*` channel identifiers. The contract for these is the public
  header `include/ld2410/ld2410.h` at the repository root.

## Invariants

- `sensor_sample_fetch` is called once per loop pass, after a 1 s sleep. On a
  non-zero return the pass prints `No report from the sensor (<ret>)` and
  reads no channels [main.c:main].
- The return values of the four `sensor_channel_get` calls are not checked
  [main.c:main]. In the driver, `sensor_channel_get` returns `-ENODATA` and
  leaves the output untouched until one `sensor_sample_fetch` has succeeded
  [../../../drivers/sensor/ld2410/ld2410.c:ld2410_channel_get]. The sample
  reaches the four calls only in a pass whose `sensor_sample_fetch` returned
  0 (a failed fetch ends the pass with `continue`), so they read the report
  of that fetch [main.c:main]. Code that moves the calls before the first
  successful fetch would print uninitialised `struct sensor_value` variables.
- The output line prints the distance with `%.2f`, so the build needs
  `CONFIG_CBPRINTF_FP_SUPPORT=y` (`../prj.conf`).
- At start-up, after a 1 s sleep, `main` opens and ends one empty
  configuration session (`ld2410_config_enable`, `ld2410_config_end`) so that
  a sensor left in configuration mode sends reports again; an error is
  printed and the loop still runs. No callback is registered [main.c:main].

## Side Effects

- Console output through `printk`, one line per second [main.c:main].
- Two commands to the sensor at start-up (enter and leave configuration
  mode) [main.c:main]. No writes to its stored settings or to any GPIO.

## Verification

- Run: `west build -b xiao_ble modules/lib/ld2410/samples/sensor_api` (from
  the west workspace root). This path holds only when another manifest imports
  the module at `modules/lib/ld2410`; in a workspace created from this
  repository's own `west.yml` the module is at `ld2410/`, so the path is
  `ld2410/samples/sensor_api` [../../../west.yml:self]. The sample is
  build-only in twister; there are no runtime tests
  [../sample.yaml:build_only].
