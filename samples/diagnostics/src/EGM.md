# diagnostics sample source

## Overview

Application code of the `diagnostics` sample: a hardware check for an LD2410
sensor. Each cycle finds the baud rate the sensor uses, runs every read
command, writes the settings back unchanged, checks engineering mode, and
runs 50 configuration sessions while reports are streaming. The cycle repeats
every 5 s, so the log can be captured at any time. The directory holds one
file, `main.c`, and exports no symbols other than the Zephyr entry point.

## Interface

- `int main(void)` [main.c:main] - application entry point. Returns 0 after
  printing `LD2410 device not ready` if the device is `NULL` or not ready;
  otherwise registers `on_data`, waits 2 s and calls `run_cycle` forever.
- Console output format (the sample's only output, via `printk`):
  - `PASS  <name> (ret=<n>)` or `FAIL  <name> (ret=<n>)` per check
    [main.c:check].
  - `===== LD2410 diagnostics, cycle <n> =====` at the start of a cycle and
    `RESULT cycle <n>: <p> passed, <f> failed` at the end
    [main.c:run_cycle].
  - `RESULT cycle <n>: no communication. ...` when no baud rate works
    [main.c:run_cycle].
- Kconfig input: `CONFIG_DIAG_SET_SENSOR_BAUD` [../Kconfig, used in
  main.c:change_sensor_baud].
- File-local (static) functions: `on_data`, `check`, `count_frames`,
  `print_latest`, `sensor_alive`, `find_baud`, `change_baud_fn`,
  `change_sensor_baud`, `read_fw_fn`, `eng_off_fn`, `run_cycle` [main.c].
- Driver API consumed [main.c]: `ld2410_register_callback`,
  `ld2410_get_latest_frame`, `ld2410_target_state_str`,
  `ld2410_config_enable`, `ld2410_config_end`, `ld2410_configure`,
  `ld2410_set_host_baud_rate`, `ld2410_set_baud_rate`,
  `ld2410_baud_rate_to_bps`, `ld2410_restart`,
  `ld2410_read_firmware_version`, `ld2410_read_config`,
  `ld2410_get_mac_address`, `ld2410_get_distance_resolution`,
  `ld2410_get_aux_control`, `ld2410_set_aux_control`,
  `ld2410_set_max_gate_and_duration`, `ld2410_set_gate_sensitivity`,
  `ld2410_engineering_mode_enable`, `ld2410_engineering_mode_disable`,
  `ld2410_out_pin_read`; and the Zephyr sensor API `sensor_sample_fetch`,
  `sensor_channel_get` with `SENSOR_CHAN_PROX` and `SENSOR_CHAN_DISTANCE`.
  The contract for the `ld2410_*` calls is the public header
  `include/ld2410/ld2410.h` at the repository root.

## Invariants

- `on_data` runs in the driver's context and only increments one of two
  atomic counters, chosen by `frame->type == LD2410_DATA_ENGINEERING`
  [main.c:on_data]. `count_frames` resets both counters, sleeps, then reads
  them [main.c:count_frames].
- `pass` and `fail` are plain `int`s changed only from the main thread and
  reset at the start of each cycle [main.c:check, main.c:run_cycle].
- `host_baud` starts at the `current-speed` property of the sensor's parent
  UART node and is updated only after `ld2410_set_host_baud_rate` succeeds
  [main.c:host_baud, main.c:find_baud, main.c:change_sensor_baud].
- `find_baud` tries the current rate first, then 256000, 250000, 115200,
  57600, 38400, 19200, 9600, 230400, 460800 in that order; rates the host
  UART refuses are skipped [main.c:find_baud].
- `sensor_alive` counts the sensor as present if any report arrives within
  1200 ms, or else if `ld2410_config_enable` succeeds (the sensor may have
  been left in configuration mode) [main.c:sensor_alive].
- A cycle stops after the first check when no baud rate works
  [main.c:run_cycle].
- The baud change runs only when `CONFIG_DIAG_SET_SENSOR_BAUD` is non-zero,
  differs from the rate found, and matches one of `LD2410_BAUD_9600` to
  `LD2410_BAUD_460800` [main.c:change_sensor_baud].
- Driver behaviour the checks expect [main.c:run_cycle]:
  - a second `ld2410_config_enable` in an open session returns `-EALREADY`;
  - `ld2410_config_end` without a session returns `-EPERM`;
  - `ld2410_set_max_gate_and_duration(sensor, 9, 9, 5)` returns `-EINVAL`;
  - at least 10 reports arrive in 2 s; only engineering frames arrive after
    `ld2410_engineering_mode_enable`, and only basic frames after
    `ld2410_engineering_mode_disable`;
  - `ld2410_read_config` returns byte-identical parameters in each of the 50
    stress sessions (`memcmp` against the first read; a difference is counted
    as `-EBADMSG`).
- The write-back of gate limits and gate 2 sensitivity runs only when both
  maximum gates read from the sensor are at least 2 [main.c:run_cycle].
- The open-coded session in `run_cycle` (`ld2410_config_enable` ...
  `ld2410_config_end`) is not closed on a failed check; later calls rely on
  the driver's error returns.

## Side Effects

- Changes the host UART baud rate at run time while searching for the sensor
  [main.c:find_baud]; this needs `CONFIG_UART_USE_RUNTIME_CONFIGURE=y`
  (`../prj.conf`).
- With `CONFIG_DIAG_SET_SENSOR_BAUD` set: writes a new baud rate to the
  sensor's stored settings, restarts the sensor, and switches the host UART
  to match [main.c:change_sensor_baud, main.c:change_baud_fn]. The setting
  stays in the sensor after the sample stops.
- Writes to the sensor's stored settings every cycle, with the values just
  read: maximum gates and unoccupied duration, gate 2 sensitivity, and
  auxiliary (light/OUT) control [main.c:run_cycle]. The stored values do not
  change, but the write commands are sent.
- Turns engineering mode on and off again every cycle [main.c:run_cycle].
- Opens 50 configuration sessions per cycle; the sensor sends no reports
  while a session is open [main.c:run_cycle].
- Registers a data callback on the sensor device [main.c:main].
- Reads the sensor's OUT GPIO through `ld2410_out_pin_read`
  [main.c:run_cycle].
- Console output through `printk`.

## Verification

- Run: `west build -b xiao_ble modules/lib/ld2410/samples/diagnostics` (from
  the west workspace root). The sample is build-only in twister; the PASS /
  FAIL lines it prints need a board with a sensor attached.
