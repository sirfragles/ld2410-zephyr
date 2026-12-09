# diagnostics sample source

## Overview

Application code of the `diagnostics` sample: a hardware check for an LD2410
sensor. Each cycle finds the baud rate the sensor uses, runs every read
command, writes the settings back unchanged, checks engineering mode, and
runs a stress loop of 50 configuration sessions while reports are streaming.
`main` sleeps 5 s after each cycle and starts the next, so the log can be
captured at any time. The directory holds one
file, `main.c`, and exports no symbols other than the Zephyr entry point.

## Interface

- `int main(void)` [main.c:main] - application entry point. Returns 0 after
  printing `LD2410 device not ready` if the device is `NULL` or not ready;
  otherwise registers `on_data`, waits 2 s and calls `run_cycle` forever.
- Console output format (the sample's only output, via `printk`). Every
  line format the sample emits is listed here; detail lines start with two
  spaces:
  - `LD2410 device not ready` when the device is `NULL` or not ready
    [main.c:main].
  - `PASS  <name> (ret=<n>)` or `FAIL  <name> (ret=<n>)` per check
    [main.c:check]. The check names and the meaning of `<n>` are listed under
    Invariants.
  - An empty line, then `===== LD2410 diagnostics, cycle <n> =====` at the
    start of a cycle [main.c:run_cycle].
  - Baud search [main.c:find_baud]: the first try at the current rate prints
    a line only when the sensor answers; each rate of the table then prints
    one line:
    `baud <rate>: sensor answers`,
    `baud <rate>: not supported by this UART (<ret>)`,
    `baud <rate>: no answer`.
  - `RESULT cycle <n>: no communication. Check power (5 V), TX/RX wiring and
    that the module is an LD2410/B/C.` when no baud rate works
    [main.c:run_cycle].
  - Baud change [main.c:change_sensor_baud]:
    `CONFIG_DIAG_SET_SENSOR_BAUD=<rate> is not a rate the sensor has`, and
    `The sensor now uses <rate> baud: set current-speed = <<rate>> in the
    devicetree` when the host UART was switched, or `The sensor now uses
    <rate> baud, which this UART cannot do: the next cycle searches for the
    closest rate that works` when it was not.
  - Report dump, printed three times per cycle [main.c:print_latest]:
    `  no recent report`, or
    `  [<state>] moving <n> cm (E<n>), stationary <n> cm (E<n>), detection
    <n> cm`; when the report is an engineering frame also
    `  light <n>, OUT <n>, moving energy per gate: <9 values>` and
    `  stationary energy per gate: <9 values>`.
  - Detail lines after the checks they belong to [main.c:run_cycle]:
    - `  presence <n>, distance <m>.<cc> m, OUT pin <n>`;
    - `  firmware V<major>.<minor>.<build> (type 0x<type>)`, in hex;
    - `  max gate: moving <n>, stationary <n>; unoccupied after <n> s`, then
      `  moving sens: <9 values>` and `  stationary sens: <9 values>`;
    - `  MAC <xx>:<xx>:<xx>:<xx>:<xx>:<xx>`;
    - `  0.20 m per gate` or `  0.75 m per gate`;
    - `  light mode <n>, threshold <n>, OUT polarity <n>`;
    - `  stress iteration <i> failed: <ret>` for each failed stress session;
    - `  50 sessions took <ms> ms`.
  - `RESULT cycle <n>: <p> passed, <f> failed` at the end of a cycle
    [main.c:run_cycle].
  - The detail lines are printed whether or not the check before them
    passed. All structures they print are zero-initialised, so a failed
    call shows zeros [main.c:run_cycle].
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
- `change_sensor_baud(current)` is called once per cycle, after the baud
  search succeeded, with the rate found [main.c:run_cycle]. Its steps, in
  order [main.c:change_sensor_baud]:
  - It returns at once, printing nothing, when `CONFIG_DIAG_SET_SENSOR_BAUD`
    is 0 or equal to `current`.
  - It looks for the selection from `LD2410_BAUD_9600` to
    `LD2410_BAUD_460800` whose `ld2410_baud_rate_to_bps` value equals the
    target. When there is none it prints the `is not a rate the sensor has`
    line and returns; no check is counted.
  - Check `set sensor baud rate and restart`:
    `ld2410_configure(sensor, change_baud_fn, &sel)` returns 0.
    `change_baud_fn` calls `ld2410_set_baud_rate` and, if that returned 0,
    `ld2410_restart` [main.c:change_baud_fn].
  - When that check failed the function returns here. The host UART is not
    switched, `host_baud` is unchanged, and the `The sensor now uses ...`
    line is not printed.
  - Check `switch host UART`: `ld2410_set_host_baud_rate(sensor, target)`
    returns 0. `host_baud` is set to the target only then. The function does
    not return when this check fails.
  - Check `reports at the new baud rate`: at least one report arrives in
    3000 ms; `<n>` is the number of reports.
  - It prints one `The sensor now uses <rate> baud ...` line after every
    successful first check: the `set current-speed` form when `host_baud`
    equals the target, otherwise the `which this UART cannot do` form.
- Checks of a cycle, in the order they run, with what each expects. `<n>` in
  the PASS / FAIL line is the return value of the call unless stated
  [main.c:run_cycle]:
  1. `sensor answers on UART`: `find_baud` returned a rate; `<n>` is
     always 0. When it fails the cycle ends after the `no communication`
     line.
  2. The checks of `change_sensor_baud`, when the baud change runs (see
     above).
  3. `reports received (about 10 per second)`: at least 10 reports of either
     type in 2000 ms; `<n>` is the count.
  4. `sensor API: sample_fetch`: `sensor_sample_fetch` returns 0.
  5. `sensor API: channel_get`: `sensor_channel_get` returns 0 for
     `SENSOR_CHAN_PROX` and then for `SENSOR_CHAN_DISTANCE`; the second call
     is skipped when the first failed.
  6. `config_enable`: `ld2410_config_enable` returns 0.
  7. `second config_enable is refused`: a second `ld2410_config_enable` in
     the open session returns `-EALREADY`.
  8. `read_firmware_version`: `ld2410_read_firmware_version` returns 0.
  9. `read_config`: `ld2410_read_config` returns 0.
  10. `get_mac_address`: `ld2410_get_mac_address` returns 0.
  11. `get_distance_resolution`: `ld2410_get_distance_resolution` returns 0.
  12. `get_aux_control`: `ld2410_get_aux_control` returns 0.
  13. `set_max_gate_and_duration (same values)`:
      `ld2410_set_max_gate_and_duration` with the values just read returns 0.
  14. `set_gate_sensitivity (same values)`: `ld2410_set_gate_sensitivity`
      for gate 2 with the values just read returns 0.
  15. `set_aux_control (same values)`: `ld2410_set_aux_control` with the
      values just read returns 0.
  16. `out-of-range gate is refused`:
      `ld2410_set_max_gate_and_duration(sensor, 9, 9, 5)` returns `-EINVAL`.
  17. `engineering_mode_enable`: `ld2410_engineering_mode_enable` returns 0.
  18. `config_end`: `ld2410_config_end` returns 0.
  19. `config_end without a session is refused`: a second
      `ld2410_config_end` returns `-EPERM`.
  20. `engineering reports received`: in 2000 ms at least 10 engineering
      frames and no basic frame; `<n>` is the engineering count.
  21. `engineering_mode_disable`: `ld2410_configure(sensor, eng_off_fn,
      NULL)` returns 0; `eng_off_fn` calls
      `ld2410_engineering_mode_disable` [main.c:eng_off_fn].
  22. `basic reports again`: in 2000 ms at least 10 basic frames and no
      engineering frame; `<n>` is the basic count.
  23. `ld2410_configure wrapper`: `ld2410_configure(sensor, read_fw_fn,
      &ver)` returns 0 and fills a zeroed `ver` with a non-zero `build`
      [main.c:read_fw_fn].
  24. `50 config sessions while reports are streaming`: none of the 50
      stress sessions failed; `<n>` is the number of failed sessions. A
      session fails when `ld2410_config_enable`, `ld2410_read_config` or
      `ld2410_config_end` returns non-zero, or when the parameters differ
      from the first read of the cycle (`memcmp`; counted as `-EBADMSG`).
  25. `reports resume after the sessions`: at least 10 basic frames in
      2000 ms; `<n>` is the count.
- Checks 13 and 14 run only when both maximum gates read from the sensor are
  at least 2 [main.c:run_cycle].
- After each stress session the loop sleeps `i % 5 * 37` ms, with `i` the
  session index 0 to 49: 0, 37, 74, 111 and 148 ms in turn, to let reports
  through between the sessions [main.c:run_cycle].
- After check 1 passed, `run_cycle` has no early exit: a failed check does
  not skip the steps after it. Checks 6 to 18 run in one open-coded session
  (`ld2410_config_enable` ... `ld2410_config_end`); check 19 calls
  `ld2410_config_end` again after that session ended. `ld2410_config_end` is
  called whatever the checks before it returned, and the calls after a
  failed `ld2410_config_enable` rely on the driver's error returns
  [main.c:run_cycle].

## Side Effects

- Changes the host UART baud rate at run time while searching for the sensor
  [main.c:find_baud]; this needs `CONFIG_UART_USE_RUNTIME_CONFIGURE=y`
  (`../prj.conf`).
- With `CONFIG_DIAG_SET_SENSOR_BAUD` set to a rate the sensor has and does
  not already use: sends the set-baud-rate command and restarts the sensor
  [main.c:change_baud_fn]; when both succeeded, switches the host UART to
  match [main.c:change_sensor_baud]. The setting is stored in the sensor
  [../Kconfig:DIAG_SET_SENSOR_BAUD].
- Writes to the sensor's stored settings every cycle, with the values just
  read: maximum gates and unoccupied duration, gate 2 sensitivity, and
  auxiliary (light/OUT) control [main.c:run_cycle]. The stored values do not
  change, but the write commands are sent.
- Turns engineering mode on and off again every cycle [main.c:run_cycle].
- Opens 53 configuration sessions in a cycle that passes check 1 with a
  reporting sensor and no baud change: one open-coded session, two through
  `ld2410_configure` (`eng_off_fn`, `read_fw_fn`) and 50 in the stress loop
  [main.c:run_cycle]. The baud change adds one
  [main.c:change_sensor_baud]. Each `sensor_alive` call that sees no report
  in 1200 ms tries one more and ends it at once if it opened
  [main.c:sensor_alive]. The sensor sends no reports while a session is open
  [../../../include/ld2410/ld2410.h:ld2410_config_enable].
- Registers a data callback on the sensor device [main.c:main].
- Reads the sensor's OUT GPIO through `ld2410_out_pin_read`
  [main.c:run_cycle].
- Console output through `printk`.

## Verification

- Run: `west build -b xiao_ble modules/lib/ld2410/samples/diagnostics` (from
  the west workspace root). This path holds only when another manifest
  imports the module at `modules/lib/ld2410`; in a workspace created from
  this repository's own `west.yml` the module is at `ld2410/`, so the path is
  `ld2410/samples/diagnostics` [../../../west.yml:self]. The sample is
  build-only in twister [../sample.yaml:build_only]; the PASS / FAIL lines it
  prints need a board with a sensor attached.
