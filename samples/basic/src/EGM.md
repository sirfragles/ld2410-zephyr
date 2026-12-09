# basic sample source

## Overview

Application code of the `basic` sample. It reads the sensor's firmware version
and stored settings once inside a configuration session, then prints one
presence report per second using the driver's native API
(`<ld2410/ld2410.h>`). The directory holds one file, `main.c`, and exports no
symbols other than the Zephyr entry point.

## Interface

- `int main(void)` [main.c:main] - application entry point. Gets the device
  with `DEVICE_DT_GET_ANY(hilink_ld2410)`, returns 0 after logging an error if
  the device is `NULL` or not ready, otherwise never returns.
- File-local (static, not linkable from other files):
  - `on_radar_data(const struct ld2410_frame *frame, void *user_data)`
    [main.c:on_radar_data] - data callback registered with
    `ld2410_register_callback`.
  - `read_sensor_info(const struct device *dev, void *user_data)`
    [main.c:read_sensor_info] - configuration-session function passed to
    `ld2410_configure`.
- Driver API consumed [main.c]: `ld2410_configure`,
  `ld2410_read_firmware_version`, `ld2410_read_config`,
  `ld2410_register_callback`, `ld2410_target_state_str`,
  `ld2410_out_pin_read`. The contract for these is the public header
  `include/ld2410/ld2410.h` at the repository root.

## Invariants

- `on_radar_data` runs on the driver's RX thread, about ten times per second.
  It only copies the frame into the static `report` while holding the
  spinlock `report_lock`, then gives `report_sem` [main.c:on_radar_data]. It
  sends no commands and does not log. The public header asks for a short
  callback that sends no commands to the sensor
  [include/ld2410/ld2410.h:ld2410_register_callback].
- `report_sem` is a binary semaphore (initial count 0, limit 1), so several
  callbacks between two reads of `main` collapse into one wake-up
  [main.c:report_sem].
- `report` is written by the RX thread and read by `main`, both while
  holding the spinlock `report_lock` [main.c:report_lock]. `main` copies
  `report.target` into a local `struct ld2410_target_data` under the lock and
  prints from that copy, so the distance, energy and state fields of a
  printed line come from one frame [main.c:main]. Nothing is logged while the
  lock is held.
- `read_sensor_info` runs inside configuration mode and returns the first
  non-zero driver error, which ends the session with that error
  [main.c:read_sensor_info].
- `main` sleeps 1 s before the first command because the sensor needs time
  after power-on [main.c:main].
- A failed `ld2410_configure` is logged and does not stop the sample; the
  callback is registered and the report loop still runs [main.c:main].
- `main` waits at most 2 s for a report, logs a warning on timeout, and sleeps
  1 s after each printed line [main.c:main].

## Side Effects

- UART traffic to the sensor: one configuration session at start-up that
  sends the read-firmware-version and read-parameters commands
  [main.c:read_sensor_info]. Nothing is written to the sensor's stored
  settings.
- Registers a data callback on the sensor device [main.c:main].
- Reads the sensor's OUT GPIO once per printed line through
  `ld2410_out_pin_read` [main.c:main].
- Log output through the Zephyr logging subsystem, module `app`, level INF
  [main.c:LOG_MODULE_REGISTER].

## Verification

- Run: `west build -b xiao_ble modules/lib/ld2410/samples/basic` (from the
  west workspace root). This path holds only when another manifest imports the
  module at `modules/lib/ld2410`; in a workspace created from this
  repository's own `west.yml` the module is at `ld2410/`, so the path is
  `ld2410/samples/basic` [../../../west.yml:self]. The sample is build-only in
  twister; there are no runtime tests [../sample.yaml:build_only].
