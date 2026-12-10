# Changelog

## Unreleased

Tested on Zephyr 4.4.2 with a Seeed XIAO nRF52840 and the Seeed 24GHz mmWave
for XIAO board (LD2410B, firmware V2.44.25070917).

### Added

- Sensor attributes: `sensor_attr_set()` and `sensor_attr_get()` with the
  `LD2410_ATTR_*` attributes for the maximum gates, the unoccupied
  duration, the sensitivity of each gate, the distance resolution and
  engineering mode. A write changes one value and keeps the others.
- Sensor trigger: `sensor_trigger_set()` with `SENSOR_TRIG_NEAR_FAR` calls a
  handler in thread context on both edges of the OUT pin
  (`CONFIG_LD2410_TRIGGER_GLOBAL_THREAD` or `CONFIG_LD2410_TRIGGER_OWN_THREAD`).
- Settings in the devicetree (`max-moving-gate`, `max-static-gate`,
  `no-one-duration`, `moving-sensitivity`, `static-sensitivity`,
  `distance-resolution-cm`, `engineering-mode`). The driver applies them
  after start-up without blocking it and writes only what differs from the
  sensor (`CONFIG_LD2410_DT_SETTINGS_AT_BOOT`, `ld2410_apply_dt_settings()`).
- `ld2410_configure_async()` (`CONFIG_LD2410_ASYNC`): runs a configuration
  sequence on a work queue of the driver and reports the result through a
  callback, for callers that must not block.
- `CONFIG_LD2410_END_REPORT_WAIT_MS`, `CONFIG_LD2410_RESTART_WAIT_MS` and
  `CONFIG_LD2410_RESTART_RX_BYTES` replace constants in the driver.

### Changed

- Commands are sent from the UART interrupt instead of `uart_poll_out()`;
  the calling thread sleeps while the command goes out.
- The ACK timeout starts when the command has been sent, so it no longer
  includes the time the command takes on the line.
- `CONFIG_LD2410_CMD_TIMEOUT_MS` defaults to 200 ms instead of 300 ms. The
  longest answer measured, at eight baud rates, took 52 ms.
- `ld2410_config_end()` and `ld2410_restart()` wait for a signal from the
  RX thread instead of polling every 10 ms.

### Fixed

- **Unclean end of configuration mode.** At 9600 baud the sensor sometimes
  leaves configuration mode without a usable ACK: no ACK at all, or the last
  ACK byte merged with the first byte of the next report (`0x01 | 0xF4`).
  About 1 % of sessions failed with `-ETIMEDOUT` or `-EIO`. The parser now
  accepts the merged byte, and `ld2410_config_end()` treats a report received
  while it waits as the end of the session.
  Checked at all eight sensor baud rates: 300 sessions each, none failed.
- **Restart at low baud rates.** The sensor restarts while it still sends the
  ACK to "restart"; at 9600 baud the ACK was cut short in up to half of the
  restarts and `ld2410_restart()` returned `-ETIMEDOUT`, also right after
  `ld2410_set_baud_rate()`. Inside a configuration session a sensor that
  sends again on its own now counts as a successful restart.
- **Lost ACKs.** The sensor cuts a report frame short when it has an ACK to
  send. The parser dropped the ACK together with the broken report, so about
  one command in five timed out and the sensor could be left in configuration
  mode. The parser now rescans the bytes of a broken frame.
- Commands the sensor does not answer are sent again
  (`CONFIG_LD2410_CMD_RETRIES`), and an ACK that belongs to another command
  is skipped instead of being taken as the answer.
- Only `ld2410_config_enable()` took the command lock. Every command is now
  serialised, a second `ld2410_config_enable()` from the same thread returns
  `-EALREADY` instead of blocking forever, and `ld2410_config_end()` from a
  thread that does not own the session returns `-EPERM`.
- `ld2410_restart()` ends the configuration session, so
  `ld2410_configure()` no longer finishes with a false timeout.
- XIAO BLE overlay: the OUT pin was given as P0.26, which is the red LED.
  D10 is P1.15.
- The driver no longer builds when there is no `hilink,ld2410` node
  (`depends on DT_HAS_HILINK_LD2410_ENABLED`) and selects what it needs.
- Build warning about the unknown vendor prefix `hilink`.
- Bytes dropped on RX buffer overflow are now logged.

### Changed (breaking)

- `struct ld2410_firmware_version` is now `type`, `major`, `minor` (one byte
  each) and `build`. Firmware V2.44.25070917 used to come out as major 580.
- `<ld2410/ld2410_protocol.h>` is no longer a public header.
- Gate and sensitivity arguments out of range return `-EINVAL`.
- Default `CONFIG_LD2410_CMD_TIMEOUT_MS` is 300 ms per attempt (was 1000 ms).
- The module targets Zephyr 4.x (`DEVICE_API`); `west.yml` pins v4.4.2.

### Added

- Zephyr sensor API: `sensor_sample_fetch()` / `sensor_channel_get()` with
  `SENSOR_CHAN_PROX`, `SENSOR_CHAN_DISTANCE` and driver channels.
  `sensor_channel_get()` returns `-ENODATA` before the first successful fetch.
- `samples/sensor_api` ends one empty configuration session at start-up, so a
  sensor left in configuration mode sends reports again.
- Measured: an nRF52840 at 250000 baud works with a sensor at its factory
  256000 (see README).
- `ld2410_get_latest_frame()`, `ld2410_set_host_baud_rate()`,
  `ld2410_baud_rate_to_bps()`.
- Samples `sensor_api` and `diagnostics`; `sample.yaml` for twister.
- `tests/driver`: the driver against a fake sensor on an emulated UART.
