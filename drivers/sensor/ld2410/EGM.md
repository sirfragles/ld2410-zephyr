# LD2410 Sensor Driver

## Overview

Zephyr driver for the HiLink LD2410 / LD2410B / LD2410C 24 GHz mmWave presence
sensor (devicetree compatible `hilink,ld2410`, a child node of a UART). The
directory holds two translation units built into one Zephyr library
(`CMakeLists.txt:zephyr_library_sources`):

- `ld2410.c` - device instance, UART ISR, RX thread, command/ACK exchange,
  configuration session, OUT pin access, and the Zephyr sensor API. It
  implements the public API declared in `<ld2410/ld2410.h>`
  (contract: [../../../include/ld2410/EGM.md](../../../include/ld2410/EGM.md)).
- `ld2410_protocol.c` / `ld2410_protocol.h` - driver-private wire protocol:
  command frame builder, byte-wise frame parser, ACK and report decoders. It has
  no device or kernel-object state. `tests/protocol` tests it directly;
  `tests/driver` tests `ld2410.c` through the public API on an emulated UART.

Data path: UART RX interrupt -> ring buffer -> RX thread -> parser -> either
the ACK message queue (consumed by the thread that sent a command) or the
latest-report slot plus the user callback.

The directory is added to the build by the module root `CMakeLists.txt` only
when `CONFIG_LD2410` is set, and its `Kconfig` is `rsource`d from the module
root `Kconfig`.

## Interface

### Public API implemented in `ld2410.c` (declared in `include/ld2410/ld2410.h`)

Reports and callback:

- `[ld2410.c:ld2410_register_callback]` - store `cb` / `user_data`; always
  returns 0. Passing `NULL` clears the callback.
- `[ld2410.c:ld2410_get_latest_frame]` - copy the newest report. `-EINVAL` on
  `NULL` frame, `-ENODATA` when no report exists or it is older than
  `CONFIG_LD2410_REPORT_TIMEOUT_MS`.

Configuration session:

- `[ld2410.c:ld2410_config_enable]` - send `LD2410_CMD_ENABLE_CONFIG` and keep
  the device mutex locked for the calling thread. `-EALREADY` if the caller
  already owns the session. The command value is the word `0x0001`. If the
  command fails, the mutex is released and the error is returned.
- `[ld2410.c:ld2410_config_end]` - send `LD2410_CMD_END_CONFIG` (no value) and
  release the mutex. `-EPERM` if the caller does not own the session; nothing
  is sent in that case. While it waits, `end_pending` is set and the RX thread
  puts a success ACK for `LD2410_CMD_END_CONFIG` into `ack_q` for every report
  it decodes (`[ld2410.c:ld2410_report_ends_config]`), because the sensor
  sometimes leaves configuration mode without a usable ACK. After
  `-ETIMEDOUT` or `-EIO` it also waits up to
  `CONFIG_LD2410_END_REPORT_WAIT_MS` for a report decoded since the watch was
  armed, just before the command, and returns 0 when there is one
  (`[ld2410.c:ld2410_watch_arm]`, `[ld2410.c:ld2410_watch_wait]`).
- `[ld2410.c:ld2410_configure]` - enable, call `config_fn(dev, user_data)`, end.
- `[ld2410.c:ld2410_configure_async]` - with `CONFIG_LD2410_ASYNC`: `-EINVAL`
  for a NULL `config_fn`; `-EBUSY` when `async_busy` is already set for this
  device; otherwise stores the arguments, submits `async_work` to the driver's
  work queue and returns 0. `[ld2410.c:ld2410_async_work_fn]` calls
  `ld2410_configure`, clears `async_busy`, then calls the completion callback
  with the result. Without `CONFIG_LD2410_ASYNC` it returns `-ENOTSUP`.
  A failed enable returns its error without calling `config_fn`; the end step
  is skipped when `config_fn` already ended the session with
  `ld2410_restart()`. Otherwise returns the `config_fn` result if non-zero,
  else the end result.
  `-EINVAL` on `NULL` `config_fn`.

Configuration commands (each sends one command and decodes its ACK). The
command word and the value bytes that follow it are listed per function; "no
value" means the frame carries the command word only.

- `[ld2410.c:ld2410_set_max_gate_and_duration]` - `LD2410_CMD_SET_MAX_GATE`
  with three parameters (18 bytes): `LD2410_PARAM_MAX_MOVING_GATE`,
  `LD2410_PARAM_MAX_STATIC_GATE`, `LD2410_PARAM_NO_ONE_DURATION`. `-EINVAL`
  unless both gates are in `2 .. LD2410_MAX_GATES - 1`. The duration is not
  range-checked.
- `[ld2410.c:ld2410_read_config]` - `LD2410_CMD_READ_PARAMS`, no value; ACK
  decoded by `ld2410_parse_read_params`. `-EINVAL` on `NULL` `params`.
- `[ld2410.c:ld2410_engineering_mode_enable]`,
  `[ld2410.c:ld2410_engineering_mode_disable]` -
  `LD2410_CMD_ENABLE_ENGINEERING` / `LD2410_CMD_DISABLE_ENGINEERING`, no value.
- `[ld2410.c:ld2410_set_gate_sensitivity]` - `LD2410_CMD_SET_GATE_SENS` with
  three parameters (18 bytes): `LD2410_PARAM_GATE_INDEX`,
  `LD2410_PARAM_MOVING_SENS`, `LD2410_PARAM_STATIC_SENS`. `LD2410_ALL_GATES` is
  sent as the gate value `0xFFFF`. `-EINVAL` unless `gate` is below
  `LD2410_MAX_GATES` or equals `LD2410_ALL_GATES`, and both sensitivities are
  `<= 100`.
- `[ld2410.c:ld2410_read_firmware_version]` - `LD2410_CMD_READ_FIRMWARE`, no
  value; ACK decoded by `ld2410_parse_firmware_version`. `-EINVAL` on `NULL`
  `ver`.
- `[ld2410.c:ld2410_set_baud_rate]` - `LD2410_CMD_SET_BAUD_RATE` with the
  `enum ld2410_baud_rate` value as a 2-byte little-endian word. `-EINVAL` when
  `ld2410_baud_rate_to_bps(baud)` is 0. Changes the sensor side only.
- `[ld2410.c:ld2410_factory_reset]` - `LD2410_CMD_FACTORY_RESET`, no value.
- `[ld2410.c:ld2410_restart]` - `LD2410_CMD_RESTART`, no value. On success,
  when the caller owns the configuration session, it also ends that session
  and releases the mutex. On failure the session stays open. After
  `-ETIMEDOUT`, when the caller owns the session, it waits until
  `CONFIG_LD2410_RESTART_WAIT_MS` after the command for the sensor to send
  on its own - a report decoded since the watch was armed before the command,
  or `CONFIG_LD2410_RESTART_RX_BYTES` bytes received after the last attempt
  timed out - and returns 0 when it does (`[ld2410.c:ld2410_watch_any]`,
  `[ld2410.c:ld2410_watch_wait]`). The sensor restarts while
  it sends the ACK, which is cut short at low baud rates.
  `[ld2410.c:ld2410_send_cmd]` does not log the timeout of this command;
  `ld2410_restart` logs it when the result stays `-ETIMEDOUT`.
- `[ld2410.c:ld2410_bluetooth_set]` - `LD2410_CMD_BLUETOOTH_SET` with the word
  `0x0001` (enable) or `0x0000` (disable).
- `[ld2410.c:ld2410_get_mac_address]` - `LD2410_CMD_GET_MAC` with the word
  `0x0001`; ACK decoded by `ld2410_parse_mac_address`. `-EINVAL` on `NULL`
  `mac`.
- `[ld2410.c:ld2410_bluetooth_authenticate]`,
  `[ld2410.c:ld2410_bluetooth_set_password]` - `LD2410_CMD_BT_AUTHENTICATE` /
  `LD2410_CMD_BT_SET_PASSWORD` with the 6 password bytes and no terminator.
  `-EINVAL` when the password is `NULL` or not exactly 6 characters.
  `ld2410_bluetooth_authenticate` uses `ld2410_send_cmd` directly, so it does
  not inspect the ACK status and, per the source comment, may time out because
  the ACK is sent over Bluetooth.
- `[ld2410.c:ld2410_set_distance_resolution]` - `LD2410_CMD_SET_RESOLUTION`
  with the resolution as a 2-byte little-endian word. `-EINVAL` unless
  `LD2410_RESOLUTION_0_75M` or `LD2410_RESOLUTION_0_20M`.
- `[ld2410.c:ld2410_get_distance_resolution]` - `LD2410_CMD_GET_RESOLUTION`, no
  value; ACK decoded by `ld2410_parse_distance_resolution`. `-EINVAL` on `NULL`
  `resolution`.
- `[ld2410.c:ld2410_set_aux_control]` - `LD2410_CMD_SET_AUX_CONTROL` with 4
  bytes: `light_mode`, `light_threshold`, `out_polarity`, and a reserved `0x00`.
  `-EINVAL` on `NULL` `cfg`. The field values are not range-checked.
- `[ld2410.c:ld2410_get_aux_control]` - `LD2410_CMD_GET_AUX_CONTROL`, no value;
  ACK decoded by `ld2410_parse_aux_control`. `-EINVAL` on `NULL` `cfg`.
  Both aux-control commands are LD2410B/C only per the comments on
  `[ld2410_protocol.h:LD2410_CMD_SET_AUX_CONTROL]` and
  `[ld2410_protocol.h:LD2410_CMD_GET_AUX_CONTROL]`.

Every `-EINVAL` argument check listed above, and the one in
`ld2410_configure`, runs before anything is sent.

Internal command helpers (`static` in `ld2410.c`):

- `[ld2410.c:ld2410_send_cmd]` - build the frame, take the device mutex, call
  `ld2410_send_once` up to `CONFIG_LD2410_CMD_RETRIES + 1` times, release the
  mutex, and hand the matching ACK to the caller. It returns the error of
  `ld2410_build_cmd_frame` (`-EINVAL`, `-ENOMEM`) before it takes the mutex,
  and `-ETIMEDOUT` when no attempt got a matching ACK; it then logs an error.
  Only `-ETIMEDOUT` is retried: `-EIO` from the transmit guard ends the loop.
  It does not look at the ACK status word.
- `[ld2410.c:ld2410_send_once]` - one transmission and one wait for the ACK; `0`,
  `-ETIMEDOUT`, or `-EIO` when the UART did not take the frame within
  `LD2410_TX_GUARD_MS` (1000 ms). It copies the frame to `tx_buf`, enables the
  TX interrupt and sleeps on `tx_done`. The `CONFIG_LD2410_CMD_TIMEOUT_MS`
  deadline starts when `tx_done` is given, so it does not include the
  transmit time.
- `[ld2410.c:ld2410_watch_arm]`, `[ld2410.c:ld2410_watch_any]`,
  `[ld2410.c:ld2410_watch_disarm]`, `[ld2410.c:ld2410_watch_wait]` - the
  watch: the RX thread gives the `evidence` semaphore for every decoded report
  while `watch` is not `LD2410_WATCH_NONE`, and once when `watch_bytes`
  reaches `CONFIG_LD2410_RESTART_RX_BYTES` while `watch` is `LD2410_WATCH_ANY`
  (`[ld2410.c:ld2410_rx_thread_fn]`).
- `[ld2410.c:ld2410_ack_matches]` - true when the ACK payload has at least 2
  bytes and its command word equals `LD2410_CMD_TO_ACK(cmd_word)`.
- `[ld2410.c:ld2410_status_cmd]` - `ld2410_send_cmd` followed by
  `ld2410_parse_ack_status` on the ACK. Returns the error of either step. Used
  by every command that has no reply data, except
  `ld2410_bluetooth_authenticate`, which calls `ld2410_send_cmd` directly.
- `[ld2410.c:ld2410_put_param]` - write one 6-byte parameter into a value
  buffer: the parameter word as 2 bytes little-endian, then the value as 4
  bytes little-endian. Used by `ld2410_set_max_gate_and_duration` and
  `ld2410_set_gate_sensitivity`.

Common command errors: `-ETIMEDOUT` when no matching ACK arrives after all
attempts (`[ld2410.c:ld2410_send_cmd]`), `-EIO` when the ACK status word is
non-zero, `-EINVAL` / `-ENODATA` / `-EPROTO` for malformed ACKs (see the
protocol decoders below). These pass through `ld2410_status_cmd` and the
getter functions unchanged.

Host UART and OUT pin:

- `[ld2410.c:ld2410_baud_rate_to_bps]` - map `enum ld2410_baud_rate` to bits per
  second; 0 for an unknown value, including 0.
- `[ld2410.c:ld2410_set_host_baud_rate]` - reconfigure the host UART.
  `-ENOTSUP` when `CONFIG_UART_USE_RUNTIME_CONFIGURE` is off or the UART driver
  returns `-ENOSYS`; other UART errors are returned unchanged. Takes the device
  mutex with no timeout, so it waits for another thread's configuration
  session.
- `[ld2410.c:ld2410_out_pin_read]` - returns the result of `gpio_pin_get_dt()`
  on `out-gpios`, including a negative GPIO error; `-ENOTSUP` when the
  devicetree node has no `out-gpios`.
- `[ld2410.c:ld2410_out_pin_set_interrupt]` - initialise and add the caller's
  `gpio_callback`, enable `GPIO_INT_EDGE_BOTH`. `-EINVAL` on `NULL` `cb` or
  `handler` (checked first), `-ENOTSUP` without `out-gpios`. An error from
  `gpio_add_callback` or `gpio_pin_interrupt_configure_dt` is logged and
  returned unchanged.

### Zephyr sensor API (`[ld2410.c:ld2410_sensor_api]`)

- `sample_fetch` -> `[ld2410.c:ld2410_sample_fetch]`: ignores the channel
  argument and snapshots the latest report via `ld2410_get_latest_frame`
  (same `-ENODATA` rule). Only on success it copies the report into `fetched`
  and sets `have_fetched`, under `frame_lock`. A failed fetch leaves both
  unchanged.
- `channel_get` -> `[ld2410.c:ld2410_channel_get]`: copies the target data of
  `fetched` under `frame_lock`. Returns `-ENODATA` until one fetch has
  succeeded, without writing to `val` and before it looks at the channel.
  After that it serves `SENSOR_CHAN_PROX` (1 when the target state is not
  `LD2410_TARGET_NONE`), `SENSOR_CHAN_DISTANCE`,
  `LD2410_CHAN_TARGET_STATE`, `LD2410_CHAN_MOVING_DISTANCE`,
  `LD2410_CHAN_MOVING_ENERGY`, `LD2410_CHAN_STATIC_DISTANCE`,
  `LD2410_CHAN_STATIC_ENERGY` from the last successful fetch. Any other channel
  returns `-ENOTSUP`; on that path `val->val2` has already been set to 0 and
  `val->val1` is not written. Distances are converted from centimetres to
  metres (`[ld2410.c:ld2410_cm_to_value]`); the other channels set `val1` and
  leave `val2` at 0.

### Device instantiation

- `[ld2410.c:LD2410_INIT]` with `DT_INST_FOREACH_STATUS_OKAY` defines one
  `SENSOR_DEVICE_DT_INST_DEFINE` device per enabled `hilink,ld2410` node, at
  `POST_KERNEL` / `CONFIG_LD2410_INIT_PRIORITY`. The UART is `DT_INST_BUS`;
  `out-gpios` is optional.
- `[ld2410.c:struct ld2410_config]` is the constant per-instance configuration
  filled in by `LD2410_INIT`: `uart_dev` (the bus UART, `DT_INST_BUS`),
  `out_gpio` (the `out-gpios` spec, or `{0}` when the property is absent), and
  `has_out_gpio` (whether the node has `out-gpios`). The OUT pin functions and
  `ld2410_init` test `has_out_gpio` before they use `out_gpio`.
- `[ld2410.c:struct ld2410_data]` is the mutable per-instance state: RX stack,
  ring buffer, parser, RX thread, `rx_sem`, `lock`, `cfg_owner`, `ack_q`, and
  the report slots guarded by `frame_lock`.
- `[ld2410.c:ld2410_init]` returns `-ENODEV` when the UART or OUT GPIO is not
  ready, or the error from `gpio_pin_configure_dt` /
  `uart_irq_callback_user_data_set`. Each failure logs an error. Order: OUT
  pin as input, kernel objects, UART callback, RX thread, RX interrupt enable.

### Driver-private protocol layer (`ld2410_protocol.h`)

Not an application API; the header states "Private to the driver".

- `[ld2410_protocol.h:ld2410_build_cmd_frame]` - write header `FD FC FB FA`,
  LE length, LE command word, value bytes, footer `04 03 02 01`. The length
  field is 2 plus the number of value bytes. Returns the frame length,
  `-EINVAL` on `NULL` buffer, `-ENOMEM` when the frame would exceed
  `LD2410_MAX_CMD_FRAME_SIZE` (64), that is for more than 52 value bytes.
- `[ld2410_protocol.h:ld2410_parser_init]`,
  `[ld2410_protocol.h:ld2410_parser_feed]` - byte-wise parser over
  `struct ld2410_parser`; `feed` returns `true` when `struct ld2410_raw_frame`
  has been filled with an `LD2410_FRAME_ACK` or `LD2410_FRAME_DATA` frame.
  `init` zeroes the whole context and sets the state to `LD2410_PARSE_HEADER`.

ACK decoders. "Payload" is the frame content between the length field and the
footer: ACK command word (2 bytes), status word (2 bytes), then reply data.
Checks run in the order listed, and the first one that fails gives the return
code. All return 0 on success.

- `[ld2410_protocol.h:ld2410_parse_ack_status]` - `-EINVAL` for a `NULL` or
  non-ACK frame; `-ENODATA` for a payload under 4 bytes; `-EINVAL` for a
  command word other than `LD2410_CMD_TO_ACK(expected_cmd)` (logs a warning);
  `-EIO` for a non-zero status word (logs a warning).
- `[ld2410_protocol.h:ld2410_parse_read_params]` - `-EINVAL` for `NULL`
  `params`; then every error of `ld2410_parse_ack_status`; `-ENODATA` for a
  payload under 8 bytes; `-EPROTO` when payload byte 4 is not `0xAA` (logs a
  warning); `-ENODATA` when the payload is shorter than `10 + 2 * (N + 1)`
  bytes, where `N` is payload byte 5 clamped to `LD2410_MAX_GATES - 1`
  (28 bytes for `N` = 8). Fills `max_moving_gate`, `max_static_gate`, the two
  sensitivity arrays for gates `0 .. N` (the rest zeroed), and
  `no_one_duration_s`.
- `[ld2410_protocol.h:ld2410_parse_firmware_version]` - `-EINVAL` for a `NULL`
  frame, `NULL` `ver` or a non-ACK frame; `-ENODATA` for a payload under 12
  bytes; `-EIO` for a non-zero status word. Fills `type` (LE16 at byte 4),
  `minor` (byte 6), `major` (byte 7), `build` (LE32 at byte 8).
- `[ld2410_protocol.h:ld2410_parse_mac_address]` - `-EINVAL` for `NULL` `mac`;
  then every error of `ld2410_parse_ack_status`; `-ENODATA` for a payload
  under 10 bytes. Copies payload bytes 4..9 to `addr`.
- `[ld2410_protocol.h:ld2410_parse_distance_resolution]` - `-EINVAL` for `NULL`
  `resolution`; then every error of `ld2410_parse_ack_status`; `-ENODATA` for
  a payload under 6 bytes. Stores the LE16 at byte 4 without checking that it
  is one of the two enum values.
- `[ld2410_protocol.h:ld2410_parse_aux_control]` - `-EINVAL` for a `NULL` frame
  or `NULL` `cfg`; then every error of `ld2410_parse_ack_status`; `-ENODATA`
  for a payload under 8 bytes. Fills `light_mode` (byte 4), `light_threshold`
  (byte 5), `out_polarity` (byte 6) without range checks.

Report decoder:

- `[ld2410_protocol.h:ld2410_parse_data_frame]` - report decoder into
  `struct ld2410_frame`. `-EINVAL` for `NULL` or non-data input; `-ENODATA` for
  a payload under 13 bytes; `-EPROTO` when byte 1 is not `LD2410_DATA_HEAD`
  (0xAA); `-ENODATA` for an engineering report under 15 bytes. Fills `type`
  (byte 0), `target.state` (byte 2), `target.moving_distance_cm` (LE16 at 3),
  `target.moving_energy` (byte 5), `target.static_distance_cm` (LE16 at 6),
  `target.static_energy` (byte 8), `target.detection_distance_cm` (LE16 at 9).
  For `LD2410_DATA_ENGINEERING` it also fills `engineering.max_moving_gate`
  (byte 11), `engineering.max_static_gate` (byte 12), then from byte 13 on:
  `engineering.moving_energy[0 .. G]`, `engineering.static_energy[0 .. G]`,
  `engineering.light_value` and `engineering.out_pin_state`, where `G` is the
  larger of the two max gates clamped to `LD2410_MAX_GATES - 1`. Each of these
  bytes is read only while it lies before the last two payload bytes; fields
  that do not fit stay 0. Any `type` other than `LD2410_DATA_ENGINEERING` is
  decoded as a basic report.

Types and constants:

- `[ld2410_protocol.h:enum ld2410_frame_type]`: `LD2410_FRAME_ACK`,
  `LD2410_FRAME_DATA`.
- `[ld2410_protocol.h:enum ld2410_parser_state]`: `LD2410_PARSE_HEADER` (search
  for a 4-byte header), `LD2410_PARSE_LENGTH` (2-byte LE length),
  `LD2410_PARSE_PAYLOAD`, `LD2410_PARSE_FOOTER` (4-byte footer).
- `[ld2410_protocol.h:struct ld2410_raw_frame]`: `type`, `payload_len`,
  `payload[LD2410_MAX_DATA_FRAME_SIZE]`.
- `[ld2410_protocol.h:struct ld2410_parser]`: parser context, including `raw` /
  `raw_len` (bytes consumed since the header) and the `resync` flag.
- Constants: frame markers `LD2410_CMD_FRAME_*` / `LD2410_DATA_FRAME_*`,
  intra-frame markers `LD2410_DATA_HEAD`, `LD2410_DATA_TAIL`,
  `LD2410_DATA_CHECK`, command words `LD2410_CMD_*`, `LD2410_CMD_TO_ACK(cmd)`
  (`cmd | 0x0100`), parameter words `LD2410_PARAM_*`, size limits
  `LD2410_MAX_CMD_FRAME_SIZE` and `LD2410_MAX_DATA_FRAME_SIZE` (both 64), and
  `LD2410_PARSER_RAW_SIZE` (`2 + LD2410_MAX_DATA_FRAME_SIZE + 4`).

- `attr_set` -> `[ld2410.c:ld2410_attr_set]`, `attr_get` ->
  `[ld2410.c:ld2410_attr_get]`: serve `enum ld2410_sensor_attribute`. Both
  return `-ENOTSUP` for a channel other than `SENSOR_CHAN_ALL` or an attribute
  outside the enum, and a write returns `-EINVAL` for a value out of range
  (`[ld2410.c:ld2410_attr_check]`), in each case before any command is sent.
  `[ld2410.c:ld2410_attr_run]` runs `[ld2410.c:ld2410_attr_fn]` directly when
  the calling thread is `cfg_owner`, otherwise through `ld2410_configure`.
  For the gates, the duration and the sensitivities `ld2410_attr_fn` first
  calls `ld2410_read_config` and sends the write with the other fields of the
  same command unchanged. `LD2410_ATTR_ENGINEERING_MODE` is read without a
  command from the type of the latest report (`-ENODATA` when it is stale).
  `LD2410_ATTR_DISTANCE_RESOLUTION` is written without a restart.
- `trigger_set` -> `[ld2410_trigger.c:ld2410_trigger_set]`, only with
  `CONFIG_LD2410_TRIGGER`: `-ENOTSUP` without `out-gpios`, for a type other
  than `SENSOR_TRIG_NEAR_FAR` or a channel other than `SENSOR_CHAN_PROX` /
  `SENSOR_CHAN_ALL`. It disables the pin interrupt, stores handler and trigger
  with interrupts locked, and enables `GPIO_INT_EDGE_BOTH` unless the handler
  is `NULL`. The GPIO callback (`[ld2410_trigger.c:ld2410_trigger_gpio_cb]`)
  only gives a semaphore (own thread) or submits work to the system work
  queue (global thread); the handler runs in that thread
  (`[ld2410_trigger.c:ld2410_trigger_process]`).

### Settings from the devicetree

- `[ld2410.c:ld2410_apply_dt_settings]` - blocking. With
  `distance-resolution-cm` it first runs one session that reads the resolution
  and, only when it differs, writes it and calls `ld2410_restart`, then sleeps
  `CONFIG_LD2410_DT_SETTINGS_DELAY_MS`. A second session
  (`[ld2410.c:ld2410_dt_apply_fn]`) reads the parameters, sends
  `ld2410_set_max_gate_and_duration` when a gate or the duration differs, one
  `ld2410_set_gate_sensitivity` per gate that differs, and
  `ld2410_engineering_mode_enable` when `engineering-mode` is set. Properties
  absent from the node keep the value read from the sensor. Returns the number
  of write commands (engineering mode is not counted) or a negative errno.
- With `CONFIG_LD2410_DT_SETTINGS_AT_BOOT`, `[ld2410.c:ld2410_init]` schedules
  `[ld2410.c:ld2410_dt_work_fn]` on the `ld2410_async` work queue after
  `CONFIG_LD2410_DT_SETTINGS_DELAY_MS` when the node has any setting. A failed
  attempt is repeated after the same delay, three attempts in all
  (`LD2410_DT_ATTEMPTS`), then an error is logged. Init never waits for it.
- `[ld2410.c:LD2410_DT_CHECK]` fails the build unless `moving-sensitivity` and
  `static-sensitivity` have 9 values.
- `ld2410_priv.h` holds `struct ld2410_config`, `struct ld2410_data` and
  `struct ld2410_dt_settings`, shared by `ld2410.c` and `ld2410_trigger.c`.

### Kconfig options (`Kconfig`)

| Symbol | Default | Role |
| --- | --- | --- |
| `LD2410` | `y` | Enables the driver. Depends on `DT_HAS_HILINK_LD2410_ENABLED`, `SERIAL`, `SERIAL_SUPPORT_INTERRUPT`. Selects `UART_INTERRUPT_DRIVEN`, `RING_BUFFER`, `SENSOR`, and `GPIO` when any node has `out-gpios`. |
| `LD2410_RX_BUF_SIZE` | 256 (64..4096) | RX ring buffer size in bytes. |
| `LD2410_CMD_TIMEOUT_MS` | 200 (50..10000) | ACK wait per transmission, from the end of the transmission. |
| `LD2410_END_REPORT_WAIT_MS` | 250 (100..10000) | Wait for a report after an unanswered end of configuration. |
| `LD2410_RESTART_WAIT_MS` | 2500 (500..30000) | Wait, from the command, for the sensor to send again after an unanswered restart. |
| `LD2410_RESTART_RX_BYTES` | 16 (4..255) | Received bytes that count as the sensor sending on its own. |
| `LD2410_ASYNC` | `n` | Builds `ld2410_configure_async` and its work queue. |
| `LD2410_ASYNC_STACK_SIZE` | 2048 | Stack of the work queue thread. |
| `LD2410_ASYNC_THREAD_PRIORITY` | 7 | Priority of the work queue thread. |
| `LD2410_DT_SETTINGS_AT_BOOT` | `y` when a node has a settings property | Applies the devicetree settings after start-up. Selects `LD2410_ASYNC`. |
| `LD2410_DT_SETTINGS_DELAY_MS` | 1000 (0..60000) | Delay before the settings are applied, before another attempt, and after the restart for a new resolution. |
| `LD2410_TRIGGER_NONE` / `_GLOBAL_THREAD` / `_OWN_THREAD` | `NONE` | Choice. The last two select `LD2410_TRIGGER`, which builds `ld2410_trigger.c`, and depend on `GPIO`. |
| `LD2410_TRIGGER_THREAD_STACK_SIZE` | 1024 | Stack of the trigger thread (own thread only). |
| `LD2410_TRIGGER_THREAD_PRIORITY` | 10 | Priority of the trigger thread (own thread only). |
| `LD2410_CMD_RETRIES` | 2 (0..10) | Extra transmissions when no ACK arrives. |
| `LD2410_REPORT_TIMEOUT_MS` | 2000 | Maximum age of a report returned to callers. |
| `LD2410_THREAD_STACK_SIZE` | 1024 | RX thread stack size. |
| `LD2410_THREAD_PRIORITY` | 5 | RX thread priority. |
| `LD2410_INIT_PRIORITY` | `SENSOR_INIT_PRIORITY` | Device init priority. |
| `LD2410_LOG_LEVEL` | log template | Log level of the `ld2410` log module. |

## Invariants

Concurrency and ownership:

- `[ld2410.c:ld2410_data.lock]` serialises every command exchange.
  `ld2410_send_cmd` takes it for the full send-and-retry loop, and
  `ld2410_config_enable` leaves it locked until `ld2410_config_end` (or a
  successful `ld2410_restart`) on the same thread. Other threads that issue
  commands block (`K_FOREVER`) for the whole session.
  `[ld2410.c:ld2410_set_host_baud_rate]` takes the same mutex with no timeout
  around `uart_config_get` / `uart_configure`, so it also waits for another
  thread's session.
- The session relies on `k_mutex` being recursive. `ld2410_config_enable`
  locks `lock` and then calls `ld2410_status_cmd`, whose `ld2410_send_cmd`
  locks it again on the same thread; every command the owner sends during the
  session, and `ld2410_set_host_baud_rate` called by the owner, does the same.
  Each inner lock is paired with its own unlock, so the session holds exactly
  one lock level (`[ld2410.c:ld2410_config_enable]`,
  `[ld2410.c:ld2410_send_cmd]`).
- `[ld2410.c:ld2410_data.cfg_owner]` is the thread that owns the open session.
  Every exit path that clears it must also unlock the mutex exactly once
  (`ld2410_config_end`, `ld2410_restart`). `ld2410_config_end` clears the owner
  and unlocks even when the end command fails.
- `cfg_owner` is written only by a thread that holds `lock`
  (`[ld2410.c:ld2410_config_enable]` sets it; `ld2410_config_end` and
  `ld2410_restart` clear it only when the caller is the owner).
  `ld2410_config_enable` reads it with `lock` held.
  `[ld2410.c:ld2410_config_end]`, `[ld2410.c:ld2410_restart]` and
  `[ld2410.c:ld2410_configure]` compare it with `k_current_get()` without
  taking `lock` first; a thread that is not the owner therefore reads it
  unlocked.
- `[ld2410.c:ld2410_send_once]` must be called with `lock` held. It purges
  `ack_q` before transmitting, and treats an ACK whose command word does not
  match as a late answer and keeps waiting until the timeout.
- `[ld2410.c:ld2410_data.parser]` is used by the RX thread only; it has no lock.
- `[ld2410.c:ld2410_data.frame_lock]` (spinlock) guards `latest`, `latest_ms`,
  `have_latest`, `data_cb`, `data_cb_user`, `fetched`, and `have_fetched`. The
  user callback is invoked
  after the spinlock is released, on the RX thread
  (`[ld2410.c:ld2410_handle_report]`). The callback therefore must not send
  commands that wait for an ACK: ACKs are delivered by that same thread.
- `[ld2410.c:ld2410_uart_isr]` moves received bytes into the ring buffer,
  counts overflow in `rx_dropped`, and gives `rx_sem`. When the UART can take
  data it fills it from `tx_buf`; once the whole frame is taken it disables
  the TX interrupt and gives `tx_done`. No parsing happens in interrupt
  context.
- `[ld2410.c:ld2410_data.rx_sem]` is a binary semaphore (initial count 0, limit
  1, set in `[ld2410.c:ld2410_init]`). Several gives before the RX thread runs
  count as one; `[ld2410.c:ld2410_rx_thread_fn]` therefore empties the ring
  buffer completely after each take.
- `[ld2410.c:ld2410_data.fetched]` and `[ld2410.c:ld2410_data.have_fetched]`
  are guarded by `frame_lock`. `[ld2410.c:ld2410_sample_fetch]` writes both
  under the spinlock and only after `ld2410_get_latest_frame` succeeded;
  `[ld2410.c:ld2410_channel_get]` copies the target data and the flag under
  the spinlock and returns `-ENODATA` while the flag is false, before it writes
  to `val`. `have_fetched` is never cleared.
- `[ld2410.c:ld2410_data.ack_q]` holds at most 2 raw frames; further ACKs are
  dropped by the RX thread with a debug log.
- Init order in `[ld2410.c:ld2410_init]`: the UART callback is set before the
  RX thread is created. When `uart_irq_callback_user_data_set` fails, init
  returns its error and no thread has been created.

Protocol:

- All multi-byte wire fields are little-endian
  (`[ld2410_protocol.c:ld2410_build_cmd_frame]`, `sys_get_le16` /
  `sys_get_le32` in the decoders).
- An ACK carries the sent command word with bit `0x0100` set
  (`[ld2410_protocol.h:LD2410_CMD_TO_ACK]`). Both
  `[ld2410.c:ld2410_ack_matches]` and
  `[ld2410_protocol.c:ld2410_parse_ack_status]` depend on this.
- Parser payloads are limited to `LD2410_MAX_DATA_FRAME_SIZE` (64) bytes; a
  larger length field fails the frame
  (`[ld2410_protocol.c:parser_step]`). `struct ld2410_parser.raw` is sized by
  `LD2410_PARSER_RAW_SIZE` to hold length + payload + footer, and `raw_len` is a
  `uint8_t`; raising the payload limit requires revisiting both.
- Parser states (`[ld2410_protocol.c:parser_step]`): in `LD2410_PARSE_HEADER`
  bytes go to `parser_header` and are not stored. After a full header the
  parser is in `LD2410_PARSE_LENGTH` and every byte is appended to `raw`. The
  two length bytes lead to `LD2410_PARSE_PAYLOAD`, or straight to
  `LD2410_PARSE_FOOTER` when the length is 0. The payload leads to
  `LD2410_PARSE_FOOTER`; four matching footer bytes complete the frame.
- One exception in the footer of an ACK frame: a fourth byte of `0xF5`
  (`0x01 | 0xF4`, the last ACK byte merged with the first byte of a report)
  completes the ACK, and the parser continues as if it had already received
  the first header byte of a report (`[ld2410_protocol.c:parser_step]`). A
  report frame gets no such exception.
- A length field of 0 is accepted: the parser delivers a frame with
  `payload_len` 0. `[ld2410.c:ld2410_ack_matches]` rejects such an ACK and
  `[ld2410_protocol.c:ld2410_parse_data_frame]` returns `-ENODATA` for such a
  report.
- `[ld2410_protocol.c:parser_header]` matches the header byte by byte. A byte
  that does not continue the current header is tested as the first byte of a
  new one: `LD2410_CMD_FRAME_HEADER_0` selects `LD2410_FRAME_ACK`,
  `LD2410_DATA_FRAME_HEADER_0` selects `LD2410_FRAME_DATA`.
- `[ld2410_protocol.c:parser_fail]` is called for a length above
  `LD2410_MAX_DATA_FRAME_SIZE` and for a footer mismatch (both log at debug
  level). It returns the state to `LD2410_PARSE_HEADER`, clears `header_idx`,
  and sets `resync`. It keeps `raw` and `raw_len` for the replay.
- After each complete frame `[ld2410_protocol.c:parser_step]` copies type,
  length and payload to the output frame and calls `ld2410_parser_init`, so
  the next byte starts a fresh header search.
- When a frame fails its length or footer check, the bytes consumed since the
  header are scanned again so a frame that starts inside the broken one is not
  lost (`[ld2410_protocol.c:ld2410_parser_feed]`). `feed` sees `resync` set,
  copies `raw`, re-initialises the parser (which clears `resync`), and feeds
  the copy through `parser_step` again. The replay loop relies on
  each restart beginning at least one header (4 bytes) further on to terminate.
- The frame type (ACK or data) is chosen by the header and selects the expected
  footer (`[ld2410_protocol.c:parser_header]`,
  `[ld2410_protocol.c:parser_step]`).
- Gate indices are clamped to `LD2410_MAX_GATES - 1` before indexing the
  sensitivity and energy arrays (`[ld2410_protocol.c:ld2410_parse_read_params]`,
  `[ld2410_protocol.c:ld2410_parse_data_frame]`). The clamp applies to the
  array index only: the `max_moving_gate` and `max_static_gate` fields are
  stored as received.
- `[ld2410_protocol.c:ld2410_parse_data_frame]` zeroes `frame->engineering` for
  every report and fills it only for `LD2410_DATA_ENGINEERING`. It reads gate
  energies up to `payload_len - 2`, leaving out the two trailing bytes; the
  tail and check bytes (`LD2410_DATA_TAIL`, `LD2410_DATA_CHECK`) are defined
  but not validated.
- `[ld2410_protocol.c:ld2410_parse_firmware_version]` checks the ACK status
  word but not the ACK command word, unlike the other ACK decoders.
- `[ld2410_protocol.c:ld2410_parse_read_params]` writes `max_moving_gate` and
  `max_static_gate` before its final length check, so `params` can be partly
  written when it returns `-ENODATA`.
- `[ld2410_protocol.c:ld2410_parse_data_frame]` also leaves partial output on
  error. It writes `frame->type` before the head-marker check, so `type` is
  set when it returns `-EPROTO`. For an engineering report under 15 bytes it
  returns `-ENODATA` after `type` and `target` are written and `engineering`
  is zeroed. `[ld2410.c:ld2410_handle_report]` decodes into a local variable
  and discards it on error, so partial output never reaches `latest` or the
  callback.
- `[ld2410_protocol.c:ld2410_parse_read_params]`,
  `[ld2410_protocol.c:ld2410_parse_mac_address]` and
  `[ld2410_protocol.c:ld2410_parse_distance_resolution]` check the output
  pointer for `NULL` before the ACK status, so a `NULL` output gives `-EINVAL`
  whatever the frame holds.

Build and init:

- `CONFIG_LD2410_INIT_PRIORITY` must place this driver after the UART and GPIO
  drivers it uses (`Kconfig:LD2410_INIT_PRIORITY` help text);
  `[ld2410.c:ld2410_init]` fails with `-ENODEV` otherwise.
- The UART must support the interrupt-driven API
  (`Kconfig:LD2410` selects `UART_INTERRUPT_DRIVEN`;
  `[ld2410.c:ld2410_init]` returns the error from
  `uart_irq_callback_user_data_set`).
- `DT_DRV_COMPAT` is `hilink_ld2410` (`[ld2410.c:DT_DRV_COMPAT]`) and must match
  the binding and `Kconfig:DT_COMPAT_HILINK_LD2410`.

## Side Effects

- Threads: `[ld2410.c:ld2410_init]` creates one RX thread per device instance
  (`ld2410_rx_thread_fn`, named after the device, stack
  `CONFIG_LD2410_THREAD_STACK_SIZE`, priority `CONFIG_LD2410_THREAD_PRIORITY`).
  It runs forever. It is created only after the UART callback has been set, so
  a failed callback step leaves no thread running.
- UART: installs `ld2410_uart_isr` as the UART IRQ callback and enables RX
  interrupts (`[ld2410.c:ld2410_init]`). Commands are transmitted by the ISR
  with `uart_fifo_fill` while the TX interrupt is enabled
  (`[ld2410.c:ld2410_send_once]`, `[ld2410.c:ld2410_uart_isr]`).
- Threads: with `CONFIG_LD2410_ASYNC`, the first device to initialise starts
  one work queue thread, `ld2410_async`, shared by all devices
  (`[ld2410.c:ld2410_init]`). With `CONFIG_LD2410_TRIGGER_OWN_THREAD`, each
  device with `out-gpios` starts a thread `ld2410_trig`
  (`[ld2410_trigger.c:ld2410_trigger_init]`).
- Sensor flash: `ld2410_apply_dt_settings` and `attr_set` send write commands,
  which the sensor stores. The devicetree path writes only values that differ
  from those read (`[ld2410.c:ld2410_dt_apply_fn]`).
- GPIO: `[ld2410_trigger.c:ld2410_trigger_set]` configures the interrupt of
  the OUT pin, the same one `ld2410_out_pin_set_interrupt` uses; a `NULL`
  handler disables it for both.
  `[ld2410.c:ld2410_set_host_baud_rate]` calls `uart_configure` on the bus UART.
- Blocking: a command blocks the caller for up to
  `(CONFIG_LD2410_CMD_RETRIES + 1) * CONFIG_LD2410_CMD_TIMEOUT_MS`, plus the
  transmit time and any time spent waiting for the device mutex
  (`[ld2410.c:ld2410_send_cmd]`).
- GPIO: configures `out-gpios` as an input at init
  (`[ld2410.c:ld2410_init]`).
  `[ld2410.c:ld2410_out_pin_set_interrupt]` adds a callback to the GPIO port and
  enables both-edge interrupts; it removes the callback again if the interrupt
  cannot be configured. There is no function to remove it afterwards.
- Sensor state: configuration commands change the sensor itself, including
  persistent settings (`ld2410_set_max_gate_and_duration`,
  `ld2410_set_gate_sensitivity`, `ld2410_set_baud_rate`,
  `ld2410_factory_reset`, `ld2410_restart`, `ld2410_bluetooth_set`,
  `ld2410_bluetooth_set_password`, `ld2410_set_distance_resolution`,
  `ld2410_set_aux_control`).
- User code: the registered report callback runs on the RX thread for every
  successfully decoded report (`[ld2410.c:ld2410_handle_report]`).
- Data loss: bytes that do not fit in the RX ring buffer are dropped and
  reported with a warning log (`[ld2410.c:ld2410_rx_thread_fn]`); reports that
  fail to decode are discarded; a report without the `0xAA` head marker logs a
  warning (`[ld2410_protocol.c:ld2410_parse_data_frame]`), a short one does not.
- Logging: log module `ld2410` is registered in `ld2410.c` and declared in
  `ld2410_protocol.c`. Errors: final command timeout
  (`[ld2410.c:ld2410_send_cmd]`), OUT pin setup failures
  (`[ld2410.c:ld2410_out_pin_set_interrupt]`), init failures
  (`[ld2410.c:ld2410_init]`). Warnings: dropped RX bytes, ACK command mismatch
  and ACK failure status (`[ld2410_protocol.c:ld2410_parse_ack_status]`),
  missing `0xAA` marker (`[ld2410_protocol.c:ld2410_parse_read_params]`,
  `[ld2410_protocol.c:ld2410_parse_data_frame]`).
- `ld2410_protocol.c` has no side effects beyond logging and writing to the
  buffers and structures passed in.

## Verification

- Run: `west twister -T modules/lib/ld2410/tests -p native_sim/native/64` (from the west workspace root when the module is imported at `modules/lib/ld2410`; in a workspace created from this repository's own `west.yml` the module is at `ld2410/`, so use `-T ld2410/tests`).
