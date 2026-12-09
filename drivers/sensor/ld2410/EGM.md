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
  already owns the session.
- `[ld2410.c:ld2410_config_end]` - send `LD2410_CMD_END_CONFIG` and release the
  mutex. `-EPERM` if the caller does not own the session.
- `[ld2410.c:ld2410_configure]` - enable, call `config_fn(dev, user_data)`, end.
  A failed enable returns its error without calling `config_fn`; the end step
  is skipped when `config_fn` already ended the session with
  `ld2410_restart()`. Otherwise returns the `config_fn` result if non-zero,
  else the end result.
  `-EINVAL` on `NULL` `config_fn`.

Configuration commands (each sends one command and decodes its ACK):

- `[ld2410.c:ld2410_set_max_gate_and_duration]` - `-EINVAL` unless both gates
  are in `2 .. LD2410_MAX_GATES - 1`.
- `[ld2410.c:ld2410_read_config]`
- `[ld2410.c:ld2410_engineering_mode_enable]`,
  `[ld2410.c:ld2410_engineering_mode_disable]`
- `[ld2410.c:ld2410_set_gate_sensitivity]` - `-EINVAL` unless `gate` is below
  `LD2410_MAX_GATES` or equals `LD2410_ALL_GATES`, and both sensitivities are
  `<= 100`.
- `[ld2410.c:ld2410_read_firmware_version]`
- `[ld2410.c:ld2410_set_baud_rate]` - `-EINVAL` when
  `ld2410_baud_rate_to_bps(baud)` is 0. Changes the sensor side only.
- `[ld2410.c:ld2410_factory_reset]`
- `[ld2410.c:ld2410_restart]` - on success also ends the caller's
  configuration session and releases the mutex.
- `[ld2410.c:ld2410_bluetooth_set]`, `[ld2410.c:ld2410_get_mac_address]`
- `[ld2410.c:ld2410_bluetooth_authenticate]`,
  `[ld2410.c:ld2410_bluetooth_set_password]` - `-EINVAL` unless the password is
  exactly 6 characters. `ld2410_bluetooth_authenticate` does not inspect the ACK
  status and, per the source comment, may time out because the ACK is sent over
  Bluetooth.
- `[ld2410.c:ld2410_set_distance_resolution]` - `-EINVAL` unless
  `LD2410_RESOLUTION_0_75M` or `LD2410_RESOLUTION_0_20M`.
- `[ld2410.c:ld2410_get_distance_resolution]`
- `[ld2410.c:ld2410_set_aux_control]`, `[ld2410.c:ld2410_get_aux_control]`
  (LD2410B/C only per `ld2410_protocol.h:LD2410_CMD_SET_AUX_CONTROL`).

Common command errors: `-ETIMEDOUT` when no matching ACK arrives after all
attempts (`[ld2410.c:ld2410_send_cmd]`), `-EIO` when the ACK status word is
non-zero, `-EINVAL` / `-ENODATA` / `-EPROTO` for malformed ACKs (see the
protocol decoders below). Getter functions return `-EINVAL` on a `NULL` output
pointer.

Host UART and OUT pin:

- `[ld2410.c:ld2410_baud_rate_to_bps]` - map `enum ld2410_baud_rate` to bits per
  second; 0 for an unknown value.
- `[ld2410.c:ld2410_set_host_baud_rate]` - reconfigure the host UART.
  `-ENOTSUP` when `CONFIG_UART_USE_RUNTIME_CONFIGURE` is off or the UART driver
  returns `-ENOSYS`; other UART errors are returned unchanged. Takes the device
  mutex with no timeout, so it waits for another thread's configuration
  session.
- `[ld2410.c:ld2410_out_pin_read]` - `gpio_pin_get_dt()` on `out-gpios`;
  `-ENOTSUP` when the devicetree node has no `out-gpios`.
- `[ld2410.c:ld2410_out_pin_set_interrupt]` - initialise and add the caller's
  `gpio_callback`, enable `GPIO_INT_EDGE_BOTH`. `-EINVAL` on `NULL` arguments,
  `-ENOTSUP` without `out-gpios`.

### Zephyr sensor API (`[ld2410.c:ld2410_sensor_api]`)

- `sample_fetch` -> `[ld2410.c:ld2410_sample_fetch]`: ignores the channel
  argument and snapshots the latest report via `ld2410_get_latest_frame`
  (same `-ENODATA` rule).
- `channel_get` -> `[ld2410.c:ld2410_channel_get]`: `SENSOR_CHAN_PROX` (1 when
  the target state is not `LD2410_TARGET_NONE`), `SENSOR_CHAN_DISTANCE`,
  `LD2410_CHAN_TARGET_STATE`, `LD2410_CHAN_MOVING_DISTANCE`,
  `LD2410_CHAN_MOVING_ENERGY`, `LD2410_CHAN_STATIC_DISTANCE`,
  `LD2410_CHAN_STATIC_ENERGY`. Any other channel returns `-ENOTSUP`. Distances
  are converted from centimetres to metres (`[ld2410.c:ld2410_cm_to_value]`).

### Device instantiation

- `[ld2410.c:LD2410_INIT]` with `DT_INST_FOREACH_STATUS_OKAY` defines one
  `SENSOR_DEVICE_DT_INST_DEFINE` device per enabled `hilink,ld2410` node, at
  `POST_KERNEL` / `CONFIG_LD2410_INIT_PRIORITY`. The UART is `DT_INST_BUS`;
  `out-gpios` is optional.
- `[ld2410.c:ld2410_init]` returns `-ENODEV` when the UART or OUT GPIO is not
  ready, or the error from `gpio_pin_configure_dt` /
  `uart_irq_callback_user_data_set`.

### Driver-private protocol layer (`ld2410_protocol.h`)

Not an application API; the header states "Private to the driver".

- `[ld2410_protocol.h:ld2410_build_cmd_frame]` - write header `FD FC FB FA`,
  LE length, LE command word, value bytes, footer `04 03 02 01`. Returns the
  frame length, `-EINVAL` on `NULL` buffer, `-ENOMEM` when the frame would
  exceed `LD2410_MAX_CMD_FRAME_SIZE` (64).
- `[ld2410_protocol.h:ld2410_parser_init]`,
  `[ld2410_protocol.h:ld2410_parser_feed]` - byte-wise parser over
  `struct ld2410_parser`; `feed` returns `true` when `struct ld2410_raw_frame`
  has been filled with an `LD2410_FRAME_ACK` or `LD2410_FRAME_DATA` frame.
- `[ld2410_protocol.h:ld2410_parse_ack_status]` - `-EINVAL` for a non-ACK frame
  or a command word other than `LD2410_CMD_TO_ACK(expected_cmd)`, `-ENODATA` for
  a payload under 4 bytes, `-EIO` for a non-zero status word.
- `[ld2410_protocol.h:ld2410_parse_read_params]`,
  `[ld2410_protocol.h:ld2410_parse_firmware_version]`,
  `[ld2410_protocol.h:ld2410_parse_mac_address]`,
  `[ld2410_protocol.h:ld2410_parse_distance_resolution]`,
  `[ld2410_protocol.h:ld2410_parse_aux_control]` - ACK payload decoders.
- `[ld2410_protocol.h:ld2410_parse_data_frame]` - report decoder into
  `struct ld2410_frame`. `-EINVAL` for `NULL` or non-data input, `-ENODATA` for
  a payload under 13 bytes (15 for engineering reports), `-EPROTO` when byte 1
  is not `LD2410_DATA_HEAD` (0xAA).
- Types: `enum ld2410_frame_type`, `enum ld2410_parser_state`,
  `struct ld2410_raw_frame`, `struct ld2410_parser`.
- Constants: frame markers `LD2410_CMD_FRAME_*` / `LD2410_DATA_FRAME_*`,
  command words `LD2410_CMD_*`, `LD2410_CMD_TO_ACK(cmd)` (`cmd | 0x0100`),
  parameter words `LD2410_PARAM_*`, size limits `LD2410_MAX_CMD_FRAME_SIZE`,
  `LD2410_MAX_ACK_FRAME_SIZE`, `LD2410_MAX_DATA_FRAME_SIZE` (all 64) and
  `LD2410_PARSER_RAW_SIZE`.

### Kconfig options (`Kconfig`)

| Symbol | Default | Role |
| --- | --- | --- |
| `LD2410` | `y` | Enables the driver. Depends on `DT_HAS_HILINK_LD2410_ENABLED`, `SERIAL`, `SERIAL_SUPPORT_INTERRUPT`. Selects `UART_INTERRUPT_DRIVEN`, `RING_BUFFER`, `SENSOR`, and `GPIO` when any node has `out-gpios`. |
| `LD2410_RX_BUF_SIZE` | 256 (64..4096) | RX ring buffer size in bytes. |
| `LD2410_CMD_TIMEOUT_MS` | 300 (50..10000) | ACK wait per transmission. |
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
- `[ld2410.c:ld2410_data.cfg_owner]` is the thread that owns the open session.
  Every exit path that clears it must also unlock the mutex exactly once
  (`ld2410_config_end`, `ld2410_restart`). `ld2410_config_end` clears the owner
  and unlocks even when the end command fails.
- `[ld2410.c:ld2410_send_once]` must be called with `lock` held. It purges
  `ack_q` before transmitting, and treats an ACK whose command word does not
  match as a late answer and keeps waiting until the timeout.
- `[ld2410.c:ld2410_data.parser]` is used by the RX thread only; it has no lock.
- `[ld2410.c:ld2410_data.frame_lock]` (spinlock) guards `latest`, `latest_ms`,
  `have_latest`, `data_cb`, and `data_cb_user`. The user callback is invoked
  after the spinlock is released, on the RX thread
  (`[ld2410.c:ld2410_handle_report]`). The callback therefore must not send
  commands that wait for an ACK: ACKs are delivered by that same thread.
- `[ld2410.c:ld2410_uart_isr]` only moves bytes into the ring buffer, counts
  overflow in `rx_dropped`, and gives `rx_sem`. No parsing happens in interrupt
  context.
- `[ld2410.c:ld2410_data.fetched]` is written by `ld2410_sample_fetch` and read
  by `ld2410_channel_get` without a lock; fetch and get on one device are not
  synchronised against each other.
- `[ld2410.c:ld2410_data.ack_q]` holds at most 2 raw frames; further ACKs are
  dropped by the RX thread with a debug log.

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
- When a frame fails its length or footer check, the bytes consumed since the
  header are scanned again so a frame that starts inside the broken one is not
  lost (`[ld2410_protocol.c:ld2410_parser_feed]`). The replay loop relies on
  each restart beginning at least one header (4 bytes) further on to terminate.
- The frame type (ACK or data) is chosen by the header and selects the expected
  footer (`[ld2410_protocol.c:parser_header]`,
  `[ld2410_protocol.c:parser_step]`).
- Gate indices are clamped to `LD2410_MAX_GATES - 1` before indexing the
  sensitivity and energy arrays (`[ld2410_protocol.c:ld2410_parse_read_params]`,
  `[ld2410_protocol.c:ld2410_parse_data_frame]`).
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
  It runs forever. It is created before the UART callback is installed and is
  not stopped if that later step fails.
- UART: installs `ld2410_uart_isr` as the UART IRQ callback and enables RX
  interrupts (`[ld2410.c:ld2410_init]`). Commands are transmitted with blocking
  `uart_poll_out`, one byte at a time (`[ld2410.c:ld2410_send_once]`).
  `[ld2410.c:ld2410_set_host_baud_rate]` calls `uart_configure` on the bus UART.
- Blocking: a command blocks the caller for up to
  `(CONFIG_LD2410_CMD_RETRIES + 1) * CONFIG_LD2410_CMD_TIMEOUT_MS`, plus any
  time spent waiting for the device mutex (`[ld2410.c:ld2410_send_cmd]`).
- GPIO: configures `out-gpios` as an input at init. 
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
  `ld2410_protocol.c`.
- `ld2410_protocol.c` has no side effects beyond logging and writing to the
  buffers and structures passed in.

## Verification

- Run: `west twister -T modules/lib/ld2410/tests -p native_sim/native/64` (from the west workspace root when the module is imported at `modules/lib/ld2410`; in a workspace created from this repository's own `west.yml` the module is at `ld2410/`, so use `-T ld2410/tests`).
