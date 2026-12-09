# ld2410 Public API Header (`<ld2410/ld2410.h>`)

## Overview

`ld2410.h` is the only public header of the LD2410 driver module. Applications
include it as `<ld2410/ld2410.h>`; the module root `CMakeLists.txt` adds
`include/` to the Zephyr include path (`zephyr_include_directories(include)`).

The header declares the types, constants, and functions for the HiLink LD2410,
LD2410B and LD2410C 24 GHz mmWave presence sensors, plus two `static inline`
helpers. It holds no state of its own. Every non-inline function is implemented
in `drivers/sensor/ld2410/ld2410.c`; see
[the driver contract](../../drivers/sensor/ld2410/EGM.md) for the implementation
side (UART ISR, RX thread, frame parser).

The same device also implements the Zephyr sensor API
(`sensor_sample_fetch()` / `sensor_channel_get()`); the header supplies the
driver-specific channel numbers for it.

## Interface

All entries are in `ld2410.h` unless another file is named.

### Constants

- `[ld2410.h:LD2410_MAX_GATES]` = 9 (gates 0..8); size of every per-gate array.
- `[ld2410.h:LD2410_GATE_DISTANCE_CM_75]` = 75, `[ld2410.h:LD2410_GATE_DISTANCE_CM_20]` = 20: centimetres per gate for the two resolutions.
- `[ld2410.h:LD2410_BT_DEFAULT_PASSWORD]` = `"HiLink"`.
- `[ld2410.h:LD2410_ALL_GATES]` = `0xFFFF`: gate value for `ld2410_set_gate_sensitivity()` meaning all gates.

### Enumerations

- `[ld2410.h:enum ld2410_sensor_channel]`: `LD2410_CHAN_TARGET_STATE` (= `SENSOR_CHAN_PRIV_START`), `LD2410_CHAN_MOVING_DISTANCE`, `LD2410_CHAN_MOVING_ENERGY`, `LD2410_CHAN_STATIC_DISTANCE`, `LD2410_CHAN_STATIC_ENERGY`. The driver also serves the standard `SENSOR_CHAN_PROX` and `SENSOR_CHAN_DISTANCE`.
- `[ld2410.h:enum ld2410_target_state]`: `LD2410_TARGET_NONE` 0x00, `_MOVING` 0x01, `_STATIONARY` 0x02, `_BOTH` 0x03.
- `[ld2410.h:enum ld2410_baud_rate]`: `LD2410_BAUD_9600` 0x0001 through `LD2410_BAUD_460800` 0x0008; `LD2410_BAUD_256000` (0x0007) is the factory default.
- `[ld2410.h:enum ld2410_distance_resolution]`: `LD2410_RESOLUTION_0_75M` 0x0000, `LD2410_RESOLUTION_0_20M` 0x0001.
- `[ld2410.h:enum ld2410_aux_light_mode]`: `LD2410_AUX_LIGHT_OFF` 0x00, `_BELOW` 0x01, `_ABOVE` 0x02 (LD2410B/C only).
- `[ld2410.h:enum ld2410_out_pin_polarity]`: `LD2410_OUT_LOW_DEFAULT` 0x00, `LD2410_OUT_HIGH_DEFAULT` 0x01 (LD2410B/C only).
- `[ld2410.h:enum ld2410_data_type]`: `LD2410_DATA_ENGINEERING` 0x01, `LD2410_DATA_BASIC` 0x02.

### Data types

- `[ld2410.h:struct ld2410_target_data]`: `state`, `moving_distance_cm`, `moving_energy`, `static_distance_cm`, `static_energy`, `detection_distance_cm`.
- `[ld2410.h:struct ld2410_engineering_data]`: `max_moving_gate`, `max_static_gate`, `moving_energy[LD2410_MAX_GATES]`, `static_energy[LD2410_MAX_GATES]`, `light_value`, `out_pin_state`.
- `[ld2410.h:struct ld2410_frame]`: `type`, `target`, `engineering`.
- `[ld2410.h:struct ld2410_config_params]`: `max_moving_gate`, `max_static_gate`, `moving_sensitivity[]`, `static_sensitivity[]`, `no_one_duration_s`.
- `[ld2410.h:struct ld2410_firmware_version]`: `type`, `major`, `minor`, `build`.
- `[ld2410.h:struct ld2410_mac_addr]`: `addr[6]`.
- `[ld2410.h:struct ld2410_aux_control]`: `light_mode`, `light_threshold`, `out_polarity`.
- `[ld2410.h:ld2410_data_cb_t]`: `void (*)(const struct ld2410_frame *frame, void *user_data)`.

### Functions

Reports and callback:

- `[ld2410.h:ld2410_register_callback]` `int (dev, ld2410_data_cb_t cb, void *user_data)`: set or clear (`NULL`) the per-report callback. Always returns 0.
- `[ld2410.h:ld2410_get_latest_frame]` `int (dev, struct ld2410_frame *frame)`: copy the most recent report; `-ENODATA` when none is fresh enough.

Configuration session:

- `[ld2410.h:ld2410_config_enable]` `int (dev)`: enter configuration mode; `-EALREADY` when the calling thread is already in it.
- `[ld2410.h:ld2410_config_end]` `int (dev)`: leave configuration mode; `-EPERM` when the calling thread did not enable it.
- `[ld2410.h:ld2410_configure]` `int (dev, int (*config_fn)(const struct device *, void *), void *user_data)`: enable, run `config_fn`, end. A failed enable returns its error without calling `config_fn`. The end step is skipped when `config_fn` already ended the session with `ld2410_restart()`. Otherwise returns the error of `config_fn` if it failed, else the result of the end step. `[ld2410.c:ld2410_configure]`

Sensor commands (each sends one command and waits for its ACK):

- `[ld2410.h:ld2410_set_max_gate_and_duration]` `int (dev, uint8_t max_moving_gate, uint8_t max_static_gate, uint16_t no_one_duration_s)`
- `[ld2410.h:ld2410_read_config]` `int (dev, struct ld2410_config_params *params)`
- `[ld2410.h:ld2410_engineering_mode_enable]`, `[ld2410.h:ld2410_engineering_mode_disable]` `int (dev)`
- `[ld2410.h:ld2410_set_gate_sensitivity]` `int (dev, uint16_t gate, uint8_t moving_sensitivity, uint8_t static_sensitivity)`
- `[ld2410.h:ld2410_read_firmware_version]` `int (dev, struct ld2410_firmware_version *ver)`
- `[ld2410.h:ld2410_set_baud_rate]` `int (dev, enum ld2410_baud_rate baud)`
- `[ld2410.h:ld2410_factory_reset]` `int (dev)`
- `[ld2410.h:ld2410_restart]` `int (dev)`
- `[ld2410.h:ld2410_bluetooth_set]` `int (dev, bool enable)`
- `[ld2410.h:ld2410_get_mac_address]` `int (dev, struct ld2410_mac_addr *mac)`
- `[ld2410.h:ld2410_bluetooth_authenticate]` `int (dev, const char *password)`
- `[ld2410.h:ld2410_bluetooth_set_password]` `int (dev, const char *password)`
- `[ld2410.h:ld2410_set_distance_resolution]` `int (dev, enum ld2410_distance_resolution resolution)`
- `[ld2410.h:ld2410_get_distance_resolution]` `int (dev, enum ld2410_distance_resolution *resolution)`
- `[ld2410.h:ld2410_set_aux_control]` `int (dev, const struct ld2410_aux_control *cfg)`
- `[ld2410.h:ld2410_get_aux_control]` `int (dev, struct ld2410_aux_control *cfg)`

Host side:

- `[ld2410.h:ld2410_baud_rate_to_bps]` `uint32_t (enum ld2410_baud_rate baud)`: bits per second, or 0 for an unknown selection. Pure function.
- `[ld2410.h:ld2410_set_host_baud_rate]` `int (dev, uint32_t bps)`: reconfigure the host UART; `-ENOTSUP` when `CONFIG_UART_USE_RUNTIME_CONFIGURE` is off or the UART driver has no runtime configuration (`-ENOSYS`); any other error of `uart_config_get()` / `uart_configure()` is returned unchanged (the nRF UARTE driver returns `-ENOTSUP` for 256000). `[ld2410.c:ld2410_set_host_baud_rate]`

OUT pin:

- `[ld2410.h:ld2410_out_pin_read]` `int (dev)`: 1 active, 0 inactive, `-ENOTSUP` without `out-gpios`.
- `[ld2410.h:ld2410_out_pin_set_interrupt]` `int (dev, struct gpio_callback *cb, gpio_callback_handler_t handler)`: both-edge interrupt on the OUT pin; `-ENOTSUP` without `out-gpios`.

Inline helpers (defined in the header, no device access):

- `[ld2410.h:ld2410_gate_to_cm]` `uint16_t (uint8_t gate, enum ld2410_distance_resolution resolution)`: `gate * 20` for `LD2410_RESOLUTION_0_20M`, otherwise `gate * 75`.
- `[ld2410.h:ld2410_target_state_str]` `const char *(enum ld2410_target_state state)`: `"none"`, `"moving"`, `"stationary"`, `"moving+stationary"`, or `"unknown"`.

### Common return codes of the sensor commands

- `0` success; `-ETIMEDOUT` no matching ACK after all attempts; `-EIO` the sensor answered with a failure status (documented in `ld2410.h`).
- Not documented in the header but returned by the implementation:
  - `-EINVAL` for a `NULL` output or input pointer (`[ld2410.c:ld2410_read_config]`, `ld2410_read_firmware_version`, `ld2410_get_mac_address`, `ld2410_get_distance_resolution`, `ld2410_set_aux_control`, `ld2410_get_aux_control`, `ld2410_get_latest_frame`), for a `NULL` `config_fn` (`[ld2410.c:ld2410_configure]`), for a `NULL` `cb` or `handler` (`[ld2410.c:ld2410_out_pin_set_interrupt]`), for an unknown baud selection (`[ld2410.c:ld2410_set_baud_rate]`), for a resolution other than the two enum values (`[ld2410.c:ld2410_set_distance_resolution]`), and for a password that is `NULL` or not exactly 6 characters (`[ld2410.c:ld2410_bluetooth_authenticate]`, `[ld2410.c:ld2410_bluetooth_set_password]`).
  - `-ENODATA`, `-EPROTO` or `-EINVAL` when an ACK is too short or malformed (`[ld2410_protocol.c:ld2410_parse_ack_status]`, `ld2410_parse_read_params` and the other `ld2410_parse_*` functions).
  - Errors from the GPIO or UART driver are passed through by `ld2410_out_pin_read`, `ld2410_out_pin_set_interrupt` and `ld2410_set_host_baud_rate`.

## Invariants

- **Configuration session ownership.** `ld2410_config_enable()` leaves the driver mutex locked and records the calling thread as owner; only that thread can call `ld2410_config_end()` (`-EPERM` otherwise), and a second `ld2410_config_enable()` from the owner returns `-EALREADY`. `[ld2410.c:ld2410_config_enable]`, `[ld2410.c:ld2410_config_end]`
- **Every successful `ld2410_config_enable()` must be paired with one `ld2410_config_end()` or a successful `ld2410_restart()` on the same thread.** Otherwise every command from any other thread blocks forever (`k_mutex_lock(..., K_FOREVER)`). `ld2410_config_end()` releases the session even when the sensor does not answer. `[ld2410.c:ld2410_send_cmd]`, `[ld2410.c:ld2410_config_end]`
- **Do not call `ld2410_config_end()` after a successful `ld2410_restart()`.** A successful restart from the owning thread clears the owner and unlocks the mutex; a later `ld2410_config_end()` returns `-EPERM`. A failed restart leaves the session open. `ld2410_configure()` handles both cases. `[ld2410.c:ld2410_restart]`, `[ld2410.c:ld2410_configure]`
- **The driver does not check that the sensor is in configuration mode.** Commands other than enable/end are sent as they are, from any thread; the header requires `ld2410_config_enable()` first and the sensor is what rejects or ignores a command sent outside it. `[ld2410.h:ld2410_config_enable]`, `[ld2410.c:ld2410_status_cmd]`
- **Argument ranges checked before anything is sent:** max gates 2..8 (`[ld2410.c:ld2410_set_max_gate_and_duration]`); gate 0..8 or `LD2410_ALL_GATES`, sensitivities 0..100 (`[ld2410.c:ld2410_set_gate_sensitivity]`); passwords exactly 6 characters.
- **The data callback runs on the driver RX thread, which is the thread that delivers ACKs.** It must be short and must not send commands: a command sent from it cannot receive its ACK and times out. The `frame` pointer is valid only during the call. `[ld2410.h:ld2410_register_callback]`, `[ld2410.c:ld2410_handle_report]`, `[ld2410.c:ld2410_rx_thread_fn]`
- **`ld2410_frame.engineering` is valid only when `type == LD2410_DATA_ENGINEERING`.** `[ld2410.h:struct ld2410_frame]`
- **Report freshness.** `ld2410_get_latest_frame()` and `sensor_sample_fetch()` return `-ENODATA` when no report arrived within `CONFIG_LD2410_REPORT_TIMEOUT_MS` (default 2000). The sensor sends no reports while in configuration mode. `[ld2410.c:ld2410_get_latest_frame]`, `[ld2410.c:ld2410_sample_fetch]`
- **Enum values are wire values.** `ld2410_baud_rate`, `ld2410_distance_resolution`, `ld2410_aux_light_mode`, `ld2410_out_pin_polarity`, `ld2410_target_state` and `ld2410_data_type` are written to or read from protocol frames unchanged; do not renumber them. `ld2410_baud_rate` is also the index of the lookup table in `[ld2410.c:ld2410_baud_rate_to_bps]`.
- **`LD2410_MAX_GATES` sizes the arrays of `ld2410_engineering_data` and `ld2410_config_params`** and is the bound of the gate checks in the driver.
- **Firmware version fields are hex-coded** (V2.44.25070917 is major 0x02, minor 0x44, build 0x25070917); print with `"V%x.%02x.%08x"`. `[ld2410.h:struct ld2410_firmware_version]`
- **Sensor channel units.** Distance channels are metres (`val1` metres, `val2` millionths, converted from centimetres); `SENSOR_CHAN_PROX` is 0 or 1; energy and state channels use `val1` only; any other channel returns `-ENOTSUP`. `[ld2410.c:ld2410_channel_get]`
- **`ld2410_gate_to_cm()` does not range-check `gate`.** `[ld2410.h:ld2410_gate_to_cm]`
- **The `gpio_callback` passed to `ld2410_out_pin_set_interrupt()` must stay allocated** for as long as the interrupt is in use; the driver stores the pointer in the GPIO callback list. `[ld2410.c:ld2410_out_pin_set_interrupt]`
- **`ld2410_bluetooth_authenticate()` normally returns `-ETIMEDOUT` on a serial connection**, because the sensor sends that ACK over Bluetooth only; its ACK status is not checked. `[ld2410.h:ld2410_bluetooth_authenticate]`, `[ld2410.c:ld2410_bluetooth_authenticate]`
- **Deferred settings.** `ld2410_set_baud_rate`, `ld2410_factory_reset`, `ld2410_bluetooth_set` and `ld2410_set_distance_resolution` take effect after the module restarts; after a baud change the host UART must be switched to the same rate. Engineering mode is lost on power cycle. `[ld2410.h:ld2410_set_baud_rate]`, `[ld2410.h:ld2410_engineering_mode_enable]`
- **The header is C++-safe** (`extern "C"` guard) and includes only `zephyr/device.h`, `zephyr/drivers/gpio.h` and `zephyr/drivers/sensor.h`.

## Side Effects

The header itself has none: it contains declarations and two pure inline functions. The functions it declares have these effects, implemented in `drivers/sensor/ld2410/ld2410.c`:

- **UART transmit and blocking wait.** Every sensor command writes a command frame with `uart_poll_out()` and blocks the caller for up to `CONFIG_LD2410_CMD_TIMEOUT_MS` (default 300) per attempt, with `CONFIG_LD2410_CMD_RETRIES` (default 2) extra attempts. Pending ACKs are purged before each attempt. `[ld2410.c:ld2410_send_once]`, `[ld2410.c:ld2410_send_cmd]`
- **Mutex.** Every command takes the per-device mutex with no timeout. `ld2410_config_enable()` keeps it locked until `ld2410_config_end()` or a successful `ld2410_restart()`. `ld2410_set_host_baud_rate()` takes the same mutex. `[ld2410.c:ld2410_send_cmd]`, `[ld2410.c:ld2410_set_host_baud_rate]`
- **Sensor state.** Configuration commands change settings stored in the sensor (gates, sensitivities, baud rate, resolution, Bluetooth enable and password, auxiliary control); `ld2410_factory_reset()` restores defaults; `ld2410_restart()` reboots the module, which then needs about a second before it reports again. `ld2410_config_enable()` stops the report stream until the session ends.
- **Host UART reconfiguration.** `ld2410_set_host_baud_rate()` calls `uart_config_get()` and `uart_configure()` on the bus the sensor is attached to. `[ld2410.c:ld2410_set_host_baud_rate]`
- **GPIO.** `ld2410_out_pin_set_interrupt()` initialises the caller's `gpio_callback`, adds it to the OUT pin port and enables a both-edge interrupt; on failure to enable the interrupt it removes the callback again. `ld2410_out_pin_read()` reads the pin. `[ld2410.c:ld2410_out_pin_set_interrupt]`, `[ld2410.c:ld2410_out_pin_read]`
- **Driver state.** `ld2410_register_callback()` replaces the stored callback and context under a spinlock; `ld2410_get_latest_frame()` reads the stored report under the same spinlock. `[ld2410.c:ld2410_register_callback]`, `[ld2410.c:ld2410_get_latest_frame]`
- **Callback execution.** A registered callback is invoked on the RX thread for every report, about 10 times per second. `[ld2410.c:ld2410_handle_report]`
- **Logging.** A command without an ACK logs an error (`Timeout waiting for ACK`); OUT pin setup failures log an error. `[ld2410.c:ld2410_send_cmd]`, `[ld2410.c:ld2410_out_pin_set_interrupt]`

## Verification

- Run: `west twister -T modules/lib/ld2410/tests -p native_sim/native/64` (from the west workspace root when the module is imported at `modules/lib/ld2410`; in a workspace created from this repository's own `west.yml` the module is at `ld2410/`, so use `-T ld2410/tests`).
