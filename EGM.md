# ld2410-zephyr Blueprint

## System Overview

Out-of-tree Zephyr RTOS module with a driver for the HiLink LD2410 / LD2410B /
LD2410C 24 GHz mmWave presence sensors. The sensor is a devicetree child of a
UART (`compatible = "hilink,ld2410"`).

Data path inside the driver: UART RX interrupt -> ring buffer -> RX thread ->
frame parser -> either the ACK queue (answers to commands) or the latest-report
slot plus the user callback. Applications read reports through the Zephyr
sensor API or the driver's callback API, and change sensor settings inside a
configuration session.

The repository root holds no source files. It holds the module glue:

- `zephyr/module.yml`: module name `ld2410`, CMake and Kconfig entry points,
  `dts_root`, sample and test roots.
- `CMakeLists.txt`: adds `drivers/sensor/ld2410` when `CONFIG_LD2410` is set and
  puts `include/` on the include path.
- `Kconfig`: sources `drivers/sensor/ld2410/Kconfig`.
- `west.yml`: pins Zephyr v4.4.2.
- `dts/bindings/sensor/hilink,ld2410.yaml`: devicetree binding (UART device,
  optional `out-gpios`); `dts/bindings/vendor-prefixes.txt`: prefix `hilink`.
- `tests/protocol`, `tests/driver`: ztest suites for `native_sim`; the sensor
  sits on an emulated UART (`zephyr,uart-emul`). Test directories have no
  contract files.

## Subdirectories & System Boundaries

- drivers: [./drivers/EGM.md](./drivers/EGM.md) - driver sources in Zephyr
  layout; the only device is
  [./drivers/sensor/ld2410/EGM.md](./drivers/sensor/ld2410/EGM.md) (device
  instance, UART ISR, RX thread, command/ACK exchange, sensor API, and the
  driver-private wire protocol).
- include: [./include/EGM.md](./include/EGM.md) - public include root; the API
  is [./include/ld2410/EGM.md](./include/ld2410/EGM.md) (`<ld2410/ld2410.h>`).
- samples: [./samples/EGM.md](./samples/EGM.md) - three independent
  applications (`basic`, `sensor_api`, `diagnostics`) and a shared XIAO BLE
  bootloader-restart helper (`common`).

## Global Invariants

- The driver is built only when the devicetree has an enabled `hilink,ld2410`
  node [drivers/sensor/ld2410/Kconfig:LD2410]. The compatible string must match
  in the binding, the Kconfig symbol and
  [drivers/sensor/ld2410/ld2410.c:DT_DRV_COMPAT].
- Applications include only `<ld2410/ld2410.h>`. `ld2410_protocol.h` is private
  to the driver; `tests/protocol` reaches it through an explicit include path.
- Enum values in the public header are protocol wire values and must not be
  renumbered [include/ld2410/ld2410.h:enum ld2410_baud_rate].
- `current-speed` of the parent UART must equal the baud rate stored in the
  sensor; the driver does not detect a mismatch.
- A configuration session belongs to the thread that called
  `ld2410_config_enable()`; other threads' commands wait until that thread ends
  it [drivers/sensor/ld2410/ld2410.c:ld2410_config_enable].
- The report callback runs on the driver's RX thread, which also delivers ACKs:
  it must not send commands [drivers/sensor/ld2410/ld2410.c:ld2410_handle_report].
- The driver uses `DEVICE_API(sensor, ...)`, so it needs Zephyr 4.0 or later
  [drivers/sensor/ld2410/ld2410.c:ld2410_sensor_api].

## Global Side Effects

- One RX thread per sensor instance, a UART RX interrupt callback on the bus
  UART, and an optional GPIO input for the OUT pin
  [drivers/sensor/ld2410/ld2410.c:ld2410_init].
- Setter commands, factory reset and restart change state stored in the sensor
  itself, which survives a power cycle of the host.
- `ld2410_set_host_baud_rate()` reconfigures the host UART at run time
  [drivers/sensor/ld2410/ld2410.c:ld2410_set_host_baud_rate].
- The `diagnostics` sample built with a non-zero `CONFIG_DIAG_SET_SENSOR_BAUD`
  changes the baud rate stored in the sensor
  [samples/diagnostics/Kconfig:DIAG_SET_SENSOR_BAUD].

## System Verification

- Run: `west twister -T modules/lib/ld2410/tests -p native_sim/native/64`
  (from the west workspace root; add
  `--extra-args ZEPHYR_EXTRA_MODULES=<path>` when the module is not in the
  manifest).
- The paths above assume the module is imported at `modules/lib/ld2410`. In a
  workspace created from this repository's own `west.yml` the module is at
  `ld2410/`; replace the prefix. The same applies to the commands in the child
  contracts.
- Build the samples: `west build -b xiao_ble modules/lib/ld2410/samples/<name>`.
