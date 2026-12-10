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
  optional `out-gpios` and optional settings: `max-moving-gate`,
  `max-static-gate`, `no-one-duration`, `moving-sensitivity`,
  `static-sensitivity`, `distance-resolution-cm`, `engineering-mode`); `dts/bindings/vendor-prefixes.txt`: prefix `hilink`.
- `tests/protocol`, `tests/driver`: ztest suites for `native_sim`; the sensor
  sits on an emulated UART (`zephyr,uart-emul`). Test directories have no
  contract files.
- `.github/workflows/`: three GitHub Actions workflows.
  - `build.yml` (workflow name `CI`) runs on a push or pull request to `main`
    and on manual dispatch. Job `build` builds the samples `basic`,
    `sensor_api` and `diagnostics` for `xiao_ble` and uploads the `zephyr.uf2`
    files; job `test` builds `tests/protocol` and `tests/driver` for
    `native_sim/native/64` and runs each `zephyr.exe`
    [.github/workflows/build.yml:build, .github/workflows/build.yml:test].
  - `integration.yml` has the same triggers. It writes a `user-app/west.yml`
    that imports this module at `modules/lib/ld2410` from the checked-out
    commit, then builds `samples/basic` for `xiao_ble` from that path
    [.github/workflows/integration.yml:integration].
  - `release.yml` runs on a pushed tag that matches `v*`. Job `test` runs
    `west twister -T ld2410/tests -p native_sim`; job `build-firmware` builds
    `samples/basic` for `xiao_ble` and renames `zephyr.hex`; job
    `create-release` needs both and publishes a GitHub release with the
    `.hex` file, marked as a prerelease when the tag name contains `-rc`,
    `-beta` or `-alpha` [.github/workflows/release.yml:create-release].
- `README.md`: hand-written user documentation (installation, quick start,
  samples, baud rate, Kconfig options, API reference, running the tests).
- `CHANGELOG.md`: one section, `Unreleased`, with the lists `Fixed`,
  `Changed (breaking)` and `Added`.
- `LICENSE`: text of the Apache License, Version 2.0.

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
- dts: no contract file. Holds `bindings/sensor/hilink,ld2410.yaml` and
  `bindings/vendor-prefixes.txt`; found by the build through `dts_root`
  [zephyr/module.yml:dts_root].
- tests: no contract file. Holds the applications `protocol` and `driver`,
  each with `CMakeLists.txt`, `prj.conf`, `app.overlay`, `testcase.yaml` and
  `src/main.c`; registered as the module's test root
  [zephyr/module.yml:tests].
- zephyr: no contract file. Holds only `module.yml`
  [zephyr/module.yml:name].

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
- The driver declares its sensor API with `DEVICE_API(sensor, ...)`
  [drivers/sensor/ld2410/ld2410.c:ld2410_sensor_api]. `west.yml` pins Zephyr
  v4.4.2 [west.yml:revision], the version `CHANGELOG.md` names as tested
  [CHANGELOG.md:Unreleased]. This repository builds against no other Zephyr
  version.

## Global Side Effects

- One RX thread per sensor instance, a UART RX interrupt callback on the bus
  UART, and an optional GPIO input for the OUT pin
  [drivers/sensor/ld2410/ld2410.c:ld2410_init].
- Setter commands change settings held in the sensor, not in the host. The
  public header states how long they last for two of them: the distance
  resolution persists across power cycles
  [include/ld2410/ld2410.h:ld2410_set_distance_resolution], and engineering
  mode is lost on a power cycle of the sensor
  [include/ld2410/ld2410.h:ld2410_engineering_mode_enable].
- `ld2410_factory_reset()` restores the sensor's configuration to factory
  defaults; this takes effect after a restart of the sensor
  [include/ld2410/ld2410.h:ld2410_factory_reset].
- `ld2410_restart()` stores nothing. It sends the restart command and, on
  success, ends the calling thread's configuration session
  [drivers/sensor/ld2410/ld2410.c:ld2410_restart].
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
- Build the samples: `west build -b xiao_ble modules/lib/ld2410/samples/<name>`
  (from the west workspace root).
- Both commands assume that another manifest imports the module at
  `modules/lib/ld2410`. In a workspace created from this repository's own
  `west.yml` the module is at `ld2410/` [west.yml:self]; use
  `ld2410/tests` and `ld2410/samples/<name>` there, as
  `.github/workflows/build.yml` does [.github/workflows/build.yml:build].
