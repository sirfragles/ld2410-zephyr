# samples

## Overview

Three Zephyr applications that use the LD2410 driver, plus one shared source
file. Each sample is a separate application with its own `CMakeLists.txt`,
`prj.conf`, `sample.yaml` and `boards/xiao_ble` overlay; all three target the
`xiao_ble` board only and are build-only in twister. They call the public API
in `include/ld2410/ld2410.h` at the repository root and do not depend on each
other. The three `boards/xiao_ble.overlay` files are identical.

## Subdirectories & Boundaries

- basic: [./basic/EGM.md](./basic/EGM.md) - native driver API: one
  configuration session at start-up, then a logged presence report per
  second from a data callback.
- diagnostics: [./diagnostics/EGM.md](./diagnostics/EGM.md) - repeating
  hardware check with PASS / FAIL output; searches for the sensor's baud
  rate and can change it through `CONFIG_DIAG_SET_SENSOR_BAUD`.
- sensor_api: [./sensor_api/EGM.md](./sensor_api/EGM.md) - generic Zephyr
  sensor API only (`sensor_sample_fetch`, `sensor_channel_get`).
- common: [./common/EGM.md](./common/EGM.md) - `uf2_reset.c`, a thread that
  restarts a XIAO BLE into its UF2 bootloader when `b` is received on the
  console; compiled into every sample when `CONFIG_BOARD_XIAO_BLE` is set.

## Verification

- Run: `west build -b xiao_ble modules/lib/ld2410/samples/<name>` (from the
  west workspace root), with `<name>` one of `basic`, `diagnostics`,
  `sensor_api`. This path holds only when another manifest imports the module
  at `modules/lib/ld2410`; in a workspace created from this repository's own
  `west.yml` the module is at `ld2410/`, so the path is
  `ld2410/samples/<name>` [../west.yml:self].
