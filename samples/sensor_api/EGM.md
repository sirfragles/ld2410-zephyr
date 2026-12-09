# samples/sensor_api

## Overview

Zephyr application `ld2410_sensor_api_sample`: reads the sensor through the
generic Zephyr sensor API only, with no driver-specific calls apart from two
channel identifiers and a state-to-string helper. The hand-written
`README.md` in this directory has usage notes.

Build files in this directory:

- `CMakeLists.txt` - builds `src/main.c`; adds `../common/uf2_reset.c` only
  when `CONFIG_BOARD_XIAO_BLE` is set.
- `prj.conf` - `CONFIG_LOG=y` and `CONFIG_CBPRINTF_FP_SUPPORT=y` (the sample
  prints the distance with `%.2f`).
- `sample.yaml` - twister test `sample.ld2410.sensor_api`:
  `build_only: true`, platform `xiao_ble`.
- `boards/xiao_ble.conf` - `CONFIG_REBOOT=y`, needed by the `b` console
  command in `../common/uf2_reset.c`.
- `boards/xiao_ble.overlay` - same overlay as the other samples: `uart1` at
  9600 baud on P0.29 (TX) and P0.28 (RX), child node `ld2410`
  (`compatible = "hilink,ld2410"`), `out-gpios` on XIAO D10.

## Subdirectories & Boundaries

- src: [./src/EGM.md](./src/EGM.md) - `main.c`: `sensor_sample_fetch` and
  four `sensor_channel_get` calls once per second, printed with `printk`.
- common (sibling): [../common/EGM.md](../common/EGM.md) - UF2 bootloader
  restart thread compiled into this sample on `xiao_ble`.

## Verification

- Run: `west build -b xiao_ble modules/lib/ld2410/samples/sensor_api` (from
  the west workspace root). This path holds only when another manifest imports
  the module at `modules/lib/ld2410`; in a workspace created from this
  repository's own `west.yml` the module is at `ld2410/`, so the path is
  `ld2410/samples/sensor_api` [../../west.yml:self].
