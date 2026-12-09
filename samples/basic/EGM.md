# samples/basic

## Overview

Zephyr application `ld2410_basic_sample`: the smallest use of the driver's
native API. It reads the firmware version and stored settings once, then logs
one presence report per second. The hand-written `README.md` in this
directory has wiring and usage notes.

Build files in this directory:

- `CMakeLists.txt` - builds `src/main.c`; adds `../common/uf2_reset.c` only
  when `CONFIG_BOARD_XIAO_BLE` is set.
- `prj.conf` - `CONFIG_LOG=y`. The driver itself is enabled by its devicetree
  node, not by a Kconfig line here.
- `sample.yaml` - twister test `sample.ld2410.basic`: `build_only: true`,
  platform `xiao_ble`.
- `boards/xiao_ble.conf` - `CONFIG_REBOOT=y`, needed by the `b` console
  command in `../common/uf2_reset.c`.
- `boards/xiao_ble.overlay` - enables `uart1` as `nordic,nrf-uarte` at
  `current-speed = <9600>` with TX on P0.29 (D3) and RX on P0.28 (D2, pull-up),
  and adds the child node `ld2410` (`compatible = "hilink,ld2410"`) with
  `out-gpios` on XIAO D10, active high with pull-down. The overlay is
  identical in all three samples. `current-speed` must match the rate stored
  in the sensor; the sensor's factory default of 256000 cannot be selected in
  the Zephyr nRF UART driver.

## Subdirectories & Boundaries

- src: [./src/EGM.md](./src/EGM.md) - `main.c`: one configuration session at
  start-up, a data callback that hands frames to `main`, and a log line per
  second.
- common (sibling): [../common/EGM.md](../common/EGM.md) - UF2 bootloader
  restart thread compiled into this sample on `xiao_ble`.

## Verification

- Run: `west build -b xiao_ble modules/lib/ld2410/samples/basic` (from the
  west workspace root).
