# samples/diagnostics

## Overview

Zephyr application `ld2410_diagnostics_sample`: a repeating hardware check
that exercises nearly the whole driver API against a real sensor and prints a
PASS or FAIL line per check. The hand-written `README.md` in this directory
has usage notes.

Build files in this directory:

- `CMakeLists.txt` - builds `src/main.c`; adds `../common/uf2_reset.c` only
  when `CONFIG_BOARD_XIAO_BLE` is set.
- `Kconfig` - defines `CONFIG_DIAG_SET_SENSOR_BAUD` (int, default 0), then
  sources `Kconfig.zephyr`. When the value is not zero and differs from the
  rate the sensor is found at, the sample tells the sensor to use that rate
  and restarts it. Only if that step succeeded does it switch the host UART;
  if it failed, the host UART stays at the rate found
  [src/main.c:change_sensor_baud]. The rate is stored in the sensor, so
  `current-speed` in the devicetree must be updated afterwards
  [Kconfig:DIAG_SET_SENSOR_BAUD].
- `prj.conf` - `CONFIG_LOG=y`, `CONFIG_LOG_BUFFER_SIZE=4096`,
  `CONFIG_MAIN_STACK_SIZE=4096`, and `CONFIG_UART_USE_RUNTIME_CONFIGURE=y`
  (lets the sample search for the sensor's baud rate).
- `sample.yaml` - twister test `sample.ld2410.diagnostics`:
  `build_only: true`, platform `xiao_ble`.
- `boards/xiao_ble.conf` - `CONFIG_REBOOT=y`, needed by the `b` console
  command in `../common/uf2_reset.c`.
- `boards/xiao_ble.overlay` - same overlay as the other samples: `uart1` at
  9600 baud on P0.29 (TX) and P0.28 (RX), child node `ld2410`
  (`compatible = "hilink,ld2410"`), `out-gpios` on XIAO D10.

## Subdirectories & Boundaries

- src: [./src/EGM.md](./src/EGM.md) - `main.c`: baud-rate search, read
  commands, write-back of unchanged settings, engineering-mode check, and a
  50-session stress loop; cycles follow each other with a 5 s sleep between
  them.
- common (sibling): [../common/EGM.md](../common/EGM.md) - UF2 bootloader
  restart thread compiled into this sample on `xiao_ble`.

## Verification

- Run: `west build -b xiao_ble modules/lib/ld2410/samples/diagnostics` (from
  the west workspace root). This path holds only when another manifest imports
  the module at `modules/lib/ld2410`; in a workspace created from this
  repository's own `west.yml` the module is at `ld2410/`, so the path is
  `ld2410/samples/diagnostics` [../../west.yml:self].
