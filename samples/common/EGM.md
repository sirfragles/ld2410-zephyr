# samples/common

## Overview

Code shared by all three samples. It holds one file, `uf2_reset.c`, a XIAO BLE
convenience: sending the character `b` on the console restarts the board into
its UF2 bootloader, so new firmware can be copied without double-clicking
RESET. The file is not a library: each sample's `CMakeLists.txt` adds it to the
`app` target with `target_sources_ifdef(CONFIG_BOARD_XIAO_BLE ...)`.

## Interface

- No functions or variables are exported for other files to call.
- `uf2_reset_tid` [uf2_reset.c:K_THREAD_DEFINE] - thread defined at build
  time: stack 1024 bytes, priority 10, no start delay, entry
  `uf2_reset_thread` (static). Linking the file into an application is enough
  to start it.
- Console command: the byte `b` received on the `zephyr,console` UART
  triggers the restart [uf2_reset.c:uf2_reset_thread].
- `DFU_MAGIC_UF2_RESET` = `0x57` [uf2_reset.c:DFU_MAGIC_UF2_RESET] -
  file-local value the Adafruit UF2 bootloader looks for in GPREGRET after a
  reset.

## Invariants

- Built only when `CONFIG_BOARD_XIAO_BLE` is set
  [../basic/CMakeLists.txt:target_sources_ifdef,
  ../diagnostics/CMakeLists.txt:target_sources_ifdef,
  ../sensor_api/CMakeLists.txt:target_sources_ifdef]. The code includes
  `hal/nrf_power.h` and calls the nRF HAL function `nrf_power_gpregret_set`
  directly [uf2_reset.c:uf2_reset_thread].
- Needs `CONFIG_REBOOT=y` for `sys_reboot`; each sample sets it in
  `boards/xiao_ble.conf` [../basic/boards/xiao_ble.conf:CONFIG_REBOOT].
- The devicetree must have a `zephyr,console` chosen node
  [uf2_reset.c:uf2_reset_thread].
- GPREGRET register 0 is written before `sys_reboot(SYS_REBOOT_COLD)`; the
  order must not change, or the bootloader starts the application again
  [uf2_reset.c:uf2_reset_thread].
- The thread polls with `uart_poll_in` and sleeps 100 ms when no byte is
  waiting [uf2_reset.c:uf2_reset_thread].

## Side Effects

- Reads and discards every byte received on the console UART. An application
  that also reads console input (for example a shell) competes with this
  thread for bytes [uf2_reset.c:uf2_reset_thread].
- On `b`: prints `Restarting into UF2 bootloader`, waits 100 ms, writes
  `0x57` to the nRF POWER GPREGRET register, and cold-reboots the board
  [uf2_reset.c:uf2_reset_thread].
- Uses one extra thread with a 1024-byte stack in every xiao_ble build
  [uf2_reset.c:K_THREAD_DEFINE].

## Verification

- Run: `west build -b xiao_ble modules/lib/ld2410/samples/basic` (from the
  west workspace root). This path holds only when another manifest imports the
  module at `modules/lib/ld2410`; in a workspace created from this
  repository's own `west.yml` the module is at `ld2410/`, so the path is
  `ld2410/samples/basic` [../../west.yml:self]. This directory has no build of
  its own; building any of the three samples for `xiao_ble` compiles the file.
