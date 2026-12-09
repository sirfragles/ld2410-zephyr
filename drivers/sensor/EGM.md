# sensor

## Overview

Groups the module's Zephyr sensor drivers. It holds no source or build files of
its own; the module root `CMakeLists.txt` and `Kconfig` reference
`drivers/sensor/ld2410` directly. The only driver is the HiLink LD2410 mmWave
presence sensor.

## Subdirectories & Boundaries

- ld2410: [./ld2410/EGM.md](./ld2410/EGM.md) - HiLink LD2410 / LD2410B /
  LD2410C driver: UART interrupt reception, RX thread, command and ACK
  exchange, configuration session, OUT pin access, the Zephyr sensor API, and
  the driver-private wire protocol (frame builder, parser, decoders).
