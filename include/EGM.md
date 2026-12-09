# include

## Overview

Public include root of the LD2410 Zephyr module. The module root
`CMakeLists.txt` adds this directory to the Zephyr include path
(`zephyr_include_directories(include)`), so applications reach the driver API
as `<ld2410/ld2410.h>`. The directory holds no source files of its own.

## Subdirectories & Boundaries

- ld2410: [./ld2410/EGM.md](./ld2410/EGM.md) - Public API header `ld2410.h` of the LD2410 mmWave presence sensor driver: types, wire-value enums, sensor channels, the configuration session and command functions, host UART and OUT pin helpers.
