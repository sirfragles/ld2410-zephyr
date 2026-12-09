# drivers

## Overview

Driver sources of the out-of-tree LD2410 Zephyr module, laid out like the
Zephyr tree (`drivers/<class>/<device>`). It holds no source or build files of
its own. The only driver class present is `sensor`.

## Subdirectories & Boundaries

- sensor: [./sensor/EGM.md](./sensor/EGM.md) - Sensor drivers; contains the
  HiLink LD2410 mmWave presence sensor driver
  ([./sensor/ld2410/EGM.md](./sensor/ld2410/EGM.md)).
