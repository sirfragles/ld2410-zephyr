# Copyright (c) 2024 Matthew Macdonald-Wallace
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(
  ld2410.c
  ld2410_protocol.c
)
zephyr_library_sources_ifdef(CONFIG_LD2410_TRIGGER ld2410_trigger.c)
