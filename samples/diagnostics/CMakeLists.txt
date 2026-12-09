# Copyright (c) 2024 Matthew Macdonald-Wallace
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ld2410_diagnostics_sample)

target_sources(app PRIVATE src/main.c)
target_sources_ifdef(CONFIG_BOARD_XIAO_BLE app PRIVATE ../common/uf2_reset.c)
