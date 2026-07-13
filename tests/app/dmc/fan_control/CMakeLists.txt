# Copyright (c) 2026 Tenstorrent AI ULC
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(dmc_fan_control)

set(DMC_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../../app/dmc/src)

target_sources(app PRIVATE
  src/main.c
  ${DMC_SRC_DIR}/fan_control.c
)
target_include_directories(app PRIVATE ${DMC_SRC_DIR})
