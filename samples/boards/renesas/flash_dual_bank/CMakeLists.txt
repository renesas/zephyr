# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(flash_dual_bank)

if(NOT DEFINED SYSBUILD)
  message(FATAL_ERROR "This sample must be built with sysbuild (west build --sysbuild).")
endif()

target_sources(app PRIVATE src/main.c)
