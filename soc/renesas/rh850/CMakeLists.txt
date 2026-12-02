# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories(include)

add_subdirectory(common)
add_subdirectory(${CONFIG_SOC_SERIES})
