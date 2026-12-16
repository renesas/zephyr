# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(ra_dual_bank_hook.c)
zephyr_library_link_libraries(MCUBOOT_BOOTUTIL)
