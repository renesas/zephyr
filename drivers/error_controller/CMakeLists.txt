# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

zephyr_syscall_header(${ZEPHYR_BASE}/include/zephyr/drivers/error_controller.h)

zephyr_library()

zephyr_library_sources_ifdef(CONFIG_USERSPACE error_controller_handlers.c)
