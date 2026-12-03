# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(renesas_rcar_scu.c)
zephyr_library_sources_ifdef(CONFIG_AUDIO_SCU_RENESAS_RCAR_SHELL rcar_scu_shell.c)

# Users of the SCU API, such as the R-Car SSI driver, include renesas_rcar_scu.h
zephyr_include_directories(.)
