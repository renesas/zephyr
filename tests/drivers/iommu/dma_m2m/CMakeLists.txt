# SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(smmu_dma_m2m)

target_sources(app PRIVATE src/main.c)
target_sources_ifdef(CONFIG_X5H_SMMU_M2M_DIRECT app PRIVATE
  src/rcar_smmu_m2m_port.c
  src/rcar_smmu_m2m_direct.c
)
