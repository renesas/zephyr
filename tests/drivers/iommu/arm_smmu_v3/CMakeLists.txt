# SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(arm_smmu_v3_mock)

set(smmu_driver ${ZEPHYR_BASE}/drivers/iommu)

target_include_directories(app PRIVATE ${smmu_driver})
target_compile_definitions(app PRIVATE
  CONFIG_ARM_SMMU_V3_EVTQ_LOG2=5
  CONFIG_ARM_SMMU_V3_EVTQ_POLL_MS=2
  CONFIG_ARM_SMMU_V3_MAX_DOMAINS=4
  CONFIG_ARM_SMMU_V3_MAX_MAPPINGS=16
  CONFIG_ARM_SMMU_V3_MAX_STREAMS=16
  CONFIG_ARM_SMMU_V3_POLL_ATTEMPTS=4
  CONFIG_ARM_SMMU_V3_POOL_PAGES=32
)
target_sources(app PRIVATE
  src/main.c
  src/platform.c
  ${smmu_driver}/arm_smmu_v3_pt.c
)
