# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

if(CONFIG_ARM_SMMU_V3)
  zephyr_library()
  zephyr_library_sources(arm_smmu_v3.c arm_smmu_v3_pt.c)
endif()
