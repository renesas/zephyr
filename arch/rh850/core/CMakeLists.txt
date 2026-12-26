# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

if(CONFIG_CPU_G4MH OR CONFIG_CPU_G4KH)
    add_subdirectory(g4x)
endif()

# Memory Protection Unit (boot-time configuration, FSP-based driver)
add_subdirectory_ifdef(CONFIG_RH850_MPU mpu)
