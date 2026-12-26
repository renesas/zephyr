# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0
#
# RH850 MPU module
#
#   rh850_mpu.c       driver (Renesas FSP HAL, bsp_mpu.h)
#   mpu_regions.c     fixed SoC region table, common to every U2x
#   rh850_core_mpu.c  stack guard policy (CONFIG_MPU_STACK_GUARD)
#
# Built when CONFIG_RH850_MPU=y (add_subdirectory_ifdef in core/CMakeLists.txt).

zephyr_library()

# <mpu/rh850_mpu.h>
zephyr_library_include_directories(${ZEPHYR_BASE}/arch/rh850/include)

# Renesas FSP BSP MPU API (bsp_mpu.h).
# Harmless if the hal_renesas module already exports this directory.
if(DEFINED ZEPHYR_HAL_RENESAS_MODULE_DIR)
  set(RH850_FSP_BSP_MCU_ALL_DIR
    ${ZEPHYR_HAL_RENESAS_MODULE_DIR}/drivers/rh850/fsp/src/bsp/mcu/all)
  if(EXISTS ${RH850_FSP_BSP_MCU_ALL_DIR})
    zephyr_library_include_directories(${RH850_FSP_BSP_MCU_ALL_DIR})
  endif()
endif()

zephyr_library_sources(
  rh850_mpu.c
  mpu_regions.c
)
zephyr_library_sources_ifdef(CONFIG_MPU_STACK_GUARD rh850_core_mpu.c)
