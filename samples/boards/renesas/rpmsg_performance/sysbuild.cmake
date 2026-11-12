# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

if(SB_CONFIG_RPMSG_PERFORMANCE_KERNELSPACE_IMAGE AND
   NOT TARGET rpmsg_performance_kernelspace)
  set(rpmsg_performance_kernelspace_FILE_SUFFIX kernelspace CACHE STRING
      "File suffix for the R-Car kernel-space OpenAMP image")

  ExternalZephyrProject_Add(
    APPLICATION rpmsg_performance_kernelspace
    SOURCE_DIR ${APP_DIR}
    BUILD_ONLY TRUE
  )
endif()
