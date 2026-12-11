# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

# Default OCD authentication ID (32 bytes of 0xFF)
set(RH850_U2_OCD_ID FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF)

board_runner_args(rfp "--device=RH850/U2x"
  "--tool=e2"
  "--interface=csi"
  "--erase"
   "--tool-opt=-auth id ${RH850_U2_OCD_ID} -osc 40")

include(${ZEPHYR_BASE}/boards/common/rfp.board.cmake)
