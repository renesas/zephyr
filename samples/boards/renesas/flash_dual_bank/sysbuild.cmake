# Copyright (c) 2026 Renesas Electronics Corporation
# SPDX-License-Identifier: Apache-2.0

# The MCUboot image needs the same devicetree and Kconfig changes as the application: apply the
# dual bank snippet to it.
set(mcuboot_SNIPPET renesas-ra-dual-bank CACHE STRING "Snippets for the MCUboot image" FORCE)

# MCUboot calls boot_image_jump_hook() right before it jumps to the selected image. The hook in
# mcuboot_hook swaps the banks when the selected image is in the upper bank.
set(mcuboot_EXTRA_ZEPHYR_MODULES ${CMAKE_CURRENT_LIST_DIR}/mcuboot_hook
    CACHE STRING "Extra Zephyr modules for the MCUboot image" FORCE)
