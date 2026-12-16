/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * MCUboot boot_image_jump_hook() for the Renesas RA code flash dual bank mode.
 *
 * MCUboot runs in Direct XIP mode: it validates the images in both slots, selects the valid
 * image with the highest version and then jumps to it. All the images are linked for
 * slot0_partition (lower address window), so an image in slot1_partition (upper address window)
 * can not run from where it is. When the selected image is in slot1_partition the hook swaps
 * the code flash banks and resets the MCU. After the reset the bank that holds the image is
 * mapped to the lower address window, where the MCUboot copy of that bank selects it as the
 * image in slot0_partition.
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/flash/ra_flash_api_extensions.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/reboot.h>

#include "bootutil/bootutil.h"
#include "bootutil/bootutil_log.h"
#include "bootutil/fault_injection_hardening.h"

BOOT_LOG_MODULE_DECLARE(mcuboot);

#define SLOT0_MTD DT_MTD_FROM_FIXED_PARTITION(DT_NODELABEL(slot0_partition))
#define SLOT1_MTD DT_MTD_FROM_FIXED_PARTITION(DT_NODELABEL(slot1_partition))

/*
 * MCUboot numbers the flash devices of the slots in order, the device of slot0_partition is 0
 * and the device of slot1_partition is 1 if it is a different device. This is how the hook finds
 * out that the selected image is in the upper bank.
 */
BUILD_ASSERT(!DT_SAME_NODE(SLOT0_MTD, SLOT1_MTD),
	     "slot0_partition and slot1_partition must be on different flash devices");

#define SLOT1_DEVICE_ID 1U

fih_ret boot_image_jump_hook(struct boot_rsp *rsp)
{
	const struct device *flash_dev = DEVICE_DT_GET(SLOT0_MTD);
	struct flash_ra_bank_info info;
	int rc;

	if (rsp->br_flash_dev_id != SLOT1_DEVICE_ID) {
		/* The image is in slot0_partition, it can run from there */
		return FIH_SUCCESS;
	}

	rc = flash_ex_op(flash_dev, FLASH_EX_OP_RA_BANK_GET, 0, &info);
	if (rc != 0 || !info.dual_mode) {
		BOOT_LOG_ERR("Image in the secondary slot, code flash not in dual bank mode");
		return FIH_FAILURE;
	}

	BOOT_LOG_INF("Image in the secondary slot, swapping the code flash banks");

	rc = flash_ex_op(flash_dev, FLASH_EX_OP_RA_BANK_SWAP, 0, NULL);
	if (rc != 0) {
		BOOT_LOG_ERR("Bank swap failed: %d", rc);
		return FIH_FAILURE;
	}

	sys_reboot(SYS_REBOOT_COLD);

	/* Not reached */
	return FIH_FAILURE;
}
