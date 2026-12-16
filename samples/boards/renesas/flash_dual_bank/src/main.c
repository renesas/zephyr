/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/flash/ra_flash_api_extensions.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/reboot.h>

LOG_MODULE_REGISTER(flash_dual_bank, LOG_LEVEL_INF);

/* The code flash controller of the bank the application runs from */
#define CODE_FLASH_DEV DEVICE_DT_GET(DT_MTD_FROM_FIXED_PARTITION(DT_NODELABEL(slot0_partition)))

#define IMAGE_MAGIC 0x96f3b83dU

/* Each image blinks a different LED to identify the running image */
#if CONFIG_SAMPLE_DUAL_BANK_LED_ID == 1
#define LED_NODE DT_NODELABEL(led1)
#elif CONFIG_SAMPLE_DUAL_BANK_LED_ID == 2
#define LED_NODE DT_NODELABEL(led2)
#else
#define LED_NODE DT_NODELABEL(led3)
#endif

#define BLINK_PERIOD_MS 500

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(LED_NODE, gpios);

static int bank_info_get(struct flash_ra_bank_info *info)
{
	return flash_ex_op(CODE_FLASH_DEV, FLASH_EX_OP_RA_BANK_GET, 0, info);
}

/* An image header is present in slot1_partition (the other bank) */
static bool slot1_has_image(void)
{
	const struct flash_area *fa;
	uint32_t magic = 0;
	int rc;

	rc = flash_area_open(PARTITION_ID(slot1_partition), &fa);
	if (rc != 0) {
		return false;
	}

	rc = flash_area_read(fa, 0, &magic, sizeof(magic));
	flash_area_close(fa);

	return (rc == 0) && (magic == IMAGE_MAGIC);
}

static void print_info(const struct shell *sh)
{
	struct flash_ra_bank_info info;
	int rc = bank_info_get(&info);

	shell_print(sh, "Image version: %s", CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION);

	if (rc != 0) {
		shell_print(sh, "Bank information not available: %d", rc);
		return;
	}

	shell_print(sh, "Code flash mode: %s", info.dual_mode ? "dual bank" : "linear");
	if (info.dual_mode) {
		shell_print(sh, "BANKSWP: 0x%x (bank %d at 0x00000000 after the next reset)",
			    info.bankswp, (info.bankswp == 0x7) ? 0 : 1);
	}
	shell_print(sh, "Image in the other bank: %s", slot1_has_image() ? "yes" : "no");
}

static int cmd_info(const struct shell *sh, size_t argc, char **argv)
{
	print_info(sh);

	return 0;
}

static int cmd_swap(const struct shell *sh, size_t argc, char **argv)
{
	bool force = (argc > 1) && (strcmp(argv[1], "force") == 0);
	int rc;

	if (!force && !slot1_has_image()) {
		shell_error(sh, "No image in the other bank, MCUboot would not find an image to "
				"boot. Use 'dualbank swap force' to swap anyway.");
		return -ENOENT;
	}

	rc = flash_ex_op(CODE_FLASH_DEV, FLASH_EX_OP_RA_BANK_SWAP, 0, NULL);
	if (rc != 0) {
		shell_error(sh, "Bank swap failed: %d", rc);
		return rc;
	}

	shell_print(sh, "Banks swapped, rebooting");
	k_msleep(100);
	sys_reboot(SYS_REBOOT_COLD);

	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(dualbank_cmds,
	SHELL_CMD(info, NULL, "Print the image version and the bank configuration", cmd_info),
	SHELL_CMD_ARG(swap, NULL,
		      "Swap the code flash banks and reboot (the image in the other bank must "
		      "be valid)\nUsage: swap [force]",
		      cmd_swap, 1, 1),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(dualbank, &dualbank_cmds, "Renesas RA dual bank commands", NULL);

int main(void)
{
	struct flash_ra_bank_info info;

	printk("Flash dual bank sample, image version %s\n", CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION);

	if (bank_info_get(&info) == 0) {
		printk("Code flash mode: %s, BANKSEL.BANKSWP: 0x%x\n",
		       info.dual_mode ? "dual bank" : "linear", info.bankswp);
	}

	if (!gpio_is_ready_dt(&led) || gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE) != 0) {
		printk("LED%d is not available\n", CONFIG_SAMPLE_DUAL_BANK_LED_ID);
		return 0;
	}

	printk("Blinking LED%d\n", CONFIG_SAMPLE_DUAL_BANK_LED_ID);

	while (true) {
		gpio_pin_toggle_dt(&led);
		k_msleep(BLINK_PERIOD_MS);
	}

	return 0;
}
