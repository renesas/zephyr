/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Shell commands of the R-Car SCU driver. They change the DVC volume and mute of a CMD at run
 * time. The structure follows drivers/audio/codec_shell.c.
 */

#include <errno.h>
#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/shell/shell.h>

#include "renesas_rcar_scu.h"

#define SCU_VOLUME_HELP                                                                            \
	SHELL_HELP("Set the DVC volume of a CMD in milli-decibels",                                \
		   "<device> <dvc> <left_mdB> [right_mdB]")

#define SCU_MUTE_HELP SHELL_HELP("Mute (1) or unmute (0) the DVC of a CMD", "<device> <dvc> <0|1>")

struct args_index {
	uint8_t device;
	uint8_t dvc;
	uint8_t value;
};

static const struct args_index args_indx = {
	.device = 1,
	.dvc = 2,
	.value = 3,
};

BUILD_ASSERT(DT_HAS_COMPAT_STATUS_OKAY(renesas_rcar_scu), "No SCU device is enabled");

#define SCU_DEVICE_ENTRY(node) DEVICE_DT_GET(node),

/* The devices that the commands accept. Other devices of the system are rejected. */
static const struct device *const scu_devices[] = {
	DT_FOREACH_STATUS_OKAY(renesas_rcar_scu, SCU_DEVICE_ENTRY)
};

static const struct device *scu_device_get(const struct shell *sh, const char *name)
{
	const struct device *dev = shell_device_get_binding(name);

	if (dev == NULL) {
		shell_error(sh, "SCU device '%s' not found", name);
		return NULL;
	}

	for (size_t i = 0; i < ARRAY_SIZE(scu_devices); i++) {
		if (scu_devices[i] == dev) {
			return dev;
		}
	}

	shell_error(sh, "'%s' is not an SCU device", name);

	return NULL;
}

/* Parse a number in decimal or hexadecimal, and check that it is inside [min, max]. */
static int scu_arg_parse(const struct shell *sh, const char *name, const char *arg, long min,
			 long max, long *value)
{
	char *endptr;
	long parsed = strtol(arg, &endptr, 0);

	if ((*arg == '\0') || (*endptr != '\0') || (parsed < min) || (parsed > max)) {
		shell_error(sh, "%s '%s' is not a number from %ld to %ld", name, arg, min, max);
		return -EINVAL;
	}

	*value = parsed;

	return 0;
}

static int cmd_volume(const struct shell *sh, size_t argc, char *argv[])
{
	const struct device *dev;
	long dvc;
	long left;
	long right;
	int ret;

	dev = scu_device_get(sh, argv[args_indx.device]);
	if (dev == NULL) {
		return -ENODEV;
	}

	ret = scu_arg_parse(sh, "dvc", argv[args_indx.dvc], 0, RCAR_SCU_CMD_COUNT - 1, &dvc);
	if (ret != 0) {
		return ret;
	}

	ret = scu_arg_parse(sh, "left_mdB", argv[args_indx.value], INT32_MIN, INT32_MAX, &left);
	if (ret != 0) {
		return ret;
	}

	/* The right channel follows the left channel when it is not given. */
	right = left;
	if (argc > (args_indx.value + 1U)) {
		ret = scu_arg_parse(sh, "right_mdB", argv[args_indx.value + 1U], INT32_MIN,
				    INT32_MAX, &right);
		if (ret != 0) {
			return ret;
		}
	}

	ret = rcar_scu_set_volume(dev, (uint8_t)dvc, (int32_t)left, (int32_t)right);
	if (ret != 0) {
		shell_error(sh, "Setting the volume failed: %d", ret);
	}

	return ret;
}

static int cmd_mute(const struct shell *sh, size_t argc, char *argv[])
{
	const struct device *dev;
	long dvc;
	long mute;
	int ret;

	ARG_UNUSED(argc);

	dev = scu_device_get(sh, argv[args_indx.device]);
	if (dev == NULL) {
		return -ENODEV;
	}

	ret = scu_arg_parse(sh, "dvc", argv[args_indx.dvc], 0, RCAR_SCU_CMD_COUNT - 1, &dvc);
	if (ret != 0) {
		return ret;
	}

	ret = scu_arg_parse(sh, "mute", argv[args_indx.value], 0, 1, &mute);
	if (ret != 0) {
		return ret;
	}

	ret = rcar_scu_set_mute(dev, (uint8_t)dvc, mute != 0);
	if (ret != 0) {
		shell_error(sh, "Setting the mute failed: %d", ret);
	}

	return ret;
}

/* Device name autocompletion support: only the SCU devices are listed */
static void device_name_get(size_t idx, struct shell_static_entry *entry)
{
	const struct device *dev = (idx < ARRAY_SIZE(scu_devices)) ? scu_devices[idx] : NULL;

	entry->syntax = (dev != NULL) ? dev->name : NULL;
	entry->handler = NULL;
	entry->help = NULL;
	entry->subcmd = NULL;
}

SHELL_DYNAMIC_CMD_CREATE(dsub_device_name, device_name_get);

/* clang-format off */
SHELL_STATIC_SUBCMD_SET_CREATE(sub_scu,
	SHELL_CMD_ARG(volume, &dsub_device_name, SCU_VOLUME_HELP, cmd_volume, 4, 1),
	SHELL_CMD_ARG(mute, &dsub_device_name, SCU_MUTE_HELP, cmd_mute, 4, 0),
	SHELL_SUBCMD_SET_END
);
/* clang-format on */

SHELL_CMD_REGISTER(scu, &sub_scu, "R-Car SCU commands", NULL);
