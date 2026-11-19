/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "r_vmon.h"
#include <soc.h>
#include <string.h>
#include <zephyr/device.h>
#include <vmon_renesas_rh850.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#define DT_DRV_COMPAT renesas_rh850_vmon

LOG_MODULE_REGISTER(vmon_rh850, CONFIG_RENESAS_RH850_VMON_LOG_LEVEL);

/*
 * vmon_factor_status_t is a struct whose members are all vmon_factor_detection_t.
 * The exact set of members is device specific (selected via bsp_override.h), so
 * the driver treats it generically as a contiguous array of detection factors
 * and never references an individual member by name. The build assertions below
 * guard that assumption.
 */
#define VMON_RENESAS_RH850_FACTOR_COUNT                                                            \
	(sizeof(vmon_factor_status_t) / sizeof(vmon_factor_detection_t))

BUILD_ASSERT(sizeof(vmon_factor_status_t) ==
		     VMON_RENESAS_RH850_FACTOR_COUNT * sizeof(vmon_factor_detection_t),
	     "vmon_factor_status_t is not a contiguous array of detection factors");
BUILD_ASSERT(VMON_RENESAS_RH850_FACTOR_COUNT <= CONFIG_RENESAS_RH850_VMON_MAX_FACTORS,
	     "CONFIG_RENESAS_RH850_VMON_MAX_FACTORS too small for this device");

/* Read-only per-instance configuration, generated from devicetree. */
struct vmon_renesas_rh850_cfg {
	/* Low-level VMON driver operations (open, factor detect, close). */
	const vmon_api_t *fsp_api;
	/* Rail names from the "factor-names" property, indexed in factor order. */
	const char *const *rail_name;
};

/* Mutable per-instance runtime data. */
struct vmon_renesas_rh850_data {
	/* Low-level driver control block (holds the open/closed state). */
	struct st_vmon_instance_ctrl ctrl;
	/* Low-level driver configuration passed when opening the module. */
	struct st_vmon_cfg vmon_config;
	/* Serializes every access to the driver control block. */
	struct k_mutex vmon_mutex;
};

/*
 * Acquire the per-instance mutex that protects the driver control block.
 * Blocks until the mutex is available (K_FOREVER), so it must not be called
 * from an ISR.
 */
static void vmon_lock(const struct device *dev)
{
	struct vmon_renesas_rh850_data *data = dev->data;

	k_mutex_lock(&data->vmon_mutex, K_FOREVER);
}

/* Release the per-instance mutex taken by vmon_lock(). */
static void vmon_unlock(const struct device *dev)
{
	struct vmon_renesas_rh850_data *data = dev->data;

	k_mutex_unlock(&data->vmon_mutex);
}

/*
 * Convert the detection result of one factor into the public violation enum.
 * Low/high violation map to their counterparts; any other value (e.g. no
 * detection) is reported as VMON_RENESAS_RH850_NO_VIOLATION.
 */
static enum vmon_renesas_rh850_violation
vmon_renesas_rh850_to_violation(vmon_factor_detection_t factor)
{
	switch (factor) {
	case VMON_FACTOR_DETECTION_LOW_VIOLATION:
		return VMON_RENESAS_RH850_LOW_VIOLATION;
	case VMON_FACTOR_DETECTION_HIGH_VIOLATION:
		return VMON_RENESAS_RH850_HIGH_VIOLATION;
	default:
		return VMON_RENESAS_RH850_NO_VIOLATION;
	}
}

/*
 * Open the VMON module using the instance configuration.
 * Runs under the instance mutex. Failures are translated to errno values:
 * already open -> -EALREADY, invalid configuration -> -EINVAL, any other
 * failure -> -EIO. Returns 0 on success.
 * Also called from the device init hook at POST_KERNEL, so the device is
 * already open when the application starts.
 */
int vmon_renesas_rh850_init(const struct device *dev)
{
	fsp_err_t ret;
	struct vmon_renesas_rh850_data *data = dev->data;
	const struct vmon_renesas_rh850_cfg *cfg = dev->config;

	vmon_lock(dev);
	ret = cfg->fsp_api->open(&data->ctrl, &data->vmon_config);
	vmon_unlock(dev);
	if (ret != FSP_SUCCESS) {
		LOG_ERR("VMON open failed: 0x%x", (unsigned int)ret);
		switch (ret) {
		case FSP_ERR_ALREADY_OPEN:
			return -EALREADY;
		case FSP_ERR_ASSERTION:
			return -EINVAL;
		default:
			return -EIO;
		}
	}

	return 0;
}

/*
 * Read the current voltage violation status of every monitored factor.
 * Queries the module under the instance mutex, then fills @p status with the
 * number of factors, the per-factor violation result and the rail name from
 * devicetree (same index order for all arrays).
 * Returns -EINVAL if @p status is NULL, -EIO if the query fails, else 0.
 * @p status is left untouched on error.
 */
int vmon_renesas_rh850_factor_detect(const struct device *dev,
				     struct vmon_renesas_rh850_factor *status)
{
	fsp_err_t ret;
	struct vmon_renesas_rh850_data *data = dev->data;
	const struct vmon_renesas_rh850_cfg *cfg = dev->config;
	vmon_factor_status_t fsp_status = { 0 };
	vmon_factor_detection_t raw_factor[VMON_RENESAS_RH850_FACTOR_COUNT];

	if (status == NULL) {
		return -EINVAL;
	}

	vmon_lock(dev);
	ret = cfg->fsp_api->factorDetect(&data->ctrl, &fsp_status);
	if (ret != FSP_SUCCESS) {
		vmon_unlock(dev);
		return -EIO;
	}

	/* memcpy keeps the access field-name-agnostic and strict-aliasing safe. */
	memcpy(raw_factor, &fsp_status, sizeof(fsp_status));

	status->num_factors = VMON_RENESAS_RH850_FACTOR_COUNT;
	for (size_t i = 0; i < VMON_RENESAS_RH850_FACTOR_COUNT; i++) {
		status->factor[i] = vmon_renesas_rh850_to_violation(raw_factor[i]);
		status->rail_name[i] = cfg->rail_name[i];
	}

	vmon_unlock(dev);
	return 0;
}

/*
 * Close the VMON module. Runs under the instance mutex.
 * Invalid argument or device not open -> -EINVAL, any other failure -> -EIO.
 * Returns 0 on success. After this call the device
 * must be re-opened with vmon_renesas_rh850_init() before factor detection.
 */
int vmon_renesas_rh850_deinit(const struct device *dev)
{
	fsp_err_t ret;
	struct vmon_renesas_rh850_data *data = dev->data;
	const struct vmon_renesas_rh850_cfg *cfg = dev->config;

	vmon_lock(dev);
	ret = cfg->fsp_api->close(&data->ctrl);
	vmon_unlock(dev);
	if (ret != FSP_SUCCESS) {
		LOG_ERR("VMON close failed: 0x%x", (unsigned int)ret);
		return (ret == FSP_ERR_ASSERTION || ret == FSP_ERR_NOT_OPEN) ? -EINVAL : -EIO;
	}

	return 0;
}

/*
 * Device init hook (POST_KERNEL): initialize the instance mutex, then open the
 * module via vmon_renesas_rh850_init(). The mutex is initialized exactly once here,
 * so the public vmon_renesas_rh850_init() can be called again without discarding the
 * state of a mutex that may be held or waited on.
 * Returns 0 on success or the negative errno from vmon_renesas_rh850_init().
 */
static int vmon_renesas_rh850_dev_init(const struct device *dev)
{
	struct vmon_renesas_rh850_data *data = dev->data;

	k_mutex_init(&data->vmon_mutex);

	return vmon_renesas_rh850_init(dev);
}

/*
 * Per-instance read-only config: validates at build time that "factor-names"
 * has one entry per factor of this device, builds the rail-name table from it
 * and binds the low-level VMON driver operations.
 */
#define VMON_RENESAS_RH850_INIT_CFG(idx)                                                           \
	BUILD_ASSERT(DT_INST_PROP_LEN(idx, factor_names) == VMON_RENESAS_RH850_FACTOR_COUNT,       \
		     "factor-names must list exactly one name per VMON factor of this device");    \
	static const char *const vmon_rail_names_##idx[] =                                         \
		DT_INST_PROP(idx, factor_names);                                                   \
	static const struct vmon_renesas_rh850_cfg vmon_renesas_rh850_cfg_##idx = {                \
		.fsp_api = &g_vmon_on_vmon,                                                        \
		.rail_name = vmon_rail_names_##idx                                                 \
	};

/*
 * Per-instance definition: allocates the extended configuration and runtime
 * data and registers the device, initialized at POST_KERNEL with
 * CONFIG_RENESAS_RH850_VMON_INIT_PRIORITY.
 */
#define VMON_RENESAS_RH850_INIT(idx)                                                               \
	VMON_RENESAS_RH850_INIT_CFG(idx)                                                           \
	static vmon_extended_cfg_t g_vmon_##idx##_cfg_extend;                                      \
	static struct vmon_renesas_rh850_data vmon_renesas_rh850_data_##idx = {                    \
		.vmon_config =                                                                     \
			{                                                                          \
				.p_extend = &g_vmon_##idx##_cfg_extend,                            \
			},                                                                         \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(idx, &vmon_renesas_rh850_dev_init, NULL,                             \
		&vmon_renesas_rh850_data_##idx, &vmon_renesas_rh850_cfg_##idx,                     \
		POST_KERNEL, CONFIG_RENESAS_RH850_VMON_INIT_PRIORITY,                              \
		NULL);

DT_INST_FOREACH_STATUS_OKAY(VMON_RENESAS_RH850_INIT);
