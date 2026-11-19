/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Renesas VMON Driver API
 */

#ifndef ZEPHYR_SOC_RENESAS_RH850_INCLUDE_VMON_RENESAS_RH850_H_
#define ZEPHYR_SOC_RENESAS_RH850_INCLUDE_VMON_RENESAS_RH850_H_

#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @name Renesas VMON definitions
 * @{
 */

/** Voltage violation result reported for a single monitored factor (rail). */
enum vmon_renesas_rh850_violation {
	/** No voltage violation detected. */
	VMON_RENESAS_RH850_NO_VIOLATION = 0,
	/** Low voltage violation detected. */
	VMON_RENESAS_RH850_LOW_VIOLATION,
	/** High voltage violation detected. */
	VMON_RENESAS_RH850_HIGH_VIOLATION,
};

/**
 * VMON factor detection status.
 *
 * The set of monitored factors (voltage rails) and their meaning is
 * device specific. @ref num_factors reports how many entries of
 * @ref factor are valid, and the index ordering matches the @c factor-names
 * devicetree property of the corresponding node.
 */
struct vmon_renesas_rh850_factor {
	/** Number of valid entries in @ref factor. */
	uint8_t num_factors;

	/** Array of pointers to the names of the monitored factors (voltage rails). */
	const char *rail_name[CONFIG_RENESAS_RH850_VMON_MAX_FACTORS];

	/** Per-factor voltage violation status, in device factor order. */
	enum vmon_renesas_rh850_violation factor[CONFIG_RENESAS_RH850_VMON_MAX_FACTORS];
};

/** @} */

/**
 * @brief Initialize the VMON module.
 *
 * Opens the underlying voltage monitor. This is done automatically at boot
 * (POST_KERNEL), so it only needs to be called to re-open the module after
 * vmon_renesas_rh850_deinit(). The module open state is not tracked, so it
 * must not be called while the module is open.
 *
 * @param dev Pointer to the VMON device instance.
 *
 * @retval 0 Success.
 * @retval -EIO Underlying voltage monitor reported a failure.
 */
int vmon_renesas_rh850_init(const struct device *dev);

/**
 * @brief Get VMON factor detection status.
 *
 * Reads the voltage violation state of every monitored factor (rail) and
 * returns it together with the rail names from the @c factor-names
 * devicetree property. The reported violations are cleared by this call, so
 * a violation is reported only once.
 *
 * @param dev Pointer to the VMON device instance.
 * @param status Pointer to a structure receiving the VMON factor status.
 *
 * @retval 0 Success.
 * @retval -EINVAL Invalid argument.
 * @retval -EIO Underlying voltage monitor reported a failure.
 */
int vmon_renesas_rh850_factor_detect(const struct device *dev,
				     struct vmon_renesas_rh850_factor *status);

/**
 * @brief Finalize the VMON module.
 *
 * Closes the underlying voltage monitor. Call vmon_renesas_rh850_init() to re-open it.
 * The module open state is not tracked, so it must not be called while the
 * module is already closed.
 *
 * @param dev Pointer to the VMON device instance.
 *
 * @retval 0 Success.
 * @retval -EIO Underlying voltage monitor reported a failure.
 */
int vmon_renesas_rh850_deinit(const struct device *dev);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_SOC_RENESAS_RH850_INCLUDE_VMON_RENESAS_RH850_H_ */
