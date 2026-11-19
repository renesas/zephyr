/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/ztest.h>
#include <vmon_renesas_rh850.h>

#define VMON_NODE DT_NODELABEL(vmon0)

/* The device is already opened by the driver at POST_KERNEL, so it must not be re-initialized. */
static const struct device *const vmon_dev = DEVICE_DT_GET(VMON_NODE);

/* The VMON device must be initialized and ready after boot. */
ZTEST(vmon, test_device_is_ready)
{
	zassert_true(device_is_ready(vmon_dev), "VMON device is not ready");
}

/* A NULL status pointer must be rejected with -EINVAL. */
ZTEST(vmon, test_factor_detect_invalid_arg)
{
	zassert_equal(vmon_renesas_rh850_factor_detect(vmon_dev, NULL), -EINVAL);
}

/*
 * Factor detection must succeed and report one entry per "factor-names" item,
 * each with a rail name and a valid violation value (printed for inspection).
 */
ZTEST(vmon, test_factor_detect)
{
	struct vmon_renesas_rh850_factor status = {0};

	zassert_equal(vmon_renesas_rh850_factor_detect(vmon_dev, &status), 0,
		      "Failed to detect voltage factor");
	zassert_equal(status.num_factors, DT_PROP_LEN(VMON_NODE, factor_names),
		      "num_factors does not match factor-names");

	for (int i = 0; i < status.num_factors; i++) {
		zassert_not_null(status.rail_name[i], "rail %d has no name", i);
		zassert_true(status.factor[i] >= VMON_RENESAS_RH850_NO_VIOLATION &&
				     status.factor[i] <= VMON_RENESAS_RH850_HIGH_VIOLATION,
			     "rail %s: invalid status", status.rail_name[i]);
		TC_PRINT("%s: %s\n", status.rail_name[i],
			 status.factor[i] == VMON_RENESAS_RH850_NO_VIOLATION ? "no violation"
			 : status.factor[i] == VMON_RENESAS_RH850_LOW_VIOLATION ? "LOW violation"
									   : "HIGH violation");
	}
}

/* Closing the module and opening it again must both succeed. */
ZTEST(vmon, test_deinit_and_reinit)
{
	zassert_equal(vmon_renesas_rh850_deinit(vmon_dev), 0, "Failed to deinitialize vmon");
	zassert_equal(vmon_renesas_rh850_init(vmon_dev), 0, "Failed to re-initialize vmon");
}

ZTEST_SUITE(vmon, NULL, NULL, NULL, NULL, NULL);
