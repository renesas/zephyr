/*
 * SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/iommu/arm_smmu_v3_platform.h>
#include <zephyr/kernel.h>

#define API_TEST_NODE DT_PATH(zephyr_user)
#define SMMU_NODE     DT_PHANDLE_BY_IDX(API_TEST_NODE, iommus, 0)
#define TEST_SID      DT_PHA_BY_IDX(API_TEST_NODE, iommus, 0, stream_id)

BUILD_ASSERT(DT_PROP_LEN(API_TEST_NODE, iommus) == 1);
BUILD_ASSERT(DT_PROP(SMMU_NODE, zephyr_deferred_init));

static const struct device *const smmu = DEVICE_DT_GET(SMMU_NODE);
static K_MUTEX_DEFINE(api_gate);
static bool claimed;

static int claim_and_hold(const struct device *dev)
{
	if (dev != smmu) {
		return -ENODEV;
	}

	/* The selected lab boot holds all affected initiators for the entire test. */
	claimed = true;
	return 0;
}

static int release_claim(const struct device *dev)
{
	ARG_UNUSED(dev);

	claimed = false;
	return 0;
}

static int hold_masters(const struct device *dev)
{
	ARG_UNUSED(dev);

	claimed = false;
	/* The boot owner must recover the instance if a global drain is required. */
	return -ENOTSUP;
}

static int stream_quiesce(const struct device *dev, uint32_t sid)
{
	if (dev != smmu || sid != TEST_SID || !claimed) {
		return -EACCES;
	}

	return k_mutex_lock(&api_gate, K_NO_WAIT);
}

static void stream_release(const struct device *dev, uint32_t sid, bool permit)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(sid);
	ARG_UNUSED(permit);

	k_mutex_unlock(&api_gate);
}

static const struct arm_smmu_v3_platform_ops profile = {
	.claim_and_hold = claim_and_hold,
	.release_claim = release_claim,
	.hold_masters = hold_masters,
	.stream_quiesce = stream_quiesce,
	.stream_release = stream_release,
};

const struct arm_smmu_v3_platform_ops *arm_smmu_v3_platform_profile(const struct device *dev)
{
	return dev == smmu ? &profile : NULL;
}
