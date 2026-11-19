/*
 * SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <zephyr/drivers/iommu/arm_smmu_v3_platform.h>

int mock_hold_error;
bool mock_claimed;
unsigned int mock_claim_releases;

static int mock_claim(const struct device *dev)
{
	ARG_UNUSED(dev);

	if (mock_claimed) {
		return -EBUSY;
	}
	mock_claimed = true;
	return 0;
}

static int mock_release_claim(const struct device *dev)
{
	ARG_UNUSED(dev);

	if (!mock_claimed) {
		return -EINVAL;
	}
	mock_claimed = false;
	++mock_claim_releases;
	return 0;
}

static int mock_hold(const struct device *dev)
{
	ARG_UNUSED(dev);
	return mock_hold_error;
}

const struct arm_smmu_v3_platform_ops *arm_smmu_v3_platform_profile(const struct device *dev)
{
	static const struct arm_smmu_v3_platform_ops ops = {
		.claim_and_hold = mock_claim,
		.release_claim = mock_release_claim,
		.hold_masters = mock_hold,
	};

	ARG_UNUSED(dev);
	return &ops;
}
