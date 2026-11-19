/*
 * SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rcar_smmu_m2m.h"

#include <errno.h>
#include <zephyr/drivers/iommu/arm_smmu_v3_platform.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(x5h_smmu_m2m_port, CONFIG_IOMMU_LOG_LEVEL);

BUILD_ASSERT(IS_ENABLED(CONFIG_X5H_SMMU_M2M_DIRECT));
BUILD_ASSERT(DT_PROP_LEN(M2M_TEST_NODE, dmas) == 1 && DT_PROP_LEN(M2M_TEST_NODE, iommus) == 1);
BUILD_ASSERT(DT_NODE_HAS_STATUS(M2M_DMAC, disabled) && DT_NODE_HAS_STATUS_OKAY(M2M_SMMU));
BUILD_ASSERT(DT_NODE_HAS_COMPAT(M2M_DMAC, renesas_rcar_dma));
BUILD_ASSERT(M2M_CHANNEL < DT_PROP(M2M_DMAC, dma_channels) && M2M_SLOT == 0U);
BUILD_ASSERT(DT_SAME_NODE(M2M_DMAC, DT_NODELABEL(rt_dmac0)) && M2M_CHANNEL == 1U,
	     "The X5H test requires RT-DMAC0 channel 1");
BUILD_ASSERT(DT_SAME_NODE(M2M_SMMU, DT_NODELABEL(smmu_rt)));
BUILD_ASSERT(DT_PROP(M2M_SMMU, zephyr_deferred_init), "Initialize SMMU in the test thread");
BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(arm_smmu_v3) == 1);

#define M2M_POOL DT_PHANDLE_BY_IDX(M2M_SMMU, zephyr_dma_pools, 0)
#define M2M_POOL_BASE                                                                              \
	COND_CODE_1(DT_PROP_HAS_IDX(M2M_SMMU, zephyr_dma_pools, 0), (DT_REG_ADDR(M2M_POOL)), (0U))
#define M2M_POOL_SIZE                                                                              \
	COND_CODE_1(DT_PROP_HAS_IDX(M2M_SMMU, zephyr_dma_pools, 0), (DT_REG_SIZE(M2M_POOL)), (0U))
#define M2M_TEST_RAM_SIZE (M2M_PAGES * M2M_PAGE)

static const struct device *const smmu = DEVICE_DT_GET(M2M_SMMU);

static K_MUTEX_DEFINE(submit_gate);
static atomic_t frozen;
/* Protected by submit_gate after initialization. A lease holds the mutex. */
static bool leased;
static bool permitted;
static bool drained;
static bool claimed;

static int claim_and_hold(const struct device *dev)
{
	int ret;

	if (dev != smmu) {
		return -ENODEV;
	}
	if (M2M_POOL_BASE == 0U || M2M_POOL_SIZE < M2M_TEST_RAM_SIZE) {
		return -ERANGE;
	}
	/* The boot owner holds other initiators; this profile prepares only RT-DMAC0. */
	ret = x5h_smmu_m2m_dma_prepare();
	if (ret != 0) {
		return ret;
	}
	/* The provider checks the pool does not overlap its own SMMU tables/queues. */
	atomic_clear(&frozen);
	claimed = true;
	drained = true;
	return 0;
}

static int release_claim(const struct device *dev)
{
	ARG_UNUSED(dev);

	/* The boot owner keeps the controller and other initiators held. */
	claimed = false;
	permitted = false;
	drained = false;
	return 0;
}

static int take_idle_gate(void)
{
	int ret;

	if (k_mutex_lock(&submit_gate, K_NO_WAIT) != 0) {
		return -EBUSY;
	}
	if (!claimed || x5h_smmu_m2m_stopped()) {
		ret = -ESHUTDOWN;
	} else if (!drained || leased) {
		ret = -EBUSY;
	} else {
		ret = x5h_smmu_m2m_dma_idle();
	}
	if (ret != 0) {
		k_mutex_unlock(&submit_gate);
	}
	return ret;
}

static int stream_quiesce(const struct device *dev, uint32_t sid)
{
	return dev == smmu && sid == M2M_SID ? take_idle_gate() : -EACCES;
}

static void stream_release(const struct device *dev, uint32_t sid, bool permit)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(sid);

	permitted = permit && !x5h_smmu_m2m_stopped();
	k_mutex_unlock(&submit_gate);
}

static int hold_masters(const struct device *dev)
{
	int ret;

	ARG_UNUSED(dev);
	atomic_set(&frozen, 1);
	/* Never wait for a transfer under the IOMMU lock. Its owning test thread
	 * stops and retains the channel and mappings if there is an active lease.
	 */
	if (k_mutex_lock(&submit_gate, K_NO_WAIT) != 0) {
		return -EBUSY;
	}
	permitted = false;
	ret = claimed && drained && !leased ? x5h_smmu_m2m_dma_idle() : -EBUSY;
	k_mutex_unlock(&submit_gate);
	return ret;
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

int x5h_smmu_m2m_prepare(void)
{
	if (device_is_ready(smmu)) {
		return -EALREADY;
	}
	return device_init(smmu);
}

int x5h_smmu_m2m_address(uint64_t *ram_pa)
{
	if (ram_pa == NULL) {
		return -EINVAL;
	}
	if (!device_is_ready(smmu) || !claimed) {
		return -ENODEV;
	}
	*ram_pa = M2M_POOL_BASE;
	return 0;
}

int x5h_smmu_m2m_acquire(bool expect_attached)
{
	int ret;

	if (!device_is_ready(smmu)) {
		return -ENODEV;
	}
	ret = take_idle_gate();
	if (ret != 0) {
		return ret;
	}
	/* Only a test probe may request a lease with the stream gate closed. */
	if (permitted != expect_attached) {
		k_mutex_unlock(&submit_gate);
		return -ESHUTDOWN;
	}
	drained = false;
	leased = true;
	return 0;
}

bool x5h_smmu_m2m_stopped(void)
{
	return atomic_get(&frozen) != 0;
}

static bool copy_in_pool(uint64_t addr)
{
	return addr - M2M_POOL_BASE <= M2M_TEST_RAM_SIZE - M2M_COPY_BYTES &&
	       addr % M2M_PAGE <= M2M_PAGE - M2M_COPY_BYTES &&
	       IS_ALIGNED(addr, M2M_TRANSFER_UNIT);
}

int x5h_smmu_m2m_submit(uint64_t src, uint64_t dst, bool expect_attached)
{
	int ret;

	if (k_is_in_isr() || k_mutex_lock(&submit_gate, K_NO_WAIT) != 0) {
		return -EBUSY;
	}
	if (!leased || permitted != expect_attached || x5h_smmu_m2m_stopped()) {
		ret = -ESHUTDOWN;
	} else if (!copy_in_pool(src) || !copy_in_pool(dst)) {
		ret = -ERANGE;
	} else {
		ret = x5h_smmu_m2m_dma_start(src, dst);
	}
	k_mutex_unlock(&submit_gate);
	return ret;
}

int x5h_smmu_m2m_drain_and_release(enum x5h_m2m_terminal terminal, uint32_t timeout_ms)
{
	int ret = -EIO;
	int stop;

	if (!x5h_smmu_m2m_stopped()) {
		ret = x5h_smmu_m2m_dma_finish(terminal, timeout_ms);
	}
	if (ret == 0 && !x5h_smmu_m2m_stopped()) {
		drained = true;
		leased = false;
		k_mutex_unlock(&submit_gate);
		return 0;
	}
	atomic_set(&frozen, 1);
	permitted = false;
	/* A best-effort stop is not a drain; retain all mappings on this boot. */
	stop = x5h_smmu_m2m_dma_disable();
	if (stop != 0) {
		LOG_ERR("RT-DMAC0 stop failed (%d)", stop);
	}
	leased = false;
	k_mutex_unlock(&submit_gate);
	return ret != 0 ? ret : -ESHUTDOWN;
}
