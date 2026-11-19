/*
 * SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <zephyr/device.h>
#include <zephyr/sys/printk.h>

#define RT_DMAC_NODE DT_NODELABEL(rt_dmac0)
#define SMMU_NODE    DT_NODELABEL(smmu_rt)

BUILD_ASSERT(DT_SAME_NODE(DT_PHANDLE_BY_IDX(RT_DMAC_NODE, iommus, 0), SMMU_NODE));
BUILD_ASSERT(!DT_PROP(RT_DMAC_NODE, zephyr_deferred_init));
BUILD_ASSERT(!DT_PROP(SMMU_NODE, zephyr_deferred_init));

int main(void)
{
#if defined(CONFIG_ARM_SMMU_V3) && DT_NODE_HAS_STATUS_OKAY(SMMU_NODE)
	bool smmu_ready = device_is_ready(DEVICE_DT_GET(SMMU_NODE));
	bool dma_ready = device_is_ready(DEVICE_DT_GET(RT_DMAC_NODE));

	printk("Expected POST_KERNEL init order is SMMU-RT priority %d (ready=%d) before "
	       "RT-DMAC0 priority %d (ready=%d)\n",
	       CONFIG_IOMMU_INIT_PRIORITY, smmu_ready, CONFIG_IOMMU_INIT_PRIORITY + 1, dma_ready);

	return smmu_ready && dma_ready ? 0 : -ENODEV;
#else
	printk("Expected PRE_KERNEL_1 init for RT-DMAC0 without an active SMMU provider\n");
	return device_is_ready(DEVICE_DT_GET(RT_DMAC_NODE)) ? 0 : -ENODEV;
#endif
}
