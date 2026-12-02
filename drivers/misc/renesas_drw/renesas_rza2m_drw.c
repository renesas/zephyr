/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT renesas_rza2m_drw

#include <zephyr/drivers/clock_control.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/util.h>
#include "renesas_rza2m_drw_d1.h"

LOG_MODULE_REGISTER(renesas_rza2m_drw, CONFIG_LOG_DEFAULT_LEVEL);

/* RZ/A2M UM 43.2.5/6: read aliases of CONTROL and CONTROL2. */
#define DRW_STATUS     0x00U
#define DRW_HWREVISION 0x04U

#define DRW_STATUS_BUSY            GENMASK(3, 0)
#define DRW_STATUS_IRQ             (BIT(4) | BIT(5))
#define DRW_STATUS_BUS_ERROR       (BIT(6) | GENMASK(10, 8))
#define DRW_HWREVISION_REV_MASK    GENMASK(11, 0)
#define DRW_HWREVISION_REV         0x107U
#define DRW_HWREVISION_DLR         BIT(17)
#define DRW_HWREVISION_FIXED_MASK  (GENMASK(31, 28) | BIT(26) | BIT(22) | GENMASK(16, 12))
#define DRW_HWREVISION_FIXED_VALUE BIT(26)

struct rza2m_drw_config {
	DEVICE_MMIO_ROM;
	const struct device *clock;
	uint32_t clock_id;
};

struct rza2m_drw_data {
	DEVICE_MMIO_RAM;
};

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1, "One DRW engine is supported");

static void rza2m_drw_irq_control(bool enable)
{
	if (enable) {
		irq_enable(DT_INST_IRQN(0));
	} else {
		irq_disable(DT_INST_IRQN(0));
	}
}

static int rza2m_drw_init(const struct device *dev)
{
	const struct rza2m_drw_config *cfg = dev->config;
	uint32_t revision;
	uint32_t status;
	int ret;

	if (!device_is_ready(cfg->clock)) {
		return -ENODEV;
	}

	ret = clock_control_on(cfg->clock, (clock_control_subsys_t)&cfg->clock_id);
	if (ret != 0) {
		return ret;
	}

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);
	revision = sys_read32(DEVICE_MMIO_GET(dev) + DRW_HWREVISION);
	status = sys_read32(DEVICE_MMIO_GET(dev) + DRW_STATUS);
	LOG_INF("HWREVISION=0x%08x STATUS=0x%08x", revision, status);

	/* Leave the clock on: a previous owner may still have outstanding writes. */
	if ((revision & DRW_HWREVISION_FIXED_MASK) != DRW_HWREVISION_FIXED_VALUE ||
	    (revision & DRW_HWREVISION_REV_MASK) == 0U) {
		return -ENODEV;
	}
	if ((status & DRW_STATUS_BUS_ERROR) != 0U) {
		LOG_ERR("DRW bus error requires a reviewed software reset");
		return -EIO;
	}
	if ((status & (DRW_STATUS_BUSY | DRW_STATUS_IRQ)) != 0U) {
		LOG_ERR("DRW is not idle; existing work is left untouched");
		return -EBUSY;
	}
	if ((revision & DRW_HWREVISION_REV_MASK) != DRW_HWREVISION_REV ||
	    (revision & DRW_HWREVISION_DLR) == 0U) {
		return -ENOTSUP;
	}

	IRQ_CONNECT(DT_INST_IRQN(0), DT_INST_IRQ(0, priority), rza2m_drw_d1_isr, NULL, 0);
	return rza2m_drw_d1_init(dev, DEVICE_MMIO_GET(dev), rza2m_drw_irq_control);
}

#define RZA2M_DRW_DEFINE(inst)                                                                     \
	static struct rza2m_drw_data drw_data_##inst;                                              \
	static const struct rza2m_drw_config drw_config_##inst = {                                 \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(inst)),                                           \
		.clock = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(inst)),                                 \
		.clock_id = DT_INST_CLOCKS_CELL(inst, clk_id),                                     \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, rza2m_drw_init, NULL, &drw_data_##inst, &drw_config_##inst,    \
			      POST_KERNEL, CONFIG_RENESAS_DRW_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(RZA2M_DRW_DEFINE)
