/*
 * SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rcar_smmu_m2m.h"

#include <errno.h>
#include <zephyr/devicetree/clocks.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/renesas_rcar_generic.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/sys_io.h>

#include "dmac_ctrl_common.h"
#include "dmac_reg.h"

LOG_MODULE_REGISTER(x5h_smmu_m2m_direct, CONFIG_IOMMU_LOG_LEVEL);

/* The HAL public bank index for an RT-DMAC instance is its index plus 4. */
#define DMAC_PUBLIC_INDEX (RT_DMAC0 + 4U)
#define DMAC_PUBLIC_BASE  DT_REG_ADDR_BY_NAME(M2M_DMAC, public_base)
#define DMAC_CHANNEL_BASE DT_REG_ADDR_BY_NAME(M2M_DMAC, channel_base)
#define DMAC_CHANNEL_REG(offset)                                                                   \
	(DMAC_CHANNEL_BASE + M2M_CHANNEL * DRV_RTDMAC_CH_REG_ADDR + (offset))
#define DMAC_CHANNEL_CR   DMAC_CHANNEL_REG(RDMCHCR)
#define DMAC_RDMSEC_SECURE BIT(0)
#define DMAC_PENDING_FLAGS (DRV_RTDMAC_REG_RDMCHCR_DE | DRV_RTDMAC_REG_RDMCHCR_TE | \
			    DRV_RTDMAC_REG_RDMCHCR_CAE | DRV_RTDMAC_REG_RDMCHCR_DSE)

BUILD_ASSERT(IS_ENABLED(CONFIG_USE_RCARSOC_DRV_DMAC) && !IS_ENABLED(CONFIG_DMA));
BUILD_ASSERT(!IS_ENABLED(CONFIG_SMP), "The start/lockdown ordering assumes one CPU");
BUILD_ASSERT(M2M_CHANNEL == DMAC_CH1);
BUILD_ASSERT(DMAC_CHANNEL_BASE == DRV_RTDMAC_REG_ADDR_DMAC0);
BUILD_ASSERT(DMAC_PUBLIC_BASE == DRV_RTDMAC_REG_ADDR_DMACP0);
BUILD_ASSERT(DT_PROP_LEN(M2M_DMAC, clocks) == 1 && DT_CLOCKS_HAS_NAME(M2M_DMAC, mod_clk));
BUILD_ASSERT(M2M_TRANSFER_UNIT == 4U && M2M_COPY_BYTES % M2M_TRANSFER_UNIT == 0U);

static const struct device *const dma_clock =
	DEVICE_DT_GET(DT_CLOCKS_CTLR_BY_NAME(M2M_DMAC, mod_clk));
static const rcar_generic_clk_t dma_clk = RCAR_DT_CLOCKS_CELL_BY_NAME(M2M_DMAC, mod_clk);

static enum x5h_m2m_terminal dma_terminal(uint32_t chcr, uint32_t dmor)
{
	if ((dmor & DRV_RTDMAC_REG_RDMOR_DME) == 0U ||
	    (chcr & (DRV_RTDMAC_REG_RDMCHCR_DPM | DRV_RTDMAC_REG_RDMCHCR_DSE)) != 0U) {
		return M2M_DMA_INVALID;
	}
	if ((chcr & DRV_RTDMAC_REG_RDMCHCR_CAE) != 0U || (dmor & DRV_RTDMAC_REG_RDMOR_AE) != 0U) {
		/* Aggregate AE is attributable only with exclusive RT-DMAC0 ownership. */
		return M2M_DMA_ADDRESS_ERROR;
	}
	return (chcr & DRV_RTDMAC_REG_RDMCHCR_TE) != 0U ? M2M_DMA_COMPLETE : M2M_DMA_PENDING;
}

enum x5h_m2m_terminal x5h_smmu_m2m_dma_terminal(void)
{
	uint32_t chcr = R_RTDMAC_Get_RDMCHCR(RT_DMAC0, M2M_CHANNEL);
	uint32_t dmor = R_RTDMAC_Get_RDMOR(DMAC_PUBLIC_INDEX);

	return dma_terminal(chcr, dmor);
}

int x5h_smmu_m2m_dma_idle(void)
{
	uint32_t dmor = R_RTDMAC_Get_RDMOR(DMAC_PUBLIC_INDEX);
	uint32_t chcr = R_RTDMAC_Get_RDMCHCR(RT_DMAC0, M2M_CHANNEL);

	if ((dmor & DRV_RTDMAC_REG_RDMOR_AE) != 0U) {
		return -EIO;
	}
	return (dmor & DRV_RTDMAC_REG_RDMOR_DME) != 0U &&
		       (chcr & DMAC_PENDING_FLAGS) == 0U ? 0 : -EBUSY;
}

int x5h_smmu_m2m_dma_prepare(void)
{
	clock_control_subsys_t sub = RCAR_CLOCK_SUBSYS(dma_clk);
	uint32_t dmor;
	uint32_t chcr;
	uint32_t security;
	int ret;

	if (!device_is_ready(dma_clock)) {
		return -ENODEV;
	}
	if (clock_control_get_status(dma_clock, sub) != CLOCK_CONTROL_STATUS_ON) {
		ret = clock_control_on(dma_clock, sub);
		if (ret != 0 && ret != -EALREADY) {
			LOG_ERR("RT-DMAC0 module clock enable failed (%d)", ret);
			return ret;
		}
		if (clock_control_get_status(dma_clock, sub) != CLOCK_CONTROL_STATUS_ON) {
			LOG_ERR("RT-DMAC0 module clock ON not confirmed; no RT-DMAC MMIO");
			return -EIO;
		}
	}

	/* Check the channel security state before accessing its control registers. */
	security = sys_read32(DMAC_CHANNEL_REG(RDMSEC));
	if ((security & DMAC_RDMSEC_SECURE) != 0U) {
		LOG_ERR("RT-DMAC0 channel %u is Secure (RDMSEC=0x%08x)", M2M_CHANNEL, security);
		return -EACCES;
	}

	/* Boot must already have handed over an idle controller and released reset. */
	dmor = R_RTDMAC_Get_RDMOR(DMAC_PUBLIC_INDEX);
	chcr = R_RTDMAC_Get_RDMCHCR(RT_DMAC0, M2M_CHANNEL);
	if ((dmor & DRV_RTDMAC_REG_RDMOR_AE) != 0U || (chcr & DMAC_PENDING_FLAGS) != 0U) {
		LOG_ERR("RT-DMAC0 handover not idle: RDMOR=0x%08x CH1 RDMCHCR=0x%08x", dmor, chcr);
		return -EBUSY;
	}
	if ((dmor & DRV_RTDMAC_REG_RDMOR_DME) == 0U &&
	    R_DMAC_RcarDmacCtrlInit(RT_DMAC0, DRV_RTDMAC_PRIO_FIX) != drv_OK) {
		return -EIO;
	}
	return x5h_smmu_m2m_dma_idle();
}

int x5h_smmu_m2m_dma_start(uint64_t src, uint64_t dst)
{
	rDmacCfg_t cfg = {
		.mSrcAddr = src,
		.mDestAddr = dst,
		.mTransferCount = M2M_COPY_BYTES / M2M_TRANSFER_UNIT,
		.mDMAMode = DRV_DMAC_DMA_NO_DESCRIPTOR,
		.mSrcAddrMode = DRV_RTDMAC_ADDR_INCREMENTED,
		.mDestAddrMode = DRV_RTDMAC_ADDR_INCREMENTED,
		.mTransferUnit = DRV_RTDMAC_TRANS_UNIT_4BYTE,
		.mResource = DRV_RTDMAC_MEMORY,
		.mLowSpeed = DRV_RTDMAC_SPEED_NORMAL,
	};
	regRDMCHCR_t chcr;
	unsigned int key;
	int ret = x5h_smmu_m2m_dma_idle();

	if (ret != 0) {
		return ret;
	}
	if (R_DMAC_RcarDmacExec(RT_DMAC0, M2M_CHANNEL, &cfg, NULL) != drv_OK) {
		return -EIO;
	}
	chcr.INT = R_RTDMAC_Get_RDMCHCR(RT_DMAC0, M2M_CHANNEL);
	if ((chcr.INT & (DMAC_PENDING_FLAGS | DRV_RTDMAC_REG_RDMCHCR_DPM)) != 0U) {
		return -EIO;
	}
	/* Zephyr's HAL configures the channel but does not set DE. Start without IRQs. */
	chcr.bit.IE = DRV_RTDMAC_RDMCHCR_IE_DISABLE;
	chcr.bit.CAIE = DRV_RTDMAC_RDMCHCR_CAIE_DISABLE;
	chcr.bit.DSIE = 0U;
	chcr.bit.DE = DRV_RTDMAC_RDMCHCR_DE_ENABLE;

	key = irq_lock();
	if (!x5h_smmu_m2m_stopped()) {
		barrier_dsync_fence_full();
		sys_write32(chcr.INT, DMAC_CHANNEL_CR);
	} else {
		ret = -ESHUTDOWN;
	}
	irq_unlock(key);
	return ret;
}

int x5h_smmu_m2m_dma_disable(void)
{
	if ((R_RTDMAC_Get_RDMCHCR(RT_DMAC0, M2M_CHANNEL) & DRV_RTDMAC_REG_RDMCHCR_DE) != 0U &&
	    R_RTDMAC_Clear_RDMCHCR_DE(RT_DMAC0, M2M_CHANNEL) != drv_OK) {
		return -EIO;
	}
	barrier_dsync_fence_full();
	return 0;
}

int x5h_smmu_m2m_dma_finish(enum x5h_m2m_terminal terminal, uint32_t timeout_ms)
{
	uint32_t chcr = R_RTDMAC_Get_RDMCHCR(RT_DMAC0, M2M_CHANNEL);
	uint32_t dmor = R_RTDMAC_Get_RDMOR(DMAC_PUBLIC_INDEX);
	const int64_t deadline = k_uptime_get() + timeout_ms;
	int ret;

	if ((terminal != M2M_DMA_COMPLETE && terminal != M2M_DMA_ADDRESS_ERROR) ||
	    dma_terminal(chcr, dmor) != terminal) {
		return -EIO;
	}
	ret = x5h_smmu_m2m_dma_disable();
	if (ret != 0) {
		return ret;
	}
	if ((chcr & DRV_RTDMAC_REG_RDMCHCR_CAE) != 0U) {
		R_RTDMAC_Clear_RDMCHCR_CAE(RT_DMAC0, M2M_CHANNEL);
	}
	if ((chcr & DRV_RTDMAC_REG_RDMCHCR_TE) != 0U) {
		R_RTDMAC_Clear_RDMCHCR_TE(RT_DMAC0, M2M_CHANNEL);
	}
	if (terminal == M2M_DMA_ADDRESS_ERROR) {
		regRDMOR_t mode = {.INT = R_RTDMAC_Get_RDMOR(DMAC_PUBLIC_INDEX)};

		if (mode.bit.AE != 0U) {
			/* Clear only the correlated error on this exclusively owned controller. */
			mode.bit.AE = DRV_RTDMAC_RDMOR_AE_CLEAR;
			sys_write16(mode.INT, DMAC_PUBLIC_BASE + RDMOR);
		}
	}

	/* The approved board contract must establish drain, not DE readback alone. */
	do {
		if (x5h_smmu_m2m_stopped()) {
			return -ESHUTDOWN;
		}
		barrier_dsync_fence_full();
		ret = x5h_smmu_m2m_dma_idle();
		if (ret == 0) {
			return 0;
		}
		k_msleep(1);
	} while (k_uptime_get() < deadline);
	return -ETIMEDOUT;
}
