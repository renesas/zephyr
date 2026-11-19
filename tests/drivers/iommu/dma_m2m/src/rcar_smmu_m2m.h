/*
 * SPDX-FileCopyrightText: Copyright 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef RCAR_SMMU_M2M_H_
#define RCAR_SMMU_M2M_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/devicetree/dma.h>
#include <zephyr/drivers/iommu.h>

#define M2M_TEST_NODE DT_PATH(zephyr_user)
#define M2M_DMAC     DT_DMAS_CTLR_BY_IDX(M2M_TEST_NODE, 0)
#define M2M_SMMU     DT_PHANDLE_BY_IDX(M2M_TEST_NODE, iommus, 0)
#define M2M_CHANNEL  DT_DMAS_CELL_BY_IDX(M2M_TEST_NODE, 0, channel)
#define M2M_SLOT     DT_DMAS_CELL_BY_IDX(M2M_TEST_NODE, 0, slot)
#define M2M_SID      DT_PHA_BY_IDX(M2M_TEST_NODE, iommus, 0, stream_id)
#define M2M_PAGE     4096U
#define M2M_PAGES    3U
#define M2M_COPY_BYTES 64U
#define M2M_TRANSFER_UNIT 4U

enum x5h_m2m_terminal {
	M2M_DMA_PENDING,
	M2M_DMA_COMPLETE,
	M2M_DMA_ADDRESS_ERROR,
	M2M_DMA_INVALID,
};


int x5h_smmu_m2m_prepare(void);
int x5h_smmu_m2m_address(uint64_t *ram_pa);
int x5h_smmu_m2m_acquire(bool expect_attached);
bool x5h_smmu_m2m_stopped(void);
int x5h_smmu_m2m_submit(uint64_t src, uint64_t dst, bool expect_attached);
enum x5h_m2m_terminal x5h_smmu_m2m_dma_terminal(void);
int x5h_smmu_m2m_drain_and_release(enum x5h_m2m_terminal terminal, uint32_t timeout_ms);

/* Private app-only HAL operations; callers use the port gate. */
int x5h_smmu_m2m_dma_prepare(void);
int x5h_smmu_m2m_dma_idle(void);
int x5h_smmu_m2m_dma_start(uint64_t src, uint64_t dst);
int x5h_smmu_m2m_dma_finish(enum x5h_m2m_terminal terminal, uint32_t timeout_ms);
int x5h_smmu_m2m_dma_disable(void);

#endif /* RCAR_SMMU_M2M_H_ */
