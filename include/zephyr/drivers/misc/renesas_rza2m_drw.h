/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZEPHYR_INCLUDE_DRIVERS_MISC_RENESAS_RZA2M_DRW_H_
#define ZEPHYR_INCLUDE_DRIVERS_MISC_RENESAS_RZA2M_DRW_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Transfer a used target prefix from the CPU to D/AVE 2D.
 *
 * The calling thread must own the open D1 device, and the engine must be idle.
 * The entire allocation becomes GPU-owned. The following submission may access
 * only its first @p size bytes. The caller must use d1_mapvidmem() after hardware
 * completion before CPU access, including access outside the prefix. That mapping
 * invalidates the same cache lines and restores the default full-allocation span
 * for subsequent SDK transfers.
 *
 * @param ptr Base of a D1 allocation currently owned by the CPU.
 * @param size Nonzero used size, no larger than the allocation capacity.
 * @retval true Ownership transferred successfully.
 * @retval false Invalid allocation, size, device state, owner, or cache operation.
 */
bool rza2m_drw_d1_unmap_target(void *ptr, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MISC_RENESAS_RZA2M_DRW_H_ */
