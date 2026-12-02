/*
 * Copyright (c) 2025 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/init.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/cache.h>
#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/platform/hooks.h>
#include <zephyr/sys/barrier.h>

extern char _vector_start[];

void soc_reset_hook(void)
{
	/* Enable i-cache and d-cache */
	sys_cache_instr_enable();
	sys_cache_data_enable();

	/* Signals if the Cortex-A9 processor is taking part in coherency or not.
	 * In uniprocessor configurations, if this bit is set, then Inner Cacheable Shared
	 * is treated as Cacheable. The reset value is zero.
	 */
	__set_ACTLR(__get_ACTLR() | ACTLR_SMP_Msk);
	barrier_dsync_fence_full();
	barrier_isync_fence_full();

	/*
	 * Follow ARM Cortex-A Series (Armv7-A) Programmer’s Guide:
	 * Branch Prediction Enable -> Enable D-side Prefetch
	 */
	L1C_InvalidateBTAC();
	L1C_EnableBTAC();
	__set_ACTLR(__get_ACTLR() | ACTLR_L1PE_Msk);
	barrier_isync_fence_full();
}

void relocate_vector_table(void)
{
#if defined(CONFIG_XIP) && (CONFIG_FLASH_BASE_ADDRESS != 0) ||                                     \
	!defined(CONFIG_XIP) && (DT_CHOSEN_SRAM_ADDR != 0)
	write_sctlr(read_sctlr() & ~HIVECS);
#elif defined(CONFIG_SW_VECTOR_RELAY) || defined(CONFIG_SW_VECTOR_RELAY_CLIENT)
	_vector_table_pointer = _vector_start;
#endif
	__set_VBAR(POINTER_TO_UINT(_vector_start));
}
