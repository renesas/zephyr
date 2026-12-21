/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/cache.h>
#include <zephyr/linker/linker-defs.h>
#include <stdint.h>

#define TCM_ADDR_ALIGNED_8K 0xFFFFE000U
#define TCM_SIZE_32K        (0x6U << 2)
#define TCM_ENABLE          (0x1u << 0)
#define TCM_BANK_SIZE       KB(32)

void soc_early_init_hook(void)
{
	/* Enable instruction cache */
	sys_cache_instr_enable();

	/* Enable data cache */
	sys_cache_data_enable();

	barrier_dsync_fence_full();
	barrier_isync_fence_full();
}

#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_itcm))
#define ITCM_NODE DT_CHOSEN(zephyr_itcm)
BUILD_ASSERT(DT_REG_SIZE(ITCM_NODE) == 2U * TCM_BANK_SIZE, "ITCM is ATCM + CTCM (64 KB)");
BUILD_ASSERT((DT_REG_ADDR(ITCM_NODE) % TCM_BANK_SIZE) == 0U, "TCM base must be size aligned");
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_dtcm))
#define DTCM_NODE DT_CHOSEN(zephyr_dtcm)
BUILD_ASSERT(DT_REG_SIZE(DTCM_NODE) == TCM_BANK_SIZE, "DTCM is the BTCM (32 KB)");
BUILD_ASSERT((DT_REG_ADDR(DTCM_NODE) % TCM_BANK_SIZE) == 0U, "TCM base must be size aligned");
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_itcm)) ||                                             \
	DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_dtcm))
/*
 * With ECC, a TCM chunk must be written whole by an aligned 64-bit store before
 * any narrower access (Cortex-R52 TRM, "Preloading TCMs with ECC"). STRD is
 * issued explicitly since the FPU is not init yet.
 */
static ALWAYS_INLINE void tcm_zero(uintptr_t base, size_t size)
{
	const uint64_t zero = 0U;
	uint64_t *dst = (uint64_t *)base;

	for (size_t i = 0; i < size / sizeof(uint64_t); i++) {
		__asm__ volatile("strd %0, %H0, [%1]\n" : : "r"(zero), "r"(&dst[i]) : "memory");
	}
}

/* Byte loop: memcpy() may itself be placed in the ITCM, which is not loaded yet */
static ALWAYS_INLINE void tcm_load(char *dst, const char *src, size_t len)
{
	volatile char *to = dst;
	const volatile char *from = src;

	if (IS_ENABLED(CONFIG_XIP)) {
		/* arch_data_copy() loads the TCM sections */
		return;
	}

	for (size_t i = 0; i < len; i++) {
		to[i] = from[i];
	}
}
#endif

/*
 * Runs before z_prep_c(): map the TCMs, preload them and load .itcm and
 * .dtcm_data, so that arch_bss_zero() and all later code can use them.
 */
void soc_reset_hook(void)
{
#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_itcm))
	/* Configure TCM: ATCM and CTCM back to back hold the ITCM */
	uint32_t itcm_addr_aligned = DT_REG_ADDR(ITCM_NODE) & TCM_ADDR_ALIGNED_8K;
	uint32_t atcm = itcm_addr_aligned | TCM_SIZE_32K | TCM_ENABLE;
	uint32_t ctcm = (itcm_addr_aligned + TCM_BANK_SIZE) | TCM_SIZE_32K | TCM_ENABLE;

	__asm__ volatile("mcr p15, 0, %0, c9, c1, 0\n" : : "r"(atcm)); /* IMP_ATCMREGIONR */
	__asm__ volatile("mcr p15, 0, %0, c9, c1, 2\n" : : "r"(ctcm)); /* IMP_CTCMREGIONR */
#endif
#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_dtcm))
	/* Configure TCM: BTCM holds the DTCM */
	uint32_t dtcm_addr_aligned = DT_REG_ADDR(DTCM_NODE) & TCM_ADDR_ALIGNED_8K;
	uint32_t value = dtcm_addr_aligned | TCM_SIZE_32K | TCM_ENABLE;

	__asm__ volatile("mcr p15, 0, %0, c9, c1, 1\n" : : "r"(value)); /* IMP_BTCMREGIONR */
#endif
	barrier_dsync_fence_full();
	barrier_isync_fence_full();

#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_itcm))
	tcm_zero(DT_REG_ADDR(ITCM_NODE), DT_REG_SIZE(ITCM_NODE));
	tcm_load(__itcm_start, __itcm_load_start, (size_t)(__itcm_end - __itcm_start));
#endif
#if DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_dtcm))
	tcm_zero(DT_REG_ADDR(DTCM_NODE), DT_REG_SIZE(DTCM_NODE));
	tcm_load(__dtcm_data_start, __dtcm_data_load_start,
		 (size_t)(__dtcm_data_end - __dtcm_data_start));
#endif
	barrier_dsync_fence_full();
	barrier_isync_fence_full();
}
