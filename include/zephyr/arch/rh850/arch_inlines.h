/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_ARCH_RH850_INLINES_H
#define ZEPHYR_INCLUDE_ARCH_RH850_INLINES_H

#include <zephyr/kernel_structs.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>

static ALWAYS_INLINE uint32_t rh850_get_core_id(void)
{
	uint32_t peid;

	__asm__ volatile("stsr 0, %0, 2\n" : "=r"(peid) : : "memory");

	return (peid & 0x1FU); /* bits [4:0] is PEID */
}

#if defined(CONFIG_SMP)
/* One slot per hardware PE under /cpus; sizeof() = highest PEID + 1. */
#define Z_RH850_PE_SLOT(node) char UTIL_CAT(pe_, node)[DT_REG_ADDR(node) + 1];
union z_rh850_pe_slots {
	DT_FOREACH_CHILD(DT_PATH(cpus), Z_RH850_PE_SLOT)
};
#define RH850_MAX_NUM_PE sizeof(union z_rh850_pe_slots)

/* Hardware PEID -> logical CPU index (defined in smp.c). */
extern uint8_t rh850_peid_to_cpu[RH850_MAX_NUM_PE];
#endif

static ALWAYS_INLINE _cpu_t *arch_curr_cpu(void)
{
#if defined(CONFIG_SMP)
	uint32_t peid = rh850_get_core_id();

	__ASSERT(peid < RH850_MAX_NUM_PE, "Invalid PEID %u", peid);

	return &_kernel.cpus[rh850_peid_to_cpu[peid]];
#else
	return &_kernel.cpus[0];
#endif
}

static ALWAYS_INLINE unsigned int arch_num_cpus(void)
{
	return CONFIG_MP_MAX_NUM_CPUS;
}

static ALWAYS_INLINE uint32_t arch_proc_id(void)
{
	/*
	 * Placeholder implementation to be replaced with an architecture
	 * specific call to get processor ID
	 */
	return arch_curr_cpu()->id;
}

#endif /* ZEPHYR_INCLUDE_ARCH_RH850_INLINES_H */
