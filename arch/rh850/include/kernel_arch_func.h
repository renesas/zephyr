/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_ARCH_RH850_INCLUDE_KERNEL_ARCH_FUNC_H_
#define ZEPHYR_ARCH_RH850_INCLUDE_KERNEL_ARCH_FUNC_H_

#ifndef _ASMLANGUAGE
#include <kernel_arch_data.h>
#include <zephyr/platform/hooks.h>

#ifdef __cplusplus
extern "C" {
#endif

extern void z_rh850_arch_switch_thread(void *switch_to, void **switched_from);

static ALWAYS_INLINE void arch_kernel_init(void)
{
#ifdef CONFIG_SMP
	/*
	 * Map hardware PEID <-> logical CPU. CPU0 is the boot PE, CPU1..n are
	 * the other enabled PEs in devicetree order. arch_curr_cpu() uses
	 * rh850_peid_to_cpu[]; the startup tables in smp.c/reset.S are indexed
	 * by PEID.
	 */
	const uint32_t primary_peid = rh850_get_core_id();

	/* CPU0 = primary PE */
	_kernel.cpus[0].arch.peid = primary_peid;
	_kernel.cpus[0].arch.online = true;
	rh850_peid_to_cpu[primary_peid] = 0U;

#if CONFIG_MP_MAX_NUM_CPUS > 1
	const uint32_t cpu_peid[] = {
		DT_FOREACH_CPU_STATUS_OKAY_SEP(DT_REG_ADDR, (,))
	};
	unsigned int cpu = 1;

	/* Assign enabled secondary PEs only */
	for (unsigned int i = 0;
	     i < ARRAY_SIZE(cpu_peid) && cpu < CONFIG_MP_MAX_NUM_CPUS;
	     i++) {

		/* Primary PE is already mapped to logical CPU0 */
		if (cpu_peid[i] == primary_peid) {
			continue;
		}

		/* online stays false (.bss) until arch_secondary_cpu_init() */
		_kernel.cpus[cpu].arch.peid = cpu_peid[i];
		rh850_peid_to_cpu[cpu_peid[i]] = cpu;

		cpu++;
	}
#endif /* CONFIG_MP_MAX_NUM_CPUS > 1 */
#endif /* CONFIG_SMP */

#ifdef CONFIG_SOC_PER_CORE_INIT_HOOK
	soc_per_core_init_hook();
#endif
}

static ALWAYS_INLINE bool arch_is_in_isr(void)
{
#ifdef CONFIG_SMP
	/* Lock local IRQs so the thread cannot migrate between reading
	 * the CPU id and reading that CPU's nested count.
	 */
	unsigned int key = arch_irq_lock();
	bool ret = arch_curr_cpu()->nested != 0U;

	arch_irq_unlock(key);
	return ret;
#else
	return (arch_curr_cpu()->nested != 0U);
#endif
}

static inline void arch_switch(void *switch_to, void **switched_from)
{
	z_rh850_arch_switch_thread(switch_to, switched_from);
}

#ifdef __cplusplus
}
#endif

#endif /* _ASMLANGUAGE */

#endif /* ZEPHYR_ARCH_RH850_INCLUDE_KERNEL_ARCH_FUNC_H_ */
