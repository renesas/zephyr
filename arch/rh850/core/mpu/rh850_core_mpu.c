/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief RH850 MPU stack guard geometry, no hardware access
 *
 * The RH850 MPU grants access when any region allows it (OR policy), so a
 * guard is a no-access hole that no region covers. With CONFIG_MPU_STACK_GUARD
 * system RAM is granted by regions split around two holes: the guard of the
 * thread about to run and the guard of the ISR stack.
 *
 * Guard positions are derived, never stored:
 *   thread guard = [stack_info.start - guard, stack_info.start)
 *   ISR guard    = [z_interrupt_stacks[current CPU], + guard)
 * A guard is used only when it lies inside zephyr,sram.
 */

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/arch/exception.h>
#include <kernel_internal.h>

#include <mpu/rh850_mpu.h>

#define GUARD_SIZE ((uint32_t)Z_RH850_STACK_GUARD_SIZE)

BUILD_ASSERT((CONFIG_RH850_MPU_STACK_GUARD_SIZE %
	      CONFIG_RH850_MPU_REGION_MIN_ALIGN_AND_SIZE) == 0,
	     "stack guard size must be a multiple of the MPU granularity");
BUILD_ASSERT(CONFIG_RH850_MPU_STACK_GUARD_SIZE >= sizeof(struct arch_esf),
	     "guard smaller than the exception frame can be jumped over by PREPARE");

/* Every switch path reloads the RAM pieces; arch_swap() is not implemented. */
BUILD_ASSERT(IS_ENABLED(CONFIG_USE_SWITCH),
	     "RH850 MPU switch hook requires USE_SWITCH; arch_swap path is not hooked");

/* USERSPACE=n stack-object layout. */
BUILD_ASSERT(K_THREAD_STACK_RESERVED == ARCH_KERNEL_STACK_RESERVED,
	     "USERSPACE=n: thread and kernel stacks must reserve the same guard");
BUILD_ASSERT((ARCH_KERNEL_STACK_RESERVED % ARCH_STACK_PTR_ALIGN) == 0,
	     "stack buffer must start 4-byte aligned");

/* reset.S computes the boot SP with these values. */
BUILD_ASSERT(K_KERNEL_STACK_RESERVED == CONFIG_RH850_MPU_STACK_GUARD_SIZE,
	     "reset.S boot SP assumes reserved area == guard size");
BUILD_ASSERT(K_KERNEL_STACK_SIZEOF(z_interrupt_stacks[0]) == CONFIG_ISR_STACK_SIZE,
	     "reset.S boot SP assumes the ISR buffer is exactly CONFIG_ISR_STACK_SIZE");

const uint32_t z_rh850_mpu_sram_start = DT_REG_ADDR(DT_CHOSEN(zephyr_sram));
const uint32_t z_rh850_mpu_sram_size = DT_REG_SIZE(DT_CHOSEN(zephyr_sram));

/* Guard [base, base + GUARD_SIZE) must be aligned and fully inside system RAM. */
static bool guard_is_valid(uint32_t base)
{
	if ((base == 0U) || ((base % CONFIG_RH850_MPU_REGION_MIN_ALIGN_AND_SIZE) != 0U)) {
		return false;
	}

	if ((base < z_rh850_mpu_sram_start) || (z_rh850_mpu_sram_size < GUARD_SIZE)) {
		return false;
	}

	return (base - z_rh850_mpu_sram_start) <= (z_rh850_mpu_sram_size - GUARD_SIZE);
}

uint32_t z_rh850_mpu_guard_start(const struct k_thread *thread)
{
	uint32_t start;

	if ((thread == NULL) || (thread->stack_info.start < GUARD_SIZE)) {
		return 0U;
	}

	start = (uint32_t)thread->stack_info.start - GUARD_SIZE;

	return guard_is_valid(start) ? start : 0U;
}

#if defined(CONFIG_SMP)
/* Interrupt stack top of each PE, indexed by hardware PEID; read by switch.S. */
uintptr_t z_rh850_mpu_irq_stack_top[RH850_MAX_NUM_PE];

void z_rh850_mpu_irq_stack_set(unsigned int cpu_num)
{
	z_rh850_mpu_irq_stack_top[rh850_get_core_id()] =
		(uintptr_t)(K_KERNEL_STACK_BUFFER(z_interrupt_stacks[cpu_num]) +
			    K_KERNEL_STACK_SIZEOF(z_interrupt_stacks[cpu_num]));
}
#endif /* CONFIG_SMP */

uint32_t z_rh850_mpu_isr_guard_start(void)
{
	uint32_t start = (uint32_t)(uintptr_t)z_interrupt_stacks[arch_curr_cpu()->id];

	return guard_is_valid(start) ? start : 0U;
}

static bool in_guard(uint32_t guard, uint32_t addr)
{
	return (guard != 0U) && (addr >= guard) && ((addr - guard) < GUARD_SIZE);
}

bool z_rh850_mpu_stack_guard_hit(const struct k_thread *thread, uint32_t addr)
{
	return in_guard(z_rh850_mpu_guard_start(thread), addr) ||
	       in_guard(z_rh850_mpu_isr_guard_start(), addr);
}

uint8_t z_rh850_mpu_ram_pieces(const struct k_thread *thread,
			       struct rh850_mpu_region out[RH850_MPU_RAM_PIECES])
{
	uint32_t g[2] = { z_rh850_mpu_guard_start(thread), z_rh850_mpu_isr_guard_start() };
	uint32_t lo = z_rh850_mpu_sram_start;
	uint32_t end = z_rh850_mpu_sram_start + z_rh850_mpu_sram_size;
	uint8_t n = 0U;

	/* Sort the two guards by address. */
	if (g[0] > g[1]) {
		uint32_t t = g[0];

		g[0] = g[1];
		g[1] = t;
	}

	for (uint8_t i = 0U; i < 2U; i++) {
		/* Skip a missing guard, or one overlapping the previous hole. */
		if ((g[i] == 0U) || (g[i] < lo)) {
			continue;
		}

		out[n].name = "sram";
		out[n].base = lo;
		out[n].size = g[i] - lo; /* may be 0: guard at the start of RAM */
		out[n].attr = RH850_MPU_REGION_RAM_ATTR;
		n++;
		lo = g[i] + GUARD_SIZE;
	}

	out[n].name = "sram";
	out[n].base = lo;
	out[n].size = end - lo;
	out[n].attr = RH850_MPU_REGION_RAM_ATTR;
	n++;

	/* out[0] always starts at sram_start: it is loaded into dynamic slot d0. */
	return n;
}

/*
 * Context-switch hook: the region list is computed here, nothing is stored
 * per thread. The list is static, not on the incoming stack.
 */
void z_rh850_mpu_thread_switch(struct k_thread *thread)
{
	static struct rh850_mpu_region dyn[CONFIG_MP_MAX_NUM_CPUS][RH850_MPU_RAM_PIECES];
	struct rh850_mpu_region *list;
	uint8_t n;

	/*
	 * Fail closed (FR-3.1, DECISION-rh850-mpu-stack-guard-fail-closed.md):
	 * a stack placed outside zephyr,sram gets no guard, so an overflow of
	 * it would not raise a fault; if the stack also lies inside another
	 * writable region the overflow is silent. Do not run a supervisor
	 * thread whose overflow cannot be detected.
	 */
	if ((thread != NULL) && (z_rh850_mpu_guard_start(thread) == 0U)) {
		(void)arch_irq_lock();
		for (;;) {
		}
	}

	list = dyn[arch_curr_cpu()->id];
	n = z_rh850_mpu_ram_pieces(thread, list);

	if (rh850_core_mpu_configure_dynamic_regions(list, n) != 0) {
		/* Kernel bug: never run a thread with an unknown RAM map. */
		(void)arch_irq_lock();
		for (;;) {
		}
	}
}

void z_rh850_mpu_switch_current(void)
{
	z_rh850_mpu_thread_switch(arch_curr_cpu()->current);
}
