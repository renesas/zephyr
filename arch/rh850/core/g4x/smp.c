/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/platform/hooks.h>
#include <ipi.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/sys_io.h>
#if defined(CONFIG_RH850_MPU)
#include <mpu/rh850_mpu.h>
#endif

/* IPIR and BOOTCTRL are described in the SoC devicetree */
#define G4X_IPIR_NODE      DT_COMPAT_GET_ANY_STATUS_OKAY(renesas_rh850_ipir)
#define G4X_BOOTCTRL_NODE  DT_COMPAT_GET_ANY_STATUS_OKAY(renesas_rh850_bootctrl)

#if !DT_NODE_HAS_STATUS_OKAY(G4X_IPIR_NODE)
#error "SMP needs an enabled renesas,rh850-ipir devicetree node"
#endif

#if !DT_NODE_HAS_STATUS_OKAY(G4X_BOOTCTRL_NODE)
#error "SMP needs an enabled renesas,rh850-bootctrl devicetree node"
#endif

/* ---- IPIR hardware ---- */
#define IPIR_BASE        DT_REG_ADDR(G4X_IPIR_NODE)
#define IPIR_CH_STRIDE   0x20U
#define IPInENS(n)       (IPIR_BASE + 0x000U + IPIR_CH_STRIDE * (n))
#define IPInFLGS(n)      (IPIR_BASE + 0x004U + IPIR_CH_STRIDE * (n))
#define IPInFCLRS(n)     (IPIR_BASE + 0x008U + IPIR_CH_STRIDE * (n))
#define IPInREQS(n)      (IPIR_BASE + 0x010U + IPIR_CH_STRIDE * (n))

/* One bit per PE in the IPIR enable/flag/clear/request registers */
#define IPIR_PE_MASK     ((uint8_t)BIT_MASK(RH850_MAX_NUM_PE))

/* IPIR registers are accessed as 8-bit; reset.S keeps 3 PEID bits */
BUILD_ASSERT(RH850_MAX_NUM_PE <= 8U, "At most 8 PEs are supported");

#define G4X_BOOTCTRL     DT_REG_ADDR(G4X_BOOTCTRL_NODE)

/*
 * Minimum wait time between two PE start-up points (BOOTCTRL writes),
 * see HWUM "CPU's Startup Order".
 */
#define G4X_PE_START_DELAY_US  100U

/*
 * Scheduler IPI: IPIR channel 0, which raises INTIPIR0. The devicetree gives
 * the same INTC1 line and priority for every PE, so use the first entry.
 */
#define G4X_IPI_SCHED_CH    0U
#define G4X_IPI_SCHED_IRQ   DT_IRQN_BY_IDX(G4X_IPIR_NODE, 0)
#define G4X_IPI_SCHED_PRIO  DT_IRQ_BY_IDX(G4X_IPIR_NODE, 0, priority)

/*
 * The IPIR self registers (ENS/FLGS/FCLRS/REQS) are routed by the hardware to
 * the registers of the PE that accesses them (HWUM "Self Region").
 */
static inline void ipir_enable_senders(unsigned int ch, uint8_t m)
{
	sys_write8(m & IPIR_PE_MASK, IPInENS(ch));
}

static inline void ipir_request(uint32_t dst_peid, unsigned int ch)
{
	sys_write8((uint8_t)BIT(dst_peid), IPInREQS(ch));
}

static inline uint8_t ipir_flags(unsigned int ch)
{
	return sys_read8(IPInFLGS(ch)) & IPIR_PE_MASK;
}

static inline void ipir_clear(unsigned int ch, uint8_t m)
{
	sys_write8(m & IPIR_PE_MASK, IPInFCLRS(ch));
}

struct g4x_cpu_init {
	arch_cpustart_t fn;
	void *arg;
};

/*
 * Startup tables are indexed by hardware PEID, not by logical CPU number,
 * because reset.S only knows the PEID. g4x_cpu_sp, g4x_cpu_wake_flag and
 * g4x_num_pe are also read by reset.S.
 */
static volatile struct g4x_cpu_init g4x_cpu_init[RH850_MAX_NUM_PE];
volatile uintptr_t g4x_cpu_sp[RH850_MAX_NUM_PE];
volatile uint32_t g4x_cpu_wake_flag[RH850_MAX_NUM_PE];
static volatile uint32_t g4x_cpu_boot_flag[RH850_MAX_NUM_PE];
const uint32_t g4x_num_pe = RH850_MAX_NUM_PE;

/* Hardware PEID -> logical CPU index, filled in arch_kernel_init(). */
uint8_t rh850_peid_to_cpu[RH850_MAX_NUM_PE];

/*
 * Value written to g4x_cpu_wake_flag[peid] to release a parked PE. It is never
 * 0 (the .bss value), and reset.S compares against the same peid + 1.
 */
#define G4X_CPU_WAKE_VALUE(peid)  ((uint32_t)(peid) + 1U)

/* Count the enabled CPU nodes: expands to (1 + 1 + ...) */
#define G4X_CPU_ONE(node) 1

BUILD_ASSERT((DT_FOREACH_CPU_STATUS_OKAY_SEP(G4X_CPU_ONE, (+))) >= CONFIG_MP_MAX_NUM_CPUS,
	     "CONFIG_MP_MAX_NUM_CPUS exceeds the enabled CPU nodes");

/*
 * kernel/smp/smp.c reads zephyr,deferred-start by position among all cpu
 * nodes, while RH850 numbers only the enabled PEs, boot PE (PE0) first.
 * The RH850 SoC devicetrees list cpu@0..cpu@n in reg order, so both orders
 * match for logical CPUs 0..N-1 only if cpu@0..cpu@N-1 are all enabled
 * (N = CONFIG_MP_MAX_NUM_CPUS). With a gap there, no CPU may be deferred.
 */
#define G4X_CPU_GAP(node)                                                  \
	+ ((DT_REG_ADDR(node) < CONFIG_MP_MAX_NUM_CPUS) &&                 \
	   !DT_NODE_HAS_STATUS_OKAY(node))
#define G4X_CPU_DEFERRED(node)  + DT_PROP_OR(node, zephyr_deferred_start, 0)

BUILD_ASSERT(((0 DT_FOREACH_CPU(G4X_CPU_GAP)) == 0) ||
	     ((0 DT_FOREACH_CPU(G4X_CPU_DEFERRED)) == 0),
	     "zephyr,deferred-start needs cpu@0..cpu@N-1 enabled, "
	     "N = CONFIG_MP_MAX_NUM_CPUS");

static int g4x_cpu_id(uint32_t peid)
{
	for (int cpu = 0; cpu < arch_num_cpus(); cpu++) {
		if (_kernel.cpus[cpu].arch.peid == peid) {
			return cpu;
		}
	}

	return -1;
}

static void ipir_setup_receiver(void)
{
	uint8_t mask = 0U;

	for (int cpu = 0; cpu < arch_num_cpus(); cpu++) {
		mask |= (uint8_t)BIT(_kernel.cpus[cpu].arch.peid);
	}

	/*
	 * Drop any request left from an earlier run (warm reset, debugger
	 * reload) before enabling the senders (HWUM "IPIR Initial Setting").
	 */
	ipir_clear(G4X_IPI_SCHED_CH, IPIR_PE_MASK);
	ipir_enable_senders(G4X_IPI_SCHED_CH, mask);  /* accept from all enabled PEs */

	/*
	 * INTC1 is private to each PE and IRQ_CONNECT() only runs on the boot
	 * PE, so every PE has to set the IPI priority in its own INTC1.
	 */
	arch_irq_priority_set(G4X_IPI_SCHED_IRQ, G4X_IPI_SCHED_PRIO, 0);
	irq_enable(G4X_IPI_SCHED_IRQ);
}

void arch_cpu_start(int cpu_num, k_thread_stack_t *stack, int sz,
		    arch_cpustart_t fn, void *arg)
{
	uint32_t peid = _kernel.cpus[cpu_num].arch.peid;
	volatile uint32_t *boot_flag = &g4x_cpu_boot_flag[peid];

	__ASSERT(cpu_num > 0 && cpu_num < arch_num_cpus(),
		 "Invalid secondary CPU number");
	__ASSERT(peid < RH850_MAX_NUM_PE, "PEID outside startup table");

	g4x_cpu_init[peid].fn = fn;
	g4x_cpu_init[peid].arg = arg;
	g4x_cpu_sp[peid] = (uintptr_t)(K_KERNEL_STACK_BUFFER(stack) + sz);
	*boot_flag = 0U;

	/* Publish all startup data before releasing the parked PE. */
	barrier_dmem_fence_full();

	/* Store the wake flag last: reset.S reads the data above once it is set. */
	g4x_cpu_wake_flag[peid] = G4X_CPU_WAKE_VALUE(peid);

	barrier_dmem_fence_full();

	/* Wait 100 us between PE startups. */
	k_busy_wait(G4X_PE_START_DELAY_US);

	/* Release the PE only after RAM and startup data are initialized. */
	sys_write32(sys_read32(G4X_BOOTCTRL) | BIT(peid), G4X_BOOTCTRL);

	while (*boot_flag == 0U) {
		arch_nop();
	}

	barrier_dmem_fence_full();
}

/* Called by reset.S with the hardware PEID in the first argument register. */
FUNC_NORETURN void arch_secondary_cpu_init(uint32_t peid)
{
	int cpu_num = g4x_cpu_id(peid);
	arch_cpustart_t fn;
	void *arg;

	__ASSERT(cpu_num >= 0, "Unknown PEID");
	if (cpu_num < 0) {
		/*
		 * No logical CPU for this PE: the kernel cannot run here (no
		 * current thread, so no fatal error path). Park the PE.
		 */
		for (;;) {
			__asm__ volatile("halt");
		}
	}

	/* Consume stack/function/argument published by the primary PE. */
	barrier_dmem_fence_full();

#if defined(CONFIG_RH850_MPU)
	/* Fail closed: CPU0 keeps waiting for the boot flag of this PE. */
	if (z_rh850_mpu_init_secondary((unsigned int)cpu_num) != 0) {
		for (;;) {
			__asm__ volatile("halt");
		}
	}
#endif
	fn = g4x_cpu_init[peid].fn;
	arg = g4x_cpu_init[peid].arg;

	ipir_setup_receiver();        /* enable senders + IRQ on THIS PE */

	/*
	 * Only now may other PEs send IPIs to this PE (send_ipi() checks
	 * online): a request sent earlier would be dropped by the clear in
	 * ipir_setup_receiver().
	 */
	_kernel.cpus[cpu_num].arch.online = true;

#ifdef CONFIG_SOC_PER_CORE_INIT_HOOK
	soc_per_core_init_hook();
#endif
	barrier_dmem_fence_full();

	/* Acknowledge only this PE. A single global flag races with >2 CPUs. */
	g4x_cpu_boot_flag[peid] = 1U;
	barrier_dmem_fence_full();

	fn(arg);
	CODE_UNREACHABLE;
}

static void send_ipi(unsigned int ch, uint32_t cpu_bitmap)
{
	unsigned int current_cpu = arch_curr_cpu()->id;

	for (int cpu = 0; cpu < arch_num_cpus(); cpu++) {
		if ((cpu == current_cpu) || ((cpu_bitmap & BIT(cpu)) == 0U) ||
		    !_kernel.cpus[cpu].arch.online) {
			continue;
		}
		ipir_request(_kernel.cpus[cpu].arch.peid, ch);
	}
}

static void sched_ipi_handler(const void *unused)
{
	ARG_UNUSED(unused);

	/* Clear the IPIR request for this PE/channel */
	uint8_t senders = ipir_flags(G4X_IPI_SCHED_CH);  /* who raised to me */

	if (senders != 0U) {
		ipir_clear(G4X_IPI_SCHED_CH, senders);       /* clear FLG + REQ */
	}
	z_sched_ipi();
}

int arch_smp_init(void)
{
	IRQ_CONNECT(G4X_IPI_SCHED_IRQ, G4X_IPI_SCHED_PRIO, sched_ipi_handler, NULL, 0);
	ipir_setup_receiver();
	/* CPU0 is marked online in arch_kernel_init() */
	return 0;
}

void arch_sched_broadcast_ipi(void)
{
	send_ipi(G4X_IPI_SCHED_CH, IPI_ALL_CPUS_MASK);
}

void arch_sched_directed_ipi(uint32_t cpu_bitmap)
{
	send_ipi(G4X_IPI_SCHED_CH, cpu_bitmap);
}
