/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/arch/exception.h>
#include <zephyr/kernel.h>
#include <kernel_arch_data.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(os, CONFIG_KERNEL_LOG_LEVEL);

#ifdef CONFIG_MPU_STACK_GUARD
#include <mpu/rh850_mpu.h>

BUILD_ASSERT((CONFIG_RH850_MPU_FAULT_STACK_SIZE % 4) == 0,
	     "CONFIG_RH850_MPU_FAULT_STACK_SIZE must be a multiple of 4");

#if defined(CONFIG_SMP)
/*
 * context_macros.inc indexes the MPU fault and IRQ stack state by PEID,
 * and ENTER_FE_FAULT_STACK only has branches for PEID < N (N <= 6, with
 * N = CONFIG_MP_MAX_NUM_CPUS). The started PEs must be PE0..PEn-1.
 */
#define RH850_PE_SELECTED(node)  + (DT_REG_ADDR(node) < CONFIG_MP_MAX_NUM_CPUS)

BUILD_ASSERT((CONFIG_MP_MAX_NUM_CPUS <= 6) &&
	     ((0 DT_FOREACH_CPU_STATUS_OKAY(RH850_PE_SELECTED)) ==
	      CONFIG_MP_MAX_NUM_CPUS),
	     "MPU stack guard needs PE0..PEn-1 enabled, n <= 6");
#endif /* CONFIG_SMP */

/* Per-PE MIP/MDP fault stack used when the interrupted SP may be in a guard. */
__aligned(4) uint8_t
	z_rh850_fault_stack[CONFIG_MP_MAX_NUM_CPUS][CONFIG_RH850_MPU_FAULT_STACK_SIZE];

/* Per PE: zero selects the fault-stack top; nested MIP/MDP keeps the current SP. */
uint32_t z_rh850_mpu_fault_depth[CONFIG_MP_MAX_NUM_CPUS];
#endif /* CONFIG_MPU_STACK_GUARD */

#ifdef CONFIG_EXCEPTION_DEBUG
static void dump_rh850_esf(const struct arch_esf *esf)
{
	EXCEPTION_DUMP(" CTPC:  0x%08x  CTPSW:  0x%08x", esf->ctpc, esf->ctpsw);
	EXCEPTION_DUMP(" EIWR/FEWR:  0x%08x  EIPC/FEPC:   0x%08x  EIPSW/FEPSW:  0x%08x", esf->eiwr,
		       esf->eipc, esf->eipsw);
	EXCEPTION_DUMP(" LP:    0x%08x", esf->lp);

#ifdef CONFIG_FXU
	EXCEPTION_DUMP(" FXXC:  0x%08x  FXSR:   0x%08x", esf->fxxc, esf->fxsr);
#endif

#ifdef CONFIG_FPU_SHARING
	EXCEPTION_DUMP(" FPEPC: 0x%08x  FPSR:   0x%08x", esf->fpepc, esf->fpsr);
#endif

	EXCEPTION_DUMP(" r30:   0x%08x  r29:    0x%08x  r28:    0x%08x", esf->r30, esf->r29,
		       esf->r28);
	EXCEPTION_DUMP(" r27:   0x%08x  r26:    0x%08x  r25:    0x%08x", esf->r27, esf->r26,
		       esf->r25);
	EXCEPTION_DUMP(" r24:   0x%08x  r23:    0x%08x  r22:    0x%08x", esf->r24, esf->r23,
		       esf->r22);
	EXCEPTION_DUMP(" r21:   0x%08x  r20:    0x%08x  r19:    0x%08x", esf->r21, esf->r20,
		       esf->r19);
	EXCEPTION_DUMP(" r18:   0x%08x  r17:    0x%08x  r16:    0x%08x", esf->r18, esf->r17,
		       esf->r16);
	EXCEPTION_DUMP(" r15:   0x%08x  r14:    0x%08x  r13:    0x%08x", esf->r15, esf->r14,
		       esf->r13);
	EXCEPTION_DUMP(" r12:   0x%08x  r11:    0x%08x  r10:    0x%08x", esf->r12, esf->r11,
		       esf->r10);
	EXCEPTION_DUMP(" r9:    0x%08x  r8:     0x%08x  r7:     0x%08x", esf->r9, esf->r8, esf->r7);
	EXCEPTION_DUMP(" r6:    0x%08x  r5:     0x%08x  r2:     0x%08x", esf->r6, esf->r5, esf->r2);
	EXCEPTION_DUMP(" r1:    0x%08x", esf->r1);
}
#endif

void z_rh850_fatal_error(const struct arch_esf *esf, unsigned int reason)
{
#ifdef CONFIG_EXCEPTION_DEBUG
	if (esf != NULL) {
		dump_rh850_esf(esf);
	}
#endif /* CONFIG_EXCEPTION_DEBUG */

	z_fatal_error(reason, esf);
}

/* MPU violation cause codes in FEIC[15:0] for SV/UM and HV modes. */
#define RH850_FEIC_CODE_MASK                0xFFFFU
#define RH850_FEIC_SV_UM_MIP                0x90U /* instruction fetch */
#define RH850_FEIC_HV_MIP                   0x98U
#define RH850_FEIC_SV_UM_MDP_OPERAND_ACCESS 0x91U /* operand access */
#define RH850_FEIC_HV_MDP_OPERAND_ACCESS    0x99U
#define RH850_FEIC_SV_UM_MDP_TABLE_REF      0x95U /* table read / register-bank save */
#define RH850_FEIC_HV_MDP_TABLE_REF         0x9DU

/* Detail bits FEIC[24:16]: UR16 UW17 UX18 SR19 SW20 SX21 RMW22 BL23 MS24. */
#define RH850_FEIC_DETAIL(feic)  (((feic) >> 16) & 0x1FFU)
#define RH850_FEIC_RMW           BIT(22) /* SET1/NOT1/CLR1/CAXI */
#define RH850_FEIC_BL            BIT(23) /* PREPARE/DISPOSE/PUSHSP/POPSP */
#define RH850_FEIC_MS            BIT(24) /* misaligned access */

static inline bool feic_is_mip(uint32_t code)
{
	return (code == RH850_FEIC_SV_UM_MIP) || (code == RH850_FEIC_HV_MIP);
}

static inline bool feic_is_mdp(uint32_t code)
{
	return (code == RH850_FEIC_SV_UM_MDP_OPERAND_ACCESS) ||
	       (code == RH850_FEIC_HV_MDP_OPERAND_ACCESS);
}

static inline bool feic_is_mdp_table(uint32_t code)
{
	return (code == RH850_FEIC_SV_UM_MDP_TABLE_REF) ||
	       (code == RH850_FEIC_HV_MDP_TABLE_REF);
}

void z_rh850_mpu_fault(const struct arch_esf *esf, uint32_t feic, uint32_t mea, uint32_t mei)
{
#ifdef CONFIG_EXCEPTION_DEBUG
	uint32_t code = feic & RH850_FEIC_CODE_MASK;
	const char *name = feic_is_mip(code)           ? "MIP"
			   : feic_is_mdp(code)           ? "MDP"
			   : feic_is_mdp_table(code) ? "MDP (table read / bank save)"
								: "unexpected FEIC";

	EXCEPTION_DUMP("***** MPU FAULT: %s (FEIC 0x%08x) *****", name, (unsigned int)feic);
	EXCEPTION_DUMP(" MEA:   0x%08x (%s)", (unsigned int)mea,
		       feic_is_mip(code) ? "faulting PC" : "access address");
	if (!feic_is_mip(code)) {
		EXCEPTION_DUMP(" MEI:   0x%08x  detail: 0x%03x%s%s%s", (unsigned int)mei,
			(unsigned int)RH850_FEIC_DETAIL(feic),
			((feic & RH850_FEIC_RMW) != 0U) ? " RMW" : "",
			((feic & RH850_FEIC_BL) != 0U) ? " BL" : "",
			((feic & RH850_FEIC_MS) != 0U) ? " MS" : "");
	}
#else
	ARG_UNUSED(feic);
	ARG_UNUSED(mea);
	ARG_UNUSED(mei);
#endif /* CONFIG_EXCEPTION_DEBUG */

	unsigned int reason = K_ERR_CPU_EXCEPTION;

#ifdef CONFIG_MPU_STACK_GUARD
	uint32_t fcode = feic & RH850_FEIC_CODE_MASK;

	/* MEA is primary because a failed block transfer does not update SP. */
	if (feic_is_mdp(fcode) &&
	    (z_rh850_mpu_stack_guard_hit(_current, mea) ||
	     z_rh850_mpu_stack_guard_hit(_current, esf->eiwr))) {
		reason = K_ERR_STACK_CHK_FAIL;
	}
#endif /* CONFIG_MPU_STACK_GUARD */

	/* 0x95/0x9D and unexpected codes are fatal CPU exceptions as well. */
	z_rh850_fatal_error(esf, reason);

	/* The scheduler is unavailable before cpu->irq_stack is initialized. */
	if (arch_curr_cpu()->irq_stack == NULL) {
		(void)arch_irq_lock();
		for (;;) {
		}
	}
}
