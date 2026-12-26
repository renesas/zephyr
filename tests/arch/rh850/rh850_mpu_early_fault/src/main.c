/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * MPU fault (MDP write to code flash) raised from a PRE_KERNEL_1 init
 * function, before cpu->irq_stack is set by z_init_cpu(). Scenario
 * (tests.yaml): arch.rh850.mpu.mt.early-fault.
 * It cannot be a ztest case: the fault is taken before the kernel starts.
 *
 * The handler checks reason, MEA, irq_stack == 0 and an ESF inside SRAM.
 * The handler halts. Reaching main() means the fault returned into the
 * boot code: FAILED.
 */

#include <zephyr/kernel.h>
#include <zephyr/kernel_structs.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/fatal.h>
#include <zephyr/sys/printk.h>
#include <soc.h>

#define SRAM_NODE  DT_CHOSEN(zephyr_sram)
#define SRAM_START ((uintptr_t)DT_REG_ADDR(SRAM_NODE))
#define SRAM_END   (SRAM_START + (uintptr_t)DT_REG_SIZE(SRAM_NODE))

/* Values for the debugger. */
volatile int rh850_early_verdict = -1;
volatile uintptr_t rh850_early_irq_stack;
volatile uintptr_t rh850_early_esf;
volatile uint32_t rh850_early_mea;

static volatile bool fault_expected;

/* Read-only object in code flash (XIP). Not volatile: IAR places a const
 * volatile object in .data (RAM), where a write does not fault.
 */
static const uint32_t flash_word = 0x12345678U;

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	/* Read MEA first: nothing below may raise another MPU fault. */
	uint32_t mea = __get_MEA();
	uintptr_t irq_stack = (uintptr_t)_kernel.cpus[0].irq_stack;
	bool pass = fault_expected && (reason == K_ERR_CPU_EXCEPTION) &&
		    ((uintptr_t)mea == (uintptr_t)&flash_word) && (irq_stack == 0U) &&
		    (esf != NULL) && ((uintptr_t)esf >= SRAM_START) &&
		    ((uintptr_t)esf < SRAM_END);

	rh850_early_irq_stack = irq_stack;
	rh850_early_esf = (uintptr_t)esf;
	rh850_early_mea = mea;
	rh850_early_verdict = pass ? 0 : 1;

	printk("EARLY_FAULT reason %u irq_stack 0x%08x esf 0x%08x MEA 0x%08x\n", reason,
	       (unsigned int)irq_stack, (unsigned int)(uintptr_t)esf, (unsigned int)mea);
	printk("PROJECT EXECUTION %s\n", pass ? "SUCCESSFUL" : "FAILED");

	k_fatal_halt(reason);
}

/*
 * PRE_KERNEL_1 priority 90: after the UART (50) and the console (60); the
 * console is a PRE_KERNEL_1 init only with CONFIG_EARLY_CONSOLE=y (prj.conf).
 */
static int early_fault_init(void)
{
	volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)&flash_word;

	fault_expected = true;
	*p = 0xA5A5A5A5U;

	return 0;
}

SYS_INIT(early_fault_init, PRE_KERNEL_1, 90);

int main(void)
{
	printk("%s reached after the early fault\n", __func__);
	printk("PROJECT EXECUTION FAILED\n");

	return 0;
}
