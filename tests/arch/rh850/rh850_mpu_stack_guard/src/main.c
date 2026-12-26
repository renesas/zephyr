/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * FR-3.1, FR-3.2: write one word into a stack guard, as
 * tests/arch/riscv/pmp/isr-stack-guard. The guard is the first
 * ARCH_KERNEL_STACK_RESERVED bytes of a kernel stack object. The fatal error
 * handler passes only if the fault was expected and the reason is
 * K_ERR_STACK_CHK_FAIL, then halts.
 *
 * STACK_GUARD_TEST_BOOT: the write is done from a PRE_KERNEL_2 init function,
 * before the first thread switch, so it cannot be a ztest case. The handler
 * passes only if the fault is also taken before the kernel has started.
 */

#include <kernel_internal.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/fatal.h>
#include <zephyr/tc_util.h>
#include <zephyr/ztest.h>

#ifndef STACK_GUARD_TEST_FUNC_IDX
#define STACK_GUARD_TEST_FUNC_IDX 0
#endif

#ifdef STACK_GUARD_TEST_BOOT
#define STACK_GUARD_TEST_NAME "test_boot_isr_stack_guard"
#else
#define STACK_GUARD_TEST_NAME "test_stack_guard"
#endif

static volatile bool valid_fault;

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *pEsf)
{
	int rv = TC_PASS;

	ARG_UNUSED(pEsf);

	TC_PRINT("Caught system error -- reason %u, expected %u, fault expected %d\n", reason,
		 (unsigned int)K_ERR_STACK_CHK_FAIL, (int)valid_fault);
	if (!valid_fault) {
		TC_PRINT("Fatal error was unexpected, aborting...\n");
		rv = TC_FAIL;
	} else if (reason != K_ERR_STACK_CHK_FAIL) {
		TC_PRINT("Unexpected reason\n");
		rv = TC_FAIL;
	}
#ifdef STACK_GUARD_TEST_BOOT
	else if (!k_is_pre_kernel()) {
		TC_PRINT("Fault not taken during boot\n");
		rv = TC_FAIL;
	}
#endif /* STACK_GUARD_TEST_BOOT */
	TC_END_RESULT_CUSTOM(rv, STACK_GUARD_TEST_NAME);
	TC_END_REPORT(rv);

	k_fatal_halt(reason);
}

#ifdef CONFIG_MPU_STACK_GUARD

static void write_guard(uintptr_t addr)
{
	volatile uint32_t *guard = (volatile uint32_t *)addr;

	valid_fault = true;
	*guard = 42U;
}

/* 0: interrupt-stack guard, start of z_interrupt_stacks[0] (FR-3.2). */
static void check_isr_stack_guard(void)
{
	write_guard((uintptr_t)z_interrupt_stacks[0]);
}

/* 1: guard of the current thread (FR-3.1). */
static void check_main_stack_guard(void)
{
	struct k_thread *current_thread_ptr = k_current_get();

	write_guard(current_thread_ptr->stack_info.start - K_KERNEL_STACK_RESERVED);
}

#ifdef STACK_GUARD_TEST_BOOT
/*
 * Interrupt-stack guard during boot (FR-3.2): PRE_KERNEL_2 runs on the
 * interrupt stack, before the first thread switch. The stack pointer is near
 * the top of the interrupt stack, far from the guard. If the write does not
 * fault, stop here: the ztest case would otherwise fault later and pass.
 */
static int boot_isr_stack_guard(void)
{
	TC_START(STACK_GUARD_TEST_NAME);
	write_guard((uintptr_t)z_interrupt_stacks[0]);

	TC_PRINT("Write to the interrupt-stack guard during boot did not fault\n");
	TC_END_RESULT_CUSTOM(TC_FAIL, STACK_GUARD_TEST_NAME);
	TC_END_REPORT(TC_FAIL);
	k_fatal_halt(K_ERR_KERNEL_PANIC);

	return 0;
}

SYS_INIT(boot_isr_stack_guard, PRE_KERNEL_2, 99);
#endif /* STACK_GUARD_TEST_BOOT */

#else /* CONFIG_MPU_STACK_GUARD */

static void check_isr_stack_guard(void)
{
	ztest_test_skip();
}

static void check_main_stack_guard(void)
{
	ztest_test_skip();
}

#endif /* CONFIG_MPU_STACK_GUARD */

typedef void (*stack_guard_test_func_t)(void);

static const stack_guard_test_func_t stack_guard_test_func[] = {
	check_isr_stack_guard,
	check_main_stack_guard,
};

BUILD_ASSERT((STACK_GUARD_TEST_FUNC_IDX >= 0) &&
	     (STACK_GUARD_TEST_FUNC_IDX < ARRAY_SIZE(stack_guard_test_func)),
	     "STACK_GUARD_TEST_FUNC_IDX out of range");

/**
 * @brief Verify the RH850 MPU stack guards.
 * @details Write one word into a guard to trigger a fatal error.
 */
ZTEST(rh850_mpu_stack_guard, test_stack_guard)
{
	stack_guard_test_func[STACK_GUARD_TEST_FUNC_IDX]();

	zassert_unreachable("Write to stack guard did not fault");
	TC_END_REPORT(TC_FAIL);
}

ZTEST_SUITE(rh850_mpu_stack_guard, NULL, NULL, NULL, NULL, NULL);
