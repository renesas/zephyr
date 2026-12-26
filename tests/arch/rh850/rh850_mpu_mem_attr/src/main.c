/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <zephyr/ztest_error_hook.h>
#include <zephyr/devicetree.h>
#include <string.h>

#define TEST_PATTERN 0xA5A55A5AU
#define EXEC_BUF_SIZE 32

#define NODE_ADDR(label) ((volatile uint32_t *)DT_REG_ADDR(DT_NODELABEL(label)))

/* Constant placed in code flash (zephyr,flash). */
static const uint32_t flash_word = TEST_PATTERN;

/* RAM buffer in zephyr,sram. */
static uint8_t exec_buf[EXEC_BUF_SIZE] __aligned(4);

static int __noinline add_one(int i)
{
	return i + 1;
}

/* Write that must raise MDP; the fault aborts the test thread. */
static void expect_write_fault(volatile uint32_t *addr)
{
	ztest_set_fault_valid(true);
	*addr = TEST_PATTERN;
	compiler_barrier();

	/* Only reached if no fault occurred. */
	ztest_test_fail();
}

/**
 * @brief An accepted node (SR | SW) grants supervisor read and write.
 */
ZTEST(rh850_mpu_mem_attr, test_accepted_node_rw)
{
	volatile uint32_t *addr = NODE_ADDR(region_rw);

	/* Write first, so the read never hits uninitialized RAM. */
	*addr = TEST_PATTERN;
	zassert_equal(*addr, TEST_PATTERN, "Read back from accepted node failed");
}

/**
 * @brief A node with arch bits outside UR..SX is skipped and grants nothing.
 */
ZTEST(rh850_mpu_mem_attr, test_unknown_bits_node_skipped)
{
	expect_write_fault(NODE_ADDR(region_unknown));
}

/**
 * @brief A node without RH850 bits uses no MPU slot.
 */
ZTEST(rh850_mpu_mem_attr, test_generic_node_no_slot)
{
	expect_write_fault(NODE_ADDR(region_generic));
}

/**
 * @brief A disabled node uses no MPU slot.
 */
ZTEST(rh850_mpu_mem_attr, test_disabled_node_no_slot)
{
	expect_write_fault(NODE_ADDR(region_disabled));
}

/**
 * @brief A node granting write over zephyr,flash is skipped (FR-1.2).
 */
ZTEST(rh850_mpu_mem_attr, test_flash_write_node_skipped)
{
	expect_write_fault((volatile uint32_t *)(uintptr_t)&flash_word);
}

/**
 * @brief A node granting execute over zephyr,sram is skipped (FR-1.2).
 */
ZTEST(rh850_mpu_mem_attr, test_sram_exec_node_skipped)
{
	int (*func)(int) = (int (*)(int))(uintptr_t)exec_buf;
	volatile int ret;

	memcpy(exec_buf, (const void *)(uintptr_t)add_one, EXEC_BUF_SIZE);

	ztest_set_fault_valid(true);
	ret = func(1);
	ARG_UNUSED(ret);

	/* Only reached if no fault occurred. */
	ztest_test_fail();
}

/**
 * @brief With the stack guard on, a node granting supervisor write over
 *        zephyr,sram is skipped and the thread stack guard stays not
 *        writable (FR-3.3).
 */
ZTEST(rh850_mpu_mem_attr, test_stack_guard_not_writable)
{
#if defined(CONFIG_MPU_STACK_GUARD)
	/* Thread guard = [stack_info.start - guard size, stack_info.start). */
	uintptr_t guard_word = k_current_get()->stack_info.start - sizeof(uint32_t);

	expect_write_fault((volatile uint32_t *)guard_word);
#else
	ztest_test_skip();
#endif
}

ZTEST_SUITE(rh850_mpu_mem_attr, NULL, NULL, NULL, NULL, NULL);
