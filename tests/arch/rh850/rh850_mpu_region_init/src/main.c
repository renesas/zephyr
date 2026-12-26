/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * FR-1.1, FR-1.5: read the MPU registers after boot and check them against
 * regions built by the test itself, independently of the driver: code flash
 * (zephyr,flash) and the peripheral window (design F1 section 4),
 * and the SPID attribute of every enabled slot (design F1 section 9).
 */

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/ztest.h>
#include <soc.h>
#include "bsp_mpu.h"
#include <mpu/rh850_mpu.h>

#define FLASH_NODE DT_CHOSEN(zephyr_flash)
#define FLASH_BASE ((uint32_t)DT_REG_ADDR(FLASH_NODE))
#define FLASH_SIZE ((uint32_t)DT_REG_SIZE(FLASH_NODE))

/* Peripheral window, from the "peripherals" devicetree node. */
#define PERIPH_NODE DT_NODELABEL(peripherals)
#define PERIPH_BASE ((uint32_t)DT_REG_ADDR(PERIPH_NODE))
#define PERIPH_SIZE ((uint32_t)DT_REG_SIZE(PERIPH_NODE))

#define MAX_SLOTS 32U

/* Bits 1 and 0 of MPLA / MPUA are not significant (HC-05). */
#define ADDR_MASK (~3U)

#define PERM_MASK                                                                  \
	(RH850_MPU_ATTR_UR | RH850_MPU_ATTR_UW | RH850_MPU_ATTR_UX | RH850_MPU_ATTR_SR | \
	 RH850_MPU_ATTR_SW | RH850_MPU_ATTR_SX)
#define USER_MASK (RH850_MPU_ATTR_UR | RH850_MPU_ATTR_UW | RH850_MPU_ATTR_UX)

#define RMPID_MASK BSP_MPU_RMPID_VALUE(0xFFU)
#define WMPID_MASK BSP_MPU_WMPID_VALUE(0xFFU)

struct slot {
	uint32_t mpla;
	uint32_t mpua;
	uint32_t mpat;
};

static struct slot slots[MAX_SLOTS];
static uint32_t num_slots;

static void snapshot(void)
{
	unsigned int key;

	num_slots = ((__get_MPCFG() & R_MPU_MPCFG_NMPUE_Msk) >> R_MPU_MPCFG_NMPUE_Pos) + 1U;
	zassert_true(num_slots <= MAX_SLOTS, "Unexpected slot count %u", num_slots);

	key = irq_lock();
	for (uint32_t i = 0U; i < num_slots; i++) {
		__set_MPIDX(i);
		/* MPLA, MPUA and MPAT need a sync after an MPIDX update (HC-09). */
		__SYNCP();
		__SYNCI();
		slots[i].mpla = __get_MPLA();
		slots[i].mpua = __get_MPUA();
		slots[i].mpat = __get_MPAT();
	}
	irq_unlock(key);
}

static bool slot_enabled(const struct slot *s)
{
	return (s->mpat & RH850_MPU_ATTR_E) != 0U;
}

/* Number of enabled slots that cover exactly [base, base + size) with perm. */
static uint32_t count_exact(uint32_t base, uint32_t size, uint32_t perm)
{
	uint32_t count = 0U;

	for (uint32_t i = 0U; i < num_slots; i++) {
		const struct slot *s = &slots[i];

		if (slot_enabled(s) && ((s->mpla & ADDR_MASK) == base) &&
		    ((s->mpua & ADDR_MASK) == (base + size - 4U)) &&
		    ((s->mpat & PERM_MASK) == perm)) {
			count++;
		}
	}

	return count;
}

ZTEST(rh850_mpu_region_init, test_mpm_svp)
{
	zassert_true((__get_MPM() & R_MPU_MPM_SVP_Msk) != 0U, "MPM.SVP is not set");
}

ZTEST(rh850_mpu_region_init, test_fixed_regions)
{
	snapshot();

	zassert_equal(count_exact(FLASH_BASE, FLASH_SIZE, RH850_MPU_ATTR_SR | RH850_MPU_ATTR_SX),
		      1U, "Code flash region missing or wrong");
	zassert_equal(count_exact(PERIPH_BASE, PERIPH_SIZE, RH850_MPU_ATTR_SR | RH850_MPU_ATTR_SW),
		      1U, "Peripheral region missing or wrong");
}

ZTEST(rh850_mpu_region_init, test_no_user_access)
{
	snapshot();

	for (uint32_t i = 0U; i < num_slots; i++) {
		if (slot_enabled(&slots[i])) {
			zassert_equal(slots[i].mpat & USER_MASK, 0U,
				      "Slot %u grants user access (MPAT 0x%08x)", i, slots[i].mpat);
		}
	}
}

ZTEST(rh850_mpu_region_init, test_flash_not_writable)
{
	const uint32_t flash_last = FLASH_BASE + FLASH_SIZE - 1U;

	snapshot();

	for (uint32_t i = 0U; i < num_slots; i++) {
		const struct slot *s = &slots[i];
		uint32_t lo = s->mpla & ADDR_MASK;
		uint32_t hi = s->mpua | 3U;

		if (!slot_enabled(s) || ((s->mpat & RH850_MPU_ATTR_SW) == 0U)) {
			continue;
		}
		zassert_false((lo <= flash_last) && (hi >= FLASH_BASE),
			      "Slot %u grants SW over code flash", i);
	}
}

#ifdef CONFIG_RH850_MPU_SPID_ACCESS_CONTROL
/* Configured SPIDs, built from Kconfig independently of the driver table. */
static const uint32_t spid_values[] = {
	CONFIG_RH850_MPU_SPID0,
#if CONFIG_RH850_MPU_SPID_NUM > 1
	CONFIG_RH850_MPU_SPID1,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 2
	CONFIG_RH850_MPU_SPID2,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 3
	CONFIG_RH850_MPU_SPID3,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 4
	CONFIG_RH850_MPU_SPID4,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 5
	CONFIG_RH850_MPU_SPID5,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 6
	CONFIG_RH850_MPU_SPID6,
#endif
#if CONFIG_RH850_MPU_SPID_NUM > 7
	CONFIG_RH850_MPU_SPID7,
#endif
};

BUILD_ASSERT(ARRAY_SIZE(spid_values) == CONFIG_RH850_MPU_SPID_NUM,
	     "SPID table does not match CONFIG_RH850_MPU_SPID_NUM");

static uint32_t read_mpid(uint32_t n)
{
	switch (n) {
	case 0U:
		return __get_MPID0();
	case 1U:
		return __get_MPID1();
	case 2U:
		return __get_MPID2();
	case 3U:
		return __get_MPID3();
	case 4U:
		return __get_MPID4();
	case 5U:
		return __get_MPID5();
	case 6U:
		return __get_MPID6();
	case 7U:
		return __get_MPID7();
	default:
		return UINT32_MAX;
	}
}
#endif /* CONFIG_RH850_MPU_SPID_ACCESS_CONTROL */

ZTEST(rh850_mpu_region_init, test_spid_attributes)
{
#ifdef CONFIG_RH850_MPU_SPID_ACCESS_CONTROL
	const uint32_t mpid_mask = (uint32_t)(BIT(CONFIG_RH850_MPU_SPID_NUM) - 1U);
	const uint32_t expected = BSP_MPU_RMPID_VALUE(mpid_mask) | BSP_MPU_WMPID_VALUE(mpid_mask);
	const uint32_t spidlist = __get_SPIDLIST();
	const uint32_t spid = __get_SPID() & R_SYS_SPID_SPID_Msk;
	bool running_configured = false;

	TC_PRINT("Running SPID %u, SPIDLIST 0x%08x\n", (unsigned int)spid,
		 (unsigned int)spidlist);

	for (uint32_t n = 0U; n < ARRAY_SIZE(spid_values); n++) {
		const uint32_t mpid = read_mpid(n);

		TC_PRINT("MPID%u %u\n", (unsigned int)n, (unsigned int)mpid);
		zassert_equal(mpid, spid_values[n], "MPID%u is not SPID%u", (unsigned int)n,
			      (unsigned int)n);
		zassert_true((spidlist & BIT(spid_values[n])) != 0U,
			     "SPID%u (%u) not set in SPIDLIST 0x%08x", (unsigned int)n,
			     (unsigned int)spid_values[n], (unsigned int)spidlist);
		if (spid_values[n] == spid) {
			running_configured = true;
		}
	}

	zassert_true(running_configured, "Running SPID %u is not configured",
		     (unsigned int)spid);
#else
	const uint32_t expected = 0U;
#endif

	snapshot();

	for (uint32_t i = 0U; i < num_slots; i++) {
		const struct slot *s = &slots[i];

		if (!slot_enabled(s)) {
			continue;
		}
#ifdef CONFIG_RH850_MPU_SPID_ACCESS_CONTROL
		zassert_equal(s->mpat & RH850_MPU_ATTR_ANY_SPID, 0U,
			      "Slot %u has RG / WG set (MPAT 0x%08x)", i, s->mpat);
#else
		zassert_equal(s->mpat & RH850_MPU_ATTR_ANY_SPID, RH850_MPU_ATTR_ANY_SPID,
			      "Slot %u has RG / WG clear (MPAT 0x%08x)", i, s->mpat);
#endif
		zassert_equal(s->mpat & (RMPID_MASK | WMPID_MASK), expected,
			      "Slot %u has wrong RMPID / WMPID (MPAT 0x%08x)", i, s->mpat);
	}
}

ZTEST_SUITE(rh850_mpu_region_init, NULL, NULL, NULL, NULL, NULL);
