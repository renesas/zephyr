/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/ztest.h>
#include <r_swdt_reg.h>

#define SWDT_NODE DT_NODELABEL(swdt)

BUILD_ASSERT(DT_PROP(SWDT_NODE, zephyr_deferred_init), "The swdt node needs zephyr,deferred-init");

#define IPL_WAIT_MAX_MS    3000U
#define WDT_TIMEOUT_MS     1000U
#define WDT_FEED_COUNT     2U
#define WDT_FEED_DELAY_MS  500U
/* The callback runs about WDT_TIMEOUT_MS after the last feed */
#define WDT_EXPIRE_WAIT_MS 1500U

static const struct device *const wdt = DEVICE_DT_GET(SWDT_NODE);
static bool ipl_released;
static bool wdt_initialized;
static atomic_t cb_count;

static void wdt_callback(const struct device *dev, int channel_id)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(channel_id);

	(void)atomic_inc(&cb_count);
}

ZTEST(wdt_rcar_swdt_deferred_init, test_01_not_ready_at_boot)
{
	zassert_false(device_is_ready(wdt), "SWDT initialized at boot");
}

/* The RPU 2nd IPL clears SWTCSRA.TME when it stops using the SWDT at its finalize step */
ZTEST(wdt_rcar_swdt_deferred_init, test_02_wait_ipl_release)
{
	int64_t start = k_uptime_get();
	uint32_t waited_ms = 0U;
	mm_reg_t base;
	uint8_t csra;

	device_map(&base, DT_REG_ADDR(SWDT_NODE), DT_REG_SIZE(SWDT_NODE), K_MEM_CACHE_NONE);

	/* SWTCSRA must be read in 8-bit units */
	csra = sys_read8(base + SWTCSRA);
	TC_PRINT("SWTCSRA = 0x%02x at %u ms\n", csra, k_uptime_get_32());

	while (((csra & SWTCSRA_TME) != 0U) && (waited_ms < IPL_WAIT_MAX_MS)) {
		k_msleep(1);
		csra = sys_read8(base + SWTCSRA);
		waited_ms = (uint32_t)(k_uptime_get() - start);
	}

	zassert_equal(csra & SWTCSRA_TME, 0U, "SWDT still used after %u ms", waited_ms);

	TC_PRINT("SWDT released after %u ms, SWTCSRA = 0x%02x\n", waited_ms, csra);
	ipl_released = true;
}

ZTEST(wdt_rcar_swdt_deferred_init, test_03_device_init)
{
	zassume_true(ipl_released, "SWDT not released by the IPL");

	zassert_ok(device_init(wdt), "device_init() failed");
	zassert_true(device_is_ready(wdt), "SWDT not ready after device_init()");
	wdt_initialized = true;
}

ZTEST(wdt_rcar_swdt_deferred_init, test_04_watchdog_runs)
{
	struct wdt_timeout_cfg cfg = {
		.window.min = 0U,
		.window.max = WDT_TIMEOUT_MS,
		.callback = wdt_callback,
		.flags = WDT_FLAG_RESET_NONE,
	};
	int channel;

	zassume_true(wdt_initialized, "SWDT not initialized");

	channel = wdt_install_timeout(wdt, &cfg);
	zassert_true(channel >= 0, "wdt_install_timeout() failed (%d)", channel);
	zassert_ok(wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG), "wdt_setup() failed");

	for (uint32_t i = 0U; i < WDT_FEED_COUNT; i++) {
		k_msleep(WDT_FEED_DELAY_MS);
		zassert_ok(wdt_feed(wdt, channel), "wdt_feed() failed");
	}
	zassert_equal(atomic_get(&cb_count), 0, "Watchdog expired while fed");

	/* The callback runs only if the IPL has not stopped the SWDT */
	k_msleep(WDT_EXPIRE_WAIT_MS);
	zassert_true(atomic_get(&cb_count) > 0, "Watchdog did not expire");

	zassert_ok(wdt_disable(wdt), "wdt_disable() failed");
}

ZTEST_SUITE(wdt_rcar_swdt_deferred_init, NULL, NULL, NULL, NULL, NULL);
