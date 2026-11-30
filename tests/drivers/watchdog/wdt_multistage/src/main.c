/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#define WDT_NODE DT_ALIAS(watchdog0)

/*
 * 2000 ms is exactly 2^16 cycles of the 32768 Hz WWDT clock, so the warning is
 * raised at 75% of the second stage window.max.
 */
#define ERROR_WINDOW_MAX   2000U
#define WARNING_WINDOW_MAX (ERROR_WINDOW_MAX * 3U / 4U)

/* Values of test_state */
#define STATE_IDLE       0x00000000U
#define STATE_RESET_SOC  0x5AFE0001U
#define STATE_RESET_NONE 0x5AFE0002U

/* Test waiting for the watchdog, kept over a SoC reset */
static volatile uint32_t test_state __attribute__((section(CONFIG_TEST_WDT_NOINIT_SECTION)));
static volatile uint32_t warning_count __attribute__((section(CONFIG_TEST_WDT_NOINIT_SECTION)));
static volatile uint32_t error_count;
static volatile int error_feed_ret;

static const struct device *const wdt = DEVICE_DT_GET(WDT_NODE);
static struct wdt_timeout_cfg warning_cfg;
static struct wdt_timeout_cfg error_cfg;

static void warning_cb(const struct device *dev, int channel_id)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(channel_id);

	TC_PRINT("Watchdog warning callback\n");
	warning_count++;
}

static void error_cb(const struct device *dev, int channel_id)
{
	TC_PRINT("Watchdog error callback\n");
	error_count++;
	error_feed_ret = wdt_feed(dev, channel_id);
}

static void set_multistage_cfg(uint8_t error_flags, wdt_callback_t callback)
{
	warning_cfg.flags = WDT_FLAG_RESET_NONE;
	warning_cfg.callback = warning_cb;
	warning_cfg.window.min = 0U;
	warning_cfg.window.max = WARNING_WINDOW_MAX;
	warning_cfg.next = &error_cfg;

	error_cfg.flags = error_flags;
	error_cfg.callback = callback;
	error_cfg.window.min = 0U;
	error_cfg.window.max = ERROR_WINDOW_MAX;
	error_cfg.next = NULL;
}

static void start_watchdog(uint32_t state)
{
	int ret;

	ret = wdt_install_timeout(wdt, &warning_cfg);
	zassert_true(ret >= 0, "Watchdog install error %d", ret);

	warning_count = 0U;
	error_count = 0U;
	error_feed_ret = 0;
	test_state = state;

	ret = wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG);
	if (ret != 0) {
		test_state = STATE_IDLE;
	}
	zassert_ok(ret, "Watchdog setup error %d", ret);
}

/*
 * The tests run in the order of their names. A rejected timeout must leave the
 * watchdog free for the next test.
 */
ZTEST(wdt_multistage, test_01_invalid_warning_window)
{
	static const struct wdt_window windows[] = {
		/* Past the 75% warning point */
		{ .min = 0U, .max = WARNING_WINDOW_MAX + 1U },
		/* Not below the second stage */
		{ .min = 0U, .max = ERROR_WINDOW_MAX },
		{ .min = 0U, .max = 0U },
		/* The refresh window comes from the second stage only */
		{ .min = 1U, .max = WARNING_WINDOW_MAX },
	};
	int ret;

	ARRAY_FOR_EACH(windows, i) {
		set_multistage_cfg(WDT_FLAG_RESET_SOC, NULL);
		warning_cfg.window = windows[i];

		ret = wdt_install_timeout(wdt, &warning_cfg);
		zassert_equal(ret, -EINVAL, "Warning window %u-%u: expected -EINVAL, got %d",
			      windows[i].min, windows[i].max, ret);
	}
}

/* Warning callback at 75% of the period, then SoC reset at 100% */
ZTEST(wdt_multistage, test_02_reset_soc)
{
	if (test_state == STATE_RESET_NONE) {
		/* Unexpected reset during the next test, which reports it */
		ztest_test_skip();
	}

	if (test_state == STATE_RESET_SOC) {
		test_state = STATE_IDLE;
		zassert_equal(warning_count, 1U, "Expected one warning before the reset, got %u",
			      warning_count);
		return;
	}

	set_multistage_cfg(WDT_FLAG_RESET_SOC, NULL);
	start_watchdog(STATE_RESET_SOC);

	TC_PRINT("Waiting for the SoC reset\n");
	k_msleep(ERROR_WINDOW_MAX + 500U);

	test_state = STATE_IDLE;
	zassert_unreachable("The watchdog did not reset the SoC");
}

/* Warning callback at 75% of the period, then error callback at 100%, no reset */
ZTEST(wdt_multistage, test_03_reset_none)
{
	if (test_state == STATE_RESET_NONE) {
		test_state = STATE_IDLE;
		zassert_unreachable("Unexpected reset");
	}

	set_multistage_cfg(WDT_FLAG_RESET_NONE, error_cb);
	start_watchdog(STATE_RESET_NONE);

	/* The counter stops after the error: no further warning or error */
	k_msleep(ERROR_WINDOW_MAX + 500U);

	test_state = STATE_IDLE;
	zassert_equal(warning_count, 1U, "Expected one warning, got %u", warning_count);
	zassert_equal(error_count, 1U, "Expected one error, got %u", error_count);

	/* A feed cannot restart the counter */
	zassert_equal(error_feed_ret, -EIO, "Feed from the error callback: expected -EIO, got %d",
		      error_feed_ret);
	zassert_equal(wdt_feed(wdt, 0), -EIO, "Feed after the error did not return -EIO");
}

static void *wdt_multistage_setup(void)
{
	zassert_true(device_is_ready(wdt), "WDT device is not ready");

	return NULL;
}

ZTEST_SUITE(wdt_multistage, NULL, wdt_multistage_setup, NULL, NULL, NULL);
