/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/error_controller.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

#if !DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, errctls)
#error "No suitable devicetree overlay specified"
#endif

#define INVALID_SOURCE    UINT32_MAX
#define STATUS_TIMEOUT_US 10000U
#define STATUS_POLL_US    10U
#define ERROR_TIMEOUT     K_MSEC(100)

static const struct error_controller_dt_spec errctl =
	ERROR_CONTROLLER_DT_SPEC_GET(ZEPHYR_USER_NODE, errctls);

static struct error_controller_callback errctl_cb;
static K_SEM_DEFINE(error_sem, 0, 1);

/* Written by the handler before it gives error_sem */
static const struct device *cb_dev;
static error_controller_source_t cb_source;

static void error_handler(const struct device *dev, struct error_controller_callback *cb)
{
	/* May run in interrupt context: record the report, assert in the test thread */
	cb_dev = dev;
	cb_source = cb->source;
	k_sem_give(&error_sem);
}

static bool source_active(void)
{
	bool active = false;

	zassert_ok(error_controller_status_get(errctl.dev, errctl.source, &active));

	return active;
}

static bool wait_status(bool expected)
{
	/* WAIT_FOR() reads the cycle counter, which may not be accessible from user mode */
	for (uint32_t waited = 0U; waited < STATUS_TIMEOUT_US; waited += STATUS_POLL_US) {
		if (source_active() == expected) {
			return true;
		}

		k_busy_wait(STATUS_POLL_US);
	}

	return source_active() == expected;
}

static void configure_source(error_controller_action_t actions)
{
	struct error_controller_source_cfg cfg = {
		.actions = actions,
	};

	zassert_ok(error_controller_configure(errctl.dev, errctl.source, &cfg));
	zassert_ok(error_controller_source_enable(errctl.dev, errctl.source, true));
}

ZTEST_USER(error_controller_api, test_status_capture_and_clear)
{
	configure_source(ERROR_CONTROLLER_ACTION_NONE);
	zassert_true(wait_status(false), "source already active");

	zassert_ok(error_controller_trigger_software_error(errctl.dev, errctl.source));
	zassert_true(wait_status(true), "software error not captured");

	zassert_ok(error_controller_status_clear(errctl.dev, errctl.source));
	zassert_true(wait_status(false), "error status not cleared");
}

ZTEST(error_controller_api, test_interrupt_callback)
{
	error_controller_init_callback(&errctl_cb, error_handler, errctl.source);
	zassert_ok(error_controller_manage_callback(errctl.dev, &errctl_cb, true));
	configure_source(errctl.actions);

	zassert_ok(error_controller_trigger_software_error(errctl.dev, errctl.source));
	zassert_ok(k_sem_take(&error_sem, ERROR_TIMEOUT), "callback not invoked");
	zassert_equal_ptr(cb_dev, errctl.dev);
	zassert_equal(cb_source, errctl.source);
	zassert_true(wait_status(false), "status not cleared after the callback");
}

ZTEST(error_controller_api, test_callback_register)
{
	static struct error_controller_callback second_cb;

	error_controller_init_callback(&errctl_cb, error_handler, errctl.source);
	error_controller_init_callback(&second_cb, error_handler, errctl.source);

	zassert_ok(error_controller_manage_callback(errctl.dev, &errctl_cb, true));
	zassert_ok(error_controller_manage_callback(errctl.dev, &errctl_cb, true),
		   "registering twice failed");
	zassert_equal(error_controller_manage_callback(errctl.dev, &second_cb, true), -EBUSY,
		      "source accepted a second callback");
	zassert_ok(error_controller_manage_callback(errctl.dev, &errctl_cb, false));
	zassert_equal(error_controller_manage_callback(errctl.dev, &errctl_cb, false), -EINVAL,
		      "removing an unregistered callback succeeded");

	error_controller_init_callback(&errctl_cb, NULL, errctl.source);
	zassert_equal(error_controller_manage_callback(errctl.dev, &errctl_cb, true), -EINVAL);
}

ZTEST(error_controller_api, test_configure_invalid)
{
	struct error_controller_source_cfg cfg;
	int ret;

	zassert_equal(error_controller_configure(errctl.dev, errctl.source, NULL), -EINVAL);

	cfg.actions = BIT(31);
	zassert_equal(error_controller_configure(errctl.dev, errctl.source, &cfg), -EINVAL);

	/* Supported actions are device-specific: accept either outcome */
	cfg.actions = ERROR_CONTROLLER_ACTION_EXTERNAL_SIGNAL;
	ret = error_controller_configure(errctl.dev, errctl.source, &cfg);
	zassert_true((ret == 0) || (ret == -ENOTSUP), "external signal action: unexpected %d", ret);
}

ZTEST(error_controller_api, test_invalid_source)
{
	struct error_controller_source_cfg cfg = {
		.actions = ERROR_CONTROLLER_ACTION_NONE,
	};
	bool active;

	zassert_equal(error_controller_configure(errctl.dev, INVALID_SOURCE, &cfg), -EINVAL);
	zassert_equal(error_controller_status_get(errctl.dev, INVALID_SOURCE, &active), -EINVAL);
	zassert_equal(error_controller_status_get(errctl.dev, errctl.source, NULL), -EINVAL);
	zassert_equal(error_controller_status_clear(errctl.dev, INVALID_SOURCE), -EINVAL);
	zassert_equal(error_controller_source_enable(errctl.dev, INVALID_SOURCE, true), -EINVAL);
	zassert_equal(error_controller_trigger_software_error(errctl.dev, INVALID_SOURCE),
		      -EINVAL);

	error_controller_init_callback(&errctl_cb, error_handler, INVALID_SOURCE);
	zassert_equal(error_controller_manage_callback(errctl.dev, &errctl_cb, true), -EINVAL);
}

static void *error_controller_setup(void)
{
	zassert_true(device_is_ready(errctl.dev), "error controller not ready");
	k_object_access_grant(errctl.dev, k_current_get());

	return NULL;
}

static void error_controller_after(void *fixture)
{
	struct error_controller_source_cfg cfg = {
		.actions = ERROR_CONTROLLER_ACTION_NONE,
	};

	ARG_UNUSED(fixture);

	(void)error_controller_manage_callback(errctl.dev, &errctl_cb, false);
	(void)error_controller_source_enable(errctl.dev, errctl.source, false);
	(void)error_controller_configure(errctl.dev, errctl.source, &cfg);
	(void)error_controller_status_clear(errctl.dev, errctl.source);
	k_sem_reset(&error_sem);
}

ZTEST_SUITE(error_controller_api, NULL, error_controller_setup, NULL,
	    error_controller_after, NULL);
