/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 *
 * PWM Event Callback Test Suite
 *
 * Tests for CONFIG_PWM_EVENT support in TAUD PWM driver:
 * - Callback registration/deregistration
 * - Event mask validation
 * - Callback invocation on period events
 * - Multi-slave callback behavior
 */

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/device.h>
#include <errno.h>

#define PWM_NODE DT_ALIAS(pwm_event)

/* Synchronized channels of the primary channel selected by the pwm-event alias */
#define PWM_SYNC_CHANNEL  CONFIG_DEFAULT_PWM_PORT
#define PWM_SYNC_CHANNEL2 CONFIG_SECOND_PWM_PORT

BUILD_ASSERT(PWM_SYNC_CHANNEL != PWM_SYNC_CHANNEL2, "The two PWM channels must be different");

const struct device *get_pwm_device(void)
{
	return DEVICE_DT_GET(PWM_NODE);
}

/* Test state tracking */
static volatile bool callback_invoked;
static volatile uint32_t callback_channel;
static volatile pwm_events_t callback_event_mask;
static volatile uint32_t callback_count;
static volatile uint32_t ch1_actual_count;
static volatile uint32_t ch2_actual_count;

/* Static, since the PWM interrupt can still use them after a failed assertion ends the test */
static struct pwm_event_callback event_cbs[2];

/* ============================================================ */
/* Test Callbacks                                              */
/* ============================================================ */

static void test_event_callback_basic(const struct device *dev,
				      struct pwm_event_callback *callback, uint32_t channel,
				      pwm_events_t events)
{
	callback_invoked = true;
	callback_channel = channel;
	callback_event_mask = events;
	callback_count++;
}

static void test_event_callback_ch1(const struct device *dev,
				    struct pwm_event_callback *callback, uint32_t channel,
				    pwm_events_t events)
{
	if (channel == PWM_SYNC_CHANNEL) {
		ch1_actual_count++;
	}
}

static void test_event_callback_ch2(const struct device *dev,
				    struct pwm_event_callback *callback, uint32_t channel,
				    pwm_events_t events)
{
	if (channel == PWM_SYNC_CHANNEL2) {
		ch2_actual_count++;
	}
}

/* ============================================================ */
/* Test Suite Setup                                            */
/* ============================================================ */

static void *pwm_event_test_setup(void)
{
	const struct device *pwm_dev = get_pwm_device();

	zassert_true(device_is_ready(pwm_dev), "PWM device not ready");

	/* Reset test state */
	callback_invoked = false;
	callback_channel = 0;
	callback_event_mask = 0;
	callback_count = 0;
	ch1_actual_count = 0;
	ch2_actual_count = 0;

	return NULL;
}

void pwm_event_test_before(void *arg)
{
	/* Reset state before each test */
	callback_invoked = false;
	callback_channel = 0;
	callback_event_mask = 0;
	callback_count = 0;
	ch1_actual_count = 0;
	ch2_actual_count = 0;
}

void pwm_event_test_after(void *arg)
{
	ARG_UNUSED(arg);

	/* Also runs when a test fails before removing its callbacks */
	ARRAY_FOR_EACH_PTR(event_cbs, cb) {
		if (cb->handler != NULL) {
			/* Returns an error if the test already removed the callback */
			(void)pwm_remove_event_callback(get_pwm_device(), cb);
		}
	}
}

/* ============================================================ */
/* Test 1: Basic Callback Registration                         */
/* ============================================================ */

ZTEST(pwm_event_suite, test_pwm_event_callback_register)
{
	const struct device *pwm_dev = get_pwm_device();
	struct pwm_event_callback *cb = &event_cbs[0];
	int ret;

	*cb = (struct pwm_event_callback){
		.handler = test_event_callback_basic,
		.channel = PWM_SYNC_CHANNEL,
		.event_mask = PWM_EVENT_TYPE_PERIOD,
	};

	/* Register callback - should succeed */
	zassert_ok(pwm_add_event_callback(pwm_dev, cb),
		   "Failed to register callback");

	/* Register same callback again - driver may allow or reject duplicates */
	ret = pwm_add_event_callback(pwm_dev, cb);
	zassert_true(ret == 0 || ret == -EEXIST,
		     "Duplicate registration returned unexpected error: %d", ret);

	/* Deregister callback - should succeed */
	zassert_ok(pwm_remove_event_callback(pwm_dev, cb),
		   "Failed to deregister callback");

	/* Deregister again - should be idempotent or return ENOENT/EINVAL */
	ret = pwm_remove_event_callback(pwm_dev, cb);
	zassert_true(ret == 0 || ret == -ENOENT || ret == -EINVAL,
		     "Second deregister returned unexpected error: %d", ret);
}

/* ============================================================ */
/* Test 2: Event Mask Validation                               */
/* ============================================================ */

ZTEST(pwm_event_suite, test_pwm_event_mask_validation)
{
	const struct device *pwm_dev = get_pwm_device();
	struct pwm_event_callback *cb = &event_cbs[0];

	/* Initialize callback structure fields */
	cb->channel = PWM_SYNC_CHANNEL;
	cb->handler = test_event_callback_basic;

	/* Test 1: Empty event mask - should reject */
	cb->event_mask = 0;
	zassert_equal(pwm_add_event_callback(pwm_dev, cb), -EINVAL,
		      "Should reject callback with empty event mask");

	/* Test 2: Wrong event type - should reject */
	cb->event_mask = 0xFF & ~PWM_EVENT_TYPE_PERIOD;
	zassert_equal(pwm_add_event_callback(pwm_dev, cb), -EINVAL,
		      "Should reject callback without PERIOD event");

	/* Test 3: Correct event type - should accept */
	cb->event_mask = PWM_EVENT_TYPE_PERIOD;
	zassert_ok(pwm_add_event_callback(pwm_dev, cb),
		   "Should accept callback with PERIOD event");

	/* Clean up */
	pwm_remove_event_callback(pwm_dev, cb);

	/* Test 4: Multiple bits including PERIOD - should accept */
	cb->event_mask = PWM_EVENT_TYPE_PERIOD | 0x80;
	zassert_ok(pwm_add_event_callback(pwm_dev, cb),
		   "Should accept callback with PERIOD and other bits");

	/* Clean up */
	pwm_remove_event_callback(pwm_dev, cb);
}

/* ============================================================ */
/* Test 3: Callback Invocation on Period Event                 */
/* ============================================================ */

ZTEST(pwm_event_suite, test_pwm_event_callback_fired)
{
	const struct device *pwm_dev = get_pwm_device();
	struct pwm_event_callback *cb = &event_cbs[0];

	*cb = (struct pwm_event_callback){
		.handler = test_event_callback_basic,
		.channel = PWM_SYNC_CHANNEL,
		.event_mask = PWM_EVENT_TYPE_PERIOD,
	};

	/* Register callback */
	zassert_ok(pwm_add_event_callback(pwm_dev, cb),
		   "Failed to register callback");

	/* Set PWM: 1 kHz (1ms period), 50% duty */
	callback_invoked = false;
	callback_count = 0;

	zassert_ok(pwm_set_cycles(pwm_dev, PWM_SYNC_CHANNEL, 1000, 500, 0),
		   "Failed to set PWM cycles on synchronized channel %u", PWM_SYNC_CHANNEL);

	/* Wait for multiple periods - allow extra time for slower systems */
	k_sleep(K_MSEC(10));

	/* Callback should have fired multiple times */
	zassert_true(callback_invoked, "Callback was not invoked");
	zassert_true((callback_event_mask & PWM_EVENT_TYPE_PERIOD) != 0,
		     "Period event not set in callback mask");
	zassert_true(callback_count >= 1, "Callback count too low: %u",
		     callback_count);

	/* Deregister callback first to prevent new callbacks */
	zassert_ok(pwm_remove_event_callback(pwm_dev, cb),
		   "Failed to deregister callback");

	/* Wait for any in-flight interrupt to complete */
	k_sleep(K_MSEC(2));

	/* Clear state after ensuring callback is removed and interrupt handled */
	callback_invoked = false;
	callback_count = 0;

	/* Wait for multiple periods to verify no new callbacks fire */
	k_sleep(K_MSEC(10));

	/* Callback should NOT fire after deregistration */
	zassert_false(callback_invoked, "Callback fired after deregister");
	zassert_equal(callback_count, 0, "Callback count should be 0 after deregister");
}

/* ============================================================ */
/* Test 4: Multi-Slave Callback Behavior                       */
/* ============================================================ */

ZTEST(pwm_event_suite, test_pwm_event_multiple_slaves)
{
	const struct device *pwm_dev = get_pwm_device();
	struct pwm_event_callback *cb1 = &event_cbs[0];
	struct pwm_event_callback *cb2 = &event_cbs[1];

	*cb1 = (struct pwm_event_callback){
		.handler = test_event_callback_ch1,
		.channel = PWM_SYNC_CHANNEL,
		.event_mask = PWM_EVENT_TYPE_PERIOD,
	};

	*cb2 = (struct pwm_event_callback){
		.handler = test_event_callback_ch2,
		.channel = PWM_SYNC_CHANNEL2,
		.event_mask = PWM_EVENT_TYPE_PERIOD,
	};

	/* Register callbacks */
	zassert_ok(pwm_add_event_callback(pwm_dev, cb1),
		   "Failed to register callback 1");
	zassert_ok(pwm_add_event_callback(pwm_dev, cb2),
		   "Failed to register callback 2");

	/* Reset independent counters */
	ch1_actual_count = 0;
	ch2_actual_count = 0;

	/* Set PWM on the first synchronized channel */
	zassert_ok(pwm_set_cycles(pwm_dev, PWM_SYNC_CHANNEL, 1000, 500, 0),
		   "Failed to set PWM on synchronized channel %u", PWM_SYNC_CHANNEL);

	/* Set PWM on the second synchronized channel - must succeed for multi-channel test */
	zassert_ok(pwm_set_cycles(pwm_dev, PWM_SYNC_CHANNEL2, 1000, 500, 0),
		   "Failed to set PWM on synchronized channel %u", PWM_SYNC_CHANNEL2);

	/* Wait for multiple periods */
	k_sleep(K_MSEC(10));

	/* Both channels should have fired callbacks to verify multi-channel support */
	zassert_true(ch1_actual_count >= 1, "Channel %u callback did not fire (count=%u)",
		     PWM_SYNC_CHANNEL, ch1_actual_count);
	zassert_true(ch2_actual_count >= 1, "Channel %u callback did not fire (count=%u)",
		     PWM_SYNC_CHANNEL2, ch2_actual_count);

	/* Deregister callbacks first to prevent new callbacks */
	pwm_remove_event_callback(pwm_dev, cb1);
	pwm_remove_event_callback(pwm_dev, cb2);

	/* Wait for any in-flight interrupts to complete */
	k_sleep(K_MSEC(2));

	/* Clear state after ensuring callbacks are removed and interrupt handled */
	ch1_actual_count = 0;
	ch2_actual_count = 0;

	/* Wait for multiple periods to verify no new callbacks fire */
	k_sleep(K_MSEC(10));

	/* Verify callbacks don't fire after deregistration */
	zassert_equal(ch1_actual_count, 0, "Channel %u callback fired after deregister",
		      PWM_SYNC_CHANNEL);
	zassert_equal(ch2_actual_count, 0, "Channel %u callback fired after deregister",
		      PWM_SYNC_CHANNEL2);
}

/* ============================================================ */
/* Test 5: Channel Number in Callback                          */
/* ============================================================ */

ZTEST(pwm_event_suite, test_pwm_event_channel_number)
{
	const struct device *pwm_dev = get_pwm_device();
	struct pwm_event_callback *cb = &event_cbs[0];

	*cb = (struct pwm_event_callback){
		.handler = test_event_callback_basic,
		.channel = PWM_SYNC_CHANNEL,
		.event_mask = PWM_EVENT_TYPE_PERIOD,
	};

	/* Register callback */
	zassert_ok(pwm_add_event_callback(pwm_dev, cb),
		   "Failed to register callback");

	/* Set PWM on the synchronized channel */
	callback_channel = 0xFFFFFFFF;  /* Initialize to invalid value */
	callback_invoked = false;

	zassert_ok(pwm_set_cycles(pwm_dev, PWM_SYNC_CHANNEL, 1000, 500, 0),
		   "Failed to set PWM on synchronized channel %u", PWM_SYNC_CHANNEL);

	/* Wait for period interrupt - allow extra time for slower systems */
	k_sleep(K_MSEC(10));

	/* Callback should have been invoked with valid channel */
	zassert_true(callback_invoked, "Callback was not invoked");
	zassert_true(callback_channel < 16, "Invalid channel number: %u",
		     callback_channel);

	/* Deregister */
	pwm_remove_event_callback(pwm_dev, cb);
}
