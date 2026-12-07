/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>

const struct device *get_pwm_device(void);
void pwm_event_test_before(void *arg);
void pwm_event_test_after(void *arg);

static void *pwm_event_setup(void)
{
	const struct device *dev = get_pwm_device();

	zassert_true(device_is_ready(dev), "PWM device is not ready");
	k_object_access_grant(dev, k_current_get());

	return NULL;
}

ZTEST_SUITE(pwm_event_suite, NULL, pwm_event_setup, pwm_event_test_before, pwm_event_test_after,
	    NULL);
