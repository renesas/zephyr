/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#define USER_NODE DT_PATH(zephyr_user)
#define ADC_NODE  DT_IO_CHANNELS_CTLR(USER_NODE)

#define CHANNEL_COUNT    DT_PROP_LEN(USER_NODE, io_channels)
#define RESOLUTION       DT_PROP(DT_CHILD(ADC_NODE, channel_0), zephyr_resolution)
#define FULL_SCALE       BIT_MASK(RESOLUTION)
#define HARDWARE_TRIGGER (DT_ENUM_HAS_VALUE(ADC_NODE, renesas_trigger_method, hardware) == 1)

#define SEL_COUNT    DT_PROP_LEN(USER_NODE, select_readback_physical_channels)
#define MAX_VC       64U
#define SCAN_TIMEOUT K_MSEC(100)

BUILD_ASSERT(DT_NODE_HAS_PROP(USER_NODE, trigger_gpios),
	     "zephyr,user needs trigger-gpios wired to the TRGx inputs");
BUILD_ASSERT((SEL_COUNT >= 1) && (SEL_COUNT <= 3),
	     "zephyr,user needs the physical channels wired to SEL0, SEL1, ...");
BUILD_ASSERT(DT_CHILD_NUM_STATUS_OKAY(ADC_NODE) == CHANNEL_COUNT,
	     "io-channels must list every channel of the scan group");
BUILD_ASSERT(DT_PINCTRL_HAS_NAME(ADC_NODE, default),
	     "The ADC under test needs a default pinctrl state");

struct test_channel {
	uint8_t id;
	uint8_t vc;
	uint8_t physical;
	uint8_t mpx_value;
	bool mpx;
};

#define TEST_CHANNEL_INIT(child)                                                                   \
	{                                                                                          \
		.id = DT_REG_ADDR(child),                                                          \
		.vc = DT_PROP(child, renesas_virtual_channel),                                     \
		.physical = DT_PROP(child, renesas_physical_channel),                              \
		.mpx_value = DT_PROP(child, renesas_mpx_value),                                    \
		.mpx = DT_ENUM_HAS_VALUE(child, renesas_conversion_type, mpx_normal) ||            \
		       DT_ENUM_HAS_VALUE(child, renesas_conversion_type, mpx_addition),            \
	},

#define TEST_SPEC_INIT(node_id, prop, idx) ADC_DT_SPEC_GET_BY_IDX(node_id, idx),

static const struct test_channel test_channels[] = {
	DT_FOREACH_CHILD_STATUS_OKAY(ADC_NODE, TEST_CHANNEL_INIT)};

static const struct device *const adc_dev = DEVICE_DT_GET(ADC_NODE);
static const struct gpio_dt_spec trigger = GPIO_DT_SPEC_GET(USER_NODE, trigger_gpios);

static uint16_t samples[CHANNEL_COUNT];
static struct k_poll_signal scan_done;

/* A pending adc_read_async() keeps the ADC context locked. */
static bool read_pending;

static uint32_t channel_mask(void)
{
	uint32_t mask = 0U;

	for (size_t i = 0; i < ARRAY_SIZE(test_channels); i++) {
		mask |= BIT(test_channels[i].id);
	}

	return mask;
}

/* Samples are stored in ascending channel ID order. */
static uint16_t sample_of(const struct test_channel *ch)
{
	return samples[POPCOUNT(channel_mask() & BIT_MASK(ch->id))];
}

static const struct test_channel *channel_at_virtual_channel(uint32_t vc)
{
	for (size_t i = 0; i < ARRAY_SIZE(test_channels); i++) {
		if (test_channels[i].vc == vc) {
			return &test_channels[i];
		}
	}

	return NULL;
}

static int select_bit_of(uint8_t physical)
{
	static const uint8_t sel_physical[] = DT_PROP(USER_NODE, select_readback_physical_channels);

	for (size_t bit = 0; bit < ARRAY_SIZE(sel_physical); bit++) {
		if (sel_physical[bit] == physical) {
			return (int)bit;
		}
	}

	return -ENOENT;
}

static void sequence_init(struct adc_sequence *seq)
{
	*seq = (struct adc_sequence){
		.channels = channel_mask(),
		.buffer = samples,
		.buffer_size = sizeof(samples),
		.resolution = RESOLUTION,
	};
}

static void trigger_pulse(void)
{
	zassert_ok(gpio_pin_set_dt(&trigger, 1), "Trigger GPIO set failed");
	k_busy_wait(CONFIG_TEST_ADC_RENESAS_TRIGGER_PULSE_US);
	zassert_ok(gpio_pin_set_dt(&trigger, 0), "Trigger GPIO clear failed");
	k_busy_wait(CONFIG_TEST_ADC_RENESAS_TRIGGER_PULSE_US);
}

static void arm_scan(const struct adc_sequence *seq)
{
	int err;

	zassert_false(read_pending, "Earlier read still pending: no trigger edge reached the ADC");

	k_poll_signal_reset(&scan_done);
	err = adc_read_async(adc_dev, seq, &scan_done);
	zassert_ok(err, "adc_read_async() failed: %d", err);
	read_pending = true;
}

static int wait_scan(k_timeout_t timeout, int *result)
{
	struct k_poll_event event = K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL,
							     K_POLL_MODE_NOTIFY_ONLY, &scan_done);
	unsigned int signaled;
	int err;

	err = k_poll(&event, 1, timeout);
	if (err != 0) {
		*result = err;
		return err;
	}

	read_pending = false;
	k_poll_signal_check(&scan_done, &signaled, result);

	return 0;
}

static void run_scan(const struct adc_sequence *seq)
{
	int result;
	int err;

	if (!HARDWARE_TRIGGER) {
		err = adc_read(adc_dev, seq);
		zassert_ok(err, "adc_read() failed: %d", err);
		return;
	}

	arm_scan(seq);
	trigger_pulse();
	err = wait_scan(SCAN_TIMEOUT, &result);
	zassert_ok(err, "No scan completion after a trigger edge");
	zassert_ok(result, "Triggered scan failed: %d", result);
}

ZTEST(adc_renesas_external_pins, test_multiplexer_select_follows_value)
{
	const uint16_t high_min =
		(FULL_SCALE * CONFIG_TEST_ADC_RENESAS_SELECT_HIGH_MIN_PERCENT) / 100U;
	const uint16_t low_max =
		(FULL_SCALE * CONFIG_TEST_ADC_RENESAS_SELECT_LOW_MAX_PERCENT) / 100U;
	struct adc_sequence seq;
	uint32_t seen_high = 0U;
	uint32_t seen_low = 0U;
	int32_t sel = -1;

	sequence_init(&seq);
	run_scan(&seq);

	/*
	 * An MPX channel drives SEL0..2 before it samples, and SEL0..2 keep that value until the
	 * next MPX channel. Walk the channels in conversion order.
	 */
	for (uint32_t vc = 0U; vc < MAX_VC; vc++) {
		const struct test_channel *ch = channel_at_virtual_channel(vc);
		uint16_t value;
		int bit;

		if (ch == NULL) {
			continue;
		}

		if (ch->mpx) {
			sel = ch->mpx_value;
		}

		bit = select_bit_of(ch->physical);
		if ((bit < 0) || (sel < 0)) {
			continue;
		}

		value = sample_of(ch);
		if (((uint32_t)sel & BIT(bit)) != 0U) {
			zassert_true(value >= high_min, "VC%u: SEL%d low (%u) with MPX value %d",
				     (unsigned int)vc, bit, value, (int)sel);
			seen_high |= BIT(bit);
		} else {
			zassert_true(value <= low_max, "VC%u: SEL%d high (%u) with MPX value %d",
				     (unsigned int)vc, bit, value, (int)sel);
			seen_low |= BIT(bit);
		}
	}

	zassert_equal(seen_high & seen_low, BIT_MASK(SEL_COUNT),
		      "The channels do not read every SEL line both high and low");
}

ZTEST(adc_renesas_external_pins, test_hardware_trigger_waits_for_edge)
{
	struct adc_sequence seq;
	int result;
	int idle;
	int err;

	if (!HARDWARE_TRIGGER) {
		ztest_test_skip();
	}

	sequence_init(&seq);
	arm_scan(&seq);
	idle = wait_scan(SCAN_TIMEOUT, &result);

	/* Release the pending read before asserting. */
	trigger_pulse();
	err = wait_scan(SCAN_TIMEOUT, &result);

	zassert_equal(idle, -EAGAIN, "Scan completed without a trigger edge");
	zassert_ok(err, "No scan completion after a trigger edge");
	zassert_ok(result, "Triggered scan failed: %d", result);
}

static void *adc_renesas_external_pins_setup(void)
{
	static const struct adc_dt_spec specs[] = {
		DT_FOREACH_PROP_ELEM(USER_NODE, io_channels, TEST_SPEC_INIT)};
	int err;

	zassert_true(device_is_ready(adc_dev), "ADC device %s not ready", adc_dev->name);
	zassert_true(gpio_is_ready_dt(&trigger), "Trigger GPIO not ready");

	err = gpio_pin_configure_dt(&trigger, GPIO_OUTPUT_INACTIVE);
	zassert_ok(err, "Trigger GPIO configuration failed: %d", err);

	for (size_t i = 0; i < ARRAY_SIZE(specs); i++) {
		err = adc_channel_setup_dt(&specs[i]);
		zassert_ok(err, "Channel %u setup failed: %d", (unsigned int)specs[i].channel_id,
			   err);
	}

	k_poll_signal_init(&scan_done);

	return NULL;
}

static void adc_renesas_external_pins_after(void *fixture)
{
	int result;

	ARG_UNUSED(fixture);

	/* Release a read left pending by a failed check. */
	if (read_pending) {
		(void)gpio_pin_set_dt(&trigger, 1);
		k_busy_wait(CONFIG_TEST_ADC_RENESAS_TRIGGER_PULSE_US);
		(void)gpio_pin_set_dt(&trigger, 0);
		(void)wait_scan(SCAN_TIMEOUT, &result);
	}
}

ZTEST_SUITE(adc_renesas_external_pins, NULL, adc_renesas_external_pins_setup, NULL,
	    adc_renesas_external_pins_after, NULL);
