/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/lin.h>
#include <zephyr/irq.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/pm/pm.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/ztest.h>

#define COMMANDER_NODE   DT_ALIAS(commander)
#define RESPONDER_NODE   DT_ALIAS(responder)
#define WRITE_ID         0x01U
#define READ_ID          0x02U
#define PM_CYCLES        100U
#define TRANSFER_TIMEOUT K_MSEC(500)
#define EVENT_TIMEOUT    K_MSEC(1000)

BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(COMMANDER_NODE), "Enable the commander alias");
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(RESPONDER_NODE), "Enable the responder alias");
BUILD_ASSERT(!DT_SAME_NODE(COMMANDER_NODE, RESPONDER_NODE), "Two LIN channels are required");

static const struct device *const commander = DEVICE_DT_GET(COMMANDER_NODE);
static const struct device *const responder = DEVICE_DT_GET(RESPONDER_NODE);
static const struct lin_config commander_config = {
	.mode = LIN_MODE_COMMANDER,
	.baudrate = 19200U,
	.break_len = 13U,
	.break_delimiter_len = 1U,
};
static const struct lin_config responder_config = {
	.mode = LIN_MODE_RESPONDER,
	.baudrate = 19200U,
	.break_len = 11U,
	.break_delimiter_len = 1U,
	.flags = 0U,
};

static struct lin_msg commander_msg;
static struct lin_msg responder_msg;
static uint8_t expected_data[LIN_MAX_DLEN];
static atomic_t transfer_error;
static atomic_t commander_error;
static atomic_t responder_error;
static atomic_t responder_flags;
static atomic_t commander_flags;
static atomic_t hold_response;
static atomic_t probe_responder;
static atomic_t responder_pm_result;
static bool boot_pm_checked;
K_SEM_DEFINE(header_seen, 0, 1);
K_SEM_DEFINE(commander_done, 0, 1);
K_SEM_DEFINE(responder_done, 0, 1);

static void event_callback(const struct device *dev, const struct lin_event *event, void *user_data)
{
	struct lin_msg *msg = user_data;
	int ret;

	if (event->type == LIN_EVT_ERR || event->status != 0) {
		int error = event->status != 0 ? event->status : -EIO;

		(void)atomic_cas(&transfer_error, 0, error);
		atomic_set(dev == commander ? &commander_error : &responder_error, error);
		if (dev == responder) {
			atomic_set(&responder_flags, event->error_flags);
		} else {
			atomic_set(&commander_flags, event->error_flags);
		}
		k_sem_give(dev == commander ? &commander_done : &responder_done);
		return;
	}

	if (event->type == LIN_EVT_RX_HEADER && dev == responder) {
		if (!lin_verify_pid(event->header.pid) ||
		    lin_get_frame_id(event->header.pid) != msg->id) {
			atomic_set(&transfer_error, -EBADMSG);
			k_sem_give(dev == commander ? &commander_done : &responder_done);
			return;
		}
		k_sem_give(&header_seen);
		if (atomic_get(&hold_response) != 0) {
			return;
		}
		if (msg->id == WRITE_ID) {
			ret = lin_read(dev, msg, TRANSFER_TIMEOUT);
		} else if (msg->id == READ_ID) {
			ret = lin_response(dev, msg, TRANSFER_TIMEOUT);
		} else {
			ret = -EINVAL;
		}
		if (ret != 0) {
			atomic_set(&transfer_error, ret);
			k_sem_give(&responder_done);
		} else if (atomic_get(&probe_responder) != 0) {
			/* Run before completion can interrupt this callback. */
			atomic_set(&responder_pm_result,
				   pm_device_action_run(dev, PM_DEVICE_ACTION_SUSPEND));
		}
	} else if (event->type == LIN_EVT_TX_WAKEUP) {
		k_sem_give(dev == commander ? &commander_done : &responder_done);
	} else if (event->type == LIN_EVT_TX_DATA || event->type == LIN_EVT_RX_DATA) {
		if (event->type == LIN_EVT_RX_DATA &&
		    (!lin_verify_pid(event->data.pid) ||
		     lin_get_frame_id(event->data.pid) != msg->id ||
		     event->data.bytes_received != LIN_MAX_DLEN)) {
			atomic_set(&transfer_error, -EBADMSG);
			k_sem_give(dev == commander ? &commander_done : &responder_done);
			return;
		}
		k_sem_give(dev == commander ? &commander_done : &responder_done);
	}
}

static void assert_state(const struct device *dev, enum pm_device_state expected)
{
	enum pm_device_state state;

	zassert_ok(pm_device_state_get(dev, &state), "%s: no PM state", dev->name);
	zassert_equal(state, expected, "%s: unexpected PM state %d", dev->name, state);
}

static void check_config(void)
{
	struct lin_config config;

	zassert_ok(lin_get_config(commander, &config));
	zassert_equal(config.mode, commander_config.mode);
	zassert_equal(config.baudrate, commander_config.baudrate);
	zassert_equal(config.break_len, commander_config.break_len);
	zassert_equal(config.break_delimiter_len, commander_config.break_delimiter_len);
	zassert_equal(config.flags, commander_config.flags);
}

static void prepare_transfer(bool read, uint8_t seed)
{
	memset(&commander_msg, 0, sizeof(commander_msg));
	memset(&responder_msg, 0, sizeof(responder_msg));
	commander_msg.id = read ? READ_ID : WRITE_ID;
	commander_msg.data_len = LIN_MAX_DLEN;
	commander_msg.checksum_type = LIN_CHECKSUM_CLASSIC;
	responder_msg = commander_msg;
	for (size_t i = 0; i < sizeof(expected_data); i++) {
		expected_data[i] = seed + i;
	}
	memcpy(read ? responder_msg.data : commander_msg.data, expected_data,
	       sizeof(expected_data));
	atomic_set(&transfer_error, 0);
	atomic_set(&commander_error, 0);
	atomic_set(&responder_error, 0);
	atomic_set(&responder_flags, 0);
	atomic_set(&commander_flags, 0);
	k_sem_reset(&header_seen);
	k_sem_reset(&commander_done);
	k_sem_reset(&responder_done);
}

static void finish_transfer(bool read)
{
	zassert_ok(k_sem_take(&commander_done, EVENT_TIMEOUT), "Commander completion timeout");
	zassert_equal(atomic_get(&transfer_error), 0, "LIN error: %d",
		      (int)atomic_get(&transfer_error));
	zassert_ok(k_sem_take(&responder_done, EVENT_TIMEOUT), "Responder completion timeout");
	zassert_equal(atomic_get(&transfer_error), 0, "LIN error: %d",
		      (int)atomic_get(&transfer_error));
	zassert_mem_equal(read ? commander_msg.data : responder_msg.data, expected_data,
			  sizeof(expected_data), "Payload mismatch after transfer");
	zassert_false(pm_device_is_busy(commander), "Commander PM busy claim leaked");
	zassert_true(pm_device_is_busy(responder), "Responder lost its listening busy claim");
}

static void transfer(bool read, uint8_t seed)
{
	prepare_transfer(read, seed);
	int ret = read ? lin_receive(commander, &commander_msg, TRANSFER_TIMEOUT)
		       : lin_send(commander, &commander_msg, TRANSFER_TIMEOUT);

	zassert_ok(ret, "Cannot start LIN operation: %d", ret);
	finish_transfer(read);
}

static void cycle_device(const struct device *dev)
{
	zassert_ok(pm_device_action_run(dev, PM_DEVICE_ACTION_SUSPEND));
	assert_state(dev, PM_DEVICE_STATE_SUSPENDED);
	zassert_ok(pm_device_action_run(dev, PM_DEVICE_ACTION_RESUME));
	assert_state(dev, PM_DEVICE_STATE_ACTIVE);
}

static void start_pair(void)
{
	zassert_ok(lin_start(responder));
	zassert_ok(lin_start(commander));
}

static void *setup(void)
{
	zassert_true(device_is_ready(commander), "Commander is not ready");
	zassert_true(device_is_ready(responder), "Responder is not ready");
	assert_state(commander, PM_DEVICE_STATE_ACTIVE);
	assert_state(responder, PM_DEVICE_STATE_ACTIVE);
	/* Execute before any test hook can call lin_start(), independent of test order. */
	cycle_device(commander);
	cycle_device(responder);
	boot_pm_checked = true;
	return NULL;
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);
	zassert_ok(lin_configure(commander, &commander_config));
	zassert_ok(lin_configure(responder, &responder_config));
	zassert_ok(lin_set_event_callback(commander, event_callback, &commander_msg));
	zassert_ok(lin_set_event_callback(responder, event_callback, &responder_msg));
	atomic_clear(&hold_response);
	atomic_clear(&probe_responder);
	atomic_set(&responder_pm_result, 0);
}

static void after(void *fixture)
{
	const struct device *devices[] = {commander, responder};

	ARG_UNUSED(fixture);
	for (size_t i = 0; i < ARRAY_SIZE(devices); i++) {
		enum pm_device_state state;

		if (pm_device_runtime_is_enabled(devices[i])) {
			zassert_ok(pm_device_runtime_disable(devices[i]));
		}
		if (pm_device_state_get(devices[i], &state) == 0 &&
		    state == PM_DEVICE_STATE_SUSPENDED) {
			zassert_ok(pm_device_action_run(devices[i], PM_DEVICE_ACTION_RESUME),
				   "Cleanup resume failed");
		}
		int ret = lin_stop(devices[i]);

		zassert_true(ret == 0 || ret == -EALREADY, "Cleanup stop failed: %d", ret);
		zassert_false(pm_device_is_busy(devices[i]), "Busy claim leaked on stop");
	}
}

ZTEST(lin_pm, test_pm_before_start)
{
	zassert_true(boot_pm_checked, "Boot PM check did not execute");
	start_pair();
	transfer(false, 0x10U);
}

ZTEST(lin_pm, test_pm_after_stop)
{
	start_pair();
	transfer(false, 0x20U);
	zassert_ok(lin_stop(commander));
	zassert_ok(lin_stop(responder));
	cycle_device(commander);
	cycle_device(responder);
	start_pair();
	transfer(false, 0x30U);
	transfer(true, 0x40U);
}

ZTEST(lin_pm, test_pm_commander_idle)
{
	start_pair();
	transfer(false, 0x50U);
	cycle_device(commander);
	transfer(false, 0x60U);
	transfer(true, 0x70U);
}

static void check_commander_busy(bool read)
{
	start_pair();
	prepare_transfer(read, 0x80U);
	/* Uncontended APIs do not wait for completion. Hold off completion IRQs
	 * until the immediate PM attempt; never assert with interrupts locked.
	 */
	unsigned int key = irq_lock();
	int ret = read ? lin_receive(commander, &commander_msg, TRANSFER_TIMEOUT)
		       : lin_send(commander, &commander_msg, TRANSFER_TIMEOUT);
	int pm_ret = ret == 0 ? pm_device_action_run(commander, PM_DEVICE_ACTION_SUSPEND) : 0;
	bool busy = pm_device_is_busy(commander);

	irq_unlock(key);
	zassert_ok(ret);
	zassert_true(busy);
	zassert_equal(pm_ret, -EBUSY);
	assert_state(commander, PM_DEVICE_STATE_ACTIVE);
	finish_transfer(read);
}

ZTEST(lin_pm, test_pm_commander_tx_busy)
{
	check_commander_busy(false);
}

ZTEST(lin_pm, test_pm_commander_rx_busy)
{
	check_commander_busy(true);
}

static void slow_bus(void)
{
	struct lin_config config = commander_config;

	config.baudrate = 1000U;
	zassert_ok(lin_configure(commander, &config));
	config = responder_config;
	config.baudrate = 1000U;
	zassert_ok(lin_configure(responder, &config));
}

ZTEST(lin_pm, test_pm_waiting_response)
{
	slow_bus();
	start_pair();
	prepare_transfer(true, 0x90U);
	atomic_set(&hold_response, 1);
	zassert_ok(lin_receive(commander, &commander_msg, K_MSEC(500)));
	zassert_ok(k_sem_take(&header_seen, EVENT_TIMEOUT), "Header was not received");
	zassert_equal(atomic_get(&commander_error), 0, "Response wait already failed");
	zassert_true(pm_device_is_busy(commander));
	zassert_equal(pm_device_action_run(commander, PM_DEVICE_ACTION_SUSPEND), -EBUSY);
	assert_state(commander, PM_DEVICE_STATE_ACTIVE);
	/* stop() explicitly aborts the unanswered transaction. */
}

ZTEST(lin_pm, test_pm_responder_listening)
{
	start_pair();
	zassert_true(pm_device_is_busy(responder));
	zassert_equal(pm_device_action_run(responder, PM_DEVICE_ACTION_SUSPEND), -EBUSY);
	assert_state(responder, PM_DEVICE_STATE_ACTIVE);
	transfer(false, 0xa0U);
}

ZTEST(lin_pm, test_pm_responder_transfer)
{
	start_pair();
	atomic_set(&probe_responder, 1);
	transfer(false, 0xb0U);
	zassert_equal(atomic_get(&responder_pm_result), -EBUSY, "Responder RX accepted PM");
	atomic_set(&responder_pm_result, 0);
	transfer(true, 0xc0U);
	zassert_equal(atomic_get(&responder_pm_result), -EBUSY, "Responder TX accepted PM");
	assert_state(responder, PM_DEVICE_STATE_ACTIVE);
}

ZTEST(lin_pm, test_pm_api_when_suspended)
{
	const struct device *devices[] = {commander, responder};
	struct lin_msg msg = {.id = WRITE_ID, .data_len = LIN_MAX_DLEN};
	struct lin_filter filter = {0};
	struct lin_config config;

	for (size_t i = 0U; i < ARRAY_SIZE(devices); i++) {
		const struct device *dev = devices[i];
		const struct lin_config *expected = i == 0U ? &commander_config : &responder_config;

		zassert_ok(pm_device_action_run(dev, PM_DEVICE_ACTION_SUSPEND));
		zassert_equal(lin_start(dev), -EACCES);
		zassert_equal(lin_stop(dev), -EACCES);
		zassert_equal(lin_configure(dev, expected), -EACCES);
		zassert_equal(lin_send(dev, &msg, TRANSFER_TIMEOUT), -EACCES);
		zassert_equal(lin_receive(dev, &msg, TRANSFER_TIMEOUT), -EACCES);
		zassert_equal(lin_response(dev, &msg, TRANSFER_TIMEOUT), -EACCES);
		zassert_equal(lin_read(dev, &msg, TRANSFER_TIMEOUT), -EACCES);
		zassert_equal(lin_wakeup_send(dev), -EACCES);
		/* These APIs operate on cached state without accessing hardware. */
		zassert_ok(lin_get_config(dev, &config));
		zassert_equal(config.mode, expected->mode);
		zassert_ok(lin_set_event_callback(dev, event_callback,
						  i == 0U ? &commander_msg : &responder_msg));
		zassert_equal(lin_set_rx_filter(dev, &filter), i == 0U ? -EPERM : 0);
		assert_state(dev, PM_DEVICE_STATE_SUSPENDED);
		zassert_false(pm_device_is_busy(dev));
		zassert_ok(pm_device_action_run(dev, PM_DEVICE_ACTION_RESUME));
	}
	start_pair();
	transfer(false, 0xd0U);
}

ZTEST(lin_pm, test_pm_transfer_timeout)
{
	slow_bus();
	/* No responder: expire in software before the slow header completes. */
	zassert_ok(lin_start(commander));
	prepare_transfer(true, 0xe0U);
	zassert_ok(lin_receive(commander, &commander_msg, K_MSEC(1)));
	zassert_ok(k_sem_take(&commander_done, EVENT_TIMEOUT));
	zassert_equal(atomic_get(&commander_error), -ETIMEDOUT);
	zassert_false(pm_device_is_busy(commander));
	cycle_device(commander);
	zassert_ok(lin_start(responder));
	transfer(true, 0xf0U);
}

ZTEST(lin_pm, test_pm_transfer_error)
{
	start_pair();
	prepare_transfer(false, 0x10U);
	/* Mismatched checksum modes inject a real bus error at the receiver. */
	responder_msg.checksum_type = LIN_CHECKSUM_ENHANCED;
	zassert_ok(lin_send(commander, &commander_msg, TRANSFER_TIMEOUT));
	zassert_ok(k_sem_take(&responder_done, EVENT_TIMEOUT));
	zassert_equal(atomic_get(&responder_error), -EIO);
	zassert_true((atomic_get(&responder_flags) & LIN_ERR_INVALID_CHECKSUM) != 0);
	zassert_ok(k_sem_take(&commander_done, EVENT_TIMEOUT));
	zassert_equal(atomic_get(&commander_error), 0);
	zassert_false(pm_device_is_busy(commander));
	/* A new RX without stop/start proves the responder released transfer ownership. */
	transfer(false, 0x20U);
	prepare_transfer(true, 0x30U);
	commander_msg.checksum_type = LIN_CHECKSUM_ENHANCED;
	zassert_ok(lin_receive(commander, &commander_msg, TRANSFER_TIMEOUT));
	zassert_ok(k_sem_take(&commander_done, EVENT_TIMEOUT));
	zassert_equal(atomic_get(&commander_error), -EIO);
	zassert_true((atomic_get(&commander_flags) & LIN_ERR_INVALID_CHECKSUM) != 0);
	zassert_false(pm_device_is_busy(commander));
	zassert_ok(k_sem_take(&responder_done, EVENT_TIMEOUT));
	zassert_equal(atomic_get(&responder_error), 0);
	cycle_device(commander);
	transfer(true, 0x40U);
	/* Responder retains the listening busy claim until explicitly stopped. */
	zassert_true(pm_device_is_busy(responder));
	zassert_ok(lin_stop(responder));
	zassert_false(pm_device_is_busy(responder));
	cycle_device(responder);
	zassert_ok(lin_start(responder));
	transfer(false, 0x20U);
}

ZTEST(lin_pm, test_pm_wakeup_busy)
{
	zassert_ok(lin_start(commander));
	prepare_transfer(false, 0U);
	unsigned int key = irq_lock();
	int ret = lin_wakeup_send(commander);
	int pm_ret = ret == 0 ? pm_device_action_run(commander, PM_DEVICE_ACTION_SUSPEND) : 0;
	bool busy = pm_device_is_busy(commander);

	irq_unlock(key);
	zassert_ok(ret);
	zassert_true(busy);
	zassert_equal(pm_ret, -EBUSY);
	zassert_ok(k_sem_take(&commander_done, EVENT_TIMEOUT));
	zassert_equal(atomic_get(&commander_error), 0);
	zassert_false(pm_device_is_busy(commander));
	cycle_device(commander);
	zassert_ok(lin_start(responder));
	transfer(false, 0x30U);
}

ZTEST(lin_pm, test_pm_repeated_transition)
{
	start_pair();
	for (uint32_t cycle = 0U; cycle < PM_CYCLES; cycle++) {
		cycle_device(commander);
		check_config();
		transfer((cycle & 1U) != 0U, (uint8_t)cycle);
	}
}

ZTEST(lin_pm, test_pm_config_retention)
{
	struct lin_config expected = commander_config;
	struct lin_config config;

	expected.baudrate = 9600U;
	expected.break_len = 15U;
	expected.break_delimiter_len = 2U;
	expected.flags = LIN_BUS_CONFLICT_DETECTION;
	zassert_ok(lin_configure(commander, &expected));
	config = responder_config;
	config.baudrate = expected.baudrate;
	zassert_ok(lin_configure(responder, &config));
	start_pair();
	cycle_device(commander);
	zassert_ok(lin_get_config(commander, &config));
	zassert_equal(config.mode, expected.mode);
	zassert_equal(config.baudrate, expected.baudrate);
	zassert_equal(config.break_len, expected.break_len);
	zassert_equal(config.break_delimiter_len, expected.break_delimiter_len);
	zassert_equal(config.flags, expected.flags);
	transfer(false, 0x40U);
	transfer(true, 0x50U);
}

#if defined(CONFIG_PM) && defined(CONFIG_PM_DEVICE_SYSTEM_MANAGED)
static atomic_t sleep_entries;
static atomic_t sleep_busy;
static atomic_t sleep_state;

static void sleep_entry(enum pm_state state)
{
	enum pm_device_state device_state;

	if (state == PM_STATE_SUSPEND_TO_IDLE) {
		atomic_inc(&sleep_entries);
		atomic_set(&sleep_busy, pm_device_is_busy(commander));
		if (pm_device_state_get(commander, &device_state) == 0) {
			atomic_set(&sleep_state, device_state);
		}
	}
}

static void force_sleep(void)
{
	struct pm_state_info info = {.state = PM_STATE_SUSPEND_TO_IDLE};

	atomic_clear(&sleep_entries);
	zassert_true(pm_state_force(0U, &info));
	k_msleep(10);
	zassert_true(atomic_get(&sleep_entries) > 0, "System PM did not enter sleep");
}
#endif

ZTEST(lin_pm, test_pm_system_sleep)
{
#if defined(CONFIG_PM) && defined(CONFIG_PM_DEVICE_SYSTEM_MANAGED)
	static struct pm_notifier notifier = {.state_entry = sleep_entry};

	slow_bus();
	start_pair();
	pm_notifier_register(&notifier);
	force_sleep();
	/* Snapshot was taken after system-managed device suspension. */
	zassert_equal(atomic_get(&sleep_busy), 0);
	zassert_equal(atomic_get(&sleep_state), PM_DEVICE_STATE_SUSPENDED);
	assert_state(commander, PM_DEVICE_STATE_ACTIVE);
	prepare_transfer(false, 0x60U);
	zassert_ok(lin_send(commander, &commander_msg, K_MSEC(500)));
	force_sleep();
	zassert_equal(atomic_get(&sleep_busy), 1);
	zassert_equal(atomic_get(&sleep_state), PM_DEVICE_STATE_ACTIVE);
	zassert_ok(pm_notifier_unregister(&notifier));
	finish_transfer(false);
#else
	ztest_test_skip();
#endif
}

ZTEST(lin_pm, test_pm_runtime)
{
	if (!IS_ENABLED(CONFIG_PM_DEVICE_RUNTIME)) {
		ztest_test_skip();
		return;
	}
	zassert_ok(pm_device_runtime_enable(commander));
	zassert_true(pm_device_runtime_is_enabled(commander));
	assert_state(commander, PM_DEVICE_STATE_SUSPENDED);
	zassert_equal(pm_device_runtime_usage(commander), 0);
	/* The driver resumes the controller and holds one reference while started. */
	start_pair();
	assert_state(commander, PM_DEVICE_STATE_ACTIVE);
	zassert_equal(pm_device_runtime_usage(commander), 1);
	transfer(false, 0x70U);
	zassert_ok(pm_device_runtime_get(commander));
	zassert_equal(pm_device_runtime_usage(commander), 2);
	zassert_ok(pm_device_runtime_put(commander));
	zassert_equal(pm_device_runtime_usage(commander), 1);
	assert_state(commander, PM_DEVICE_STATE_ACTIVE);
	transfer(true, 0x80U);
	zassert_ok(lin_stop(commander));
	assert_state(commander, PM_DEVICE_STATE_SUSPENDED);
	zassert_equal(pm_device_runtime_usage(commander), 0);
	zassert_ok(pm_device_runtime_disable(commander));
}

ZTEST(lin_pm, test_pm_runtime_enable_after_start)
{
	if (!IS_ENABLED(CONFIG_PM_DEVICE_RUNTIME)) {
		ztest_test_skip();
		return;
	}
	start_pair();
	zassert_ok(pm_device_runtime_enable(commander));
	assert_state(commander, PM_DEVICE_STATE_SUSPENDED);
	zassert_equal(pm_device_runtime_usage(commander), 0);

	/* send() must resume and claim the driver's reference without another start(). */
	transfer(false, 0x90U);
	assert_state(commander, PM_DEVICE_STATE_ACTIVE);
	zassert_equal(pm_device_runtime_usage(commander), 1);
	transfer(true, 0xA0U);
	zassert_ok(lin_stop(commander));
	assert_state(commander, PM_DEVICE_STATE_SUSPENDED);
	zassert_equal(pm_device_runtime_usage(commander), 0);
}

ZTEST(lin_pm, test_pm_runtime_reenable)
{
	if (!IS_ENABLED(CONFIG_PM_DEVICE_RUNTIME)) {
		ztest_test_skip();
		return;
	}
	zassert_ok(pm_device_runtime_enable(commander));
	start_pair();

	for (unsigned int i = 0; i < 4; i++) {
		zassert_equal(pm_device_runtime_usage(commander), 1);
		zassert_ok(pm_device_runtime_disable(commander));
		zassert_ok(pm_device_runtime_enable(commander));
		assert_state(commander, PM_DEVICE_STATE_SUSPENDED);
		zassert_equal(pm_device_runtime_usage(commander), 0);

		if (i == 0) {
			/* Cached ownership must not make stop() fail with -EACCES. */
			zassert_ok(lin_stop(commander));
			zassert_equal(pm_device_runtime_usage(commander), 0);
			zassert_ok(lin_start(commander));
		} else if (i == 1) {
			zassert_equal(lin_start(commander), -EALREADY);
		} else if (i == 2) {
			zassert_equal(lin_configure(commander, &commander_config), -EBUSY);
		} else {
			/* A nonzero usage count may belong entirely to the application. */
			zassert_ok(pm_device_runtime_get(commander));
			zassert_equal(pm_device_runtime_usage(commander), 1);
			transfer(true, 0xB0U);
			zassert_equal(pm_device_runtime_usage(commander), 2);
			zassert_ok(pm_device_runtime_put(commander));
		}
		assert_state(commander, PM_DEVICE_STATE_ACTIVE);
		zassert_equal(pm_device_runtime_usage(commander), 1);
		transfer(false, 0xC0U + i);
	}
	zassert_ok(lin_stop(commander));
	assert_state(commander, PM_DEVICE_STATE_SUSPENDED);
	zassert_equal(pm_device_runtime_usage(commander), 0);
}

ZTEST_SUITE(lin_pm, NULL, setup, before, after, NULL);
