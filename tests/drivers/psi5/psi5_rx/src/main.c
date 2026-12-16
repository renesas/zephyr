/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/psi5/psi5.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "psi5_emu.h"

#define PSI5_NODE          DT_ALIAS(psi5_0)
#define PSI5_CHANNEL       0U
#define PSI5_MAX_RX_BUFFER 1U
#define PSI5_RX_TIMEOUT    K_MSEC(100)
#define PSI5_NO_CB_WINDOW  K_MSEC(20)
#define PSI5_TX_TIMEOUT    K_MSEC(200)
#define PSI5_STOP_TIMEOUT  K_MSEC(200)

#define PSI5_EMU_DATA            0x1E7U
#define PSI5_EMU_RESTART_DATA    0x0ABU
#define PSI5_EMU_DATA_LEN        10U
#define PSI5_EMU_BAD_PARITY_DATA (0x3F3U | BIT(PSI5_EMU_DATA_LEN))
#define PSI5_EMU_BAD_PARITY_LEN  (PSI5_EMU_DATA_LEN + 1U)
#define PSI5_EMU_SMC_RESET_DATA  0x0F0U
#define PSI5_EMU_SMC_CRC         0x20U
#define PSI5_SMC_EXP_ID          0x55U
#define PSI5_SMC_EXP_DATA        0x3E1U
#define PSI5_SMC_TIMEOUT         K_MSEC(100)

#define PSI5_TX_DATA_FIT     0x3FU
#define PSI5_TX_DATA_OVER    0x40U
#define PSI5_TX_DATA_OVER_HI UINT64_C(0x100000000)

#define PSI5_SMC_SLOT_NODE DT_NODELABEL(psi50_ch0_rx_slot0)
#define PSI5_TEST_SMC      DT_PROP_OR(PSI5_SMC_SLOT_NODE, has_smc, 0)
#define PSI5_CH_NODE       DT_NODELABEL(psi50_ch0)
#define PSI5_TEST_ASYNC    DT_PROP_OR(PSI5_CH_NODE, async_mode, 0)
#define PSI5_NODE1         DT_ALIAS(psi5_1)
#define PSI5_TEST_MULTI    DT_NODE_HAS_STATUS_OKAY(PSI5_NODE1)

#define PSI5_SLOT1_NODE DT_NODELABEL(psi50_ch0_rx_slot1)
#define PSI5_TEST_MULTISLOT DT_NODE_HAS_STATUS_OKAY(PSI5_SLOT1_NODE)
#define PSI5_MS_GAP_US 60U
#define PSI5_MS_DATA0 0x1E7U
#define PSI5_MS_DATA1 0x0ABU
#define PSI5_MS_DATA0_NEW 0x155U
#define PSI5_RX_LOG_SIZE 4U
#define PSI5_SLOT0_NODE DT_NODELABEL(psi50_ch0_rx_slot0)
#define PSI5_SLOT0_LEN DT_PROP_OR(PSI5_SLOT0_NODE, data_length, 10)
#define PSI5_SLOT0_PARITY DT_PROP(PSI5_SLOT0_NODE, has_parity)
/* Tests that send fixed 10-bit parity frames only run with the board slot 0 setting */
#define PSI5_RX_BASELINE ((PSI5_SLOT0_LEN == 10) && PSI5_SLOT0_PARITY)
#define PSI5_TEST_DATA_LENGTH ((PSI5_SLOT0_LEN != 10) && PSI5_SLOT0_PARITY)
#define PSI5_TEST_CRC ((PSI5_SLOT0_LEN == 10) && !PSI5_SLOT0_PARITY)
#define PSI5_DL_PATTERN 0x0A5C3E1FU
#if DT_NODE_HAS_PROP(PSI5_CH_NODE, tx_frame)
#define PSI5_TEST_TX_XLONG DT_ENUM_HAS_VALUE(PSI5_CH_NODE, tx_frame, x_long_31_1s)
#else
#define PSI5_TEST_TX_XLONG 0
#endif
#define PSI5_TX_XLONG_MAX 0x3FFFFFU
#define PSI5_TX_XLONG_TIMEOUT K_MSEC(500)

int psi5_emu_init(void);
int psi5_emu_send_frame(uint32_t data, uint8_t data_len, bool has_parity);
int psi5_emu_send_smc_pattern(uint8_t crc6);
int psi5_emu_send_frame_synced(uint32_t data, uint8_t data_len, bool has_parity);

static const struct device *const psi5_dev = DEVICE_DT_GET(PSI5_NODE);
static struct k_sem rx_sem;
static struct k_sem smc_sem;
static struct k_sem tx_sem;
static struct psi5_frame data_frame[PSI5_MAX_RX_BUFFER];
static struct psi5_frame serial_frame[PSI5_MAX_RX_BUFFER];

struct rx_result_data {
	uint32_t callback_count;
	uint32_t error_count;
	uint32_t num_frames;
	uint8_t channel;
};

struct smc_result_data {
	uint32_t callback_count;
	uint32_t error_count;
	uint32_t num_frames;
};

static volatile struct rx_result_data rx_result;
static volatile struct smc_result_data smc_result;
static volatile uint32_t tx_callback_count;
static volatile int tx_status[4];
/* Every data frame delivered to rx_data_frame_cb (max_num_frame = 1 -> 1 frame/callback) */
static struct psi5_frame rx_log[PSI5_RX_LOG_SIZE];
static volatile uint32_t rx_log_cnt;

static void reset_rx_result(void)
{
	rx_result = (struct rx_result_data){0};
	data_frame[0] = (struct psi5_frame){0};
	rx_log_cnt = 0U;
	k_sem_reset(&rx_sem);
}

static void reset_smc_result(void)
{
	smc_result = (struct smc_result_data){0};
	serial_frame[0] = (struct psi5_frame){0};
	k_sem_reset(&smc_sem);
}

static void rx_data_frame_cb(const struct device *dev, uint8_t channel_id,
			     uint32_t num_frame, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	rx_result.callback_count++;
	rx_result.error_count += (num_frame == 0U);
	rx_result.num_frames = num_frame;
	rx_result.channel = channel_id;
	for (uint32_t i = 0U; (i < num_frame) && (rx_log_cnt < PSI5_RX_LOG_SIZE); i++) {
		rx_log[rx_log_cnt++] = data_frame[i];
	}
	k_sem_give(&rx_sem);
}

static void rx_serial_frame_cb(const struct device *dev, uint8_t channel_id,
			       uint32_t num_frame, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(channel_id);
	ARG_UNUSED(user_data);

	smc_result.callback_count++;
	smc_result.error_count += (num_frame == 0U);
	smc_result.num_frames = num_frame;
	k_sem_give(&smc_sem);
}

static void tx_cb(const struct device *dev, uint8_t channel_id, int status,
		  void *user_data)
{
	uint32_t request = (uint32_t)(uintptr_t)user_data;

	ARG_UNUSED(dev);
	ARG_UNUSED(channel_id);

	tx_callback_count++;
	if (request < ARRAY_SIZE(tx_status)) {
		tx_status[request] = status;
	}
	k_sem_give(&tx_sem);
}

static struct psi5_rx_callback_config serial_cb_cfg = {
	.callback = rx_serial_frame_cb,
	.frame = serial_frame,
	.max_num_frame = ARRAY_SIZE(serial_frame),
};

static struct psi5_rx_callback_config data_cb_cfg = {
	.callback = rx_data_frame_cb,
	.frame = data_frame,
	.max_num_frame = ARRAY_SIZE(data_frame),
};

static struct psi5_rx_callback_configs callback_configs = {
	.serial_frame = &serial_cb_cfg,
	.data_frame = &data_cb_cfg,
};

#if PSI5_TEST_MULTI
static const struct device *const psi5_dev1 = DEVICE_DT_GET(PSI5_NODE1);
static struct k_sem rx1_sem;
static struct psi5_frame data_frame1[PSI5_MAX_RX_BUFFER];
static struct psi5_frame serial_frame1[PSI5_MAX_RX_BUFFER];
static volatile struct rx_result_data rx1_result;
static const struct device *volatile rx1_dev;

static void reset_rx1_result(void)
{
	rx1_result = (struct rx_result_data){0};
	data_frame1[0] = (struct psi5_frame){0};
	rx1_dev = NULL;
	k_sem_reset(&rx1_sem);
}

static void rx1_data_frame_cb(const struct device *dev, uint8_t channel_id,
			      uint32_t num_frame, void *user_data)
{
	ARG_UNUSED(user_data);

	rx1_dev = dev;
	rx1_result.callback_count++;
	rx1_result.error_count += (num_frame == 0U);
	rx1_result.num_frames = num_frame;
	rx1_result.channel = channel_id;
	k_sem_give(&rx1_sem);
}

static void rx1_serial_frame_cb(const struct device *dev, uint8_t channel_id,
				uint32_t num_frame, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(channel_id);
	ARG_UNUSED(num_frame);
	ARG_UNUSED(user_data);
}

static struct psi5_rx_callback_config serial_cb_cfg1 = {
	.callback = rx1_serial_frame_cb,
	.frame = serial_frame1,
	.max_num_frame = ARRAY_SIZE(serial_frame1),
};

static struct psi5_rx_callback_config data_cb_cfg1 = {
	.callback = rx1_data_frame_cb,
	.frame = data_frame1,
	.max_num_frame = ARRAY_SIZE(data_frame1),
};

static struct psi5_rx_callback_configs callback_configs1 = {
	.serial_frame = &serial_cb_cfg1,
	.data_frame = &data_cb_cfg1,
};
#endif /* PSI5_TEST_MULTI */

static int send_frame(uint32_t data, uint8_t data_len, bool has_parity)
{
	if (PSI5_TEST_ASYNC) {
		return psi5_emu_send_frame(data, data_len, has_parity);
	}
	return psi5_emu_send_frame_synced(data, data_len, has_parity);
}

/*
 * The driver does not wait: psi5_stop_sync() returns -EBUSY while a TX frame is still
 * in the TX buffer. The application retries until the frame has been sent.
 */
static int stop_sync_wait(void)
{
	k_timepoint_t end = sys_timepoint_calc(PSI5_STOP_TIMEOUT);
	int ret;

	do {
		ret = psi5_stop_sync(psi5_dev, PSI5_CHANNEL);
		if (ret != -EBUSY) {
			return ret;
		}
		k_msleep(1);
	} while (!sys_timepoint_expired(end));

	return ret;
}

static void *psi5_rx_setup(void)
{
	int ret;

	zassert_true(device_is_ready(psi5_dev), "PSI5 device is not ready");
	k_sem_init(&rx_sem, 0, 1);
	k_sem_init(&smc_sem, 0, 1);
	k_sem_init(&tx_sem, 0, 4);

	zassert_ok(psi5_emu_init(), "Failed to initialize PSI5 emulator");
	zassert_ok(psi5_register_callback(psi5_dev, PSI5_CHANNEL, callback_configs),
		   "Failed to register callbacks");

#if PSI5_TEST_MULTI
	zassert_true(device_is_ready(psi5_dev1), "PSI5 device 1 is not ready");
	k_sem_init(&rx1_sem, 0, 1);
	zassert_ok(psi5_register_callback(psi5_dev1, PSI5_CHANNEL, callback_configs1),
		   "Failed to register callbacks on psi5-1");
#endif

	ret = psi5_start_sync(psi5_dev, PSI5_CHANNEL);
	if (PSI5_TEST_ASYNC) {
		zassert_equal(ret, -ENOTSUP, "start_sync returned %d", ret);
	} else {
		zassert_ok(ret, "start_sync returned %d", ret);
	}

	return NULL;
}

static void psi5_rx_teardown(void *fixture)
{
	int ret;

	ARG_UNUSED(fixture);
	if (PSI5_TEST_ASYNC) {
		ret = psi5_stop_sync(psi5_dev, PSI5_CHANNEL);
		zassert_equal(ret, -ENOTSUP, "stop_sync returned %d", ret);
	} else {
		ret = stop_sync_wait();
		zassert_ok(ret, "stop_sync returned %d", ret);
	}
}

ZTEST(psi5_rx, test_receive_reference_data_frame)
{
	if (!PSI5_RX_BASELINE) {
		ztest_test_skip();
	}

	reset_rx_result();
	zassert_ok(send_frame(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN, true),
		   "Failed to send reference frame");
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "RX callback timeout");

	zassert_equal(rx_result.num_frames, 1U, "Expected one frame");
	zassert_equal(rx_result.channel, PSI5_CHANNEL, "Unexpected channel");
	zassert_equal(data_frame[0].type, PSI5_DATA_FRAME, "Unexpected type");
	zassert_equal(data_frame[0].data, PSI5_EMU_DATA, "Unexpected data");
	zassert_equal(data_frame[0].slot_number, 0U, "Unexpected slot");
}

ZTEST(psi5_rx, test_rx_frame_error)
{
	if (!PSI5_RX_BASELINE) {
		ztest_test_skip();
	}

	reset_rx_result();
	zassert_ok(send_frame(PSI5_EMU_BAD_PARITY_DATA, PSI5_EMU_BAD_PARITY_LEN, false),
		   "Failed to send bad-parity frame");
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "Error callback timeout");
	k_msleep(10);

	zassert_equal(rx_result.num_frames, 0U, "Bad frame reported as valid");
	zassert_equal(rx_result.error_count, 1U, "Expected one error callback");
	zassert_equal(rx_result.callback_count, 1U, "Unexpected duplicate callback");

	reset_rx_result();
	zassert_ok(send_frame(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN, true),
		   "Failed to send recovery frame");
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "Recovery callback timeout");
	zassert_equal(rx_result.num_frames, 1U, "Receiver did not recover");
	zassert_equal(data_frame[0].data, PSI5_EMU_DATA, "Unexpected recovery data");
}

ZTEST(psi5_rx, test_rx_serial_message)
{
	if (!PSI5_TEST_SMC || !PSI5_TEST_ASYNC) {
		ztest_test_skip();
	}

	reset_rx_result();
	zassert_ok(send_frame(PSI5_EMU_SMC_RESET_DATA, PSI5_EMU_DATA_LEN, true),
		   "Failed to send SMC reset frame");
	(void)k_sem_take(&rx_sem, PSI5_RX_TIMEOUT);

	reset_rx_result();
	reset_smc_result();
	zassert_ok(psi5_emu_send_smc_pattern(PSI5_EMU_SMC_CRC),
		   "Failed to send SMC pattern");
	zassert_ok(k_sem_take(&smc_sem, PSI5_SMC_TIMEOUT), "SMC callback timeout");
	k_msleep(10);

	zassert_equal(smc_result.error_count, 0U, "SMC error reported");
	zassert_equal(smc_result.callback_count, 1U, "Unexpected SMC callback count");
	zassert_equal(smc_result.num_frames, 1U, "Expected one message");
	zassert_equal(serial_frame[0].type, PSI5_SERIAL_FRAME_8_BIT_ID, "Unexpected type");
	zassert_equal(serial_frame[0].serial.id, PSI5_SMC_EXP_ID, "Unexpected ID");
	zassert_equal(serial_frame[0].serial.data, PSI5_SMC_EXP_DATA, "Unexpected data");
	zassert_equal(serial_frame[0].crc, PSI5_EMU_SMC_CRC, "Unexpected CRC");
	zassert_equal(serial_frame[0].slot_number, 0U, "Unexpected slot");
	zassert_equal(rx_result.error_count, 0U, "Data error during SMC");
}

ZTEST(psi5_rx, test_rx_stop_start)
{
	int ret;

	if (PSI5_TEST_ASYNC || !PSI5_RX_BASELINE) {
		ztest_test_skip();
	}

	zassert_ok(psi5_stop_sync(psi5_dev, PSI5_CHANNEL), "stop_sync failed");
	reset_rx_result();
	zassert_ok(psi5_emu_send_frame(PSI5_EMU_RESTART_DATA, PSI5_EMU_DATA_LEN, true),
		   "Failed to send while stopped");
	ret = k_sem_take(&rx_sem, PSI5_NO_CB_WINDOW);
	zassert_equal(ret, -EAGAIN, "Callback received while stopped");
	zassert_equal(rx_result.callback_count, 0U, "Unexpected callback while stopped");

	zassert_ok(psi5_start_sync(psi5_dev, PSI5_CHANNEL), "restart failed");
	reset_rx_result();
	zassert_ok(send_frame(PSI5_EMU_RESTART_DATA, PSI5_EMU_DATA_LEN, true),
		   "Failed to send after restart");
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "RX timeout after restart");
	zassert_equal(rx_result.num_frames, 1U, "Expected one frame");
	zassert_equal(data_frame[0].data, PSI5_EMU_RESTART_DATA, "Stale or invalid data");
}

ZTEST(psi5_rx, test_async_mode)
{
	if (!PSI5_TEST_ASYNC) {
		ztest_test_skip();
	}

	zassert_equal(psi5_start_sync(psi5_dev, PSI5_CHANNEL), -ENOTSUP,
		      "start_sync must be unsupported");
	zassert_equal(psi5_stop_sync(psi5_dev, PSI5_CHANNEL), -ENOTSUP,
		      "stop_sync must be unsupported");
	zassert_equal(psi5_send(psi5_dev, PSI5_CHANNEL, 0x2AU, K_NO_WAIT, tx_cb, NULL),
		      -ENOTSUP, "send must be unsupported");

	reset_rx_result();
	zassert_ok(send_frame(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN, true), "Send failed");
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "Async RX timeout");
	zassert_equal(rx_result.num_frames, 1U, "Expected one frame");
	zassert_equal(data_frame[0].data, PSI5_EMU_DATA, "Unexpected data");
}

ZTEST(psi5_rx, test_tx_data_width)
{
	int ret;

	if (PSI5_TEST_ASYNC || PSI5_TEST_TX_XLONG) {
		ztest_test_skip();
	}

	tx_callback_count = 0U;
	for (uint32_t i = 0U; i < ARRAY_SIZE(tx_status); i++) {
		tx_status[i] = 1;
	}
	k_sem_reset(&tx_sem);

	zassert_ok(psi5_send(psi5_dev, PSI5_CHANNEL, PSI5_TX_DATA_FIT,
			     PSI5_TX_TIMEOUT, tx_cb, (void *)0U), "Valid send failed");
	zassert_ok(k_sem_take(&tx_sem, PSI5_TX_TIMEOUT), "TX callback timeout");
	zassert_equal(tx_status[0], 0, "Unexpected TX status");

	zassert_equal(psi5_send(psi5_dev, PSI5_CHANNEL, PSI5_TX_DATA_OVER,
				K_NO_WAIT, tx_cb, (void *)1U), -EMSGSIZE,
		      "Oversized data was not rejected");
	zassert_equal(psi5_send(psi5_dev, PSI5_CHANNEL, PSI5_TX_DATA_OVER_HI,
				K_NO_WAIT, tx_cb, (void *)1U), -EMSGSIZE,
		      "High-bit data was not rejected");
	ret = k_sem_take(&tx_sem, PSI5_NO_CB_WINDOW);
	zassert_equal(ret, -EAGAIN, "Callback received for rejected data");

	zassert_ok(psi5_send(psi5_dev, PSI5_CHANNEL, 0x01U, PSI5_TX_TIMEOUT,
			     tx_cb, (void *)1U), "Send after error failed");
	zassert_ok(k_sem_take(&tx_sem, PSI5_TX_TIMEOUT), "TX callback timeout");

	zassert_ok(stop_sync_wait(), "stop_sync failed");
	zassert_equal(psi5_send(psi5_dev, PSI5_CHANNEL, PSI5_TX_DATA_OVER,
				K_NO_WAIT, tx_cb, (void *)2U), -ENETDOWN,
		      "Stopped state must take priority");
	zassert_ok(psi5_start_sync(psi5_dev, PSI5_CHANNEL), "restart failed");
}

ZTEST(psi5_rx, test_tx_blocking_send_completes)
{
	int stop_ret;

	if (PSI5_TEST_ASYNC) {
		ztest_test_skip();
	}

	zassert_ok(psi5_send(psi5_dev, PSI5_CHANNEL, 0x15U, PSI5_TX_TIMEOUT, NULL, NULL),
		   "Blocking send failed");

	/* No retry: the TX must already be idle */
	stop_ret = psi5_stop_sync(psi5_dev, PSI5_CHANNEL);

	/* Restore the started state expected by the other tests and the teardown */
	if (stop_ret == -EBUSY) {
		zassert_ok(stop_sync_wait(), "stop_sync failed");
	}
	if ((stop_ret == 0) || (stop_ret == -EBUSY)) {
		zassert_ok(psi5_start_sync(psi5_dev, PSI5_CHANNEL), "restart failed");
	}

	zassert_equal(stop_ret, 0, "TX still busy after blocking send returned (%d)",
		      stop_ret);
}

ZTEST(psi5_rx, test_tx_rx_concurrent)
{
	if (PSI5_TEST_ASYNC || !PSI5_RX_BASELINE) {
		ztest_test_skip();
	}

	tx_callback_count = 0U;
	for (uint32_t i = 0U; i < ARRAY_SIZE(tx_status); i++) {
		tx_status[i] = 1;
	}
	k_sem_reset(&tx_sem);
	reset_rx_result();

	zassert_ok(psi5_send(psi5_dev, PSI5_CHANNEL, 0x15U, K_NO_WAIT,
			     tx_cb, (void *)0U), "Concurrent TX failed");
	zassert_ok(send_frame(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN, true),
		   "Concurrent RX frame failed");
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "Concurrent RX timeout");
	zassert_equal(data_frame[0].data, PSI5_EMU_DATA, "Unexpected RX data");
	zassert_ok(k_sem_take(&tx_sem, PSI5_TX_TIMEOUT), "Concurrent TX timeout");
	zassert_equal(tx_status[0], 0, "Unexpected TX status");

	/* Back-to-back request: tx_sem was released by the previous completion */
	zassert_ok(psi5_send(psi5_dev, PSI5_CHANNEL, 0x2AU, K_NO_WAIT,
			     tx_cb, (void *)1U), "Second request failed");
	zassert_ok(k_sem_take(&tx_sem, PSI5_TX_TIMEOUT), "Second request timeout");
	zassert_equal(tx_status[1], 0, "Unexpected second TX status");
}

ZTEST(psi5_rx, test_multichannel_same_frame)
{
#if PSI5_TEST_MULTI
	if (!PSI5_TEST_ASYNC) {
		ztest_test_skip();
	}

	reset_rx_result();
	reset_rx1_result();

	zassert_ok(send_frame(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN, true), "Send failed");

	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "psi5-0 RX timeout");
	zassert_ok(k_sem_take(&rx1_sem, PSI5_RX_TIMEOUT), "psi5-1 RX timeout");

	zassert_equal(rx_result.num_frames, 1U, "psi5-0: expected one frame");
	zassert_equal(data_frame[0].type, PSI5_DATA_FRAME, "psi5-0: wrong frame type");
	zassert_equal(data_frame[0].data, PSI5_EMU_DATA, "psi5-0: unexpected data");

	zassert_equal(rx1_result.num_frames, 1U, "psi5-1: expected one frame");
	zassert_equal(data_frame1[0].type, PSI5_DATA_FRAME, "psi5-1: wrong frame type");
	zassert_equal(data_frame1[0].data, PSI5_EMU_DATA, "psi5-1: unexpected data");
	zassert_equal_ptr(rx1_dev, psi5_dev1, "psi5-1: callback from wrong device");
#else
	ztest_test_skip();
#endif
}

#if PSI5_TEST_MULTISLOT
static int wait_rx_frames(uint32_t count, k_timeout_t timeout)
{
	k_timepoint_t end = sys_timepoint_calc(timeout);

	while (rx_log_cnt < count) {
		if (sys_timepoint_expired(end)) {
			return -EAGAIN;
		}
		k_msleep(1);
	}

	return 0;
}

static const struct psi5_frame *find_slot_frame(uint8_t slot)
{
	for (uint32_t i = 0U; i < rx_log_cnt; i++) {
		if (rx_log[i].slot_number == slot) {
			return &rx_log[i];
		}
	}

	return NULL;
}

static void print_rx_log(void)
{
	for (uint32_t i = 0U; i < rx_log_cnt; i++) {
		TC_PRINT("frame %u: slot %u data 0x%03x\n", i, rx_log[i].slot_number,
			(uint32_t)rx_log[i].data);
	}
}

static const struct psi5_emu_slot ms_two_slots[] = {
	{ .data = PSI5_MS_DATA0, .data_len = PSI5_EMU_DATA_LEN, .has_parity = true },
	{ .data = PSI5_MS_DATA1, .data_len = PSI5_EMU_DATA_LEN, .has_parity = true,
	.gap_us = PSI5_MS_GAP_US },
};
#endif /* PSI5_TEST_MULTISLOT */

ZTEST(psi5_rx, test_rx_multislot_2)
{
#if PSI5_TEST_MULTISLOT
	const struct psi5_frame *f;

	reset_rx_result();
	zassert_ok(psi5_emu_send_slots_synced(ms_two_slots, ARRAY_SIZE(ms_two_slots)),
		"Failed to send 2-slot pattern");
	(void)wait_rx_frames(2U, PSI5_RX_TIMEOUT);
	k_sleep(PSI5_NO_CB_WINDOW);
	print_rx_log();

	zassert_equal(rx_log_cnt, 2U, "Expected 2 frames, got %u", rx_log_cnt);
	zassert_equal(rx_result.error_count, 0U, "RX error reported");
	f = find_slot_frame(0U);
	zassert_not_null(f, "No frame in slot 0");
	zassert_equal(f->data, PSI5_MS_DATA0, "Slot 0 data 0x%x", (uint32_t)f->data);
	f = find_slot_frame(1U);
	zassert_not_null(f, "No frame in slot 1");
	zassert_equal(f->data, PSI5_MS_DATA1, "Slot 1 data 0x%x", (uint32_t)f->data);
#else
	ztest_test_skip();
#endif
}

ZTEST(psi5_rx, test_rx_multislot_silent_slot)
{
#if PSI5_TEST_MULTISLOT
	const struct psi5_emu_slot slot0_only[] = {
		{ .data = PSI5_MS_DATA0_NEW, .data_len = PSI5_EMU_DATA_LEN, .has_parity = true },
	};

	reset_rx_result();
	zassert_ok(psi5_emu_send_slots_synced(ms_two_slots, ARRAY_SIZE(ms_two_slots)),
		"Failed to send 2-slot pattern");
	zassert_ok(wait_rx_frames(2U, PSI5_RX_TIMEOUT), "First period: got %u frames",
		rx_log_cnt);

	reset_rx_result();
	zassert_ok(psi5_emu_send_slots_synced(slot0_only, ARRAY_SIZE(slot0_only)),
		"Failed to send slot 0 frame");
	(void)wait_rx_frames(1U, PSI5_RX_TIMEOUT);
	k_sleep(PSI5_NO_CB_WINDOW);
	print_rx_log();

	zassert_equal(rx_log_cnt, 1U, "Slot 1 repeated an old frame (%u frames)", rx_log_cnt);
	zassert_equal(rx_log[0].slot_number, 0U, "Unexpected slot");
	zassert_equal(rx_log[0].data, PSI5_MS_DATA0_NEW, "Unexpected data");
#else
	ztest_test_skip();
#endif
}

ZTEST(psi5_rx, test_rx_data_length)
{
	const uint8_t len = PSI5_SLOT0_LEN;
	const uint32_t data = PSI5_DL_PATTERN >> (28U - len);

	if (!PSI5_TEST_DATA_LENGTH || PSI5_TEST_ASYNC) {
		ztest_test_skip();
	}

	reset_rx_result();
	zassert_ok(send_frame(data, len, true), "Failed to send %u-bit frame", len);
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "RX callback timeout");
	TC_PRINT("%u-bit frame: sent 0x%07x got 0x%07x\n", len, data,
		 (uint32_t)data_frame[0].data);
	zassert_equal(rx_result.num_frames, 1U, "Expected one frame");
	zassert_equal(data_frame[0].data, data, "Unexpected data");
}

ZTEST(psi5_rx, test_rx_crc)
{
	const uint8_t crc = psi5_emu_crc3(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN);
	uint32_t frames;
	uint32_t rx_data;
	uint8_t rx_crc;

	if (!PSI5_TEST_CRC || PSI5_TEST_ASYNC) {
		ztest_test_skip();
	}

	reset_rx_result();
	zassert_ok(psi5_emu_send_frame_crc_synced(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN, 0U),
		 "Failed to send CRC frame");
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "RX callback timeout");
	frames = rx_result.num_frames;
	rx_data = (uint32_t)data_frame[0].data;
	rx_crc = data_frame[0].crc;
	TC_PRINT("CRC frame: %u frame(s) data 0x%03x crc %u expected crc %u\n",
		 frames, rx_data, rx_crc, crc);

	if (frames == 0U) {
		/* Find the CRC the hardware accepts to check the emulator CRC algorithm (R3) */
		for (uint8_t x = 1U; x < 8U; x++) {
			reset_rx_result();
			(void)psi5_emu_send_frame_crc_synced(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN, x);
			if ((k_sem_take(&rx_sem, PSI5_RX_TIMEOUT) == 0) &&
			    (rx_result.num_frames == 1U)) {
				TC_PRINT("hardware accepts crc %u\n", (uint32_t)(crc ^ x));
			}
		}
	}

	zassert_equal(frames, 1U, "Frame with correct CRC rejected");
	zassert_equal(rx_data, PSI5_EMU_DATA, "Unexpected data");
	zassert_equal(rx_crc, crc, "Unexpected CRC");
}

ZTEST(psi5_rx, test_rx_crc_error)
{
	if (!PSI5_TEST_CRC || PSI5_TEST_ASYNC) {
		ztest_test_skip();
	}

	reset_rx_result();
	zassert_ok(psi5_emu_send_frame_crc_synced(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN, 0x1U),
		 "Failed to send bad-CRC frame");
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "Error callback timeout");
	k_msleep(10);
	zassert_equal(rx_result.num_frames, 0U, "Bad CRC frame reported as valid");
	zassert_equal(rx_result.error_count, 1U, "Expected one error callback");

	reset_rx_result();
	zassert_ok(psi5_emu_send_frame_crc_synced(PSI5_EMU_DATA, PSI5_EMU_DATA_LEN, 0U),
		 "Failed to send recovery frame");
	zassert_ok(k_sem_take(&rx_sem, PSI5_RX_TIMEOUT), "Recovery callback timeout");
	zassert_equal(rx_result.num_frames, 1U, "Receiver did not recover");
	zassert_equal(data_frame[0].data, PSI5_EMU_DATA, "Unexpected recovery data");
}

ZTEST(psi5_rx, test_tx_xlong)
{
	int ret;

	if (!PSI5_TEST_TX_XLONG || PSI5_TEST_ASYNC) {
		ztest_test_skip();
	}

	tx_callback_count = 0U;
	tx_status[0] = 1;
	k_sem_reset(&tx_sem);

	zassert_ok(psi5_send(psi5_dev, PSI5_CHANNEL, PSI5_TX_XLONG_MAX, PSI5_TX_XLONG_TIMEOUT,
			 tx_cb, (void *)0U), "X-Long send failed");
	zassert_ok(k_sem_take(&tx_sem, PSI5_TX_XLONG_TIMEOUT), "X-Long TX callback timeout");
	zassert_equal(tx_status[0], 0, "Unexpected TX status %d", tx_status[0]);

	zassert_equal(psi5_send(psi5_dev, PSI5_CHANNEL, PSI5_TX_XLONG_MAX + 1U, K_NO_WAIT,
				tx_cb, (void *)1U), -EMSGSIZE, "Oversized data accepted");
	ret = k_sem_take(&tx_sem, PSI5_NO_CB_WINDOW);
	zassert_equal(ret, -EAGAIN, "Callback received for rejected data");
}

ZTEST_SUITE(psi5_rx, NULL, psi5_rx_setup, NULL, NULL, psi5_rx_teardown);
