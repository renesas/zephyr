/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Controller board: checks the result of the bus init, CCC, IBIs and private
 * transfers against the target board, which runs the target application of this
 * test. With CONFIG_CTRL_TGT_HANDOFF, the controller handoff to the target board
 * (secondary controller) and back replaces the IBI suite. Without it, ENTDAA and
 * the attach of an I2C device at run time are checked too. Legacy I2C transfers
 * are checked by ../../rh850_i2c_sensor.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i3c.h>
#ifdef CONFIG_I3C_TARGET
/* The target API exists in a dual-role build only */
#include <zephyr/drivers/i3c/target_device.h>
#endif
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "ctrl_tgt.h"

#define I3C_NODE DT_NODELABEL(i3c1)
#define TGT_NODE DT_NODELABEL(tgt_board)

#define TGT_SA  DT_PROP_BY_IDX(TGT_NODE, reg, 0)
#define TGT_DA  DT_PROP(TGT_NODE, assigned_address)
#define TGT_PID                                                                                    \
	(((uint64_t)DT_PROP_BY_IDX(TGT_NODE, reg, 1) << 32) | DT_PROP_BY_IDX(TGT_NODE, reg, 2))

BUILD_ASSERT(TGT_PID == CTRL_TGT_TGT_PID, "tgt_board PID differs from CTRL_TGT_TGT_PID");
BUILD_ASSERT(!IS_ENABLED(CONFIG_CTRL_TGT_HANDOFF) ||
		     (IS_ENABLED(CONFIG_I3C_TARGET) && IS_ENABLED(CONFIG_I3C_USE_IBI)),
	     "CONFIG_CTRL_TGT_HANDOFF needs CONFIG_I3C_DUAL_ROLE and CONFIG_I3C_USE_IBI");

#define CANARY_LEN   4U
#define CANARY_BYTE  0xEEU
/* Message buffers start at a word boundary plus 0 to SHIFT_MAX bytes */
#define SHIFT_MAX    3U
#define RX_BUF_SIZE  (SHIFT_MAX + CTRL_TGT_MEM_SIZE + CANARY_LEN)
/* Time for the target board to reload its TX FIFO after a transfer */
#define TGT_RELOAD_MS 5

/* Merge buffer of the controller: longest write made of several messages */
#define CONCAT_BUF_SIZE DT_PROP(I3C_NODE, zephyr_concat_buf_size)
/* Data bytes of the writes made of a register address message and a data message */
#define CONCAT_DATA_LEN 16U

BUILD_ASSERT((1U + CONCAT_DATA_LEN) <= CONCAT_BUF_SIZE,
	     "zephyr,concat-buf-size too small for test_write_merged");

/* Data bytes at each offset and transfers per length in test_write_restart_read */
#define SR_DATA_LEN 64U
#define SR_ROUNDS   20U
/* Rounds of test_tx_write_read_again for each length of the first read */
#define READ_AGAIN_ROUNDS 4U

/* Longest length of the unaligned transfers */
#define LONG_LEN 64U

/* The bus init takes a struct device for each target node */
DEVICE_DT_DEFINE(TGT_NODE, NULL, NULL, NULL, NULL, POST_KERNEL,
		 CONFIG_APPLICATION_INIT_PRIORITY, NULL);

static const struct device *const bus = DEVICE_DT_GET(I3C_NODE);
static struct i3c_device_desc *tgt;

/* test_main() runs the suites one step at a time, in this order */
enum run_step {
	STEP_BUS_INIT,
	STEP_CCC,
	STEP_IBI,
	STEP_XFER,
	STEP_ALIGN,
	STEP_HANDOFF,
	STEP_ATTACH,
	STEP_COUNT,
};

/* Suite predicate: state is the current step, NULL runs every suite */
static bool run_step_is(const void *state, uint32_t step)
{
	return (state == NULL) || (*(const uint32_t *)state == step);
}

/* Copy of the memory of the target board, valid after xfer_before() */
static uint8_t model[CTRL_TGT_MEM_SIZE];
static uint8_t model_off;

static void *ctrl_tgt_setup(void)
{
	const struct i3c_device_id id = I3C_DEVICE_ID(CTRL_TGT_TGT_PID);

	zassert_true(device_is_ready(bus), "%s not ready", bus->name);

	tgt = i3c_device_find(bus, &id);
	zassert_not_null(tgt, "target board (PID 0x%012llx) not on the bus",
			 (unsigned long long)CTRL_TGT_TGT_PID);
	zassert_not_equal(tgt->dynamic_addr, 0U, "target board has no dynamic address");

	TC_PRINT("target board: SA 0x%02x DA 0x%02x BCR 0x%02x DCR 0x%02x MRL %u MWL %u\n",
		 tgt->static_addr, tgt->dynamic_addr, tgt->bcr, tgt->dcr, tgt->data_length.mrl,
		 tgt->data_length.mwl);

	return NULL;
}

/*
 * One write message [off, data...] of data_len + 1 bytes, from a buffer that starts shift bytes
 * past a word boundary
 */
static int tgt_write_at(uint8_t off, uint32_t data_len, uint32_t shift)
{
	static uint8_t txb[SHIFT_MAX + CTRL_TGT_MEM_SIZE + 1U] __aligned(4);
	static uint8_t seed;
	uint8_t *buf = &txb[shift];
	struct i3c_msg msg = {
		.buf = buf,
		.len = data_len + 1U,
		.flags = I3C_MSG_WRITE | I3C_MSG_STOP,
	};
	int ret;

	buf[0] = off;
	for (uint32_t i = 0U; i < data_len; i++) {
		buf[1U + i] = (uint8_t)((seed * 37U) + i);
	}
	seed++;

	ret = i3c_transfer(tgt, &msg, 1U);
	if (ret == 0) {
		size_t n = MIN((size_t)data_len, (size_t)CTRL_TGT_MEM_SIZE - off);

		memcpy(&model[off], &buf[1], n);
		model_off = off;
	}

	k_msleep(TGT_RELOAD_MS);

	return ret;
}

static int tgt_write(uint8_t off, uint32_t data_len)
{
	return tgt_write_at(off, data_len, 0U);
}

static void expect_rx(const uint8_t *rxb, uint32_t len, uint32_t got, uint8_t off)
{
	uint32_t exp_len = MIN(len, CTRL_TGT_MEM_SIZE - off);

	zexpect_equal(got, exp_len, "read %u from 0x%02x: num_xfer %u, expected %u", len, off,
		      got, exp_len);
	zexpect_mem_equal(rxb, &model[off], MIN(got, exp_len), "read %u from 0x%02x: data", len,
			  off);
	for (uint32_t i = 0U; i < CANARY_LEN; i++) {
		zexpect_equal(rxb[len + i], CANARY_BYTE, "read %u: byte len + %u overwritten", len,
			      i);
	}
}

/* The shift bytes before a read buffer that starts at &rxb[shift] are untouched */
static void expect_head_canary(const uint8_t *rxb, uint32_t len, uint32_t shift)
{
	for (uint32_t i = 0U; i < shift; i++) {
		zexpect_equal(rxb[i], CANARY_BYTE, "read %u at +%u: byte -%u overwritten", len,
			      shift, shift - i);
	}
}

/*
 * One read message of len bytes from the current offset of the target board, into a buffer
 * that starts shift bytes past a word boundary. The target board loads its memory after it NACKed
 * a read, so a failed read is repeated once. Checks the data if the transfer succeeds.
 */
static int tgt_read_at(uint32_t len, uint32_t shift)
{
	static uint8_t rxb[RX_BUF_SIZE] __aligned(4);
	struct i3c_msg msg = {
		.buf = &rxb[shift],
		.len = len,
		.flags = I3C_MSG_READ | I3C_MSG_STOP,
	};
	uint8_t off = model_off;
	int ret;

	memset(rxb, CANARY_BYTE, shift + len + CANARY_LEN);
	ret = i3c_transfer(tgt, &msg, 1U);
	k_msleep(TGT_RELOAD_MS);
	if (ret == -EIO) {
		ret = i3c_transfer(tgt, &msg, 1U);
		k_msleep(TGT_RELOAD_MS);
	}

	if (ret == 0) {
		expect_head_canary(rxb, len, shift);
		expect_rx(&rxb[shift], len, msg.num_xfer, off);
	}

	return ret;
}

static void expect_read_at(uint32_t len, uint32_t shift)
{
	int ret = tgt_read_at(len, shift);

	zexpect_ok(ret, "read %u at +%u: %d", len, shift, ret);
}

static void expect_read(uint32_t len)
{
	expect_read_at(len, 0U);
}

/* Write [off], then read len bytes after a repeated START into a buffer at +shift */
static void expect_write_restart_read_at(uint8_t off, uint32_t len, uint32_t shift)
{
	static uint8_t rxb[RX_BUF_SIZE] __aligned(4);
	uint8_t wr_off = off;
	struct i3c_msg msgs[2] = {
		{.buf = &wr_off, .len = 1U, .flags = I3C_MSG_WRITE},
		{.buf = &rxb[shift],
		 .len = len,
		 .flags = I3C_MSG_READ | I3C_MSG_RESTART | I3C_MSG_STOP},
	};
	int ret;

	memset(rxb, CANARY_BYTE, shift + len + CANARY_LEN);
	ret = i3c_transfer(tgt, msgs, ARRAY_SIZE(msgs));
	if (ret == 0) {
		model_off = off;
	}
	k_msleep(TGT_RELOAD_MS);

	if (ret == -EIO) {
		/* NACKed, see test_write_restart_read: repeat the read */
		model_off = off;
		expect_read_at(len, shift);
		return;
	}

	zexpect_ok(ret, "write [0x%02x] Sr read %u at +%u: %d", off, len, shift, ret);
	if (ret == 0) {
		zexpect_equal(msgs[0].num_xfer, 1U, "write [0x%02x]: num_xfer %u", off,
			      msgs[0].num_xfer);
		expect_head_canary(rxb, len, shift);
		expect_rx(&rxb[shift], len, msgs[1].num_xfer, off);
	}
}

/*
 * Write the command [CTRL_TGT_CMD_OFF, id], then read the len bytes that the target board
 * loads for it. -ENODATA if the read is shorter.
 */
static int tgt_cmd_read(uint8_t id, uint8_t *buf, uint32_t len)
{
	static uint8_t cmd[CTRL_TGT_CMD_STATUS_LEN] = {CTRL_TGT_CMD_OFF};
	struct i3c_msg wr = {
		.buf = cmd,
		.len = sizeof(cmd),
		.flags = I3C_MSG_WRITE | I3C_MSG_STOP,
	};
	struct i3c_msg rd = {
		.buf = buf,
		.len = len,
		.flags = I3C_MSG_READ | I3C_MSG_STOP,
	};
	int ret;

	cmd[CTRL_TGT_CMD_POS_ID] = id;
	memset(buf, 0, len);
	ret = i3c_transfer(tgt, &wr, 1U);
	k_msleep(TGT_RELOAD_MS);
	if (ret == 0) {
		ret = i3c_transfer(tgt, &rd, 1U);
		k_msleep(TGT_RELOAD_MS);
	}

	if ((ret == 0) && (rd.num_xfer != len)) {
		ret = -ENODATA;
	}

	return ret;
}

/* Bus init: SETDASA or ENTDAA + SETNEWDA, then GETBCR/GETDCR/GETMRL/GETMWL */

ZTEST(i3c_ctrl_tgt_bus_init, test_descriptor)
{
	zexpect_equal(tgt->static_addr, TGT_SA, "SA 0x%02x", tgt->static_addr);
	zexpect_equal(tgt->dynamic_addr, TGT_DA, "DA 0x%02x", tgt->dynamic_addr);
	zexpect_equal(tgt->bcr, CTRL_TGT_TGT_BCR, "BCR 0x%02x", tgt->bcr);
	zexpect_equal(tgt->dcr, CTRL_TGT_TGT_DCR, "DCR 0x%02x", tgt->dcr);
	zexpect_equal(tgt->data_length.mrl, CTRL_TGT_MEM_SIZE, "MRL %u", tgt->data_length.mrl);
	zexpect_equal(tgt->data_length.mwl, CTRL_TGT_MEM_SIZE, "MWL %u", tgt->data_length.mwl);
}

ZTEST(i3c_ctrl_tgt_bus_init, test_getbcr_getdcr)
{
	struct i3c_ccc_getbcr bcr = {0};
	struct i3c_ccc_getdcr dcr = {0};

	zassert_ok(i3c_ccc_do_getbcr(tgt, &bcr), "GETBCR");
	zexpect_equal(bcr.bcr, CTRL_TGT_TGT_BCR, "GETBCR 0x%02x", bcr.bcr);
	zassert_ok(i3c_ccc_do_getdcr(tgt, &dcr), "GETDCR");
	zexpect_equal(dcr.dcr, CTRL_TGT_TGT_DCR, "GETDCR 0x%02x", dcr.dcr);
}

ZTEST(i3c_ctrl_tgt_bus_init, test_getpid)
{
	struct i3c_ccc_getpid pid = {0};
	uint64_t val = 0U;

	zassert_ok(i3c_ccc_do_getpid(tgt, &pid), "GETPID");
	for (size_t i = 0U; i < sizeof(pid.pid); i++) {
		val = (val << 8) | pid.pid[i];
	}
	zexpect_equal(val, CTRL_TGT_TGT_PID, "GETPID 0x%012llx", (unsigned long long)val);
}

ZTEST(i3c_ctrl_tgt_bus_init, test_getmrl_getmwl)
{
	struct i3c_ccc_mrl mrl = {0};
	struct i3c_ccc_mwl mwl = {0};

	zassert_ok(i3c_ccc_do_getmrl(tgt, &mrl), "GETMRL");
	zexpect_equal(mrl.len, CTRL_TGT_MEM_SIZE, "GETMRL %u", mrl.len);
	zassert_ok(i3c_ccc_do_getmwl(tgt, &mwl), "GETMWL");
	zexpect_equal(mwl.len, CTRL_TGT_MEM_SIZE, "GETMWL %u", mwl.len);
}

static bool bus_init_predicate(const void *state)
{
	return run_step_is(state, STEP_BUS_INIT);
}

ZTEST_SUITE(i3c_ctrl_tgt_bus_init, bus_init_predicate, ctrl_tgt_setup, NULL, NULL, NULL);

/* CCC */

ZTEST(i3c_ctrl_tgt_ccc, test_getstatus)
{
	union i3c_ccc_getstatus status = {0};
	int ret;

	ret = i3c_ccc_do_getstatus(tgt, &status, GETSTATUS_FORMAT_1, GETSTATUS_FORMAT_2_INVALID);
	zassert_ok(ret, "GETSTATUS: %d", ret);
	TC_PRINT("GETSTATUS 0x%04x\n", status.fmt1.status);
}

ZTEST(i3c_ctrl_tgt_ccc, test_events_direct)
{
	struct i3c_ccc_events ev = {.events = I3C_CCC_EVT_INTR};

	zexpect_ok(i3c_ccc_do_events_set(tgt, false, &ev), "DISEC direct (INT)");
	zexpect_ok(i3c_ccc_do_events_set(tgt, true, &ev), "ENEC direct (INT)");
}

ZTEST(i3c_ctrl_tgt_ccc, test_events_broadcast)
{
	struct i3c_ccc_events ev = {.events = I3C_CCC_EVT_HJ};

	zexpect_ok(i3c_ccc_do_events_all_set(bus, false, &ev), "DISEC broadcast (HJ)");
	ev.events = I3C_CCC_EVT_INTR;
	zexpect_ok(i3c_ccc_do_events_all_set(bus, true, &ev), "ENEC broadcast (INT)");
}

ZTEST(i3c_ctrl_tgt_ccc, test_unsupported)
{
	union i3c_ccc_getcaps caps = {0};
	uint8_t data = 0U;
	int ret;

	ret = i3c_ccc_do_rstact(tgt, I3C_CCC_RSTACT_PERIPHERAL_ONLY, true, &data);
	zexpect_equal(ret, -ENOTSUP, "RSTACT direct: %d", ret);
	ret = i3c_ccc_do_rstact_all(bus, I3C_CCC_RSTACT_PERIPHERAL_ONLY);
	zexpect_equal(ret, -ENOTSUP, "RSTACT broadcast: %d", ret);
	ret = i3c_ccc_do_getcaps(tgt, &caps, GETCAPS_FORMAT_1, GETCAPS_FORMAT_2_INVALID);
	zexpect_equal(ret, -ENOTSUP, "GETCAPS: %d", ret);
}

static bool ccc_predicate(const void *state)
{
	return run_step_is(state, STEP_CCC);
}

ZTEST_SUITE(i3c_ctrl_tgt_ccc, ccc_predicate, ctrl_tgt_setup, NULL, NULL, NULL);

static void expect_getbcr(void)
{
	struct i3c_ccc_getbcr bcr = {0};

	zassert_ok(i3c_ccc_do_getbcr(tgt, &bcr), "GETBCR");
	zexpect_equal(bcr.bcr, CTRL_TGT_TGT_BCR, "GETBCR 0x%02x", bcr.bcr);
}

#ifdef CONFIG_I3C_USE_IBI
/* IBI */

/* Default IBI payload length L: the target board has BCR[2] = 0 in the ibi_no_payload scenarios */
#define IBI_LEN (IS_ENABLED(CONFIG_CTRL_TGT_IBI_PAYLOAD) ? 4U : 0U)
/* Payload bytes the controller board keeps of an IBI (data->ibi_buf of the driver) */
#define IBI_KEEP CONFIG_I3C_IBI_MAX_PAYLOAD_SIZE
/* i3c_ibi_raise() on the target board, accepted or rejected, takes less than this */
#define IBI_RAISE_MAX_MS 10U
#define IBI_WAIT_MS      200
#define IBI_BLOCKED_MS   1500
#define STATUS_TIMEOUT_MS 3000
#define STATUS_RETRY_MS   100

BUILD_ASSERT(IBI_KEEP < CTRL_TGT_TGT_IBI_MAX,
	     "test_payload_truncated needs payloads longer than the controller board IBI buffer");

struct ibi_msg {
	uint8_t len;
	uint8_t payload[IBI_KEEP];
};

K_MSGQ_DEFINE(ibi_msgq, sizeof(struct ibi_msg), 4, 1);

/* IBI callback of the target board, in the IBI work queue of the driver */
static int ibi_cb(struct i3c_device_desc *target, struct i3c_ibi_payload *payload)
{
	struct ibi_msg msg = {0};

	ARG_UNUSED(target);

	if (payload != NULL) {
		msg.len = (uint8_t)MIN((size_t)payload->payload_len, sizeof(msg.payload));
		memcpy(msg.payload, payload->payload, msg.len);
	}

	if (k_msgq_put(&ibi_msgq, &msg, K_NO_WAIT) != 0) {
		TC_PRINT("IBI of %u bytes dropped: message queue full\n", msg.len);
	}

	return 0;
}

/* Command the target board to raise an IBI; returns the sequence number of the command */
static uint8_t tgt_ibi_raise(uint8_t type, uint8_t len, uint8_t delay_ms, uint8_t flags)
{
	static uint8_t cmd[CTRL_TGT_CMD_IBI_LEN];
	static uint8_t seq;
	struct i3c_msg msg = {
		.buf = cmd,
		.len = sizeof(cmd),
		.flags = I3C_MSG_WRITE | I3C_MSG_STOP,
	};
	int ret;

	seq++;
	cmd[0] = CTRL_TGT_CMD_OFF;
	cmd[CTRL_TGT_CMD_POS_ID] = CTRL_TGT_CMD_IBI;
	cmd[CTRL_TGT_CMD_POS_SEQ] = seq;
	cmd[CTRL_TGT_CMD_POS_TYPE] = type;
	cmd[CTRL_TGT_CMD_POS_LEN] = len;
	cmd[CTRL_TGT_CMD_POS_DELAY_MS] = delay_ms;
	cmd[CTRL_TGT_CMD_POS_FLAGS] = flags;

	/* No wait for a reload: the IBI command does not change the memory of the target board */
	ret = i3c_transfer(tgt, &msg, 1U);
	zassert_ok(ret, "IBI command %u (type %u, %u bytes): %d", seq, type, len, ret);

	return seq;
}

/* Result of IBI command seq on the target board: return value of i3c_ibi_raise() and its time */
static int tgt_ibi_status(uint8_t seq, int *ret, uint32_t *ms)
{
	static uint8_t st[CTRL_TGT_STATUS_LEN];
	const int64_t end = k_uptime_get() + STATUS_TIMEOUT_MS;

	do {
		int err = tgt_cmd_read(CTRL_TGT_CMD_STATUS, st, sizeof(st));

		if ((err == 0) && (st[0] == CTRL_TGT_STATUS_MAGIC0) &&
		    (st[1] == CTRL_TGT_STATUS_MAGIC1) &&
		    (st[CTRL_TGT_STATUS_POS_SEQ] == seq) &&
		    (st[CTRL_TGT_STATUS_POS_DONE] == 1U)) {
			*ret = -(int)st[CTRL_TGT_STATUS_POS_RET];
			*ms = sys_get_le16(&st[CTRL_TGT_STATUS_POS_MS]);
			return 0;
		}

		k_msleep(STATUS_RETRY_MS);
	} while (k_uptime_get() < end);

	return -ETIMEDOUT;
}

/* The target board returned exp_ret for IBI command seq, within IBI_RAISE_MAX_MS if check_ms */
static void expect_ibi_result(uint8_t seq, int exp_ret, bool check_ms)
{
	uint32_t ms = 0U;
	int ret = 0;

	zassert_ok(tgt_ibi_status(seq, &ret, &ms), "IBI %u: no status from the target board", seq);
	zexpect_equal(ret, exp_ret, "IBI %u: target board returned %d, expected %d", seq, ret,
		      exp_ret);
	if (check_ms) {
		zexpect_true(ms < IBI_RAISE_MAX_MS, "IBI %u: raise took %u ms", seq, ms);
	}
}

/* The controller board received the IBI of command seq with len payload bytes, cut to IBI_KEEP */
static void expect_ibi(uint8_t seq, uint8_t len)
{
	struct ibi_msg msg = {0};
	uint8_t expected[IBI_KEEP];
	const uint8_t exp_len = (uint8_t)MIN((size_t)len, sizeof(expected));
	int ret;

	ret = k_msgq_get(&ibi_msgq, &msg, K_MSEC(IBI_WAIT_MS));
	zexpect_ok(ret, "IBI %u: not received", seq);
	if (ret != 0) {
		return;
	}

	for (size_t i = 0U; i < exp_len; i++) {
		expected[i] = ctrl_tgt_ibi_byte(seq, i);
	}

	zexpect_equal(msg.len, exp_len, "IBI %u: payload_len %u, expected %u", seq, msg.len,
		      exp_len);
	zexpect_mem_equal(msg.payload, expected, MIN(msg.len, exp_len), "IBI %u: payload", seq);
}

/* The controller board received no IBI within ms */
static void expect_no_ibi(int32_t ms)
{
	struct ibi_msg msg = {0};
	int ret;

	ret = k_msgq_get(&ibi_msgq, &msg, K_MSEC(ms));
	zexpect_not_equal(ret, 0, "unexpected IBI of %u bytes", msg.len);
}

/* Raise IBI_LEN bytes while either board blocks IBIs (test_disabled) */
static void expect_ibi_blocked(uint32_t step)
{
	const uint8_t seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 0U, 0U);
	uint32_t ms = 0U;
	int ret = 0;

	expect_no_ibi(IBI_BLOCKED_MS);
	zassert_ok(tgt_ibi_status(seq, &ret, &ms), "step %u: no status from the target board",
		   step);
	TC_PRINT("step %u: target board i3c_ibi_raise() %d after %u ms\n", step, ret, ms);
	zexpect_true((ret == -EIO) || (ret == -ETIMEDOUT), "step %u: target board returned %d",
		     step, ret);
}

static void *ibi_setup(void)
{
	(void)ctrl_tgt_setup();
	tgt->ibi_cb = ibi_cb;

	return NULL;
}

static void ibi_before(void *fixture)
{
	ARG_UNUSED(fixture);

	/* The target board is a secondary controller: test_rejected would hand over the role */
	if (IS_ENABLED(CONFIG_CTRL_TGT_HANDOFF)) {
		ztest_test_skip();
	}

	k_msgq_purge(&ibi_msgq);
	zassert_ok(i3c_ibi_enable(tgt), "ibi_enable");
}

static void ibi_after(void *fixture)
{
	ARG_UNUSED(fixture);

	zexpect_ok(i3c_ibi_disable(tgt), "ibi_disable");
}

ZTEST(i3c_ctrl_tgt_ibi, test_payload)
{
	static const uint8_t lens_payload[] = {1U, 2U, 4U, 5U, 16U};
	static const uint8_t lens_no_payload[] = {0U, 0U, 0U};
	const bool payload = IS_ENABLED(CONFIG_CTRL_TGT_IBI_PAYLOAD);
	const uint8_t *lens = payload ? lens_payload : lens_no_payload;
	const size_t n = payload ? ARRAY_SIZE(lens_payload) : ARRAY_SIZE(lens_no_payload);
	const uint32_t max_ibi = payload ? CTRL_TGT_TGT_IBI_MAX : 0U;

	zexpect_equal(tgt->data_length.max_ibi, max_ibi, "max_ibi %u", tgt->data_length.max_ibi);

	for (size_t i = 0U; i < n; i++) {
		const uint8_t seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, lens[i], 0U, 0U);

		expect_ibi(seq, lens[i]);
		expect_ibi_result(seq, 0, true);
	}
}

ZTEST(i3c_ctrl_tgt_ibi, test_payload_truncated)
{
	static const uint8_t lens[] = {IBI_KEEP + 1U, CTRL_TGT_TGT_IBI_MAX};
	uint8_t seq;

	if (!IS_ENABLED(CONFIG_CTRL_TGT_IBI_PAYLOAD)) {
		ztest_test_skip();
	}

	for (size_t i = 0U; i < ARRAY_SIZE(lens); i++) {
		seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, lens[i], 0U, 0U);
		expect_ibi(seq, lens[i]);
		expect_ibi_result(seq, 0, false);
	}

	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, 4U, 0U, 0U);
	expect_ibi(seq, 4U);
	expect_ibi_result(seq, 0, false);

	expect_getbcr();
}

ZTEST(i3c_ctrl_tgt_ibi, test_rejected)
{
	enum {
		SCN_ALL,
		SCN_PAYLOAD,
		SCN_NO_PAYLOAD,
	};
	static const struct {
		uint8_t type;
		uint8_t len;
		uint8_t flags;
		uint8_t scn;
		int ret;
	} rows[] = {
		{I3C_IBI_HOTJOIN, 0U, 0U, SCN_ALL, -ENOTSUP},
		{I3C_IBI_CONTROLLER_ROLE_REQUEST, 0U, 0U, SCN_ALL, -ENOTSUP},
		{I3C_IBI_TYPE_MAX + 1U, 0U, 0U, SCN_ALL, -EINVAL},
		{I3C_IBI_TARGET_INTR, CTRL_TGT_TGT_IBI_MAX + 1U, 0U, SCN_PAYLOAD, -EINVAL},
		{I3C_IBI_TARGET_INTR, 0U, 0U, SCN_PAYLOAD, -EINVAL},
		{I3C_IBI_TARGET_INTR, 4U, CTRL_TGT_IBI_FLAG_NULL, SCN_PAYLOAD, -EINVAL},
		{I3C_IBI_TARGET_INTR, 1U, 0U, SCN_NO_PAYLOAD, -EINVAL},
	};
	const uint8_t skip =
		IS_ENABLED(CONFIG_CTRL_TGT_IBI_PAYLOAD) ? SCN_NO_PAYLOAD : SCN_PAYLOAD;
	uint8_t seq;

	for (size_t i = 0U; i < ARRAY_SIZE(rows); i++) {
		if (rows[i].scn == skip) {
			continue;
		}

		seq = tgt_ibi_raise(rows[i].type, rows[i].len, 0U, rows[i].flags);
		TC_PRINT("row %u: type %u, %u bytes, flags 0x%02x\n", (uint32_t)(i + 1U),
			 rows[i].type, rows[i].len, rows[i].flags);
		expect_ibi_result(seq, rows[i].ret, true);
		expect_no_ibi(100);
	}

	/* The target board still raises IBIs */
	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 0U, 0U);
	expect_ibi(seq, IBI_LEN);
	expect_ibi_result(seq, 0, false);
}

ZTEST(i3c_ctrl_tgt_ibi, test_disabled)
{
	struct i3c_ccc_events ev = {.events = I3C_CCC_EVT_INTR};
	uint8_t seq;

	/* 1. Controller board rejects in the DAT, INT disabled on the target board */
	zassert_ok(i3c_ibi_disable(tgt), "step 1: ibi_disable");
	expect_ibi_blocked(1U);

	/* 2. The target board keeps its DA after a restart */
	expect_getbcr();
	zassert_ok(tgt_write(0x10U, 8U), "step 2: write");
	expect_read(8U);

	/* 3. Enabled again */
	zassert_ok(i3c_ibi_enable(tgt), "step 3: ibi_enable");
	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 0U, 0U);
	expect_ibi(seq, IBI_LEN);
	expect_ibi_result(seq, 0, false);

	/* 4. Controller board accepts in the DAT, INT disabled on the target board */
	zassert_ok(i3c_ccc_do_events_set(tgt, false, &ev), "step 4: DISEC");
	expect_ibi_blocked(4U);

	/* 5. Controller board rejects in the DAT, INT enabled on the target board */
	zassert_ok(i3c_ibi_disable(tgt), "step 5: ibi_disable");
	zassert_ok(i3c_ccc_do_events_set(tgt, true, &ev), "step 5: ENEC");
	expect_ibi_blocked(5U);

	/* 6. Enabled again */
	zassert_ok(i3c_ibi_enable(tgt), "step 6: ibi_enable");
	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 0U, 0U);
	expect_ibi(seq, IBI_LEN);
	expect_ibi_result(seq, 0, false);
	expect_getbcr();
}

ZTEST(i3c_ctrl_tgt_ibi, test_during_xfer)
{
	uint8_t seq;

	/* 1. The target board raises 3 ms after the command, during the transfers */
	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 3U, 0U);
	for (uint32_t i = 0U; i < 10U; i++) {
		zassert_ok(tgt_write(0x80U, 32U), "part 1: write %u", i);
		expect_read(32U);
	}

	/* 2. */
	expect_ibi(seq, IBI_LEN);
	expect_no_ibi(50);
	expect_ibi_result(seq, 0, false);

	/* mem[255] is not written below: set it, so the read of 256 bytes can be checked */
	zassert_ok(tgt_write(CTRL_TGT_MEM_SIZE - 2U, 2U), "part 2: write of mem[255]");

	/* 3. The target board raises at once, during the write of 255 bytes or the read */
	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 0U, 0U);
	zassert_ok(tgt_write(0x00U, CTRL_TGT_MEM_SIZE - 1U), "part 2: write");
	expect_read(CTRL_TGT_MEM_SIZE);

	/* 4. */
	expect_ibi(seq, IBI_LEN);
	expect_no_ibi(50);
	expect_ibi_result(seq, 0, false);
}

ZTEST(i3c_ctrl_tgt_ibi, test_restart)
{
	const uint8_t len = IS_ENABLED(CONFIG_CTRL_TGT_IBI_PAYLOAD) ? IBI_KEEP : 0U;
	struct i3c_config_controller cfg = {0};
	uint8_t seq;

	zassert_ok(i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &cfg), "config_get");
	zassert_ok(i3c_configure(bus, I3C_CONFIG_CONTROLLER, &cfg), "configure");

	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, len, 0U, 0U);
	expect_ibi(seq, len);
	expect_ibi_result(seq, 0, false);
	expect_getbcr();
}

static bool ibi_predicate(const void *state)
{
	return run_step_is(state, STEP_IBI);
}

ZTEST_SUITE(i3c_ctrl_tgt_ibi, ibi_predicate, ibi_setup, ibi_before, ibi_after, NULL);
#endif /* CONFIG_I3C_USE_IBI */

/* Private transfers */

static void xfer_before(void *fixture)
{
	ARG_UNUSED(fixture);

	/* Message of MWL bytes, then the byte at offset 0 */
	zassert_ok(tgt_write(1U, CTRL_TGT_MEM_SIZE - 1U), "fill from 0x01");
	zassert_ok(tgt_write(0U, 1U), "fill at 0x00");
}

ZTEST(i3c_ctrl_tgt_xfer, test_write_lengths)
{
	/* Messages of 1 to MWL bytes; 1 to 4 bytes use the immediate transfer */
	static const uint32_t data_lens[] = {0U, 1U, 2U, 3U, 4U, 7U, 15U, 32U, 63U, 255U};

	for (size_t i = 0U; i < ARRAY_SIZE(data_lens); i++) {
		int ret = tgt_write(0U, data_lens[i]);

		zexpect_ok(ret, "write of %u bytes: %d", data_lens[i] + 1U, ret);
		if ((ret == 0) && (data_lens[i] > 0U)) {
			expect_read(data_lens[i]);
		}
	}
}

ZTEST(i3c_ctrl_tgt_xfer, test_read_lengths)
{
	/* Reads of 1 to MRL bytes from offset 0 */
	static const uint32_t lens[] = {1U, 2U, 3U, 4U, 5U, 16U, 33U, 256U};

	for (size_t i = 0U; i < ARRAY_SIZE(lens); i++) {
		expect_read(lens[i]);
	}
}

/*
 * A write, then a read with no wait for the target board: the read is NACKed or returns the data
 * of the new offset
 */
ZTEST(i3c_ctrl_tgt_xfer, test_read_after_write)
{
	static uint8_t txb[1U + 8U];
	struct i3c_msg msg = {
		.buf = txb,
		.len = sizeof(txb),
		.flags = I3C_MSG_WRITE | I3C_MSG_STOP,
	};

	txb[0] = 0xE0U;
	for (size_t i = 1U; i < sizeof(txb); i++) {
		txb[i] = (uint8_t)~model[txb[0] + i - 1U];
	}

	zassert_ok(i3c_transfer(tgt, &msg, 1U), "write at 0x%02x", txb[0]);
	memcpy(&model[txb[0]], &txb[1], sizeof(txb) - 1U);
	model_off = txb[0];
	expect_read(sizeof(txb) - 1U);
}

/*
 * A write of a new offset, then a read after a repeated START, with other data at the offset
 * selected before. The read is NACKed (-EIO) or returns the data of the new offset, never the data
 * of the old one. The next read returns the data of the new offset.
 */
ZTEST(i3c_ctrl_tgt_xfer, test_write_restart_read)
{
	static const uint32_t lens[] = {8U, 33U, SR_DATA_LEN};
	static uint8_t rxb[SR_DATA_LEN + CANARY_LEN] __aligned(4);
	const uint8_t old_off = 0x40U;
	uint8_t new_off = 0x80U;

	/* Two writes in a row: the data differs at every index */
	zassert_ok(tgt_write(new_off, SR_DATA_LEN), "write at 0x%02x", new_off);
	zassert_ok(tgt_write(old_off, SR_DATA_LEN), "write at 0x%02x", old_off);

	for (size_t i = 0U; i < ARRAY_SIZE(lens); i++) {
		const uint32_t len = lens[i];
		uint32_t n_nack = 0U;

		for (uint32_t round = 0U; round < SR_ROUNDS; round++) {
			struct i3c_msg msgs[2] = {
				{.buf = &new_off, .len = 1U, .flags = I3C_MSG_WRITE},
				{.buf = rxb,
				 .len = len,
				 .flags = I3C_MSG_READ | I3C_MSG_RESTART | I3C_MSG_STOP},
			};
			int ret;

			zassert_ok(tgt_write(old_off, 0U), "select 0x%02x", old_off);
			memset(rxb, CANARY_BYTE, sizeof(rxb));

			ret = i3c_transfer(tgt, msgs, ARRAY_SIZE(msgs));
			zassert_true((ret == 0) || (ret == -EIO), "write [0x%02x] Sr read %u: %d",
				     new_off, len, ret);
			model_off = new_off;
			k_msleep(TGT_RELOAD_MS);

			zexpect_equal(msgs[0].num_xfer, 1U, "write: num_xfer %u",
				      msgs[0].num_xfer);

			if (ret != 0) {
				n_nack++;
				zexpect_equal(msgs[1].num_xfer, 0U, "NACKed read: num_xfer %u",
					      msgs[1].num_xfer);
			} else {
				expect_rx(rxb, len, msgs[1].num_xfer, new_off);
			}

			expect_read(len);
		}

		TC_PRINT("write Sr read %u: NACK %u of %u\n", len, n_nack, SR_ROUNDS);
	}
}

/*
 * Two i3c_target_tx_write() in a row on the target board: the second one returns -ENOSPC and
 * the read returns the data of the first one. After that read i3c_target_tx_write() works again:
 * the status is loaded with it.
 */
ZTEST(i3c_ctrl_tgt_xfer, test_tx_write_twice)
{
	static uint8_t rep[CTRL_TGT_TX_LEN];
	static uint8_t st[CTRL_TGT_STATUS_LEN];
	uint8_t expected[CTRL_TGT_TX_LEN];
	int ret;

	for (size_t i = 0U; i < sizeof(expected); i++) {
		expected[i] = ctrl_tgt_tx_byte(i);
	}

	ret = tgt_cmd_read(CTRL_TGT_CMD_TX_TWICE, rep, sizeof(rep));
	zassert_ok(ret, "read after two tx_write: %d", ret);
	zexpect_mem_equal(rep, expected, sizeof(rep), "not the data of the first tx_write");

	ret = tgt_cmd_read(CTRL_TGT_CMD_STATUS, st, sizeof(st));
	zassert_ok(ret, "status: %d", ret);
	zassert_equal(st[0], CTRL_TGT_STATUS_MAGIC0, "no status: 0x%02x", st[0]);
	zassert_equal(st[1], CTRL_TGT_STATUS_MAGIC1, "no status: 0x%02x", st[1]);
	zexpect_equal(st[CTRL_TGT_STATUS_POS_TX_RET], ENOSPC, "second tx_write: -%u",
		      st[CTRL_TGT_STATUS_POS_TX_RET]);

	expect_read(8U);
}

/*
 * Data of i3c_target_tx_write() is kept until it is read: a private write before the read does
 * not replace it, and a read of a part leaves the rest to the next read. The memory of the target
 * board, with the data of the write, follows.
 */
ZTEST(i3c_ctrl_tgt_xfer, test_tx_write_kept)
{
	static const uint32_t cuts[] = {1U, 4U, 5U, 8U, 15U, CTRL_TGT_TX_LEN};
	static uint8_t cmd[] = {CTRL_TGT_CMD_OFF, CTRL_TGT_CMD_TX_TWICE};
	static uint8_t rxb[CTRL_TGT_TX_LEN + 4U];

	for (size_t c = 0U; c < ARRAY_SIZE(cuts); c++) {
		struct i3c_msg wr = {
			.buf = cmd,
			.len = sizeof(cmd),
			.flags = I3C_MSG_WRITE | I3C_MSG_STOP,
		};
		uint32_t pos = 0U;
		int ret;

		ret = i3c_transfer(tgt, &wr, 1U);
		zassert_ok(ret, "command: %d", ret);
		k_msleep(TGT_RELOAD_MS);

		zassert_ok(tgt_write(0x60U, 8U), "write before the read");

		/* The first cuts[c] bytes, then more than the rest */
		while (pos < CTRL_TGT_TX_LEN) {
			const uint32_t len = (pos == 0U) ? cuts[c] : sizeof(rxb);
			const uint32_t exp_len = MIN(len, CTRL_TGT_TX_LEN - pos);
			struct i3c_msg rd = {
				.buf = rxb,
				.len = len,
				.flags = I3C_MSG_READ | I3C_MSG_STOP,
			};

			ret = i3c_transfer(tgt, &rd, 1U);
			zassert_ok(ret, "cut %u: read at %u: %d", cuts[c], pos, ret);
			zassert_equal(rd.num_xfer, exp_len, "cut %u: %u bytes at %u, expected %u",
				      cuts[c], rd.num_xfer, pos, exp_len);
			for (uint32_t i = 0U; i < exp_len; i++) {
				zexpect_equal(rxb[i], ctrl_tgt_tx_byte(pos + i),
					      "cut %u: byte %u is 0x%02x", cuts[c], pos + i,
					      rxb[i]);
			}
			pos += exp_len;
			k_msleep(TGT_RELOAD_MS);
		}

		expect_read(8U);
	}
}

static void expect_tx_bytes(const uint8_t *buf, uint32_t got, uint32_t pos, const char *what)
{
	zassert_equal(got, CTRL_TGT_TX_LEN - pos, "%s: %u bytes at %u, expected %u", what, got, pos,
		      CTRL_TGT_TX_LEN - pos);
	for (uint32_t i = 0U; i < got; i++) {
		zexpect_equal(buf[i], ctrl_tgt_tx_byte(pos + i), "%s: byte %u is 0x%02x", what,
			      pos + i, buf[i]);
	}
}

/*
 * A read of a part of the i3c_target_tx_write() data and at once a second read, which can start
 * before the target board has loaded the rest again. The second read returns the rest or is
 * NACKed, and then a later read returns the rest.
 */
ZTEST(i3c_ctrl_tgt_xfer, test_tx_write_read_again)
{
	static const uint32_t cuts[] = {1U, 4U, 5U, 8U, 15U};
	static uint8_t cmd[] = {CTRL_TGT_CMD_OFF, CTRL_TGT_CMD_TX_TWICE};
	static uint8_t part[CTRL_TGT_TX_LEN];
	static uint8_t rest[CTRL_TGT_TX_LEN + 4U];
	uint32_t nacked[2] = {0U};

	for (uint32_t round = 0U; round < (2U * READ_AGAIN_ROUNDS * ARRAY_SIZE(cuts)); round++) {
		const uint32_t cut = cuts[(round / 2U) % ARRAY_SIZE(cuts)];
		const bool sr = (round % 2U) != 0U;
		const char *what = sr ? "after Sr" : "after STOP";
		struct i3c_msg wr = {
			.buf = cmd,
			.len = sizeof(cmd),
			.flags = I3C_MSG_WRITE | I3C_MSG_STOP,
		};
		struct i3c_msg rd[2] = {
			{.buf = part,
			 .len = cut,
			 .flags = I3C_MSG_READ | (sr ? 0U : I3C_MSG_STOP)},
			{.buf = rest,
			 .len = sizeof(rest),
			 .flags = I3C_MSG_READ | (sr ? I3C_MSG_RESTART : 0U) | I3C_MSG_STOP},
		};
		int ret;

		ret = i3c_transfer(tgt, &wr, 1U);
		zassert_ok(ret, "command: %d", ret);
		k_msleep(TGT_RELOAD_MS);

		ret = i3c_transfer(tgt, rd, ARRAY_SIZE(rd));
		zassert_equal(rd[0].num_xfer, cut, "%s: first read %u of %u bytes: %d", what,
			      rd[0].num_xfer, cut, ret);
		for (uint32_t i = 0U; i < cut; i++) {
			zexpect_equal(part[i], ctrl_tgt_tx_byte(i), "%s: byte %u is 0x%02x", what,
				      i, part[i]);
		}

		if (ret == -EIO) {
			nacked[sr ? 1 : 0]++;
			k_msleep(TGT_RELOAD_MS);
			ret = i3c_transfer(tgt, &rd[1], 1U);
			what = "retry";
		}
		zassert_ok(ret, "cut %u, %s: %d", cut, what, ret);
		expect_tx_bytes(rest, rd[1].num_xfer, cut, what);
		k_msleep(TGT_RELOAD_MS);

		expect_read(8U);
	}

	TC_PRINT("second read NACKed: %u of %u after STOP, %u of %u after Sr\n", nacked[0],
		 (uint32_t)(READ_AGAIN_ROUNDS * ARRAY_SIZE(cuts)), nacked[1],
		 (uint32_t)(READ_AGAIN_ROUNDS * ARRAY_SIZE(cuts)));
}

/*
 * Messages with and without the broadcast header (I3C_MSG_NBCH), alone and after a STOP in the
 * same i3c_transfer(). The data is the same in all cases; the header itself is only visible with
 * a logic analyzer.
 */
ZTEST(i3c_ctrl_tgt_xfer, test_broadcast_header)
{
	static uint8_t txb[2][2];

	for (uint32_t n = 0U; n < 4U; n++) {
		const uint8_t nbch0 = ((n & 1U) != 0U) ? I3C_MSG_NBCH : 0U;
		const uint8_t nbch1 = ((n & 2U) != 0U) ? I3C_MSG_NBCH : 0U;
		struct i3c_msg msgs[] = {
			{.buf = txb[0], .len = 2U, .flags = I3C_MSG_WRITE | I3C_MSG_STOP | nbch0},
			{.buf = txb[1], .len = 2U, .flags = I3C_MSG_WRITE | I3C_MSG_STOP | nbch1},
		};
		int ret;

		for (size_t i = 0U; i < ARRAY_SIZE(msgs); i++) {
			const uint8_t off = (uint8_t)(0x90U + (2U * n) + i);

			txb[i][0] = off;
			txb[i][1] = (uint8_t)~model[off];

			ret = i3c_transfer(tgt, &msgs[i], 1U);
			zassert_ok(ret, "flags 0x%02x: %d", msgs[i].flags, ret);
			model[off] = txb[i][1];
			model_off = off;
			k_msleep(TGT_RELOAD_MS);
			expect_read(1U);
		}

		ret = i3c_transfer(tgt, msgs, ARRAY_SIZE(msgs));
		zassert_ok(ret, "flags 0x%02x 0x%02x: %d", msgs[0].flags, msgs[1].flags, ret);
		k_msleep(TGT_RELOAD_MS);
		expect_read(1U);
	}
}

ZTEST(i3c_ctrl_tgt_xfer, test_target_ends_read)
{
	struct i3c_ccc_getbcr bcr = {0};

	/* 16 bytes left from offset 0xF0: the target board ends the read with the T-bit */
	zassert_ok(tgt_write(0xF0U, 16U), "write at 0xF0");
	expect_read(32U);

	/* Transfers and the device table still work after the early end */
	zassert_ok(tgt_write(0x00U, 4U), "write after the early end");
	expect_read(4U);
	zexpect_ok(i3c_ccc_do_getbcr(tgt, &bcr), "GETBCR after the early end");
	zexpect_equal(bcr.bcr, CTRL_TGT_TGT_BCR, "GETBCR 0x%02x", bcr.bcr);
}

/*
 * A register address message and a data message without STOP or RESTART are one write on the
 * bus. The target board stores data[1..] of a write at data[0]: as two writes, the data would
 * be stored at data[0] instead of off, and the read back from off would differ.
 */
ZTEST(i3c_ctrl_tgt_xfer, test_write_merged)
{
	static uint8_t data[CONCAT_DATA_LEN];
	/* Register address and data: one byte more than the merge buffer */
	static uint8_t over[CONCAT_BUF_SIZE];
	uint8_t off = 0x60U;
	struct i3c_msg msgs[2] = {
		{.buf = &off, .len = 1U, .flags = I3C_MSG_WRITE},
		{.buf = data, .len = sizeof(data), .flags = I3C_MSG_WRITE | I3C_MSG_STOP},
	};
	int ret;

	for (size_t i = 0U; i < sizeof(data); i++) {
		data[i] = (uint8_t)(0x90U + i);
	}

	ret = i3c_burst_write(tgt, off, data, sizeof(data));
	zassert_ok(ret, "burst write at 0x%02x: %d", off, ret);
	memcpy(&model[off], data, sizeof(data));
	model_off = off;
	k_msleep(TGT_RELOAD_MS);
	expect_read(sizeof(data));

	/* The same frame from two messages built here: num_xfer of each message */
	off = 0x70U;
	for (size_t i = 0U; i < sizeof(data); i++) {
		data[i] = (uint8_t)(0xB0U + i);
	}

	ret = i3c_transfer(tgt, msgs, ARRAY_SIZE(msgs));
	zassert_ok(ret, "two write messages at 0x%02x: %d", off, ret);
	zexpect_equal(msgs[0].num_xfer, 1U, "address message: num_xfer %u", msgs[0].num_xfer);
	zexpect_equal(msgs[1].num_xfer, sizeof(data), "data message: num_xfer %u",
		      msgs[1].num_xfer);
	memcpy(&model[off], data, sizeof(data));
	model_off = off;
	k_msleep(TGT_RELOAD_MS);
	expect_read(sizeof(data));

	/* Too long to merge: rejected, the memory and the read offset do not change */
	ret = i3c_burst_write(tgt, 0x10U, over, sizeof(over));
	zexpect_equal(ret, -ENOTSUP, "burst write of %u bytes: %d", CONCAT_BUF_SIZE + 1U, ret);
	k_msleep(TGT_RELOAD_MS);
	expect_read(sizeof(data));
}

/*
 * Stop count of the target board, modulo 256. The test is skipped if the target application does
 * not have the command.
 */
static uint8_t tgt_stop_count(void)
{
	static uint8_t rep[CTRL_TGT_STOPS_LEN];
	int ret;

	ret = tgt_cmd_read(CTRL_TGT_CMD_STOPS, rep, sizeof(rep));
	zassert_ok(ret, "stop report: %d", ret);
	if ((rep[0] != CTRL_TGT_STATUS_MAGIC0) || (rep[1] != CTRL_TGT_STOPS_MAGIC1)) {
		TC_PRINT("no stop report from the target board\n");
		ztest_test_skip();
	}

	return rep[CTRL_TGT_STOPS_POS];
}

/* The target board loads CTRL_TGT_TX_LEN bytes with i3c_target_tx_write() for the next read */
static void tgt_tx_write(void)
{
	static uint8_t cmd[] = {CTRL_TGT_CMD_OFF, CTRL_TGT_CMD_TX_TWICE};
	struct i3c_msg msg = {
		.buf = cmd,
		.len = sizeof(cmd),
		.flags = I3C_MSG_WRITE | I3C_MSG_STOP,
	};
	int ret;

	ret = i3c_transfer(tgt, &msg, 1U);
	zassert_ok(ret, "tx_write command: %d", ret);
	k_msleep(TGT_RELOAD_MS);
}

/*
 * A write, a repeated START and a read of the data of tgt_tx_write(). This read is not NACKed, so
 * it always adds one stop, and a stop_cb call at the repeated START shows up as a second one.
 */
static void expect_write_restart_tx_read(void)
{
	static uint8_t rxb[CTRL_TGT_TX_LEN];
	uint8_t off = 0x80U;
	struct i3c_msg msgs[2] = {
		{.buf = &off, .len = 1U, .flags = I3C_MSG_WRITE},
		{.buf = rxb,
		 .len = sizeof(rxb),
		 .flags = I3C_MSG_READ | I3C_MSG_RESTART | I3C_MSG_STOP},
	};
	int ret;

	ret = i3c_transfer(tgt, msgs, ARRAY_SIZE(msgs));
	zassert_ok(ret, "write Sr read: %d", ret);
	model_off = off;
	k_msleep(TGT_RELOAD_MS);
	expect_tx_bytes(rxb, msgs[1].num_xfer, 0U, "read after Sr");
}

/*
 * The target board calls stop_cb after a STOP, not at a repeated START. A NACKed read counts only
 * if it ends a transfer that started with a write: the write, the repeated START and the NACKed
 * read are one stop, the repeated read is the second one. The stops of the report command itself
 * are measured first and taken off.
 */
ZTEST(i3c_ctrl_tgt_xfer, test_stop_count)
{
	uint8_t before;
	uint8_t after;
	uint8_t report_stops;
	uint8_t stops;

	before = tgt_stop_count();
	after = tgt_stop_count();
	report_stops = (uint8_t)(after - before);

	before = after;
	zassert_ok(tgt_write(0x40U, 0U), "select 0x40");
	expect_read(SR_DATA_LEN);
	after = tgt_stop_count();
	stops = (uint8_t)(after - before - report_stops);
	zexpect_equal(stops, 2U, "write, STOP, read: %u stops", stops);

	before = after;
	expect_write_restart_read_at(0x80U, SR_DATA_LEN, 0U);
	after = tgt_stop_count();
	stops = (uint8_t)(after - before - report_stops);
	zexpect_equal(stops, 2U, "write, Sr, NACKed read, read: %u stops", stops);

	before = after;
	tgt_tx_write();
	expect_write_restart_tx_read();
	after = tgt_stop_count();
	stops = (uint8_t)(after - before - report_stops);
	zexpect_equal(stops, 2U, "command, write, Sr, read: %u stops", stops);
}

#ifdef CONFIG_I3C_USE_IBI
/*
 * The STOP of an IBI is not taken for the end of the write that follows it: the two commands and
 * the read are one stop each, the IBI and the repeated START none. There is no other transfer
 * between the IBI and the write, it would hide a STOP left over from the IBI.
 */
ZTEST(i3c_ctrl_tgt_ibi, test_stop_count_after_ibi)
{
	uint8_t before;
	uint8_t after;
	uint8_t report_stops;
	uint8_t stops;
	uint8_t seq;

	before = tgt_stop_count();
	after = tgt_stop_count();
	report_stops = (uint8_t)(after - before);

	before = after;
	tgt_tx_write();
	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 0U, 0U);
	expect_ibi(seq, IBI_LEN);
	k_msleep(TGT_RELOAD_MS);
	expect_write_restart_tx_read();
	after = tgt_stop_count();
	stops = (uint8_t)(after - before - report_stops);
	zexpect_equal(stops, 3U, "two commands, IBI, write, Sr, read: %u stops", stops);

	expect_ibi_result(seq, 0, false);
}
#endif /* CONFIG_I3C_USE_IBI */

/*
 * A push-pull high minimum longer than half the SCL period is met at 4 MHz and rejected at
 * 12 MHz, which leaves the configuration unchanged. Checks do not abort the test, so that the
 * configuration is restored.
 */
ZTEST(i3c_ctrl_tgt_xfer, test_scl_pp_min)
{
	struct i3c_config_controller orig = {0};
	struct i3c_config_controller cfg;
	struct i3c_config_controller got = {0};
	int ret;

	zassert_ok(i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &orig), "config_get");

	cfg = orig;
	cfg.scl.i3c = MHZ(4);
	cfg.scl_pp_min.high_ns = 200U;
	ret = i3c_configure(bus, I3C_CONFIG_CONTROLLER, &cfg);
	zexpect_ok(ret, "4 MHz, 200 ns: %d", ret);
	zexpect_ok(i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &got), "config_get");
	zexpect_equal(got.scl.i3c, MHZ(4), "I3C SCL %u Hz", got.scl.i3c);
	zexpect_equal(got.scl_pp_min.high_ns, 200U, "PP high %u ns", got.scl_pp_min.high_ns);
	zexpect_ok(tgt_write(0x40U, SR_DATA_LEN), "write with the long high period");
	expect_read(SR_DATA_LEN);

	cfg.scl.i3c = MHZ(12);
	cfg.scl_pp_min.high_ns = 100U;
	ret = i3c_configure(bus, I3C_CONFIG_CONTROLLER, &cfg);
	zexpect_equal(ret, -EINVAL, "12 MHz, 100 ns: %d", ret);
	zexpect_ok(i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &got), "config_get");
	zexpect_equal(got.scl.i3c, MHZ(4), "I3C SCL %u Hz", got.scl.i3c);
	zexpect_equal(got.scl_pp_min.high_ns, 200U, "PP high %u ns", got.scl_pp_min.high_ns);
	expect_read(SR_DATA_LEN);

	ret = i3c_configure(bus, I3C_CONFIG_CONTROLLER, &orig);
	zexpect_ok(ret, "restore: %d", ret);
	expect_read(SR_DATA_LEN);
}

/* tcas_ps is stored, and refused outside of the tCAS range of the I3C API */
ZTEST(i3c_ctrl_tgt_xfer, test_tcas)
{
	static const uint32_t invalid_ps[] = {0U, I3C_BUS_TCAS_MIN_PS - 1U,
					      I3C_BUS_TCAS_MAX_PS + 1U};
	struct i3c_config_controller orig = {0};
	struct i3c_config_controller cfg;
	struct i3c_config_controller got = {0};
	int ret;

	zassert_ok(i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &orig), "config_get");
	zexpect_equal(orig.tcas_ps, DT_PROP(I3C_NODE, tcas_ps), "tCAS %u ps",
		      orig.tcas_ps);

	cfg = orig;
	cfg.tcas_ps = I3C_BUS_TCAS_MAX_PS;
	ret = i3c_configure(bus, I3C_CONFIG_CONTROLLER, &cfg);
	zexpect_ok(ret, "%u ps: %d", cfg.tcas_ps, ret);

	for (size_t i = 0U; i < ARRAY_SIZE(invalid_ps); i++) {
		cfg.tcas_ps = invalid_ps[i];
		ret = i3c_configure(bus, I3C_CONFIG_CONTROLLER, &cfg);
		zexpect_equal(ret, -EINVAL, "%u ps: %d", cfg.tcas_ps, ret);
	}

	zexpect_ok(i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &got), "config_get");
	zexpect_equal(got.tcas_ps, I3C_BUS_TCAS_MAX_PS, "tCAS %u ps", got.tcas_ps);

	ret = i3c_configure(bus, I3C_CONFIG_CONTROLLER, &orig);
	zexpect_ok(ret, "restore: %d", ret);
	expect_read(SR_DATA_LEN);
}

#ifdef CONFIG_I3C_TARGET
static int byte_write_received(struct i3c_target_config *config, uint8_t val)
{
	ARG_UNUSED(config);
	ARG_UNUSED(val);

	return 0;
}

static int byte_read_requested(struct i3c_target_config *config, uint8_t *val)
{
	ARG_UNUSED(config);

	*val = 0U;

	return 0;
}

static void only_buf_write_received(struct i3c_target_config *config, uint8_t *ptr, uint32_t len)
{
	ARG_UNUSED(config);
	ARG_UNUSED(ptr);
	ARG_UNUSED(len);
}

static int only_buf_read_requested(struct i3c_target_config *config, uint8_t **ptr, uint32_t *len,
				   uint8_t *hdr_mode)
{
	ARG_UNUSED(config);
	ARG_UNUSED(ptr);
	ARG_UNUSED(len);
	ARG_UNUSED(hdr_mode);

	return -ENOTSUP;
}

/*
 * A byte callback without the buffer callback of the same direction is refused, in either role,
 * also when the buffer callback of the other direction is set
 */
ZTEST(i3c_ctrl_tgt_xfer, test_target_register_byte_only)
{
	static const struct i3c_target_callbacks cbs[] = {
		{.write_received_cb = byte_write_received},
		{.read_requested_cb = byte_read_requested},
		{.write_received_cb = byte_write_received,
		 .buf_read_requested_cb = only_buf_read_requested},
		{.read_requested_cb = byte_read_requested,
		 .buf_write_received_cb = only_buf_write_received},
	};
	static struct i3c_target_config cfg;

	for (size_t i = 0U; i < ARRAY_SIZE(cbs); i++) {
		int ret;

		cfg.callbacks = &cbs[i];
		ret = i3c_target_register(bus, &cfg);
		zexpect_equal(ret, -ENOTSUP, "row %u: register: %d", (uint32_t)(i + 1U), ret);
		if (ret == 0) {
			(void)i3c_target_unregister(bus, &cfg);
		}
	}
}
#endif /* CONFIG_I3C_TARGET */

static bool xfer_predicate(const void *state)
{
	return run_step_is(state, STEP_XFER);
}

ZTEST_SUITE(i3c_ctrl_tgt_xfer, xfer_predicate, ctrl_tgt_setup, xfer_before, NULL, NULL);

/*
 * Buffer alignment and lengths. A read leaves the bytes around its buffer untouched.
 */
/* Memory offset of the transfers: the read data of the target board starts at a word boundary */
#define ALIGN_OFF 0x20U

BUILD_ASSERT(LONG_LEN < (CTRL_TGT_MEM_SIZE - ALIGN_OFF),
	     "long transfers too large for the memory of the target board");

/* Messages of 1 to 33 bytes from and to aligned buffers: whole words and a tail of 1 to 3 */
ZTEST(i3c_ctrl_tgt_align, test_lengths)
{
	for (uint32_t len = 1U; len <= 33U; len++) {
		int ret = tgt_write(ALIGN_OFF, len - 1U);

		zexpect_ok(ret, "write of %u bytes: %d", len, ret);
		if (ret == 0) {
			expect_read(len);
		}
	}
}

/* Buffers 1 to 3 bytes past a word boundary, up to LONG_LEN bytes */
ZTEST(i3c_ctrl_tgt_align, test_unaligned)
{
	static const uint32_t lens[] = {1U, 2U, 3U, 4U, 5U, 7U, 8U, 33U, LONG_LEN};

	for (uint32_t shift = 1U; shift <= SHIFT_MAX; shift++) {
		for (size_t i = 0U; i < ARRAY_SIZE(lens); i++) {
			int ret = tgt_write_at(ALIGN_OFF, lens[i] - 1U, shift);

			zexpect_ok(ret, "write of %u bytes at +%u: %d", lens[i], shift, ret);
			if (ret == 0) {
				expect_read_at(lens[i], shift);
			}
		}

		expect_write_restart_read_at(ALIGN_OFF, 33U, shift);
	}
}

/*
 * Read data of the target board that starts 0 to 3 bytes past a word boundary, loaded after a
 * write and again after the read.
 */
ZTEST(i3c_ctrl_tgt_align, test_target_offsets)
{
	static const uint8_t offs[] = {0xC0U, 0xC1U, 0xC2U, 0xC3U, 0x01U, 0x02U, 0x03U, 0xFDU};

	for (size_t i = 0U; i < ARRAY_SIZE(offs); i++) {
		const uint32_t len = CTRL_TGT_MEM_SIZE - offs[i];

		zassert_ok(tgt_write(offs[i], 1U), "write at 0x%02x", offs[i]);
		expect_read(len);
		expect_read(len);
	}
}

/*
 * Unaligned buffers, and an aligned read that ends with a partial word, of LONG_LEN + 1 bytes.
 * Transfers work afterwards.
 */
ZTEST(i3c_ctrl_tgt_align, test_long)
{
	struct i3c_ccc_getbcr bcr = {0};
	int ret;

	zassert_ok(tgt_write(ALIGN_OFF, 0U), "offset 0x%02x", ALIGN_OFF);

	ret = tgt_write_at(ALIGN_OFF, LONG_LEN, 1U);
	zexpect_ok(ret, "write of %u bytes at +1: %d", LONG_LEN + 1U, ret);
	ret = tgt_read_at(LONG_LEN + 1U, 1U);
	zexpect_ok(ret, "read of %u bytes at +1: %d", LONG_LEN + 1U, ret);
	ret = tgt_read_at(LONG_LEN + 1U, 0U);
	zexpect_ok(ret, "read of %u bytes: %d", LONG_LEN + 1U, ret);

	zexpect_ok(i3c_ccc_do_getbcr(tgt, &bcr), "GETBCR after the long transfers");
	zassert_ok(tgt_write(ALIGN_OFF, 8U), "write after the long transfers");
	expect_read(8U);
}

static bool align_predicate(const void *state)
{
	return run_step_is(state, STEP_ALIGN);
}

ZTEST_SUITE(i3c_ctrl_tgt_align, align_predicate, ctrl_tgt_setup, xfer_before, NULL, NULL);

#ifdef CONFIG_I3C_TARGET
/* The bcr of the controller board lets it take the role back after a handoff */
#define CTRL_BCR_OK                                                                                \
	(I3C_BCR_DEVICE_ROLE(DT_PROP_OR(I3C_NODE, bcr, 0)) ==                                      \
	 I3C_BCR_DEVICE_ROLE_I3C_CONTROLLER_CAPABLE)

static bool is_active_controller(void)
{
	struct i3c_config_controller cfg = {0};

	zassert_ok(i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &cfg), "config_get(CONTROLLER)");

	return !cfg.is_secondary;
}
#endif

#ifdef CONFIG_CTRL_TGT_HANDOFF
/*
 * Controller handoff. The target board (secondary controller) reports the DEFTGTS it stored and
 * the results of each takeover (ctrl_tgt.h).
 *
 * The controller board boots as main master. Its RI3C ACKs GETACCCR only after its own
 * controller role request was accepted (as on R-Car U5L, not verified on RH850/U2C), so it gets
 * the role back by raising CR in the target role; the target board hands it over from its IBI
 * work queue.
 */

/* The target board takes the role, writes and reads, and hands the role back within this time */
#define HO_WAIT_MS 3000
/* Polling period while the controller board waits in the target role */
#define HO_POLL_MS 10
/* Free address of a device that does not exist, for a GETACCCR that is NACKed */
#define HO_GHOST_DA 0x3AU

/* Takeovers by the target board since the start of the run */
static uint8_t ho_rounds;

static K_SEM_DEFINE(ho_sem, 0, 1);

/* Controller board in the target role: data the target board writes and reads */
static uint8_t ctrl_rx[CTRL_TGT_HO_LEN];
static volatile uint32_t ctrl_rx_len;
static volatile uint32_t n_ctrl_rx;
static volatile uint32_t n_ctrl_tx_req;
/* Private writes and reads of the target board that ended (stop_cb) */
static volatile uint32_t n_ctrl_stop;

static void ctrl_buf_write_received(struct i3c_target_config *config, uint8_t *ptr, uint32_t len)
{
	ARG_UNUSED(config);

	ctrl_rx_len = len;
	memcpy(ctrl_rx, ptr, MIN((size_t)len, sizeof(ctrl_rx)));
	n_ctrl_rx++;
}

static int ctrl_buf_read_requested(struct i3c_target_config *config, uint8_t **ptr, uint32_t *len,
				   uint8_t *hdr_mode)
{
	static uint8_t ctrl_tx[CTRL_TGT_HO_LEN];

	ARG_UNUSED(config);

	for (size_t i = 0U; i < sizeof(ctrl_tx); i++) {
		ctrl_tx[i] = ctrl_tgt_ho_ctrl_byte(i);
	}

	n_ctrl_tx_req++;
	*ptr = ctrl_tx;
	*len = sizeof(ctrl_tx);
	*hdr_mode = 0U;

	return 0;
}

static int ctrl_stop(struct i3c_target_config *config)
{
	ARG_UNUSED(config);

	n_ctrl_stop++;

	return 0;
}

/* Controller role back on the controller board, in the IBI work queue of the driver */
static int ctrl_controller_handoff(struct i3c_target_config *config)
{
	ARG_UNUSED(config);

	k_sem_give(&ho_sem);

	return 0;
}

static const struct i3c_target_callbacks ctrl_as_tgt_cb = {
	.buf_write_received_cb = ctrl_buf_write_received,
	.buf_read_requested_cb = ctrl_buf_read_requested,
	.stop_cb = ctrl_stop,
	.controller_handoff_cb = ctrl_controller_handoff,
};

static struct i3c_target_config ctrl_as_tgt_cfg = {
	.callbacks = &ctrl_as_tgt_cb,
};

/*
 * Handoff report of the target board. Retried until HO_WAIT_MS: while the target board has the
 * role, the transfers of the controller board return -EACCES.
 */
static int tgt_ho_report(uint8_t *rep)
{
	const int64_t end = k_uptime_get() + HO_WAIT_MS;

	do {
		int err = tgt_cmd_read(CTRL_TGT_CMD_HANDOFF, rep, CTRL_TGT_HO_REP_LEN);

		if ((err == 0) && (rep[0] == CTRL_TGT_STATUS_MAGIC0) &&
		    (rep[1] == CTRL_TGT_HO_REP_MAGIC2)) {
			return 0;
		}

		k_msleep(STATUS_RETRY_MS);
	} while (k_uptime_get() < end);

	return -ETIMEDOUT;
}

static void own_target_config(struct i3c_config_target *own)
{
	zassert_ok(i3c_config_get(bus, I3C_CONFIG_TARGET, own), "config_get(TARGET)");
}

/* Clear what the controller board records in the target role, before it gives the role */
static void ctrl_target_reset(void)
{
	k_sem_reset(&ho_sem);
	n_ctrl_rx = 0U;
	ctrl_rx_len = 0U;
	n_ctrl_tx_req = 0U;
	n_ctrl_stop = 0U;
	memset(ctrl_rx, 0, sizeof(ctrl_rx));
}

/*
 * The controller board is in the target role. Wait until the write and the read of the target
 * board ended, raise a TIR (the target board sent ENEC(INTR, CR) before its write), then raise
 * CR until the target board ACKs it and wait for the role to come back.
 *
 * HAL clears MSDVAD.MDYADV, written when the controller board started as main master, when it
 * gives the role: the TIR reaches the target board.
 */
static void ctrl_take_back(const char *when)
{
	static uint8_t tir_payload[4] __aligned(4) = {0xA1U, 0xA2U, 0xA3U, 0xA4U};
	struct i3c_ibi tir = {
		.ibi_type = I3C_IBI_TARGET_INTR,
		.payload = tir_payload,
		.payload_len = sizeof(tir_payload),
	};
	struct i3c_ibi cr = {
		.ibi_type = I3C_IBI_CONTROLLER_ROLE_REQUEST,
	};
	const int64_t end = k_uptime_get() + HO_WAIT_MS;
	uint32_t tries = 0U;
	int ret;

	while ((n_ctrl_stop < 2U) && (k_uptime_get() < end)) {
		k_msleep(HO_POLL_MS);
	}
	zexpect_true(n_ctrl_stop >= 2U, "%s: %u transfers of the target board ended", when,
		     n_ctrl_stop);

	ret = i3c_ibi_raise(bus, &tir);
	TC_PRINT("%s: TIR of the controller board: %d\n", when, ret);
	zexpect_ok(ret, "%s: TIR of the controller board: %d", when, ret);

	do {
		ret = i3c_ibi_raise(bus, &cr);
		tries++;
		if (ret == 0) {
			break;
		}
		k_msleep(HO_POLL_MS);
	} while (k_uptime_get() < end);

	TC_PRINT("%s: CR of the controller board: %d after %u tries\n", when, ret, tries);
	zassert_ok(ret, "%s: CR of the controller board: %d", when, ret);
	zassert_ok(k_sem_take(&ho_sem, K_MSEC(HO_WAIT_MS)), "%s: controller role not back", when);
	zassert_true(is_active_controller(), "%s: controller_handoff_cb without the role", when);
}

static void ho_print_bytes(const char *when, const char *what, const uint8_t *buf, size_t len)
{
	TC_PRINT("%s: %s:", when, what);
	for (size_t i = 0U; i < len; i++) {
		TC_PRINT(" %02x", buf[i]);
	}
	TC_PRINT("\n");
}

/*
 * The controller board received the write of the target board and served its read in the target
 * role. The target board attached the controller board from the DEFTGTS (address and BCR from
 * there), its write and read succeeded, and it handed the role back.
 */
static void expect_ho_report(const char *when)
{
	struct i3c_config_target own = {0};
	uint8_t rep[CTRL_TGT_HO_REP_LEN];
	uint8_t expected[CTRL_TGT_HO_LEN];
	uint64_t ctrl_pid;

	own_target_config(&own);
	for (size_t i = 0U; i < sizeof(expected); i++) {
		expected[i] = ctrl_tgt_ho_tgt_byte(ho_rounds, i);
	}
	zexpect_equal(n_ctrl_rx, 1U, "%s: writes received from the target board: %u", when,
		      n_ctrl_rx);
	zexpect_equal(ctrl_rx_len, CTRL_TGT_HO_LEN, "%s: write of %u bytes", when, ctrl_rx_len);
	if (memcmp(ctrl_rx, expected, sizeof(expected)) != 0) {
		ho_print_bytes(when, "received", ctrl_rx, sizeof(ctrl_rx));
		ho_print_bytes(when, "expected", expected, sizeof(expected));
	}
	zexpect_mem_equal(ctrl_rx, expected, sizeof(expected),
			  "%s: data written by the target board", when);
	zexpect_true(n_ctrl_tx_req > 0U, "%s: no read data requested", when);

	zassert_ok(tgt_ho_report(rep), "%s: no handoff report from the target board", when);
	ctrl_pid = sys_get_be48(&rep[CTRL_TGT_HO_POS_CTRL_PID]);
	TC_PRINT("%s: target board saw controller board: DA 0x%02x BCR 0x%02x PID 0x%012llx\n",
		 when, rep[CTRL_TGT_HO_POS_CTRL_DA], rep[CTRL_TGT_HO_POS_CTRL_BCR],
		 (unsigned long long)ctrl_pid);

	zexpect_equal(rep[CTRL_TGT_HO_POS_TAKEOVERS], ho_rounds, "%s: takeovers %u", when,
		      rep[CTRL_TGT_HO_POS_TAKEOVERS]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_HANDBACKS], ho_rounds, "%s: handbacks %u", when,
		      rep[CTRL_TGT_HO_POS_HANDBACKS]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_REFRESHED], 0U, "%s: DEFTGTS still marked refreshed",
		      when);
	zexpect_equal(rep[CTRL_TGT_HO_POS_CTRL_DA], own.dynamic_addr,
		      "%s: controller board DA 0x%02x", when, rep[CTRL_TGT_HO_POS_CTRL_DA]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_CTRL_BCR], own.bcr, "%s: controller board BCR 0x%02x",
		      when, rep[CTRL_TGT_HO_POS_CTRL_BCR]);
	zexpect_equal(ctrl_pid, own.pid, "%s: controller board PID 0x%012llx", when,
		      (unsigned long long)ctrl_pid);
	zexpect_equal(rep[CTRL_TGT_HO_POS_WR_RET], 0U, "%s: write of the target board: -%u", when,
		      rep[CTRL_TGT_HO_POS_WR_RET]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_RD_RET], 0U, "%s: read of the target board: -%u", when,
		      rep[CTRL_TGT_HO_POS_RD_RET]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_RD_EQUAL], 1U,
		      "%s: data read by the target board differs", when);
	zexpect_equal(rep[CTRL_TGT_HO_POS_HANDBACK], 0U, "%s: handback of the target board: -%u",
		      when, rep[CTRL_TGT_HO_POS_HANDBACK]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_CTRL_ENEC], 0U,
		      "%s: IBI enable of the controller board: -%u", when,
		      rep[CTRL_TGT_HO_POS_CTRL_ENEC]);
	/* The TIR of the controller board reaches the target board (MSDVAD.MDYADV cleared) */
	zexpect_equal(rep[CTRL_TGT_HO_POS_CTRL_TIR], 1U,
		      "%s: TIRs of the controller board received: %u", when,
		      rep[CTRL_TGT_HO_POS_CTRL_TIR]);
}

/*
 * The target board raises CR. The controller board ACKs it (the DAT accepts the request of a
 * controller capable device, also with a Device Role other than 01b) and hands the role over
 * from its IBI work queue. The target board uses the role and the controller board takes it back
 * with its own CR. The events of the target board are enabled already.
 */
static void cr_round_trip_enabled(const char *when)
{
	uint32_t ms = 0U;
	int ret = 0;
	uint8_t seq;

	ctrl_target_reset();

	seq = tgt_ibi_raise(I3C_IBI_CONTROLLER_ROLE_REQUEST, 0U, 0U, 0U);
	if (tgt_ibi_status(seq, &ret, &ms) != 0) {
		/* The target board answers status reads once the role is back */
		TC_PRINT("%s: no status from the target board while it has the role\n", when);
	} else {
		TC_PRINT("%s: CR of the target board (DA 0x%02x): %d after %u ms\n", when,
			 tgt->dynamic_addr, ret, ms);
		zassert_ok(ret, "%s: CR of the target board NACKed", when);
	}

	ho_rounds++;
	ctrl_take_back(when);
	expect_ho_report(when);
}

static void cr_round_trip(const char *when)
{
	/* ENEC(INTR, CR): the target board may send CR, the controller board ACKs it in the DAT */
	zassert_ok(i3c_ibi_enable(tgt), "%s: ibi_enable", when);
	cr_round_trip_enabled(when);
}

/* A TIR of the target board is received, without a new i3c_ibi_enable() */
static void expect_tir_enabled(void)
{
	const uint8_t seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 0U, 0U);

	expect_ibi(seq, IBI_LEN);
	expect_ibi_result(seq, 0, false);
}

static void *handoff_setup(void)
{
	(void)ctrl_tgt_setup();
	tgt->ibi_cb = ibi_cb;
	zassert_ok(i3c_target_register(bus, &ctrl_as_tgt_cfg), "target_register");

	return NULL;
}

static void handoff_before(void *fixture)
{
	ARG_UNUSED(fixture);

	if (!CTRL_BCR_OK) {
		ztest_test_skip();
	}

	k_msgq_purge(&ibi_msgq);
}

/* The target board stored the DEFTGTS that the bus init of the controller board sent */
ZTEST(i3c_ctrl_tgt_handoff, test_1_deftgts)
{
	struct i3c_config_target own = {0};
	uint8_t rep[CTRL_TGT_HO_REP_LEN];

	own_target_config(&own);
	zassert_ok(tgt_ho_report(rep), "no handoff report from the target board");

	zassert_equal(rep[CTRL_TGT_HO_POS_DEFTGTS], 1U, "target board has no DEFTGTS");
	zexpect_equal(rep[CTRL_TGT_HO_POS_REFRESHED], 1U, "DEFTGTS not marked refreshed");
	zexpect_equal(rep[CTRL_TGT_HO_POS_COUNT], 1U, "count %u", rep[CTRL_TGT_HO_POS_COUNT]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_AC_DA], own.dynamic_addr, "controller DA 0x%02x",
		      rep[CTRL_TGT_HO_POS_AC_DA]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_AC_BCR], own.bcr, "controller BCR 0x%02x",
		      rep[CTRL_TGT_HO_POS_AC_BCR]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_AC_DCR], own.dcr, "controller DCR 0x%02x",
		      rep[CTRL_TGT_HO_POS_AC_DCR]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_T0_DA], tgt->dynamic_addr, "target DA 0x%02x",
		      rep[CTRL_TGT_HO_POS_T0_DA]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_T0_BCR], CTRL_TGT_TGT_BCR, "target BCR 0x%02x",
		      rep[CTRL_TGT_HO_POS_T0_BCR]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_T0_DCR], CTRL_TGT_TGT_DCR, "target DCR 0x%02x",
		      rep[CTRL_TGT_HO_POS_T0_DCR]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_T0_SA], tgt->static_addr, "target SA 0x%02x",
		      rep[CTRL_TGT_HO_POS_T0_SA]);
	zexpect_equal(rep[CTRL_TGT_HO_POS_TAKEOVERS], 0U, "takeovers %u",
		      rep[CTRL_TGT_HO_POS_TAKEOVERS]);
}

/* CR of the target board after the bus init (DA by SETDASA or ENTDAA) and back */
ZTEST(i3c_ctrl_tgt_handoff, test_2_cr_after_bus_init)
{
	cr_round_trip("after bus init");
}

/*
 * The target board gave the role back and is a target again. GETBCR reads its devicetree BCR
 * (0x00 if the role change cleared SVDCT.TBCR), transfers and its IBIs work.
 */
ZTEST(i3c_ctrl_tgt_handoff, test_3_after_handback)
{
	struct i3c_ccc_getbcr bcr = {0};
	uint8_t seq;

	zassert_ok(i3c_ccc_do_getbcr(tgt, &bcr), "GETBCR");
	zexpect_equal(bcr.bcr, CTRL_TGT_TGT_BCR, "GETBCR 0x%02x after the handback",
		      bcr.bcr);

	zassert_ok(tgt_write(0x20U, 8U), "write");
	expect_read(8U);

	zassert_ok(i3c_ibi_enable(tgt), "ibi_enable");
	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 0U, 0U);
	expect_ibi(seq, IBI_LEN);
	expect_ibi_result(seq, 0, false);
}

/* CR of the target board after the handback */
ZTEST(i3c_ctrl_tgt_handoff, test_4_cr_after_handback)
{
	cr_round_trip("after handback");
}

/*
 * GETACCCR to an address where no device answers: NACK, the controller board keeps the role. The
 * handoff disabled the events of all targets; the driver enables them again, so TIR and CR of the
 * target board work without a new i3c_ibi_enable().
 */
ZTEST(i3c_ctrl_tgt_handoff, test_5_handoff_nacked)
{
	static struct i3c_device_desc ghost = {0};
	struct i3c_ccc_getbcr bcr = {0};
	int ret;

	memset(&ghost, 0, sizeof(ghost));
	ghost.bus = bus;
	ghost.dynamic_addr = HO_GHOST_DA;
	ghost.bcr = CTRL_TGT_TGT_BCR;

	zassert_ok(i3c_ibi_enable(tgt), "ibi_enable");
	zassert_ok(i3c_attach_i3c_device(&ghost), "attach 0x%02x", HO_GHOST_DA);
	/* requested = true: no GETSTATUS, so the GETACCCR is sent */
	ret = i3c_device_controller_handoff(&ghost, true);
	zexpect_ok(i3c_detach_i3c_device(&ghost), "detach 0x%02x", HO_GHOST_DA);

	zexpect_equal(ret, -EIO, "handoff to 0x%02x: %d", HO_GHOST_DA, ret);
	zassert_true(is_active_controller(), "controller role lost after a NACKed GETACCCR");

	zexpect_ok(i3c_ccc_do_getbcr(tgt, &bcr), "GETBCR after the NACK");
	zassert_ok(tgt_write(0x30U, 4U), "write after the NACK");
	expect_read(4U);

	expect_tir_enabled();
	cr_round_trip_enabled("after a NACKed handoff");
}

/*
 * Handoff to the target board without CR. The RI3C of the target board NACKs a GETACCCR that
 * it did not request (as on R-Car U5L, not verified on RH850/U2C), so
 * i3c_device_controller_handoff() returns -EIO, the controller board keeps the role and the
 * target board stays target. Its IBIs work without a new i3c_ibi_enable(). Runs last: no round
 * follows a NACKed GETACCCR to the target board.
 */
ZTEST(i3c_ctrl_tgt_handoff, test_6_handoff_without_cr)
{
	struct i3c_ccc_getbcr bcr = {0};
	uint8_t rep[CTRL_TGT_HO_REP_LEN];
	int ret;

	zassert_ok(i3c_ibi_enable(tgt), "ibi_enable");
	ret = i3c_device_controller_handoff(tgt, false);
	zexpect_equal(ret, -EIO, "handoff to target board without CR: %d", ret);
	zassert_true(is_active_controller(), "controller role lost without CR");

	zexpect_ok(i3c_ccc_do_getbcr(tgt, &bcr), "GETBCR after the NACK");
	zassert_ok(tgt_write(0x40U, 4U), "write after the NACK");
	expect_read(4U);
	expect_tir_enabled();

	zassert_ok(tgt_ho_report(rep), "no handoff report from the target board");
	zexpect_equal(rep[CTRL_TGT_HO_POS_TAKEOVERS], ho_rounds, "takeovers %u",
		      rep[CTRL_TGT_HO_POS_TAKEOVERS]);
}

static bool handoff_predicate(const void *state)
{
	return run_step_is(state, STEP_HANDOFF);
}

ZTEST_SUITE(i3c_ctrl_tgt_handoff, handoff_predicate, handoff_setup, handoff_before, NULL, NULL);
#endif /* CONFIG_CTRL_TGT_HANDOFF */

#if defined(CONFIG_CTRL_TGT_HANDOFF) || (defined(CONFIG_I3C_TARGET) && !defined(CONFIG_I3C_USE_IBI))
/*
 * Handoff that the driver of the controller board refuses before it sends GETACCCR, because the
 * controller board could not request the role back: without IBI support, or with the default
 * identity (no bcr in the devicetree). i3c_device_controller_handoff() has disabled the events by
 * then. The IBI enabled before works without a new i3c_ibi_enable().
 */
ZTEST(i3c_ctrl_tgt_handoff_refused, test_refused)
{
	const int exp_ret = IS_ENABLED(CONFIG_I3C_USE_IBI) ? -EINVAL : -ENOTSUP;
	int ret;

#ifdef CONFIG_I3C_USE_IBI
	tgt->ibi_cb = ibi_cb;
	k_msgq_purge(&ibi_msgq);
	zassert_ok(i3c_ibi_enable(tgt), "ibi_enable");
#endif

	ret = i3c_device_controller_handoff(tgt, false);
	zexpect_equal(ret, exp_ret, "handoff: %d, expected %d", ret, exp_ret);
	zassert_true(is_active_controller(), "controller role lost");

	expect_getbcr();
	zassert_ok(tgt_write(0x48U, 4U), "write after the refused handoff");
	expect_read(4U);

#ifdef CONFIG_CTRL_TGT_HANDOFF
	expect_tir_enabled();
#endif
}

static bool handoff_refused_predicate(const void *state)
{
	return run_step_is(state, STEP_HANDOFF);
}

static void handoff_refused_before(void *fixture)
{
	ARG_UNUSED(fixture);

	if (IS_ENABLED(CONFIG_I3C_USE_IBI) && CTRL_BCR_OK) {
		ztest_test_skip();
	}
}

ZTEST_SUITE(i3c_ctrl_tgt_handoff_refused, handoff_refused_predicate, ctrl_tgt_setup,
	    handoff_refused_before, NULL, NULL);
#endif

/*
 * Changes of the attached devices at run time: ENTDAA with a fragmented device table and with
 * an attached descriptor that lost its dynamic address, and an I2C device without spike filter.
 * Skipped with CONFIG_CTRL_TGT_HANDOFF: the restart of the RI3C for the I2C timing and a new
 * ENTDAA would change what the handoff relies on.
 */

/* Addresses where no device answers */
#define I2C_GHOST_ADDR 0x50U
#define DAA_GHOST_SA   0x52U
#define DAA_GHOSTS     3U

/* test_i2c_attach_ibi attaches the I2C device within this time */
#define I2C_ATTACH_IBI_DELAY_MS 100U

static struct i3c_device_desc daa_ghost[DAA_GHOSTS] = {0};
/* LVR index 2 (no 50 ns spike filter): the driver refuses I3C traffic while it is attached */
static struct i3c_i2c_device_desc i2c_ghost = {
	.bus = DEVICE_DT_GET(I3C_NODE),
	.addr = I2C_GHOST_ADDR,
	.lvr = FIELD_PREP(I3C_LVR_I2C_DEV_IDX_MASK, I3C_LVR_I2C_DEV_IDX_2) |
	       FIELD_PREP(I3C_LVR_I2C_MODE_MASK, I3C_LVR_I2C_FM_MODE),
};
/* The dynamic address or device table entry of the target board may have changed */
static bool daa_dirty;

/* Device table entry of desc plus 1, as the driver keeps it; 0 without an entry */
static uint32_t dat_priv(const struct i3c_device_desc *desc)
{
	return (uint32_t)(uintptr_t)desc->controller_priv;
}

/* Attach ghost n with a static address only: it takes a device table entry */
static void daa_ghost_attach(uint32_t n)
{
	struct i3c_device_desc *ghost = &daa_ghost[n];

	memset(ghost, 0, sizeof(*ghost));
	ghost->bus = bus;
	ghost->dev = bus;
	ghost->static_addr = (uint8_t)(DAA_GHOST_SA + n);

	zassert_ok(i3c_attach_i3c_device(ghost), "attach 0x%02x", ghost->static_addr);
}

static void expect_tgt_usable(void)
{
	expect_getbcr();
	zassert_ok(tgt_write(0x50U, 8U), "write");
	expect_read(8U);
}

static void attach_before(void *fixture)
{
	ARG_UNUSED(fixture);

	if (IS_ENABLED(CONFIG_CTRL_TGT_HANDOFF)) {
		ztest_test_skip();
	}
}

/* Detach what a test left and give the target board the state of the bus init again */
static void attach_after(void *fixture)
{
	ARG_UNUSED(fixture);

	/* -EALREADY when the test already detached the device */
	(void)i3c_detach_i2c_device(&i2c_ghost);
#ifdef CONFIG_I3C_USE_IBI
	if (!IS_ENABLED(CONFIG_CTRL_TGT_HANDOFF)) {
		(void)i3c_ibi_disable(tgt);
	}
#endif
	for (uint32_t n = 0U; n < DAA_GHOSTS; n++) {
		if (daa_ghost[n].bus != NULL) {
			(void)i3c_detach_i3c_device(&daa_ghost[n]);
		}
	}

	if (!daa_dirty) {
		return;
	}
	daa_dirty = false;

	zexpect_ok(i3c_bus_rstdaa_all(bus), "RSTDAA");
	/* Also when a failed test left the descriptor detached */
	tgt->dynamic_addr = 0U;
	zexpect_ok(i3c_do_daa(bus), "ENTDAA");
	zexpect_equal(tgt->dynamic_addr, TGT_DA, "DA 0x%02x not restored", tgt->dynamic_addr);
	zexpect_equal(dat_priv(tgt), 1U, "device table entry %u not restored", dat_priv(tgt));
}

/*
 * ENTDAA with entry 0 and 2 of the device table in use: the target board gets the free entry 1,
 * and the driver runs a further ENTDAA over the free entries above 2.
 */
ZTEST(i3c_ctrl_tgt_attach, test_daa_fragmented)
{
	/* With a static address the bus init uses SETDASA */
	if (tgt->static_addr != 0U) {
		ztest_test_skip();
	}

	daa_dirty = true;
	zassert_ok(i3c_bus_rstdaa_all(bus), "RSTDAA");

	for (uint32_t n = 0U; n < DAA_GHOSTS; n++) {
		daa_ghost_attach(n);
		zassert_equal(dat_priv(&daa_ghost[n]), n + 1U, "ghost %u: entry %u", n,
			      dat_priv(&daa_ghost[n]));
	}
	zassert_ok(i3c_detach_i3c_device(&daa_ghost[1]), "detach ghost 1");

	zassert_ok(i3c_do_daa(bus), "ENTDAA");
	zassert_equal(tgt->dynamic_addr, TGT_DA, "DA 0x%02x", tgt->dynamic_addr);
	zassert_equal(dat_priv(tgt), 2U, "device table entry plus 1: %u", dat_priv(tgt));
	expect_tgt_usable();
}

/*
 * ENTDAA while the descriptor of the target board is still attached, without a dynamic address
 * (as after a direct RSTDAA). ENTDAA uses the lowest free entry, not the one of the descriptor:
 * the descriptor moves to it and its old entry is released.
 */
ZTEST(i3c_ctrl_tgt_attach, test_daa_reattach)
{
	struct i3c_driver_data *common = bus->data;
	uint8_t old_da;

	if (tgt->static_addr != 0U) {
		ztest_test_skip();
	}

	zassert_equal(dat_priv(tgt), 1U, "device table entry plus 1: %u", dat_priv(tgt));
	old_da = tgt->dynamic_addr;

	daa_dirty = true;
	zassert_ok(i3c_ccc_do_rstdaa_all(bus), "RSTDAA");
	tgt->dynamic_addr = 0U;
	/* Without a detach the address stays marked as used */
	i3c_addr_slots_mark_free(&common->attached_dev.addr_slots, old_da);

	zassert_ok(i3c_do_daa(bus), "ENTDAA");
	zassert_equal(tgt->dynamic_addr, TGT_DA, "DA 0x%02x", tgt->dynamic_addr);
	zassert_equal(dat_priv(tgt), 2U, "device table entry plus 1: %u", dat_priv(tgt));
	expect_tgt_usable();

	daa_ghost_attach(0U);
	zexpect_equal(dat_priv(&daa_ghost[0]), 1U, "old entry not released: ghost got %u",
		      dat_priv(&daa_ghost[0]));
}

/*
 * I2C device without spike filter attached at run time: the I3C SCL cannot be limited to what
 * it tolerates, so I3C traffic is refused until it is detached.
 */
ZTEST(i3c_ctrl_tgt_attach, test_i2c_attach)
{
	struct i3c_ccc_getbcr bcr = {0};
	int ret;

	zassert_ok(i3c_attach_i2c_device(&i2c_ghost), "attach I2C 0x%02x", I2C_GHOST_ADDR);

	ret = tgt_write(0x50U, 4U);
	zexpect_equal(ret, -ENOTSUP, "i3c_transfer(): %d", ret);
	ret = i3c_ccc_do_getbcr(tgt, &bcr);
	zexpect_equal(ret, -ENOTSUP, "GETBCR: %d", ret);
	ret = i3c_do_daa(bus);
	zexpect_equal(ret, -ENOTSUP, "ENTDAA: %d", ret);

	zassert_ok(i3c_detach_i2c_device(&i2c_ghost), "detach I2C 0x%02x", I2C_GHOST_ADDR);
	expect_tgt_usable();
}

#ifdef CONFIG_I3C_USE_IBI
/*
 * The same I2C device attached while the IBI of the target board is enabled: an IBI raised then
 * is not accepted, and IBIs work again after the detach without another i3c_ibi_enable().
 */
ZTEST(i3c_ctrl_tgt_attach, test_i2c_attach_ibi)
{
	uint32_t ms = 0U;
	uint8_t seq;
	int tgt_ret = 0;
	int ret;

	tgt->ibi_cb = ibi_cb;
	k_msgq_purge(&ibi_msgq);
	zassert_ok(i3c_ibi_enable(tgt), "ibi_enable");

	/* The target board raises the IBI after the attach */
	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, I2C_ATTACH_IBI_DELAY_MS, 0U);
	zassert_ok(i3c_attach_i2c_device(&i2c_ghost), "attach I2C 0x%02x", I2C_GHOST_ADDR);
	ret = i3c_ibi_enable(tgt);
	zexpect_equal(ret, -ENOTSUP, "ibi_enable while attached: %d", ret);
	expect_no_ibi(IBI_BLOCKED_MS);

	zassert_ok(i3c_detach_i2c_device(&i2c_ghost), "detach I2C 0x%02x", I2C_GHOST_ADDR);
	zassert_ok(tgt_ibi_status(seq, &tgt_ret, &ms), "no status from the target board");
	TC_PRINT("target board i3c_ibi_raise() %d after %u ms\n", tgt_ret, ms);
	zexpect_true((tgt_ret == -EIO) || (tgt_ret == -ETIMEDOUT), "target board returned %d",
		     tgt_ret);

	seq = tgt_ibi_raise(I3C_IBI_TARGET_INTR, IBI_LEN, 0U, 0U);
	expect_ibi(seq, IBI_LEN);
	expect_ibi_result(seq, 0, false);

	/* Disabled while attached: stays disabled after the detach */
	zassert_ok(i3c_attach_i2c_device(&i2c_ghost), "attach I2C 0x%02x", I2C_GHOST_ADDR);
	zexpect_ok(i3c_ibi_disable(tgt), "ibi_disable while attached");
	zassert_ok(i3c_detach_i2c_device(&i2c_ghost), "detach I2C 0x%02x", I2C_GHOST_ADDR);
	expect_ibi_blocked(1U);
	expect_tgt_usable();
}
#endif

static bool attach_predicate(const void *state)
{
	return run_step_is(state, STEP_ATTACH);
}

ZTEST_SUITE(i3c_ctrl_tgt_attach, attach_predicate, ctrl_tgt_setup, attach_before, attach_after,
	    NULL);

/*
 * Fixed suite order. test_payload of the IBI suite runs before the first i3c_configure() of
 * the run (test_restart), so that it sees the device table written by the bus init.
 */
void test_main(void)
{
	for (uint32_t step = 0U; step < (uint32_t)STEP_COUNT; step++) {
		(void)ztest_run_test_suites(&step, false, 1, 1);
	}

	ztest_verify_all_test_suites_ran();
}
