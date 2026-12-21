/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Target board: private transfer responder and IBI source for the controller test
 * (ctrl_tgt.h). With CONFIG_CTRL_TGT_HANDOFF also a secondary controller that uses the
 * controller role once the controller board hands it over, then hands it back.
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i3c.h>
#include <zephyr/drivers/i3c/target_device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "ctrl_tgt.h"

LOG_MODULE_REGISTER(ctrl_tgt_target, LOG_LEVEL_INF);

#define I3C_NODE DT_NODELABEL(i3c1)

BUILD_ASSERT(DT_PROP(I3C_NODE, secondary), "i3c1 must boot as target");
BUILD_ASSERT((((uint64_t)DT_PROP_BY_IDX(I3C_NODE, tgt_pid, 0) << 32) |
	      DT_PROP_BY_IDX(I3C_NODE, tgt_pid, 1)) == CTRL_TGT_TGT_PID,
	     "tgt-pid differs from CTRL_TGT_TGT_PID");
BUILD_ASSERT(DT_PROP(I3C_NODE, bcr) == CTRL_TGT_TGT_BCR,
	     "bcr differs, use boards/ibi_no_payload.overlay with CONFIG_CTRL_TGT_IBI_PAYLOAD=n "
	     "and boards/handoff.overlay with CONFIG_CTRL_TGT_HANDOFF=y");
BUILD_ASSERT(!IS_ENABLED(CONFIG_CTRL_TGT_HANDOFF) ||
		     (IS_ENABLED(CONFIG_I3C_CONTROLLER) && IS_ENABLED(CONFIG_I3C_USE_IBI)),
	     "CONFIG_CTRL_TGT_HANDOFF needs CONFIG_I3C_DUAL_ROLE and CONFIG_I3C_USE_IBI");
BUILD_ASSERT(DT_PROP(I3C_NODE, dcr) == CTRL_TGT_TGT_DCR, "dcr differs");
BUILD_ASSERT(DT_PROP(I3C_NODE, maximum_read) == CTRL_TGT_MEM_SIZE, "maximum-read differs");
BUILD_ASSERT(DT_PROP(I3C_NODE, maximum_write) == CTRL_TGT_MEM_SIZE, "maximum-write differs");
BUILD_ASSERT(CONFIG_I3C_IBI_MAX_PAYLOAD_SIZE == CTRL_TGT_TGT_IBI_MAX,
	     "CONFIG_I3C_IBI_MAX_PAYLOAD_SIZE differs from CTRL_TGT_TGT_IBI_MAX");

/* Work queue of the IBI commands: i3c_ibi_raise() blocks for up to 1 s */
#define CMD_STACK_SIZE 4096
#define CMD_PRIORITY   K_PRIO_PREEMPT(1)

static const struct device *const bus = DEVICE_DT_GET(I3C_NODE);

static uint8_t mem[CTRL_TGT_MEM_SIZE];
static volatile uint8_t cur_off;
static volatile uint32_t n_rx;
static volatile uint32_t n_stop;
static volatile uint32_t n_tx_req;
static volatile uint32_t last_rx_len;
static volatile uint32_t n_cmd;
static volatile uint32_t n_status;
static volatile uint32_t n_ibi_raised;
static volatile uint32_t n_ibi_ok;
static volatile int32_t ibi_last_ret;
static struct k_work reload_work;
/* Report asked by the last command that loads read data (one of enum load_req) */
enum load_req {
	LOAD_STATUS,
	LOAD_HANDOFF,
	LOAD_TX_TWICE,
	LOAD_STOPS,
};
static atomic_t load_req;
/* Result of the second i3c_target_tx_write() of the last CTRL_TGT_CMD_TX_TWICE */
static int tx_second_ret;

static struct k_work_q cmd_q;
static struct k_work ibi_work;
/* Set while an IBI is being raised: ibi_cmd and ibi_payload belong to that raise */
static atomic_t ibi_busy;
static uint8_t ibi_cmd[CTRL_TGT_CMD_IBI_LEN];
/* Large enough for any length of a command, also the ones the driver rejects */
static uint8_t ibi_payload[UINT8_MAX];

/* Result of the last IBI command, reported by the status command */
static struct {
	struct k_spinlock lock;
	uint8_t seq;
	bool done;
	int ret;
	uint32_t ms;
} ibi_res;

static void status_fill(uint8_t *st)
{
	K_SPINLOCK(&ibi_res.lock) {
		st[0] = CTRL_TGT_STATUS_MAGIC0;
		st[1] = CTRL_TGT_STATUS_MAGIC1;
		st[CTRL_TGT_STATUS_POS_SEQ] = ibi_res.seq;
		st[CTRL_TGT_STATUS_POS_DONE] = ibi_res.done ? 1U : 0U;
		st[CTRL_TGT_STATUS_POS_RET] = (uint8_t)CLAMP(-ibi_res.ret, 0, UINT8_MAX);
		sys_put_le16((uint16_t)MIN(ibi_res.ms, UINT16_MAX), &st[CTRL_TGT_STATUS_POS_MS]);
		st[CTRL_TGT_STATUS_POS_TX_RET] = (uint8_t)CLAMP(-tx_second_ret, 0, UINT8_MAX);
	}
}

#ifdef CONFIG_CTRL_TGT_HANDOFF
/* Results of the last takeover, filled by ho_handler() on cmd_q */
static struct {
	struct k_spinlock lock;
	uint8_t takeovers;
	uint8_t handbacks;
	uint8_t ctrl_da;
	uint8_t ctrl_bcr;
	uint64_t ctrl_pid;
	int wr_ret;
	int rd_ret;
	bool rd_equal;
	/* Taken over, role not seen back yet */
	bool back_pending;
	int handback_ret;
	int ctrl_enec_ret;
	uint8_t ctrl_tirs;
} ho_res;

static struct k_work ho_work;

static uint8_t neg_errno(int ret)
{
	return (uint8_t)CLAMP(-ret, 0, UINT8_MAX);
}

/* Handoff report of ctrl_tgt.h, from the DEFTGTS kept by the I3C core and ho_res */
static void ho_report_fill(uint8_t *rep)
{
	const struct i3c_driver_data *common = bus->data;
	const struct i3c_ccc_deftgts *deftgts = common->deftgts;
	struct i3c_config_controller ctrl = {0};
	uint8_t handback = 0U;

	memset(rep, 0, CTRL_TGT_HO_REP_LEN);
	rep[0] = CTRL_TGT_STATUS_MAGIC0;
	rep[1] = CTRL_TGT_HO_REP_MAGIC2;

	if (deftgts != NULL) {
		rep[CTRL_TGT_HO_POS_DEFTGTS] = 1U;
		rep[CTRL_TGT_HO_POS_REFRESHED] = common->deftgts_refreshed ? 1U : 0U;
		rep[CTRL_TGT_HO_POS_COUNT] = deftgts->count;
		rep[CTRL_TGT_HO_POS_AC_DA] = deftgts->active_controller.addr;
		rep[CTRL_TGT_HO_POS_AC_BCR] = deftgts->active_controller.bcr;
		rep[CTRL_TGT_HO_POS_AC_DCR] = deftgts->active_controller.dcr;
		if (deftgts->count > 0U) {
			rep[CTRL_TGT_HO_POS_T0_DA] = deftgts->targets[0].addr;
			rep[CTRL_TGT_HO_POS_T0_BCR] = deftgts->targets[0].bcr;
			rep[CTRL_TGT_HO_POS_T0_DCR] = deftgts->targets[0].dcr;
			rep[CTRL_TGT_HO_POS_T0_SA] = deftgts->targets[0].static_addr;
		}
	}

	/* The driver hands the role back on the controller board CR: seen as the target role */
	(void)i3c_config_get(bus, I3C_CONFIG_CONTROLLER, &ctrl);

	K_SPINLOCK(&ho_res.lock) {
		if (ho_res.back_pending && ctrl.is_secondary) {
			ho_res.back_pending = false;
			ho_res.handback_ret = 0;
			ho_res.handbacks++;
			handback = ho_res.handbacks;
		}
		rep[CTRL_TGT_HO_POS_TAKEOVERS] = ho_res.takeovers;
		rep[CTRL_TGT_HO_POS_HANDBACKS] = ho_res.handbacks;
		rep[CTRL_TGT_HO_POS_CTRL_DA] = ho_res.ctrl_da;
		rep[CTRL_TGT_HO_POS_CTRL_BCR] = ho_res.ctrl_bcr;
		sys_put_be48(ho_res.ctrl_pid, &rep[CTRL_TGT_HO_POS_CTRL_PID]);
		rep[CTRL_TGT_HO_POS_WR_RET] = neg_errno(ho_res.wr_ret);
		rep[CTRL_TGT_HO_POS_RD_RET] = neg_errno(ho_res.rd_ret);
		rep[CTRL_TGT_HO_POS_RD_EQUAL] = ho_res.rd_equal ? 1U : 0U;
		rep[CTRL_TGT_HO_POS_HANDBACK] = neg_errno(ho_res.handback_ret);
		rep[CTRL_TGT_HO_POS_CTRL_ENEC] = neg_errno(ho_res.ctrl_enec_ret);
		rep[CTRL_TGT_HO_POS_CTRL_TIR] = ho_res.ctrl_tirs;
	}

	if (handback != 0U) {
		LOG_INF("handback %u: role back with the controller board", handback);
	}
}

/* TIR of the controller board while the target board has the role, in the driver IBI work queue */
static int ho_ctrl_ibi_cb(struct i3c_device_desc *target, struct i3c_ibi_payload *payload)
{
	ARG_UNUSED(target);
	ARG_UNUSED(payload);

	K_SPINLOCK(&ho_res.lock) {
		ho_res.ctrl_tirs++;
	}

	return 0;
}

/*
 * Controller role taken: find the controller board among the devices that the I3C core attached
 * from the DEFTGTS, enable its IBIs, write to it and read from it. The controller board then
 * raises a TIR and CR, and the driver hands the role back: the RI3C of a main master NACKs a
 * GETACCCR it did not request (as on R-Car U5L, not verified on RH850/U2C). Runs on cmd_q.
 */
static void ho_handler(struct k_work *work)
{
	static uint8_t txb[CTRL_TGT_HO_LEN];
	static uint8_t rxb[CTRL_TGT_HO_LEN];
	struct i3c_config_target own = {0};
	struct i3c_device_desc *ctrl = NULL;
	struct i3c_device_desc *desc;
	uint8_t round;
	bool equal = false;
	int enec_ret = -ENODEV;
	int wr_ret = -ENODEV;
	int rd_ret = -ENODEV;

	ARG_UNUSED(work);

	K_SPINLOCK(&ho_res.lock) {
		ho_res.takeovers++;
		round = ho_res.takeovers;
		ho_res.back_pending = true;
		ho_res.handback_ret = -EINPROGRESS;
		ho_res.ctrl_enec_ret = -EINPROGRESS;
		ho_res.ctrl_tirs = 0U;
	}

	/* The controller board enters the target role in its thread after GETACCCR */
	k_msleep(CTRL_TGT_HO_SETTLE_MS);

	(void)i3c_config_get(bus, I3C_CONFIG_TARGET, &own);
	I3C_BUS_FOR_EACH_I3CDEV(bus, desc) {
		if ((desc->dynamic_addr != 0U) && (desc->dynamic_addr != own.dynamic_addr)) {
			ctrl = desc;
			break;
		}
	}

	if (ctrl == NULL) {
		LOG_ERR("takeover %u: controller board not attached", round);
	}

	if (ctrl != NULL) {
		struct i3c_msg wr = {
			.buf = txb,
			.len = sizeof(txb),
			.flags = I3C_MSG_WRITE | I3C_MSG_STOP,
		};
		struct i3c_msg rd = {
			.buf = rxb,
			.len = sizeof(rxb),
			.flags = I3C_MSG_READ | I3C_MSG_STOP,
		};

		for (size_t i = 0U; i < sizeof(txb); i++) {
			txb[i] = ctrl_tgt_ho_tgt_byte(round, i);
		}
		memset(rxb, 0, sizeof(rxb));

		/* ENEC(INTR, CR): the controller board raises a TIR before its CR */
		ctrl->ibi_cb = ho_ctrl_ibi_cb;
		enec_ret = i3c_ibi_enable(ctrl);

		wr_ret = i3c_transfer(ctrl, &wr, 1U);
		k_msleep(CTRL_TGT_HO_SETTLE_MS);
		rd_ret = i3c_transfer(ctrl, &rd, 1U);
		if (rd_ret == -EIO) {
			/* The controller board loads its data after it NACKed a read */
			k_msleep(CTRL_TGT_HO_SETTLE_MS);
			rd_ret = i3c_transfer(ctrl, &rd, 1U);
		}
		if ((rd_ret == 0) && (rd.num_xfer == sizeof(rxb))) {
			equal = true;
			for (size_t i = 0U; i < sizeof(rxb); i++) {
				if (rxb[i] != ctrl_tgt_ho_ctrl_byte(i)) {
					equal = false;
				}
			}
		}
	}

	K_SPINLOCK(&ho_res.lock) {
		if (ctrl != NULL) {
			ho_res.ctrl_da = ctrl->dynamic_addr;
			ho_res.ctrl_bcr = ctrl->bcr;
			ho_res.ctrl_pid = ctrl->pid;
		}
		ho_res.ctrl_enec_ret = enec_ret;
		ho_res.wr_ret = wr_ret;
		ho_res.rd_ret = rd_ret;
		ho_res.rd_equal = equal;
	}

	LOG_INF("takeover %u: controller board 0x%02x, IBI enable %d, write %d, read %d (%s)",
		round, (ctrl != NULL) ? ctrl->dynamic_addr : 0U, enec_ret, wr_ret, rd_ret,
		equal ? "equal" : "differs");
}

/* Controller role taken, in the IBI work queue of the driver */
static int tgt_controller_handoff(struct i3c_target_config *config)
{
	ARG_UNUSED(config);

	(void)k_work_submit_to_queue(&cmd_q, &ho_work);

	return 0;
}
#endif /* CONFIG_CTRL_TGT_HANDOFF */

/* i3c_target_tx_write(), retried while it returns -EBUSY */
static int tx_load(uint8_t *buf, uint16_t len)
{
	int ret = -EBUSY;

	for (uint32_t i = 0U; (i < 10U) && (ret == -EBUSY); i++) {
		ret = i3c_target_tx_write(bus, buf, len, 0U);
		if (ret == -EBUSY) {
			k_msleep(1);
		}
	}

	return ret;
}

/*
 * Load the report asked by a command, in place of the memory that the driver asked for after
 * the command write. i3c_target_tx_write() takes the bus lock, so it runs from the work queue.
 */
static void reload_handler(struct k_work *work)
{
	uint8_t report[MAX(CTRL_TGT_STATUS_LEN, CTRL_TGT_HO_REP_LEN)];
	const atomic_val_t req = atomic_get(&load_req);
	uint16_t len = 0U;
	int ret;

	BUILD_ASSERT(CTRL_TGT_TX_LEN <= MAX(CTRL_TGT_STATUS_LEN, CTRL_TGT_HO_REP_LEN));

	ARG_UNUSED(work);

	if (req == LOAD_STATUS) {
		status_fill(report);
		len = CTRL_TGT_STATUS_LEN;
	}

	if (req == LOAD_STOPS) {
		report[0] = CTRL_TGT_STATUS_MAGIC0;
		report[1] = CTRL_TGT_STOPS_MAGIC1;
		report[CTRL_TGT_STOPS_POS] = (uint8_t)n_stop;
		len = CTRL_TGT_STOPS_LEN;
	}
#ifdef CONFIG_CTRL_TGT_HANDOFF
	if (req == LOAD_HANDOFF) {
		ho_report_fill(report);
		len = CTRL_TGT_HO_REP_LEN;
	}
#endif

	if (req == LOAD_TX_TWICE) {
		for (size_t i = 0U; i < CTRL_TGT_TX_LEN; i++) {
			report[i] = ctrl_tgt_tx_byte(i);
		}
		len = CTRL_TGT_TX_LEN;
	}

	ret = tx_load(report, len);
	if (ret < 0) {
		LOG_ERR("tx_write report %ld: %d", (long)req, ret);
		return;
	}
	n_status++;

	/* The data loaded above is not read yet: this call is expected to fail */
	if (req == LOAD_TX_TWICE) {
		for (size_t i = 0U; i < CTRL_TGT_TX_LEN; i++) {
			report[i] = (uint8_t)~ctrl_tgt_tx_byte(i);
		}
		ret = tx_load(report, len);
		tx_second_ret = (ret < 0) ? ret : 0;
		LOG_INF("second tx_write: %d", ret);
	}
}

/* Raise an IBI and count it; *ms is the time i3c_ibi_raise() took */
static int ibi_raise(uint8_t type, uint8_t *payload, uint8_t len, uint32_t *ms)
{
	struct i3c_ibi req = {
		.ibi_type = (enum i3c_ibi_type)type,
		.payload = payload,
		.payload_len = len,
	};
	int64_t start = k_uptime_get();
	int ret;

	ret = i3c_ibi_raise(bus, &req);
	*ms = (uint32_t)k_uptime_delta(&start);

	n_ibi_raised++;
	if (ret == 0) {
		n_ibi_ok++;
	}
	ibi_last_ret = ret;

	return ret;
}

static void ibi_handler(struct k_work *work)
{
	const uint8_t seq = ibi_cmd[CTRL_TGT_CMD_POS_SEQ];
	const uint8_t type = ibi_cmd[CTRL_TGT_CMD_POS_TYPE];
	const uint8_t len = ibi_cmd[CTRL_TGT_CMD_POS_LEN];
	const uint8_t delay_ms = ibi_cmd[CTRL_TGT_CMD_POS_DELAY_MS];
	const bool null_payload =
		((ibi_cmd[CTRL_TGT_CMD_POS_FLAGS] & CTRL_TGT_IBI_FLAG_NULL) != 0U);
	uint32_t ms = 0U;
	int ret;

	ARG_UNUSED(work);

	for (size_t i = 0U; i < len; i++) {
		ibi_payload[i] = ctrl_tgt_ibi_byte(seq, i);
	}

	if (delay_ms > 0U) {
		k_msleep(delay_ms);
	}

	ret = ibi_raise(type, null_payload ? NULL : ibi_payload, len, &ms);

	K_SPINLOCK(&ibi_res.lock) {
		ibi_res.ret = ret;
		ibi_res.ms = ms;
		ibi_res.done = true;
	}

	(void)atomic_set(&ibi_busy, 0);

	LOG_INF("IBI %u: type %u, %u bytes%s: %d after %u ms", seq, type, len,
		null_payload ? " (NULL)" : "", ret, ms);
}

/* Command [CTRL_TGT_CMD_OFF, id, ...] of len bytes, in the context of the driver callback */
static void cmd_received(const uint8_t *cmd, uint32_t len)
{
	n_cmd++;

	switch (cmd[CTRL_TGT_CMD_POS_ID]) {
	case CTRL_TGT_CMD_STATUS:
		(void)atomic_set(&load_req, LOAD_STATUS);
		(void)k_work_submit(&reload_work);
		break;
	case CTRL_TGT_CMD_TX_TWICE:
		(void)atomic_set(&load_req, LOAD_TX_TWICE);
		(void)k_work_submit(&reload_work);
		break;
	case CTRL_TGT_CMD_STOPS:
		(void)atomic_set(&load_req, LOAD_STOPS);
		(void)k_work_submit(&reload_work);
		break;
#ifdef CONFIG_CTRL_TGT_HANDOFF
	case CTRL_TGT_CMD_HANDOFF:
		(void)atomic_set(&load_req, LOAD_HANDOFF);
		(void)k_work_submit(&reload_work);
		break;
#endif
	case CTRL_TGT_CMD_IBI:
		if (len < CTRL_TGT_CMD_IBI_LEN) {
			LOG_ERR("IBI command of %u bytes", len);
			break;
		}

		if (atomic_set(&ibi_busy, 1) != 0) {
			LOG_ERR("IBI command %u ignored: an IBI is being raised",
				cmd[CTRL_TGT_CMD_POS_SEQ]);
			break;
		}

		memcpy(ibi_cmd, cmd, CTRL_TGT_CMD_IBI_LEN);
		K_SPINLOCK(&ibi_res.lock) {
			ibi_res.seq = cmd[CTRL_TGT_CMD_POS_SEQ];
			ibi_res.done = false;
		}
		(void)k_work_submit_to_queue(&cmd_q, &ibi_work);
		break;
	default:
		LOG_ERR("unknown command 0x%02x", cmd[CTRL_TGT_CMD_POS_ID]);
		break;
	}
}

static void tgt_buf_write_received(struct i3c_target_config *config, uint8_t *ptr, uint32_t len)
{
	uint8_t off;
	size_t n;

	ARG_UNUSED(config);

	/* The status command is the shortest one */
	if ((len >= CTRL_TGT_CMD_STATUS_LEN) && (ptr[0] == CTRL_TGT_CMD_OFF)) {
		cmd_received(ptr, len);
		return;
	}

	last_rx_len = len;
	n_rx++;

	if (len == 0U) {
		return;
	}

	off = ptr[0];
	n = MIN((size_t)len - 1U, (size_t)CTRL_TGT_MEM_SIZE - off);
	memcpy(&mem[off], &ptr[1], n);
	cur_off = off;
}

static int tgt_buf_read_requested(struct i3c_target_config *config, uint8_t **ptr, uint32_t *len,
				  uint8_t *hdr_mode)
{
	uint8_t off = cur_off;

	ARG_UNUSED(config);

	n_tx_req++;
	*len = CTRL_TGT_MEM_SIZE - off;
	*ptr = &mem[off];
	*hdr_mode = 0U;

	return 0;
}

static int tgt_stop(struct i3c_target_config *config)
{
	ARG_UNUSED(config);

	n_stop++;

	return 0;
}

static const struct i3c_target_callbacks tgt_cb = {
	.buf_write_received_cb = tgt_buf_write_received,
	.buf_read_requested_cb = tgt_buf_read_requested,
	.stop_cb = tgt_stop,
#ifdef CONFIG_CTRL_TGT_HANDOFF
	.controller_handoff_cb = tgt_controller_handoff,
#endif
};

static struct i3c_target_config tgt_cfg = {
	.callbacks = &tgt_cb,
};

static int cmd_state(const struct shell *sh, size_t argc, char **argv)
{
	struct i3c_config_target cfg = {0};
	uint8_t seq;
	bool done;
	int raise_ret;
	uint32_t ms;
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	K_SPINLOCK(&ibi_res.lock) {
		seq = ibi_res.seq;
		done = ibi_res.done;
		raise_ret = ibi_res.ret;
		ms = ibi_res.ms;
	}

	ret = i3c_config_get(bus, I3C_CONFIG_TARGET, &cfg);
	shell_print(sh, "config_get %d: DA 0x%02x SA 0x%02x BCR 0x%02x DCR 0x%02x", ret,
		    cfg.dynamic_addr, cfg.static_addr, cfg.bcr, cfg.dcr);
	shell_print(sh, "rx %u (last len %u), tx requests %u, stop %u, offset 0x%02x", n_rx,
		    last_rx_len, n_tx_req, n_stop, cur_off);
	shell_print(sh, "commands %u, report loads %u", n_cmd, n_status);
	shell_print(sh, "IBI raised %u, ok %u, last ret %d; command %u done %u: %d after %u ms",
		    n_ibi_raised, n_ibi_ok, ibi_last_ret, seq, done ? 1U : 0U, raise_ret, ms);

	return 0;
}

static int cmd_dump(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t off = 0U;
	uint32_t len = 16U;

	if (argc > 1) {
		off = MIN(strtoul(argv[1], NULL, 16), CTRL_TGT_MEM_SIZE - 1U);
	}
	if (argc > 2) {
		len = MIN(strtoul(argv[2], NULL, 0), CTRL_TGT_MEM_SIZE - off);
	}

	shell_hexdump(sh, &mem[off], len);

	return 0;
}

static int cmd_ibi(const struct shell *sh, size_t argc, char **argv)
{
	const uint32_t len = (uint32_t)strtoul(argv[1], NULL, 0);
	uint32_t type = I3C_IBI_TARGET_INTR;
	uint32_t ms = 0U;
	int ret;

	if (argc > 2) {
		type = (uint32_t)strtoul(argv[2], NULL, 0);
	}

	if ((len > UINT8_MAX) || (type > UINT8_MAX)) {
		shell_error(sh, "len and type must be below 256");
		return -EINVAL;
	}

	if (atomic_set(&ibi_busy, 1) != 0) {
		shell_error(sh, "an IBI is being raised");
		return -EBUSY;
	}

	for (size_t i = 0U; i < len; i++) {
		ibi_payload[i] = ctrl_tgt_ibi_byte(0U, i);
	}

	ret = ibi_raise((uint8_t)type, ibi_payload, (uint8_t)len, &ms);
	(void)atomic_set(&ibi_busy, 0);

	shell_print(sh, "IBI type %u, %u bytes: %d after %u ms", type, len, ret, ms);

	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_i3ctgt,
	SHELL_CMD_ARG(state, NULL, "Target state and counters", cmd_state, 1, 0),
	SHELL_CMD_ARG(dump, NULL, "[<off hex> [<len>]]: dump target memory", cmd_dump, 1, 2),
	SHELL_CMD_ARG(ibi, NULL, "<len> [<type>]: raise an IBI, payload of command 0", cmd_ibi,
		      2, 1),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(i3ctgt, &sub_i3ctgt, "I3C controller-target test, target side", NULL);

int main(void)
{
	static K_THREAD_STACK_DEFINE(cmd_stack, CMD_STACK_SIZE);
	const struct k_work_queue_config cmd_q_cfg = {
		.name = "ctrl_tgt_cmd",
	};
	int ret;

	if (!device_is_ready(bus)) {
		LOG_ERR("%s not ready", bus->name);
		return -ENODEV;
	}

	for (size_t i = 0U; i < CTRL_TGT_MEM_SIZE; i++) {
		mem[i] = ctrl_tgt_init_byte(i);
	}

	k_work_init(&reload_work, reload_handler);
	k_work_init(&ibi_work, ibi_handler);
#ifdef CONFIG_CTRL_TGT_HANDOFF
	k_work_init(&ho_work, ho_handler);
#endif
	k_work_queue_start(&cmd_q, cmd_stack, K_THREAD_STACK_SIZEOF(cmd_stack), CMD_PRIORITY,
			   &cmd_q_cfg);

	ret = i3c_target_register(bus, &tgt_cfg);
	if (ret != 0) {
		LOG_ERR("target_register: %d", ret);
		return ret;
	}

	LOG_INF("I3C controller-target test: target ready on %s", bus->name);

	return 0;
}
