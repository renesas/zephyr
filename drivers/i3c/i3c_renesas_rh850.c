/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT renesas_rh850_ri3c_i3c

#include <stdint.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/i3c.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/dt-bindings/i2c/i2c.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "r_i3c.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(i3c_renesas_rh850, CONFIG_I3C_LOG_LEVEL);

/*
 * Bus condition detection times in ps. The minimums are those of the r_i3c configurator:
 * bus free 38.4 ns, bus available 1 us, bus idle 1000 us, and free <= available <= idle.
 */
#define I3C_RH850_BUS_FREE_PURE_PS  38400ULL      /* t_CAS min */
#define I3C_RH850_BUS_FREE_MIXED_PS 1300000ULL    /* t_BUF min of I2C Fast-mode */
#define I3C_RH850_BUS_AVAILABLE_PS  1000000ULL    /* t_AVAL min */
#define I3C_RH850_BUS_IDLE_PS       1000000000ULL

BUILD_ASSERT(I3C_RH850_BUS_IDLE_PS >= MAX(I3C_RH850_BUS_AVAILABLE_PS,
					     I3C_RH850_BUS_FREE_MIXED_PS),
	     "bus idle time below bus available time");

/*
 * RI3C TCLK, CLKC_SBUS_I3C (RH850/U2C HWM Table 21.4). The push-pull limits below are derived
 * for this rate.
 */
#define I3C_RH850_TCLK_HZ 200000000U

/* Open-drain SCL limits of the r_i3c configurator */
#define I3C_RH850_SCL_HIGH_MIN_NS    24U
#define I3C_RH850_SCL_OD_LOW_MIN_NS  200U
#define I3C_RH850_SCL_OD_EDGE_MAX_NS 300U /* open-drain rise and fall times */
/* Tolerance on the high period and on the SCL rate, in percent */
#define I3C_RH850_SCL_TOLERANCE_PCT  10U

/* SCL rise and fall times taken out of the low period (r_i3c configurator default) */
#define I3C_RH850_SCL_OD_RISE_NS 0U
#define I3C_RH850_SCL_OD_FALL_NS 0U

BUILD_ASSERT((I3C_RH850_SCL_OD_RISE_NS <= I3C_RH850_SCL_OD_EDGE_MAX_NS) &&
		     (I3C_RH850_SCL_OD_FALL_NS <= I3C_RH850_SCL_OD_EDGE_MAX_NS),
	     "open-drain rise or fall time too large");

/* 12 MHz takes the shortest period, 18 TCLK cycles: 11.11 MHz, within the 10 % tolerance */
#define I3C_RH850_SCL_I3C_DEFAULT_HZ 12000000U
#define I3C_RH850_SCL_I2C_DEFAULT_HZ 400000U
#define I3C_RH850_SCL_I3C_MAX_HZ     12500000U
#define I3C_RH850_SCL_I2C_MAX_HZ     400000U

/* High part of the open-drain SCL period, in percent */
#define I3C_RH850_SCL_OD_HIGH_PCT 40U

/*
 * tCAS has no setting of its own: the RI3C holds a START for the open-drain high period
 * (STDBR.SBRHO). RH850/U2C HWM 21.4.3.3 (3) describes it for I2C mode, and I3C mode does the
 * same. It is shortest at the highest I2C rate and covers every tcas_ps that
 * i3c_rh850_ctrl_config_check() accepts.
 */
BUILD_ASSERT(((uint64_t)NSEC_PER_SEC * 1000U * I3C_RH850_SCL_OD_HIGH_PCT / 100U /
	      I3C_RH850_SCL_I2C_MAX_HZ) >= I3C_BUS_TCAS_MAX_PS,
	     "START hold time below the largest tCAS");

/* SBRHP, SBRLP, SBRHO and SBRLO must be greater than 08H (RH850/U2C HWM Table 21.27 Note 6) */
#define I3C_RH850_SCL_COUNT_MIN 9U

/*
 * Push-pull SCL period in TCLK cycles, the nearest to the requested rate, but not below the
 * shortest one. The high and low counts are at least I3C_RH850_SCL_COUNT_MIN and at most 63
 * (SBRHP and SBRLP width).
 */
#define I3C_RH850_SCL_PP_PERIOD_MIN (2U * I3C_RH850_SCL_COUNT_MIN)
#define I3C_RH850_SCL_PP_PERIOD_MAX 126U
#define I3C_RH850_SCL_PP_PERIOD(hz)                                                              \
	MAX(DIV_ROUND_CLOSEST(I3C_RH850_TCLK_HZ, (hz)), I3C_RH850_SCL_PP_PERIOD_MIN)

/*
 * Push-pull SCL high count on a mixed fast or limited bus: the smallest one, 45 ns at 200 MHz,
 * within the 32 to 45 ns that t_DIG_H_MIXED allows, so that the I2C spike filters hide the I3C
 * clock (RH850/U2C HWM 21.4.6.2: below 50 ns).
 */
#define I3C_RH850_SCL_PP_HIGH_MIXED I3C_RH850_SCL_COUNT_MIN

/* Actual push-pull rate TCLK / period within the tolerance of the requested rate */
#define I3C_RH850_SCL_PP_IN_TOLERANCE(hz)                                                        \
	(IN_RANGE((uint64_t)I3C_RH850_TCLK_HZ * 100U,                                            \
		   (uint64_t)I3C_RH850_SCL_PP_PERIOD(hz) * (hz) *                                \
			   (100U - I3C_RH850_SCL_TOLERANCE_PCT),                                 \
		   (uint64_t)I3C_RH850_SCL_PP_PERIOD(hz) * (hz) *                                \
			   (100U + I3C_RH850_SCL_TOLERANCE_PCT)))

#define I3C_RH850_SCL_PP_VALID(hz)                                                               \
	(((hz) <= I3C_RH850_SCL_I3C_MAX_HZ) &&                                                   \
	 IN_RANGE(I3C_RH850_SCL_PP_PERIOD(hz), I3C_RH850_SCL_PP_PERIOD_MIN,                      \
		  I3C_RH850_SCL_PP_PERIOD_MAX) &&                                                \
	 I3C_RH850_SCL_PP_IN_TOLERANCE(hz))

/* Device address table entries */
#define I3C_RH850_DAT_NUM 8U

/*
 * Time allowed for one HAL operation to complete: commands and address assignment; for a
 * private transfer, added to the time of its data phase.
 */
#define I3C_RH850_OP_TIMEOUT_MS 1000U
#define I3C_RH850_OP_TIMEOUT    K_MSEC(I3C_RH850_OP_TIMEOUT_MS)

/* SCL cycles per data byte on the bus: 8 data bits and the T-bit or ACK */
#define I3C_RH850_SCL_PER_BYTE 9U

/* Longest data phase of one command (XFER_LENGTH of the command descriptor) */
#define I3C_RH850_XFER_LEN_MAX I3C_RH850_FIELD_MAX(I3C_CMD_DESC_XFER_LENGTH_Msk)

#define I3C_RH850_FIELD_MAX(mask) FIELD_GET(mask, mask)

/* Time before read data that HAL refused during a private read is loaded again */
#define I3C_RH850_TGT_TX_RETRY K_MSEC(1)

/* Smallest MRL and MWL in the target role, as in the binding */
#define I3C_RH850_TGT_LEN_MIN 8U

/* DEFTGTS data: count byte, active controller and count targets, 4 bytes each */
#define I3C_RH850_DEFTGTS_LEN(count)                                                             \
	(sizeof(struct i3c_ccc_deftgts) + ((count) * sizeof(struct i3c_ccc_deftgts_target)))

/*
 * Smallest receive buffer in the target role. CCC data lands in the same buffer as private
 * writes; DEFTGTS is the longest, with one target per DAT entry.
 */
#define I3C_RH850_TGT_RX_MIN I3C_RH850_DEFTGTS_LEN(I3C_RH850_DAT_NUM)

struct i3c_rh850_config {
	/* Must be first */
	struct i3c_driver_config common;
	const struct pinctrl_dev_config *pcfg;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	void (*irq_config_func)(void);
	const i3c_api_t *fsp_api;
#ifdef CONFIG_I3C_CONTROLLER
	/* Merged write messages are copied here and sent as one command, under bus_lock */
	uint8_t *concat_buf;
	uint32_t concat_buf_size;
#endif
};

struct i3c_rh850_data {
	/* Must be first */
	struct i3c_driver_data common;
	struct k_mutex bus_lock;
	/* Given by the HAL callback when an operation completes */
	struct k_sem complete;
	i3c_event_t event;
	uint32_t event_status;
	uint32_t transfer_size;
	/* RI3C reference clock (TCLK) rate in Hz */
	uint32_t tclk_rate;
	i3c_instance_ctrl_t fsp_ctrl;
	i3c_cfg_t fsp_cfg;
	i3c_extended_cfg_t fsp_ext;
	i3c_device_cfg_t fsp_dev_cfg;
	/* RI3C is open and enabled */
	bool started;
	/*
	 * Started in the target role: the controller dynamic address is not written when the role
	 * is taken with GETACCMST, which already switches the RI3C to the controller role. With
	 * that address valid the RI3C refuses an IBI in the target role (NOT_SUPPORTED); HAL
	 * invalidates it when the role is given.
	 */
	bool started_as_target;
	/* SCL timeout or internal error reported, RI3C not restarted since */
	bool restart_pending;
#ifdef CONFIG_I3C_CONTROLLER
	/*
	 * Copy of the device address table. HAL cannot read the table back and resets it in
	 * fsp_api->open(), so the entries are written again from here. Bit n of dat_used is set
	 * when dat[n] is in use. Descriptors keep their entry as index + 1 in controller_priv.
	 */
	i3c_device_table_cfg_t dat[I3C_RH850_DAT_NUM];
	uint8_t dat_used;
	/* Bit n: the target of entry n was allowed to request the controller role (ENEC CR) */
	uint8_t cr_enabled;
	/* PID, BCR and DCR of each target in the order ENTDAA assigned them */
	i3c_slave_info_t daa[I3C_RH850_DAT_NUM];
	uint8_t daa_count;
	/* Entry + 1 that the target being attached by DAA has to take, 0 outside of it */
	uint8_t daa_entry;
	/*
	 * The push-pull clock cannot be what the I2C devices on the bus need, so I3C traffic and
	 * the requests of the targets are refused
	 */
	bool pp_blocked;
#endif
#ifdef CONFIG_I3C_USE_IBI
	uint8_t ibi_buf[CONFIG_I3C_IBI_MAX_PAYLOAD_SIZE];
#endif
#ifdef CONFIG_I3C_TARGET
	/*
	 * Guards writes of config_target against i3c_config_get(), which the target callbacks
	 * may call from the HAL callback
	 */
	struct k_spinlock cfg_lock;
	struct i3c_config_target config_target;
	struct i3c_target_config *target_config;
	/* Receive buffer for private writes and CCC data, at least I3C_RH850_TGT_RX_MIN bytes */
	uint8_t *rx_buf;
	uint16_t rx_buf_len;
	/*
	 * Guards the HAL write buffer, tx_buf and ibi_busy, used from threads and from the HAL
	 * callback
	 */
	struct k_spinlock tx_lock;
	/*
	 * Read data of the target role, 4-byte aligned copies of tx_buf_len bytes. HAL sends
	 * from tx_buf[tx_buf_cur] until the read ends, so new data goes into the other buffer.
	 */
	uint8_t *tx_buf[2];
	uint16_t tx_buf_len;
	uint8_t tx_buf_cur;
	/* Bytes given to HAL from tx_buf[tx_buf_cur], 0 if no data is loaded */
	uint16_t tx_len;
	/*
	 * An IBI is queued. HAL then refuses fsp_api->read(), and with controller support also
	 * fsp_api->write(), so the receive buffer and the read data refused meanwhile are set up
	 * when the IBI ends. A target-only build loads the read data right away.
	 */
	bool ibi_busy;
	bool rx_arm_pending;
	/*
	 * Bytes in the other tx_buf that are not loaded yet, because HAL refused them, 0 if none.
	 * They are loaded when the IBI or the private read in progress ends, or by tx_retry if no
	 * such event follows.
	 */
	uint16_t tx_pending_len;
	struct k_work_delayable tx_retry;
	/* Data from i3c_target_tx_write() is loaded and the controller has not read all of it */
	bool tx_unread;
	/* A private transfer ended with a repeated START, stop_cb is not called for it yet */
	bool stop_pending;
#ifdef CONFIG_I3C_CONTROLLER
	/* Last DEFTGTS received, common.deftgts points here */
	uint8_t deftgts_buf[I3C_RH850_TGT_RX_MIN];
#endif
#endif
};

/* HAL interrupt handlers */
void i3c_resp_isr(void);
void i3c_rx_isr(void);
void i3c_tx_isr(void);
void i3c_rcv_isr(void);
void i3c_ibi_isr(void);
void i3c_eei_isr(void);

#if defined(CONFIG_I3C_CONTROLLER) && defined(CONFIG_I3C_USE_IBI)
/*
 * IBI accepted by the RI3C, in ISR context. HAL clears its IBI buffer descriptor before the
 * callback, so the buffer is armed again for the next IBI. A payload longer than the buffer has
 * been cut by HAL (IBI_READ_BUFFER_FULL) and is passed on truncated.
 */
static void i3c_rh850_ibi_complete(const struct device *dev,
				     i3c_callback_args_t const *const args)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	struct i3c_device_desc *desc;
	fsp_err_t err;
	int ret = 0;

	if (args->event_status != 0U) {
		LOG_WRN("%s: IBI from 0x%02x failed: status 0x%x", dev->name, args->ibi_address,
			args->event_status);
	} else if (args->ibi_type == I3C_IBI_TYPE_HOT_JOIN) {
		/* Hot-Join requests are NACKed (hot_join_acknowledge = 0) */
		LOG_DBG("%s: Hot-Join request", dev->name);
	} else {
		desc = i3c_dev_list_i3c_addr_find(dev, args->ibi_address);
		if (desc == NULL) {
			LOG_WRN("%s: IBI from unknown address 0x%02x", dev->name,
				args->ibi_address);
		} else if (args->ibi_type == I3C_IBI_TYPE_INTERRUPT) {
			ret = i3c_ibi_work_enqueue_target_irq(desc, data->ibi_buf,
							      MIN(args->transfer_size,
								  sizeof(data->ibi_buf)));
		} else {
			ret = i3c_ibi_work_enqueue_controller_request(desc);
		}

		if (ret != 0) {
			LOG_ERR("%s: IBI from 0x%02x dropped: %d", dev->name, args->ibi_address,
				ret);
		}
	}

	err = config->fsp_api->ibiRead(&data->fsp_ctrl, data->ibi_buf, sizeof(data->ibi_buf));
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: IBI buffer setup failed: %d", dev->name, err);
	}
}
#endif

static void i3c_rh850_controller_event(const struct device *dev,
					 i3c_callback_args_t const *const args)
{
	struct i3c_rh850_data *data = dev->data;

	switch (args->event) {
	case I3C_EVENT_ADDRESS_ASSIGNMENT_COMPLETE:
	case I3C_EVENT_COMMAND_COMPLETE:
	case I3C_EVENT_WRITE_COMPLETE:
	case I3C_EVENT_READ_COMPLETE:
		data->event = args->event;
		data->event_status = args->event_status;
		data->transfer_size = args->transfer_size;
		k_sem_give(&data->complete);
		break;
	case I3C_EVENT_TIMEOUT_DETECTED:
	case I3C_EVENT_INTERNAL_ERROR:
		/*
		 * i3c_eei_isr() sets neither the status nor the size. The RI3C is restarted by
		 * the operation waiting for it, or before the next one if none is waiting.
		 */
		data->event = args->event;
		data->event_status = I3C_EVENT_STATUS_SUCCESS;
		data->transfer_size = 0U;
		data->restart_pending = true;
		k_sem_give(&data->complete);
		break;
#ifdef CONFIG_I3C_CONTROLLER
	case I3C_EVENT_ENTDAA_ADDRESS_PHASE:
		/* Matched in i3c_rh850_daa_round(), which may allocate a descriptor */
		if (data->daa_count < ARRAY_SIZE(data->daa)) {
			data->daa[data->daa_count] = *args->p_slave_info;
			data->daa_count++;
		}
		break;
#ifdef CONFIG_I3C_USE_IBI
	case I3C_EVENT_IBI_READ_COMPLETE:
		i3c_rh850_ibi_complete(dev, args);
		break;
	case I3C_EVENT_IBI_READ_BUFFER_FULL:
		/* The buffer is not replaced, so HAL drops the rest of the payload. */
		LOG_WRN("%s: IBI payload longer than %u bytes", dev->name,
			(uint32_t)sizeof(data->ibi_buf));
		break;
#endif
#endif
	default:
		LOG_DBG("%s: unhandled controller event %d", dev->name, args->event);
		break;
	}
}

#ifdef CONFIG_I3C_TARGET
/*
 * Give HAL the receive buffer for the next private write or CCC. HAL drops the buffer at the
 * end of each private write and address assignment, and after a CCC that carried data.
 */
static fsp_err_t i3c_rh850_target_rx_arm(const struct device *dev)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	fsp_err_t err;

	err = config->fsp_api->read(&data->fsp_ctrl, data->rx_buf, data->rx_buf_len, false);
	if ((err == FSP_ERR_IN_USE) && data->ibi_busy) {
		data->rx_arm_pending = true;
	} else if (err != FSP_SUCCESS) {
		LOG_ERR("%s: receive buffer setup failed: %d", dev->name, err);
	}

	return err;
}

/*
 * Hand the len bytes of the other tx_buf to HAL as the data of the next private read. The FIFO
 * is flushed first, which drops earlier data. HAL refuses the data while the controller reads, and
 * with controller support while an IBI is queued; it then stays pending, during a read only if
 * keep is set. Caller holds tx_lock.
 */
static fsp_err_t i3c_rh850_target_tx_start(const struct device *dev, uint32_t len, bool keep)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	const uint8_t next = data->tx_buf_cur ^ 1U;
	const uint8_t *buf = data->tx_buf[next];
	fsp_err_t err;

	err = config->fsp_api->write(&data->fsp_ctrl, buf, len, false);
	/*
	 * The write flushes the FIFO before refilling it. When the previous data was still
	 * being loaded from the transmit interrupt, the flush raises a transmit request that
	 * stays pending in the interrupt controller after HAL refilled the FIFO, and the transmit
	 * ISR would then write a word into the full FIFO (internal error). Drop that request; the
	 * next one is raised once the FIFO drains below the threshold.
	 */
	if (err == FSP_SUCCESS) {
		R_BSP_IrqStatusClear(data->fsp_ext.tx_irq);
		data->tx_buf_cur = next;
		data->tx_len = (uint16_t)len;
	}
	data->tx_pending_len =
		((err == FSP_ERR_IN_USE) && (data->ibi_busy || keep)) ? (uint16_t)len : 0U;
	if ((data->tx_pending_len != 0U) && !data->ibi_busy) {
		(void)k_work_schedule(&data->tx_retry, I3C_RH850_TGT_TX_RETRY);
	}

	return err;
}

/*
 * Load the pending data, if any. Returns true if it is loaded now or still pending. If it cannot be
 * loaded it is dropped.
 */
static bool i3c_rh850_target_tx_pending_load(const struct device *dev)
{
	struct i3c_rh850_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->tx_lock);
	const uint32_t len = data->tx_pending_len;
	fsp_err_t err;
	bool ok;

	if (len == 0U) {
		k_spin_unlock(&data->tx_lock, key);
		return false;
	}

	err = i3c_rh850_target_tx_start(dev, len, true);
	ok = (err == FSP_SUCCESS) || (data->tx_pending_len != 0U);
	if (!ok) {
		data->tx_unread = false;
	}
	k_spin_unlock(&data->tx_lock, key);

	if (!ok) {
		LOG_ERR("%s: loading %u bytes failed: %d", dev->name, len, err);
	}

	return ok;
}

/* Runs in a thread, so that it does not interrupt the interrupt handlers of HAL. */
static void i3c_rh850_target_tx_retry(struct k_work *work)
{
	struct i3c_rh850_data *data = CONTAINER_OF(k_work_delayable_from_work(work),
						     struct i3c_rh850_data, tx_retry);
	const struct device *dev = data->fsp_cfg.p_context;

	if (data->tx_pending_len == 0U) {
		return;
	}

	if (k_mutex_lock(&data->bus_lock, K_NO_WAIT) != 0) {
		(void)k_work_schedule(&data->tx_retry, I3C_RH850_TGT_TX_RETRY);
		return;
	}

	if (data->started && data->common.ctrl_config.is_secondary) {
		(void)i3c_rh850_target_tx_pending_load(dev);
	}

	k_mutex_unlock(&data->bus_lock);
}

/* Forget the data not loaded yet and that the loaded data is unread. */
static void i3c_rh850_target_tx_drop(struct i3c_rh850_data *data)
{
	k_spinlock_key_t key = k_spin_lock(&data->tx_lock);

	data->tx_pending_len = 0U;
	data->tx_unread = false;
	k_spin_unlock(&data->tx_lock, key);
}

/*
 * Load the data returned by the next private read. It is copied, so buf may be reused on
 * return; bytes beyond tx_buf_len (maximum-read) are cut. app: the data comes from
 * i3c_target_tx_write().
 */
static fsp_err_t i3c_rh850_target_tx_load(const struct device *dev, const uint8_t *buf,
					    uint32_t len, bool app)
{
	struct i3c_rh850_data *data = dev->data;
	const uint32_t n = MIN(len, data->tx_buf_len);
	k_spinlock_key_t key;
	fsp_err_t err;

	if (n < len) {
		LOG_DBG("%s: read data of %u bytes cut to %u", dev->name, len, n);
	}

	key = k_spin_lock(&data->tx_lock);
	if (app && (data->tx_pending_len != 0U) && !data->ibi_busy) {
		/* The other buffer holds the data of the next read */
		k_spin_unlock(&data->tx_lock, key);
		return FSP_ERR_IN_USE;
	}

	memcpy(data->tx_buf[data->tx_buf_cur ^ 1U], buf, n);

	/* i3c_target_tx_write() returns an error, so its data is not kept during a read */
	err = i3c_rh850_target_tx_start(dev, n, !app);
	if (err == FSP_SUCCESS) {
		data->tx_unread = app;
	}
	k_spin_unlock(&data->tx_lock, key);

	return err;
}

/* Ask the registered target for the data of the next private read and load it. */
static void i3c_rh850_target_tx_request(const struct device *dev)
{
	struct i3c_rh850_data *data = dev->data;
	struct i3c_target_config *tcfg = data->target_config;
	const struct i3c_target_callbacks *cb = (tcfg != NULL) ? tcfg->callbacks : NULL;
	uint8_t *buf = NULL;
	uint32_t len = 0U;
	uint8_t hdr_mode = 0U;
	fsp_err_t err;

	if ((cb == NULL) || (cb->buf_read_requested_cb == NULL)) {
		return;
	}

	if (cb->buf_read_requested_cb(tcfg, &buf, &len, &hdr_mode) != 0) {
		return;
	}

	if ((buf == NULL) || (len == 0U) || (hdr_mode != 0U)) {
		LOG_ERR("%s: invalid read data: %u bytes, HDR mode 0x%x", dev->name, len,
			hdr_mode);
		return;
	}

	err = i3c_rh850_target_tx_load(dev, buf, len, false);
	if (err == FSP_ERR_IN_USE) {
		/* Pending: a private read has started or an IBI is queued */
		LOG_DBG("%s: %u bytes of read data not loaded yet", dev->name, len);
	} else if (err != FSP_SUCCESS) {
		LOG_ERR("%s: loading %u bytes failed: %d", dev->name, len, err);
	}
}

/*
 * The controller wrote transfer_size bytes into rx_buf. restart and stop: see
 * i3c_rh850_target_stop_detect().
 */
static void i3c_rh850_target_rx_done(const struct device *dev,
				       i3c_callback_args_t const *const args, bool restart,
				       bool stop)
{
	struct i3c_rh850_data *data = dev->data;
	struct i3c_target_config *tcfg = data->target_config;
	const struct i3c_target_callbacks *cb = (tcfg != NULL) ? tcfg->callbacks : NULL;
	/* Bytes beyond the buffer were dropped by HAL (READ_BUFFER_FULL) */
	const uint32_t len = MIN(args->transfer_size, data->rx_buf_len);

	if (args->event_status != I3C_EVENT_STATUS_SUCCESS) {
		LOG_ERR("%s: private write failed: status 0x%x", dev->name, args->event_status);
	} else if ((cb != NULL) && (cb->buf_write_received_cb != NULL) && (len > 0U)) {
		cb->buf_write_received_cb(tcfg, data->rx_buf, len);
	} else {
		LOG_DBG("%s: %u bytes received, not delivered", dev->name, len);
	}

	data->stop_pending = !stop;
	if (stop && (cb != NULL) && (cb->stop_cb != NULL)) {
		(void)cb->stop_cb(tcfg);
	}

	(void)i3c_rh850_target_rx_arm(dev);
	/*
	 * Data from i3c_target_tx_write() stays loaded until the controller has read it. Data
	 * from buf_read_requested_cb may change with this write, so it is requested only after a
	 * NACKed read, see i3c_rh850_target_tx_done(): the FIFO is empty now, and a read after a
	 * repeated START is NACKed instead of returning data from before the write. Data is still
	 * loaded only if the controller did not repeat a NACKed read. Replace it, but not after a
	 * repeated START: the flush would corrupt a read that is starting.
	 */
	if (!data->tx_unread) {
		i3c_rh850_target_tx_drop(data);
		if (!restart && (data->tx_len != 0U)) {
			i3c_rh850_target_tx_request(dev);
		}
	}
}

/*
 * The controller read the first sent bytes of the i3c_target_tx_write() data: load the rest again.
 * Returns false if there is none or if it cannot be loaded.
 */
static bool i3c_rh850_target_tx_rest_load(const struct device *dev, uint32_t sent)
{
	struct i3c_rh850_data *data = dev->data;
	const uint8_t *cur = data->tx_buf[data->tx_buf_cur];
	k_spinlock_key_t key;

	if (sent >= data->tx_len) {
		return false;
	}

	key = k_spin_lock(&data->tx_lock);
	data->tx_pending_len = (uint16_t)(data->tx_len - sent);
	memcpy(data->tx_buf[data->tx_buf_cur ^ 1U], &cur[sent], data->tx_pending_len);
	k_spin_unlock(&data->tx_lock, key);

	return i3c_rh850_target_tx_pending_load(dev);
}

/*
 * Empty the transmit FIFO after a private read, so that the next one is NACKed. HAL flushes it
 * only after a read that ended early or failed. Data left after a complete read would be sent by
 * the next one, without an error at the controller.
 */
static void i3c_rh850_target_tx_flush(struct i3c_rh850_data *data)
{
	data->fsp_ctrl.p_reg->RSTCTL = R_RI3C0_RSTCTL_TDBRST_Msk;
	/* Cleared by the RI3C when the flush is done */
	FSP_HARDWARE_REGISTER_WAIT(data->fsp_ctrl.p_reg->RSTCTL, 0U);
}

/*
 * The controller read the loaded data; transfer_size is the number of bytes it read.
 * ABORTED_TO_MASTER: the read ended with the T-bit before the loaded length. The unread rest of
 * i3c_target_tx_write() data is sent by the next read; after a failed read it is dropped,
 * because it is not known what the controller received. Data from buf_read_requested_cb that is
 * still pending is dropped after a read that was not NACKed: a write may follow and change it.
 * stop: see i3c_rh850_target_stop_detect(). A read that ends early ends with a repeated START
 * and a STOP from the controller, and that STOP may not have been seen yet, so stop_cb is also
 * called then.
 * NACK: no data was loaded when the read started, which is how a polling controller finds out that
 * there is nothing to read. buf_read_requested_cb is called then, for the read that the controller
 * repeats. Nothing was sent, so i3c_target_tx_write() data loaded since then is kept, and stop_cb
 * is called only for an earlier transfer that ended with a repeated START.
 */
static void i3c_rh850_target_tx_done(const struct device *dev,
				       i3c_callback_args_t const *const args, bool stop)
{
	struct i3c_rh850_data *data = dev->data;
	struct i3c_target_config *tcfg = data->target_config;
	const struct i3c_target_callbacks *cb = (tcfg != NULL) ? tcfg->callbacks : NULL;
	const bool nack = (args->event_status == I3C_EVENT_STATUS_NACK);
	const bool failed = (args->event_status != I3C_EVENT_STATUS_SUCCESS) &&
			    (args->event_status != I3C_EVENT_STATUS_ABORTED_TO_MASTER) && !nack;
	bool loaded = false;

	if (failed) {
		LOG_ERR("%s: private read failed: status 0x%x", dev->name, args->event_status);
	} else if (nack) {
		LOG_DBG("%s: private read refused, no data loaded", dev->name);
	} else {
		LOG_DBG("%s: private read, %u of %u bytes", dev->name, args->transfer_size,
			data->tx_len);
	}

	if ((data->tx_pending_len != 0U) && (nack || data->tx_unread)) {
		loaded = i3c_rh850_target_tx_pending_load(dev);
	} else if (!failed && data->tx_unread) {
		loaded = i3c_rh850_target_tx_rest_load(dev, nack ? 0U : args->transfer_size);
	}

	if (!loaded) {
		i3c_rh850_target_tx_drop(data);
		if (!nack) {
			i3c_rh850_target_tx_flush(data);
		}
		data->tx_len = 0U;
	}

	if (args->event_status == I3C_EVENT_STATUS_ABORTED_TO_MASTER) {
		stop = true;
	}

	if (stop && (!nack || data->stop_pending) && (cb != NULL) && (cb->stop_cb != NULL)) {
		(void)cb->stop_cb(tcfg);
	}

	if (stop || !nack) {
		data->stop_pending = !stop;
	}

	if (!loaded && nack) {
		i3c_rh850_target_tx_request(dev);
	}
}

/* Track the dynamic address of this device in the target role. */
static void i3c_rh850_target_da_set(struct i3c_rh850_data *data, uint8_t addr)
{
	k_spinlock_key_t key = k_spin_lock(&data->cfg_lock);

	data->config_target.dynamic_addr = addr;
	k_spin_unlock(&data->cfg_lock, key);
}

#ifdef CONFIG_I3C_CONTROLLER
/*
 * Keep a DEFTGTS of len bytes from rx_buf for i3c_sec_handoffed(). Addresses are sent in bits
 * [7:1]; static address 7Eh stands for none.
 */
static void i3c_rh850_deftgts_store(const struct device *dev, uint32_t len)
{
	struct i3c_rh850_data *data = dev->data;
	struct i3c_ccc_deftgts *deftgts = (struct i3c_ccc_deftgts *)data->deftgts_buf;
	const uint8_t count = data->rx_buf[0];

	if ((len < 1U) || (count > I3C_RH850_DAT_NUM) ||
	    (len < I3C_RH850_DEFTGTS_LEN(count))) {
		LOG_ERR("%s: DEFTGTS of %u bytes dropped", dev->name, len);
		return;
	}

	memcpy(data->deftgts_buf, data->rx_buf, I3C_RH850_DEFTGTS_LEN(count));

	deftgts->active_controller.addr >>= 1;
	deftgts->active_controller.static_addr >>= 1;
	if (deftgts->active_controller.static_addr == I3C_BROADCAST_ADDR) {
		deftgts->active_controller.static_addr = 0U;
	}

	for (uint8_t i = 0U; i < count; i++) {
		deftgts->targets[i].addr >>= 1;
		deftgts->targets[i].static_addr >>= 1;
	}

	data->common.deftgts = deftgts;
	data->common.deftgts_refreshed = true;

	LOG_DBG("%s: DEFTGTS, active controller 0x%02x, %u targets", dev->name,
		deftgts->active_controller.addr, count);
}

#ifdef CONFIG_I3C_USE_IBI
static int i3c_rh850_timing_update(const struct device *dev, bool send_disec);
static bool i3c_rh850_dat_i3c_lookup(const struct i3c_rh850_data *data,
				       const struct i3c_device_desc *target, uint8_t dyn_addr,
				       uint8_t *index);

/*
 * Controller role taken, on the IBI workqueue. Attach the devices of the last DEFTGTS, let the
 * controller capable ones request the role back (ENEC CR), then tell the target driver.
 * Interrupt requests stay disabled until ibi_enable().
 */
static void i3c_rh850_handoff_work(struct k_work *work)
{
	struct i3c_ibi_work *node = CONTAINER_OF(work, struct i3c_ibi_work, work);
	const struct device *dev = node->controller;
	struct i3c_rh850_data *data = dev->data;
	struct i3c_ccc_events events = {
		.events = I3C_CCC_EVT_CR,
	};
	struct i3c_target_config *tcfg;
	struct i3c_device_desc *desc;
	uint8_t index;
	int ret;

	if (data->common.ctrl_config.is_secondary) {
		/* The role was given away again meanwhile */
		return;
	}

	/*
	 * Apply the SCL limit of the I2C devices in DEFTGTS before i3c_sec_handoffed() sends CCCs
	 * to the I3C targets; it attaches the I2C devices after them.
	 */
	k_mutex_lock(&data->bus_lock, K_FOREVER);
	ret = i3c_rh850_timing_update(dev, false);
	k_mutex_unlock(&data->bus_lock);
	if (ret != 0) {
		LOG_ERR("%s: SCL update for DEFTGTS failed: %d", dev->name, ret);
	}

	i3c_sec_handoffed(work);

	/* Own dynamic address, skipped by i3c_sec_handoffed() */
	i3c_addr_slots_mark_i3c(&data->common.attached_dev.addr_slots,
				data->fsp_dev_cfg.dynamic_address);

	I3C_BUS_FOR_EACH_I3CDEV(dev, desc) {
		if (I3C_BCR_DEVICE_ROLE(desc->bcr) != I3C_BCR_DEVICE_ROLE_I3C_CONTROLLER_CAPABLE) {
			continue;
		}

		ret = i3c_ccc_do_events_set(desc, true, &events);
		if (ret != 0) {
			LOG_WRN("%s: ENEC(CR) to 0x%02x failed: %d", dev->name, desc->dynamic_addr,
				ret);
			continue;
		}

		k_mutex_lock(&data->bus_lock, K_FOREVER);
		if (i3c_rh850_dat_i3c_lookup(data, desc, desc->dynamic_addr, &index)) {
			data->cr_enabled |= (uint8_t)BIT(index);
		}
		k_mutex_unlock(&data->bus_lock);
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);
	tcfg = data->target_config;
	k_mutex_unlock(&data->bus_lock);

	if ((tcfg != NULL) && (tcfg->callbacks != NULL) &&
	    (tcfg->callbacks->controller_handoff_cb != NULL)) {
		(void)tcfg->callbacks->controller_handoff_cb(tcfg);
	}
}
#endif

/*
 * Enter the controller role if the GETACCCR just answered handed it over, in ISR context. HAL
 * switches to the master state when the RI3C reports the controller role at the end of
 * GETACCCR, and fsp_api->deviceSelect() succeeds in the master state only. The internal reset
 * dropped the receive buffer, the read data and a queued IBI. The dynamic address of this
 * device is kept as controller address for config_get() and DEFTGTS.
 *
 * fsp_cfg.device_type follows the role, so that a restart opens the RI3C in the current role:
 * MAIN_MASTER here, SLAVE in i3c_rh850_target_role_enter().
 */
static bool i3c_rh850_controller_role_enter(const struct device *dev)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	fsp_err_t err;

	err = config->fsp_api->deviceSelect(&data->fsp_ctrl, 0U, I3C_BITRATE_MODE_I3C_SDR0_STDBR);
	if (err != FSP_SUCCESS) {
		return false;
	}

	/*
	 * The internal reset emptied the transmit FIFO, but HAL leaves the transmit interrupt
	 * enabled from the last target write. The transmit ISR would then load one word of that
	 * write into the FIFO, and the first FIFO write in the controller role would send it
	 * ahead of its data. Drop that request; a write in the controller role sets up the
	 * transmit buffer again before it enables the interrupt.
	 */
	R_BSP_IrqStatusClear(data->fsp_ext.tx_irq);

	/*
	 * fsp_api->deviceCfgSet() writes the controller dynamic address, for MAIN_MASTER only,
	 * with the address used in the target role. Not for a device that started as target
	 * (started_as_target).
	 */
	if (data->fsp_cfg.device_type == I3C_DEVICE_TYPE_SLAVE) {
		data->fsp_dev_cfg.dynamic_address = data->config_target.dynamic_addr;
	}

	data->fsp_cfg.device_type = I3C_DEVICE_TYPE_MAIN_MASTER;
	data->fsp_ext.secondary_master_enable = false;
	if (!data->started_as_target) {
		err = config->fsp_api->deviceCfgSet(&data->fsp_ctrl, &data->fsp_dev_cfg);
		if (err != FSP_SUCCESS) {
			LOG_ERR("%s: controller address restore failed: %d", dev->name, err);
		}
	}

	data->ibi_busy = false;
	data->rx_arm_pending = false;
	data->tx_pending_len = 0U;
	data->tx_unread = false;
	data->tx_len = 0U;
	data->common.ctrl_config.is_secondary = false;

#ifdef CONFIG_I3C_USE_IBI
	err = config->fsp_api->ibiRead(&data->fsp_ctrl, data->ibi_buf, sizeof(data->ibi_buf));
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: IBI buffer setup failed: %d", dev->name, err);
	}

	if (i3c_ibi_work_enqueue_cb(dev, i3c_rh850_handoff_work) != 0) {
		LOG_ERR("%s: handoff work not queued", dev->name);
	}
#endif

	return true;
}
#endif /* CONFIG_I3C_CONTROLLER */

/*
 * CCC received by this device and not answered by the RI3C alone. Its data, if any, is in
 * rx_buf. The RI3C applies SETNEWDA, and after RSTDAA answers at its static address only; the
 * dynamic address is tracked here so that config_get() reports it and a later
 * fsp_api->deviceCfgSet() writes back the current one.
 */
static void i3c_rh850_target_ccc(const struct device *dev, i3c_callback_args_t const *const args)
{
	struct i3c_rh850_data *data = dev->data;
	const bool ok = (args->event_status == I3C_EVENT_STATUS_SUCCESS);

	switch (args->command_code) {
	case I3C_CCC_RSTDAA:
		if (ok) {
			i3c_rh850_target_da_set(data, 0U);
			LOG_DBG("%s: dynamic address reset", dev->name);
		}
		break;
	case I3C_CCC_SETNEWDA:
		if (ok && (args->transfer_size >= 1U)) {
			i3c_rh850_target_da_set(data, data->rx_buf[0] >> 1);
			LOG_DBG("%s: new dynamic address 0x%02x", dev->name, data->rx_buf[0] >> 1);
		}
		break;
#ifdef CONFIG_I3C_CONTROLLER
	case I3C_CCC_DEFTGTS:
		if (ok) {
			i3c_rh850_deftgts_store(dev, args->transfer_size);
		}
		break;
#endif
	case I3C_CCC_GETACCCR:
#ifdef CONFIG_I3C_CONTROLLER
		/* In the controller role fsp_api->read() would start a transfer */
		if (i3c_rh850_controller_role_enter(dev)) {
			LOG_DBG("%s: controller role taken", dev->name);
			return;
		}
#endif
		LOG_WRN("%s: GETACCCR, controller role not taken: status 0x%x", dev->name,
			args->event_status);
		break;
	default:
		LOG_DBG("%s: CCC 0x%02x, %u bytes, status 0x%x", dev->name, args->command_code,
			args->transfer_size, args->event_status);
		break;
	}

	(void)i3c_rh850_target_rx_arm(dev);
}

/*
 * The IBI raised by i3c_rh850_ibi_raise() ended. Set up the receive buffer and the read data
 * that HAL refused while the IBI was queued, then wake the waiting thread.
 */
static void i3c_rh850_target_ibi_done(const struct device *dev,
					i3c_callback_args_t const *const args)
{
	struct i3c_rh850_data *data = dev->data;

	data->ibi_busy = false;

	if (data->rx_arm_pending) {
		data->rx_arm_pending = false;
		(void)i3c_rh850_target_rx_arm(dev);
	}

	(void)i3c_rh850_target_tx_pending_load(dev);

	data->event = args->event;
	data->event_status = args->event_status;
	data->transfer_size = args->transfer_size;
	k_sem_give(&data->complete);
}

/*
 * What ended the transfer just reported: *restart is set after a repeated START, the return value
 * after a STOP. STCNDDF is set by a START or repeated START and cleared by a STOP; SPCNDDF is set
 * by a STOP and cleared here. Both set means a STOP followed by the next START, or SPCNDDF left
 * over from earlier traffic, and counts as a STOP. Call it first, before the controller can start
 * the next transfer.
 */
static bool i3c_rh850_target_stop_detect(struct i3c_rh850_data *data, bool *restart)
{
	const uint32_t bst = data->fsp_ctrl.p_reg->BST;
	const bool stopped = (bst & R_RI3C0_BST_SPCNDDF_Msk) != 0U;

	*restart = (bst & R_RI3C0_BST_STCNDDF_Msk) != 0U;

	if (stopped) {
		data->fsp_ctrl.p_reg->BST = bst & ~R_RI3C0_BST_SPCNDDF_Msk;
	}

	return !*restart || stopped;
}

/*
 * Events in the target role, seen from the RI3C: READ_COMPLETE ends a private write of the
 * controller, WRITE_COMPLETE a private read. HAL recovers from transfer errors on its own
 * (i3c_slave_error_recovery()). HAL has no separate STOP event, so stop_cb is called at the end
 * of a private transfer that a STOP ended, as told by the bus status flags. Two gaps remain: the
 * STOP of traffic with other targets leaves SPCNDDF set, so stop_cb may be called at a repeated
 * START; and stop_cb is not called when a private transfer is followed by a repeated START to
 * something that does not end in a private transfer of this device.
 */
static void i3c_rh850_target_event(const struct device *dev,
				     i3c_callback_args_t const *const args)
{
	struct i3c_rh850_data *data = dev->data;
	bool restart;
	bool stop;

	switch (args->event) {
	case I3C_EVENT_ADDRESS_ASSIGNMENT_COMPLETE:
		/* Drop the STOP of this transfer */
		(void)i3c_rh850_target_stop_detect(data, &restart);
		/*
		 * End of ENTDAA or SETDASA. HAL sets dynamic_address only when a valid address
		 * was assigned to this device.
		 */
		if (args->event_status == I3C_EVENT_STATUS_SUCCESS) {
			i3c_rh850_target_da_set(data, args->dynamic_address);
			LOG_DBG("%s: dynamic address 0x%02x", dev->name, args->dynamic_address);
		} else {
			LOG_WRN("%s: address assignment failed: status 0x%x", dev->name,
				args->event_status);
		}
		(void)i3c_rh850_target_rx_arm(dev);
		break;
	case I3C_EVENT_COMMAND_COMPLETE:
		/* Drop the STOP of this transfer */
		(void)i3c_rh850_target_stop_detect(data, &restart);
		i3c_rh850_target_ccc(dev, args);
		break;
	case I3C_EVENT_READ_COMPLETE:
		stop = i3c_rh850_target_stop_detect(data, &restart);
		i3c_rh850_target_rx_done(dev, args, restart, stop);
		break;
	case I3C_EVENT_WRITE_COMPLETE:
		stop = i3c_rh850_target_stop_detect(data, &restart);
		i3c_rh850_target_tx_done(dev, args, stop);
		break;
	case I3C_EVENT_READ_BUFFER_FULL:
		/* The buffer is not replaced, so HAL drops the rest of the data. */
		LOG_WRN("%s: write longer than %u bytes", dev->name, data->rx_buf_len);
		break;
	case I3C_EVENT_IBI_WRITE_COMPLETE:
		/*
		 * Drop the STOP of the IBI. It is already detected: the RI3C reports the end of
		 * an IBI after the STOP or repeated START (RH850/U2C HWM 21.4.3.1).
		 */
		(void)i3c_rh850_target_stop_detect(data, &restart);
		i3c_rh850_target_ibi_done(dev, args);
		break;
	case I3C_EVENT_TIMEOUT_DETECTED:
	case I3C_EVENT_INTERNAL_ERROR:
		LOG_ERR("%s: %s", dev->name,
			(args->event == I3C_EVENT_TIMEOUT_DETECTED) ? "SCL timeout"
								      : "internal error");
		break;
	default:
		LOG_DBG("%s: unhandled target event %d", dev->name, args->event);
		break;
	}
}
#endif

/* Single HAL callback for all events, dispatched on the current role. */
static void i3c_rh850_fsp_callback(i3c_callback_args_t const *const args)
{
	const struct device *dev = args->p_context;
	struct i3c_rh850_data *data = dev->data;

	if (data->common.ctrl_config.is_secondary) {
#ifdef CONFIG_I3C_TARGET
		i3c_rh850_target_event(dev, args);
#endif
		return;
	}

	i3c_rh850_controller_event(dev, args);
}

static int i3c_rh850_fsp_err_to_errno(fsp_err_t err)
{
	switch (err) {
	case FSP_SUCCESS:
		return 0;
	case FSP_ERR_ASSERTION:
	case FSP_ERR_INVALID_ALIGNMENT:
		return -EINVAL;
	case FSP_ERR_IN_USE:
	case FSP_ERR_INVALID_MODE:
		return -EBUSY;
	case FSP_ERR_UNSUPPORTED:
		return -ENOTSUP;
	default:
		return -EIO;
	}
}

/* Only SDR is supported, at up to 12.5 MHz for I3C and 400 kHz (Fm) for I2C. */
static int i3c_rh850_ctrl_config_check(const struct device *dev,
					 const struct i3c_config_controller *cfg)
{
	if (cfg->supported_hdr != 0U) {
		LOG_ERR("%s: HDR modes are not supported", dev->name);
		return -ENOTSUP;
	}

	if ((cfg->scl.i3c == 0U) || (cfg->scl.i3c > I3C_RH850_SCL_I3C_MAX_HZ)) {
		LOG_ERR("%s: invalid I3C SCL %u Hz", dev->name, cfg->scl.i3c);
		return -EINVAL;
	}

	if ((cfg->scl.i2c == 0U) || (cfg->scl.i2c > I3C_RH850_SCL_I2C_MAX_HZ)) {
		LOG_ERR("%s: invalid I2C SCL %u Hz", dev->name, cfg->scl.i2c);
		return -EINVAL;
	}

	if (cfg->scl.i3c < cfg->scl.i2c) {
		LOG_ERR("%s: I3C SCL %u Hz below I2C SCL %u Hz", dev->name, cfg->scl.i3c,
			cfg->scl.i2c);
		return -EINVAL;
	}

	if (!IN_RANGE(cfg->tcas_ps, I3C_BUS_TCAS_MIN_PS, I3C_BUS_TCAS_MAX_PS)) {
		LOG_ERR("%s: invalid tCAS %u ps", dev->name, cfg->tcas_ps);
		return -EINVAL;
	}

	return 0;
}

static uint32_t i3c_rh850_ps_to_ticks(uint32_t rate, uint64_t ps)
{
	return (uint32_t)DIV_ROUND_UP((uint64_t)rate * ps, NSEC_PER_SEC * 1000ULL);
}

/*
 * One SCL timing (high and low counts). Times are in ns multiplied by the TCLK rate in Hz,
 * so that one TCLK cycle is NSEC_PER_SEC and the computation stays in integers.
 */
struct i3c_rh850_scl {
	const char *name;
	/* Requested SCL rate in Hz */
	uint32_t freq;
	/* Requested high period */
	uint64_t t_high;
	uint32_t rise_ns;
	uint32_t fall_ns;
	uint32_t high_min_ns;
	uint32_t low_min_ns;
	/* Register counts */
	uint32_t high;
	uint32_t low;
};

/*
 * Counts for one SCL timing, as calculate_period() of the r_i3c configurator:
 * the high count is rounded down from the requested high period, the low count is the
 * rest of the SCL period after the rise and fall times, rounded up. div is the period
 * multiplier (2 with DSBRPO).
 */
static void i3c_rh850_scl_counts(uint32_t rate, struct i3c_rh850_scl *scl, uint32_t reg_max,
				   uint32_t div)
{
	const uint64_t count = (uint64_t)NSEC_PER_SEC * div;
	const uint64_t period = (uint64_t)NSEC_PER_SEC * rate / scl->freq;
	const uint64_t edges = (uint64_t)(scl->rise_ns + scl->fall_ns) * rate;
	uint64_t t_high;

	scl->high = (uint32_t)CLAMP(scl->t_high / count, I3C_RH850_SCL_COUNT_MIN, reg_max);
	t_high = scl->high * count;

	if (period > (edges + t_high)) {
		scl->low = (uint32_t)CLAMP(DIV_ROUND_UP(period - edges - t_high, count),
					   I3C_RH850_SCL_COUNT_MIN, reg_max);
	} else {
		scl->low = I3C_RH850_SCL_COUNT_MIN;
	}
}

/* Limits that the r_i3c configurator checks on the result of calculate_period(). */
static int i3c_rh850_scl_check(const struct device *dev, uint32_t rate,
				 const struct i3c_rh850_scl *scl, uint32_t div)
{
	const uint64_t count = (uint64_t)NSEC_PER_SEC * div;
	const uint64_t t_high = scl->high * count;
	const uint64_t t_low = scl->low * count;
	const uint64_t period = t_high + t_low + ((uint64_t)(scl->rise_ns + scl->fall_ns) * rate);
	const uint32_t freq = (uint32_t)DIV_ROUND_CLOSEST((uint64_t)NSEC_PER_SEC * rate, period);
	const uint64_t high_diff = (t_high > scl->t_high) ? (t_high - scl->t_high)
							  : (scl->t_high - t_high);
	const uint32_t freq_diff = (freq > scl->freq) ? (freq - scl->freq) : (scl->freq - freq);
	int ret = 0;

	if ((high_diff * 100U) > (scl->t_high * I3C_RH850_SCL_TOLERANCE_PCT)) {
		LOG_ERR("%s: %s high period off by more than %u %%", dev->name, scl->name,
			I3C_RH850_SCL_TOLERANCE_PCT);
		ret = -EINVAL;
	}

	if (((uint64_t)freq_diff * 100U) >
	    ((uint64_t)scl->freq * I3C_RH850_SCL_TOLERANCE_PCT)) {
		LOG_ERR("%s: %s rate %u Hz off by more than %u %% of %u Hz", dev->name,
			scl->name, freq, I3C_RH850_SCL_TOLERANCE_PCT, scl->freq);
		ret = -EINVAL;
	}

	if (t_high < ((uint64_t)scl->high_min_ns * rate)) {
		LOG_ERR("%s: %s high period below %u ns", dev->name, scl->name,
			scl->high_min_ns);
		ret = -EINVAL;
	}

	if (t_low < ((uint64_t)scl->low_min_ns * rate)) {
		LOG_ERR("%s: %s low period below %u ns", dev->name, scl->name, scl->low_min_ns);
		ret = -EINVAL;
	}

	return ret;
}

#ifdef CONFIG_I3C_CONTROLLER
/* Add one I2C device to the bus mode, as i3c_bus_mode() does, and to the SCL limit. */
static void i3c_rh850_lvr_add(uint8_t lvr, enum i3c_bus_mode *mode, uint32_t *limit)
{
	uint32_t freq;

	switch (I3C_LVR_I2C_DEV_IDX(lvr)) {
	case I3C_LVR_I2C_DEV_IDX_0:
		if (*mode < I3C_BUS_MODE_MIXED_FAST) {
			*mode = I3C_BUS_MODE_MIXED_FAST;
		}
		break;
	case I3C_LVR_I2C_DEV_IDX_1:
		if (*mode < I3C_BUS_MODE_MIXED_LIMITED) {
			*mode = I3C_BUS_MODE_MIXED_LIMITED;
		}
		break;
	case I3C_LVR_I2C_DEV_IDX_2:
		if (*mode < I3C_BUS_MODE_MIXED_SLOW) {
			*mode = I3C_BUS_MODE_MIXED_SLOW;
		}
		freq = (I3C_LVR_I2C_MODE(lvr) == I3C_LVR_I2C_FM_MODE) ? I2C_BITRATE_FAST
								      : I2C_BITRATE_FAST_PLUS;
		if ((*limit == 0U) || (freq < *limit)) {
			*limit = freq;
		}
		break;
	default:
		*mode = I3C_BUS_MODE_INVALID;
		break;
	}
}

/*
 * Bus mode of the I2C devices in the devicetree, the attached ones and those of the last
 * DEFTGTS. The devicetree ones are on the bus even when detached. *pp_limit is the highest SCL
 * rate that the devices without a spike filter tolerate on a mixed slow bus, else 0.
 */
static enum i3c_bus_mode i3c_rh850_bus_mode(const struct device *dev, uint32_t *pp_limit)
{
	const struct i3c_rh850_config *config = dev->config;
	const struct i3c_dev_list *dev_list = &config->common.dev_list;
	enum i3c_bus_mode mode = I3C_BUS_MODE_PURE;
	struct i3c_i2c_device_desc *desc;
	uint32_t limit = 0U;
#ifdef CONFIG_I3C_TARGET
	const struct i3c_rh850_data *data = dev->data;
	const struct i3c_ccc_deftgts *deftgts = data->common.deftgts;
#endif

	for (uint8_t i = 0U; i < dev_list->num_i2c; i++) {
		i3c_rh850_lvr_add(dev_list->i2c[i].lvr, &mode, &limit);
	}

	I3C_BUS_FOR_EACH_I2CDEV(dev, desc) {
		i3c_rh850_lvr_add(desc->lvr, &mode, &limit);
	}

#ifdef CONFIG_I3C_TARGET
	/* A DEFTGTS entry without dynamic address is an I2C device */
	for (uint8_t i = 0U; (deftgts != NULL) && (i < deftgts->count); i++) {
		if (deftgts->targets[i].addr == 0U) {
			i3c_rh850_lvr_add(deftgts->targets[i].lvr, &mode, &limit);
		}
	}
#endif

	*pp_limit = (mode == I3C_BUS_MODE_MIXED_SLOW) ? limit : 0U;

	return mode;
}
#endif /* CONFIG_I3C_CONTROLLER */

/*
 * Compute the standard and extended bit rate settings and the bus condition detection times
 * from the TCLK rate.
 *
 * The push-pull SCL period is a whole number of TCLK cycles, the nearest to scl.i3c but at
 * least 18, so SCL runs at TCLK / 18 (11.11 MHz), TCLK / 19 (10.53 MHz) and so on down to
 * TCLK / 126 (1.59 MHz). The high period is half of it and the low period gets the odd cycle,
 * except on a mixed fast or limited bus: there the high period is 9 cycles and the low period
 * takes the rest, so the rate is kept but cannot go below TCLK / 72 (2.78 MHz).
 *
 * scl_pp_min.high_ns, rounded up to TCLK cycles, is the shortest high period. A larger minimum
 * than half the period lengthens the high period and shortens the low period, at the same rate.
 * It is rejected with -EINVAL and pp_blocked is set when it needs more than 9 cycles on a mixed
 * fast or limited bus, more than 63 cycles, or leaves a low period below 9 cycles.
 *
 * The standard open-drain timing serves both the open-drain phases of I3C transfers and I2C
 * transfers, so it comes from scl.i2c with a 40 % high period, which meets t_HIGH and t_LOW min
 * of I2C Fm (400 kHz, the highest supported rate), within the limits of the r_i3c configurator
 * and of scl_od_min. The counts do not reach I2C Sm: the lowest open-drain rate accepted at
 * 200 MHz TCLK is about 186 kHz. The extended bit rate gets the same counts; only
 * i3c_rh850_events_disable() selects it.
 *
 * The bus mode comes from the I2C devices on the bus. On a mixed slow bus push-pull is limited
 * to what they tolerate. When the push-pull counts cannot go that low, the counts are clamped to
 * their lowest rate and pp_blocked is set, which refuses I3C traffic. The caller decides whether
 * a bus with I3C devices in the devicetree is usable then. On a mixed fast or limited bus such a
 * rate is rejected with -EINVAL when the devicetree has I3C devices, else it is clamped and
 * blocked the same way.
 */
static int i3c_rh850_timing_calc(const struct device *dev)
{
#ifdef CONFIG_I3C_CONTROLLER
	const struct i3c_rh850_config *config = dev->config;
	const bool has_i3c_devs = config->common.dev_list.num_i3c > 0U;
	uint32_t pp_limit = 0U;
	const enum i3c_bus_mode mode = i3c_rh850_bus_mode(dev, &pp_limit);
#else
	/* There is no device list without the controller role */
	const bool has_i3c_devs = false;
	const uint32_t pp_limit = 0U;
	const enum i3c_bus_mode mode = I3C_BUS_MODE_PURE;
#endif
	struct i3c_rh850_data *data = dev->data;
	const struct i3c_config_controller *ctrl = &data->common.ctrl_config;
	i3c_extended_cfg_t *ext = &data->fsp_ext;
	const uint32_t rate = data->tclk_rate;
	/* SBRHO and SBRLO have the same width */
	const uint32_t od_max = I3C_RH850_FIELD_MAX(R_RI3C0_STDBR_SBRLO_Msk);
	const uint32_t pp_max = I3C_RH850_FIELD_MAX(R_RI3C0_STDBR_SBRLP_Msk);
	const uint32_t pp_min_freq = rate / I3C_RH850_SCL_PP_PERIOD_MAX;
	const uint32_t pp_freq = (pp_limit != 0U)
					 ? MIN(ctrl->scl.i3c, MAX(pp_limit, pp_min_freq))
					 : ctrl->scl.i3c;
	struct i3c_rh850_scl od = {
		.name = "open-drain",
		.freq = ctrl->scl.i2c,
		.rise_ns = I3C_RH850_SCL_OD_RISE_NS,
		.fall_ns = I3C_RH850_SCL_OD_FALL_NS,
		.high_min_ns = MAX(I3C_RH850_SCL_HIGH_MIN_NS, ctrl->scl_od_min.high_ns),
		.low_min_ns = MAX(I3C_RH850_SCL_OD_LOW_MIN_NS, ctrl->scl_od_min.low_ns),
	};
	uint64_t od_period, od_rest, od_low_max;
	/* Shortest push-pull high period in TCLK cycles */
	const uint64_t pp_high_min =
		DIV_ROUND_UP((uint64_t)ctrl->scl_pp_min.high_ns * rate, NSEC_PER_SEC);
	uint32_t dsbrpo = 0U;
	uint32_t pp_period, pp_high, pp_high_max, pp_low;
	uint32_t bus_free, bus_available, bus_idle;
	uint64_t bus_free_ps;
	bool blocked = (pp_limit != 0U) && (pp_limit < pp_min_freq);
	int ret;

	if ((rate == 0U) || (pp_freq == 0U) || (od.freq == 0U)) {
		return -EINVAL;
	}

	if (blocked && has_i3c_devs) {
		LOG_ERR("%s: I2C device needs I3C SCL at most %u Hz, lowest is %u Hz", dev->name,
			pp_limit, pp_min_freq);
	} else if ((pp_freq < ctrl->scl.i3c) && has_i3c_devs) {
		LOG_WRN("%s: mixed slow bus, I3C SCL limited to %u Hz", dev->name, pp_freq);
	}

	if (!I3C_RH850_SCL_PP_VALID(pp_freq)) {
		LOG_ERR("%s: I3C SCL %u Hz not possible, SCL runs at %u to %u Hz", dev->name,
			pp_freq, DIV_ROUND_UP(rate, I3C_RH850_SCL_PP_PERIOD_MAX),
			rate / I3C_RH850_SCL_PP_PERIOD_MIN);
		return -EINVAL;
	}

	pp_period = I3C_RH850_SCL_PP_PERIOD(pp_freq);
	pp_high = pp_period / 2U;
	if ((mode == I3C_BUS_MODE_MIXED_FAST) || (mode == I3C_BUS_MODE_MIXED_LIMITED)) {
		pp_high = MIN(pp_high, I3C_RH850_SCL_PP_HIGH_MIXED);
		pp_high_max = pp_high;
	} else {
		pp_high_max = MIN(pp_period - I3C_RH850_SCL_COUNT_MIN, pp_max);
	}

	if (pp_high_min > pp_high_max) {
		LOG_ERR("%s: I3C SCL high period of %u ns not possible, at most %u ns", dev->name,
			ctrl->scl_pp_min.high_ns,
			(uint32_t)((uint64_t)pp_high_max * NSEC_PER_SEC / rate));
#ifdef CONFIG_I3C_CONTROLLER
		data->pp_blocked = true;
#endif
		return -EINVAL;
	}
	pp_high = MAX(pp_high, (uint32_t)pp_high_min);
	pp_low = pp_period - pp_high;

	/* Only a mixed fast or limited bus, with its short high period, can exceed the low count */
	if (pp_low > pp_max) {
		if (has_i3c_devs) {
			LOG_ERR("%s: I3C SCL %u Hz not possible on a mixed bus, lowest is %u Hz",
				dev->name, pp_freq,
				DIV_ROUND_UP(rate, I3C_RH850_SCL_PP_HIGH_MIXED + pp_max));
#ifdef CONFIG_I3C_CONTROLLER
			data->pp_blocked = true;
#endif
			return -EINVAL;
		}
		pp_low = pp_max;
		pp_period = pp_high + pp_low;
		/* The clamped rate is above the requested one */
		blocked = true;
	}

	/*
	 * When 60 % of the period does not fit in the low count even with DSBRPO, the high
	 * period takes the rest so that the SCL rate is kept.
	 */
	od_period = (uint64_t)NSEC_PER_SEC * rate / od.freq;
	od_rest = od_period - MIN(od_period, (uint64_t)(od.rise_ns + od.fall_ns) * rate);
	od_low_max = (uint64_t)NSEC_PER_SEC * 2U * od_max;
	od.t_high = MAX(od_period * I3C_RH850_SCL_OD_HIGH_PCT / 100U,
			od_rest - MIN(od_rest, od_low_max));

	/* As the r_i3c configurator: DSBRPO doubles the open-drain periods when a count > 255. */
	i3c_rh850_scl_counts(rate, &od, (od_max * 2U) + 1U, 1U);
	if ((od.high > od_max) || (od.low > od_max)) {
		dsbrpo = 1U;
		i3c_rh850_scl_counts(rate, &od, od_max, 2U);
	}

	ret = i3c_rh850_scl_check(dev, rate, &od, dsbrpo + 1U);
	if (ret != 0) {
		LOG_ERR("%s: invalid open-drain SCL %u Hz for TCLK %u Hz", dev->name, od.freq,
			rate);
		return ret;
	}

	bus_free_ps = (mode != I3C_BUS_MODE_PURE) ? I3C_RH850_BUS_FREE_MIXED_PS
						  : I3C_RH850_BUS_FREE_PURE_PS;
	bus_free = i3c_rh850_ps_to_ticks(rate, bus_free_ps);
	bus_available = i3c_rh850_ps_to_ticks(rate, MAX(I3C_RH850_BUS_AVAILABLE_PS,
							  bus_free_ps));
	bus_idle = i3c_rh850_ps_to_ticks(rate, I3C_RH850_BUS_IDLE_PS);

	if ((bus_free > I3C_RH850_FIELD_MAX(R_RI3C0_BFRECDT_FRECYC_Msk)) ||
	    (bus_available > I3C_RH850_FIELD_MAX(R_RI3C0_BAVLCDT_AVLCYC_Msk)) ||
	    (bus_idle > I3C_RH850_FIELD_MAX(R_RI3C0_BIDLCDT_IDLCYC_Msk))) {
		LOG_ERR("%s: bus condition times out of range for TCLK %u Hz", dev->name, rate);
		return -ERANGE;
	}

	ext->bitrate_settings.stdbr = FIELD_PREP(R_RI3C0_STDBR_SBRHP_Msk, pp_high) |
				      FIELD_PREP(R_RI3C0_STDBR_SBRLP_Msk, pp_low) |
				      FIELD_PREP(R_RI3C0_STDBR_SBRHO_Msk, od.high) |
				      FIELD_PREP(R_RI3C0_STDBR_SBRLO_Msk, od.low) |
				      FIELD_PREP(R_RI3C0_STDBR_DSBRPO_Msk, dsbrpo);
	ext->bitrate_settings.extbr = FIELD_PREP(R_RI3C0_EXTBR_EBRHP_Msk, pp_high) |
				      FIELD_PREP(R_RI3C0_EXTBR_EBRLP_Msk, pp_low) |
				      FIELD_PREP(R_RI3C0_EXTBR_EBRHO_Msk, od.high) |
				      FIELD_PREP(R_RI3C0_EXTBR_EBRLO_Msk, od.low);
	ext->bus_free_detection_time = bus_free;
	ext->bus_available_detection_time = bus_available;
	ext->bus_idle_detection_time = bus_idle;
	ext->legacy_inclusive_bus_mode = (mode != I3C_BUS_MODE_PURE);
#ifdef CONFIG_I3C_CONTROLLER
	data->pp_blocked = blocked;
#else
	ARG_UNUSED(blocked);
#endif

	LOG_DBG("%s: TCLK %u Hz, I3C SCL %u Hz (requested %u Hz)", dev->name, rate,
		rate / pp_period, pp_freq);
	LOG_DBG("%s: PP %u/%u, OD %u/%u (x%u), STDBR 0x%08x", dev->name, pp_high, pp_low, od.high,
		od.low, dsbrpo + 1U, ext->bitrate_settings.stdbr);

	return 0;
}

#ifdef CONFIG_I3C_CONTROLLER
/*
 * Write dat[index] to the hardware. While I3C traffic is refused (pp_blocked), the entry rejects
 * all requests of the target, because the payload of an IBI is clocked at the push-pull rate. It
 * has no dynamic address then: the RI3C only NACKs a request from an unknown address, but sends a
 * DISEC of its own to a known one. dat[index] keeps the address and what is accepted afterwards.
 */
static fsp_err_t i3c_rh850_dat_hw_set(const struct device *dev, uint32_t index)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	i3c_device_table_cfg_t entry = data->dat[index];

	if (data->pp_blocked) {
		entry.dynamic_address = 0U;
		entry.ibi_accept = false;
		entry.master_request_accept = false;
	}

	return config->fsp_api->masterDeviceTableSet(&data->fsp_ctrl, index, &entry);
}
#endif

/*
 * fsp_api->open() -> fsp_api->deviceCfgSet() -> fsp_api->enable() with the current HAL
 * configuration. As controller, the device address table is restored before the bus is
 * enabled and the IBI buffer is set up after. As target, the receive buffer is set up and the
 * registered target is asked for the data of the next private read.
 */
static int i3c_rh850_bus_start(const struct device *dev)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	const i3c_extended_cfg_t *ext = &data->fsp_ext;
	const bool controller = (data->fsp_cfg.device_type == I3C_DEVICE_TYPE_MAIN_MASTER);
	fsp_err_t err;

	ARG_UNUSED(controller);

	err = config->fsp_api->open(&data->fsp_ctrl, &data->fsp_cfg);
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: HAL open failed: %d", dev->name, err);
		return i3c_rh850_fsp_err_to_errno(err);
	}

	/*
	 * Only the normal queue is used, so fsp_api->enable() configures the normal vectors only,
	 * but fsp_api->read() also enables the HRX vector. Give the high priority vectors the same
	 * priority and ISR context so that the HAL ISRs never run without a context.
	 */
	R_BSP_IrqCfg(ext->hresp_irq, ext->ipl, &data->fsp_ctrl);
	R_BSP_IrqCfg(ext->hrx_irq, ext->ipl, &data->fsp_ctrl);
	R_BSP_IrqCfg(ext->htx_irq, ext->ipl, &data->fsp_ctrl);

	/*
	 * As controller deviceCfgSet() writes the controller dynamic address. Marking it valid is
	 * what switches the RI3C to the controller role after the reset of open(), also for
	 * started_as_target.
	 */
	err = config->fsp_api->deviceCfgSet(&data->fsp_ctrl, &data->fsp_dev_cfg);
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: HAL deviceCfgSet failed: %d", dev->name, err);
		goto close;
	}

#ifdef CONFIG_I3C_CONTROLLER
	/*
	 * Each fsp_api->masterDeviceTableSet() pulses the internal reset, so the entries are
	 * written while the bus is still disabled.
	 */
	for (uint32_t i = 0U; controller && (i < I3C_RH850_DAT_NUM); i++) {
		if (!IS_BIT_SET(data->dat_used, i)) {
			continue;
		}

		err = i3c_rh850_dat_hw_set(dev, i);
		if (err != FSP_SUCCESS) {
			LOG_ERR("%s: DAT %u restore failed: %d", dev->name, i, err);
			goto close;
		}
	}
#endif

	err = config->fsp_api->enable(&data->fsp_ctrl);
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: HAL enable failed: %d", dev->name, err);
		goto close;
	}

#if defined(CONFIG_I3C_CONTROLLER) && defined(CONFIG_I3C_USE_IBI)
	if (controller) {
		err = config->fsp_api->ibiRead(&data->fsp_ctrl, data->ibi_buf,
					       sizeof(data->ibi_buf));
		if (err != FSP_SUCCESS) {
			LOG_ERR("%s: IBI buffer setup failed: %d", dev->name, err);
			goto close;
		}
	}
#endif

#ifdef CONFIG_I3C_TARGET
	if (!controller) {
		err = i3c_rh850_target_rx_arm(dev);
		if (err != FSP_SUCCESS) {
			goto close;
		}
	}
#endif

	data->started = true;

	return 0;

close:
	/* A failed close leaves the instance open, so a later open may fail */
	if (config->fsp_api->close(&data->fsp_ctrl) != FSP_SUCCESS) {
		LOG_ERR("%s: HAL close after a failed start failed", dev->name);
	}
	return i3c_rh850_fsp_err_to_errno(err);
}

/*
 * Reset the RI3C and start it again with the current configuration, in the role given by
 * fsp_cfg.device_type, which follows the role changes. A failed restart leaves restart_pending
 * set, so that i3c_rh850_ctrl_ready() tries again. Caller holds bus_lock.
 */
static int i3c_rh850_bus_restart(const struct device *dev)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	fsp_err_t err;
	int ret;

	data->started = false;

	/* A failed restart leaves the instance closed. */
	err = config->fsp_api->close(&data->fsp_ctrl);
	if ((err != FSP_SUCCESS) && (err != FSP_ERR_NOT_OPEN)) {
		LOG_ERR("%s: HAL close failed: %d", dev->name, err);
		data->restart_pending = true;
		return i3c_rh850_fsp_err_to_errno(err);
	}

	/* Drop a completion and an error left over from before the reset. */
	k_sem_reset(&data->complete);
	data->restart_pending = false;

#ifdef CONFIG_I3C_TARGET
	/*
	 * The reset drops a queued IBI and the read data; i3c_rh850_bus_start() sets up the
	 * receive buffer again. The dynamic address assigned since the last configuration is
	 * written back.
	 */
	data->ibi_busy = false;
	data->rx_arm_pending = false;
	data->tx_pending_len = 0U;
	data->tx_unread = false;
	data->tx_len = 0U;

	if (data->fsp_cfg.device_type == I3C_DEVICE_TYPE_SLAVE) {
		data->fsp_dev_cfg.dynamic_address = data->config_target.dynamic_addr;
	}
#endif

	ret = i3c_rh850_bus_start(dev);
	if (ret != 0) {
		data->restart_pending = true;
	}

	return ret;
}

#ifdef CONFIG_I3C_CONTROLLER

BUILD_ASSERT(I3C_RH850_DAT_NUM <=
		     (SIZEOF_FIELD(struct i3c_rh850_data, dat_used) * BITS_PER_BYTE),
	     "dat_used needs one bit per DAT entry");

/* Whether two configurations give the same bus timing register values. */
static bool i3c_rh850_timing_equal(const i3c_extended_cfg_t *a, const i3c_extended_cfg_t *b)
{
	return (a->bitrate_settings.stdbr == b->bitrate_settings.stdbr) &&
	       (a->bitrate_settings.extbr == b->bitrate_settings.extbr) &&
	       (a->bus_free_detection_time == b->bus_free_detection_time) &&
	       (a->bus_available_detection_time == b->bus_available_detection_time) &&
	       (a->bus_idle_detection_time == b->bus_idle_detection_time) &&
	       (a->legacy_inclusive_bus_mode == b->legacy_inclusive_bus_mode);
}

static void i3c_rh850_events_disable(const struct device *dev);
static void i3c_rh850_events_restore(const struct device *dev);

/*
 * Restart the RI3C with the result of i3c_rh850_timing_calc(). When that refuses I3C traffic
 * from now on, the targets are told to raise no more requests (send_disec). The restart comes
 * first, so that the DISEC does not use the previous SCL; a request raised before it is NACKed.
 * The events are enabled again when I3C traffic is possible again. Caller holds bus_lock.
 */
static int i3c_rh850_timing_apply(const struct device *dev, bool was_blocked, bool send_disec)
{
	struct i3c_rh850_data *data = dev->data;
	int ret;

	ret = i3c_rh850_bus_restart(dev);
	if (ret != 0) {
		return ret;
	}

	if (send_disec && data->pp_blocked && !was_blocked) {
		i3c_rh850_events_disable(dev);
	} else if (was_blocked && !data->pp_blocked) {
		i3c_rh850_events_restore(dev);
	}

	return 0;
}

/*
 * Apply the bus timing for the I2C devices now on the bus, as controller. The RI3C is restarted
 * only when the values or pp_blocked change, since a restart clears MSDCTn. Caller holds bus_lock.
 */
static int i3c_rh850_timing_update(const struct device *dev, bool send_disec)
{
	struct i3c_rh850_data *data = dev->data;
	const bool was_blocked = data->pp_blocked;
	i3c_extended_cfg_t old_ext;
	int ret;

	if ((!data->started && !data->restart_pending) || data->common.ctrl_config.is_secondary) {
		return 0;
	}

	old_ext = data->fsp_ext;

	/* fsp_ext is written on success only */
	ret = i3c_rh850_timing_calc(dev);
	if (ret != 0) {
		return ret;
	}

	if (i3c_rh850_timing_equal(&data->fsp_ext, &old_ext) &&
	    (data->pp_blocked == was_blocked)) {
		return 0;
	}

	return i3c_rh850_timing_apply(dev, was_blocked, send_disec);
}

static int i3c_rh850_controller_da_select(const struct device *dev)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	struct i3c_addr_slots *slots = &data->common.attached_dev.addr_slots;
	uint8_t da = config->common.primary_controller_da;

	if ((da != 0U) && !i3c_addr_slots_is_free(slots, da)) {
		LOG_WRN("%s: controller DA 0x%02x is in use", dev->name, da);
		da = 0U;
	}

	if (da == 0U) {
		da = i3c_addr_slots_next_free_find(slots, 0U);
		if (da == 0U) {
			return -ENOSPC;
		}
	}

	i3c_addr_slots_mark_i3c(slots, da);
	data->fsp_dev_cfg.dynamic_address = da;

	LOG_DBG("%s: controller DA 0x%02x", dev->name, da);

	return 0;
}

static int i3c_rh850_controller_init(const struct device *dev)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	int ret;

	ret = i3c_rh850_ctrl_config_check(dev, &data->common.ctrl_config);
	if (ret != 0) {
		return ret;
	}

	ret = i3c_addr_slots_init(dev);
	if (ret != 0) {
		LOG_ERR("%s: address slots init failed: %d", dev->name, ret);
		return ret;
	}

	ret = i3c_rh850_controller_da_select(dev);
	if (ret != 0) {
		LOG_ERR("%s: no free address for the controller", dev->name);
		return ret;
	}

	ret = i3c_rh850_timing_calc(dev);
	if (ret != 0) {
		return ret;
	}

	if (data->pp_blocked && (config->common.dev_list.num_i3c > 0U)) {
		return -ENOTSUP;
	}

	data->fsp_cfg.device_type = I3C_DEVICE_TYPE_MAIN_MASTER;
	data->fsp_ext.secondary_master_enable = false;

	ret = i3c_rh850_bus_start(dev);
	if (ret != 0) {
		return ret;
	}

	if ((config->common.dev_list.num_i3c == 0U) ||
	    ((config->common.flags & I3C_CONTROLLER_FLAG_DISABLE_BUS_INIT) != 0U)) {
		return 0;
	}

	ret = i3c_bus_init(dev, &config->common.dev_list);
	if (ret != 0) {
		LOG_ERR("%s: bus init failed: %d", dev->name, ret);
	}

	return ret;
}

/* Restart the RI3C after a failure. This also releases a bus held after a repeated start. */
static void i3c_rh850_bus_recover(const struct device *dev)
{
	if (i3c_rh850_bus_restart(dev) != 0) {
		LOG_ERR("%s: restart after failure failed", dev->name);
	}
}

/*
 * Check that the RI3C can start an operation as controller. An SCL timeout or an internal error
 * reported while no operation was waiting, such as during an IBI, restarts it first, and so does
 * an earlier restart that failed. Caller holds bus_lock.
 */
static int i3c_rh850_ctrl_ready(const struct device *dev)
{
	struct i3c_rh850_data *data = dev->data;

	if (data->common.ctrl_config.is_secondary) {
		return -EACCES;
	}

	if (data->restart_pending) {
		LOG_WRN("%s: restart after bus error or failed restart", dev->name);
		i3c_rh850_bus_recover(dev);
	}

	return data->started ? 0 : -EIO;
}

/* i3c_rh850_ctrl_ready() for I3C traffic. Caller holds bus_lock. */
static int i3c_rh850_i3c_ready(const struct device *dev)
{
	const struct i3c_rh850_data *data = dev->data;
	int ret;

	ret = i3c_rh850_ctrl_ready(dev);
	if (ret != 0) {
		return ret;
	}

	if (data->pp_blocked) {
		LOG_ERR("%s: no I3C SCL fits the I2C devices on the bus", dev->name);
		return -ENOTSUP;
	}

	return 0;
}

/*
 * The RI3C takes the bit rate settings only in fsp_api->enable(), so new SCL rates are applied
 * by restarting the peripheral. No restart is done when the rates give the same register values.
 * Dynamic addresses of the targets are not affected. In the target role the call fails: the
 * role does not change through it.
 */
static int i3c_rh850_controller_configure(const struct device *dev,
					    const struct i3c_config_controller *cfg)
{
	struct i3c_rh850_data *data = dev->data;
	struct i3c_config_controller *ctrl = &data->common.ctrl_config;
	i3c_extended_cfg_t *ext = &data->fsp_ext;
	struct i3c_config_controller old_ctrl;
	i3c_extended_cfg_t old_ext;
	bool old_pp_blocked;
	int ret;

	ret = i3c_rh850_ctrl_config_check(dev, cfg);
	if (ret != 0) {
		return ret;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	if (ctrl->is_secondary) {
		ret = -EACCES;
		goto unlock;
	}

	old_ctrl = *ctrl;
	old_ext = *ext;
	old_pp_blocked = data->pp_blocked;

	ctrl->scl = cfg->scl;
	ctrl->scl_od_min = cfg->scl_od_min;
	ctrl->scl_pp_min = cfg->scl_pp_min;
	ctrl->tcas_ps = cfg->tcas_ps;

	ret = i3c_rh850_timing_calc(dev);
	if (ret != 0) {
		*ctrl = old_ctrl;
		*ext = old_ext;
		data->pp_blocked = old_pp_blocked;
		goto unlock;
	}

	/* The RI3C already runs with these values */
	if (data->started && i3c_rh850_timing_equal(ext, &old_ext) &&
	    (data->pp_blocked == old_pp_blocked)) {
		goto unlock;
	}

	ret = i3c_rh850_timing_apply(dev, old_pp_blocked, true);
	if (ret != 0) {
		LOG_ERR("%s: restart with new SCL failed: %d", dev->name, ret);
		*ctrl = old_ctrl;
		*ext = old_ext;
		data->pp_blocked = old_pp_blocked;
		if (i3c_rh850_bus_restart(dev) != 0) {
			LOG_ERR("%s: restart with previous SCL failed", dev->name);
		}
	}

unlock:
	k_mutex_unlock(&data->bus_lock);

	return ret;
}

/*
 * Device address table management.
 *
 * I3C targets take entries from index 0 upwards and I2C devices from index 7 downwards, so
 * the free entries stay contiguous for ENTDAA. The copy in data->dat is the reference. The
 * hardware entry is written only while the RI3C runs as controller: before fsp_api->open() and
 * in the target role only the copy changes, and i3c_rh850_bus_start() writes the used
 * entries when the controller starts. Each fsp_api->masterDeviceTableSet() pulses the RI3C
 * internal reset, so all of this runs under bus_lock, with no transfer in progress.
 */

#define I3C_RH850_DAT_PRIV(index) ((void *)(uintptr_t)((index) + 1U))

/*
 * All members are listed in order: without the leading ones, IAR stores the value of
 * device_protocol in static_address, and the entry becomes an I2C device.
 */
static const i3c_device_table_cfg_t i3c_rh850_dat_unused = {
	.static_address = 0U,
	.dynamic_address = 0U,
	.device_protocol = I3C_DEVICE_PROTOCOL_I3C,
	.ibi_accept = false,
	.master_request_accept = false,
	.ibi_payload = false,
};

/* Entry index kept in controller_priv, false when the descriptor has no entry. */
static bool i3c_rh850_dat_index_get(const struct i3c_rh850_data *data, const void *priv,
				      uint8_t *index)
{
	const uintptr_t val = (uintptr_t)priv;

	if ((val == 0U) || (val > I3C_RH850_DAT_NUM) || !IS_BIT_SET(data->dat_used, val - 1U)) {
		return false;
	}

	*index = (uint8_t)(val - 1U);

	return true;
}

/* Used entry with the given protocol and dynamic or static address. */
static bool i3c_rh850_dat_find(const struct i3c_rh850_data *data,
				 i3c_device_protocol_t protocol, bool dynamic, uint8_t addr,
				 uint8_t *index)
{
	if (addr == 0U) {
		return false;
	}

	for (uint8_t i = 0U; i < I3C_RH850_DAT_NUM; i++) {
		const i3c_device_table_cfg_t *entry = &data->dat[i];
		const uint8_t entry_addr = dynamic ? entry->dynamic_address : entry->static_address;

		if (IS_BIT_SET(data->dat_used, i) && (entry->device_protocol == protocol) &&
		    (entry_addr == addr)) {
			*index = i;
			return true;
		}
	}

	return false;
}

/* Entry of an I3C target: from controller_priv, else by dynamic address, else by static. */
static bool i3c_rh850_dat_i3c_lookup(const struct i3c_rh850_data *data,
				       const struct i3c_device_desc *target, uint8_t dyn_addr,
				       uint8_t *index)
{
	return i3c_rh850_dat_index_get(data, target->controller_priv, index) ||
	       i3c_rh850_dat_find(data, I3C_DEVICE_PROTOCOL_I3C, true, dyn_addr, index) ||
	       i3c_rh850_dat_find(data, I3C_DEVICE_PROTOCOL_I3C, false, target->static_addr,
				    index);
}

static int i3c_rh850_dat_alloc(struct i3c_rh850_data *data, i3c_device_protocol_t protocol,
				 uint8_t *index)
{
	for (uint8_t n = 0U; n < I3C_RH850_DAT_NUM; n++) {
		const uint8_t i = (protocol == I3C_DEVICE_PROTOCOL_I2C)
					  ? (uint8_t)(I3C_RH850_DAT_NUM - 1U - n)
					  : n;

		if (!IS_BIT_SET(data->dat_used, i)) {
			data->dat_used |= (uint8_t)BIT(i);
			*index = i;
			return 0;
		}
	}

	return -ENOSPC;
}

static void i3c_rh850_dat_free(struct i3c_rh850_data *data, uint8_t index)
{
	data->dat[index] = i3c_rh850_dat_unused;
	data->dat_used &= (uint8_t)~BIT(index);
	data->cr_enabled &= (uint8_t)~BIT(index);
}

/* Write dat[index] to the hardware when the RI3C runs as controller. */
static int i3c_rh850_dat_write(const struct device *dev, uint8_t index)
{
	struct i3c_rh850_data *data = dev->data;
	fsp_err_t err;

	if (!data->started || data->common.ctrl_config.is_secondary) {
		return 0;
	}

	err = i3c_rh850_dat_hw_set(dev, index);
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: DAT %u write failed: %d", dev->name, index, err);
		return i3c_rh850_fsp_err_to_errno(err);
	}

	return 0;
}

/*
 * Give an I3C target a new entry. IBIs are rejected until ibi_enable(); controller role
 * requests are accepted from controller capable targets. Caller holds bus_lock.
 */
static int i3c_rh850_dat_i3c_add(const struct device *dev, struct i3c_device_desc *target)
{
	struct i3c_rh850_data *data = dev->data;
	uint8_t index;
	int ret;

	if (data->daa_entry != 0U) {
		/* The entry is reserved, so dat_used has its bit already */
		index = data->daa_entry - 1U;
	} else {
		ret = i3c_rh850_dat_alloc(data, I3C_DEVICE_PROTOCOL_I3C, &index);
		if (ret != 0) {
			LOG_ERR("%s: no free DAT entry for I3C target 0x%02x/0x%02x", dev->name,
				target->static_addr, target->dynamic_addr);
			return ret;
		}
	}

	data->dat[index] = (i3c_device_table_cfg_t){
		.static_address = target->static_addr,
		.dynamic_address = target->dynamic_addr,
		.device_protocol = I3C_DEVICE_PROTOCOL_I3C,
		.ibi_accept = false,
		.master_request_accept = (I3C_BCR_DEVICE_ROLE(target->bcr) ==
					  I3C_BCR_DEVICE_ROLE_I3C_CONTROLLER_CAPABLE),
		.ibi_payload = ((target->bcr & I3C_BCR_IBI_PAYLOAD_HAS_DATA_BYTE) != 0U),
	};

	ret = i3c_rh850_dat_write(dev, index);
	if (ret != 0) {
		i3c_rh850_dat_free(data, index);
		return ret;
	}

	target->controller_priv = I3C_RH850_DAT_PRIV(index);

	LOG_DBG("%s: DAT %u: I3C SA 0x%02x DA 0x%02x", dev->name, index, target->static_addr,
		target->dynamic_addr);

	return 0;
}

static int i3c_rh850_attach_i3c_device(const struct device *dev,
					 struct i3c_device_desc *target)
{
	struct i3c_rh850_data *data = dev->data;
	int ret = 0;

	/* The subsystem rejects descriptors that are attached, so controller_priv is stale. */
	target->controller_priv = NULL;

	/* A target with neither address gets its entry when DAA assigns its address. */
	if ((target->static_addr == 0U) && (target->dynamic_addr == 0U)) {
		return 0;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);
	ret = i3c_rh850_dat_i3c_add(dev, target);
	k_mutex_unlock(&data->bus_lock);

	return ret;
}

static int i3c_rh850_reattach_i3c_device(const struct device *dev,
					   struct i3c_device_desc *target, uint8_t old_dyn_addr)
{
	struct i3c_rh850_data *data = dev->data;
	i3c_device_table_cfg_t old_entry;
	uint8_t index;
	int ret = 0;

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	if (!i3c_rh850_dat_i3c_lookup(data, target, old_dyn_addr, &index)) {
		if ((target->static_addr != 0U) || (target->dynamic_addr != 0U)) {
			ret = i3c_rh850_dat_i3c_add(dev, target);
		}
		goto unlock;
	}

	/*
	 * A target found by DAA moves to the entry that ENTDAA used for it, whose MSDCTn holds its
	 * BCR.
	 */
	if (data->daa_entry != 0U) {
		const uint8_t daa_index = data->daa_entry - 1U;

		if (index != daa_index) {
			data->dat[daa_index] = data->dat[index];
			WRITE_BIT(data->cr_enabled, daa_index,
				  IS_BIT_SET(data->cr_enabled, index));
			i3c_rh850_dat_free(data, index);
			/* A write failure is logged, the entry is free either way */
			(void)i3c_rh850_dat_write(dev, index);
			index = daa_index;
		}

		data->dat[index].master_request_accept =
			(I3C_BCR_DEVICE_ROLE(target->bcr) ==
			 I3C_BCR_DEVICE_ROLE_I3C_CONTROLLER_CAPABLE);
		data->dat[index].ibi_payload =
			((target->bcr & I3C_BCR_IBI_PAYLOAD_HAS_DATA_BYTE) != 0U);
	}

	/* Only the addresses change, the IBI and role request settings are kept. */
	old_entry = data->dat[index];
	data->dat[index].static_address = target->static_addr;
	data->dat[index].dynamic_address = target->dynamic_addr;

	ret = i3c_rh850_dat_write(dev, index);
	if (ret != 0) {
		data->dat[index] = old_entry;
		if (data->daa_entry != 0U) {
			/* The reserved entry is released at the end of DAA */
			target->controller_priv = NULL;
		}
		goto unlock;
	}

	target->controller_priv = I3C_RH850_DAT_PRIV(index);

	LOG_DBG("%s: DAT %u: I3C DA 0x%02x -> 0x%02x", dev->name, index, old_dyn_addr,
		target->dynamic_addr);

unlock:
	k_mutex_unlock(&data->bus_lock);

	return ret;
}

static int i3c_rh850_detach_i3c_device(const struct device *dev,
					 struct i3c_device_desc *target)
{
	struct i3c_rh850_data *data = dev->data;
	uint8_t index;
	int ret = 0;

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	if (i3c_rh850_dat_i3c_lookup(data, target, target->dynamic_addr, &index)) {
		/* Release the entry even if the hardware write fails. */
		i3c_rh850_dat_free(data, index);
		ret = i3c_rh850_dat_write(dev, index);
		LOG_DBG("%s: DAT %u: released", dev->name, index);
	}

	target->controller_priv = NULL;

	k_mutex_unlock(&data->bus_lock);

	return ret;
}

static int i3c_rh850_attach_i2c_device(const struct device *dev,
					 struct i3c_i2c_device_desc *target)
{
	struct i3c_rh850_data *data = dev->data;
	uint8_t index;
	int ret;

	/* The subsystem rejects descriptors that are attached, so controller_priv is stale. */
	target->controller_priv = NULL;

	if (target->addr > I3C_MAX_ADDR) {
		LOG_ERR("%s: 10-bit I2C address 0x%03x is not supported", dev->name, target->addr);
		return -ENOTSUP;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	/* The descriptor is in the attached list already */
	ret = i3c_rh850_timing_update(dev, true);
	if (ret != 0) {
		goto unlock;
	}

	ret = i3c_rh850_dat_alloc(data, I3C_DEVICE_PROTOCOL_I2C, &index);
	if (ret != 0) {
		LOG_ERR("%s: no free DAT entry for I2C device 0x%02x", dev->name, target->addr);
		goto unlock;
	}

	data->dat[index] = (i3c_device_table_cfg_t){
		.static_address = (uint8_t)target->addr,
		.dynamic_address = 0U,
		.device_protocol = I3C_DEVICE_PROTOCOL_I2C,
		.ibi_accept = false,
		.master_request_accept = false,
		.ibi_payload = false,
	};

	ret = i3c_rh850_dat_write(dev, index);
	if (ret != 0) {
		i3c_rh850_dat_free(data, index);
		goto unlock;
	}

	target->controller_priv = I3C_RH850_DAT_PRIV(index);

	LOG_DBG("%s: DAT %u: I2C 0x%02x", dev->name, index, target->addr);

unlock:
	k_mutex_unlock(&data->bus_lock);

	return ret;
}

static int i3c_rh850_detach_i2c_device(const struct device *dev,
					 struct i3c_i2c_device_desc *target)
{
	struct i3c_rh850_data *data = dev->data;
	uint8_t index;
	int timing_ret;
	int ret = 0;

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	if (i3c_rh850_dat_index_get(data, target->controller_priv, &index) ||
	    ((target->addr <= I3C_MAX_ADDR) &&
	     i3c_rh850_dat_find(data, I3C_DEVICE_PROTOCOL_I2C, false, (uint8_t)target->addr,
				  &index))) {
		/* Release the entry even if the hardware write fails. */
		i3c_rh850_dat_free(data, index);
		ret = i3c_rh850_dat_write(dev, index);
		LOG_DBG("%s: DAT %u: released", dev->name, index);
	}

	target->controller_priv = NULL;

	/* The descriptor is off the attached list already */
	timing_ret = i3c_rh850_timing_update(dev, true);
	if (ret == 0) {
		ret = timing_ret;
	}

	k_mutex_unlock(&data->bus_lock);

	return ret;
}

/*
 * Wait for the HAL callback of the operation started last and check that it reports the
 * expected event. HAL has no abort: after a callback timeout, an SCL timeout or an internal
 * error it stays busy, so the RI3C is restarted. Caller holds bus_lock.
 */
static int i3c_rh850_op_wait(const struct device *dev, i3c_event_t expected,
			       k_timeout_t timeout)
{
	struct i3c_rh850_data *data = dev->data;
	int ret;

	if (k_sem_take(&data->complete, timeout) != 0) {
		LOG_ERR("%s: no completion from HAL", dev->name);
		ret = -ETIMEDOUT;
	} else if (data->event == I3C_EVENT_TIMEOUT_DETECTED) {
		LOG_ERR("%s: SCL timeout", dev->name);
		ret = -ETIMEDOUT;
	} else if (data->event == I3C_EVENT_INTERNAL_ERROR) {
		LOG_ERR("%s: internal error", dev->name);
		ret = -EIO;
	} else if (data->event != expected) {
		LOG_ERR("%s: event %d, expected %d", dev->name, data->event, expected);
		ret = -EIO;
	} else {
		return 0;
	}

	i3c_rh850_bus_recover(dev);

	return ret;
}

/*
 * Status of a completed command. A read that the target ends early with the T-bit is complete
 * with the bytes received.
 */
static int i3c_rh850_event_status_to_errno(const struct device *dev, bool rnw)
{
	const struct i3c_rh850_data *data = dev->data;

	switch (data->event_status) {
	case I3C_EVENT_STATUS_SUCCESS:
		return 0;
	case I3C_EVENT_STATUS_ABORTED:
		if (rnw && (data->transfer_size > 0U)) {
			return 0;
		}
		return -ECANCELED;
	case I3C_EVENT_STATUS_OVERFLOW:
		return -ENOBUFS;
	case I3C_EVENT_STATUS_NOT_SUPPORTED:
		return -ENOTSUP;
	case I3C_EVENT_STATUS_NACK:
		LOG_DBG("%s: NACK", dev->name);
		return -EIO;
	default:
		LOG_ERR("%s: transfer error 0x%x", dev->name, data->event_status);
		return -EIO;
	}
}

/*
 * Send one CCC with fsp_api->commandSend() and wait for it. held is true when the previous
 * command ended with a repeated start, as for i3c_rh850_msg_xfer(). Caller holds bus_lock.
 */
static int i3c_rh850_command_send(const struct device *dev, uint8_t id, uint8_t *buf,
				    size_t len, bool rnw, bool restart, bool held,
				    size_t *num_xfer)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	i3c_command_descriptor_t cmd = {
		.command_code = id,
		.p_buffer = buf,
		.length = (uint32_t)len,
		.restart = restart,
		.rnw = rnw,
	};
	fsp_err_t err;
	int ret;

	*num_xfer = 0U;
	k_sem_reset(&data->complete);

	err = config->fsp_api->commandSend(&data->fsp_ctrl, &cmd);
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: CCC 0x%02x send failed: %d", dev->name, id, err);
		if (held) {
			i3c_rh850_bus_recover(dev);
		}
		return i3c_rh850_fsp_err_to_errno(err);
	}

	ret = i3c_rh850_op_wait(dev, I3C_EVENT_COMMAND_COMPLETE, I3C_RH850_OP_TIMEOUT);
	if (ret != 0) {
		return ret;
	}

	*num_xfer = MIN(data->transfer_size, len);

	return i3c_rh850_event_status_to_errno(dev, rnw);
}

/*
 * Entry that addresses a target by its dynamic address, for a direct CCC or a private
 * transfer: the I3C entry with this dynamic address, else the extended entry, which
 * the caller writes before the first command.
 */
static uint32_t i3c_rh850_dyn_addr_index(const struct i3c_rh850_data *data, uint8_t addr)
{
	uint8_t index;

	if (i3c_rh850_dat_find(data, I3C_DEVICE_PROTOCOL_I3C, true, addr, &index)) {
		return index;
	}

	return I3C_DEVICE_INDEX_EXTENDED_DEVICE;
}

/* Write the extended entry for a target that has no DAT entry. Caller holds bus_lock. */
static int i3c_rh850_ext_entry_set(const struct device *dev, uint8_t static_addr,
				     uint8_t dyn_addr)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	const i3c_device_table_cfg_t entry = {
		.static_address = static_addr,
		.dynamic_address = dyn_addr,
		.device_protocol = I3C_DEVICE_PROTOCOL_I3C,
	};
	fsp_err_t err;

	err = config->fsp_api->masterDeviceTableSet(&data->fsp_ctrl,
						    I3C_DEVICE_INDEX_EXTENDED_DEVICE, &entry);
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: extended entry write failed: %d", dev->name, err);
		return i3c_rh850_fsp_err_to_errno(err);
	}

	return 0;
}

static int i3c_rh850_ccc_broadcast(const struct device *dev, struct i3c_ccc_payload *payload,
				     i3c_bitrate_mode_t mode)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	fsp_err_t err;
	int ret;

	/* The defining byte, if any, is the first byte of ccc.data. */
	err = config->fsp_api->deviceSelect(&data->fsp_ctrl, 0U, mode);
	if (err != FSP_SUCCESS) {
		return i3c_rh850_fsp_err_to_errno(err);
	}

	ret = i3c_rh850_command_send(dev, payload->ccc.id, payload->ccc.data,
				       payload->ccc.data_len, false, false, false,
				       &payload->ccc.num_xfer);
	if (ret == 0) {
		payload->ccc.err = I3C_ERROR_CE_NONE;
	} else if ((ret == -EIO) && (data->event_status == I3C_EVENT_STATUS_NACK)) {
		/* No target acknowledged the broadcast address */
		payload->ccc.err = I3C_ERROR_CE2;
	} else {
		payload->ccc.err = I3C_ERROR_CE_UNKNOWN;
	}

	return ret;
}

/*
 * SETDASA through the address assignment command: the RI3C sends SETDASA to the static
 * address of the entry and assigns its dynamic address. i3c_bus_setdasa() attaches the target
 * with its static address first and reattaches it only when the new address differs, so the
 * dynamic address is written into the entry here. The BCR is not read, so MSDCTn is not
 * updated for this target.
 */
static int i3c_rh850_ccc_setdasa(const struct device *dev,
				   struct i3c_ccc_target_payload *tgt)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	const uint8_t static_addr = tgt->addr;
	uint8_t dyn_addr;
	i3c_device_table_cfg_t old_entry = {0};
	uint32_t index;
	uint8_t dat_index;
	fsp_err_t err;
	int ret;

	tgt->num_xfer = 0U;

	if ((tgt->rnw != 0U) || (tgt->data == NULL) || (tgt->data_len != 1U)) {
		return -EINVAL;
	}

	/* The new address is left-justified */
	dyn_addr = tgt->data[0] >> 1;

	if (i3c_rh850_dat_find(data, I3C_DEVICE_PROTOCOL_I3C, false, static_addr, &dat_index)) {
		index = dat_index;
		old_entry = data->dat[dat_index];
		data->dat[dat_index].dynamic_address = dyn_addr;
		ret = i3c_rh850_dat_write(dev, dat_index);
	} else {
		index = I3C_DEVICE_INDEX_EXTENDED_DEVICE;
		ret = i3c_rh850_ext_entry_set(dev, static_addr, dyn_addr);
	}

	if (ret != 0) {
		goto restore;
	}

	k_sem_reset(&data->complete);

	/* HAL requires a device count of 0 for SETDASA */
	err = config->fsp_api->dynamicAddressAssignmentStart(
		&data->fsp_ctrl, I3C_ADDRESS_ASSIGNMENT_MODE_SETDASA, index, 0U);
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: SETDASA start failed: %d", dev->name, err);
		ret = i3c_rh850_fsp_err_to_errno(err);
		goto restore;
	}

	ret = i3c_rh850_op_wait(dev, I3C_EVENT_ADDRESS_ASSIGNMENT_COMPLETE,
				  I3C_RH850_OP_TIMEOUT);
	if (ret == 0) {
		ret = i3c_rh850_event_status_to_errno(dev, false);
	}

	if (ret == 0) {
		tgt->num_xfer = 1U;
		tgt->err = I3C_ERROR_CE_NONE;
		return 0;
	}

restore:
	tgt->err = I3C_ERROR_CE_UNKNOWN;

	if (index != I3C_DEVICE_INDEX_EXTENDED_DEVICE) {
		data->dat[index] = old_entry;
		(void)i3c_rh850_dat_write(dev, (uint8_t)index);
	}

	return ret;
}

/*
 * Direct CCC: one command per target, with a repeated start between targets. The extended
 * entry is written once before the first command, because each entry write pulses the internal
 * reset, so at most one target without a DAT entry is allowed per call.
 */
static int i3c_rh850_ccc_direct(const struct device *dev, struct i3c_ccc_payload *payload)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	const size_t num = payload->targets.num_targets;
	uint8_t ext_addr = 0U;
	bool held = false;
	fsp_err_t err;
	int ret;

	for (size_t i = 0U; i < num; i++) {
		const struct i3c_ccc_target_payload *tgt = &payload->targets.payloads[i];

		if ((tgt->data_len > I3C_RH850_XFER_LEN_MAX) ||
		    ((tgt->data_len > 0U) && (tgt->data == NULL))) {
			return -EINVAL;
		}

		if (i3c_rh850_dyn_addr_index(data, tgt->addr) !=
		    I3C_DEVICE_INDEX_EXTENDED_DEVICE) {
			continue;
		}

		if ((ext_addr != 0U) && (ext_addr != tgt->addr)) {
			LOG_ERR("%s: CCC 0x%02x: more than one target without DAT entry",
				dev->name, payload->ccc.id);
			return -ENODEV;
		}

		ext_addr = tgt->addr;
	}

	if (ext_addr != 0U) {
		ret = i3c_rh850_ext_entry_set(dev, 0U, ext_addr);
		if (ret != 0) {
			return ret;
		}
	}

	for (size_t i = 0U; i < num; i++) {
		struct i3c_ccc_target_payload *tgt = &payload->targets.payloads[i];
		const bool restart = i < (num - 1U);

		err = config->fsp_api->deviceSelect(&data->fsp_ctrl,
						    i3c_rh850_dyn_addr_index(data, tgt->addr),
						    I3C_BITRATE_MODE_I3C_SDR0_STDBR);
		if (err != FSP_SUCCESS) {
			if (held) {
				i3c_rh850_bus_recover(dev);
			}
			return i3c_rh850_fsp_err_to_errno(err);
		}

		ret = i3c_rh850_command_send(dev, payload->ccc.id, tgt->data, tgt->data_len,
					       tgt->rnw != 0U, restart, held, &tgt->num_xfer);
		tgt->err = (ret == 0) ? I3C_ERROR_CE_NONE : I3C_ERROR_CE_UNKNOWN;
		if (ret != 0) {
			LOG_DBG("%s: CCC 0x%02x to 0x%02x failed: %d", dev->name,
				payload->ccc.id, tgt->addr, ret);
			return ret;
		}

		held = restart;
	}

	return 0;
}

/*
 * Broadcast DISEC of all events, after the push-pull SCL has been clamped to its lowest rate for an
 * I2C device that does not tolerate it. SDR4, the slowest mode, uses four times the extended
 * periods: 397 kHz instead of 1.59 MHz, within the Fm rate. Its low period of 1.26 us is still
 * 40 ns below t_LOW min of I2C Fm. A failure is only logged. Caller holds bus_lock.
 */
static void i3c_rh850_events_disable(const struct device *dev)
{
	struct i3c_ccc_events events = {
		.events = I3C_CCC_EVT_INTR | I3C_CCC_EVT_CR | I3C_CCC_EVT_HJ,
	};
	struct i3c_ccc_payload payload = {
		.ccc.id = I3C_CCC_DISEC(true),
		.ccc.data = &events.events,
		.ccc.data_len = sizeof(events.events),
	};
	int ret;

	ret = i3c_rh850_ccc_broadcast(dev, &payload, I3C_BITRATE_MODE_I3C_SDR4_EXTBR_X4);
	if (ret != 0) {
		/* Also when there is no target on the bus */
		LOG_DBG("%s: DISEC broadcast: %d", dev->name, ret);
	}
}

/*
 * i3c_device_controller_handoff() disables the events of all targets before GETACCCR, and
 * i3c_rh850_timing_apply() before I3C traffic is refused. Enable them again after a failed
 * handoff or when I3C traffic is possible again, for the targets that ibi_enable() or a takeover
 * enabled. A failure is only logged. Caller holds bus_lock.
 */
static void i3c_rh850_events_restore(const struct device *dev)
{
	struct i3c_rh850_data *data = dev->data;
	int ret;

	/* Also restarts the RI3C when the failed command needs it */
	ret = i3c_rh850_ctrl_ready(dev);
	if (ret != 0) {
		LOG_ERR("%s: events not enabled again: %d", dev->name, ret);
		return;
	}

	for (uint8_t i = 0U; i < I3C_RH850_DAT_NUM; i++) {
		struct i3c_ccc_events events = {
			.events = (uint8_t)((data->dat[i].ibi_accept ? I3C_CCC_EVT_INTR : 0U) |
					    (IS_BIT_SET(data->cr_enabled, i) ? I3C_CCC_EVT_CR
									     : 0U)),
		};
		struct i3c_ccc_target_payload tgt = {
			.addr = data->dat[i].dynamic_address,
			.data = &events.events,
			.data_len = sizeof(events.events),
		};
		struct i3c_ccc_payload payload = {
			.ccc.id = I3C_CCC_ENEC(false),
			.targets.payloads = &tgt,
			.targets.num_targets = 1U,
		};

		if ((events.events == 0U) || (tgt.addr == 0U)) {
			continue;
		}

		ret = i3c_rh850_ccc_direct(dev, &payload);
		if (ret != 0) {
			LOG_WRN("%s: events of 0x%02x not enabled again: %d", dev->name, tgt.addr,
				ret);
		}
	}
}

#ifdef CONFIG_I3C_TARGET
static int i3c_rh850_target_bcr_check(const struct device *dev, uint8_t bcr, bool sec_ctrl);
static void i3c_rh850_target_cfg_set(struct i3c_rh850_data *data);

/*
 * Enter the target role if the last GETACCCR handed the controller role over. At the end of the
 * command HAL switches to its slave state when the RI3C reports the target role, and resets the
 * RI3C internally, which keeps the device address table and the target identity.
 * fsp_api->deviceSelect() fails in the slave state only, so it tells which role HAL is in.
 *
 * HAL also clears the BCR of the target on this switch, so the target would report BCR 0 and
 * could raise neither an IBI nor a controller role request: the target configuration is
 * written again. fsp_api->deviceCfgSet() writes the target address, PID, BCR and DCR for SLAVE
 * only (the controller dynamic address for MAIN_MASTER), so fsp_cfg.device_type switches to
 * SLAVE first, with the controller address as dynamic address and the identity of the
 * devicetree node. A restart then opens the RI3C in the target role. The DAT copy is kept for
 * a later restart. Caller holds bus_lock.
 */
static bool i3c_rh850_target_role_enter(const struct device *dev)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	fsp_err_t err;

	err = config->fsp_api->deviceSelect(&data->fsp_ctrl, 0U, I3C_BITRATE_MODE_I3C_SDR0_STDBR);
	if (err != FSP_ERR_INVALID_MODE) {
		return false;
	}

	if (data->fsp_cfg.device_type == I3C_DEVICE_TYPE_MAIN_MASTER) {
		const uint8_t bcr = data->config_target.bcr;
		const bool sec_ctrl = (I3C_BCR_DEVICE_ROLE(bcr) ==
				       I3C_BCR_DEVICE_ROLE_I3C_CONTROLLER_CAPABLE);

		/* HAL refuses a BCR whose role does not match secondary_master_enable */
		if (i3c_rh850_target_bcr_check(dev, bcr, sec_ctrl) == 0) {
			i3c_rh850_target_da_set(data, data->fsp_dev_cfg.dynamic_address);
			data->fsp_cfg.device_type = I3C_DEVICE_TYPE_SLAVE;
			data->fsp_ext.secondary_master_enable = sec_ctrl;
			i3c_rh850_target_cfg_set(data);
		}
	}

	/* After the address, config_get() reports the same one at any point of the switch */
	data->common.ctrl_config.is_secondary = true;

	if (data->fsp_cfg.device_type == I3C_DEVICE_TYPE_SLAVE) {
		data->fsp_dev_cfg.dynamic_address = data->config_target.dynamic_addr;
		err = config->fsp_api->deviceCfgSet(&data->fsp_ctrl, &data->fsp_dev_cfg);
		if (err != FSP_SUCCESS) {
			LOG_ERR("%s: target configuration restore failed: %d", dev->name, err);
		}
	}

	(void)i3c_rh850_target_rx_arm(dev);

	return true;
}

/*
 * After a handoff this device is a secondary controller with the identity in config_target.
 * Without a controller capable BCR with IBI request, a PID, MRL and MWL it could not take the
 * role back or be addressed. Caller holds bus_lock, under which the identity changes.
 */
static int i3c_rh850_handoff_id_check(const struct device *dev)
{
	const struct i3c_rh850_data *data = dev->data;
	const struct i3c_config_target *tgt = &data->config_target;

	if ((i3c_rh850_target_bcr_check(dev, tgt->bcr, true) != 0) || (tgt->pid == 0U) ||
	    (tgt->max_read_len < I3C_RH850_TGT_LEN_MIN) ||
	    (tgt->max_write_len < I3C_RH850_TGT_LEN_MIN)) {
		LOG_ERR("%s: handoff needs bcr 0x%02x, tgt-pid 0x%012llx, maximum-read %u, "
			"maximum-write %u", dev->name, tgt->bcr, tgt->pid, tgt->max_read_len,
			tgt->max_write_len);
		return -EINVAL;
	}

	return 0;
}

/*
 * GETACCCR to one target. The role follows the state of HAL, not the command status, because
 * HAL switches on the role reported by the RI3C alone. A command that succeeded without a
 * switch fails. When the role is kept, the events of the targets are enabled again.
 */
static int i3c_rh850_ccc_getacccr(const struct device *dev, struct i3c_ccc_payload *payload)
{
	struct i3c_rh850_data *data = dev->data;
	const uint8_t addr = payload->targets.payloads[0].addr;
	int ret;

	if (payload->targets.payloads[0].rnw == 0U) {
		return -EINVAL;
	}

	ret = i3c_rh850_handoff_id_check(dev);
	if (ret != 0) {
		i3c_rh850_events_restore(dev);
		return ret;
	}

	ret = i3c_rh850_ccc_direct(dev, payload);

	if (data->started && i3c_rh850_target_role_enter(dev)) {
		LOG_DBG("%s: controller role handed to 0x%02x", dev->name, addr);
	} else {
		if (ret == 0) {
			LOG_ERR("%s: 0x%02x did not take the controller role", dev->name, addr);
			ret = -EIO;
		}
		i3c_rh850_events_restore(dev);
	}

	return ret;
}
#endif /* CONFIG_I3C_TARGET */

static int i3c_rh850_do_ccc(const struct device *dev, struct i3c_ccc_payload *payload)
{
	struct i3c_rh850_data *data = dev->data;
	const uint8_t id = payload->ccc.id;
	const bool broadcast = i3c_ccc_is_payload_broadcast(payload);
	int ret;

	if (((payload->ccc.data_len > 0U) && (payload->ccc.data == NULL)) ||
	    (payload->ccc.data_len > I3C_RH850_XFER_LEN_MAX)) {
		return -EINVAL;
	}

	if (!broadcast &&
	    ((payload->targets.payloads == NULL) || (payload->targets.num_targets == 0U))) {
		return -EINVAL;
	}

	payload->ccc.num_xfer = 0U;

	/*
	 * Not supported: RSTACT and GETCAPS, direct CCCs with a defining byte (no field in the
	 * HAL command descriptor), ENTDAA (i3c_do_daa()), GETACCCR without the target role,
	 * where HAL does not follow the role change, and GETACCCR without IBI support, where this
	 * device could not request the role back.
	 */
	if ((id == I3C_CCC_RSTACT(true)) || (id == I3C_CCC_RSTACT(false)) ||
	    (id == I3C_CCC_GETCAPS) || (id == I3C_CCC_ENTDAA) ||
	    ((id == I3C_CCC_GETACCCR) &&
	     (!IS_ENABLED(CONFIG_I3C_TARGET) || !IS_ENABLED(CONFIG_I3C_USE_IBI))) ||
	    (!broadcast && (payload->ccc.data_len > 0U))) {
		LOG_DBG("%s: CCC 0x%02x is not supported", dev->name, id);
		return -ENOTSUP;
	}

	if (((id == I3C_CCC_SETDASA) || (id == I3C_CCC_GETACCCR)) &&
	    (payload->targets.num_targets != 1U)) {
		return -EINVAL;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	ret = i3c_rh850_i3c_ready(dev);
	if (ret != 0) {
		goto unlock;
	}

	if (broadcast) {
		ret = i3c_rh850_ccc_broadcast(dev, payload, I3C_BITRATE_MODE_I3C_SDR0_STDBR);
	} else if (id == I3C_CCC_SETDASA) {
		ret = i3c_rh850_ccc_setdasa(dev, &payload->targets.payloads[0]);
#ifdef CONFIG_I3C_TARGET
	} else if (id == I3C_CCC_GETACCCR) {
		ret = i3c_rh850_ccc_getacccr(dev, payload);
#endif
	} else {
		ret = i3c_rh850_ccc_direct(dev, payload);
	}

unlock:
	k_mutex_unlock(&data->bus_lock);

	return ret;
}

/*
 * Dynamic Address Assignment.
 *
 * The RI3C gives the k-th target that answers ENTDAA the dynamic address of entry start + k,
 * so a contiguous range of free entries is written with free addresses first. HAL reports the
 * PID, BCR and DCR of each target (ENTDAA_ADDRESS_PHASE) but not how many entries were used,
 * so the targets are counted in the callback. When the free entries are not contiguous, ENTDAA
 * runs once per range as long as a target answers for every entry of the range.
 */

/*
 * Address requested in the devicetree by a target. A target found by ENTDAA moves there only
 * after the last round, so its current address does not matter.
 */
static bool i3c_rh850_daa_addr_wanted(const struct device *dev, uint8_t addr)
{
	const struct i3c_rh850_config *config = dev->config;
	const struct i3c_dev_list *list = &config->common.dev_list;

	for (uint8_t i = 0U; i < list->num_i3c; i++) {
		if (list->i3c[i].init_dynamic_addr == addr) {
			return true;
		}
	}

	return false;
}

/*
 * Reserve the first contiguous range of free entries and write a free dynamic address into
 * each, skipping the addresses that the devicetree requests for other targets. On return,
 * *start and *num give the reserved entries, also on failure. Caller holds bus_lock.
 */
static int i3c_rh850_daa_prepare(const struct device *dev, uint8_t *start, uint8_t *num)
{
	struct i3c_rh850_data *data = dev->data;
	struct i3c_addr_slots *slots = &data->common.attached_dev.addr_slots;
	uint8_t index = 0U;
	uint8_t addr = 0U;

	while ((index < I3C_RH850_DAT_NUM) && IS_BIT_SET(data->dat_used, index)) {
		index++;
	}

	*start = index;
	*num = 0U;

	for (; (index < I3C_RH850_DAT_NUM) && !IS_BIT_SET(data->dat_used, index); index++) {
		do {
			addr = i3c_addr_slots_next_free_find(slots, addr + 1U);
		} while ((addr != 0U) && i3c_rh850_daa_addr_wanted(dev, addr));

		if (addr == 0U) {
			break;
		}

		data->dat_used |= (uint8_t)BIT(index);
		data->dat[index] = (i3c_device_table_cfg_t){
			.dynamic_address = addr,
			.device_protocol = I3C_DEVICE_PROTOCOL_I3C,
		};
		(*num)++;

		if (i3c_rh850_dat_write(dev, index) != 0) {
			return -EIO;
		}
	}

	return (*num == 0U) ? -ENOSPC : 0;
}

/*
 * Attach the target that ENTDAA placed in entry index. The target takes this entry, whose
 * MSDCTn holds the BCR written by ENTDAA, also when it was attached with another one. An entry
 * without an attached target stays in reserved, so that the next targets keep their entries.
 * Returns NULL when the target is not tracked; its address stays marked in use. Caller holds
 * bus_lock.
 */
static struct i3c_device_desc *i3c_rh850_daa_attach(const struct device *dev, uint8_t index,
						      const i3c_slave_info_t *info,
						      uint8_t *reserved)
{
	struct i3c_rh850_data *data = dev->data;
	struct i3c_addr_slots *slots = &data->common.attached_dev.addr_slots;
	const uint8_t dyn_addr = data->dat[index].dynamic_address;
	const uint64_t pid = sys_get_be48(info->pid);
	struct i3c_device_desc *desc = NULL;
	uint8_t helper_addr;
	int ret;

	/* Only the descriptor is used: the target already answers at dyn_addr. */
	ret = i3c_dev_list_daa_addr_helper(dev, pid, false, false, &desc, &helper_addr);
	if ((ret != 0) || (desc == NULL)) {
		LOG_ERR("%s: PID 0x%012llx at 0x%02x has no descriptor: %d", dev->name, pid,
			dyn_addr, ret);
		i3c_addr_slots_mark_i3c(slots, dyn_addr);
		return NULL;
	}

	desc->dynamic_addr = dyn_addr;
	desc->bcr = info->bcr_cfg.bcr;
	desc->dcr = info->dcr;

	data->daa_entry = index + 1U;
	ret = i3c_attach_i3c_device(desc);
	if (ret == -EALREADY) {
		/* Attached without an address, e.g. by the application */
		ret = i3c_reattach_i3c_device(desc, 0U);
	}
	data->daa_entry = 0U;

	if (ret != 0) {
		/* A failed write released the entry; it stays reserved until DAA ends */
		data->dat_used |= (uint8_t)BIT(index);
		LOG_ERR("%s: attach of PID 0x%012llx at 0x%02x failed: %d", dev->name, pid,
			dyn_addr, ret);
		i3c_addr_slots_mark_i3c(slots, dyn_addr);
		return NULL;
	}

	*reserved &= (uint8_t)~BIT(index);

	LOG_DBG("%s: PID 0x%012llx: DA 0x%02x, BCR 0x%02x, DCR 0x%02x", dev->name, pid, dyn_addr,
		desc->bcr, desc->dcr);

	return desc;
}

/* Move a target to the dynamic address requested in the devicetree, if it is free. */
static void i3c_rh850_daa_setnewda(const struct device *dev, struct i3c_device_desc *desc)
{
	struct i3c_rh850_data *data = dev->data;
	const uint8_t old_addr = desc->dynamic_addr;
	const uint8_t new_addr = desc->init_dynamic_addr;
	const struct i3c_ccc_address ccc_addr = {
		.addr = (uint8_t)(new_addr << 1),
	};
	int ret;

	if ((new_addr == 0U) || (new_addr == old_addr)) {
		return;
	}

	if (!i3c_addr_slots_is_free(&data->common.attached_dev.addr_slots, new_addr)) {
		LOG_WRN("%s: 0x%02x is in use, target keeps 0x%02x", dev->name, new_addr,
			old_addr);
		return;
	}

	ret = i3c_ccc_do_setnewda(desc, ccc_addr);
	if (ret != 0) {
		LOG_WRN("%s: SETNEWDA 0x%02x -> 0x%02x failed: %d", dev->name, old_addr, new_addr,
			ret);
		return;
	}

	desc->dynamic_addr = new_addr;

	ret = i3c_reattach_i3c_device(desc, old_addr);
	if (ret != 0) {
		LOG_ERR("%s: reattach at 0x%02x failed: %d", dev->name, new_addr, ret);
	}
}

/*
 * One ENTDAA over the first range of free entries. The reserved entries are added to *reserved
 * and are not released here, so that a further round takes other entries. The descriptors of
 * the attached targets are appended to descs. *full tells whether a target answered for every
 * entry. ENTDAA ends with a NACK of the broadcast address when fewer targets than reserved
 * entries answer, so a NACK is not an error. The targets reported before a failure have their
 * address and are attached as well. Caller holds bus_lock.
 */
static int i3c_rh850_daa_round(const struct device *dev, uint8_t *reserved,
				 struct i3c_device_desc **descs, uint8_t *num_descs, bool *full)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	uint8_t start = 0U;
	uint8_t num = 0U;
	uint8_t found;
	fsp_err_t err;
	int ret;

	*full = false;

	ret = i3c_rh850_i3c_ready(dev);
	if (ret != 0) {
		return ret;
	}

	ret = i3c_rh850_daa_prepare(dev, &start, &num);
	*reserved |= (uint8_t)(BIT_MASK(num) << start);
	if (ret != 0) {
		LOG_ERR("%s: no free DAT entry or address for DAA: %d", dev->name, ret);
		return ret;
	}

	data->daa_count = 0U;
	k_sem_reset(&data->complete);

	err = config->fsp_api->dynamicAddressAssignmentStart(
		&data->fsp_ctrl, I3C_ADDRESS_ASSIGNMENT_MODE_ENTDAA, start, num);
	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: ENTDAA start failed: %d", dev->name, err);
		return i3c_rh850_fsp_err_to_errno(err);
	}

	ret = i3c_rh850_op_wait(dev, I3C_EVENT_ADDRESS_ASSIGNMENT_COMPLETE,
				  I3C_RH850_OP_TIMEOUT);
	if ((ret == 0) && (data->event_status != I3C_EVENT_STATUS_NACK)) {
		ret = i3c_rh850_event_status_to_errno(dev, false);
	}

	found = MIN(data->daa_count, num);

	LOG_DBG("%s: ENTDAA from DAT %u: %u of %u targets, status 0x%x", dev->name, start, found,
		num, data->event_status);

	for (uint8_t k = 0U; k < found; k++) {
		struct i3c_device_desc *desc = i3c_rh850_daa_attach(dev, (uint8_t)(start + k),
								      &data->daa[k], reserved);

		/* At most one per DAT entry: each attached target keeps its entry */
		if (desc != NULL) {
			descs[*num_descs] = desc;
			(*num_descs)++;
		}
	}

	*full = (found == num);

	return ret;
}

static int i3c_rh850_do_daa(const struct device *dev)
{
	struct i3c_rh850_data *data = dev->data;
	struct i3c_device_desc *descs[I3C_RH850_DAT_NUM] = {NULL};
	uint8_t num_descs = 0U;
	uint8_t reserved = 0U;
	bool full = false;
	int ret;

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	/* More targets may wait when a range was filled and free entries remain */
	do {
		ret = i3c_rh850_daa_round(dev, &reserved, descs, &num_descs, &full);
	} while ((ret == 0) && full && (data->dat_used != BIT_MASK(I3C_RH850_DAT_NUM)));

	/* Entries still reserved: no target answered, or the target is not tracked. */
	for (uint8_t i = 0U; i < I3C_RH850_DAT_NUM; i++) {
		if (IS_BIT_SET(reserved, i)) {
			i3c_rh850_dat_free(data, i);
			(void)i3c_rh850_dat_write(dev, i);
		}
	}

	for (uint8_t k = 0U; k < num_descs; k++) {
		i3c_rh850_daa_setnewda(dev, descs[k]);
	}

	k_mutex_unlock(&data->bus_lock);

	return ret;
}

/*
 * Private transfers.
 *
 * A write without I3C_MSG_STOP followed by a write without I3C_MSG_RESTART continues the same
 * data phase: such messages are copied into the concatenation buffer and sent as one HAL command.
 * Reads cannot be merged this way. Every other message is one HAL command to the selected entry.
 * A command whose last message has no I3C_MSG_STOP ends with a repeated start, except the last
 * one, which always ends with STOP so that the bus is released. A command that begins with a START
 * sends the broadcast address first, unless its message has I3C_MSG_NBCH. It is not sent after a
 * repeated start.
 */

BUILD_ASSERT((I2C_MSG_RW_MASK == I3C_MSG_RW_MASK) && (I2C_MSG_READ == I3C_MSG_READ) &&
		     (I2C_MSG_STOP == I3C_MSG_STOP) && (I2C_MSG_RESTART == I3C_MSG_RESTART),
	     "I2C and I3C message flags differ");

/* A message with flags continues the data phase of the one with prev before it. */
static bool i3c_rh850_msg_joins(uint8_t prev, uint8_t flags)
{
	return ((prev & I3C_MSG_STOP) == 0U) && ((flags & I3C_MSG_RESTART) == 0U) &&
	       (((prev ^ flags) & I3C_MSG_RW_MASK) == 0U);
}

/*
 * Add a message of len bytes to the run_len bytes of the messages it continues. Only writes are
 * merged, up to what fits in the concatenation buffer and in one command.
 */
static int i3c_rh850_msg_join_check(const struct device *dev, uint8_t flags, uint32_t len,
				      uint32_t *run_len)
{
	const struct i3c_rh850_config *config = dev->config;
	const uint32_t max = MIN(config->concat_buf_size, I3C_RH850_XFER_LEN_MAX);

	if ((flags & I3C_MSG_RW_MASK) == I3C_MSG_READ) {
		LOG_ERR("%s: reads without RESTART or STOP between them are not supported",
			dev->name);
		return -ENOTSUP;
	}

	if ((*run_len > max) || (len > (max - *run_len))) {
		LOG_ERR("%s: merged write above %u bytes, see zephyr,concat-buf-size", dev->name,
			max);
		return -ENOTSUP;
	}

	*run_len += len;

	return 0;
}

/* Data phase of len bytes at scl_hz, plus the margin of the other operations. */
static k_timeout_t i3c_rh850_xfer_timeout(uint32_t len, uint32_t scl_hz)
{
	const uint64_t bits = (uint64_t)len * I3C_RH850_SCL_PER_BYTE;

	return K_MSEC(I3C_RH850_OP_TIMEOUT_MS +
		      (uint32_t)DIV_ROUND_UP(bits * MSEC_PER_SEC, scl_hz));
}

/*
 * Send one message to the selected entry and wait for it. held is true when the previous
 * message ended with a repeated start: HAL then waits for this command with the bus held, so
 * if it cannot be started, the RI3C is restarted to release the bus. Caller holds bus_lock.
 */
static int i3c_rh850_msg_xfer(const struct device *dev, uint8_t *buf, uint32_t len, bool rnw,
				bool restart, bool held, uint32_t scl_hz, uint32_t *num_xfer)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	fsp_err_t err;
	int ret;

	*num_xfer = 0U;
	data->event_status = I3C_EVENT_STATUS_SUCCESS;
	k_sem_reset(&data->complete);

	if (rnw) {
		err = config->fsp_api->read(&data->fsp_ctrl, buf, len, restart);
	} else {
		err = config->fsp_api->write(&data->fsp_ctrl, buf, len, restart);
	}

	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: %s start failed: %d", dev->name, rnw ? "read" : "write", err);
		if (held) {
			i3c_rh850_bus_recover(dev);
		}
		return i3c_rh850_fsp_err_to_errno(err);
	}

	ret = i3c_rh850_op_wait(dev, rnw ? I3C_EVENT_READ_COMPLETE : I3C_EVENT_WRITE_COMPLETE,
				  i3c_rh850_xfer_timeout(len, scl_hz));
	if (ret != 0) {
		return ret;
	}

	*num_xfer = MIN(data->transfer_size, len);

	return i3c_rh850_event_status_to_errno(dev, rnw);
}

/*
 * Send the broadcast address before the next command or not. HAL sets it in fsp_api->enable()
 * only, for all transfers. It has to be off outside of I3C private transfers: the RI3C also sends
 * it before I2C transfers, and I2C devices do not ACK it. The HAL interrupt handlers change other
 * bits of BCTL. Caller holds bus_lock.
 */
static void i3c_rh850_broadcast_header_set(struct i3c_rh850_data *data, bool enable)
{
	unsigned int key = irq_lock();

	data->fsp_ctrl.p_reg->BCTL_b.INCBA = enable ? 1U : 0U;
	irq_unlock(key);
}

/*
 * A target without a DAT entry is addressed through the extended entry. A read
 * that the target ends early with the T-bit completes with num_xfer below len.
 */
static int i3c_rh850_i3c_xfers(const struct device *dev, struct i3c_device_desc *target,
				 struct i3c_msg *msgs, uint8_t num_msgs)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	bool held = false;
	uint32_t run_len = 0U;
	uint32_t index;
	uint8_t last;
	fsp_err_t err;
	int ret = 0;

	if (num_msgs == 0U) {
		return 0;
	}

	if ((msgs == NULL) || (target->dynamic_addr == 0U)) {
		return -EINVAL;
	}

	for (uint8_t i = 0U; i < num_msgs; i++) {
		if ((msgs[i].flags & I3C_MSG_HDR) != 0U) {
			return -ENOTSUP;
		}

		/* One command moves 1 to XFER_LENGTH data bytes */
		if ((msgs[i].buf == NULL) || (msgs[i].len == 0U) ||
		    (msgs[i].len > I3C_RH850_XFER_LEN_MAX)) {
			return -EINVAL;
		}

		if ((i > 0U) && i3c_rh850_msg_joins(msgs[i - 1U].flags, msgs[i].flags)) {
			ret = i3c_rh850_msg_join_check(dev, msgs[i].flags, msgs[i].len,
							 &run_len);
			if (ret != 0) {
				return ret;
			}
		} else {
			run_len = msgs[i].len;
		}

		msgs[i].num_xfer = 0U;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	ret = i3c_rh850_i3c_ready(dev);
	if (ret != 0) {
		goto unlock;
	}

	index = i3c_rh850_dyn_addr_index(data, target->dynamic_addr);
	if (index == I3C_DEVICE_INDEX_EXTENDED_DEVICE) {
		ret = i3c_rh850_ext_entry_set(dev, 0U, target->dynamic_addr);
		if (ret != 0) {
			goto unlock;
		}
	}

	err = config->fsp_api->deviceSelect(&data->fsp_ctrl, index,
					    I3C_BITRATE_MODE_I3C_SDR0_STDBR);
	if (err != FSP_SUCCESS) {
		ret = i3c_rh850_fsp_err_to_errno(err);
		goto unlock;
	}

	/* Messages first to last are sent as one command */
	for (uint8_t first = 0U; first < num_msgs; first = last + 1U) {
		const bool rnw = (msgs[first].flags & I3C_MSG_RW_MASK) == I3C_MSG_READ;
		uint8_t *buf = msgs[first].buf;
		uint32_t len = msgs[first].len;
		uint8_t flags = msgs[first].flags;
		uint32_t num_xfer;
		bool restart;

		last = first;
		while (((last + 1U) < num_msgs) &&
		       i3c_rh850_msg_joins(msgs[last].flags, msgs[last + 1U].flags)) {
			last++;
			flags |= msgs[last].flags;
		}

		if (last > first) {
			len = 0U;
			for (uint8_t i = first; i <= last; i++) {
				memcpy(&config->concat_buf[len], msgs[i].buf, msgs[i].len);
				len += msgs[i].len;
			}
			buf = config->concat_buf;
		}

		restart = ((msgs[last].flags & I3C_MSG_STOP) == 0U) && (last < (num_msgs - 1U));

		i3c_rh850_broadcast_header_set(
			data, !held && ((msgs[first].flags & I3C_MSG_NBCH) == 0U));

		ret = i3c_rh850_msg_xfer(dev, buf, len, rnw, restart, held,
					   data->common.ctrl_config.scl.i3c, &num_xfer);

		for (uint8_t i = first; i <= last; i++) {
			msgs[i].num_xfer = MIN(num_xfer, msgs[i].len);
			num_xfer -= msgs[i].num_xfer;
			msgs[i].err = (ret == 0) ? I3C_ERROR_CE_NONE : I3C_ERROR_CE_UNKNOWN;
		}

		if (ret != 0) {
			if ((ret == -EIO) && (data->event_status == I3C_EVENT_STATUS_NACK) &&
			    ((flags & I3C_MSG_NOACK_EXPECTED) != 0U)) {
				ret = -ENODATA;
			}
			LOG_DBG("%s: message %u to 0x%02x failed: %d", dev->name, first,
				target->dynamic_addr, ret);
			break;
		}

		held = restart;
	}

	/* After a failed restart the next one clears it */
	if (data->started) {
		i3c_rh850_broadcast_header_set(data, false);
	}

unlock:
	k_mutex_unlock(&data->bus_lock);

	return ret;
}

static struct i3c_device_desc *i3c_rh850_device_find(const struct device *dev,
							const struct i3c_device_id *id)
{
	const struct i3c_rh850_config *config = dev->config;

	return i3c_dev_list_find(&config->common.dev_list, id);
}

/*
 * Legacy I2C transfers to a device attached with i3c_attach_i2c_device(), at scl.i2c.
 *
 * Each HAL command starts with START or repeated START and the address. A write without
 * I2C_MSG_STOP followed by a write without I2C_MSG_RESTART continues the same data phase, so
 * such messages are copied into the concatenation buffer and sent as one command; reads cannot be
 * merged this way. Every other message is one command, which starts with a repeated START when
 * the message before it has no I2C_MSG_STOP.
 */
static int i3c_rh850_i2c_api_transfer(const struct device *dev, struct i2c_msg *msgs,
					uint8_t num_msgs, uint16_t addr)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	bool held = false;
	uint32_t run_len = 0U;
	uint32_t num_xfer;
	uint8_t index;
	uint8_t last;
	fsp_err_t err;
	int ret = 0;

	if (num_msgs == 0U) {
		return 0;
	}

	if (msgs == NULL) {
		return -EINVAL;
	}

	if (addr > I3C_MAX_ADDR) {
		return -ENOTSUP;
	}

	for (uint8_t i = 0U; i < num_msgs; i++) {
		if ((msgs[i].flags & I2C_MSG_ADDR_10_BITS) != 0U) {
			return -ENOTSUP;
		}

		/* One command moves 1 to XFER_LENGTH data bytes */
		if ((msgs[i].buf == NULL) || (msgs[i].len == 0U) ||
		    (msgs[i].len > I3C_RH850_XFER_LEN_MAX)) {
			return -EINVAL;
		}

		if ((i > 0U) && i3c_rh850_msg_joins(msgs[i - 1U].flags, msgs[i].flags)) {
			ret = i3c_rh850_msg_join_check(dev, msgs[i].flags, msgs[i].len,
							 &run_len);
			if (ret != 0) {
				return ret;
			}
		} else {
			run_len = msgs[i].len;
		}
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	ret = i3c_rh850_ctrl_ready(dev);
	if (ret != 0) {
		goto unlock;
	}

	if (!i3c_rh850_dat_find(data, I3C_DEVICE_PROTOCOL_I2C, false, (uint8_t)addr, &index)) {
		ret = -ENODEV;
		goto unlock;
	}

	err = config->fsp_api->deviceSelect(&data->fsp_ctrl, index, I3C_BITRATE_MODE_I2C_STDBR);
	if (err != FSP_SUCCESS) {
		ret = i3c_rh850_fsp_err_to_errno(err);
		goto unlock;
	}

	/* Messages first to last are sent as one command */
	for (uint8_t first = 0U; first < num_msgs; first = last + 1U) {
		const bool rnw = (msgs[first].flags & I2C_MSG_RW_MASK) == I2C_MSG_READ;
		uint8_t *buf = msgs[first].buf;
		uint32_t len = msgs[first].len;
		bool restart;

		last = first;
		while (((last + 1U) < num_msgs) &&
		       i3c_rh850_msg_joins(msgs[last].flags, msgs[last + 1U].flags)) {
			last++;
		}

		if (last > first) {
			len = 0U;
			for (uint8_t i = first; i <= last; i++) {
				memcpy(&config->concat_buf[len], msgs[i].buf, msgs[i].len);
				len += msgs[i].len;
			}
			buf = config->concat_buf;
		}

		restart = ((msgs[last].flags & I2C_MSG_STOP) == 0U) && (last < (num_msgs - 1U));

		ret = i3c_rh850_msg_xfer(dev, buf, len, rnw, restart, held,
					   data->common.ctrl_config.scl.i2c, &num_xfer);
		if (ret != 0) {
			LOG_DBG("%s: message %u to I2C 0x%02x failed: %d", dev->name, first, addr,
				ret);
			break;
		}

		held = restart;
	}

unlock:
	k_mutex_unlock(&data->bus_lock);

	return ret;
}

/* i2c_configure() does not check for a NULL member. The I2C SCL is set by i3c_configure(). */
static int i3c_rh850_i2c_api_configure(const struct device *dev, uint32_t dev_config)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(dev_config);

	return -ENOTSUP;
}

#ifdef CONFIG_I3C_USE_IBI
/*
 * The DAT entry selects whether the RI3C ACKs an IBI of the target (DVSIRRJ) and whether it
 * reads a payload after the ACK (DVIBIPL, which takes precedence over the BCR that ENTDAA stores
 * in MSDCTn). Both are set from the BCR when IBIs are enabled, because a target addressed by
 * SETDASA was attached before its BCR was read. The target is told with a direct ENEC or DISEC
 * of INTR, and of CR when it is controller capable.
 */
static int i3c_rh850_ibi_set(const struct device *dev, struct i3c_device_desc *target,
			       bool enable)
{
	struct i3c_rh850_data *data = dev->data;
	const bool cr_capable =
		(I3C_BCR_DEVICE_ROLE(target->bcr) == I3C_BCR_DEVICE_ROLE_I3C_CONTROLLER_CAPABLE);
	struct i3c_ccc_events events = {
		.events = (uint8_t)(I3C_CCC_EVT_INTR | (cr_capable ? I3C_CCC_EVT_CR : 0U)),
	};
	i3c_device_table_cfg_t old_entry;
	uint8_t index;
	int ret;

	if (enable && (i3c_device_is_ibi_capable(target) == 0)) {
		return -EINVAL;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	ret = enable ? i3c_rh850_i3c_ready(dev) : i3c_rh850_ctrl_ready(dev);
	if (ret != 0) {
		goto unlock;
	}

	if ((target->dynamic_addr == 0U) ||
	    !i3c_rh850_dat_i3c_lookup(data, target, target->dynamic_addr, &index)) {
		ret = -ENODEV;
		goto unlock;
	}

	old_entry = data->dat[index];

	if (enable) {
		data->dat[index].ibi_accept = true;
		data->dat[index].ibi_payload = (i3c_ibi_has_payload(target) != 0);
		data->dat[index].master_request_accept = cr_capable;

		ret = i3c_rh850_dat_write(dev, index);
		if (ret != 0) {
			data->dat[index] = old_entry;
			goto unlock;
		}

		ret = i3c_ccc_do_events_set(target, true, &events);
		if (ret != 0) {
			LOG_ERR("%s: ENEC to 0x%02x failed: %d", dev->name, target->dynamic_addr,
				ret);
			data->dat[index] = old_entry;
			(void)i3c_rh850_dat_write(dev, index);
		} else if (cr_capable) {
			data->cr_enabled |= (uint8_t)BIT(index);
		} else {
			/* No controller role request to enable */
		}
	} else {
		int dat_ret;

		/* While I3C traffic is refused, the events of all targets are disabled already */
		ret = data->pp_blocked ? 0 : i3c_ccc_do_events_set(target, false, &events);
		if (ret != 0) {
			LOG_ERR("%s: DISEC to 0x%02x failed: %d", dev->name, target->dynamic_addr,
				ret);
		}

		/* Reject IBIs in hardware even if the target did not take DISEC. */
		data->dat[index].ibi_accept = false;
		data->cr_enabled &= (uint8_t)~BIT(index);
		dat_ret = i3c_rh850_dat_write(dev, index);
		if (dat_ret != 0) {
			data->dat[index] = old_entry;
			ret = dat_ret;
		}
	}

unlock:
	k_mutex_unlock(&data->bus_lock);

	return ret;
}

static int i3c_rh850_ibi_enable(const struct device *dev, struct i3c_device_desc *target)
{
	return i3c_rh850_ibi_set(dev, target, true);
}

static int i3c_rh850_ibi_disable(const struct device *dev, struct i3c_device_desc *target)
{
	return i3c_rh850_ibi_set(dev, target, false);
}
#endif /* CONFIG_I3C_USE_IBI */

#endif /* CONFIG_I3C_CONTROLLER */

#ifdef CONFIG_I3C_TARGET

/* Payload bytes announced in GETMRL for an IBI when BCR[2] is set */
#ifdef CONFIG_I3C_USE_IBI
#define I3C_RH850_TGT_IBI_PAYLOAD MIN(CONFIG_I3C_IBI_MAX_PAYLOAD_SIZE, UINT8_MAX)
#else
#define I3C_RH850_TGT_IBI_PAYLOAD 0U
#endif

/*
 * BCR[5] (HDR capable in I3C v1.0, advanced capabilities in v1.1) and BCR[4] (bridge in v1.0,
 * virtual target in v1.1) must be 0: the RI3C is SDR only and answers no GETCAPS. The bit
 * positions are the same in both versions.
 */
#define I3C_RH850_TGT_BCR_UNSUPPORTED (I3C_BCR_ADV_CAPABILITIES | I3C_BCR_VIRTUAL_TARGET)

/*
 * fsp_api->deviceCfgSet() rejects a BCR whose role does not match secondary_master_enable, and
 * a secondary controller that is not IBI request capable.
 */
static int i3c_rh850_target_bcr_check(const struct device *dev, uint8_t bcr, bool sec_ctrl)
{
	const uint8_t role = sec_ctrl ? I3C_BCR_DEVICE_ROLE_I3C_CONTROLLER_CAPABLE
				      : I3C_BCR_DEVICE_ROLE_I3C_TARGET;

	if ((bcr & I3C_RH850_TGT_BCR_UNSUPPORTED) != 0U) {
		LOG_ERR("%s: BCR 0x%02x sets bit 4 or 5, not supported", dev->name, bcr);
		return -EINVAL;
	}

	if (I3C_BCR_DEVICE_ROLE(bcr) != role) {
		LOG_ERR("%s: BCR 0x%02x does not match the %s role", dev->name, bcr,
			sec_ctrl ? "secondary controller" : "target");
		return -EINVAL;
	}

	if (sec_ctrl && ((bcr & I3C_BCR_IBI_REQUEST_CAPABLE) == 0U)) {
		LOG_ERR("%s: secondary controller BCR 0x%02x is not IBI request capable",
			dev->name, bcr);
		return -EINVAL;
	}

	return 0;
}

/*
 * HAL slave configuration from config_target. The RI3C takes the response fields in
 * fsp_api->enable(), the addresses, PID, BCR and DCR in fsp_api->deviceCfgSet(). The response
 * fields not set here stay zero: no HDR mode, activity state 0, no GETMXDS limit.
 */
static void i3c_rh850_target_cfg_set(struct i3c_rh850_data *data)
{
	const struct i3c_config_target *tgt = &data->config_target;
	i3c_slave_command_response_info_t *resp = &data->fsp_ext.slave_command_response_info;
	i3c_device_cfg_t *dev_cfg = &data->fsp_dev_cfg;

	resp->inband_interrupt_enable = ((tgt->bcr & I3C_BCR_IBI_REQUEST_CAPABLE) != 0U);
	resp->hotjoin_request_enable = false;
	resp->write_length = tgt->max_write_len;
	resp->read_length = tgt->max_read_len;
	resp->ibi_payload_length = ((tgt->bcr & I3C_BCR_IBI_PAYLOAD_HAS_DATA_BYTE) != 0U)
					   ? I3C_RH850_TGT_IBI_PAYLOAD
					   : 0U;

	dev_cfg->static_address = tgt->static_addr;
	dev_cfg->dynamic_address = tgt->dynamic_addr;
	sys_put_be48(tgt->pid, dev_cfg->slave_info.pid);
	dev_cfg->slave_info.bcr_cfg.bcr = tgt->bcr;
	dev_cfg->slave_info.dcr = tgt->dcr;
}

/*
 * Set the target identity from cfg and the HAL slave configuration from it. The dynamic address
 * is kept: the HAL callback tracks it.
 */
static void i3c_rh850_target_id_set(struct i3c_rh850_data *data,
				      const struct i3c_config_target *cfg)
{
	struct i3c_config_target *tgt = &data->config_target;
	k_spinlock_key_t key = k_spin_lock(&data->cfg_lock);

	tgt->static_addr = cfg->static_addr;
	tgt->pid = cfg->pid;
	tgt->pid_random = cfg->pid_random;
	tgt->bcr = cfg->bcr;
	tgt->dcr = cfg->dcr;
	tgt->max_read_len = cfg->max_read_len;
	tgt->max_write_len = cfg->max_write_len;
	i3c_rh850_target_cfg_set(data);
	k_spin_unlock(&data->cfg_lock, key);
}

/*
 * Start in the target role. BCR[7:6] selects a target (00b) or a secondary controller (01b).
 * The bit rates are computed in both roles: HAL writes them for a secondary controller and
 * writes a zero standard bit rate for a target, which does not use it.
 */
static int i3c_rh850_target_init(const struct device *dev)
{
#ifdef CONFIG_I3C_CONTROLLER
	const struct i3c_rh850_config *config = dev->config;
#endif
	struct i3c_rh850_data *data = dev->data;
	const struct i3c_config_target *tgt = &data->config_target;
	const bool sec_ctrl =
		(I3C_BCR_DEVICE_ROLE(tgt->bcr) == I3C_BCR_DEVICE_ROLE_I3C_CONTROLLER_CAPABLE);
	int ret;

	ret = i3c_rh850_target_bcr_check(dev, tgt->bcr, sec_ctrl);
	if (ret != 0) {
		return ret;
	}

	ret = i3c_rh850_ctrl_config_check(dev, &data->common.ctrl_config);
	if (ret != 0) {
		return ret;
	}

#ifdef CONFIG_I3C_CONTROLLER
	if (sec_ctrl) {
		ret = i3c_addr_slots_init(dev);
		if (ret != 0) {
			LOG_ERR("%s: address slots init failed: %d", dev->name, ret);
			return ret;
		}

		data->common.deftgts = NULL;
	}
#endif

	ret = i3c_rh850_timing_calc(dev);
	if (ret != 0) {
		return ret;
	}

#ifdef CONFIG_I3C_CONTROLLER
	if (sec_ctrl && data->pp_blocked && (config->common.dev_list.num_i3c > 0U)) {
		return -ENOTSUP;
	}
#endif

	data->started_as_target = true;
	data->fsp_cfg.device_type = I3C_DEVICE_TYPE_SLAVE;
	data->fsp_ext.secondary_master_enable = sec_ctrl;
	i3c_rh850_target_cfg_set(data);

	LOG_DBG("%s: %s, SA 0x%02x, PID 0x%012llx, BCR 0x%02x, DCR 0x%02x", dev->name,
		sec_ctrl ? "secondary controller" : "target", tgt->static_addr, tgt->pid,
		tgt->bcr, tgt->dcr);

	return i3c_rh850_bus_start(dev);
}

/*
 * The static address, PID, BCR and DCR are written with fsp_api->deviceCfgSet(). The RI3C takes
 * MRL, MWL and the IBI settings of BCR[2:1] only in fsp_api->enable(), so changing them
 * restarts the RI3C and the controller gets a NACK meanwhile. The dynamic address is written
 * back in both cases. BCR[7:6] cannot change; enabled and supported_hdr are ignored.
 */
static int i3c_rh850_target_configure(const struct device *dev,
					const struct i3c_config_target *cfg)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	struct i3c_config_target *tgt = &data->config_target;
	const uint8_t ibi_bits = I3C_BCR_IBI_REQUEST_CAPABLE | I3C_BCR_IBI_PAYLOAD_HAS_DATA_BYTE;
	struct i3c_config_target old_tgt;
	bool restart;
	int ret;

	if ((cfg->static_addr > I3C_MAX_ADDR) || (cfg->max_read_len < I3C_RH850_TGT_LEN_MIN) ||
	    (cfg->max_write_len < I3C_RH850_TGT_LEN_MIN)) {
		return -EINVAL;
	}

	if (cfg->max_write_len > data->rx_buf_len) {
		LOG_ERR("%s: MWL %u above the %u byte receive buffer", dev->name,
			cfg->max_write_len, data->rx_buf_len);
		return -EINVAL;
	}

	if (cfg->max_read_len > data->tx_buf_len) {
		LOG_ERR("%s: MRL %u above the %u byte read buffer", dev->name, cfg->max_read_len,
			data->tx_buf_len);
		return -EINVAL;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	if (!data->common.ctrl_config.is_secondary) {
		ret = -EACCES;
		goto unlock;
	}

	/* Target identity refused on the role change: a restart would open a controller */
	if (data->fsp_cfg.device_type != I3C_DEVICE_TYPE_SLAVE) {
		ret = -ENOTSUP;
		goto unlock;
	}

	if (!data->started) {
		ret = -EIO;
		goto unlock;
	}

	ret = i3c_rh850_target_bcr_check(dev, cfg->bcr, data->fsp_ext.secondary_master_enable);
	if (ret != 0) {
		goto unlock;
	}

	restart = (cfg->max_read_len != tgt->max_read_len) ||
		  (cfg->max_write_len != tgt->max_write_len) ||
		  (((cfg->bcr ^ tgt->bcr) & ibi_bits) != 0U);

	old_tgt = *tgt;
	i3c_rh850_target_id_set(data, cfg);

	if (!restart) {
		ret = i3c_rh850_fsp_err_to_errno(
			config->fsp_api->deviceCfgSet(&data->fsp_ctrl, &data->fsp_dev_cfg));
		if (ret != 0) {
			LOG_ERR("%s: target configuration failed: %d", dev->name, ret);
			i3c_rh850_target_id_set(data, &old_tgt);
		}
		goto unlock;
	}

	ret = i3c_rh850_bus_restart(dev);
	if (ret != 0) {
		LOG_ERR("%s: restart with new MRL/MWL failed: %d", dev->name, ret);
		i3c_rh850_target_id_set(data, &old_tgt);
		if (i3c_rh850_bus_restart(dev) != 0) {
			LOG_ERR("%s: restart with previous MRL/MWL failed", dev->name);
		}
	}

unlock:
	k_mutex_unlock(&data->bus_lock);

	return ret;
}

/*
 * The configuration can be registered in any role. buf_read_requested_cb is called after a
 * private read was NACKed because no data is loaded.
 *
 * Private transfers go through the buffer callbacks only. A byte callback without the buffer
 * callback of the same direction is refused with -ENOTSUP, because its data would be lost.
 * read_processed_cb needs either buffer callback only: a target that sends its data with
 * i3c_target_tx_write() has no buf_read_requested_cb.
 */
static int i3c_rh850_target_register(const struct device *dev, struct i3c_target_config *cfg)
{
	struct i3c_rh850_data *data = dev->data;
	const struct i3c_target_callbacks *cb;

	if (cfg == NULL) {
		return -EINVAL;
	}

	cb = cfg->callbacks;
	if ((cb != NULL) &&
	    (((cb->buf_write_received_cb == NULL) &&
	      ((cb->write_requested_cb != NULL) || (cb->write_received_cb != NULL))) ||
	     ((cb->buf_read_requested_cb == NULL) && (cb->read_requested_cb != NULL)) ||
	     ((cb->buf_write_received_cb == NULL) && (cb->buf_read_requested_cb == NULL) &&
	      (cb->read_processed_cb != NULL)))) {
		LOG_ERR("%s: byte callbacks are not supported, use the buffer callbacks",
			dev->name);
		return -ENOTSUP;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	data->target_config = cfg;
	i3c_rh850_target_tx_drop(data);

	k_mutex_unlock(&data->bus_lock);

	return 0;
}

/* Data already loaded for a private read stays loaded: HAL cannot unload it. */
static int i3c_rh850_target_unregister(const struct device *dev,
					 struct i3c_target_config *cfg)
{
	struct i3c_rh850_data *data = dev->data;
	int ret = 0;

	if (cfg == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	if (data->target_config == cfg) {
		data->target_config = NULL;
		i3c_rh850_target_tx_drop(data);
	} else {
		ret = -EINVAL;
	}

	k_mutex_unlock(&data->bus_lock);

	return ret;
}

/*
 * Load buf for the next private read, replacing data from buf_read_requested_cb. The data is
 * copied, so the caller may reuse buf on return; data longer than the read buffer (maximum-read)
 * is cut. Returns the number of bytes loaded, or -ENOSPC while data of an earlier call is unread.
 * The data stays loaded across private writes of the controller, and a read that ends early leaves
 * the rest to the next one; buf_read_requested_cb is not called until all of it is read. A
 * restart of the RI3C or a failed read drops the data.
 *
 * Takes bus_lock, so it is for threads only: -EWOULDBLOCK in an ISR. From a target callback,
 * return the data through buf_read_requested_cb or defer the call to a work queue.
 */
static int i3c_rh850_target_tx_write(const struct device *dev, uint8_t *buf, uint16_t len,
				       uint8_t hdr_mode)
{
	struct i3c_rh850_data *data = dev->data;
	int ret;

	if (hdr_mode != 0U) {
		return -ENOTSUP;
	}

	if ((buf == NULL) || (len == 0U)) {
		return -EINVAL;
	}

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	if (!data->common.ctrl_config.is_secondary) {
		ret = -ENOTSUP;
	} else if (!data->started) {
		ret = -EIO;
	} else if (data->tx_unread) {
		ret = -ENOSPC;
	} else {
		ret = i3c_rh850_fsp_err_to_errno(
			i3c_rh850_target_tx_load(dev, buf, len, true));
	}

	k_mutex_unlock(&data->bus_lock);

	return (ret == 0) ? (int)MIN(len, data->tx_buf_len) : ret;
}

#ifdef CONFIG_I3C_USE_IBI
/* HAL IBI type for request, or a negative errno if the target cannot raise it */
static int i3c_rh850_ibi_type_get(const struct i3c_rh850_data *data,
				    const struct i3c_ibi *request, i3c_ibi_type_t *type)
{
	const i3c_slave_command_response_info_t *resp =
		&data->fsp_ext.slave_command_response_info;

	switch (request->ibi_type) {
	case I3C_IBI_TARGET_INTR:
		if (!resp->inband_interrupt_enable) {
			return -ENOTSUP;
		}

		/* BCR[2] set: the mandatory data byte is required */
		if ((request->payload_len > resp->ibi_payload_length) ||
		    ((resp->ibi_payload_length > 0U) && (request->payload_len == 0U)) ||
		    ((request->payload_len > 0U) && (request->payload == NULL))) {
			return -EINVAL;
		}

		*type = I3C_IBI_TYPE_INTERRUPT;
		return 0;
	case I3C_IBI_CONTROLLER_ROLE_REQUEST:
		if (!data->fsp_ext.secondary_master_enable) {
			return -ENOTSUP;
		}

		*type = I3C_IBI_TYPE_MASTERSHIP_REQUEST;
		return 0;
	case I3C_IBI_HOTJOIN:
		return -ENOTSUP;
	default:
		return -EINVAL;
	}
}

/*
 * Raise an IBI and wait for its end. HAL cannot read whether the active controller enabled the
 * event (ENEC/DISEC), so a disabled event shows only in the result of the IBI. The RI3C reports
 * a NACK of the IBI as a NACK status. Hot-Join is not supported. A controller whose target
 * identity was refused when it gave up control stays a controller to HAL and cannot raise an
 * IBI.
 */
static int i3c_rh850_ibi_raise(const struct device *dev, struct i3c_ibi *request)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	i3c_ibi_type_t type = I3C_IBI_TYPE_INTERRUPT;
	k_spinlock_key_t key;
	fsp_err_t err;
	int ret;

	if (request == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&data->bus_lock, K_FOREVER);

	if (!data->common.ctrl_config.is_secondary) {
		ret = -EACCES;
		goto unlock;
	}

	if (data->fsp_cfg.device_type != I3C_DEVICE_TYPE_SLAVE) {
		ret = -ENOTSUP;
		goto unlock;
	}

	if (!data->started) {
		ret = -EIO;
		goto unlock;
	}

	ret = i3c_rh850_ibi_type_get(data, request, &type);
	if (ret != 0) {
		goto unlock;
	}

	k_sem_reset(&data->complete);

	/* No HAL callback sees the IBI queued before ibi_busy is set */
	key = k_spin_lock(&data->tx_lock);
	err = config->fsp_api->ibiWrite(&data->fsp_ctrl, type, request->payload,
					request->payload_len);
	data->ibi_busy = (err == FSP_SUCCESS);
	k_spin_unlock(&data->tx_lock, key);

	if (err != FSP_SUCCESS) {
		LOG_ERR("%s: IBI request failed: %d", dev->name, err);
		ret = i3c_rh850_fsp_err_to_errno(err);
		goto unlock;
	}

	if (k_sem_take(&data->complete, I3C_RH850_OP_TIMEOUT) != 0) {
		LOG_ERR("%s: IBI not completed", dev->name);
		/* Drop the queued IBI */
		if (i3c_rh850_bus_restart(dev) != 0) {
			LOG_ERR("%s: restart after failure failed", dev->name);
		}
		ret = -ETIMEDOUT;
		goto unlock;
	}

	switch (data->event_status) {
	case I3C_EVENT_STATUS_SUCCESS:
		ret = 0;
		break;
	case I3C_EVENT_STATUS_NACK:
		LOG_DBG("%s: IBI NACKed", dev->name);
		ret = -EIO;
		break;
	default:
		LOG_ERR("%s: IBI error 0x%x", dev->name, data->event_status);
		ret = -EIO;
		break;
	}

unlock:
	k_mutex_unlock(&data->bus_lock);

	return ret;
}
#endif /* CONFIG_I3C_USE_IBI */

/*
 * The RI3C answers GETACCMST by itself and has no setting to ACK or NACK it, so the response
 * cannot be selected.
 */
static int i3c_rh850_target_controller_handoff(const struct device *dev, bool accept)
{
	ARG_UNUSED(accept);

	LOG_DBG("%s: controller handoff response is not configurable", dev->name);

	return -ENOTSUP;
}

#endif /* CONFIG_I3C_TARGET */

static int i3c_rh850_configure(const struct device *dev, enum i3c_config_type type, void *config)
{
	if (config == NULL) {
		return -EINVAL;
	}

	switch (type) {
	case I3C_CONFIG_CONTROLLER:
#ifdef CONFIG_I3C_CONTROLLER
		return i3c_rh850_controller_configure(dev, config);
#else
		return -ENOTSUP;
#endif
	case I3C_CONFIG_TARGET:
#ifdef CONFIG_I3C_TARGET
		return i3c_rh850_target_configure(dev, config);
#else
		return -ENOTSUP;
#endif
	default:
		return -EINVAL;
	}
}

static int i3c_rh850_config_get(const struct device *dev, enum i3c_config_type type, void *config)
{
	struct i3c_rh850_data *data = dev->data;
#ifdef CONFIG_I3C_TARGET
	struct i3c_config_target *tgt = config;
#endif

	if (config == NULL) {
		return -EINVAL;
	}

	switch (type) {
	case I3C_CONFIG_CONTROLLER:
#ifdef CONFIG_I3C_CONTROLLER
		k_mutex_lock(&data->bus_lock, K_FOREVER);
		*(struct i3c_config_controller *)config = data->common.ctrl_config;
		k_mutex_unlock(&data->bus_lock);
		return 0;
#else
		return -ENOTSUP;
#endif
	case I3C_CONFIG_TARGET:
#ifdef CONFIG_I3C_TARGET
	{
		/* Target callbacks call this from the HAL callback: no bus_lock */
		k_spinlock_key_t key = k_spin_lock(&data->cfg_lock);

		*tgt = data->config_target;
		if (!data->common.ctrl_config.is_secondary) {
			/* Active controller information sent in DEFTGTS */
			tgt->dynamic_addr = data->fsp_dev_cfg.dynamic_address;
		}
		tgt->enabled = data->started;
		k_spin_unlock(&data->cfg_lock, key);
		return 0;
	}
#else
		return -ENOTSUP;
#endif
	default:
		return -EINVAL;
	}
}

static int i3c_rh850_init(const struct device *dev)
{
	const struct i3c_rh850_config *config = dev->config;
	struct i3c_rh850_data *data = dev->data;
	int ret;

	k_mutex_init(&data->bus_lock);
	k_sem_init(&data->complete, 0, 1);
#ifdef CONFIG_I3C_TARGET
	k_work_init_delayable(&data->tx_retry, i3c_rh850_target_tx_retry);
#endif

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret != 0) {
		LOG_ERR("%s: pinctrl failed: %d", dev->name, ret);
		return ret;
	}

	if (!device_is_ready(config->clock_dev)) {
		LOG_ERR("%s: clock controller not ready", dev->name);
		return -ENODEV;
	}

	ret = clock_control_on(config->clock_dev, config->clock_subsys);
	if (ret != 0) {
		LOG_ERR("%s: clock enable failed: %d", dev->name, ret);
		return ret;
	}

	ret = clock_control_get_rate(config->clock_dev, config->clock_subsys, &data->tclk_rate);
	if (ret != 0) {
		LOG_ERR("%s: clock rate unavailable: %d", dev->name, ret);
		return ret;
	}

	if (data->tclk_rate != I3C_RH850_TCLK_HZ) {
		LOG_ERR("%s: TCLK %u Hz not supported, %u Hz needed", dev->name, data->tclk_rate,
			I3C_RH850_TCLK_HZ);
		return -ENOTSUP;
	}

	/*
	 * The HAL ISRs look up their context by vector number. The vectors are connected
	 * here and enabled by fsp_api->enable().
	 */
	config->irq_config_func();

	if (!data->common.ctrl_config.is_secondary) {
#ifdef CONFIG_I3C_CONTROLLER
		return i3c_rh850_controller_init(dev);
#else
		LOG_ERR("%s: controller role is not supported", dev->name);
		return -ENOTSUP;
#endif
	}

#ifdef CONFIG_I3C_TARGET
	return i3c_rh850_target_init(dev);
#else
	LOG_ERR("%s: target role is not supported", dev->name);
	return -ENOTSUP;
#endif
}

static DEVICE_API(i3c, i3c_rh850_api) = {
	.configure = i3c_rh850_configure,
	.config_get = i3c_rh850_config_get,
#ifdef CONFIG_I3C_CONTROLLER
	.attach_i3c_device = i3c_rh850_attach_i3c_device,
	.reattach_i3c_device = i3c_rh850_reattach_i3c_device,
	.detach_i3c_device = i3c_rh850_detach_i3c_device,
	.attach_i2c_device = i3c_rh850_attach_i2c_device,
	.detach_i2c_device = i3c_rh850_detach_i2c_device,
	.do_ccc = i3c_rh850_do_ccc,
	.do_daa = i3c_rh850_do_daa,
	.i3c_xfers = i3c_rh850_i3c_xfers,
	.i3c_device_find = i3c_rh850_device_find,
	.i2c_api.configure = i3c_rh850_i2c_api_configure,
	.i2c_api.transfer = i3c_rh850_i2c_api_transfer,
#ifdef CONFIG_I3C_USE_IBI
	.ibi_enable = i3c_rh850_ibi_enable,
	.ibi_disable = i3c_rh850_ibi_disable,
#endif
#ifdef CONFIG_I3C_RTIO
	.iodev_submit = i3c_iodev_submit_fallback,
#endif
#endif
#ifdef CONFIG_I3C_TARGET
	.target_register = i3c_rh850_target_register,
	.target_unregister = i3c_rh850_target_unregister,
	.target_tx_write = i3c_rh850_target_tx_write,
	.target_controller_handoff = i3c_rh850_target_controller_handoff,
#ifdef CONFIG_I3C_USE_IBI
	.ibi_raise = i3c_rh850_ibi_raise,
#endif
#endif
};

/* Registers, clock and interrupts are described by the parent node of the I3C node */
#define I3C_RH850_UNIT(inst) DT_INST_PARENT(inst)

#define I3C_RH850_IRQN(inst, name)  ((IRQn_Type)DT_IRQ_BY_NAME(I3C_RH850_UNIT(inst), name, irq))
#define I3C_RH850_PRIO(inst, name)  DT_IRQ_BY_NAME(I3C_RH850_UNIT(inst), name, priority)
/* HAL writes the same priority value to EIC as IRQ_CONNECT(), no offset */
#define I3C_RH850_IPL(inst, name)   I3C_RH850_PRIO(inst, name)

/*
 * Connect the vector, then set EIC.EITB with irq_enable() and mask it again with
 * irq_disable(). HAL unmasks the vector in fsp_api->enable() but does not set EITB, without
 * which the interrupt does not reach the connected ISR.
 */
#define I3C_RH850_IRQ_CONNECT(inst, name, isr)                                                   \
	do {                                                                                     \
		IRQ_CONNECT(DT_IRQ_BY_NAME(I3C_RH850_UNIT(inst), name, irq),                     \
			    I3C_RH850_PRIO(inst, name), isr, DEVICE_DT_INST_GET(inst), 0);       \
		irq_enable(DT_IRQ_BY_NAME(I3C_RH850_UNIT(inst), name, irq));                     \
		irq_disable(DT_IRQ_BY_NAME(I3C_RH850_UNIT(inst), name, irq));                    \
	} while (false)

/* The unit is shared with the I2C node: enable only one of the two */
#define I3C_RH850_UNIT_CHECK(inst)                                                               \
	BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(I3C_RH850_UNIT(inst)),                              \
		     "the RI3C unit of the I3C node is not okay");                               \
	BUILD_ASSERT(!DT_NODE_HAS_STATUS_OKAY(DT_CHILD(I3C_RH850_UNIT(inst), iic)),              \
		     "the iic and i3c nodes of one RI3C unit cannot be okay together");          \
	BUILD_ASSERT(DT_PROP(I3C_RH850_UNIT(inst), channel) < BSP_FEATURE_I3C_NUM_CHANNELS,      \
		     "RI3C channel not available on this SoC")

/* HAL uses one priority (ipl) for every vector except EEI. */
#define I3C_RH850_PRIO_CHECK(inst)                                                               \
	BUILD_ASSERT((I3C_RH850_PRIO(inst, rx) == I3C_RH850_PRIO(inst, resp)) &&                 \
		     (I3C_RH850_PRIO(inst, tx) == I3C_RH850_PRIO(inst, resp)) &&                 \
		     (I3C_RH850_PRIO(inst, rcv) == I3C_RH850_PRIO(inst, resp)) &&                \
		     (I3C_RH850_PRIO(inst, ibi) == I3C_RH850_PRIO(inst, resp)) &&                \
		     (I3C_RH850_PRIO(inst, hresp) == I3C_RH850_PRIO(inst, resp)) &&              \
		     (I3C_RH850_PRIO(inst, hrx) == I3C_RH850_PRIO(inst, resp)) &&                \
		     (I3C_RH850_PRIO(inst, htx) == I3C_RH850_PRIO(inst, resp)),                  \
		     "RI3C resp, rx, tx, rcv, ibi, hresp, hrx and htx need the same priority")

#define I3C_RH850_TGT_PID(inst, idx)                                                             \
	COND_CODE_1(DT_INST_PROP_HAS_IDX(inst, tgt_pid, idx),                                    \
		    (DT_INST_PROP_BY_IDX(inst, tgt_pid, idx)), (0))

#define I3C_RH850_TARGET_CONFIG(inst)                                                            \
	.config_target = {                                                                       \
		.static_addr = DT_INST_PROP_OR(inst, static_address, 0),                         \
		.pid = ((uint64_t)I3C_RH850_TGT_PID(inst, 0) << 32) |                            \
		       I3C_RH850_TGT_PID(inst, 1),                                               \
		.pid_random = IS_BIT_SET(I3C_RH850_TGT_PID(inst, 0), 0),                         \
		.bcr = DT_INST_PROP_OR(inst, bcr, 0),                                            \
		.dcr = DT_INST_PROP_OR(inst, dcr, 0),                                            \
		.max_read_len = DT_INST_PROP_OR(inst, maximum_read, 0),                          \
		.max_write_len = DT_INST_PROP_OR(inst, maximum_write, 0),                        \
	},                                                                                       \
	.rx_buf = i3c_rh850_rx_buf_##inst,                                                       \
	.rx_buf_len = I3C_RH850_TGT_RX_LEN(inst),                                                \
	.tx_buf = {i3c_rh850_tx_buf_##inst[0], i3c_rh850_tx_buf_##inst[1]},                      \
	.tx_buf_len = I3C_RH850_TGT_TX_LEN(inst),

/* Receive buffer in the target role: MWL bytes, and room for the longest CCC */
#define I3C_RH850_TGT_RX_LEN(inst)                                                               \
	MAX(DT_INST_PROP_OR(inst, maximum_write, 0), I3C_RH850_TGT_RX_MIN)

/* Read buffer in the target role: MRL bytes */
#define I3C_RH850_TGT_TX_LEN(inst)                                                               \
	MAX(DT_INST_PROP_OR(inst, maximum_read, 0), I3C_RH850_TGT_LEN_MIN)

/* Aligned and rounded up to whole words. HAL is given the exact length. */
#define I3C_RH850_TARGET_DEFINE(inst)                                                            \
	BUILD_ASSERT(I3C_RH850_TGT_RX_LEN(inst) <= UINT16_MAX, "maximum-write above 65535");     \
	static uint8_t i3c_rh850_rx_buf_##inst[ROUND_UP(I3C_RH850_TGT_RX_LEN(inst), 4)]          \
		__aligned(4);                                                                    \
	BUILD_ASSERT(I3C_RH850_TGT_TX_LEN(inst) <= UINT16_MAX, "maximum-read above 65535");      \
	static uint8_t i3c_rh850_tx_buf_##inst[2][ROUND_UP(I3C_RH850_TGT_TX_LEN(inst), 4)]       \
		__aligned(4);

/* Target role properties, see the binding */
#define I3C_RH850_TGT_BCR(inst) DT_INST_PROP_OR(inst, bcr, 0)

#define I3C_RH850_TARGET_CHECK(inst)                                                               \
	BUILD_ASSERT(!DT_INST_PROP(inst, secondary) ||                                             \
		     (DT_INST_NODE_HAS_PROP(inst, tgt_pid) && DT_INST_NODE_HAS_PROP(inst, bcr) &&  \
		      DT_INST_NODE_HAS_PROP(inst, dcr) &&                                          \
		      DT_INST_NODE_HAS_PROP(inst, maximum_write) &&                                \
		      DT_INST_NODE_HAS_PROP(inst, maximum_read)),                                  \
		     "secondary needs tgt-pid, bcr, dcr, maximum-write and maximum-read");         \
	BUILD_ASSERT(!DT_INST_PROP(inst, secondary) ||                                             \
		     (I3C_BCR_DEVICE_ROLE(I3C_RH850_TGT_BCR(inst)) ==                              \
		      I3C_BCR_DEVICE_ROLE_I3C_TARGET) ||                                           \
		     ((I3C_BCR_DEVICE_ROLE(I3C_RH850_TGT_BCR(inst)) ==                             \
		       I3C_BCR_DEVICE_ROLE_I3C_CONTROLLER_CAPABLE) &&                              \
		      ((I3C_RH850_TGT_BCR(inst) & I3C_BCR_IBI_REQUEST_CAPABLE) != 0) &&            \
		      IS_ENABLED(CONFIG_I3C_CONTROLLER) && IS_ENABLED(CONFIG_I3C_USE_IBI)),        \
		     "secondary needs bcr[7:6] = 00b, or 01b with bcr[1] = 1, "                    \
		     "CONFIG_I3C_CONTROLLER and CONFIG_I3C_USE_IBI");                              \
	BUILD_ASSERT((I3C_RH850_TGT_BCR(inst) & I3C_RH850_TGT_BCR_UNSUPPORTED) == 0U,              \
		     "bcr[5:4] must be 0: SDR only, no GETCAPS");                                  \
	BUILD_ASSERT((DT_INST_PROP_OR(inst, maximum_write, I3C_RH850_TGT_LEN_MIN) >=               \
		      I3C_RH850_TGT_LEN_MIN) &&                                                    \
		     (DT_INST_PROP_OR(inst, maximum_read, I3C_RH850_TGT_LEN_MIN) >=                \
		      I3C_RH850_TGT_LEN_MIN),                                                      \
		     "maximum-write and maximum-read must be at least 8")

#define I3C_RH850_DEV_LIST(inst)                                                                 \
	.common.dev_list.i3c = i3c_rh850_i3c_devs_##inst,                                        \
	.common.dev_list.num_i3c = ARRAY_SIZE(i3c_rh850_i3c_devs_##inst),                        \
	.common.dev_list.i2c = i3c_rh850_i2c_devs_##inst,                                        \
	.common.dev_list.num_i2c = ARRAY_SIZE(i3c_rh850_i2c_devs_##inst),                        \
	.common.primary_controller_da = DT_INST_PROP_OR(inst, primary_controller_da, 0),         \
	/* Hot-Join is not supported */                                                          \
	.common.flags = I3C_CONTROLLER_CONFIG_FLAGS_DT_INST(inst) |                              \
			 I3C_CONTROLLER_FLAG_DISABLE_HJ_AT_INIT,

/* I3C SCL rate from the devicetree */
#define I3C_RH850_SCL_I3C_HZ(inst)                                                               \
	DT_INST_PROP_OR(inst, i3c_scl_hz, I3C_RH850_SCL_I3C_DEFAULT_HZ)

#define I3C_RH850_INIT(inst)                                                                     \
	I3C_RH850_UNIT_CHECK(inst);                                                              \
	I3C_RH850_PRIO_CHECK(inst);                                                              \
	BUILD_ASSERT(I3C_RH850_SCL_PP_VALID(I3C_RH850_SCL_I3C_HZ(inst)),                         \
		     "i3c-scl-hz must be 1.59 MHz to 12.34 MHz");                                \
	IF_ENABLED(CONFIG_I3C_TARGET, (I3C_RH850_TARGET_CHECK(inst);))                           \
	IF_ENABLED(CONFIG_I3C_TARGET, (I3C_RH850_TARGET_DEFINE(inst)))                           \
	PINCTRL_DT_INST_DEFINE(inst);                                                            \
	IF_ENABLED(CONFIG_I3C_CONTROLLER, (                                                      \
		static struct i3c_device_desc i3c_rh850_i3c_devs_##inst[] =                      \
			I3C_DEVICE_ARRAY_DT_INST(inst);                                          \
		static struct i3c_i2c_device_desc i3c_rh850_i2c_devs_##inst[] =                  \
			I3C_I2C_DEVICE_ARRAY_DT_INST(inst);                                      \
		BUILD_ASSERT(DT_INST_PROP(inst, zephyr_concat_buf_size) >= 1,                    \
			     "zephyr,concat-buf-size must be at least 1");                       \
		/* Rounded up to whole words. HAL is given the exact length. */                  \
		static uint8_t i3c_rh850_concat_buf_##inst[ROUND_UP(                             \
			DT_INST_PROP(inst, zephyr_concat_buf_size), 4)] __aligned(4);            \
		BUILD_ASSERT((ARRAY_SIZE(i3c_rh850_i3c_devs_##inst) +                            \
			      ARRAY_SIZE(i3c_rh850_i2c_devs_##inst)) <= I3C_RH850_DAT_NUM,       \
			     "RI3C device address table has 8 entries for I3C and I2C devices"); \
	))                                                                                       \
                                                                                                 \
	static void i3c_rh850_irq_config_##inst(void)                                            \
	{                                                                                        \
		I3C_RH850_IRQ_CONNECT(inst, resp, i3c_resp_isr);                                 \
		I3C_RH850_IRQ_CONNECT(inst, rx, i3c_rx_isr);                                     \
		I3C_RH850_IRQ_CONNECT(inst, tx, i3c_tx_isr);                                     \
		I3C_RH850_IRQ_CONNECT(inst, rcv, i3c_rcv_isr);                                   \
		I3C_RH850_IRQ_CONNECT(inst, ibi, i3c_ibi_isr);                                   \
		I3C_RH850_IRQ_CONNECT(inst, eei, i3c_eei_isr);                                   \
		I3C_RH850_IRQ_CONNECT(inst, hresp, i3c_resp_isr);                                \
		I3C_RH850_IRQ_CONNECT(inst, hrx, i3c_rx_isr);                                    \
		I3C_RH850_IRQ_CONNECT(inst, htx, i3c_tx_isr);                                    \
	}                                                                                        \
                                                                                                 \
	static const struct i3c_rh850_config i3c_rh850_config_##inst = {                         \
		IF_ENABLED(CONFIG_I3C_CONTROLLER, (                                              \
			I3C_RH850_DEV_LIST(inst)                                                 \
			.concat_buf = i3c_rh850_concat_buf_##inst,                               \
			.concat_buf_size = DT_INST_PROP(inst, zephyr_concat_buf_size),           \
		))                                                                               \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                    \
		.clock_dev = DEVICE_DT_GET(DT_CLOCKS_CTLR(I3C_RH850_UNIT(inst))),                \
		.clock_subsys =                                                                  \
			(clock_control_subsys_t)(uintptr_t)                                      \
			DT_CLOCKS_CELL(I3C_RH850_UNIT(inst), clk_id),                            \
		.irq_config_func = i3c_rh850_irq_config_##inst,                                  \
		.fsp_api = &g_i3c_on_i3c,                                                        \
	};                                                                                       \
                                                                                                 \
	static struct i3c_rh850_data i3c_rh850_data_##inst = {                                   \
		.common.ctrl_config = {                                                          \
			.is_secondary = DT_INST_PROP(inst, secondary),                           \
			.scl.i3c = I3C_RH850_SCL_I3C_HZ(inst),                                   \
			.scl.i2c = DT_INST_PROP_OR(inst, i2c_scl_hz,                             \
						   I3C_RH850_SCL_I2C_DEFAULT_HZ),                \
			.scl_od_min.high_ns = DT_INST_PROP(inst, od_thigh_min_ns),               \
			.scl_od_min.low_ns = DT_INST_PROP(inst, od_tlow_min_ns),                 \
			.scl_pp_min.high_ns = DT_INST_PROP(inst, pp_thigh_min_ns),               \
			.tcas_ps = DT_INST_PROP(inst, tcas_ps),                                  \
		},                                                                               \
		.fsp_cfg = {                                                                     \
			.channel = DT_PROP(I3C_RH850_UNIT(inst), channel),                       \
			.p_callback = i3c_rh850_fsp_callback,                                    \
			.p_context = (void *)DEVICE_DT_INST_GET(inst),                           \
			.p_extend = &i3c_rh850_data_##inst.fsp_ext,                              \
		},                                                                               \
		.fsp_ext = {                                                                     \
			/* NACK Hot-Join requests in hardware */                                 \
			.ibi_control.hot_join_acknowledge = 0,                                   \
			.timeout_detection_enable = true,                                        \
			.transfer_mode = I3C_FIFO_BUFFER_TRANSFER_NORMAL,                        \
			/* Set for each private transfer, see broadcast_header_set() */          \
			.broadcast_address = false,                                              \
			.mipi_cmd = I3C_MIPI_CMD_IGNORE_IBA,                                     \
			.resp_irq = I3C_RH850_IRQN(inst, resp),                                  \
			.rx_irq = I3C_RH850_IRQN(inst, rx),                                      \
			.tx_irq = I3C_RH850_IRQN(inst, tx),                                      \
			.rcv_irq = I3C_RH850_IRQN(inst, rcv),                                    \
			.ibi_irq = I3C_RH850_IRQN(inst, ibi),                                    \
			.eei_irq = I3C_RH850_IRQN(inst, eei),                                    \
			.hresp_irq = I3C_RH850_IRQN(inst, hresp),                                \
			.hrx_irq = I3C_RH850_IRQN(inst, hrx),                                    \
			.htx_irq = I3C_RH850_IRQN(inst, htx),                                    \
			.ipl = I3C_RH850_IPL(inst, resp),                                        \
			.eei_ipl = I3C_RH850_IPL(inst, eei),                                     \
		},                                                                               \
		IF_ENABLED(CONFIG_I3C_TARGET, (I3C_RH850_TARGET_CONFIG(inst)))                   \
	};                                                                                       \
                                                                                                 \
	DEVICE_DT_INST_DEFINE(inst, i3c_rh850_init, NULL, &i3c_rh850_data_##inst,                \
			      &i3c_rh850_config_##inst, POST_KERNEL,                             \
			      CONFIG_I3C_CONTROLLER_INIT_PRIORITY, &i3c_rh850_api);

DT_INST_FOREACH_STATUS_OKAY(I3C_RH850_INIT)
