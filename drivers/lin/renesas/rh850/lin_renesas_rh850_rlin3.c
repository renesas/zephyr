/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <soc.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/lin.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/lin/transceiver.h>
#include "r_rlin3_lin.h"
#include "rp_rlin3_lin.h"
#include "r_lin_api.h"
#include <zephyr/drivers/clock_control.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/irq.h>

#define DT_DRV_COMPAT renesas_rh850_rlin3_lin

LOG_MODULE_REGISTER(lin_renesas_rh850_rlin3, CONFIG_LIN_LOG_LEVEL);

#define LIN_RENESAS_RH850_WAKEUP_TARGET_US 500U
#define LIN_RENESAS_RH850_WAKEUP_MAX_US    5000U
#define LIN_RENESAS_RH850_WAKEUP_MAX_BITS  16U
#define LIN_RENESAS_RH850_WAKEUP_TIMEOUT   K_MSEC(20)

struct lin_renesas_rh850_cfg {
	struct lin_driver_config common;
	const struct pinctrl_dev_config *pin_config;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	const lin_api_t *fsp_api;
	uint8_t channel;
	int (*irq_configure)(const struct device *dev);
};

struct lin_renesas_rh850_data {
	struct lin_driver_data common;
	struct k_mutex inst_mutex;
	struct k_spinlock lock;
	struct k_sem transfer_sem;
	struct k_work_delayable timeout_work;
	const struct device *dev;
	k_timepoint_t transfer_deadline;
	bool timeout_active;
	bool transceiver_disable_pending;
	/* Acquired/released under inst_mutex; PM suspend can invalidate ownership. */
	atomic_t runtime_ref;
	bool filter_enabled;
	struct lin_filter filter;
	/* RX_HEADER callback sets this under lock before notifying the application. */
	bool header_received;
	uint32_t header_sequence;
	/* Protected by lock, including accesses from the PM callback. */
	bool operation_active;
	bool pm_busy;
	bool pm_transition;
	bool suspended;
	/* Tracks our clock reference when a resume or its cleanup fails. */
	bool pm_clock_released;
	/* Only a sleepable suspend may change the external transceiver. */
	bool pm_manage_transceiver;
	bool pm_error_irq_enabled;
	uint8_t pm_lcuc;
	uint8_t pm_lie;
	/* A failed rollback needs stop/start or a successful resume before reuse. */
	bool pm_fault;

	rlin3_lin_instance_ctrl_t fsp_ctrl;
	rp_rlin3_lin_header_state_t header_tx;
	lin_cfg_t fsp_cfg;
	rlin3_lin_extended_cfg_t fsp_extend;
	lin_transfer_params_t transfer_params;
	uint8_t tx_buffer[LIN_MAX_DLEN];
};

extern void rlin3_lin_isr(void);
extern void rlin3_lin_txi_isr(void);
extern void rlin3_lin_rxi_isr(void);
extern void rlin3_lin_eri_isr(void);

static void lin_renesas_rh850_callback_adapter(lin_callback_args_t *p_args);
static void lin_renesas_rh850_timeout_handler(struct k_work *work);
static int lin_renesas_rh850_wakeup_finish(const struct device *dev);
static bool lin_renesas_rh850_header_irq(const struct device *dev);

static void lin_renesas_rh850_txi_callback(const void *arg)
{
	if (!lin_renesas_rh850_header_irq(arg)) {
		rlin3_lin_txi_isr();
	}
}

static void lin_renesas_rh850_rxi_callback(const void *arg)
{
	if (!lin_renesas_rh850_header_irq(arg)) {
		rlin3_lin_rxi_isr();
	}
}

static void lin_renesas_rh850_eri_callback(const void *arg)
{
	if (!lin_renesas_rh850_header_irq(arg)) {
		rlin3_lin_eri_isr();
	}
}

/* The FSP common ISR handles success only; route errors to its ERI handler. */
static void lin_renesas_rh850_lin_callback(const void *arg)
{
	const struct device *dev = arg;
	struct lin_renesas_rh850_data *data = dev->data;
	R_RLN30_Type *reg = data->fsp_ctrl.p_reg;

	R_BSP_IrqStatusClear(R_FSP_CurrentIrqGet());
	/* A pulse can outlive stop/suspend; do not access gated registers. */
	if (!data->common.started || data->suspended || data->pm_transition || data->pm_fault) {
		return;
	}

	/* Drain coalesced header, TX and RX flags without an unbounded ISR loop. */
	for (uint8_t i = 0U; i < 3U; i++) {
		if (lin_renesas_rh850_header_irq(dev)) {
			return;
		}
		uint8_t status = reg->LST;

		if (reg->LEST_LIN != 0U && (reg->LIE & R_RLN30_LIE_ERRIE_Msk) != 0U) {
			/* An errored frame must not later produce a successful completion. */
			reg->LST = (uint8_t)~(R_RLN30_LST_FTC_Msk | R_RLN30_LST_FRC_Msk |
					      R_RLN30_LST_HTRC_Msk | R_RLN30_LST_D1RC_Msk);
			rlin3_lin_eri_isr();
			return;
		}

		uint8_t pending = status & reg->LIE & (R_RLN30_LST_FTC_Msk | R_RLN30_LST_FRC_Msk);

		if ((reg->LIE & R_RLN30_LIE_SHIE_Msk) != 0U) {
			pending |= status & R_RLN30_LST_HTRC_Msk;
		}
		if (pending == 0U) {
			return;
		}
		if (data->common.config.mode == LIN_MODE_COMMANDER &&
		    (pending & (R_RLN30_LST_FTC_Msk | R_RLN30_LST_FRC_Msk)) != 0U) {
			/* Do not deliver an old header after the completion releases the bus. */
			reg->LST = (uint8_t)~R_RLN30_LST_HTRC_Msk;
		}
		rlin3_lin_isr();
		if (!data->common.started || data->suspended || data->pm_transition ||
		    data->pm_fault) {
			return;
		}
	}
}

/*
 * Caller holds data->lock. One aggregate claim covers control operations,
 * active transfers and responder listening; TX completion must not release RX.
 */
static void lin_renesas_rh850_pm_update(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	bool active = data->operation_active || (k_sem_count_get(&data->transfer_sem) == 0U);
	/* Keep the device busy if a failed transition left the mode uncertain. */
	active = active || data->pm_fault || data->transceiver_disable_pending;
	bool busy =
		active || (data->common.started && data->common.config.mode == LIN_MODE_RESPONDER);

	if (busy == data->pm_busy) {
		return;
	}

	if (busy) {
		/* Keep LIN active during transfers and while the responder listens. */
		pm_device_busy_set(dev);
	} else {
		pm_device_busy_clear(dev);
	}
	data->pm_busy = busy;
}

/* Caller holds data->lock. Recovery clears the fault. */
static void lin_renesas_rh850_mark_fault(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const rlin3_lin_extended_cfg_t *extend = &data->fsp_extend;

	data->pm_fault = true;
	data->header_received = false;
	data->timeout_active = false;
	if (extend->lin_setting_u.lin_setting_b.interrupt_output == 0U) {
		if (extend->lin_irq != FSP_INVALID_VECTOR && extend->lin_ipl != BSP_IRQ_DISABLED) {
			R_BSP_IrqDisable(extend->lin_irq);
		}
	} else {
		const IRQn_Type irqs[] = {extend->txi_irq, extend->rxi_irq, extend->eri_irq};
		const uint8_t priorities[] = {extend->txi_ipl, extend->rxi_ipl, extend->eri_ipl};

		for (size_t i = 0U; i < ARRAY_SIZE(irqs); i++) {
			if (irqs[i] != FSP_INVALID_VECTOR && priorities[i] != BSP_IRQ_DISABLED) {
				R_BSP_IrqDisable(irqs[i]);
			}
		}
	}
	lin_renesas_rh850_pm_update(dev);
}

static int lin_renesas_rh850_runtime_release(const struct device *dev, int status)
{
	struct lin_renesas_rh850_data *data = dev->data;

	if (atomic_get(&data->runtime_ref) != 0 && !data->common.started && !data->pm_fault) {
		int ret = pm_device_runtime_put(dev);

		if (ret < 0) {
			LOG_ERR("LIN runtime PM put failed (%d)", ret);
			return status < 0 ? status : ret;
		}
		atomic_clear(&data->runtime_ref);
	}
	return status;
}

/* Caller owns inst_mutex. PM callbacks never wait on that thread mutex. */
static int lin_renesas_rh850_operation_begin(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	k_spinlock_key_t key;
	int ret = 0;

	if (!pm_device_runtime_is_enabled(dev)) {
		/* Disabled runtime PM no longer tracks our reference. */
		atomic_clear(&data->runtime_ref);
	} else if (atomic_get(&data->runtime_ref) == 0) {
		ret = pm_device_runtime_get(dev);
		if (ret < 0) {
			return ret;
		}
		atomic_set(&data->runtime_ref, 1);
	}

	key = k_spin_lock(&data->lock);

	if (data->suspended || data->pm_transition) {
		ret = -EACCES;
	} else {
		data->operation_active = true;
		lin_renesas_rh850_pm_update(dev);
	}
	k_spin_unlock(&data->lock, key);
	return ret < 0 ? lin_renesas_rh850_runtime_release(dev, ret) : 0;
}

static int lin_renesas_rh850_operation_end(const struct device *dev, int status)
{
	struct lin_renesas_rh850_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->operation_active = false;
	lin_renesas_rh850_pm_update(dev);
	k_spin_unlock(&data->lock, key);
	return lin_renesas_rh850_runtime_release(dev, status);
}

/* Caller holds data->lock; all transfer acquisitions use K_NO_WAIT. */
static void lin_renesas_rh850_transfer_release(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;

	data->timeout_active = false;
	/*
	 * Unschedule without marking a running handler as canceling. A callback
	 * may start the next timed transfer before that handler returns.
	 */
	(void)k_work_reschedule(&data->timeout_work, K_FOREVER);
	if (k_sem_count_get(&data->transfer_sem) == 0U) {
		k_sem_give(&data->transfer_sem);
	}
	lin_renesas_rh850_pm_update(dev);
}

/*
 * Abort communication in the HAL.
 * Caller must serialize this operation against HAL open/close.
 * The caller releases the transfer semaphore after a successful abort.
 */
/* Consume header-only IRQs before the FSP ISR can start a response with RTS. */
static bool lin_renesas_rh850_header_irq(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	struct lin_event event = {0};
	R_RLN30_Type *reg;
	lin_event_callback_t callback;
	void *user_data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	/* Stop clears started before abort/close. A pending IRQ only needs an ACK. */
	if (!data->common.started || data->pm_transition || data->suspended || data->pm_fault) {
		R_BSP_IrqStatusClear(R_FSP_CurrentIrqGet());
		k_spin_unlock(&data->lock, key);
		return true;
	}

	if (!data->header_tx.active) {
		k_spin_unlock(&data->lock, key);
		return false;
	}

	R_BSP_IrqStatusClear(R_FSP_CurrentIrqGet());

	reg = data->fsp_ctrl.p_reg;
	uint8_t errors = reg->LEST_LIN;

	if (errors == 0U && (reg->LST & R_RLN30_LST_HTRC_Msk) == 0U) {
		k_spin_unlock(&data->lock, key);
		return true;
	}

	if (errors != 0U) {
		event.type = LIN_EVT_ERR;
		event.status = (errors & R_RLN30_LEST_LIN_TER_Msk) != 0U ? -ETIMEDOUT : -EIO;
		if (errors & R_RLN30_LEST_LIN_BER_Msk) {
			event.error_flags |= LIN_ERR_BUS_COLLISION;
		}
		if (errors & R_RLN30_LEST_LIN_FER_Msk) {
			event.error_flags |= LIN_ERR_FRAMING;
		}
		if (errors & R_RLN30_LEST_LIN_CSER_Msk) {
			event.error_flags |= LIN_ERR_INVALID_CHECKSUM;
		}
	} else {
		event.type = LIN_EVT_TX_HEADER;
		event.header.pid = data->fsp_ctrl.last_pid;
	}

	if (RP_RLIN3_LIN_StartFrameFinish(&data->fsp_ctrl, &data->header_tx) == FSP_SUCCESS) {
		lin_renesas_rh850_transfer_release(dev);
	} else {
		/* Keep ownership until stop retries cleanup; do not publish TX success. */
		lin_renesas_rh850_mark_fault(dev);
		event.type = LIN_EVT_ERR;
		event.status = -EIO;
	}
	callback = data->common.callback;
	user_data = data->common.callback_data;
	k_spin_unlock(&data->lock, key);
	if (callback != NULL) {
		callback(dev, &event, user_data);
	}
	return true;
}

static int lin_renesas_rh850_abort_transmission(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	fsp_err_t err;

	if (data->header_tx.active) {
		err = RP_RLIN3_LIN_StartFrameFinish(&data->fsp_ctrl, &data->header_tx);
	} else {
		err = cfg->fsp_api->communicationAbort(&data->fsp_ctrl);
	}
	if (err != FSP_SUCCESS) {
		LOG_DBG("LIN communication abort failed: %d", (int)err);
		return -EIO;
	}

	return 0;
}

/* Control operations and PM serialize transceiver changes. */
static int lin_renesas_rh850_transceiver_disable(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct device *transceiver_dev = lin_get_transceiver(dev);
	int ret = 0;

	if (transceiver_dev != NULL) {
		ret = lin_transceiver_disable(transceiver_dev);
	}
	data->transceiver_disable_pending = (ret < 0);
	return ret;
}

static int lin_renesas_rh850_start(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	const struct device *transceiver_dev = lin_get_transceiver(dev);
	k_spinlock_key_t key;
	int ret = 0;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	k_mutex_lock(&data->inst_mutex, K_FOREVER);
	ret = lin_renesas_rh850_operation_begin(dev);
	if (ret < 0) {
		k_mutex_unlock(&data->inst_mutex);
		return ret;
	}

	if (data->common.started) {
		ret = -EALREADY;
		goto end;
	}

	/* Also restores pins after an unsuccessful PM rollback. */
	ret = pinctrl_apply_state(cfg->pin_config, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		goto end;
	}

	if (transceiver_dev != NULL) {
		ret = lin_transceiver_enable(transceiver_dev, data->common.config.mode);
		if (ret < 0) {
			LOG_DBG("LIN transceiver enable failed");
			(void)lin_renesas_rh850_transceiver_disable(dev);
			goto end;
		}
		data->transceiver_disable_pending = false;
	}

	data->fsp_cfg.p_callback = lin_renesas_rh850_callback_adapter;
	data->fsp_cfg.p_context = (void *)dev;

	/* HAL Open enables RX interrupts; publish started before an ISR can run. */
	key = k_spin_lock(&data->lock);
	ret = cfg->fsp_api->open(&data->fsp_ctrl, &data->fsp_cfg);
	if (ret == FSP_SUCCESS) {
		data->header_received = false;
		data->common.started = true;
		data->pm_fault = false;
	} else if (ret == FSP_ERR_TIMEOUT) {
		/* Open has not enabled IRQs yet. Keep the clock if reset also fails. */
		data->pm_fault = RP_RLIN3_LIN_SetMode(&data->fsp_ctrl, 0U) != FSP_SUCCESS;
		lin_renesas_rh850_pm_update(dev);
		ret = -ETIMEDOUT;
	} else if (ret == FSP_ERR_INVALID_MODE) {
		ret = -EINVAL;
	} else {
		ret = -EIO;
	}
	k_spin_unlock(&data->lock, key);

	if (ret < 0) {
		(void)lin_renesas_rh850_transceiver_disable(dev);
	}
end:
	ret = lin_renesas_rh850_operation_end(dev, ret);
	k_mutex_unlock(&data->inst_mutex);
	return ret;
}

static int lin_renesas_rh850_stop(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	k_spinlock_key_t key;
	int ret = 0;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	k_mutex_lock(&data->inst_mutex, K_FOREVER);
	ret = lin_renesas_rh850_operation_begin(dev);
	if (ret < 0) {
		k_mutex_unlock(&data->inst_mutex);
		return ret;
	}

	if (!data->common.started) {
		if (data->pm_fault) {
			/* Complete reset after an Open timeout before releasing PM protection. */
			key = k_spin_lock(&data->lock);
			ret = RP_RLIN3_LIN_SetMode(&data->fsp_ctrl, 0U);
			k_spin_unlock(&data->lock, key);
			if (ret != FSP_SUCCESS) {
				ret = -ETIMEDOUT;
				goto end;
			}
			goto disable_transceiver;
		}
		if (data->transceiver_disable_pending) {
			goto disable_transceiver;
		}
		ret = -EALREADY;
		goto end;
	}

	/* Exclude responder calls before aborting or closing the HAL. */
	key = k_spin_lock(&data->lock);
	data->common.started = false;
	data->header_received = false;
	k_spin_unlock(&data->lock, key);

	ret = lin_renesas_rh850_abort_transmission(dev);
	if (ret < 0) {
		key = k_spin_lock(&data->lock);
		lin_renesas_rh850_mark_fault(dev);
		k_spin_unlock(&data->lock, key);
		goto restore_started;
	}

	key = k_spin_lock(&data->lock);
	lin_renesas_rh850_transfer_release(dev);
	k_spin_unlock(&data->lock, key);

	ret = cfg->fsp_api->close(&data->fsp_ctrl);
	if (ret != FSP_SUCCESS) {
		LOG_DBG("LIN close failed");
		key = k_spin_lock(&data->lock);
		lin_renesas_rh850_mark_fault(dev);
		k_spin_unlock(&data->lock, key);
		ret = -EIO;
		goto restore_started;
	}

disable_transceiver:
	/* A successful stop closes the HAL and ends PM fault recovery. */
	key = k_spin_lock(&data->lock);
	data->pm_fault = false;
	k_spin_unlock(&data->lock, key);
	ret = lin_renesas_rh850_transceiver_disable(dev);
	if (ret < 0) {
		LOG_DBG("LIN transceiver disable failed; stop may be retried");
	}
	goto end;

restore_started:
	key = k_spin_lock(&data->lock);
	data->common.started = true;
	k_spin_unlock(&data->lock, key);
end:
	ret = lin_renesas_rh850_operation_end(dev, ret);
	k_mutex_unlock(&data->inst_mutex);
	return ret;
}

static int lin_renesas_rh850_configure(const struct device *dev, const struct lin_config *config)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	lin_cfg_t next_cfg;
	rlin3_lin_extended_cfg_t next_extend;
	rlin3_lin_instance_ctrl_t baud_ctrl = {0};
	int ret = 0;
	fsp_err_t fsp_err;

	if (config == NULL) {
		return -EINVAL;
	}

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	k_mutex_lock(&data->inst_mutex, K_FOREVER);
	ret = lin_renesas_rh850_operation_begin(dev);
	if (ret < 0) {
		k_mutex_unlock(&data->inst_mutex);
		return ret;
	}

	if (data->common.started) {
		ret = -EBUSY;
		goto end;
	}

	if (config->mode != LIN_MODE_COMMANDER && config->mode != LIN_MODE_RESPONDER) {
		ret = -EINVAL;
		goto end;
	}

	next_cfg = data->fsp_cfg;
	next_extend = data->fsp_extend;

	next_cfg.mode = config->mode == LIN_MODE_COMMANDER ? LIN_MODE_MASTER : LIN_MODE_SLAVE;

	if (config->baudrate == 0U || config->baudrate < cfg->common.min_bitrate ||
	    config->baudrate > cfg->common.max_bitrate) {
		ret = -EINVAL;
		goto end;
	}

	if (config->mode == LIN_MODE_COMMANDER) {
		if (config->break_len < 13U || config->break_len > 28U) {
			ret = -EINVAL;
			goto end;
		}

		if (config->break_delimiter_len < 1U || config->break_delimiter_len > 4U) {
			ret = -EINVAL;
			goto end;
		}

		next_extend.lin_setting_u.lin_setting_b.bfw_low = config->break_len - 13U;
		next_extend.lin_setting_u.lin_setting_b.bfw_high = config->break_delimiter_len - 1U;
	} else {
		/* Fixed reception threshold selected by this driver. */
		next_extend.lin_setting_u.lin_setting_b.bfw_low = 0U;
	}

	/* Reject flags not implemented by this driver. */
	const lin_config_flags_t supported_flags = LIN_BUS_AUTO_SYNC | LIN_BUS_CONFLICT_DETECTION;

	if ((config->flags & ~supported_flags) != 0U) {
		ret = -ENOTSUP;
		goto end;
	}

	bool auto_sync = (config->flags & LIN_BUS_AUTO_SYNC) != 0U;

	if (auto_sync && !IS_ENABLED(CONFIG_LIN_AUTO_SYNCHRONIZATION)) {
		ret = -ENOTSUP;
		goto end;
	}

	if (config->mode == LIN_MODE_COMMANDER) {
		if (auto_sync) {
			ret = -ENOTSUP;
			goto end;
		}
		next_extend.slave_mode = LIN_MODE_SLAVE_DISABLE;
	} else {
		next_extend.slave_mode = auto_sync ? LIN_MODE_SLAVE_AUTO : LIN_MODE_SLAVE_FIXED;
	}

	/* Calculate from the pending configuration without changing the live HAL control block. */
	next_cfg.p_extend = &next_extend;
	baud_ctrl.p_cfg = &next_cfg;
	fsp_err =
		R_RLIN3_LIN_BaudCalculate(&baud_ctrl, config->baudrate, &next_extend.baud_setting);
	if (fsp_err != FSP_SUCCESS) {
		ret = -EINVAL;
		goto end;
	}

	/*
	 * LWUP.WUTL encodes 1..16 Tbits as 0..15.
	 * Keep LWBR0=0 so wakeup uses the same selected clock as operation mode.
	 * Target 500 us, with margin from the LIN 250 us lower limit.
	 */
	uint32_t wakeup_bits = DIV_ROUND_UP(
		(uint64_t)config->baudrate * LIN_RENESAS_RH850_WAKEUP_TARGET_US, USEC_PER_SEC);

	next_extend.wakeup_setting.wk_setting_b.wk_clock_src = 0U;
	next_extend.wakeup_setting.wk_setting_b.wk_width =
		MIN(wakeup_bits, LIN_RENESAS_RH850_WAKEUP_MAX_BITS) - 1U;
	next_extend.err_detect_cfg.err_detect_enb_b.enb_bit_err =
		(config->flags & LIN_BUS_CONFLICT_DETECTION) != 0U;

	data->fsp_extend = next_extend;
	data->fsp_cfg = next_cfg;
	data->fsp_cfg.p_extend = &data->fsp_extend;
	data->common.config = *config;
end:
	ret = lin_renesas_rh850_operation_end(dev, ret);
	k_mutex_unlock(&data->inst_mutex);
	return ret;
}

static int lin_renesas_rh850_get_config(const struct device *dev, struct lin_config *config)
{
	struct lin_renesas_rh850_data *data = dev->data;

	if (config == NULL) {
		return -EINVAL;
	}
	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	k_mutex_lock(&data->inst_mutex, K_FOREVER);
	*config = data->common.config;
	k_mutex_unlock(&data->inst_mutex);
	return 0;
}

static int lin_message_parameter_validate(const struct lin_msg *const msg)
{
	if (msg == NULL) {
		return -EINVAL;
	}

	if ((msg->id & (uint8_t)~LIN_ID_MASK) != 0) {
		return -EINVAL;
	}

	if ((msg->checksum_type != LIN_CHECKSUM_CLASSIC) &&
	    (msg->checksum_type != LIN_CHECKSUM_ENHANCED)) {
		return -EINVAL;
	}

	if (msg->data_len > LIN_MAX_DLEN) {
		return -EINVAL;
	}

	return 0;
}

/* Caller must serialize access to the device configuration and started flag. */
static int lin_renesas_rh850_check_ready(const struct lin_renesas_rh850_data *data,
					 enum lin_mode expected_mode)
{
	if (data->pm_fault) {
		return -EIO;
	}
	if (data->suspended || data->pm_transition) {
		return -EACCES;
	}

	if (!data->common.started) {
		return -ENETDOWN;
	}

	if (data->common.config.mode != expected_mode) {
		return -EPERM;
	}

	return 0;
}

/* Caller holds data->lock. Success reserves transfer_sem. */
static int lin_renesas_rh850_transfer_acquire(const struct device *dev, enum lin_mode expected_mode,
					      k_timeout_t timeout)
{
	struct lin_renesas_rh850_data *data = dev->data;
	int ret;

	ret = lin_renesas_rh850_check_ready(data, expected_mode);
	if (ret != 0) {
		return ret;
	}

	ret = k_sem_take(&data->transfer_sem, K_NO_WAIT);
	if (ret != 0) {
		LOG_ERR("LIN busy: transfer_sem, ret=%d", ret);
		return -EBUSY;
	}

	if (!K_TIMEOUT_EQ(timeout, K_NO_WAIT) && !K_TIMEOUT_EQ(timeout, K_FOREVER)) {
		data->transfer_deadline = sys_timepoint_calc(timeout);
		data->timeout_active = true;
		ret = k_work_reschedule(&data->timeout_work,
					sys_timepoint_timeout(data->transfer_deadline));
		if (ret < 0) {
			lin_renesas_rh850_transfer_release(dev);
			return ret;
		}
	}

	lin_renesas_rh850_pm_update(dev);
	return 0;
}

/* Caller holds data->lock; neither validation nor semaphore acquisition waits. */
static int lin_renesas_rh850_responder_acquire(const struct device *dev, uint8_t id,
					       k_timeout_t timeout)
{
	struct lin_renesas_rh850_data *data = dev->data;
	int ret;

	ret = lin_renesas_rh850_transfer_acquire(dev, LIN_MODE_RESPONDER, timeout);
	if (ret != 0) {
		return ret;
	}

	if (!data->header_received) {
		ret = -EFAULT;
	} else if (id != (data->fsp_ctrl.last_pid & LIN_ID_MASK)) {
		ret = -EINVAL;
	} else {
		return 0;
	}

	lin_renesas_rh850_transfer_release(dev);
	return ret;
}

static void lin_renesas_rh850_tx_prepare(const struct lin_msg *msg,
					 struct lin_renesas_rh850_data *data)
{
	lin_transfer_params_t *params = &data->transfer_params;

	params->id = msg->id;
	params->num_bytes = msg->data_len;
	params->checksum_type = msg->checksum_type == LIN_CHECKSUM_CLASSIC
					? LIN_CHECKSUM_TYPE_CLASSIC
					: LIN_CHECKSUM_TYPE_ENHANCED;

	if (msg->data_len > 0U) {
		memcpy(data->tx_buffer, msg->data, msg->data_len);
		params->p_buffer.p_data = data->tx_buffer;
	} else {
		params->p_buffer.p_data = NULL;
	}
}

static int lin_renesas_rh850_send(const struct device *dev, const struct lin_msg *msg,
				  k_timeout_t timeout)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	k_spinlock_key_t key;
	fsp_err_t fsp_err;
	int ret;

	ret = lin_message_parameter_validate(msg);
	if (ret != 0) {
		return ret;
	}

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	ret = k_mutex_lock(&data->inst_mutex, K_FOREVER);
	if (ret != 0) {
		return ret;
	}

	ret = lin_renesas_rh850_operation_begin(dev);
	if (ret < 0) {
		k_mutex_unlock(&data->inst_mutex);
		return ret;
	}

	key = k_spin_lock(&data->lock);
	ret = lin_renesas_rh850_transfer_acquire(dev, LIN_MODE_COMMANDER, timeout);
	if (ret != 0) {
		goto unlock;
	}

	lin_renesas_rh850_tx_prepare(msg, data);

	if (msg->data_len == 0U) {
		fsp_err = RP_RLIN3_LIN_StartFrameWrite(&data->fsp_ctrl, &data->header_tx, msg->id);
	} else {
		fsp_err = cfg->fsp_api->write(&data->fsp_ctrl, &data->transfer_params);
	}
	if (fsp_err != FSP_SUCCESS) {
		/* HAL returns errors before starting the transfer. */
		lin_renesas_rh850_transfer_release(dev);
		switch (fsp_err) {
		case FSP_ERR_IN_USE:
			LOG_ERR("LIN busy: HAL Write returned FSP_ERR_IN_USE");
			ret = -EBUSY;
			break;
		case FSP_ERR_NOT_OPEN:
			ret = -ENETDOWN;
			break;
		case FSP_ERR_INVALID_ARGUMENT:
			ret = -EINVAL;
			break;
		default:
			ret = -EIO;
			break;
		}
		goto unlock;
	}

	/* The completion/error callback releases the transfer semaphore. */
	ret = 0;

unlock:
	k_spin_unlock(&data->lock, key);
	ret = lin_renesas_rh850_operation_end(dev, ret);
	k_mutex_unlock(&data->inst_mutex);
	return ret;
}

static void lin_renesas_rh850_rx_prepare(struct lin_msg *msg, struct lin_renesas_rh850_data *data)
{
	lin_transfer_params_t *params = &data->transfer_params;

	params->id = msg->id;
	params->p_buffer.p_data = msg->data;
	params->num_bytes = msg->data_len;
	params->checksum_type = msg->checksum_type == LIN_CHECKSUM_CLASSIC
					? LIN_CHECKSUM_TYPE_CLASSIC
					: LIN_CHECKSUM_TYPE_ENHANCED;
}

static int lin_renesas_rh850_receive(const struct device *dev, struct lin_msg *msg,
				     k_timeout_t timeout)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	k_spinlock_key_t key;
	fsp_err_t fsp_err;
	int ret;

	ret = lin_message_parameter_validate(msg);
	if (ret != 0) {
		return ret;
	}

	if (msg->data_len == 0U) {
		return -EINVAL;
	}

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	ret = k_mutex_lock(&data->inst_mutex, K_FOREVER);
	if (ret != 0) {
		return ret;
	}

	ret = lin_renesas_rh850_operation_begin(dev);
	if (ret < 0) {
		k_mutex_unlock(&data->inst_mutex);
		return ret;
	}

	key = k_spin_lock(&data->lock);
	ret = lin_renesas_rh850_transfer_acquire(dev, LIN_MODE_COMMANDER, timeout);
	if (ret != 0) {
		goto unlock;
	}

	lin_renesas_rh850_rx_prepare(msg, data);

	fsp_err = cfg->fsp_api->read(&data->fsp_ctrl, &data->transfer_params);
	if (fsp_err != FSP_SUCCESS) {
		/* HAL Read returns errors before starting the transfer. */
		lin_renesas_rh850_transfer_release(dev);
		switch (fsp_err) {
		case FSP_ERR_IN_USE:
			ret = -EBUSY;
			break;
		case FSP_ERR_NOT_OPEN:
			ret = -ENETDOWN;
			break;
		case FSP_ERR_INVALID_ARGUMENT:
			ret = -EINVAL;
			break;
		default:
			ret = -EIO;
			break;
		}
		goto unlock;
	}

	/* Keep the transfer semaphore until the read is complete. */
	ret = 0;

unlock:
	k_spin_unlock(&data->lock, key);
	ret = lin_renesas_rh850_operation_end(dev, ret);
	k_mutex_unlock(&data->inst_mutex);
	return ret;
}

static int lin_renesas_rh850_response(const struct device *dev, const struct lin_msg *msg,
				      k_timeout_t timeout)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	k_spinlock_key_t key;
	fsp_err_t fsp_err;
	int ret;

	ret = lin_message_parameter_validate(msg);
	if (ret != 0) {
		return ret;
	}

	if (msg->data_len == 0U) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);
	ret = lin_renesas_rh850_responder_acquire(dev, msg->id, timeout);
	if (ret != 0) {
		goto unlock;
	}

	lin_renesas_rh850_tx_prepare(msg, data);

	fsp_err = cfg->fsp_api->write(&data->fsp_ctrl, &data->transfer_params);
	if (fsp_err != FSP_SUCCESS) {
		/* HAL Write returns errors before starting the transfer. */
		lin_renesas_rh850_transfer_release(dev);
		switch (fsp_err) {
		case FSP_ERR_IN_USE:
			ret = -EBUSY;
			break;
		case FSP_ERR_NOT_OPEN:
			ret = -ENETDOWN;
			break;
		case FSP_ERR_INVALID_ARGUMENT:
			ret = -EINVAL;
			break;
		default:
			ret = -EIO;
			break;
		}
		goto unlock;
	}

	/* A header can start only one response transfer. */
	data->header_received = false;
	ret = 0;

unlock:
	k_spin_unlock(&data->lock, key);
	return ret;
}

static int lin_renesas_rh850_read(const struct device *dev, struct lin_msg *msg,
				  k_timeout_t timeout)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	k_spinlock_key_t key;
	fsp_err_t fsp_err;
	int ret;

	ret = lin_message_parameter_validate(msg);
	if (ret != 0) {
		return ret;
	}

	if (msg->data_len == 0U) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);
	ret = lin_renesas_rh850_responder_acquire(dev, msg->id, timeout);
	if (ret != 0) {
		goto unlock;
	}

	lin_renesas_rh850_rx_prepare(msg, data);

	fsp_err = cfg->fsp_api->read(&data->fsp_ctrl, &data->transfer_params);
	if (fsp_err != FSP_SUCCESS) {
		/* HAL Read returns errors before starting the transfer. */
		lin_renesas_rh850_transfer_release(dev);
		switch (fsp_err) {
		case FSP_ERR_IN_USE:
			ret = -EBUSY;
			break;
		case FSP_ERR_NOT_OPEN:
			ret = -ENETDOWN;
			break;
		case FSP_ERR_INVALID_ARGUMENT:
			ret = -EINVAL;
			break;
		default:
			ret = -EIO;
			break;
		}
		goto unlock;
	}

	/* A header can start only one response transfer. */
	data->header_received = false;
	ret = 0;

unlock:
	k_spin_unlock(&data->lock, key);
	return ret;
}

/* Caller holds data->lock and owns transfer_sem. */
static int lin_renesas_rh850_wakeup_finish(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;

	/* Stop wakeup reception/transmission before changing the HAL mode. */
	if (cfg->fsp_api->communicationAbort(&data->fsp_ctrl) != FSP_SUCCESS) {
		lin_renesas_rh850_mark_fault(dev);
		return -EIO;
	}

	if (R_RLIN3_LIN_ModeSwitch(&data->fsp_ctrl, RLIN3_LIN_MODE_OPERATION) != FSP_SUCCESS) {
		lin_renesas_rh850_mark_fault(dev);
		return -EIO;
	}

	return 0;
}

/* A queued old timeout must never abort a newer transaction before its deadline. */
static void lin_renesas_rh850_timeout_handler(struct k_work *work)
{
	struct lin_renesas_rh850_data *data = CONTAINER_OF(
		k_work_delayable_from_work(work), struct lin_renesas_rh850_data, timeout_work);
	const struct device *dev = data->dev;
	struct lin_event event = {.type = LIN_EVT_ERR, .status = -ETIMEDOUT};
	lin_event_callback_t callback;
	void *user_data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	int ret;

	if (!data->timeout_active || !data->common.started || data->suspended ||
	    data->pm_transition || k_sem_count_get(&data->transfer_sem) != 0U) {
		goto unlock;
	}

	if (!sys_timepoint_expired(data->transfer_deadline)) {
		ret = k_work_reschedule(&data->timeout_work,
					sys_timepoint_timeout(data->transfer_deadline));
		if (ret >= 0) {
			goto unlock;
		}
		event.status = -EIO;
	}

	data->timeout_active = false;
	data->header_received = false;
	if (data->fsp_ctrl.status == RLIN3_LIN_MODE_WAKEUP) {
		ret = lin_renesas_rh850_wakeup_finish(dev);
	} else {
		ret = lin_renesas_rh850_abort_transmission(dev);
	}
	if (ret == 0) {
		lin_renesas_rh850_transfer_release(dev);
	} else {
		/* Keep ownership and PM protection until stop/start recovers the HAL. */
		lin_renesas_rh850_mark_fault(dev);
		event.status = -EIO;
	}
	callback = data->common.callback;
	user_data = data->common.callback_data;
	k_spin_unlock(&data->lock, key);
	if (callback != NULL) {
		callback(dev, &event, user_data);
	}
	return;

unlock:
	k_spin_unlock(&data->lock, key);
}

static int lin_renesas_rh850_wakeup_send(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	k_spinlock_key_t key;
	fsp_err_t err;
	int ret;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	ret = k_mutex_lock(&data->inst_mutex, K_FOREVER);
	if (ret != 0) {
		return ret;
	}

	ret = lin_renesas_rh850_operation_begin(dev);
	if (ret < 0) {
		k_mutex_unlock(&data->inst_mutex);
		return ret;
	}

	key = k_spin_lock(&data->lock);
	uint32_t wakeup_bits = data->fsp_extend.wakeup_setting.wk_setting_b.wk_width + 1U;

	if ((uint64_t)wakeup_bits * USEC_PER_SEC >
	    (uint64_t)data->common.config.baudrate * LIN_RENESAS_RH850_WAKEUP_MAX_US) {
		/* At very low bitrates even one bit exceeds the allowed wakeup pulse. */
		ret = -ENOTSUP;
		goto unlock;
	}
	/* Both commander and responder may initiate a wakeup signal. */
	ret = lin_renesas_rh850_transfer_acquire(dev, data->common.config.mode,
						 LIN_RENESAS_RH850_WAKEUP_TIMEOUT);
	if (ret != 0) {
		goto unlock;
	}

	err = R_RLIN3_LIN_ModeSwitch(&data->fsp_ctrl, RLIN3_LIN_MODE_WAKEUP);
	if (err == FSP_ERR_TIMEOUT) {
		/* A partial mode change retains transfer and PM ownership for recovery. */
		lin_renesas_rh850_mark_fault(dev);
		ret = -ETIMEDOUT;
		goto unlock;
	}
	if (err == FSP_SUCCESS) {
		data->header_received = false;
		err = cfg->fsp_api->wakeupSend(&data->fsp_ctrl);
		if (err == FSP_SUCCESS) {
			/* TX_WAKEUP_COMPLETE restores operation mode and releases the bus. */
			ret = 0;
			goto unlock;
		}

		if (lin_renesas_rh850_wakeup_finish(dev) != 0) {
			/* Keep the bus reserved until stop/start recovers the device. */
			ret = -EIO;
			goto unlock;
		}
	}

	lin_renesas_rh850_transfer_release(dev);
	switch (err) {
	case FSP_ERR_IN_USE:
		ret = -EBUSY;
		break;
	case FSP_ERR_NOT_OPEN:
		ret = -ENETDOWN;
		break;
	case FSP_ERR_UNSUPPORTED:
		ret = -ENOTSUP;
		break;
	default:
		ret = -EIO;
		break;
	}

unlock:
	k_spin_unlock(&data->lock, key);
	ret = lin_renesas_rh850_operation_end(dev, ret);
	k_mutex_unlock(&data->inst_mutex);
	return ret;
}

static int lin_renesas_rh850_set_event_callback(const struct device *dev,
						lin_event_callback_t callback, void *user_data)
{
	struct lin_renesas_rh850_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->common.callback = callback;
	data->common.callback_data = user_data;

	k_spin_unlock(&data->lock, key);
	return 0;
}

static int lin_renesas_rh850_set_rx_filter(const struct device *dev,
					   const struct lin_filter *filter)
{
	struct lin_renesas_rh850_data *data = dev->data;
	k_spinlock_key_t key;
	int ret = 0;

	if (filter == NULL) {
		return -EINVAL;
	}
	key = k_spin_lock(&data->lock);
	if (data->common.config.mode != LIN_MODE_RESPONDER) {
		ret = -EPERM;
	} else if (data->operation_active || data->pm_transition ||
		   k_sem_count_get(&data->transfer_sem) == 0U) {
		ret = -EBUSY;
	} else {
		/* The new filter applies to subsequent headers. */
		data->filter = *filter;
		data->filter_enabled = true;
	}
	k_spin_unlock(&data->lock, key);
	return ret;
}

/* Caller holds data->lock. A set mask bit participates in the PID comparison. */
static bool lin_renesas_rh850_filter_match(const struct lin_renesas_rh850_data *data, uint8_t pid)
{
	const struct lin_filter *filter = &data->filter;

	return !data->filter_enabled || (((pid ^ filter->primary_pid) & filter->mask) == 0U) ||
	       (filter->secondary_pid != 0U &&
		((pid ^ filter->secondary_pid) & filter->mask) == 0U);
}

static void lin_renesas_rh850_callback_adapter(lin_callback_args_t *p_args)
{
	const struct device *dev;
	struct lin_renesas_rh850_data *data;
	struct lin_event event = {0};
	lin_event_callback_t callback;
	void *user_data;
	k_spinlock_key_t key;
	bool complete_transfer = false;
	bool error = false;

	if ((p_args == NULL) || (p_args->p_context == NULL)) {
		return;
	}

	dev = p_args->p_context;
	data = dev->data;

	switch (p_args->event) {
	case LIN_EVENT_RX_HEADER_COMPLETE:
		event.type = LIN_EVT_RX_HEADER;
		event.header.pid = p_args->pid;
		break;
	case LIN_EVENT_TX_HEADER_COMPLETE:
		event.type = LIN_EVT_TX_HEADER;
		event.header.pid = p_args->pid;
		break;
	case LIN_EVENT_RX_DATA_COMPLETE:
		event.type = LIN_EVT_RX_DATA;
		event.data.pid = p_args->pid;
		event.data.bytes_received = p_args->bytes_received;
		event.data.checksum = p_args->checksum;
		complete_transfer = true;
		break;
	case LIN_EVENT_TX_DATA_COMPLETE:
		event.type = LIN_EVT_TX_DATA;
		event.data.pid = p_args->pid;
		complete_transfer = true;
		break;
	case LIN_EVENT_RX_WAKEUP_COMPLETE:
		event.type = LIN_EVT_RX_WAKEUP;
		break;
	case LIN_EVENT_TX_WAKEUP_COMPLETE:
		event.type = LIN_EVT_TX_WAKEUP;
		complete_transfer = true;
		break;
	case LIN_EVENT_ERR_BUS_COLLISION_DETECTED:
		event.error_flags = LIN_ERR_BUS_COLLISION;
		error = true;
		break;
	case LIN_EVENT_ERR_INVALID_CHECKSUM:
		event.error_flags = LIN_ERR_INVALID_CHECKSUM;
		error = true;
		break;
	case LIN_EVENT_ERR_COUNTER_OVERFLOW:
		event.error_flags = LIN_ERR_COUNTER_OVERFLOW;
		error = true;
		break;
	case LIN_EVENT_ERR_OVERRUN:
		event.error_flags = LIN_ERR_OVERRUN;
		error = true;
		break;
	case LIN_EVENT_ERR_PARITY:
		event.error_flags = LIN_ERR_PARITY;
		error = true;
		break;
	case LIN_EVENT_ERR_FRAMING:
		event.error_flags = LIN_ERR_FRAMING;
		error = true;
		break;
	case LIN_EVENT_ERR_TIMEOUT:
		event.status = -ETIMEDOUT;
		error = true;
		break;
	case LIN_EVENT_ERR_SYNC:
	case LIN_EVENT_ERR_RESPONSE_PREPARE:
	case LIN_EVENT_ERR_PHYSICAL_BUS:
		/* Zephyr has no corresponding error flag for these HAL events. */
		error = true;
		break;
	default:
		return;
	}

	if (error) {
		event.type = LIN_EVT_ERR;
		if (event.status == 0) {
			event.status = -EIO;
		}
	}

	key = k_spin_lock(&data->lock);
	if (data->pm_fault) {
		goto unlock;
	}
	if (!data->common.started || data->suspended || data->pm_transition) {
		goto unlock;
	}

	if ((complete_transfer || error) && (data->fsp_ctrl.status == RLIN3_LIN_MODE_WAKEUP) &&
	    (k_sem_count_get(&data->transfer_sem) == 0U)) {
		if (lin_renesas_rh850_wakeup_finish(dev) != 0) {
			/* Preserve bus ownership until an explicit stop/start recovery. */
			event.type = LIN_EVT_ERR;
			event.status = -EIO;
			goto notify;
		}
	}

	if (event.type == LIN_EVT_RX_HEADER) {
		if ((data->common.config.mode != LIN_MODE_RESPONDER) ||
		    (k_sem_count_get(&data->transfer_sem) == 0U)) {
			goto unlock;
		}
		if (lin_renesas_rh850_filter_match(data, p_args->pid) && data->common.callback) {
			uint32_t sequence = ++data->header_sequence;

			data->header_received = true;
			callback = data->common.callback;
			user_data = data->common.callback_data;
			k_spin_unlock(&data->lock, key);
			callback(dev, &event, user_data);
			key = k_spin_lock(&data->lock);

			/* read/response consumes the header. A nested event may replace it. */
			if (!data->header_received || data->header_sequence != sequence) {
				goto unlock;
			}
		}

		/* A responder must start TX/RX within its header callback. */
		data->header_received = false;
		if (R_RLIN3_LIN_NoResponseRequest(&data->fsp_ctrl) != FSP_SUCCESS) {
			event.type = LIN_EVT_ERR;
			event.status = -EIO;
			goto notify;
		}
		goto unlock;
	} else if (event.type == LIN_EVT_TX_HEADER) {
		if ((data->common.config.mode != LIN_MODE_COMMANDER) ||
		    (k_sem_count_get(&data->transfer_sem) != 0U)) {
			goto unlock;
		}
	} else if (complete_transfer) {
		/* Ignore completion notifications when no transaction owns the bus. */
		if (k_sem_count_get(&data->transfer_sem) != 0U) {
			goto unlock;
		}
		data->header_received = false;
		lin_renesas_rh850_transfer_release(dev);
	} else if (error) {
		data->header_received = false;
		lin_renesas_rh850_transfer_release(dev);
	}

notify:
	callback = data->common.callback;
	user_data = data->common.callback_data;
	k_spin_unlock(&data->lock, key);

	/* The application may call response/read or replace its callback here. */
	if (callback != NULL) {
		callback(dev, &event, user_data);
	}
	return;

unlock:
	k_spin_unlock(&data->lock, key);
}

/* Error delivery uses the common source when interrupt outputs are combined. */
static IRQn_Type lin_renesas_rh850_error_irq(struct lin_renesas_rh850_data *data)
{
	const rlin3_lin_extended_cfg_t *extend = &data->fsp_extend;

	if (extend->lin_setting_u.lin_setting_b.interrupt_output == 0U) {
		return extend->lin_irq;
	}
	return extend->eri_irq;
}

/* Clear pending requests for the selected interrupt outputs. */
static void lin_renesas_rh850_pm_clear_irqs(struct lin_renesas_rh850_data *data)
{
	const rlin3_lin_extended_cfg_t *extend = &data->fsp_extend;

	if (extend->lin_setting_u.lin_setting_b.interrupt_output == 0U) {
		R_BSP_IrqStatusClear(extend->lin_irq);
		return;
	}
	R_BSP_IrqStatusClear(extend->txi_irq);
	R_BSP_IrqStatusClear(extend->rxi_irq);
	R_BSP_IrqStatusClear(extend->eri_irq);
}

/* Keep the HAL open; reset mode retains LIN configuration. */
static int lin_renesas_rh850_pm_reset(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	R_RLN30_Type *reg = data->fsp_ctrl.p_reg;
	int ret;

	if (!data->common.started) {
		return 0;
	}

	/* Mask error delivery before reset, as required when timeout detection is on. */
	IRQn_Type irq = lin_renesas_rh850_error_irq(data);

	if (irq_is_enabled(irq)) {
		data->pm_error_irq_enabled = true;
		R_BSP_IrqDisable(irq);
	}
	ret = RP_RLIN3_LIN_SetMode(&data->fsp_ctrl, data->pm_lcuc & ~R_RLN30_LCUC_OM0_Msk);
	if (ret == FSP_SUCCESS) {
		reg->LIE = 0U;
		lin_renesas_rh850_pm_clear_irqs(data);
	}
	return ret == FSP_SUCCESS ? 0 : -EIO;
}

/* Called with data->lock held and the channel clock available. */
static bool lin_renesas_rh850_is_idle(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;

	if (data->pm_busy || data->operation_active || k_sem_count_get(&data->transfer_sem) == 0U ||
	    data->header_received) {
		return false;
	}
	if (!data->common.started) {
		/* Before the first start(), the HAL register pointer is not initialized. */
		return true;
	}
	if (data->common.config.mode == LIN_MODE_RESPONDER) {
		/* LTRC.FTS also enables header listening; keep its clock available. */
		return false;
	}

	/* LIN uses frame/response start bits */
	return data->fsp_ctrl.p_reg->LTRC_b.FTS == 0U && data->fsp_ctrl.p_reg->LTRC_b.RTS == 0U;
}

/* pm_transition reserves the channel while the transceiver driver may sleep. */
static int lin_renesas_rh850_pm_transceiver(const struct device *dev, bool enable,
					    k_spinlock_key_t *key)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct device *phy = lin_get_transceiver(dev);
	int ret;

	if (!data->pm_manage_transceiver) {
		return 0;
	}

	k_spin_unlock(&data->lock, *key);
	ret = enable ? lin_transceiver_enable(phy, data->common.config.mode)
		     : lin_transceiver_disable(phy);
	*key = k_spin_lock(&data->lock);
	data->transceiver_disable_pending = ret < 0;
	lin_renesas_rh850_pm_update(dev);
	return ret;
}

/* Restore pins, transceiver and mode without re-entering HAL Open polling. */
static int lin_renesas_rh850_pm_restore(const struct device *dev, k_spinlock_key_t *key)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	int ret;

	ret = pinctrl_apply_state(cfg->pin_config, PINCTRL_STATE_DEFAULT);
	if (ret < 0 || !data->common.started) {
		return ret;
	}

	if (data->pm_manage_transceiver) {
		ret = lin_renesas_rh850_pm_transceiver(dev, true, key);
		if (ret < 0) {
			(void)lin_renesas_rh850_pm_transceiver(dev, false, key);
			return ret;
		}
	}

	if ((data->fsp_ctrl.p_reg->LMST & R_RLN30_LMST_OMM0_Msk) == 0U) {
		data->fsp_ctrl.p_reg->LIE = data->pm_lie;
	}
	ret = RP_RLIN3_LIN_SetMode(&data->fsp_ctrl, data->pm_lcuc);
	if (ret != FSP_SUCCESS) {
		(void)lin_renesas_rh850_pm_transceiver(dev, false, key);
		return -EIO;
	}

	/* Clear reset-induced errors before unmasking the selected error source. */
	data->fsp_ctrl.p_reg->LEST_LIN = 0U;
	lin_renesas_rh850_pm_clear_irqs(data);
	if (data->pm_error_irq_enabled) {
		RP_RLIN3_LIN_IrqUnmask(lin_renesas_rh850_error_irq(data));
		data->pm_error_irq_enabled = false;
	}
	return 0;
}

static int lin_renesas_rh850_suspend(const struct device *dev)
{
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	struct lin_renesas_rh850_data *data = dev->data;
	const struct device *transceiver_dev = lin_get_transceiver(dev);
	k_spinlock_key_t key;
	int ret;

	/* Check the caller context before taking the spinlock. */
	bool can_yield = k_can_yield();

	key = k_spin_lock(&data->lock);
	if (data->pm_transition) {
		ret = -EBUSY;
		goto unlock;
	}
	if (data->suspended) {
		ret = -EALREADY;
		goto unlock;
	}
	if (!lin_renesas_rh850_is_idle(dev)) {
		ret = -EBUSY;
		goto unlock;
	}
	/* System PM cannot sleep for GPIO expander I/O. Keep the PHY in its
	 * current state across that suspend/resume pair and suspend RLIN3 itself.
	 */
	data->pm_manage_transceiver = transceiver_dev != NULL && can_yield && data->common.started;
	data->pm_transition = true;

	/* Started channels must be idle commanders; no frame/listening state is replayed. */
	if (data->common.started) {
		data->pm_lcuc = data->fsp_ctrl.p_reg->LCUC;
		data->pm_lie = data->fsp_ctrl.p_reg->LIE;
	}
	ret = lin_renesas_rh850_pm_reset(dev);
	if (ret < 0) {
		goto restore;
	}
	if (data->pm_manage_transceiver) {
		ret = lin_renesas_rh850_pm_transceiver(dev, false, &key);
		if (ret < 0) {
			goto restore;
		}
	}
	ret = pinctrl_apply_state(cfg->pin_config, PINCTRL_STATE_SLEEP);
	if (ret == -ENOENT) {
		/* A board may omit the optional sleep state. */
		ret = 0;
	}
	if (ret < 0) {
		goto restore;
	}

	/* Requires the clock provider's shared-gate user count, as in UART PM. */
	ret = clock_control_off(cfg->clock_dev, cfg->clock_subsys);
	if (ret < 0) {
		goto restore;
	}
	data->pm_clock_released = true;
	data->suspended = true;
	data->header_received = false;
	/* Runtime enable suspends before setting its enabled flag and resets usage.
	 * Invalidate the old reference even if an application gets a new one before
	 * the next LIN call. System suspend with runtime PM disabled also reaches here.
	 */
	if (!pm_device_runtime_is_enabled(dev)) {
		atomic_clear(&data->runtime_ref);
	}
	goto finish;

restore:
	/* A failed suspend is not followed by resume. The clock is still owned. */
	if (lin_renesas_rh850_pm_restore(dev, &key) < 0) {
		(void)lin_renesas_rh850_pm_reset(dev);
		(void)lin_renesas_rh850_pm_transceiver(dev, false, &key);
		/* Preserve the open HAL state so stop() can close it during recovery. */
		data->pm_fault = true;
		lin_renesas_rh850_pm_update(dev);
		LOG_ERR("LIN PM rollback failed; stop/start the channel");
		ret = -EIO;
	}
finish:
	data->pm_transition = false;
unlock:
	k_spin_unlock(&data->lock, key);
	return ret;
}

static int lin_renesas_rh850_resume(const struct device *dev)
{
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	struct lin_renesas_rh850_data *data = dev->data;
	k_spinlock_key_t key;
	int ret;

	bool can_yield = k_can_yield();

	key = k_spin_lock(&data->lock);
	if (data->pm_transition) {
		ret = -EBUSY;
		goto unlock;
	}
	if (!data->suspended) {
		ret = -EALREADY;
		goto unlock;
	}
	if (data->common.started && data->pm_manage_transceiver && !can_yield) {
		ret = -EWOULDBLOCK;
		goto unlock;
	}
	data->pm_transition = true;

	/* Supply the clock before restoring pins, transceiver or LIN registers. */
	if (data->pm_clock_released) {
		ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
		if (ret < 0) {
			goto finish;
		}
		data->pm_clock_released = false;
	}
	ret = lin_renesas_rh850_pm_restore(dev, &key);
	if (ret < 0) {
		/* Do not gate an uncertain mode if returning to reset also failed. */
		if (lin_renesas_rh850_pm_reset(dev) < 0) {
			data->pm_fault = true;
			lin_renesas_rh850_pm_update(dev);
			LOG_ERR("LIN resume failed; recover with pm_device_action_run()");
			goto finish;
		}
		if (data->common.started) {
			(void)lin_renesas_rh850_pm_transceiver(dev, false, &key);
		}
		/* A previous failed resume may have kept the device busy for recovery. */
		data->pm_fault = false;
		lin_renesas_rh850_pm_update(dev);
		/* Balance the reference taken above; the next RESUME takes it again. */
		if (clock_control_off(cfg->clock_dev, cfg->clock_subsys) == 0) {
			data->pm_clock_released = true;
		} else {
			LOG_ERR("LIN PM clock release failed; reference kept for next resume");
		}
		goto finish;
	}
	data->suspended = false;
	data->header_received = false;
	data->pm_fault = false;
	lin_renesas_rh850_pm_update(dev);
finish:
	data->pm_transition = false;
unlock:
	k_spin_unlock(&data->lock, key);
	return ret;
}

/* Prepare the channel and leave its clock reference released for RESUME. */
static int lin_renesas_rh850_turn_on(const struct device *dev)
{
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	int ret;

	ret = pinctrl_apply_state(cfg->pin_config, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("LIN pinctrl setup failed (%d)", ret);
		return ret;
	}

	ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
	if (ret < 0) {
		LOG_ERR("LIN module clock enable failed (%d)", ret);
		return ret;
	}

	/* Connect IRQ handlers; HAL Open in start() enables the configured interrupts. */
	ret = cfg->irq_configure(dev);
	if (ret == 0) {
		/* HAL remains closed until lin_start(); leave the channel suspended. */
		ret = lin_renesas_rh850_suspend(dev);
	}
	if (ret < 0) {
		/* A failed device init will not participate in PM to release this reference. */
		int clock_ret = clock_control_off(cfg->clock_dev, cfg->clock_subsys);

		if (clock_ret < 0) {
			LOG_ERR("LIN power-up clock cleanup failed (%d)", clock_ret);
		}
	}
	return ret;
}

static int lin_renesas_rh850_pm_action(const struct device *dev, enum pm_device_action action)
{
	int ret;

	switch (action) {
	case PM_DEVICE_ACTION_SUSPEND:
		ret = lin_renesas_rh850_suspend(dev);
		break;
	case PM_DEVICE_ACTION_RESUME:
		ret = lin_renesas_rh850_resume(dev);
		break;
	case PM_DEVICE_ACTION_TURN_ON:
		ret = lin_renesas_rh850_turn_on(dev);
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}

static int lin_renesas_rh850_init(const struct device *dev)
{
	struct lin_renesas_rh850_data *data = dev->data;
	const struct lin_renesas_rh850_cfg *cfg = dev->config;
	const struct device *transceiver_dev = lin_get_transceiver(dev);
	int ret;

	data->dev = dev;
	k_work_init_delayable(&data->timeout_work, lin_renesas_rh850_timeout_handler);
	k_mutex_init(&data->inst_mutex);
	ret = k_sem_init(&data->transfer_sem, 1, 1);
	if (ret < 0) {
		return ret;
	}

	data->common.started = false;
	data->common.callback = NULL;
	data->common.callback_data = NULL;
	data->header_received = false;

	if (!device_is_ready(cfg->clock_dev)) {
		LOG_ERR("LIN clock device is not ready");
		return -ENODEV;
	}

	if ((transceiver_dev != NULL) && !device_is_ready(transceiver_dev)) {
		LOG_ERR("LIN transceiver is not ready");
		return -ENODEV;
	}

	data->fsp_cfg.channel = cfg->channel;
	data->fsp_cfg.p_callback = lin_renesas_rh850_callback_adapter;
	data->fsp_cfg.p_context = (void *)dev;
	data->fsp_cfg.p_extend = &data->fsp_extend;

	/* Standard frames with noise filtering; separate mode is not implemented. */
	data->fsp_extend.lin_setting_u.lin_setting_b.self_test_enable = 0U;
	data->fsp_extend.lin_setting_u.lin_setting_b.noise_filter_disable = 0U;
	data->fsp_extend.lin_setting_u.lin_setting_b.frame_separate_enable = 0U;
	data->fsp_extend.lin_setting_u.lin_setting_b.inter_byte_space = 0U;
	data->fsp_extend.lin_setting_u.lin_setting_b.response_space = 0U;

	data->fsp_extend.err_detect_cfg.err_detect_enb_b.enb_bus_err = 1U;
	data->fsp_extend.err_detect_cfg.err_detect_enb_b.enb_timeout_err = 1U;
	data->fsp_extend.err_detect_cfg.err_detect_enb_b.enb_framing_err = 1U;
	data->fsp_extend.err_detect_cfg.err_detect_enb_b.enb_sync_err = 1U;
	data->fsp_extend.err_detect_cfg.err_detect_enb_b.enb_id_parity_err = 1U;

	/* Validate the DT configuration and calculate baud settings before opening HAL. */
	ret = lin_renesas_rh850_configure(dev, &data->common.config);
	if (ret < 0) {
		LOG_ERR("LIN initial configuration failed (%d)", ret);
		return ret;
	}

	return pm_device_driver_init(dev, lin_renesas_rh850_pm_action);
}

static DEVICE_API(lin, lin_renesas_rh850_driver_api) = {
	.start = lin_renesas_rh850_start,
	.stop = lin_renesas_rh850_stop,
	.configure = lin_renesas_rh850_configure,
	.get_config = lin_renesas_rh850_get_config,
	.send = lin_renesas_rh850_send,
	.receive = lin_renesas_rh850_receive,
	.response = lin_renesas_rh850_response,
	.read = lin_renesas_rh850_read,
	.wakeup_send = lin_renesas_rh850_wakeup_send,
	.set_event_callback = lin_renesas_rh850_set_event_callback,
	.set_rx_filter = lin_renesas_rh850_set_rx_filter,
};

#define LIN_IRQ_CTL(inst, name) DT_IRQ_INTC_BY_NAME(DT_INST_PARENT(inst), name)
#define LIN_IS_MUX(inst, name)                                                                     \
	DT_NODE_HAS_COMPAT(LIN_IRQ_CTL(inst, name), renesas_rh850_intif_intsel)
#define LIN_IRQ_CELL(inst, name, cell)                                                             \
	COND_CODE_1(LIN_IS_MUX(inst, name), (DT_IRQ(LIN_IRQ_CTL(inst, name), cell)), \
		    (DT_IRQ_BY_NAME(DT_INST_PARENT(inst), name, cell)))

#if BSP_FEATURE_DEVICE_HAS_INTSEL_IRQ
#define LIN_MUX_(channel, mux) BSP_INTSEL_RLIN3##channel##_MUX##mux
#define LIN_MUX(channel, mux)  LIN_MUX_(channel, mux)
#define LIN_MUX_ID(i, n)       DT_PROP(LIN_IRQ_CTL(i, n), channel)
#define LIN_MUX_CFG(inst, name)                                                                    \
	COND_CODE_1(LIN_IS_MUX(inst, name), \
		    (LIN_MUX(DT_INST_PROP(inst, channel), LIN_MUX_ID(inst, name))), \
		    (BSP_INTSEL_DISABLED))
#define LIN_INTSEL_CFG(inst)                                                                       \
	.intsel_irq_cfg =                                                                          \
		COND_CODE_1(DT_INST_PROP(inst, renesas_common_interrupt), \
				     (LIN_MUX_CFG(inst, rlin3i)), (LIN_MUX_CFG(inst, rxi))),
/* FSP programs one selector for the entire RLIN3 channel. */
#define LIN_ASSERT_IRQ_ROUTE(inst)                                                                 \
	COND_CODE_0(DT_INST_PROP(inst, renesas_common_interrupt), \
		(BUILD_ASSERT(LIN_MUX_CFG(inst, txi) == LIN_MUX_CFG(inst, rxi) && \
			      LIN_MUX_CFG(inst, eri) == LIN_MUX_CFG(inst, rxi), \
			      "RLIN3 TXI, RXI and ERI must use the same interrupt route");), ())

DT_INST_FOREACH_STATUS_OKAY(LIN_ASSERT_IRQ_ROUTE)
#else
#define LIN_INTSEL_CFG(inst)
#endif

#define LIN_IRQ_CONNECT(inst, type, name)                                                          \
	IRQ_CONNECT(LIN_IRQ_CELL(inst, name, irq), LIN_IRQ_CELL(inst, name, priority),             \
		    lin_renesas_rh850_##type##_callback, DEVICE_DT_INST_GET(inst), 0);             \
	/* HAL enables IRQs at start; select table mode while they remain masked. */               \
	irq_disable(LIN_IRQ_CELL(inst, name, irq));                                                \
	RH850_IRQ_SetIRQMethod(LIN_IRQ_CELL(inst, name, irq), 1U)

#define LIN_IRQ_INIT(inst)                                                                         \
	static int lin_renesas_rh850_irq_configure_##inst(const struct device *dev)                \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		COND_CODE_1(DT_INST_PROP(inst, renesas_common_interrupt), \
			    (LIN_IRQ_CONNECT(inst, lin, rlin3i);), \
			    (LIN_IRQ_CONNECT(inst, txi, txi); LIN_IRQ_CONNECT(inst, rxi, rxi); \
			     LIN_IRQ_CONNECT(inst, eri, eri);))                       \
		return 0;                                                                          \
	}

#define LIN_IRQ_CONFIG(inst, type, name)                                                           \
	.type##_irq = LIN_IRQ_CELL(inst, name, irq),                                               \
	.type##_ipl = LIN_IRQ_CELL(inst, name, priority)

#define LIN_RENESAS_RH850_IRQ_CONFIGS(inst)                                                        \
	COND_CODE_1(DT_INST_PROP(inst, renesas_common_interrupt), \
		(LIN_IRQ_CONFIG(inst, lin, rlin3i), \
		 .txi_irq = FSP_INVALID_VECTOR, .txi_ipl = BSP_IRQ_DISABLED, \
		 .rxi_irq = FSP_INVALID_VECTOR, .rxi_ipl = BSP_IRQ_DISABLED, \
		 .eri_irq = FSP_INVALID_VECTOR, .eri_ipl = BSP_IRQ_DISABLED), \
		(.lin_irq = FSP_INVALID_VECTOR, .lin_ipl = BSP_IRQ_DISABLED, \
		 LIN_IRQ_CONFIG(inst, txi, txi), \
		 LIN_IRQ_CONFIG(inst, rxi, rxi), \
		 LIN_IRQ_CONFIG(inst, eri, eri)))

#define LIN_RENESAS_RH850_INIT(inst)                                                               \
	LIN_IRQ_INIT(inst)                                                                         \
	PINCTRL_DT_DEFINE(DT_INST_PARENT(inst));                                                   \
	static struct lin_renesas_rh850_data lin_renesas_rh850_data##inst = {                      \
		.fsp_extend =                                                                      \
			{                                                                          \
				.lin_setting_u.lin_setting_b.interrupt_output =                    \
					!DT_INST_PROP(inst, renesas_common_interrupt),             \
				LIN_INTSEL_CFG(inst).tei_irq = FSP_INVALID_VECTOR,                 \
				.tei_ipl = BSP_IRQ_DISABLED,                                       \
				LIN_RENESAS_RH850_IRQ_CONFIGS(inst),                               \
			},                                                                         \
		.common.config =                                                                   \
			{                                                                          \
				.mode = DT_INST_PROP(inst, commander) ? LIN_MODE_COMMANDER         \
								      : LIN_MODE_RESPONDER,        \
				.baudrate = DT_INST_PROP(inst, bitrate),                           \
				.break_len = DT_INST_PROP(inst, break_len),                        \
				.break_delimiter_len = DT_INST_PROP(inst, break_delimiter),        \
				.flags =                                                           \
					(DT_INST_PROP(inst, auto_sync) ? LIN_BUS_AUTO_SYNC : 0U) | \
					(DT_INST_PROP(inst, conflict_detection)                    \
						 ? LIN_BUS_CONFLICT_DETECTION                      \
						 : 0U),                                            \
			},                                                                         \
	};                                                                                         \
	static const struct lin_renesas_rh850_cfg lin_renesas_rh850_cfg##inst = {                  \
		.common = LIN_DT_DRIVER_CONFIG_INST_GET(inst, 0, 20000),                           \
		.pin_config = PINCTRL_DT_DEV_CONFIG_GET(DT_INST_PARENT(inst)),                     \
		.clock_dev = DEVICE_DT_GET(DT_CLOCKS_CTLR(DT_INST_PARENT(inst))),                  \
		.clock_subsys = (clock_control_subsys_t)(uintptr_t)DT_CLOCKS_CELL(                 \
			DT_INST_PARENT(inst), clk_id),                                             \
		.fsp_api = &g_lin_on_rlin3,                                                        \
		.channel = DT_INST_PROP(inst, channel),                                            \
		.irq_configure = lin_renesas_rh850_irq_configure_##inst};                          \
	PM_DEVICE_DT_INST_DEFINE(inst, lin_renesas_rh850_pm_action);                               \
	DEVICE_DT_INST_DEFINE(inst, lin_renesas_rh850_init, PM_DEVICE_DT_INST_GET(inst),           \
			      &lin_renesas_rh850_data##inst, &lin_renesas_rh850_cfg##inst,         \
			      POST_KERNEL, CONFIG_LIN_INIT_PRIORITY,                               \
			      &lin_renesas_rh850_driver_api);

DT_INST_FOREACH_STATUS_OKAY(LIN_RENESAS_RH850_INIT)
