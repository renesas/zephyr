/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Supports the synchronous parallel bus mode and the asynchronous mode.
 * Universal bus, daisy-chain bus and wrapper features are not supported.
 */

#define DT_DRV_COMPAT renesas_rh850_psi5

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/psi5/psi5.h>
#include <zephyr/logging/log.h>
#include <zephyr/irq.h>
#include <soc.h>
#include "rp_psi5.h"

LOG_MODULE_REGISTER(psi5_renesas_rh850, CONFIG_PSI5_LOG_LEVEL);

#define PSI5_RH850_MAX_SLOTS (8U)

/* Data frame error (CRC, parity or syntax) */
#define PSI5_RH850_RXDST_RXSTATUS BIT(0)
/* Serial message error */
#define PSI5_RH850_RXMMST_RXMERR  BIT(16)

/* PSI5 operating clock: 80 MHz */
#define PSI5_RH850_CLOCK_FREQ_HZ         (80000000UL)
/* 64-bit, so that BUILD_ASSERT sees the value before any truncation */
#define PSI5_RH850_US_TO_CYCLES(us)      ((uint64_t)(us) * 80U)
/* Counter registers hold the number of clock cycles minus one */
#define PSI5_RH850_US_TO_COUNTER(us)     (PSI5_RH850_US_TO_CYCLES(us) - 1U)
/* A zero offset maps to 0 instead of underflowing */
#define PSI5_RH850_US_TO_COUNTER_SAT(us) (((us) == 0U) ? 0U : PSI5_RH850_US_TO_COUNTER(us))

/*
 * One ECU-to-sensor bit is sent per sync pulse. Bound a frame, including the
 * start condition, by a fixed number of sync periods.
 */
#define PSI5_RH850_TX_MAX_SYNC_PERIODS (128U)

/* Maximum counter values of the timing register fields */
#define PSI5_RH850_SHORTCNT_MAX (0x3FFFU)
#define PSI5_RH850_LONGCNT_MAX  (0xFFFFU)
#define PSI5_RH850_CNT20_MAX    (0xFFFFFU)

/* Bit time with a 5% clock tolerance margin, in clock cycles minus one */
#define PSI5_RH850_BITRATE_CYCLES(bit_ns)                                                          \
	((((uint32_t)(bit_ns) * (uint32_t)(PSI5_RH850_CLOCK_FREQ_HZ / 1000000UL) * 105U) /         \
	  100000U) -                                                                               \
	 1U)
#define PSI5_RH850_BITRATE_CYCLES_125K PSI5_RH850_BITRATE_CYCLES(8000U)
#define PSI5_RH850_BITRATE_CYCLES_189K PSI5_RH850_BITRATE_CYCLES(5300U)

#define PSI5_RH850_BITRATE_VAL(ch_node)                                                            \
	(DT_PROP_OR(ch_node, rx_bitrate_kbps, 125) == 189 ? PSI5_RH850_BITRATE_CYCLES_189K         \
							   : PSI5_RH850_BITRATE_CYCLES_125K)

/* Sampling period for 16 samples per bit, in clock cycles minus one */
#define PSI5_RH850_SMPL_CYCLES(bit_ns)                                                             \
	((((uint32_t)(bit_ns) * (uint32_t)(PSI5_RH850_CLOCK_FREQ_HZ / 1000000UL)) / 16000U) - 1U)
#define PSI5_RH850_SMPL_CYCLES_125K PSI5_RH850_SMPL_CYCLES(8000U)
#define PSI5_RH850_SMPL_CYCLES_189K PSI5_RH850_SMPL_CYCLES(5300U)

#define PSI5_RH850_SMPL_VAL(ch_node)                                                               \
	(DT_PROP_OR(ch_node, rx_bitrate_kbps, 125) == 189 ? PSI5_RH850_SMPL_CYCLES_189K            \
							   : PSI5_RH850_SMPL_CYCLES_125K)

struct psi5_renesas_rh850_config {
	const struct pinctrl_dev_config *pin_config;
	const psi5_api_t *fsp_api;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	uint8_t unit_id;
	bool async_mode;
	/* Data bits allowed by the configured TX frame format */
	uint32_t tx_data_mask;
	/* Upper bound for an in-progress TX frame to complete, in microseconds */
	uint32_t tx_timeout_us;
};

/* Each PSI5 unit exposes a single channel (channel 0) */
struct psi5_renesas_rh850_data {
	psi5_instance_ctrl_t *fsp_ctrl;
	psi5_cfg_t *fsp_cfg;

	/* Serializes start and stop (thread context) */
	struct k_mutex lock;
	/* Protects started and the TX request state; never held across a sleep or callback */
	struct k_spinlock tx_lock;
	struct k_sem tx_sem;
	struct k_sem tx_sync_sem;
	bool started;

	/* Must stay valid until the frame is completed by the TX ISR */
	uint32_t tx_data;
	/* A TX request is in progress, from send() until the completion event */
	bool tx_armed;
	int tx_status;
	psi5_tx_callback_t tx_callback;
	void *tx_user_data;

	/*
	 * Guards callback_configs and the frame counters against the RX/status ISRs.
	 * User callbacks are invoked without it.
	 */
	struct k_spinlock rx_lock;

	/*
	 * Frames in the user buffers. A callback with num_frame < max_num_frame
	 * (including 0) reports an RX error.
	 */
	uint32_t data_frame_cnt;
	uint32_t serial_frame_cnt;

	struct psi5_rx_callback_configs callback_configs;
};

extern void r_psi5_rx_isr(void);
extern void r_psi5_tx_isr(void);
extern void r_psi5_status_isr(void);

/*
 * Complete the request holding the TX slot. Called from the TX ISR, without tx_lock.
 *
 * Async:    release the slot before the callback. The HAL has already returned its
 *           TX state to idle, so the callback can send the next frame.
 * Blocking: wake the waiting thread. The thread releases the slot itself after
 *           reading tx_status, so no other request can reuse tx_status/tx_sync_sem
 *           in between.
 */
static void psi5_renesas_rh850_tx_complete(const struct device *dev, psi5_tx_callback_t cb,
					   void *ud, int status)
{
	struct psi5_renesas_rh850_data *data = dev->data;

	if (cb != NULL) {
		k_sem_give(&data->tx_sem);
		cb(dev, 0, status, ud);
	} else {
		data->tx_status = status;
		k_sem_give(&data->tx_sync_sem);
	}
}

static inline bool psi5_renesas_rh850_rx_cb_valid(const struct psi5_rx_callback_config *cb)
{
	return (cb != NULL) && (cb->callback != NULL) && (cb->frame != NULL) &&
	       (cb->max_num_frame != 0U);
}

/* User callback captured under rx_lock, invoked after rx_lock is released */
struct psi5_renesas_rh850_rx_pending {
	psi5_rx_frame_callback_t callback;
	uint32_t num_frame;
	void *user_data;
};

/* rx_lock held: hand the frames collected so far (possibly 0) over to the user */
static inline void psi5_renesas_rh850_rx_take(struct psi5_rx_callback_config *cb, uint32_t *cnt,
					      struct psi5_renesas_rh850_rx_pending *p)
{
	p->callback = cb->callback;
	p->num_frame = *cnt;
	p->user_data = cb->user_data;
	*cnt = 0U;
}

/* rx_lock held: next free entry of the current buffer */
static inline struct psi5_frame *psi5_renesas_rh850_rx_next(struct psi5_rx_callback_config *cb,
							    uint32_t *cnt)
{
	/* Holds by construction: the counter is reset together with every buffer change */
	__ASSERT_NO_MSG(*cnt < cb->max_num_frame);
	if (*cnt >= cb->max_num_frame) {
		*cnt = 0U;
	}

	return &cb->frame[*cnt];
}

/* Invoke the captured user callback, without rx_lock held */
static inline void psi5_renesas_rh850_rx_notify(const struct device *dev,
						const struct psi5_renesas_rh850_rx_pending *p)
{
	if (p->callback != NULL) {
		p->callback(dev, 0, p->num_frame, p->user_data);
	}
}

/* RX error event: deliver the frames collected so far (possibly 0) */
static void psi5_renesas_rh850_rx_error(const struct device *dev, bool serial)
{
	struct psi5_renesas_rh850_data *data = dev->data;
	struct psi5_renesas_rh850_rx_pending p = {0};
	struct psi5_rx_callback_config *cb;
	uint32_t *cnt;
	k_spinlock_key_t key;

	key = k_spin_lock(&data->rx_lock);
	if (serial) {
		cb = data->callback_configs.serial_frame;
		cnt = &data->serial_frame_cnt;
	} else {
		cb = data->callback_configs.data_frame;
		cnt = &data->data_frame_cnt;
	}

	if (psi5_renesas_rh850_rx_cb_valid(cb)) {
		psi5_renesas_rh850_rx_take(cb, cnt, &p);
	}
	k_spin_unlock(&data->rx_lock, key);

	psi5_renesas_rh850_rx_notify(dev, &p);
}

/*
 * PSI5_EVENT_RX_DATA_EXIST: the HAL has just stored the frame of slot_num in this ISR,
 * so reading that slot here returns exactly the reported frame.
 */
static void psi5_renesas_rh850_rx_data(const struct device *dev, uint8_t slot)
{
	const struct psi5_renesas_rh850_config *config = dev->config;
	struct psi5_renesas_rh850_data *data = dev->data;
	struct psi5_renesas_rh850_rx_pending p = {0};
	struct psi5_rx_callback_config *cb;
	psi5_data_frame_t df;
	struct psi5_frame *f;
	k_spinlock_key_t key;

	/* Invalid slot number: the HAL did not store any frame */
	if ((slot == 0) || (slot > PSI5_RH850_MAX_SLOTS)) {
		return;
	}

	/*
	 * Copy of the frame the HAL stored for this slot earlier in the same ISR: no hardware
	 * access and no side effect, so it is done outside rx_lock, even without a callback.
	 */
	if (config->fsp_api->dataFrameRead(data->fsp_ctrl, &df, slot) != FSP_SUCCESS) {
		return;
	}

	key = k_spin_lock(&data->rx_lock);
	cb = data->callback_configs.data_frame;
	if (!psi5_renesas_rh850_rx_cb_valid(cb)) {
		k_spin_unlock(&data->rx_lock, key);
		return;
	}

	/* CRC, parity or syntax error: deliver the good frames collected so far */
	if ((df.rx_data_status & PSI5_RH850_RXDST_RXSTATUS) != 0U) {
		psi5_renesas_rh850_rx_take(cb, &data->data_frame_cnt, &p);
		k_spin_unlock(&data->rx_lock, key);

		LOG_DBG("PSI5 unit %d slot %d RX data frame error", config->unit_id, slot);
		psi5_renesas_rh850_rx_notify(dev, &p);
		return;
	}

	f = psi5_renesas_rh850_rx_next(cb, &data->data_frame_cnt);
	f->type = PSI5_DATA_FRAME;
	f->data = df.rx_data;
	f->timestamp = df.rx_timestamp;
	f->crc = (uint8_t)((df.rx_data_status >> 8) & 0x07U);
	f->slot_number = slot - 1U;

	if (++data->data_frame_cnt >= cb->max_num_frame) {
		psi5_renesas_rh850_rx_take(cb, &data->data_frame_cnt, &p);
	}
	k_spin_unlock(&data->rx_lock, key);

	psi5_renesas_rh850_rx_notify(dev, &p);
}

/* PSI5_EVENT_RX_MESSAGE_EXIST: same principle as the data frame */
static void psi5_renesas_rh850_rx_msg(const struct device *dev, uint8_t slot)
{
	const struct psi5_renesas_rh850_config *config = dev->config;
	struct psi5_renesas_rh850_data *data = dev->data;
	struct psi5_renesas_rh850_rx_pending p = {0};
	struct psi5_rx_callback_config *cb;
	psi5_serial_message_frame_t mf;
	psi5_status_t sts;
	struct psi5_frame *f;
	k_spinlock_key_t key;

	if ((slot == 0) || (slot > PSI5_RH850_MAX_SLOTS)) {
		return;
	}

	/*
	 * An erroneous message is still stored, but its status is not. The status snapshot is
	 * taken at the start of the same status ISR, before this event. Drop the message here;
	 * PSI5_EVENT_RX_MESSAGE_ERR follows in the same ISR and reports the error.
	 */
	if ((config->fsp_api->statusGet(data->fsp_ctrl, &sts) == FSP_SUCCESS) &&
	    ((sts.rx_message_status & PSI5_RH850_RXMMST_RXMERR) != 0U)) {
		return;
	}

	if (config->fsp_api->messageFrameRead(data->fsp_ctrl, &mf, slot) != FSP_SUCCESS) {
		return;
	}

	key = k_spin_lock(&data->rx_lock);
	cb = data->callback_configs.serial_frame;
	if (!psi5_renesas_rh850_rx_cb_valid(cb)) {
		k_spin_unlock(&data->rx_lock, key);
		return;
	}

	f = psi5_renesas_rh850_rx_next(cb, &data->serial_frame_cnt);

	/* Configuration bit 0 selects the 8-bit IDs */
	f->type = (mf.configuration == 0) ? PSI5_SERIAL_FRAME_8_BIT_ID : PSI5_SERIAL_FRAME_4_BIT_ID;
	f->serial.id = mf.serial_id;
	f->serial.data = mf.data_field;
	f->timestamp = mf.rx_timestamp;
	f->crc = mf.rx_crc;
	f->slot_number = slot - 1U;

	if (++data->serial_frame_cnt >= cb->max_num_frame) {
		psi5_renesas_rh850_rx_take(cb, &data->serial_frame_cnt, &p);
	}
	k_spin_unlock(&data->rx_lock, key);

	psi5_renesas_rh850_rx_notify(dev, &p);
}

static void psi5_renesas_rh850_fsp_callback(psi5_callback_args_t *p_args)
{
	const struct device *dev = (const struct device *)p_args->p_context;
	struct psi5_renesas_rh850_data *data = dev->data;
	const struct psi5_renesas_rh850_config *config = dev->config;

	switch (p_args->event) {
	case PSI5_EVENT_RX_DATA_EXIST:
		psi5_renesas_rh850_rx_data(dev, p_args->slot_num);
		break;

	case PSI5_EVENT_RX_MESSAGE_EXIST:
		psi5_renesas_rh850_rx_msg(dev, p_args->slot_num);
		break;

	case PSI5_EVENT_TRANSMIT_DATA_EMPTY: {
		/*
		 * The HAL reports this once per accepted write(), on the second TX buffer
		 * empty interrupt. tx_armed only filters an event without a pending request,
		 * so tx_sem is never given while stop_sync() holds the slot.
		 */
		k_spinlock_key_t key = k_spin_lock(&data->tx_lock);
		bool armed = data->tx_armed;
		psi5_tx_callback_t cb = data->tx_callback;
		void *ud = data->tx_user_data;

		data->tx_armed = false;
		data->tx_callback = NULL;
		k_spin_unlock(&data->tx_lock, key);

		if (armed) {
			psi5_renesas_rh850_tx_complete(dev, cb, ud, 0);
		}
		break;
	}

	case PSI5_EVENT_SYNC_PULSE_AND_RX_DATA_CONFLICT:
		LOG_DBG("PSI5 unit %d sync pulse & rx data conflict", config->unit_id);
		break;

	case PSI5_EVENT_RX_DATA_ERR:
		/* Reported per frame through rx_data_status in PSI5_EVENT_RX_DATA_EXIST */
		LOG_DBG("PSI5 unit %d RX data error", config->unit_id);
		break;

	case PSI5_EVENT_RX_DATA_FIFO_OVERFLOW:
		LOG_WRN("PSI5 unit %d RX data FIFO overflow", config->unit_id);
		psi5_renesas_rh850_rx_error(dev, false);
		break;

	case PSI5_EVENT_RX_MESSAGE_ERR:
	case PSI5_EVENT_RX_MESSAGE_FIFO_OVERFLOW:
		LOG_WRN("PSI5 unit %d RX message error/overflow (0x%x)", config->unit_id,
			p_args->event);
		psi5_renesas_rh850_rx_error(dev, true);
		break;

	default:
		break;
	}
}

static int psi5_renesas_rh850_start_sync(const struct device *dev, uint8_t channel)
{
	const struct psi5_renesas_rh850_config *config = dev->config;
	struct psi5_renesas_rh850_data *data = dev->data;
	k_spinlock_key_t key;
	fsp_err_t err;

	if (channel != 0) {
		return -EINVAL;
	}

	/* Asynchronous mode has no sync pulse */
	if (config->async_mode) {
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->started) {
		k_mutex_unlock(&data->lock);
		return -EALREADY;
	}

	/* Start with empty user buffers */
	key = k_spin_lock(&data->rx_lock);
	data->data_frame_cnt = 0U;
	data->serial_frame_cnt = 0U;
	k_spin_unlock(&data->rx_lock, key);

	err = config->fsp_api->start(data->fsp_ctrl);
	if (err != FSP_SUCCESS) {
		LOG_ERR("Failed to start PSI5 sync (err %d)", err);
		k_mutex_unlock(&data->lock);
		return -EIO;
	}

	key = k_spin_lock(&data->tx_lock);
	data->started = true;
	k_spin_unlock(&data->tx_lock, key);
	k_mutex_unlock(&data->lock);

	return 0;
}

static int psi5_renesas_rh850_stop_sync(const struct device *dev, uint8_t channel)
{
	const struct psi5_renesas_rh850_config *config = dev->config;
	struct psi5_renesas_rh850_data *data = dev->data;
	k_spinlock_key_t key;
	fsp_err_t err;

	if (channel != 0) {
		return -EINVAL;
	}

	/* Asynchronous mode has no sync pulse */
	if (config->async_mode) {
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	if (!data->started) {
		k_mutex_unlock(&data->lock);
		return -EALREADY;
	}

	key = k_spin_lock(&data->tx_lock);
	data->started = false;
	k_spin_unlock(&data->tx_lock, key);

	err = config->fsp_api->stop(data->fsp_ctrl);
	if (err != FSP_SUCCESS) {
		/* The channel is still enabled */
		key = k_spin_lock(&data->tx_lock);
		data->started = true;
		k_spin_unlock(&data->tx_lock, key);
	}

	k_mutex_unlock(&data->lock);

	/* A frame is still being transmitted */
	if (err == FSP_ERR_IN_USE) {
		return -EBUSY;
	}

	if (err != FSP_SUCCESS) {
		/* Not expected: tx_sem guarantees an idle TX state */
		LOG_ERR("Failed to stop PSI5 sync (err %d)", err);
		return -EIO;
	}

	return 0;
}

/* From ISR context, call only with K_NO_WAIT and a callback */
static int psi5_renesas_rh850_send(const struct device *dev, uint8_t channel,
				   const uint64_t data_val, k_timeout_t timeout,
				   psi5_tx_callback_t callback, void *user_data)
{
	const struct psi5_renesas_rh850_config *config = dev->config;
	struct psi5_renesas_rh850_data *data = dev->data;
	k_spinlock_key_t key;
	fsp_err_t err;
	int status;

	if (channel != 0) {
		return -EINVAL;
	}

	/* Asynchronous mode has no TX */
	if (config->async_mode) {
		return -ENOTSUP;
	}

	/* Early exit; checked again under tx_lock */
	if (!data->started) {
		return -ENETDOWN;
	}

	/* Reject data wider than the TX frame instead of truncating it */
	if ((data_val & ~(uint64_t)config->tx_data_mask) != 0U) {
		LOG_ERR("TX data 0x%llx exceeds TX frame mask 0x%x", (unsigned long long)data_val,
			config->tx_data_mask);
		return -EMSGSIZE;
	}

	/* Phase 1 */
	if (k_sem_take(&data->tx_sem, timeout) != 0) {
		return -EAGAIN;
	}

	/* Every completion give is paired with the slot holder's take */
	__ASSERT_NO_MSG(k_sem_count_get(&data->tx_sync_sem) == 0U);

	/* stop_sync() clears started under the same lock */
	key = k_spin_lock(&data->tx_lock);
	if (!data->started) {
		k_spin_unlock(&data->tx_lock, key);
		k_sem_give(&data->tx_sem);
		return -ENETDOWN;
	}

	data->tx_data = (uint32_t)data_val;
	data->tx_callback = callback;
	data->tx_user_data = user_data;
	data->tx_status = 0;
	data->tx_armed = true;

	err = config->fsp_api->write(data->fsp_ctrl, &data->tx_data);
	if (err != FSP_SUCCESS) {
		data->tx_armed = false;
		data->tx_callback = NULL;
	}
	k_spin_unlock(&data->tx_lock, key);

	if (err != FSP_SUCCESS) {
		LOG_ERR("Failed to write PSI5 TX data (err %d)", err);
		k_sem_give(&data->tx_sem);
		return -EIO;
	}

	if (callback != NULL) {
		/* tx_sem is released when the request completes */
		return 0;
	}

	/* Phase 2 */
	(void)k_sem_take(&data->tx_sync_sem, K_FOREVER);
	status = data->tx_status;
	k_sem_give(&data->tx_sem);

	return status;
}

static int psi5_renesas_rh850_register_callback(const struct device *dev, uint8_t channel,
						struct psi5_rx_callback_configs callback_configs)
{
	struct psi5_renesas_rh850_data *data = dev->data;
	k_spinlock_key_t key;

	if (channel != 0) {
		return -EINVAL;
	}

	/*
	 * Replace both buffers and reset their counters atomically with respect to the RX and
	 * status ISRs: reception may already run (always in asynchronous mode).
	 */
	key = k_spin_lock(&data->rx_lock);
	data->callback_configs = callback_configs;
	data->data_frame_cnt = 0U;
	data->serial_frame_cnt = 0U;
	k_spin_unlock(&data->rx_lock, key);

	return 0;
}

static void psi5_renesas_rh850_rx_isr(const struct device *dev)
{
	ARG_UNUSED(dev);
	r_psi5_rx_isr();
}

static void psi5_renesas_rh850_tx_isr(const struct device *dev)
{
	ARG_UNUSED(dev);
	r_psi5_tx_isr();
}

static void psi5_renesas_rh850_status_isr(const struct device *dev)
{
	ARG_UNUSED(dev);
	r_psi5_status_isr();
}

static DEVICE_API(psi5, psi5_renesas_rh850_driver_api) = {
	.start_sync = psi5_renesas_rh850_start_sync,
	.stop_sync = psi5_renesas_rh850_stop_sync,
	.send = psi5_renesas_rh850_send,
	.register_callback = psi5_renesas_rh850_register_callback,
};

/* Enable the PSI5 module clock. The operating frequency is fixed. */
static int psi5_renesas_rh850_clock_init(const struct device *dev)
{
	const struct psi5_renesas_rh850_config *config = dev->config;
	int ret;

	if (!device_is_ready(config->clock_dev)) {
		LOG_ERR("PSI5 clock device is not ready");
		return -ENODEV;
	}

	ret = clock_control_on(config->clock_dev, config->clock_subsys);
	if (ret < 0) {
		LOG_ERR("Failed to enable PSI5 clock: %d", ret);
		return ret;
	}

	return 0;
}

static int psi5_renesas_rh850_init(const struct device *dev)
{
	const struct psi5_renesas_rh850_config *config = dev->config;
	struct psi5_renesas_rh850_data *data = dev->data;
	int ret;

	ret = psi5_renesas_rh850_clock_init(dev);
	if (ret != 0) {
		return ret;
	}

	ret = pinctrl_apply_state(config->pin_config, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("Failed to apply pinctrl (%d)", ret);
		goto clock_off;
	}

	k_mutex_init(&data->lock);
	k_sem_init(&data->tx_sem, 1, 1);
	k_sem_init(&data->tx_sync_sem, 0, 1);
	data->started = false;
	data->tx_armed = false;

	if (config->fsp_api->open(data->fsp_ctrl, data->fsp_cfg) != FSP_SUCCESS) {
		LOG_ERR("Failed to open HAL PSI5 unit %d", config->unit_id);
		ret = -EIO;
		goto clock_off;
	}

	if (config->async_mode) {
		/* Asynchronous mode has no start_sync: start reception here */
		if (config->fsp_api->start(data->fsp_ctrl) != FSP_SUCCESS) {
			LOG_ERR("Failed to start HAL PSI5 unit %d (async)", config->unit_id);
			(void)config->fsp_api->close(data->fsp_ctrl);
			ret = -EIO;
			goto clock_off;
		}
		data->started = true;
	}

	LOG_DBG("PSI5 unit %d initialized", config->unit_id);
	return 0;

clock_off:
	(void)clock_control_off(config->clock_dev, config->clock_subsys);
	return ret;
}

/* Channel node ch@0, or the instance node if it does not exist */
#define PSI5_CHANNEL_NODE(n)                                                                       \
	COND_CODE_1(DT_NODE_EXISTS(DT_CHILD(DT_DRV_INST(n), ch_0)),                                \
		    (DT_CHILD(DT_DRV_INST(n), ch_0)), (DT_DRV_INST(n)))

#define PSI5_SLOT_CONFIG(slot_node)                                                                \
	[DT_REG_ADDR(slot_node)] = {                                                               \
		.slot_enable = PSI5_RX_SLOT_ENABLE,                                                \
		.serial_message_enable = DT_PROP_OR(slot_node, has_smc, false)                     \
						 ? PSI5_RX_SERIAL_MESSAGE_CHANNEL_ENABLE           \
						 : PSI5_RX_SERIAL_MESSAGE_CHANNEL_DISABLE,         \
		.operation_mode = PSI5_OPERATION_MODE_NORMAL,                                      \
		.crc_parity_sel = DT_PROP_OR(slot_node, has_parity, false)                         \
					  ? PSI5_RX_ERR_DETECT_PARITY                              \
					  : PSI5_RX_ERR_DETECT_CRC,                                \
		.data_length = (uint8_t)DT_PROP_OR(slot_node, data_length, 10),                    \
		.offset_counter =                                                                  \
			PSI5_RH850_US_TO_COUNTER_SAT(DT_PROP(slot_node, start_offset_us)),         \
	},

#define PSI5_SLOT_ASSERT(slot_node)                                                                \
	BUILD_ASSERT(DT_REG_ADDR(slot_node) < PSI5_RH850_MAX_SLOTS, "slot index out of range");   \
	BUILD_ASSERT(PSI5_RH850_US_TO_COUNTER_SAT(DT_PROP(slot_node, start_offset_us)) <=          \
			     PSI5_RH850_CNT20_MAX,                                                 \
		     "start-offset-us is too large");                                              \
	BUILD_ASSERT(DT_PROP_OR(slot_node, data_length, 10) >= 8 &&                                \
			     DT_PROP_OR(slot_node, data_length, 10) <= 28,                         \
		     "data-length must be between 8 and 28");

#define PSI5_RH850_IRQ_CONNECT(n, irq_name, isr)                                                   \
	IRQ_CONNECT(DT_INST_IRQ_BY_NAME(n, irq_name, irq),                                         \
		    DT_INST_IRQ_BY_NAME(n, irq_name, priority), isr, DEVICE_DT_INST_GET(n), 0)

#define PSI5_RH850_IRQ_ENABLE(n, irq_name) irq_enable(DT_INST_IRQ_BY_NAME(n, irq_name, irq))

#define PSI5_RH850_ASYNC(n) DT_PROP_OR(PSI5_CHANNEL_NODE(n), async_mode, 0)

#define PSI5_RH850_COMM_MODE(n)                                                                    \
	(PSI5_RH850_ASYNC(n) ? PSI5_COMM_MODE_ASYNCHRONOUS                                         \
			     : PSI5_COMM_MODE_SYNCHRONOUS_PARALLEL_BUS)

/*
 * DT tx-frame to TX frame format. The 31-1s and 5-0s variants of a frame use the same
 * format; the suffix only selects the idle sync pulse value. Default: Short frame.
 */
#define PSI5_RH850_TX_FRAME_IDX_NON_STD (7)
#define PSI5_RH850_TX_FRAME_IDX(n)      DT_ENUM_IDX_OR(PSI5_CHANNEL_NODE(n), tx_frame, 0)

#define PSI5_RH850_TX_FRAME_FORMAT(n)                                                              \
	((PSI5_RH850_TX_FRAME_IDX(n) <= 1)   ? PSI5_TX_FRAME_FORMAT_SHORT                          \
	 : (PSI5_RH850_TX_FRAME_IDX(n) <= 3) ? PSI5_TX_FRAME_FORMAT_LONG                           \
	 : (PSI5_RH850_TX_FRAME_IDX(n) <= 5) ? PSI5_TX_FRAME_FORMAT_XLONG                          \
					     : PSI5_TX_FRAME_FORMAT_XXLONG)

/* TX data width: Short 6, Long 16, X-Long 22, XX-Long 24 bits */
#define PSI5_RH850_TX_DATA_MASK(n)                                                                 \
	((PSI5_RH850_TX_FRAME_IDX(n) <= 1)   ? 0x3FU                                               \
	 : (PSI5_RH850_TX_FRAME_IDX(n) <= 3) ? 0xFFFFU                                             \
	 : (PSI5_RH850_TX_FRAME_IDX(n) <= 5) ? 0x3FFFFFU                                           \
					     : 0xFFFFFFU)

/*
 * Idle sync pulse value: 1 for the 31-1s variants, 0 otherwise.
 * If tx-frame is omitted, the result is a Short frame with idle 0 (same as short-5-0s).
 */
#define PSI5_RH850_TX_DEFTXVAL(n)                                                                  \
	((DT_NODE_HAS_PROP(PSI5_CHANNEL_NODE(n), tx_frame) && (PSI5_RH850_TX_FRAME_IDX(n) <= 5) && \
	  ((PSI5_RH850_TX_FRAME_IDX(n) % 2) == 0))                                                 \
		 ? 1                                                                               \
		 : 0)

#define PSI5_RH850_INIT(n)                                                                         \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	BUILD_ASSERT(DT_INST_PROP(n, renesas_unit_id) < BSP_FEATURE_PSI5_MAX_CHANNEL,              \
		     "PSI5 unit-id exceeds BSP_FEATURE_PSI5_MAX_CHANNEL");                         \
	/* The status ISR hands over the RX buffer: the RX ISR must not preempt it */              \
	BUILD_ASSERT(DT_INST_IRQ_BY_NAME(n, rx, priority) ==                                       \
			     DT_INST_IRQ_BY_NAME(n, status, priority),                             \
		     "PSI5 rx and status IRQs must have the same priority");                       \
	BUILD_ASSERT(DT_PROP_OR(PSI5_CHANNEL_NODE(n), period_sync_pulse_us, 500) > 0,              \
		     "period-sync-pulse-us must be > 0");                                          \
	BUILD_ASSERT(DT_PROP_OR(PSI5_CHANNEL_NODE(n), pulse_width_0_us, 15) > 0,                   \
		     "pulse-width-0-us must be > 0");                                              \
	BUILD_ASSERT(DT_PROP_OR(PSI5_CHANNEL_NODE(n), pulse_width_1_us, 30) > 0,                   \
		     "pulse-width-1-us must be > 0");                                              \
	BUILD_ASSERT(!DT_NODE_EXISTS(DT_CHILD(DT_DRV_INST(n), channel_0)),                         \
		     "channel@0 is obsolete: configure &psi5X_ch0 (ch@0) from the SoC dtsi");      \
	BUILD_ASSERT(DT_NODE_HAS_STATUS(PSI5_CHANNEL_NODE(n), okay),                               \
		     "PSI5 unit is okay but ch@0 is disabled: set &psi5X_ch0 status = okay");      \
	BUILD_ASSERT(!PSI5_RH850_ASYNC(n) ||                                                       \
			     (DT_CHILD_NUM_STATUS_OKAY(PSI5_CHANNEL_NODE(n)) == 1 &&               \
			      DT_NODE_HAS_STATUS(DT_CHILD(PSI5_CHANNEL_NODE(n), slot_0), okay)),   \
		     "async-mode: only slot@0 is allowed");                                        \
	BUILD_ASSERT(PSI5_RH850_TX_FRAME_IDX(n) != PSI5_RH850_TX_FRAME_IDX_NON_STD,                \
		     "tx-frame = non-standard-frame is not supported");                            \
	BUILD_ASSERT(PSI5_RH850_US_TO_COUNTER(DT_PROP_OR(PSI5_CHANNEL_NODE(n), pulse_width_0_us,   \
							 15)) <= PSI5_RH850_SHORTCNT_MAX,          \
		     "pulse-width-0-us is too large");                                             \
	BUILD_ASSERT(PSI5_RH850_US_TO_COUNTER(DT_PROP_OR(PSI5_CHANNEL_NODE(n), pulse_width_1_us,   \
							 30)) <= PSI5_RH850_LONGCNT_MAX,           \
		     "pulse-width-1-us is too large");                                             \
	BUILD_ASSERT(PSI5_RH850_US_TO_COUNTER(DT_PROP_OR(PSI5_CHANNEL_NODE(n),                     \
							 period_sync_pulse_us, 500)) <=            \
			     PSI5_RH850_CNT20_MAX,                                                 \
		     "period-sync-pulse-us is too large");                                         \
	BUILD_ASSERT(DT_PROP_OR(PSI5_CHANNEL_NODE(n), pulse_width_1_us, 30) >                      \
			     DT_PROP_OR(PSI5_CHANNEL_NODE(n), pulse_width_0_us, 15),               \
		     "pulse-width-1-us must be greater than pulse-width-0-us");                    \
	BUILD_ASSERT(DT_PROP_OR(PSI5_CHANNEL_NODE(n), period_sync_pulse_us, 500) >                 \
			     DT_PROP_OR(PSI5_CHANNEL_NODE(n), pulse_width_1_us, 30),               \
		     "period-sync-pulse-us must be greater than pulse-width-1-us");                \
	DT_FOREACH_CHILD_STATUS_OKAY(PSI5_CHANNEL_NODE(n), PSI5_SLOT_ASSERT)                       \
                                                                                                   \
	static psi5_rx_slot_setting_t g_psi5_##n##_rx_slots[PSI5_RH850_MAX_SLOTS] = {              \
		COND_CODE_1(DT_NODE_EXISTS(PSI5_CHANNEL_NODE(n)),                                 \
			    (DT_FOREACH_CHILD_STATUS_OKAY(PSI5_CHANNEL_NODE(n),                    \
							  PSI5_SLOT_CONFIG)),                      \
			    ()) };                                                                 \
                                                                                                   \
	static psi5_extended_cfg_t g_psi5_##n##_cfg_extend = {                                     \
		.tx_setting =                                                                      \
			{                                                                          \
				.sync_pulse_value = PSI5_RH850_TX_DEFTXVAL(n),                     \
				.short_count = (uint16_t)PSI5_RH850_US_TO_COUNTER(                 \
					DT_PROP_OR(PSI5_CHANNEL_NODE(n), pulse_width_0_us, 15)),   \
				.long_count = (uint16_t)PSI5_RH850_US_TO_COUNTER(                  \
					DT_PROP_OR(PSI5_CHANNEL_NODE(n), pulse_width_1_us, 30)),   \
				.physical_layer = PSI5_TX_MODE_PUSLE_WIDTH,                        \
				.frame_format = PSI5_RH850_TX_FRAME_FORMAT(n),                     \
			},                                                                         \
                                                                                                   \
		.rx_setting =                                                                      \
			{                                                                          \
				.rx_sampl_timing =                                                 \
					{                                                          \
						.sampling_interval =                               \
							PSI5_RH850_SMPL_VAL(PSI5_CHANNEL_NODE(n)), \
						.non_data_tgl_detec_start_pos = 0x0B,              \
						.non_data_tgl_detect_end_pos = 0x03,               \
						.tgl_detect_start_pos = 0x13,                      \
						.tgl_detect_end_pos = 0x0C,                        \
					},                                                         \
				.p_rx_slot = g_psi5_##n##_rx_slots,                                \
			},                                                                         \
                                                                                                   \
		.timestamp_setting =                                                               \
			{                                                                          \
				.timestamp_mode = PSI5_TIMESTAMP_MODE_MASTER,                      \
				.ip_timer_enable = PSI5_IP_TIMER_ENABLE,                           \
				.master_select = 0,                                                \
			},                                                                         \
	};                                                                                         \
                                                                                                   \
	static psi5_cfg_t g_psi5_##n##_cfg = {                                                     \
		.channel = DT_INST_PROP(n, renesas_unit_id),                                       \
		.sync_period_counter = PSI5_RH850_US_TO_COUNTER(                                   \
			DT_PROP_OR(PSI5_CHANNEL_NODE(n), period_sync_pulse_us, 500)),              \
		.bitrate = PSI5_RH850_BITRATE_VAL(PSI5_CHANNEL_NODE(n)),                           \
		.communication_mode = PSI5_RH850_COMM_MODE(n),                                     \
		.p_extend = &g_psi5_##n##_cfg_extend,                                              \
		.p_callback = psi5_renesas_rh850_fsp_callback,                                     \
		.p_context = (void *)DEVICE_DT_INST_GET(n),                                        \
		.p_transfer_rx = NULL,                                                             \
		.rx_data_exist_irq = DT_INST_IRQ_BY_NAME(n, rx, irq),                              \
		.rx_data_exist_ipl = DT_INST_IRQ_BY_NAME(n, rx, priority),                         \
		.tx_empty_irq = DT_INST_IRQ_BY_NAME(n, tx, irq),                                   \
		.tx_empty_ipl = DT_INST_IRQ_BY_NAME(n, tx, priority),                              \
		.status_irq = DT_INST_IRQ_BY_NAME(n, status, irq),                                 \
		.status_ipl = DT_INST_IRQ_BY_NAME(n, status, priority),                            \
	};                                                                                         \
                                                                                                   \
	static psi5_instance_ctrl_t g_psi5_##n##_ctrl;                                             \
                                                                                                   \
	static const struct psi5_renesas_rh850_config psi5_renesas_rh850_config_##n = {            \
		.pin_config = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                   \
		.fsp_api = &g_psi5_on_psi5,                                                        \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)(uintptr_t)                                \
			DT_INST_CLOCKS_CELL(n, clk_id),                                            \
		.unit_id = DT_INST_PROP(n, renesas_unit_id),                                       \
		.async_mode = PSI5_RH850_ASYNC(n),                                                 \
		.tx_data_mask = PSI5_RH850_TX_DATA_MASK(n),                                        \
		.tx_timeout_us = DT_PROP_OR(PSI5_CHANNEL_NODE(n), period_sync_pulse_us, 500) *     \
				 PSI5_RH850_TX_MAX_SYNC_PERIODS,                                   \
	};                                                                                         \
                                                                                                   \
	static struct psi5_renesas_rh850_data psi5_renesas_rh850_data_##n = {                      \
		.fsp_ctrl = &g_psi5_##n##_ctrl,                                                    \
		.fsp_cfg = &g_psi5_##n##_cfg,                                                      \
	};                                                                                         \
                                                                                                   \
	static int psi5_renesas_rh850_init_##n(const struct device *dev)                           \
	{                                                                                          \
		int ret;                                                                           \
                                                                                                   \
		PSI5_RH850_IRQ_CONNECT(n, rx, psi5_renesas_rh850_rx_isr);                          \
		PSI5_RH850_IRQ_CONNECT(n, tx, psi5_renesas_rh850_tx_isr);                          \
		PSI5_RH850_IRQ_CONNECT(n, status, psi5_renesas_rh850_status_isr);                  \
                                                                                                   \
		/* Enable IRQs after HAL open has set the ISR context */                           \
		ret = psi5_renesas_rh850_init(dev);                                                \
		if (ret == 0) {                                                                    \
			PSI5_RH850_IRQ_ENABLE(n, rx);                                              \
			PSI5_RH850_IRQ_ENABLE(n, tx);                                              \
			PSI5_RH850_IRQ_ENABLE(n, status);                                          \
		}                                                                                  \
                                                                                                   \
		return ret;                                                                        \
	}                                                                                          \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, &psi5_renesas_rh850_init_##n, NULL, &psi5_renesas_rh850_data_##n, \
			      &psi5_renesas_rh850_config_##n, POST_KERNEL,                         \
			      CONFIG_PSI5_INIT_PRIORITY, &psi5_renesas_rh850_driver_api);

DT_INST_FOREACH_STATUS_OKAY(PSI5_RH850_INIT)
