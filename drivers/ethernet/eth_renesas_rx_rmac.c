/*
 * Copyright (c) 2025 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <soc.h>
#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/irq.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/ethernet.h>
#include <ethernet/eth_stats.h>
#include <zephyr/drivers/ethernet/eth_renesas_rx_rmac.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/net/phy.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>
#include "r_rmac.h"
#include "r_layer3_switch.h"
#include "eth.h"
#include "eth_renesas_rx_eswm.h"

LOG_MODULE_REGISTER(eth_renesas_rx, CONFIG_ETHERNET_LOG_LEVEL);

/* At this time , HAL only support single descriptor, set fixed buffer length */
#define ETH_BUF_SIZE (1536)

#if defined(CONFIG_NOCACHE_MEMORY)
#define __eth_renesas_desc __nocache __aligned(32)
#define __eth_renesas_buf  __nocache __aligned(32)
#else /* CONFIG_NOCACHE_MEMORY */
#define __eth_renesas_desc
#define __eth_renesas_buf
#endif /* CONFIG_NOCACHE_MEMORY */

#define ETHPHYCLK_25MHZ MHZ(25)
#define ETHPHYCLK_50MHZ MHZ(50)

enum phy_clock_type {
	ETH_PHY_REF_CLK_XTAL,
	ETH_PHY_REF_CLK_INTERNAL
};

#if defined(CONFIG_ETH_RENESAS_RX_USE_ZERO_COPY)
struct eth_renesas_rx_buf_header {
	uint8_t *buf;
};
#endif

struct eth_renesas_rx_data {
	struct net_if *iface;
	uint8_t mac_addr[NET_ETH_ADDR_LEN];

#if defined(CONFIG_ETH_RENESAS_RX_USE_ZERO_COPY)
	/* DMA buffer header */
	struct eth_renesas_rx_buf_header *tx_buf_header;
	uint8_t tx_buf_idx;
	uint8_t tx_buf_num;
#else
	/* staging buffer */
	uint8_t *rx_frame;
	uint8_t *tx_frame;
#endif
	struct k_thread rx_thread;

	K_KERNEL_STACK_MEMBER(rx_thread_stack, CONFIG_ETH_RENESAS_RX_RX_THREAD_STACK_SIZE);
	struct k_sem rx_sem;
#if defined(CONFIG_ETH_RENESAS_RX_USE_HW_WRITEBACK)
	struct k_sem tx_sem;
#endif
	uint8_t phy_link_up;
	const struct device *dev;
	/* Serializes PHY link callbacks and the link resync after a power fail */
	struct k_mutex link_lock;
	struct k_work_delayable link_work;
	struct gpio_callback power_fail_cb;
	/* A PHY link change was not applied because of a power fail */
	bool link_dirty;
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	struct net_stats_eth stats;
#endif
	rmac_instance_ctrl_t *fsp_ctrl;
	ether_cfg_t *fsp_cfg;
	ether_callback_args_t fsp_cb;
};

struct eth_renesas_rx_config {
	const struct pinctrl_dev_config *pin_cfg;
	const struct device *phy_dev;
	const struct device *phy_clock;
	enum phy_clock_type phy_clock_type;
	uint8_t phy_conn_type;
	uint8_t random_mac; /* 0 if not using random mac */
	uint8_t valid_mac;  /* 1 if mac is valid */
	const struct device *eswm_dev;
	/* Optional, port is NULL if "power-fail-gpios" is not set */
	struct gpio_dt_spec power_fail;
};

extern void rmac_init_buffers(rmac_instance_ctrl_t *const p_instance_ctrl);
extern void rmac_init_descriptors(rmac_instance_ctrl_t *const p_instance_ctrl);
extern void rmac_configure_reception_filter(rmac_instance_ctrl_t const *const p_instance_ctrl);
extern void r_rmac_disable_reception(rmac_instance_ctrl_t *p_instance_ctrl);
extern fsp_err_t rmac_do_link(rmac_instance_ctrl_t *const p_instance_ctrl,
			      const layer3_switch_magic_packet_detection_t mode);
extern ether_switch_instance_t eswm_inst;

#define LINK_RESYNC_RETRY_MS 100

/* No power fail input or a read error is treated as no power fail */
static bool eth_renesas_rx_power_fail_active(const struct eth_renesas_rx_config *config)
{
	return config->power_fail.port != NULL && gpio_pin_get_dt(&config->power_fail) > 0;
}

static void eth_renesas_rx_link_apply(const struct device *dev, const struct phy_link_state *state)
{
	struct eth_renesas_rx_data *data = dev->data;
	fsp_err_t fsp_err = FSP_SUCCESS;

	if (state->is_up) {
		data->fsp_ctrl->link_establish_status = ETHER_LINK_ESTABLISH_STATUS_UP;
		data->phy_link_up = 1;

		/* Chage ETHA to config mode */
		r_rmac_phy_set_operation_mode(data->fsp_cfg->channel, RENESAS_RX_ETHA_DISABLE_MODE);
		r_rmac_phy_set_operation_mode(data->fsp_cfg->channel, RENESAS_RX_ETHA_CONFIG_MODE);

		switch (state->speed) {
		case LINK_HALF_10BASE:
			__fallthrough;
		case LINK_FULL_10BASE:
			data->fsp_ctrl->p_reg_rmac->MPIC_b.LSC = RENESAS_RX_MPIC_LSC_10;
			break;
		case LINK_HALF_100BASE:
			__fallthrough;
		case LINK_FULL_100BASE:
			data->fsp_ctrl->p_reg_rmac->MPIC_b.LSC = RENESAS_RX_MPIC_LSC_100;
			break;
		case LINK_HALF_1000BASE:
			__fallthrough;
		case LINK_FULL_1000BASE:
			data->fsp_ctrl->p_reg_rmac->MPIC_b.LSC = RENESAS_RX_MPIC_LSC_1000;
			break;
		default:
			LOG_DBG("phy link speed is not supported");
			break;
		}

		/* Chage ETHA to operate mode */
		r_rmac_phy_set_operation_mode(data->fsp_cfg->channel, RENESAS_RX_ETHA_DISABLE_MODE);
		r_rmac_phy_set_operation_mode(data->fsp_cfg->channel,
					      RENESAS_RX_ETHA_OPERATION_MODE);

		rmac_init_buffers(data->fsp_ctrl);
		rmac_init_descriptors(data->fsp_ctrl);
		rmac_configure_reception_filter(data->fsp_ctrl);
#if defined(CONFIG_NET_VLAN)
		data->fsp_ctrl->p_reg_etha->EAVCC_b.VEM = 3;
#endif

		fsp_err =
			rmac_do_link(data->fsp_ctrl, LAYER3_SWITCH_MAGIC_PACKET_DETECTION_DISABLE);
		if (fsp_err != FSP_SUCCESS) {
			LOG_ERR("link MAC failed, err=%d", fsp_err);
			return;
		}

		LOG_DBG("link up");

		net_eth_carrier_on(data->iface);
	} else {
		if (data->phy_link_up == 1) {
			/* phy state change from up to down */
			r_rmac_disable_reception(data->fsp_ctrl);

			data->fsp_ctrl->link_establish_status = ETHER_LINK_ESTABLISH_STATUS_DOWN;
			data->phy_link_up = 0;

			LOG_DBG("link down");
			net_eth_carrier_off(data->iface);
		}
	}
}

/* Runs when the power fail input goes inactive: apply the PHY link change deferred meanwhile */
static void eth_renesas_rx_link_resync(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct eth_renesas_rx_data *data =
		CONTAINER_OF(dwork, struct eth_renesas_rx_data, link_work);
	const struct device *dev = data->dev;
	const struct eth_renesas_rx_config *config = dev->config;
	struct phy_link_state state;
	bool resync;
	int ret;

	k_mutex_lock(&data->link_lock, K_FOREVER);
	resync = data->link_dirty && !eth_renesas_rx_power_fail_active(config);
	k_mutex_unlock(&data->link_lock);

	if (!resync) {
		/* Nothing deferred, or the power fail is back and its next end runs this again */
		return;
	}

	ret = phy_get_link_state(config->phy_dev, &state);
	if (ret < 0) {
		LOG_WRN("Failed to read PHY link state, err=%d", ret);
		k_work_reschedule(dwork, K_MSEC(LINK_RESYNC_RETRY_MS));
		return;
	}

	k_mutex_lock(&data->link_lock, K_FOREVER);

	if (data->link_dirty && !eth_renesas_rx_power_fail_active(config)) {
		data->link_dirty = false;
		eth_renesas_rx_link_apply(dev, &state);
	}
	k_mutex_unlock(&data->link_lock);
}

static void eth_renesas_rx_power_fail_isr(const struct device *port, struct gpio_callback *cb,
					  uint32_t pins)
{
	struct eth_renesas_rx_data *data =
		CONTAINER_OF(cb, struct eth_renesas_rx_data, power_fail_cb);

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	k_work_reschedule(&data->link_work, K_NO_WAIT);
}

static int eth_renesas_rx_power_fail_init(const struct device *dev)
{
	struct eth_renesas_rx_data *data = dev->data;
	const struct eth_renesas_rx_config *config = dev->config;
	int ret;

	if (!gpio_is_ready_dt(&config->power_fail)) {
		LOG_ERR("Power fail GPIO is not ready");
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(&config->power_fail, GPIO_INPUT);
	if (ret < 0) {
		LOG_ERR("Failed to configure power fail GPIO, err=%d", ret);
		return ret;
	}

	gpio_init_callback(&data->power_fail_cb, eth_renesas_rx_power_fail_isr,
			   BIT(config->power_fail.pin));
	ret = gpio_add_callback_dt(&config->power_fail, &data->power_fail_cb);
	if (ret < 0) {
		LOG_ERR("Failed to add power fail GPIO callback, err=%d", ret);
		return ret;
	}

	ret = gpio_pin_interrupt_configure_dt(&config->power_fail, GPIO_INT_EDGE_TO_INACTIVE);
	if (ret < 0) {
		LOG_ERR("Failed to enable power fail GPIO interrupt, err=%d", ret);
		return ret;
	}

	return 0;
}

static void phy_link_cb(const struct device *phy_dev, struct phy_link_state *state, void *eth_dev)
{
	const struct device *dev = (struct device *)eth_dev;
	const struct eth_renesas_rx_config *config = dev->config;
	struct eth_renesas_rx_data *data = dev->data;

	k_mutex_lock(&data->link_lock, K_FOREVER);

	if (eth_renesas_rx_power_fail_active(config)) {
		/* Do not touch the ETHA registers during a power fail. Remember that the link
		 * changed, the current state is read from the PHY when the power fail is over.
		 */
		LOG_DBG("Power fail active, deferring %s link callback", dev->name);
		data->link_dirty = true;
	} else {
		data->link_dirty = false;
		eth_renesas_rx_link_apply(dev, state);
	}

	k_mutex_unlock(&data->link_lock);
}

static void eth_rmac_cb(ether_callback_args_t *args)
{
	struct device *eth_dev = (struct device *)args->p_context;
	struct eth_renesas_rx_data *data = eth_dev->data;

	switch (args->event) {
#if defined(CONFIG_ETH_RENESAS_RX_USE_HW_WRITEBACK)
	case ETHER_EVENT_TX_COMPLETE:
		/* tx frame writen */
		k_sem_give(&data->tx_sem);
		break;
#endif
	case ETHER_EVENT_RX_MESSAGE_LOST:
	case ETHER_EVENT_RX_COMPLETE:
		/* new rx frame is ready to read */
		k_sem_give(&data->rx_sem);
		break;
	default:
		break;
	}
}

static void phy_type_setting(const struct device *dev)
{
	struct eth_renesas_rx_data *data = dev->data;
	const struct eth_renesas_rx_config *config = dev->config;
	volatile uint32_t *p_miicr_register;

	/* Get pointer to a MIICRn register. */
	p_miicr_register = &(R_ESWM->MIICR0) + data->fsp_cfg->channel;

	/* Configure ESWM as MII, RMII, or RGMII. */
	switch (config->phy_conn_type) {
	case 1: /* RMII */
		*p_miicr_register = 2;
		/* Enable TXC generation.  */
		R_ESWM->MIIRR =
			R_ESWM->MIIRR | (1 << (R_ESWM_MIIRR_RMRST0_Pos + data->fsp_cfg->channel));
		break;

	case 3: /* RGMII */
		*p_miicr_register = (R_ESWM_MIICR0_TXCIDE_Msk | 1);

		/* Enable TXC generation.  */
		R_ESWM->MIIRR =
			R_ESWM->MIIRR | (1 << (R_ESWM_MIIRR_RGRST0_Pos + data->fsp_cfg->channel));
		break;

	default:
		/* MII or GMII. */
		*p_miicr_register = 0;
		break;
	}
}

static enum ethernet_hw_caps eth_renesas_rx_get_capabilities(const struct device *dev,
							     struct net_if *iface)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(iface);

	return
#if defined(CONFIG_NET_PROMISCUOUS_MODE)
		ETHERNET_PROMISC_MODE |
#endif
#if defined(CONFIG_NET_VLAN)
		ETHERNET_HW_VLAN |
#endif
#if defined(CONFIG_ETH_RENESAS_RX_HW_BRIDGE)
		ETHERNET_HW_BRIDGE |
#endif
		ETHERNET_LINK_10BASE | ETHERNET_LINK_100BASE | ETHERNET_LINK_1000BASE;
}

static int eth_renesas_rx_set_config(const struct device *dev, struct net_if *iface,
				     enum ethernet_config_type type,
				     const struct ethernet_config *config)
{
	struct eth_renesas_rx_data *data = dev->data;
	int ret = 0;

	ARG_UNUSED(iface);

	switch (type) {
	case ETHERNET_CONFIG_TYPE_PROMISC_MODE: {
		/* Promiscuous mode is enabled at initialization and cannot be changed at runtime */
		ether_promiscuous_t mode =
			config->promisc_mode ? ETHER_PROMISCUOUS_ENABLE : ETHER_PROMISCUOUS_DISABLE;

		if (data->fsp_cfg->promiscuous != mode) {
			ret = -ENOTSUP;
		}
		break;
	}
	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}

static void eth_renesas_rx_init_iface(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	struct eth_renesas_rx_data *data = dev->data;
	const struct eth_renesas_rx_config *config = dev->config;

	net_if_set_link_addr(iface, data->mac_addr, sizeof(data->mac_addr), NET_LINK_ETHERNET);

	if (data->iface == NULL) {
		data->iface = iface;
	}

	if (!device_is_ready(config->phy_dev)) {
		LOG_DBG("phy is not ready");
		return;
	}

	ethernet_init(iface);

	net_if_carrier_off(data->iface);

	data->phy_link_up = 0;
	phy_link_callback_set(config->phy_dev, &phy_link_cb, (void *)dev);
}

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
static struct net_stats_eth *eth_renesas_rx_get_stats(const struct device *dev,
						      struct net_if *iface)
{
	struct eth_renesas_rx_data *data = dev->data;

	ARG_UNUSED(iface);

	return &data->stats;
}

#endif /* CONFIG_NET_STATISTICS_ETHERNET */

const struct device *eth_renesas_rx_get_phy(const struct device *dev, struct net_if *iface)
{
	const struct eth_renesas_rx_config *config = dev->config;

	ARG_UNUSED(iface);

	return config->phy_dev;
}

static int eth_renesas_rx_send(const struct device *dev, struct net_pkt *pkt)
{
	struct eth_renesas_rx_data *data = dev->data;
	size_t len = net_pkt_get_len(pkt);
	fsp_err_t fsp_err = FSP_ERR_NOT_INITIALIZED;
	int ret = 0;
	uint8_t *tx_buf;
	unsigned int key;

#if defined(CONFIG_ETH_RENESAS_RX_USE_ZERO_COPY)
	tx_buf = data->tx_buf_header[data->tx_buf_idx].buf;
	data->tx_buf_idx = (data->tx_buf_idx + 1) % (data->tx_buf_num);
#else
	tx_buf = data->tx_frame;
#endif

#if defined(CONFIG_ETH_RENESAS_RX_USE_HW_WRITEBACK)
	k_sem_reset(&data->tx_sem);
#endif

	ret = net_pkt_read(pkt, tx_buf, len);
	if (ret < 0) {
		LOG_DBG("failed to read TX packet");
		goto tx_end;
	}

	if (len > NET_ETH_MAX_FRAME_SIZE) {
		ret = -EINVAL;
		LOG_DBG("TX packet too large");
		goto tx_end;
	}

	/* The FSP RMAC driver updates its buffer lists and queue indices without locking, from
	 * this (TX) thread, the RX thread and the RMAC interrupt. Make the call atomic so it stays
	 * consistent when the network TX thread is preemptible.
	 */
	key = irq_lock();
	fsp_err = R_RMAC_Write(data->fsp_ctrl, tx_buf, (uint32_t)len);
	irq_unlock(key);
	if (fsp_err != FSP_SUCCESS) {
		ret = (fsp_err == FSP_ERR_ETHER_ERROR_TRANSMIT_BUFFER_FULL) ? -ENOBUFS : -EIO;
		LOG_DBG("write to FIFO failed, err=%d", fsp_err);
	}

tx_end:

#if defined(CONFIG_ETH_RENESAS_RX_USE_HW_WRITEBACK)
	if (fsp_err == FSP_SUCCESS) {
		/* wait descriptor write back complete */
		ret = k_sem_take(&data->tx_sem, K_MSEC(1));

#if defined(CONFIG_ETH_RENESAS_RX_USE_ZERO_COPY)
		fsp_err = R_RMAC_TxStatusGet(data->fsp_ctrl, tx_buf);
		if (fsp_err != FSP_SUCCESS) {
			ret = -EIO;
		}
#endif
	}
#endif

	if (ret) {
		eth_stats_update_errors_tx(data->iface);
	}

	return ret;
}

static void renesas_rx_eth_receive(const struct device *dev)
{
	struct eth_renesas_rx_data *data = dev->data;
	struct net_pkt *pkt = NULL;
	size_t len = 0;
	fsp_err_t fsp_err = FSP_SUCCESS;
	int ret = 0;
	uint8_t *rx_buf;
	unsigned int key;

	/* FSP RMAC calls are made atomic, see eth_renesas_rx_send() */
	key = irq_lock();
#if defined(CONFIG_ETH_RENESAS_RX_USE_ZERO_COPY)
	fsp_err = R_RMAC_Read(data->fsp_ctrl, &rx_buf, (uint32_t *)&len);
#else
	rx_buf = data->rx_frame;
	fsp_err = R_RMAC_Read(data->fsp_ctrl, rx_buf, (uint32_t *)&len);
#endif
	if (fsp_err == FSP_ERR_ETHER_ERROR_NO_DATA) {
		/* Nothing to receive, all desc in queue was read. Reset the semaphore while
		 * interrupts are still locked, so a frame received right after is not missed.
		 */
		k_sem_reset(&data->rx_sem);
	}
	irq_unlock(key);

	if (fsp_err == FSP_ERR_ETHER_ERROR_NO_DATA) {
		return;
	} else if (fsp_err != FSP_SUCCESS) {
		LOG_DBG("Failed to read from FIFO");
		ret = -EIO;
		goto rx_end;
	}

	/* read again for remaining data */
	k_sem_give(&data->rx_sem);

	pkt = net_pkt_rx_alloc_with_buffer(data->iface, (size_t)len, AF_UNSPEC, 0, K_MSEC(100));
	if (pkt == NULL) {
		LOG_DBG("Failed to obtain RX buffer");
		ret = -ENOMEM;
		goto rx_release;
	}

	ret = net_pkt_write(pkt, rx_buf, len);
	if (ret < 0) {
		LOG_DBG("Failed to append RX buffer to packet");
		net_pkt_unref(pkt);
		pkt = NULL;
	}

rx_release:
#if defined(CONFIG_ETH_RENESAS_RX_USE_ZERO_COPY)
	/* Always give the DMA buffer back, also when the frame is dropped, otherwise it is lost
	 * for reception.
	 */
	key = irq_lock();
	fsp_err = R_RMAC_RxBufferUpdate(data->fsp_ctrl, (void *)rx_buf);
	irq_unlock(key);
	if (fsp_err != FSP_SUCCESS) {
		LOG_DBG("Failed to release RX buffer");
	}
#endif

	if (pkt == NULL) {
		goto rx_end;
	}

	ret = net_recv_data(net_pkt_iface(pkt), pkt);
	if (ret < 0) {
		LOG_DBG("Failed to push pkt to network stack");
		net_pkt_unref(pkt);
	}

rx_end:
	if (ret) {
		eth_stats_update_errors_rx(data->iface);
	}
}

static void eth_rx_thread(void *arg1, void *unused1, void *unused2)
{
	const struct device *dev = (const struct device *)arg1;
	struct eth_renesas_rx_data *data = dev->data;
	uint32_t work = 0;

	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);

	while (1) {
		if (k_sem_take(&data->rx_sem, K_MSEC(100))) {
			work = 0;
			continue;
		}

		renesas_rx_eth_receive(dev);

		/* renesas_rx_eth_receive() re-gives rx_sem whenever more data is
		 * pending, so under sustained traffic k_sem_take() above never
		 * blocks. When this thread runs at cooperative priority, yield
		 * periodically so it cannot starve other threads indefinitely.
		 */
		if (++work >= CONFIG_ETH_RENESAS_RX_RECEIVE_BUDGET) {
			work = 0;
			k_yield();
		}
	}
}

#if defined(CONFIG_ETH_RENESAS_RX_HW_BRIDGE)

static int eth_renesas_rx_bridge_setif(const struct device *dev, struct net_if *br,
					struct net_if *iface, bool add)
{
	const struct eth_renesas_rx_config *config = dev->config;
	struct eth_renesas_rx_data *data = dev->data;

	ARG_UNUSED(iface);
	return renesas_rx_eswm_bridge_setif(config->eswm_dev, data->fsp_cfg->channel, br, add);
}

static int eth_renesas_rx_bridge_setfwd(const struct device *dev, struct net_if *br,
					 struct net_if *iface, bool start)
{
	const struct eth_renesas_rx_config *config = dev->config;
	struct eth_renesas_rx_data *data = dev->data;

	ARG_UNUSED(iface);
	return renesas_rx_eswm_bridge_setfwd(config->eswm_dev, data->fsp_cfg->channel, br, start);
}

static int eth_renesas_rx_bridge_fdb_dump(const struct device *dev, struct net_if *iface,
					   void (*cb)(const uint8_t *mac, uint32_t port_mask,
						     bool dynamic, void *user_data),
					   void *user_data)
{
	const struct eth_renesas_rx_config *config = dev->config;

	ARG_UNUSED(iface);
	return renesas_rx_eswm_bridge_fdb_dump(config->eswm_dev, cb, user_data);
}

#endif /* CONFIG_ETH_RENESAS_RX_HW_BRIDGE */

static int renesas_rx_eth_init(const struct device *dev)
{
	struct eth_renesas_rx_data *data = dev->data;
	const struct eth_renesas_rx_config *config = dev->config;
	fsp_err_t fsp_err = FSP_SUCCESS;
	int ret = 0;
	uint32_t phy_ref_rate;

	clock_control_get_rate(config->phy_clock, NULL, &phy_ref_rate);

	if (config->phy_clock_type == ETH_PHY_REF_CLK_INTERNAL) {
		/* internal phy clock should be 25/50 MHz */
		if (phy_ref_rate != ETHPHYCLK_25MHZ && phy_ref_rate != ETHPHYCLK_50MHZ) {
			LOG_DBG("Internal PHY clock %d differ from 25/50 MHz", phy_ref_rate);
		}
	} else if (config->phy_clock_type != ETH_PHY_REF_CLK_XTAL) {
		LOG_DBG("Invalid phy clock type");
	}

	ret = pinctrl_apply_state(config->pin_cfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	if (config->random_mac || !config->valid_mac) {
		gen_random_mac(&data->mac_addr[0], RENESAS_OUI_B0, RENESAS_OUI_B1, RENESAS_OUI_B2);
	}

	data->fsp_cfg->p_mac_address = &data->mac_addr[0];

	if (data->fsp_ctrl->open != 0) {
		R_RMAC_Close(data->fsp_ctrl);
	}

	fsp_err = R_RMAC_Open(data->fsp_ctrl, data->fsp_cfg);
	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("RMAC open failed, err=%d", fsp_err);
		return -EIO;
	}

	phy_type_setting(dev);

	fsp_err = R_RMAC_CallbackSet(data->fsp_ctrl, (void *)&eth_rmac_cb, (void *)dev,
				     &data->fsp_cb);
	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("RMAC set cb failed, err=%d", fsp_err);
		return -EIO;
	}

	k_mutex_init(&data->link_lock);
	k_work_init_delayable(&data->link_work, eth_renesas_rx_link_resync);

	if (config->power_fail.port != NULL) {
		ret = eth_renesas_rx_power_fail_init(dev);
		if (ret < 0) {
			return ret;
		}
	}

	k_sem_init(&data->rx_sem, 0, K_SEM_MAX_LIMIT);
#if defined(CONFIG_ETH_RENESAS_RX_USE_HW_WRITEBACK)
	k_sem_init(&data->tx_sem, 0, 1);
#endif

	k_thread_create(&data->rx_thread, data->rx_thread_stack,
			K_KERNEL_STACK_SIZEOF(data->rx_thread_stack), eth_rx_thread, (void *)dev,
			NULL, NULL,
			COND_CODE_1(CONFIG_ETH_RENESAS_RX_RX_THREAD_PREEMPTIVE,
				    (K_PRIO_PREEMPT(CONFIG_ETH_RENESAS_RX_RX_THREAD_PRIORITY)),
				    (K_PRIO_COOP(CONFIG_ETH_RENESAS_RX_RX_THREAD_PRIORITY))),
			0, K_NO_WAIT);
	k_thread_name_set(&data->rx_thread, "eth_renesas_rx_receive_thread");

	return 0;
}

static const struct ethernet_api eth_renesas_rx_api = {
	.iface_api.init = eth_renesas_rx_init_iface,
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	.get_stats = eth_renesas_rx_get_stats,
#endif /* CONFIG_NET_STATISTICS_ETHERNET */
	.get_capabilities = eth_renesas_rx_get_capabilities,
	.get_phy = eth_renesas_rx_get_phy,
	.send = eth_renesas_rx_send,
	.set_config = eth_renesas_rx_set_config,
#if defined(CONFIG_ETH_RENESAS_RX_HW_BRIDGE)
	.bridge_setif = eth_renesas_rx_bridge_setif,
	.bridge_setfwd = eth_renesas_rx_bridge_setfwd,
	.bridge_fdb_dump = eth_renesas_rx_bridge_fdb_dump,
#endif
};

#define DT_DRV_COMPAT renesas_rx_rmac

#define ETH_TX_QUEUE_NUM(n) DT_INST_PROP(n, txq_num)
#define ETH_RX_QUEUE_NUM(n) DT_INST_PROP(n, rxq_num)
#define ETH_TX_QUEUE_LEN(n) DT_INST_PROP(n, txq_len)
#define ETH_RX_QUEUE_LEN(n) DT_INST_PROP(n, rxq_len)
#define ETH_TX_BUF_NUM(n)   DT_INST_PROP(n, txb_num)
#define ETH_RX_BUF_NUM(n)   DT_INST_PROP(n, rxb_num)
#define ETH_BUF_NUM(n)      (ETH_TX_BUF_NUM(n) + ETH_RX_BUF_NUM(n))
#define ETH_DESC_NUM(n)                                                                            \
	(ETH_TX_QUEUE_NUM(n) * (ETH_TX_QUEUE_LEN(n) - 1) +                                         \
	 (ETH_RX_QUEUE_NUM(n) * (ETH_RX_QUEUE_LEN(n) - 1)))
#define ETH_PHY_CLOCK_TYPE(n)                                                                      \
	DT_INST_ENUM_HAS_VALUE(n, phy_clock_type, xtal) ? ETH_PHY_REF_CLK_XTAL                     \
							: ETH_PHY_REF_CLK_INTERNAL

/* Buffers declare */
#define ETH_TX_BUF_DECLARE(idx, n)                                                                 \
	static uint8_t eth##n##_tx_buf##idx[ETH_BUF_SIZE] __eth_renesas_buf;
#define ETH_RX_BUF_DECLARE(idx, n)                                                                 \
	static uint8_t eth##n##_rx_buf##idx[ETH_BUF_SIZE] __eth_renesas_buf;
#define ETH_TX_BUF_PTR_DECLARE(idx, n) (uint8_t *)&eth##n##_tx_buf##idx[0]
#define ETH_RX_BUF_PTR_DECLARE(idx, n) (uint8_t *)&eth##n##_rx_buf##idx[0]

/* Descriptors declare */
#define ETH_TX_DESC_DECLARE(idx, n)                                                                \
	static layer3_switch_descriptor_t                                                          \
		eth##n##_tx_desc_array##idx[ETH_TX_BUF_NUM(n)] __eth_renesas_desc;
#define ETH_RX_DESC_DECLARE(idx, n)                                                                \
	static layer3_switch_descriptor_t                                                          \
		eth##n##_rx_desc_array##idx[ETH_RX_BUF_NUM(n)] __eth_renesas_desc;

/* Queues declare */
#define ETH_TX_QUEUE_DECLARE(idx, n)                                                               \
	{                                                                                          \
		.queue_cfg =                                                                       \
			{                                                                          \
				.array_length = ETH_TX_QUEUE_LEN(n),                               \
				.p_descriptor_array = eth##n##_tx_desc_array##idx,                 \
				.p_ts_descriptor_array = NULL,                                     \
				.ports = 1 << DT_INST_PROP(n, channel),                            \
				.type = LAYER3_SWITCH_QUEUE_TYPE_TX,                               \
				.write_back_mode = LAYER3_SWITCH_WRITE_BACK_MODE_FULL,             \
				.descriptor_format = LAYER3_SWITCH_DISCRIPTOR_FORMTAT_EXTENDED,    \
				.rx_timestamp_storage =                                            \
					LAYER3_SWITCH_RX_TIMESTAMP_STORAGE_DISABLE,                \
			},                                                                         \
	}
#define ETH_RX_QUEUE_DECLARE(idx, n)                                                               \
	{                                                                                          \
		.queue_cfg =                                                                       \
			{                                                                          \
				.array_length = ETH_RX_QUEUE_LEN(n),                               \
				.p_descriptor_array = eth##n##_rx_desc_array##idx,                 \
				.p_ts_descriptor_array = NULL,                                     \
				.ports = 1 << DT_INST_PROP(n, channel),                            \
				.type = LAYER3_SWITCH_QUEUE_TYPE_RX,                               \
				.write_back_mode = LAYER3_SWITCH_WRITE_BACK_MODE_FULL,             \
				.descriptor_format = LAYER3_SWITCH_DISCRIPTOR_FORMTAT_EXTENDED,    \
				.rx_timestamp_storage =                                            \
					LAYER3_SWITCH_RX_TIMESTAMP_STORAGE_DISABLE,                \
			},                                                                         \
	}

/* Buffer configuration for device data */
#if defined(CONFIG_ETH_RENESAS_RX_USE_ZERO_COPY)
#define ETH_RENESAS_RX_DATA_BUF_MODE ETHER_ZEROCOPY_ENABLE
#define ETH_TX_BUF_HEADER_DECLARE(idx, n)                                                          \
	{                                                                                          \
		.buf = ETH_TX_BUF_PTR_DECLARE(idx, n),                                             \
	}
#define ETH_RENESAS_RX_DATA_BUF_DECLARE(n)                                                         \
	struct eth_renesas_rx_buf_header eth##n##_tx_buf_header[] = {                              \
		LISTIFY(ETH_TX_BUF_NUM(n), ETH_TX_BUF_HEADER_DECLARE, (,), n),			   \
	}
#define ETH_RENESAS_RX_DATA_BUF_PROP_DECLARE(n)                                                    \
	.tx_buf_header = eth##n##_tx_buf_header, .tx_buf_idx = 0, .tx_buf_num = ETH_TX_BUF_NUM(n)
#else /* CONFIG_ETH_RENESAS_RX_USE_ZERO_COPY */
#define ETH_RENESAS_RX_DATA_BUF_MODE ETHER_ZEROCOPY_DISABLE
#define ETH_RENESAS_RX_DATA_BUF_DECLARE(n)                                                         \
	static uint8_t eth##n##_rx_frame[ETH_BUF_SIZE] __eth_renesas_buf;			   \
	static uint8_t eth##n##_tx_frame[ETH_BUF_SIZE] __eth_renesas_buf;
#define ETH_RENESAS_RX_DATA_BUF_PROP_DECLARE(n)                                                    \
	.rx_frame = eth##n##_rx_frame, .tx_frame = eth##n##_tx_frame
#endif /* CONFIG_ETH_RENESAS_RX_USE_ZERO_COPY */
#define ETH_RENESAS_RX_INIT(n)                                                                     \
	BUILD_ASSERT(DT_INST_PROP(n, channel) <= BSP_FEATURE_ETHER_NUM_CHANNELS);                  \
	BUILD_ASSERT(                                                                              \
		(ETH_TX_QUEUE_NUM(n) + ETH_RX_QUEUE_NUM(n) <=                                      \
		 LAYER3_SWITCH_CFG_AVAILABLE_QUEUE_NUM) &&                                         \
			(LAYER3_SWITCH_CFG_AVAILABLE_QUEUE_NUM < BSP_FEATURE_ESWM_MAX_QUEUE_NUM),  \
		"invalid queue settings");                                                         \
	BUILD_ASSERT(ETH_DESC_NUM(n) <= ETH_BUF_NUM(n), "invalid buffer settings");                \
                                                                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	LISTIFY(ETH_RX_BUF_NUM(n), ETH_RX_BUF_DECLARE, (), n);                                     \
	LISTIFY(ETH_TX_BUF_NUM(n), ETH_TX_BUF_DECLARE, (), n);                                     \
	static uint8_t *eth##n##_pp_buffers[] = {                                                  \
		LISTIFY(ETH_RX_BUF_NUM(n), ETH_RX_BUF_PTR_DECLARE, (,), n),                        \
		LISTIFY(ETH_TX_BUF_NUM(n), ETH_TX_BUF_PTR_DECLARE, (,), n),			   \
	};                                                                                         \
                                                                                                   \
	LISTIFY(ETH_RX_QUEUE_NUM(n), ETH_RX_DESC_DECLARE, (), n);                                  \
	LISTIFY(ETH_TX_QUEUE_NUM(n), ETH_TX_DESC_DECLARE, (), n);                                  \
	static rmac_queue_info_t eth##n##_rx_queue_list[ETH_RX_QUEUE_NUM(n)] = {                   \
		LISTIFY(ETH_RX_QUEUE_NUM(n), ETH_RX_QUEUE_DECLARE, (,), n),                        \
	};                                                                                         \
	static rmac_queue_info_t eth##n##_tx_queue_list[ETH_TX_QUEUE_NUM(n)] = {                   \
		LISTIFY(ETH_TX_QUEUE_NUM(n), ETH_TX_QUEUE_DECLARE, (,), n),                        \
	};                                                                                         \
	static rmac_buffer_node_t eth##n##_buffer_node_list[ETH_BUF_NUM(n)];			   \
	ETH_RENESAS_RX_DATA_BUF_DECLARE(n);							   \
                                                                                                   \
	static rmac_instance_ctrl_t eth##n##_ctrl;                                                 \
	static rmac_extended_cfg_t eth##n##_ext_cfg = {                                            \
		.p_ether_switch = &eswm_inst,                                                      \
		.tx_queue_num = ETH_TX_QUEUE_NUM(n),                                               \
		.rx_queue_num = ETH_RX_QUEUE_NUM(n),                                               \
		.p_tx_queue_list = eth##n##_tx_queue_list,                                         \
		.p_rx_queue_list = eth##n##_rx_queue_list,                                         \
		.p_buffer_node_list = eth##n##_buffer_node_list,                                   \
		.buffer_node_num = ETH_BUF_NUM(n),                                                 \
		.transmission_descriptor_format = RMAC_TRANSMISSION_DESCRIPTOR_FORMAT_DIRECT,      \
		.rmpi_irq = FSP_INVALID_VECTOR,                                                    \
		.rmpi_ipl = BSP_IRQ_DISABLED,                                                      \
	};                                                                                         \
	static ether_cfg_t eth##n##_cfg = {                                                        \
		.channel = DT_INST_PROP(n, channel),                                               \
		.num_tx_descriptors = ETH_TX_BUF_NUM(n),                                           \
		.num_rx_descriptors = ETH_RX_BUF_NUM(n),                                           \
		.pp_ether_buffers = eth##n##_pp_buffers,                                           \
		.ether_buffer_size = ETH_BUF_SIZE,                                                 \
		.padding = ETHER_PADDING_DISABLE,                                                  \
		.zerocopy = ETH_RENESAS_RX_DATA_BUF_MODE,					   \
		.multicast = ETHER_MULTICAST_ENABLE,                                               \
		.promiscuous = IS_ENABLED(CONFIG_NET_PROMISCUOUS_MODE)                             \
					       ? ETHER_PROMISCUOUS_ENABLE                          \
					       : ETHER_PROMISCUOUS_DISABLE,                        \
		.flow_control = ETHER_FLOW_CONTROL_DISABLE,                                        \
		.p_callback = &eth_rmac_cb,                                                        \
		.p_context = (void *)DEVICE_DT_INST_GET(n),                                        \
		.p_extend = &eth##n##_ext_cfg,                                                     \
	};                                                                                         \
	static struct eth_renesas_rx_data eth##n##_renesas_rx_data = {                             \
		.mac_addr = DT_INST_PROP_OR(n, local_mac_address, {0}),                            \
		.dev = DEVICE_DT_INST_GET(n),                                                      \
		.fsp_ctrl = &eth##n##_ctrl,                                                        \
		.fsp_cfg = &eth##n##_cfg,                                                          \
		ETH_RENESAS_RX_DATA_BUF_PROP_DECLARE(n)};					   \
	static struct eth_renesas_rx_config eth##n##_renesas_rx_config = {                         \
		.random_mac = DT_INST_PROP(n, zephyr_random_mac_address),                          \
		.valid_mac = NODE_HAS_VALID_MAC_ADDR(DT_DRV_INST(n)),                              \
		.phy_conn_type = DT_INST_ENUM_IDX(n, phy_connection_type),                         \
		.pin_cfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                      \
		.phy_dev = DEVICE_DT_GET(DT_INST_PHANDLE(n, phy_handle)),                          \
		.phy_clock = DEVICE_DT_GET(DT_INST_PHANDLE(n, phy_clock)),                         \
		.phy_clock_type = ETH_PHY_CLOCK_TYPE(n),                                           \
		.eswm_dev = DEVICE_DT_GET(DT_INST_PARENT(n)),                                      \
		.power_fail = GPIO_DT_SPEC_INST_GET_OR(n, power_fail_gpios, {0}),                  \
	};                                                                                         \
	ETH_NET_DEVICE_DT_INST_DEFINE(n, renesas_rx_eth_init, NULL, &eth##n##_renesas_rx_data,     \
				      &eth##n##_renesas_rx_config, CONFIG_ETH_INIT_PRIORITY,       \
				      &eth_renesas_rx_api, NET_ETH_MTU /*MTU*/);

DT_INST_FOREACH_STATUS_OKAY(ETH_RENESAS_RX_INIT);
