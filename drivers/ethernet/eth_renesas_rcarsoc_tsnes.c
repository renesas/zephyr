/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT renesas_rcarsoc_eth_tsnes

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(eth_tsnes, CONFIG_ETHERNET_LOG_LEVEL);

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/net_if.h>
#include <zephyr/cache.h>
#include <zephyr/sys/barrier.h>

#include "eth_renesas_rcarsoc_tsnes_priv.h"

#define ETH_TSNES_INIT_DESC_RING(n)                                                                \
	static struct eth_tsnes_ext_desc_with_ts                                                   \
		eth_tsnes_##n##_rx_desc_ring[DT_INST_PROP(n, rx_queues) *                          \
					     DT_INST_PROP(n, rx_queue_size)] ETH_DESC_SECTION      \
		__aligned(CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN);                \
	static struct eth_tsnes_ext_desc                                                           \
		eth_tsnes_##n##_tx_desc_ring[DT_INST_PROP(n, tx_queues) *                          \
					     DT_INST_PROP(n, tx_queue_size)] ETH_DESC_SECTION      \
		__aligned(CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN);

#define ETH_TSNES_INIT_BUF_NODES(n)                                                                \
	static struct eth_tsnes_buf_mgmt                                                           \
		eth_tsnes_##n##_rx_buf_nodes[DT_INST_PROP(n, rx_queues) *                          \
					     DT_INST_PROP(n, rx_queue_size)];                      \
	static struct eth_tsnes_buf_mgmt                                                           \
		eth_tsnes_##n##_tx_buf_nodes[DT_INST_PROP(n, tx_queues) *                          \
					     DT_INST_PROP(n, tx_queue_size)];

#define ETH_TSNES_RX_SLOTS(n) (DT_INST_PROP(n, rx_queues) * DT_INST_PROP(n, rx_queue_size))

#define ETH_TSNES_INIT_RX_BUF_TRACKING(n)                                                          \
	static atomic_t                                                                            \
		eth_tsnes_##n##_rx_lent[DT_INST_PROP(n, rx_queues) *                               \
					ATOMIC_BITMAP_SIZE(DT_INST_PROP(n, rx_queue_size))];       \
	static struct eth_tsnes_rx_buf_meta eth_tsnes_##n##_rx_buf_meta[ETH_TSNES_RX_SLOTS(n)];    \
	static void eth_tsnes_##n##_rx_buf_destroy(struct net_buf *buf)                            \
	{                                                                                          \
		eth_tsnes_rx_buf_release(DEVICE_DT_INST_GET(n), buf);                              \
	}                                                                                          \
	NET_BUF_POOL_FIXED_DEFINE(eth_tsnes_##n##_rx_buf_pool, ETH_TSNES_RX_SLOTS(n), 0,           \
				  CONFIG_NET_PKT_BUF_USER_DATA_SIZE,                               \
				  eth_tsnes_##n##_rx_buf_destroy);

#define ETH_TSNES_INIT_BUF_POOL(n)                                                                 \
	static uint8_t eth_tsnes_##n##_buf_pool                                                    \
		[CONFIG_ETH_RENESAS_RCARSOC_TSNES_BUFFER_POOL_SIZE] ETH_RAM_SECTION                \
		__aligned(CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN);

#define ETH_TSNES_RX_DESC_RING_PTR(idx, n)                                                         \
	&eth_tsnes_##n##_rx_desc_ring[(idx) * DT_INST_PROP(n, rx_queue_size)]
#define ETH_TSNES_TX_DESC_RING_PTR(idx, n)                                                         \
	&eth_tsnes_##n##_tx_desc_ring[(idx) * DT_INST_PROP(n, tx_queue_size)]
#define ETH_TSNES_RX_BUF_NODES_PTR(idx, n)                                                         \
	&eth_tsnes_##n##_rx_buf_nodes[(idx) * DT_INST_PROP(n, rx_queue_size)]
#define ETH_TSNES_TX_BUF_NODES_PTR(idx, n)                                                         \
	&eth_tsnes_##n##_tx_buf_nodes[(idx) * DT_INST_PROP(n, tx_queue_size)]

#define ETH_TSNES_INIT_DESC_CHAIN(n)                                                               \
	static struct eth_tsnes_ext_desc eth_tsnes_##n##_init_desc_chain[17] ETH_DESC_SECTION      \
		__aligned(CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN);
#define ETH_TSNES_INIT_DUMMY_BUF(n)                                                                \
	static uint8_t eth_tsnes_##n##_init_dummy_buf[2048] ETH_RAM_SECTION                        \
		__aligned(CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN);

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
#define ETH_TSNES_INIT_TIMESTAMP_DESC_RING(n)                                                      \
	static struct eth_tsnes_basic_desc_with_ts                                                 \
		eth_tsnes_##n##_ts_desc_ring[ETH_MAX_TS_DESC_NUM + 1] ETH_DESC_SECTION             \
		__aligned(CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN);

#define ETH_TSNES_INIT_TS_PKT_NODES(n)                                                             \
	static struct eth_tsnes_ts_pkt_mgmt eth_tsnes_##n##_ts_pkt_nodes[ETH_MAX_TS_DESC_NUM];

#define ETH_TSNES_TS_DESC_BYTES(n)                                                                 \
	ROUND_UP(sizeof(eth_tsnes_##n##_ts_desc_ring),                                             \
		 CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN)
#else
#define ETH_TSNES_INIT_TIMESTAMP_DESC_RING(n)
#define ETH_TSNES_INIT_TS_PKT_NODES(n)
#define ETH_TSNES_TS_DESC_BYTES(n) 0
#endif

#if !defined(CONFIG_NOCACHE_MEMORY)
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(ethdesc)),
	     "TSN-ES descriptors need the uncached ethdesc memory region");
#endif

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_ENABLE_DMA_CACHE_OPS
#define TSNES_CACHE_LINE_SIZE 64

static inline void tsnes_dcache_invalidate(uintptr_t addr, size_t size)
{
	sys_cache_data_flush_and_invd_range((void *)addr, size);
}

static inline void tsnes_dcache_flush(uintptr_t addr, size_t size)
{
	sys_cache_data_flush_range((void *)addr, size);
}

static inline size_t tsnes_cache_align_size(size_t size)
{
	return (size + TSNES_CACHE_LINE_SIZE - 1) & ~(TSNES_CACHE_LINE_SIZE - 1);
}
#else
#define tsnes_dcache_invalidate(addr, size)                                                        \
	do {                                                                                       \
	} while (0)
#define tsnes_dcache_flush(addr, size)                                                             \
	do {                                                                                       \
	} while (0)
#define tsnes_cache_align_size(size) (size)
#endif

/*
 * RX frames start 2 bytes into their buffer so that the IP header following
 * the 14-byte Ethernet header is word aligned. TX buffers have room to start
 * a frame at any word offset (see eth_tsnes_tx_copy_offset()).
 */
#define ETH_TSNES_RX_HEADROOM 2U
#define ETH_TSNES_TX_SLACK    (sizeof(uint32_t) - 1U)

/* Give a RX ring slot back to hardware. */
static void eth_tsnes_rx_desc_arm(struct eth_tsnes_queue *queue, uint32_t desc_idx)
{
	struct eth_tsnes_ext_desc_with_ts *desc =
		&((struct eth_tsnes_ext_desc_with_ts *)queue->desc_ring)[desc_idx];
	struct eth_tsnes_buf_mgmt *node = &queue->buf_nodes[desc_idx];

	/* The stack may have written into a lent buffer: write back and drop those
	 * lines before HW DMAs into it again.
	 */
	tsnes_dcache_invalidate(node->buf_addr, node->buf_size + ETH_TSNES_RX_HEADROOM);

	desc->info_ds = MIN(node->buf_size, 0xFFF);
	desc->info = 0;
	desc->info1[0] = 0;
	desc->info1[1] = 0;
	desc->tsns = 0;
	desc->tss = 0;
	barrier_dmem_fence_full();
	desc->die_dt = ETH_DESC_FEMPTY | ETH_DESC_DIE;
}

/* The stack is done with a lent RX buffer. */
static void eth_tsnes_rx_buf_release(const struct device *dev, struct net_buf *buf)
{
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;
	struct eth_tsnes_rx_buf_meta *meta = &cfg->rx_buf_meta[net_buf_id(buf)];

	eth_tsnes_rx_desc_arm(meta->queue, meta->desc_idx);
	atomic_clear_bit(meta->queue->lent, meta->desc_idx);

	net_buf_destroy(buf);

	/* The RX thread only parks on a lent slot at head_idx, waiting for it or to
	 * restart a full chain there. The bit is cleared first: a thread that has
	 * not reached this slot yet finds it armed.
	 */
	if (meta->desc_idx == meta->queue->head_idx) {
		k_sem_give(&data->rx_sem);
	}
}

static int eth_tsnes_set_mac_loopback(const struct eth_tsnes_config *cfg, bool enable)
{
	volatile eth_tsnes_rmac_reg_t *rmac = &cfg->tsnes_base->stRMACSys.stRMAC;

	if (enable) {
		rmac->MLBC = 0x00000001UL;
		LOG_INF("MAC Loopback enabled");
	} else {
		rmac->MLBC = 0x00000000UL;
		LOG_INF("MAC Loopback disabled");
	}

	return 0;
}

static void eth_tsnes_write_mac_address(const struct device *dev)
{
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;
	volatile eth_tsnes_rmac_reg_t *rmac = &cfg->tsnes_base->stRMACSys.stRMAC;

	rmac->MRMAC0 = sys_get_be16(&data->mac_addr[0]);
	rmac->MRMAC1 = sys_get_be32(&data->mac_addr[2]);
}

#if defined(CONFIG_ETH_RENESAS_RCARSOC_TSNES_MCAST_FILTER)
static int eth_tsnes_filter_load_wait(volatile eth_tsnes_rmacs_reg_t *rmacs)
{
	if (!WAIT_FOR((rmacs->FVLSR & ETH_TSNES_FVLSR_FVLS) == 0U, ETH_TSNES_FILTER_LOAD_TIMEOUT_US,
		      k_busy_wait(1))) {
		LOG_ERR("RX filter load timeout");
		return -ETIMEDOUT;
	}

	return 0;
}

static int eth_tsnes_cascade_write(volatile eth_tsnes_rmacs_reg_t *rmacs, uint32_t cf,
				   uint32_t sfn0, uint32_t cfcr)
{
	rmacs->stCFSF[cf].SFN1Ri = 0U;
	rmacs->stCFSF[cf].SFN0Ri = sfn0;
	rmacs->stCFSF[cf].CFCRi = cfcr;

	return eth_tsnes_filter_load_wait(rmacs);
}

static int eth_tsnes_filter_4b_write(volatile eth_tsnes_rmacs_reg_t *rmacs, uint32_t idx,
				     uint32_t value, uint32_t ignored_bits)
{
	rmacs->stFBF[idx].FBFV1Ri = ignored_bits;
	rmacs->stFBF[idx].FBFV0Ri = value;
	rmacs->stFBF[idx].FBFCRi = 0U;

	return eth_tsnes_filter_load_wait(rmacs);
}

static int eth_tsnes_filter_2b_write(volatile eth_tsnes_rmacs_reg_t *rmacs, uint32_t idx,
				     uint32_t offset, uint16_t value)
{
	rmacs->stTBF[idx].TBFVRi = value;
	rmacs->stTBF[idx].TBFCRi = FIELD_PREP(ETH_TSNES_FILTER_FOV, offset);

	return eth_tsnes_filter_load_wait(rmacs);
}

static int eth_tsnes_cascade_set_da(volatile eth_tsnes_rmacs_reg_t *rmacs, uint32_t cf,
				    const uint8_t *mac)
{
	int ret;

	ret = eth_tsnes_cascade_write(rmacs, cf, 0U, 0U);
	if (ret == 0) {
		ret = eth_tsnes_filter_4b_write(rmacs, cf, sys_get_be32(&mac[0]), 0U);
	}
	if (ret == 0) {
		ret = eth_tsnes_filter_2b_write(rmacs, cf, 4U, sys_get_be16(&mac[4]));
	}
	if (ret == 0) {
		ret = eth_tsnes_cascade_write(
			rmacs, cf,
			ETH_TSNES_FILTER_ID_4B(cf) |
				FIELD_PREP(ETH_TSNES_SFN0_SFN1, ETH_TSNES_FILTER_ID_2B(cf)),
			ETH_TSNES_CFCR_EFV | ETH_TSNES_CFCR_FV0 | ETH_TSNES_CFCR_FV1);
	}

	return ret;
}

static int eth_tsnes_cascade_set_group_bit(volatile eth_tsnes_rmacs_reg_t *rmacs, uint32_t cf,
					   uint32_t value, bool enable)
{
	int ret;

	ret = eth_tsnes_filter_4b_write(rmacs, cf, value, ~ETH_TSNES_FBFV_DA_GROUP);
	if (ret == 0) {
		ret = eth_tsnes_cascade_write(rmacs, cf, ETH_TSNES_FILTER_ID_4B(cf),
					      enable ? ETH_TSNES_CFCR_EFV | ETH_TSNES_CFCR_FV0
						     : 0U);
	}

	return ret;
}

static bool eth_tsnes_accept_all(const struct eth_tsnes_data *data)
{
	return data->promisc_mode || IS_ENABLED(CONFIG_ETH_RENESAS_RCARSOC_TSNES_CONFIG_LOOPBACK);
}

static int eth_tsnes_unicast_filter_write(const struct device *dev)
{
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;
	volatile eth_tsnes_rmacs_reg_t *rmacs = &cfg->tsnes_base->stRMACSys;

	if (eth_tsnes_accept_all(data)) {
		return eth_tsnes_cascade_set_group_bit(rmacs, ETH_TSNES_CF_UNICAST, 0U, true);
	}

	return eth_tsnes_cascade_set_da(rmacs, ETH_TSNES_CF_UNICAST, data->mac_addr);
}

static int eth_tsnes_group_filter_write(const struct device *dev)
{
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;
	bool all_groups = eth_tsnes_accept_all(data) || (data->mcast_overflow > 0U);

	return eth_tsnes_cascade_set_group_bit(&cfg->tsnes_base->stRMACSys, ETH_TSNES_CF_ALL_GROUPS,
					       ETH_TSNES_FBFV_DA_GROUP, all_groups);
}

static int eth_tsnes_mcast_filter_init(const struct device *dev)
{
	static const uint8_t broadcast[] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
	static const uint8_t link_local[] = {0x01, 0x80, 0xc2, 0x00, 0x00, 0x0e};
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;
	volatile eth_tsnes_rmacs_reg_t *rmacs = &cfg->tsnes_base->stRMACSys;
	int ret;

	ret = eth_tsnes_unicast_filter_write(dev);
	if (ret == 0) {
		ret = eth_tsnes_group_filter_write(dev);
	}
	if (ret == 0) {
		ret = eth_tsnes_cascade_set_da(rmacs, ETH_TSNES_CF_BROADCAST, broadcast);
	}
	if (ret == 0) {
		ret = eth_tsnes_cascade_set_da(rmacs, ETH_TSNES_CF_LINK_LOCAL, link_local);
	}

	for (uint32_t i = 0U; (ret == 0) && (i < ARRAY_SIZE(data->mcast_groups)); i++) {
		if (data->mcast_groups[i].joined != 0U) {
			ret = eth_tsnes_cascade_set_da(rmacs, ETH_TSNES_CF_GROUP_FIRST + i,
						       data->mcast_groups[i].mac_addr);
		}
	}

	if (ret == 0) {
		rmacs->FMSCR = ETH_TSNES_FMSCR_DRE;
	}

	return ret;
}

static int eth_tsnes_mcast_group_join(const struct device *dev, const uint8_t *mac)
{
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;
	struct eth_tsnes_mcast_group *free_group = NULL;
	int ret;

	for (uint32_t i = 0U; i < ARRAY_SIZE(data->mcast_groups); i++) {
		struct eth_tsnes_mcast_group *group = &data->mcast_groups[i];

		if ((group->joined != 0U) &&
		    (memcmp(group->mac_addr, mac, ETH_TSNES_MAC_ADDR_LEN) == 0)) {
			group->joined++;
			return 0;
		}

		if ((group->joined == 0U) && (free_group == NULL)) {
			free_group = group;
		}
	}

	if (free_group == NULL) {
		data->mcast_overflow++;
		return 0;
	}

	ret = eth_tsnes_cascade_set_da(&cfg->tsnes_base->stRMACSys,
				       ETH_TSNES_CF_GROUP_FIRST + (free_group - data->mcast_groups),
				       mac);
	if (ret == 0) {
		memcpy(free_group->mac_addr, mac, ETH_TSNES_MAC_ADDR_LEN);
		free_group->joined = 1U;
	}

	return ret;
}

static int eth_tsnes_mcast_group_leave(const struct device *dev, const uint8_t *mac)
{
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;

	for (uint32_t i = 0U; i < ARRAY_SIZE(data->mcast_groups); i++) {
		struct eth_tsnes_mcast_group *group = &data->mcast_groups[i];

		if ((group->joined == 0U) ||
		    (memcmp(group->mac_addr, mac, ETH_TSNES_MAC_ADDR_LEN) != 0)) {
			continue;
		}

		group->joined--;
		if (group->joined != 0U) {
			return 0;
		}

		return eth_tsnes_cascade_write(&cfg->tsnes_base->stRMACSys,
					       ETH_TSNES_CF_GROUP_FIRST + i, 0U, 0U);
	}

	if (data->mcast_overflow > 0U) {
		data->mcast_overflow--;
	}

	return 0;
}
#endif /* CONFIG_ETH_RENESAS_RCARSOC_TSNES_MCAST_FILTER */

static int eth_tsnes_alloc_buffer_pool(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;

	data->max_frame_size = CONFIG_ETH_RENESAS_RCARSOC_TSNES_MAX_FRAME_SIZE;
	data->buf_pool_size = CONFIG_ETH_RENESAS_RCARSOC_TSNES_BUFFER_POOL_SIZE;
	data->buf_pool = cfg->buf_pool;

	memset(data->buf_pool, 0, data->buf_pool_size);
	data->buf_pool_used = 0;

	return 0;
}

static uint8_t *eth_tsnes_alloc_buffer(struct eth_tsnes_data *data, uint32_t size)
{
	uint8_t *buf = NULL;
	uint32_t aligned_size;

	if (!data->buf_pool) {
		return NULL;
	}

	aligned_size = tsnes_cache_align_size(size);

	if (data->buf_pool_used + aligned_size > data->buf_pool_size) {
		return NULL;
	}

	buf = &data->buf_pool[data->buf_pool_used];
	data->buf_pool_used += aligned_size;

	return buf;
}

static int eth_tsnes_alloc_queue_descriptors(const struct device *dev,
					     struct eth_tsnes_queue *queue, uint32_t count,
					     size_t desc_size, void *desc_ring,
					     struct eth_tsnes_buf_mgmt *buf_nodes)
{
	queue->desc_ring = desc_ring;
	queue->buf_nodes = buf_nodes;
	queue->desc_count = count;
	queue->head_idx = 0;
	queue->tail_idx = 0;

	memset(queue->desc_ring, 0, count * desc_size);
	if (buf_nodes != NULL) {
		memset(queue->buf_nodes, 0, count * sizeof(struct eth_tsnes_buf_mgmt));
	}

	return 0;
}

static int eth_tsnes_alloc_queues(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	int i, ret;

	data->num_rx_queues = cfg->num_rx_queues;
	data->num_tx_queues = cfg->num_tx_queues;

	for (i = 0; i < data->num_rx_queues; i++) {
		struct eth_tsnes_queue *queue = &data->rx_queues[i];

		ret = eth_tsnes_alloc_queue_descriptors(
			dev, queue, cfg->rx_queue_size, sizeof(struct eth_tsnes_ext_desc_with_ts),
			cfg->rx_desc_rings[i], cfg->rx_buf_nodes[i]);
		if (ret) {
			return ret;
		}

		queue->lent = &cfg->rx_lent[i * ATOMIC_BITMAP_SIZE(cfg->rx_queue_size)];
		memset(queue->lent, 0, ATOMIC_BITMAP_SIZE(cfg->rx_queue_size) * sizeof(atomic_t));
	}

	for (i = 0; i < data->num_tx_queues; i++) {
		ret = eth_tsnes_alloc_queue_descriptors(
			dev, &data->tx_queues[i], cfg->tx_queue_size,
			sizeof(struct eth_tsnes_ext_desc), cfg->tx_desc_rings[i],
			cfg->tx_buf_nodes[i]);
		if (ret) {
			return ret;
		}
	}

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	ret = eth_tsnes_alloc_queue_descriptors(dev, &data->ts_queues[0], ETH_MAX_TS_DESC_NUM + 1,
						sizeof(struct eth_tsnes_basic_desc_with_ts),
						cfg->ts_desc_rings[0], NULL);
	if (ret) {
		return ret;
	}
#endif

	return 0;
}

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
static inline bool eth_tsnes_should_capture_tx_ts(struct net_pkt *pkt)
{
	struct net_eth_hdr *hdr = NET_ETH_HDR(pkt);
	uint16_t type = net_ntohs(hdr->type);

	if (type == NET_ETH_PTYPE_VLAN) {
		type = net_ntohs(((struct net_eth_vlan_hdr *)hdr)->type);
	}

	return (type == NET_ETH_PTYPE_PTP) || net_pkt_is_tx_timestamping(pkt);
}
#endif

static int eth_tsnes_mhd_mode_setting(volatile eth_tsnes_mhd_reg_t *mhd, uint32_t mode)
{
	mhd->OCR = mode;

	if (!WAIT_FOR((mhd->OSR & (1UL << mode)) != 0, 1000, k_busy_wait(1))) {
		LOG_ERR("Failed to switch to MHD Operation Mode");
		return -ETIMEDOUT;
	}
	return 0;
}

static int eth_tsnes_wait_ram_reset(volatile eth_tsnes_axibmi_reg_t *axi)
{
	if (!WAIT_FOR(axi->RR == (ETH_TSNES_RATRR_RESET | ETH_TSNES_TATRR_RESET), 10000,
		      k_busy_wait(1))) {
		return -ETIMEDOUT;
	}
	return 0;
}

static int eth_tsnes_tx_desc_learning(volatile eth_tsnes_axibmi_reg_t *axi, uint32_t queue_idx,
				      uint32_t desc_addr)
{
	bool ok;

	axi->TATLS0 = ETH_TSNES_TATLS0_CONFIG | (queue_idx << 24);
	axi->TATLS1 = desc_addr;
	axi->TATLR = ETH_TSNES_TATLR_LEARNING;

	ok = WAIT_FOR(!(axi->TATLR & ETH_TSNES_TATLR_LEARNING), 1000, k_busy_wait(1));

	if (!ok || (axi->TATLR & ETH_TSNES_TATLR_FAILED)) {
		return -EIO;
	}
	return 0;
}

static int eth_tsnes_rx_desc_learning(volatile eth_tsnes_axibmi_reg_t *axi, uint32_t queue_idx,
				      uint32_t desc_addr)
{
	bool ok;

	axi->RATLS0 = ETH_TSNES_RATLS0_CONFIG | (queue_idx << 24);
	axi->RATLS1 = desc_addr;
	axi->RATLR = ETH_TSNES_RATLR_LEARNING;

	ok = WAIT_FOR(!(axi->RATLR & ETH_TSNES_RATLR_LEARNING), 1000, k_busy_wait(1));

	if (!ok) {
		return -EIO;
	}
	/* RATLF: RXTBL.EV of the chain is still 1, i.e. the chain is running */
	if ((axi->RATLR & ETH_TSNES_RATLR_FAILED) != 0U) {
		return -EBUSY;
	}
	return 0;
}

static int eth_tsnes_setup_tx_descriptors(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	int i, j;

	for (i = 0; i < data->num_tx_queues; i++) {
		struct eth_tsnes_queue *queue = &data->tx_queues[i];
		struct eth_tsnes_ext_desc *ring = (struct eth_tsnes_ext_desc *)queue->desc_ring;
		struct eth_tsnes_ext_desc *desc;
		uint8_t *buf;

		for (j = 0; j < queue->desc_count; j++) {
			desc = &ring[j];
			buf = eth_tsnes_alloc_buffer(data,
						     data->max_frame_size + ETH_TSNES_TX_SLACK);
			if (!buf) {
				return -ENOMEM;
			}
			desc->die_dt = ETH_DESC_FEMPTY;
			desc->info_ds = 0;
			desc->info = 0;
			desc->dptr = (uint32_t)(uintptr_t)buf;
			desc->info1[0] = 0;
			desc->info1[1] = 0;

			queue->buf_nodes[j].buf_addr = (uintptr_t)buf;
			queue->buf_nodes[j].buf_size = data->max_frame_size;
		}
		/* Link last to first */
		ring[queue->desc_count - 1].die_dt = ETH_DESC_LINK;
		ring[queue->desc_count - 1].info_ds = 0;
		ring[queue->desc_count - 1].info = 0;
		ring[queue->desc_count - 1].dptr = (uint32_t)(uintptr_t)&ring[0];
		ring[queue->desc_count - 1].info1[0] = 0;
		ring[queue->desc_count - 1].info1[1] = 0;

		barrier_dmem_fence_full();

		if (eth_tsnes_tx_desc_learning(axi, i, (uint32_t)(uintptr_t)&ring[0])) {
			LOG_ERR("TX learning failed for queue %d", i);
			return -EIO;
		}
	}
	return 0;
}

static int eth_tsnes_setup_rx_descriptors(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	int i, j;

	for (i = 0; i < data->num_rx_queues; i++) {
		struct eth_tsnes_queue *queue = &data->rx_queues[i];
		struct eth_tsnes_ext_desc_with_ts *ring =
			(struct eth_tsnes_ext_desc_with_ts *)queue->desc_ring;
		struct eth_tsnes_ext_desc_with_ts *desc;
		uint8_t *buf;

		for (j = 0; j < queue->desc_count; j++) {
			desc = &ring[j];
			buf = eth_tsnes_alloc_buffer(data,
						     data->max_frame_size + ETH_TSNES_RX_HEADROOM);
			if (!buf) {
				return -ENOMEM;
			}

			/* Drop the lines the pool memset left dirty before HW DMAs into it */
			tsnes_dcache_invalidate((uintptr_t)buf,
						data->max_frame_size + ETH_TSNES_RX_HEADROOM);

			desc->die_dt = ETH_DESC_FEMPTY | ETH_DESC_DIE;
			desc->info_ds = MIN(data->max_frame_size, 0xFFF);
			desc->info = 0;
			desc->dptr = (uint32_t)(uintptr_t)(buf + ETH_TSNES_RX_HEADROOM);
			desc->info1[0] = 0;
			desc->info1[1] = 0;
			desc->tsns = 0;
			desc->tss = 0;

			queue->buf_nodes[j].buf_addr = (uintptr_t)buf;
			queue->buf_nodes[j].buf_size = data->max_frame_size;
		}

		/* Link last to first */
		ring[queue->desc_count - 1].die_dt = ETH_DESC_LINK;
		ring[queue->desc_count - 1].info_ds = 0;
		ring[queue->desc_count - 1].info = 0;
		ring[queue->desc_count - 1].dptr = (uint32_t)(uintptr_t)&ring[0];
		ring[queue->desc_count - 1].info1[0] = 0;
		ring[queue->desc_count - 1].info1[1] = 0;
		ring[queue->desc_count - 1].tsns = 0;
		ring[queue->desc_count - 1].tss = 0;

		barrier_dmem_fence_full();

		if (eth_tsnes_rx_desc_learning(axi, i, (uint32_t)(uintptr_t)&ring[0])) {
			LOG_ERR("RX learning failed for queue %d", i);
			return -EIO;
		}
	}
	return 0;
}

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
static int eth_tsnes_setup_ts_descriptors(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	int i;

	struct eth_tsnes_queue *queue = &data->ts_queues[0];
	struct eth_tsnes_basic_desc_with_ts *ring =
		(struct eth_tsnes_basic_desc_with_ts *)queue->desc_ring;
	struct eth_tsnes_basic_desc_with_ts *desc;

	for (i = 0; i < queue->desc_count; i++) {
		desc = &ring[i];

		desc->die_dt = ETH_DESC_FEMPTY_ND | ETH_DESC_DIE;
		desc->info_ds = 0;
		desc->info = 0;
		desc->dptr = 0;
		desc->tsns = 0;
		desc->tss = 0;
	}

	/* Link last to first */
	ring[queue->desc_count - 1].die_dt = ETH_DESC_LINK;
	ring[queue->desc_count - 1].info_ds = 0;
	ring[queue->desc_count - 1].info = 0;
	ring[queue->desc_count - 1].dptr = (uint32_t)(uintptr_t)&ring[0];
	ring[queue->desc_count - 1].tsns = 0;
	ring[queue->desc_count - 1].tss = 0;

	barrier_dmem_fence_full();

	axi->stTSD[0].TSSs = ETH_TSNES_TS_DESC_CHAIN_VALID;
	axi->stTSD[0].TSAs = (uint32_t)(uintptr_t)&ring[0];

	return 0;
}
#endif

static inline uint32_t eth_tsnes_chain_mask(uint32_t num_chains)
{
	return GENMASK(num_chains - 1U, 0U);
}

static void eth_tsnes_err_irq_setup(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	uint32_t tx_chains = eth_tsnes_chain_mask(data->num_tx_queues);
	uint32_t rx_chains = eth_tsnes_chain_mask(data->num_rx_queues);
	uint32_t eie1 = ETH_TSNES_EIE1_RSEICE0 | ETH_TSNES_EIE1_RFEICE0 | ETH_TSNES_EIE1_RCEICE0;

	axi->EIS0 = ETH_TSNES_EIS0_FATAL;
	axi->stTXDCEI[0].TCEISi = tx_chains;
	axi->stRXFSEI[0].RFSEISi = rx_chains;
	axi->stRXDFEI[0].RFEISi = rx_chains;
	axi->stRXDCEI[0].RCEISi = rx_chains;

	axi->stTXDCEI[0].TCEIEi = tx_chains;
	axi->stRXFSEI[0].RFSEIEi = rx_chains;
	axi->stRXDFEI[0].RFEIEi = rx_chains;
	axi->stRXDCEI[0].RCEIEi = rx_chains;

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	axi->TSFEIS = ETH_TSNES_TS_CHAIN0;
	axi->TSCEIS = ETH_TSNES_TS_CHAIN0;
	axi->TSFEIE = ETH_TSNES_TS_CHAIN0;
	axi->TSCEIE = ETH_TSNES_TS_CHAIN0;
	eie1 |= ETH_TSNES_EIE1_TSFEICE | ETH_TSNES_EIE1_TSCEICE;
#endif

	axi->EIE0 = ETH_TSNES_EIS0_FATAL | ETH_TSNES_EIE0_TCEICE0;
	axi->EIE1 = eie1;
}

static int eth_tsnes_axibmi_init(const struct device *dev)
{
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	volatile eth_tsnes_mhd_reg_t *mhd = &cfg->tsnes_base->stMHD;
	int ret;

	/* AXIBMI Init requires MHD in CONFIG mode to perform RAM reset */
	ret = eth_tsnes_mhd_mode_setting(mhd, ETH_TSNES_MHD_DISABLE_MODE);
	if (ret) {
		return ret;
	}

	ret = eth_tsnes_mhd_mode_setting(mhd, ETH_TSNES_MHD_CONFIG_MODE);
	if (ret) {
		return ret;
	}

	/* Reset RAMs */
	axi->RR = ETH_TSNES_RATRR_RESET | ETH_TSNES_TATRR_RESET;
	ret = eth_tsnes_wait_ram_reset(axi);
	if (ret) {
		LOG_ERR("tsnes reset ram failed!, ret: %d", ret);
		return ret;
	}

	/* Configure AXIBMI */
	axi->AXIWC = ETH_TSNES_AXIWC_CONFIG;
	axi->AXIRC = ETH_TSNES_AXIRC_CONFIG;
	axi->TDPC[0] = ETH_TSNES_TDPC_CONFIG;
	axi->TFT = ETH_TSNES_TFT_CONFIG;

	ret = eth_tsnes_setup_tx_descriptors(dev);
	if (ret) {
		return ret;
	}

	ret = eth_tsnes_setup_rx_descriptors(dev);
	if (ret) {
		return ret;
	}

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	ret = eth_tsnes_setup_ts_descriptors(dev);
	if (ret) {
		return ret;
	}
#endif

	/* The common data enables would also drive tes_int_n, the error line. */
	axi->DID = ETH_TSNES_DID_ALL;
	axi->TSDIE = ETH_TSNES_TSDIE_CONFIG;

	/* RX data interrupt. TX completions are reaped by eth_tsnes_tx(), TX descriptors do
	 * not request an interrupt.
	 */
	axi->stRXDI[0].RDIEi = ETH_TSNES_RDIE0_CONFIG;

	eth_tsnes_err_irq_setup(dev);

	return 0;
}

static void eth_tsnes_mhd_init(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	volatile eth_tsnes_mhd_reg_t *mhd = &cfg->tsnes_base->stMHD;
	uint32_t i;

	/* --- MHD Initialization --- */
	mhd->TIS2 = ETH_TSNES_TIS2_ECC;
	mhd->RIS = ETH_TSNES_RIS_ECC;
	mhd->TCIS = ETH_TSNES_TCIS_ECC;
	mhd->TCIE = ETH_TSNES_TCIE_CONFIG;
	mhd->TIE2 = ETH_TSNES_TIE2_CONFIG;
	mhd->RIE = ETH_TSNES_RIE_CONFIG;

	for (i = 0; i < data->num_tx_queues; i++) {
		mhd->TMS[i] = data->max_frame_size;
	}

	for (i = 0; i < 4; i++) {
		mhd->TFS[i] = ETH_TSNES_TFS_CONFIG;
	}

	mhd->TGC1 = ETH_TSNES_TGC1_CONFIG;
	mhd->TGC2 = axi->TFT;

	mhd->TCR1 = ETH_TSNES_TCR1_CONFIG;
	mhd->TCR2 = ETH_TSNES_TCR2_CONFIG;
	mhd->TCR3 = ETH_TSNES_TCR3_CONFIG;
	mhd->TCR4 = ETH_TSNES_TCR4_CONFIG;

	mhd->RGC = ETH_TSNES_RGC_CONFIG;
	mhd->RDFCR = ETH_TSNES_RDFCR_CONFIG;
	mhd->RCFCR = ETH_TSNES_RCFCR_CONFIG;

	/* TAS/CBS config */
	mhd->TPTPC = 0;    /* FSP ETH_TSNES_GPTP_TIMER_DOMAIN is 0 */
	mhd->TTML = 0x480; /* FSP ETH_TSNES_TRANSMISSION_MIN_LATENCY */
	mhd->TTJ = 0x48;   /* FSP ETH_TSNES_TRANSMISSION_JITTER */
}

static int eth_tsnes_rmac_init(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_rmacs_reg_t *rmacs = &cfg->tsnes_base->stRMACSys;
	volatile eth_tsnes_rmac_reg_t *rmac = &rmacs->stRMAC;

	/* --- RMAC Initialization --- */
	eth_tsnes_write_mac_address(dev);

	rmac->MLBC = 0;
	rmac->MTFFC = 0;

	/* Automatic timestamp */
	rmac->MRGC = 0;

	rmac->MRFSCE = data->max_frame_size;
	rmac->MRFSCP = data->max_frame_size;

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	rmac->MTRC = 0x00020000UL | (cfg->ptp_clock_channel << 28);
#else
	rmac->MTRC = 0x03020000UL;
#endif

	rmac->MRSCE = 0x003F003FUL; /* FSP ETH_TSNES_MRSCE_CONFIG */
	rmac->MRSCP = 0x003F003FUL; /* FSP ETH_TSNES_MRSCP_CONFIG */

	/* MRAFC is writable in CONFIG mode only: accept every frame, the RX filters drop others */
	rmac->MRAFC = ETH_TSNES_MRAFC_PROMISC;

	rmac->MEIS = ETH_TSNES_MEIE_CONFIG;
	rmac->MEIE = ETH_TSNES_MEIE_CONFIG;

#if defined(CONFIG_ETH_RENESAS_RCARSOC_TSNES_CONFIG_LOOPBACK)
	eth_tsnes_set_mac_loopback(cfg, true);
#else
	eth_tsnes_set_mac_loopback(cfg, false);
#endif

	/* PHY Interface configuration (Default to SGMII/1GB for this SOC) */
	rmac->MPIC = ETH_TSNES_MPIC_CONFIG;

#if defined(CONFIG_ETH_RENESAS_RCARSOC_TSNES_MCAST_FILTER)
	return eth_tsnes_mcast_filter_init(dev);
#else
	return 0;
#endif
}

static int eth_tsnes_tx_ram_init(const struct device *dev)
{
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	volatile eth_tsnes_mhd_reg_t *mhd = &cfg->tsnes_base->stMHD;
	volatile eth_tsnes_rmacs_reg_t *rmacs = &cfg->tsnes_base->stRMACSys;
	struct eth_tsnes_ext_desc *desc_chain = cfg->init_desc_chain;
	uint8_t *dummy_buf = cfg->init_dummy_buf;
	int ret, i, j;

	if (!desc_chain || !dummy_buf) {
		return -ENOMEM;
	}

	memset(desc_chain, 0, 17 * sizeof(struct eth_tsnes_ext_desc));
	memset(dummy_buf, 0, 2048);

	ret = eth_tsnes_mhd_mode_setting(mhd, ETH_TSNES_MHD_DISABLE_MODE);
	if (ret) {
		goto cleanup;
	}

	ret = eth_tsnes_mhd_mode_setting(mhd, ETH_TSNES_MHD_CONFIG_MODE);
	if (ret) {
		goto cleanup;
	}

	/* Configure AXIBMI for dummy transmission */
	axi->AXIWC = ETH_TSNES_AXIWC_CONFIG;
	axi->AXIRC = ETH_TSNES_AXIRC_CONFIG;
	axi->TDPC[0] = ETH_TSNES_TDPC_CONFIG;
	axi->TFT = ETH_TSNES_TFT_CONFIG;

	mhd->TFS[0] = ETH_TSNES_INIT_TFS0_CONFIG; /* ETH_TSNES_INIT_TFS0_CONFIG */
	mhd->TFS[1] = 0;
	mhd->TFS[2] = 0;
	mhd->TFS[3] = 0;
	mhd->TGC1 = ETH_TSNES_TGC1_CONFIG;
	mhd->TGC2 = 0;
	mhd->TMS[0] = ETH_TSNES_INIT_TMS_CONFIG; /* ETH_TSNES_INIT_TMS_CONFIG */

	rmacs->stRMAC.MCC &= ~0x00000002UL; /* Clear TXE mask */

	/* Setup descriptors */
	struct eth_tsnes_ext_desc *desc = desc_chain;

	for (i = 0; i < 2; i++) {
		desc->die_dt = ETH_DESC_FSTART;
		desc->info_ds = (2048 & 0xFFF);
		desc->info = 0;
		desc->dptr = (uint32_t)(uintptr_t)dummy_buf;
		desc->info1[0] = ETH_TSNES_INIT_FRAME_LENGTH;
		desc->info1[1] = 0;
		desc++;

		for (j = 0; j < 6; j++) {
			desc->die_dt = ETH_DESC_FMID;
			desc->info_ds = (2048 & 0xFFF);
			desc->info = 0;
			desc->dptr = (uint32_t)(uintptr_t)dummy_buf;
			desc->info1[0] = ETH_TSNES_INIT_FRAME_LENGTH;
			desc->info1[1] = 0;
			desc++;
		}

		desc->die_dt = ETH_DESC_FEND;
		desc->info_ds = (2048 & 0xFFF);
		desc->info = 0;
		desc->dptr = (uint32_t)(uintptr_t)dummy_buf;
		desc->info1[0] = ETH_TSNES_INIT_FRAME_LENGTH;
		desc->info1[1] = 0;
		desc++;
	}

	/* EOS descriptor */
	desc->die_dt = ETH_DESC_EOS | ETH_DESC_DIE;
	desc->info_ds = 0;
	desc->info = 0;
	desc->dptr = (uint32_t)(uintptr_t)desc_chain;
	desc->info1[0] = 0;
	desc->info1[1] = 0;

	tsnes_dcache_flush((uintptr_t)dummy_buf, 2048);
	barrier_dmem_fence_full();

	ret = eth_tsnes_tx_desc_learning(axi, 0, (uint32_t)(uintptr_t)desc_chain);
	if (ret) {
		goto cleanup;
	}

	ret = eth_tsnes_mhd_mode_setting(mhd, ETH_TSNES_MHD_DISABLE_MODE);
	if (ret) {

		goto cleanup;
	}

	ret = eth_tsnes_mhd_mode_setting(mhd, ETH_TSNES_MHD_OPERATION_MODE);
	if (ret) {
		goto cleanup;
	}

	/* Trigger transmission */
	axi->TRCR[0] = 1; /* ETH_TSNES_TRCR0_TRANSMIT_ENABLE */

	if (!WAIT_FOR(axi->stTXDI[0].TDISi & 1, 10000, k_busy_wait(1))) {
		ret = -ETIMEDOUT;
		LOG_ERR("failed to Trigger transmission, axi->stTXDI[0].TDISi: %d",
			axi->stTXDI[0].TDISi);
		goto cleanup;
	}

	axi->stTXDI[0].TDISi = 1; /* Clear interrupt */

	/* Software Reset MHD */
	ret = eth_tsnes_mhd_mode_setting(mhd, ETH_TSNES_MHD_DISABLE_MODE);
	if (ret) {
		goto cleanup;
	}

	mhd->SWR = 1; /* ETH_TSNES_SOFTWARE_RESET_ENABLE */

	if (!WAIT_FOR(mhd->GIS & ETH_TSNES_GIS_SWRCF_MASK, 1000, k_busy_wait(1))) {
		ret = -ETIMEDOUT;
		goto cleanup;
	}

	mhd->GIS = ETH_TSNES_GIS_SWRCF_MASK; /* Clear flag */

	LOG_INF("RAM init successful");

	return 0;

cleanup:
	return ret;
}

static int eth_tsnes_hw_init_tsnes(const struct device *dev)
{
	int ret;

	/* Prime TX RAM to prevent issues on 16KB frames */
	ret = eth_tsnes_tx_ram_init(dev);
	if (ret) {
		LOG_ERR("Tx RAM init failed, ret: %d", ret);
		return ret;
	}

	ret = eth_tsnes_axibmi_init(dev);
	if (ret) {
		LOG_ERR("failed to init AXIBMI");
		return ret;
	}

	eth_tsnes_mhd_init(dev);

	ret = eth_tsnes_rmac_init(dev);
	if (ret) {
		LOG_ERR("failed to init RMAC");
		return ret;
	}

	LOG_INF("TSNES hardware modules initialized");
	return 0;
}

/*
 * HW turns the LINK at the end of a ring into LEMPTY when it passes it. The CPU
 * may only write it back once it is LEMPTY (AXIBMI §5.3.1 note).
 */
static inline void eth_tsnes_link_restore(volatile uint8_t *die_dt)
{
	if ((*die_dt & ETH_DESC_DT_MASK) == ETH_DESC_LEMPTY) {
		*die_dt = ETH_DESC_LINK;
	}
}

/* Free the TX slots hardware has sent. Called with data->lock held. */
static void eth_tsnes_tx_reap(struct eth_tsnes_queue *queue)
{
	struct eth_tsnes_ext_desc *ring = (struct eth_tsnes_ext_desc *)queue->desc_ring;

	while (queue->head_idx != queue->tail_idx) {
		uint8_t dt = ring[queue->head_idx].die_dt & ETH_DESC_DT_MASK;

		if (dt != ETH_DESC_FEMPTY && dt != ETH_DESC_FEMPTY_ND) {
			break;
		}

		queue->head_idx = (queue->head_idx + 1) % (queue->desc_count - 1);
	}

	eth_tsnes_link_restore(&ring[queue->desc_count - 1].die_dt);
}

static void eth_tsnes_process_rx_full(const struct device *dev, uint32_t rxfull_stat)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	uint32_t i;

	for (i = 0; i < data->num_rx_queues; i++) {
		if (!ETH_TSN_GET_RX_FULL_INT_STAT(i, rxfull_stat, 0)) {
			continue;
		}

		data->rx_queues[i].stats.rx_errors++;
		data->rx_queues[i].rxfull_pending = true;
		LOG_DBG("RX queue %u descriptor ring reported full (RFEISi); "
			"will restore once drained",
			i);
	}

	/* Clear the RX descriptor full interrupt status bits just handled */
	axi->stRXDFEI[0].RFEISi = rxfull_stat;
}

/*
 * A full RX chain stops on the oldest slot the CPU still holds, which is the
 * one at head_idx: it can restart there once that slot is armed again.
 */
static bool eth_tsnes_rx_head_armed(struct eth_tsnes_queue *queue)
{
	struct eth_tsnes_ext_desc_with_ts *desc =
		&((struct eth_tsnes_ext_desc_with_ts *)queue->desc_ring)[queue->head_idx];
	if (atomic_test_bit(queue->lent, queue->head_idx)) {
		return false;
	}

	return (desc->die_dt & ETH_DESC_DT_MASK) == ETH_DESC_FEMPTY;
}

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
static void eth_tsnes_process_tx_ts_read(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_queue *queue = &data->ts_queues[0];
	struct eth_tsnes_basic_desc_with_ts *ring = queue->desc_ring;
	k_spinlock_key_t key;

	for (uint32_t i = 0; i < queue->desc_count - 1; i++) {
		struct eth_tsnes_basic_desc_with_ts *desc = &ring[queue->head_idx];
		struct net_pkt *pkt;

		if ((desc->die_dt & ETH_DESC_DT_MASK) != ETH_DESC_FSINGLE) {
			break;
		}

		barrier_dmem_fence_full();

		key = k_spin_lock(&data->lock);
		pkt = cfg->ts_pkt_nodes[0][desc->info].pkt;
		cfg->ts_pkt_nodes[0][desc->info].pkt = NULL;
		k_spin_unlock(&data->lock, key);

		if (pkt != NULL) {
			pkt->timestamp.nanosecond = desc->tsns;
			pkt->timestamp.second = desc->tss;

			net_if_add_tx_timestamp(pkt);
			net_pkt_unref(pkt);
		}

		desc->info_ds = 0;
		desc->info = 0;
		desc->dptr = 0;
		desc->tsns = 0;
		desc->tss = 0;
		barrier_dmem_fence_full();
		desc->die_dt = ETH_DESC_FEMPTY_ND | ETH_DESC_DIE;

		queue->head_idx = (queue->head_idx + 1) % (queue->desc_count - 1);
	}

	eth_tsnes_link_restore(&ring[queue->desc_count - 1].die_dt);
}
#endif

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
static void eth_tsnes_process_work_handler(struct k_work *work)
{
	struct eth_tsnes_data *data = CONTAINER_OF(work, struct eth_tsnes_data, process_work);
	const struct eth_tsnes_config *cfg = data->dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	struct eth_tsnes_queue *queue = &data->ts_queues[0];
	struct eth_tsnes_basic_desc_with_ts *ring = queue->desc_ring;

	eth_tsnes_process_tx_ts_read(data->dev);

	if (atomic_cas(&data->ts_restart, 1, 0)) {
		/* A chain full by now stopped at head_idx. TSEV is 0, so TSAs can be written. */
		axi->stTSD[0].TSAs = (uint32_t)(uintptr_t)&ring[queue->head_idx];
		axi->stTSD[0].TSSs = ETH_TSNES_TS_DESC_CHAIN_VALID;
	}
}
#endif

static void eth_tsnes_isr(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	uint32_t rxi_stat = axi->stRXDI[0].RDISi;
	uint32_t tsi_stat = axi->TSDIS;

	if (rxi_stat != 0U) {
		/* Mask and ack; the RX thread unmasks once the rings are drained. */
		axi->stRXDI[0].RDIDi = rxi_stat;
		axi->stRXDI[0].RDISi = rxi_stat;
		k_sem_give(&data->rx_sem);
	}

	if (tsi_stat != 0U) {
		axi->TSDIS = tsi_stat;
#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
		k_work_submit(&data->process_work);
#endif
	}
}

static void eth_tsnes_err_isr(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	volatile eth_tsnes_mhd_reg_t *mhd = &cfg->tsnes_base->stMHD;
	volatile eth_tsnes_rmac_reg_t *rmac = &cfg->tsnes_base->stRMACSys.stRMAC;
	uint32_t fatal = axi->EIS0 & ETH_TSNES_EIS0_FATAL;
	uint32_t tce = axi->stTXDCEI[0].TCEISi;
	uint32_t rfse = axi->stRXFSEI[0].RFSEISi;
	uint32_t rfe = axi->stRXDFEI[0].RFEISi & axi->stRXDFEI[0].RFEIEi;
	uint32_t rce = axi->stRXDCEI[0].RCEISi;
	uint32_t tis2 = mhd->TIS2 & ETH_TSNES_TIS2_ECC;
	uint32_t ris = mhd->RIS & ETH_TSNES_RIS_ECC;
	uint32_t tcis = mhd->TCIS & ETH_TSNES_TCIS_ECC;
	uint32_t meis = rmac->MEIS & ETH_TSNES_MEIE_CONFIG;

	/* The line stays asserted until the RX thread clears RFEISi */
	if (rfe != 0U) {
		axi->stRXDFEI[0].RFEIDi = rfe;
		atomic_set(&data->rxfull_irq_masked, 1);
		k_sem_give(&data->rx_sem);
	}

	axi->EIS0 = fatal;
	axi->stTXDCEI[0].TCEISi = tce;
	axi->stRXFSEI[0].RFSEISi = rfse;
	axi->stRXDCEI[0].RCEISi = rce;
	mhd->TIS2 = tis2;
	mhd->RIS = ris;
	mhd->TCIS = tcis;
	rmac->MEIS = meis;

	data->hw_rx_errors += POPCOUNT(rfse) + POPCOUNT(rce) + POPCOUNT(ris);
	data->hw_tx_errors +=
		POPCOUNT(fatal) + POPCOUNT(tce) + POPCOUNT(tis2) + POPCOUNT(tcis) + POPCOUNT(meis);

	if ((fatal | tce | rfse | rce | tis2 | ris | tcis | meis) != 0U) {
		LOG_ERR_RATELIMIT("error: EIS0 0x%x TCEIS 0x%x RFSEIS 0x%x RCEIS 0x%x TIS2 0x%x "
				  "RIS 0x%x TCIS 0x%x MEIS 0x%x",
				  fatal, tce, rfse, rce, tis2, ris, tcis, meis);
	}

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	uint32_t tsf = axi->TSFEIS;
	uint32_t tsc = axi->TSCEIS;

	axi->TSFEIS = tsf;
	axi->TSCEIS = tsc;
	data->hw_tx_errors += POPCOUNT(tsf) + POPCOUNT(tsc);

	if (tsc != 0U) {
		LOG_ERR_RATELIMIT("TS descriptor configuration error: 0x%x", tsc);
	}

	if (tsf != 0U) {
		LOG_WRN_RATELIMIT("TS descriptor ring full, restarting");
		atomic_set(&data->ts_restart, 1);
		k_work_submit(&data->process_work);
	}
#endif
}

static int eth_tsnes_process_rx_descriptor(const struct device *dev, struct eth_tsnes_queue *queue,
					   uint32_t desc_idx)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_ext_desc_with_ts *ring =
		(struct eth_tsnes_ext_desc_with_ts *)queue->desc_ring;
	struct eth_tsnes_ext_desc_with_ts *desc = &ring[desc_idx];
	struct eth_tsnes_rx_buf_meta *meta;
	struct net_pkt *pkt;
	struct net_buf *buf;
	uint16_t info_ds;
	uint16_t pkt_len;

	/* Still lent to the stack: HW cannot have refilled it either. */
	if (atomic_test_bit(queue->lent, desc_idx)) {
		return -EAGAIN;
	}

	if ((desc->die_dt & ETH_DESC_DT_MASK) != ETH_DESC_FSINGLE) {
		return -EAGAIN; /* Hardware still owns it */
	}

	/* The rest of the descriptor and the frame data are valid only after DT. */
	barrier_dmem_fence_full();
	info_ds = desc->info_ds;
	pkt_len = info_ds & 0xFFF;

	if (info_ds & ETH_DESC_RX_EI) {
		queue->stats.rx_errors++;
		LOG_DBG("RX desc %u: hardware reported error, info_ds=0x%x", desc_idx, info_ds);
		goto drop;
	}

	if (pkt_len < ETH_HEADER_SIZE || pkt_len > data->max_frame_size) {
		queue->stats.rx_errors++;
		LOG_DBG("RX desc %u: invalid length %u, max %u", desc_idx, pkt_len,
			data->max_frame_size);
		goto drop;
	}

	tsnes_dcache_invalidate((uintptr_t)desc->dptr, tsnes_cache_align_size(pkt_len));

	LOG_DBG("RX desc %u: len=%u", desc_idx, pkt_len);
	LOG_HEXDUMP_DBG((uint8_t *)(uintptr_t)desc->dptr, pkt_len, "RX packet data");

	pkt = net_pkt_rx_alloc_on_iface(data->iface, K_NO_WAIT);
	if (!pkt) {
		queue->stats.rx_dropped++;
		LOG_DBG("RX desc %u: net_pkt alloc failed, len %u", desc_idx, pkt_len);
		goto drop;
	}

	buf = net_buf_alloc_with_data(cfg->rx_buf_pool, (void *)(uintptr_t)desc->dptr, pkt_len,
				      K_NO_WAIT);
	if (!buf) {
		net_pkt_unref(pkt);
		queue->stats.rx_dropped++;
		LOG_DBG("RX desc %u: net_buf alloc failed, len %u", desc_idx, pkt_len);
		goto drop;
	}

	meta = &cfg->rx_buf_meta[net_buf_id(buf)];
	meta->queue = queue;
	meta->desc_idx = desc_idx;
	/* Mark before handing over: the stack may free the buffer right away. */
	atomic_set_bit(queue->lent, desc_idx);

	net_pkt_append_buffer(pkt, buf);

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	pkt->timestamp.nanosecond = desc->tsns;
	pkt->timestamp.second = desc->tss;
	net_pkt_set_rx_timestamping(pkt, true);
#endif

	if (net_recv_data(data->iface, pkt) < 0) {
		queue->stats.rx_dropped++;
		/* Frees the buffer, which re-arms the slot. */
		net_pkt_unref(pkt);
	}

	return 0;

drop:
	eth_tsnes_rx_desc_arm(queue, desc_idx);

	return -EIO;
}

static void eth_tsnes_rx_thread(void *arg1, void *arg2, void *arg3)
{
	const struct device *dev = (const struct device *)arg1;
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
	bool rxfull_pending = false;
	uint32_t rxfull_stat;
	uint32_t q_idx;
	int res;
	int i;

	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (1) {
		/* Given by the ISR and when the lent slot at head_idx comes back. A
		 * full chain is retried every 1 ms until it restarts.
		 */
		(void)k_sem_take(&data->rx_sem, rxfull_pending ? K_MSEC(1) : K_FOREVER);

		rxfull_pending = false;

		for (q_idx = 0; q_idx < data->num_rx_queues; q_idx++) {
			struct eth_tsnes_queue *queue = &data->rx_queues[q_idx];
			struct eth_tsnes_ext_desc_with_ts *ring =
				(struct eth_tsnes_ext_desc_with_ts *)queue->desc_ring;

			for (i = 0; i < queue->desc_count; i++) {
				res = eth_tsnes_process_rx_descriptor(dev, queue, queue->head_idx);
				if (res == -EAGAIN) {
					break;
				}

				queue->head_idx = (queue->head_idx + 1) % (queue->desc_count - 1);
			}

			eth_tsnes_link_restore(&ring[queue->desc_count - 1].die_dt);

			/* Read only after the drain: a chain full by now stopped at head_idx. */
			rxfull_stat = axi->stRXDFEI[0].RFEISi;
			rxfull_stat = ETH_TSN_GET_RX_FULL_INT_STAT(q_idx, rxfull_stat, 0);
			if (rxfull_stat != 0U) {
				eth_tsnes_process_rx_full(dev, rxfull_stat);
			}

			if (queue->rxfull_pending && eth_tsnes_rx_head_armed(queue)) {
				res = eth_tsnes_rx_desc_learning(
					axi, q_idx, (uint32_t)(uintptr_t)&ring[queue->head_idx]);
				if (res == 0) {
					queue->rxfull_pending = false;
					LOG_DBG("RX queue %u restarted", q_idx);
				} else if (res == -EBUSY) {
					/* Chain is running again: nothing to restart */
					queue->rxfull_pending = false;
				} else {
					LOG_ERR("RX queue %u restore (address table learning) "
						"failed, will retry",
						q_idx);
				}
			}

			rxfull_pending = rxfull_pending || queue->rxfull_pending;
		}

		/* Only after the RFEISi read: a chain full since then raises the line again */
		if (atomic_cas(&data->rxfull_irq_masked, 1, 0)) {
			axi->stRXDFEI[0].RFEIEi = eth_tsnes_chain_mask(data->num_rx_queues);
		}

		/* Unmask only now: frames that landed while masked have latched RDISi,
		 * so the interrupt fires again straight away.
		 */
		axi->stRXDI[0].RDIEi = ETH_TSNES_RDIE0_CONFIG;
	}
}

/*
 * Where to start the frame in its TX buffer: memcpy() is fastest when source
 * and destination have the same word offset, so match the fragment carrying
 * most of the frame. DPTR is a byte address.
 */
static size_t eth_tsnes_tx_copy_offset(struct net_pkt *pkt)
{
	struct net_buf *big = pkt->frags;
	size_t big_at = 0;
	size_t at = 0;

	if (big == NULL) {
		return 0;
	}

	for (struct net_buf *frag = pkt->frags; frag != NULL; frag = frag->frags) {
		if (frag->len > big->len) {
			big = frag;
			big_at = at;
		}
		at += frag->len;
	}

	return ((uintptr_t)big->data - big_at) & ETH_TSNES_TX_SLACK;
}

static int eth_tsnes_tx(const struct device *dev, struct net_pkt *pkt)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	/* TX chain q has priority q (TDPC), so the highest traffic class goes first. */
	uint32_t queue_idx =
		MIN((uint32_t)net_tx_priority2tc(net_pkt_priority(pkt)), data->num_tx_queues - 1U);
	struct eth_tsnes_queue *tx_queue = &data->tx_queues[queue_idx];
	struct eth_tsnes_ext_desc *ring = (struct eth_tsnes_ext_desc *)tx_queue->desc_ring;
	struct eth_tsnes_ext_desc *desc;
	size_t pkt_len = net_pkt_get_len(pkt);
	uint8_t die_dt = ETH_DESC_FSINGLE;
	uint16_t info_ds = pkt_len & 0xFFF;
	uint8_t info = 0;
	uint8_t *buf;
	size_t off;
	uint32_t desc_idx;
	uint32_t next_tail_idx;
	k_spinlock_key_t key;
	volatile eth_tsnes_axibmi_reg_t *axi = &cfg->tsnes_base->stAXIBMI;
#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	bool is_ptp_tx = eth_tsnes_should_capture_tx_ts(pkt);
#endif

	if (!data->is_started) {
		LOG_ERR("data->is_started");
		return -ENETDOWN;
	}
	if (pkt_len > data->max_frame_size || pkt_len < ETH_HEADER_SIZE) {
		LOG_ERR("pkt_len > data->max_frame_size || pkt_len < ETH_HEADER_SIZE");
		return -EMSGSIZE;
	}
	if (pkt_len > 0xFFF) {
		/* info_ds is a 12-bit field; this driver sends every frame as a single
		 * ETH_DESC_FSINGLE descriptor, so frames above this size cannot be
		 * represented without fragmentation, which is not implemented.
		 */
		LOG_ERR("pkt_len %u exceeds single-descriptor limit (4095)", pkt_len);
		return -EMSGSIZE;
	}

	off = eth_tsnes_tx_copy_offset(pkt);

	key = k_spin_lock(&data->lock);

	eth_tsnes_tx_reap(tx_queue);

	next_tail_idx = (tx_queue->tail_idx + 1) % (tx_queue->desc_count - 1);

	if (next_tail_idx == tx_queue->head_idx) {
		k_spin_unlock(&data->lock, key);
		LOG_DBG("TX queue full");
		return -ENOBUFS;
	}

	desc_idx = tx_queue->tail_idx;
	desc = &ring[desc_idx];
	buf = (uint8_t *)tx_queue->buf_nodes[desc_idx].buf_addr + off;

	if (!buf) {
		k_spin_unlock(&data->lock, key);
		LOG_DBG("buffer null");
		return -ENOBUFS;
	}

	if (net_pkt_read(pkt, buf, pkt_len)) {
		k_spin_unlock(&data->lock, key);
		LOG_ERR("packet read failed");
		return -EIO;
	}

	tsnes_dcache_flush((uintptr_t)buf, pkt_len);

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	if (is_ptp_tx) {
		struct eth_tsnes_ts_pkt_mgmt *ts_node = &cfg->ts_pkt_nodes[0][data->unique_index];

		/* No timestamp came back for this TSUN one full TSUN wrap ago. */
		if (ts_node->pkt != NULL) {
			LOG_WRN("TX timestamp %u lost", data->unique_index);
			net_pkt_unref(ts_node->pkt);
		}

		ts_node->pkt = net_pkt_ref(pkt);
		info_ds |= ETH_DESC_TX_CAPTURE;
		info = data->unique_index;
		die_dt |= cfg->ptp_clock_channel & 0x1U;
		data->unique_index = (data->unique_index + 1) % ETH_MAX_TS_DESC_NUM;
	}
#endif

	desc->info = info;
	desc->info_ds = info_ds;
	desc->dptr = (uint32_t)(uintptr_t)buf;
	desc->info1[0] = pkt_len; /* Tx Frame Length (TFL) */
	desc->info1[1] = 0;
	barrier_dmem_fence_full();

	/* Hand over to HW: DT=0 would be a descriptor configuration error */
	desc->die_dt = die_dt;
	barrier_dmem_fence_full();

	/* TSRt is write-1-to-set */
	axi->TRCR[queue_idx / 32U] = BIT(queue_idx % 32U);

	/* Packet/byte counters are updated by the Ethernet L2 (ethernet.c). */
	tx_queue->tail_idx = next_tail_idx;

	k_spin_unlock(&data->lock, key);

	return 0;
}

static void eth_tsnes_iface_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;

	data->iface = iface;
	net_if_set_link_addr(iface, (uint8_t *)cfg->mac_addr, ETH_TSNES_MAC_ADDR_LEN,
			     NET_LINK_ETHERNET);
	ethernet_init(iface);

	net_if_carrier_off(iface);
#if defined(CONFIG_ETH_RENESAS_RCARSOC_TSNES_CONFIG_LOOPBACK)
	net_eth_carrier_on(iface);
#endif
}

static enum ethernet_hw_caps eth_tsnes_caps(const struct device *dev, struct net_if *iface)
{
	const struct eth_tsnes_config *cfg = dev->config;

	ARG_UNUSED(iface);

	return ((cfg->num_tx_queues > 1U) ? (ETHERNET_PRIORITY_QUEUES | ETHERNET_QAV) : 0) |
	       ETHERNET_LINK_10BASE | ETHERNET_LINK_100BASE | ETHERNET_LINK_1000BASE |
#if defined(CONFIG_NET_PROMISCUOUS_MODE)
	       ETHERNET_PROMISC_MODE |
#endif
#if defined(CONFIG_NET_VLAN)
	       ETHERNET_HW_VLAN |
#endif
#if defined(CONFIG_NET_LLDP)
	       ETHERNET_LLDP |
#endif
#if defined(CONFIG_ETH_RENESAS_RCARSOC_TSNES_MCAST_FILTER)
	       ETHERNET_HW_FILTERING |
#endif
	       ETHERNET_LINK_2500BASE;
}

static uint32_t eth_tsnes_cbs_civ(uint32_t clk_hz, uint32_t idle_slope)
{
	return (uint32_t)(((uint64_t)idle_slope << ETH_TSNES_CBS_CIV_FRAC_BITS) / (8ULL * clk_hz));
}

static uint32_t eth_tsnes_cbs_idle_slope(uint32_t clk_hz, uint32_t civ)
{
	return (uint32_t)(((uint64_t)civ * 8U * clk_hz) >> ETH_TSNES_CBS_CIV_FRAC_BITS);
}

/* hiCredit, with every queue sending maximum size frames */
static uint32_t eth_tsnes_cbs_cul(const struct device *dev, uint32_t queue, uint32_t civ)
{
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;
	uint32_t higher = data->num_tx_queues - 1U - queue;
	uint32_t frames = MAX(higher + ((queue > 0U) ? 1U : 0U), 1U);
	uint64_t bits =
		(uint64_t)frames * (data->max_frame_size + ETH_TSNES_CBS_FRAME_OVERHEAD) * 8U;
	uint64_t cycles = bits * cfg->cbs_clk_hz / ETH_TSNES_CBS_PORT_RATE_BPS +
			  ETH_TSNES_CBS_REQUEST_DELAY_CYC;
	uint64_t cul = (cycles * civ) >> ETH_TSNES_CBS_CIV_FRAC_BITS;

	return (uint32_t)CLAMP(cul, 1U, ETH_TSNES_CBS_CUL_MAX);
}

/* Whether the idle slopes of the queues in mask plus extra stay within the CBS limit */
static bool eth_tsnes_cbs_total_ok(const struct eth_tsnes_data *data, uint32_t mask, uint64_t extra)
{
	uint64_t total = extra;

	for (uint32_t q = 0U; q < data->num_tx_queues; q++) {
		if ((mask & BIT(q)) != 0U) {
			total += data->qav_idle_slope[q];
		}
	}

	return total * 100U <= ETH_TSNES_CBS_PORT_RATE_BPS * ETH_TSNES_CBS_MAX_BW_PERCENT;
}

static int eth_tsnes_set_qav(const struct device *dev, const struct ethernet_qav_param *param)
{
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;
	volatile eth_tsnes_mhd_reg_t *mhd = &cfg->tsnes_base->stMHD;
	uint32_t q = (uint32_t)param->queue_id;
	uint32_t others;
	uint64_t idle_slope;
	uint32_t civ;

	if ((param->queue_id < 0) || (q >= data->num_tx_queues)) {
		return -EINVAL;
	}

	others = mhd->CACC & ~BIT(q);

	switch (param->type) {
	case ETHERNET_QAV_PARAM_TYPE_STATUS:
		/* An increment of 0 would stop the queue. */
		if (param->enabled && (data->qav_idle_slope[q] == 0U)) {
			return -EINVAL;
		}

		if (param->enabled &&
		    !eth_tsnes_cbs_total_ok(data, others, data->qav_idle_slope[q])) {
			return -EINVAL;
		}

		if (param->enabled) {
			mhd->CACC |= BIT(q);
		} else {
			mhd->CACC &= ~BIT(q);
		}
		break;
	case ETHERNET_QAV_PARAM_TYPE_DELTA_BANDWIDTH:
	case ETHERNET_QAV_PARAM_TYPE_IDLE_SLOPE:
		idle_slope = (param->type == ETHERNET_QAV_PARAM_TYPE_IDLE_SLOPE)
				     ? param->idle_slope
				     : ETH_TSNES_CBS_PORT_RATE_BPS * param->delta_bandwidth / 100U;
		if (idle_slope > ETH_TSNES_CBS_PORT_RATE_BPS) {
			return -EINVAL;
		}

		if (((mhd->CACC & BIT(q)) != 0U) &&
		    !eth_tsnes_cbs_total_ok(data, others, idle_slope)) {
			return -EINVAL;
		}

		civ = eth_tsnes_cbs_civ(cfg->cbs_clk_hz, (uint32_t)idle_slope);
		if ((civ == 0U) && ((idle_slope != 0U) || ((mhd->CACC & BIT(q)) != 0U))) {
			return -EINVAL;
		}

		mhd->CAIV[q] = civ;
		mhd->CAUL[q] = eth_tsnes_cbs_cul(dev, q, civ);
		data->qav_idle_slope[q] = (uint32_t)idle_slope;
		break;
	default:
		return -ENOTSUP;
	}

	mhd->CCS = BIT(q);

	return 0;
}

static int eth_tsnes_get_qav(const struct device *dev, struct ethernet_qav_param *param)
{
	const struct eth_tsnes_config *cfg = dev->config;
	struct eth_tsnes_data *data = dev->data;
	volatile eth_tsnes_mhd_reg_t *mhd = &cfg->tsnes_base->stMHD;
	uint32_t q = (uint32_t)param->queue_id;

	if ((param->queue_id < 0) || (q >= data->num_tx_queues)) {
		return -EINVAL;
	}

	switch (param->type) {
	case ETHERNET_QAV_PARAM_TYPE_STATUS:
		param->enabled = (mhd->CACC & BIT(q)) != 0U;
		return 0;
	case ETHERNET_QAV_PARAM_TYPE_IDLE_SLOPE:
		param->idle_slope = data->qav_idle_slope[q];
		return 0;
	case ETHERNET_QAV_PARAM_TYPE_DELTA_BANDWIDTH:
		param->delta_bandwidth = (unsigned int)((uint64_t)data->qav_idle_slope[q] * 100U /
							ETH_TSNES_CBS_PORT_RATE_BPS);
		return 0;
	case ETHERNET_QAV_PARAM_TYPE_OPER_IDLE_SLOPE:
		param->oper_idle_slope = eth_tsnes_cbs_idle_slope(
			cfg->cbs_clk_hz, mhd->COIV[q] & ETH_TSNES_CBS_CIV_MAX);
		return 0;
	case ETHERNET_QAV_PARAM_TYPE_TRAFFIC_CLASS:
		param->traffic_class = q;
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int eth_tsnes_set_config(const struct device *dev, struct net_if *iface,
				enum ethernet_config_type type,
				const struct ethernet_config *config)
{
	struct eth_tsnes_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->config_lock, K_FOREVER);

	ARG_UNUSED(iface);

	switch (type) {
	case ETHERNET_CONFIG_TYPE_MAC_ADDRESS:
		/* MRMAC0/1 are writable in CONFIG mode only, the L2 filters on the new address */
		memcpy(data->mac_addr, config->mac_address.addr, sizeof(data->mac_addr));
#if defined(CONFIG_ETH_RENESAS_RCARSOC_TSNES_MCAST_FILTER)
		ret = eth_tsnes_unicast_filter_write(dev);
#else
		ret = 0;
#endif
		break;
	case ETHERNET_CONFIG_TYPE_PROMISC_MODE:
		if (data->promisc_mode == config->promisc_mode) {
			ret = -EALREADY;
			break;
		}

		data->promisc_mode = config->promisc_mode;
#if defined(CONFIG_ETH_RENESAS_RCARSOC_TSNES_MCAST_FILTER)
		ret = eth_tsnes_unicast_filter_write(dev);
		if (ret == 0) {
			ret = eth_tsnes_group_filter_write(dev);
		}
#else
		ret = 0;
#endif
		break;
	case ETHERNET_CONFIG_TYPE_QAV_PARAM:
		ret = eth_tsnes_set_qav(dev, &config->qav_param);
		break;
#if defined(CONFIG_ETH_RENESAS_RCARSOC_TSNES_MCAST_FILTER)
	case ETHERNET_CONFIG_TYPE_FILTER:
		if ((config->filter.type != ETHERNET_FILTER_TYPE_DST_MAC_ADDRESS) ||
		    !net_eth_is_addr_multicast(
			    (struct net_eth_addr *)&config->filter.mac_address)) {
			ret = -ENOTSUP;
			break;
		}

		ret = config->filter.set
			      ? eth_tsnes_mcast_group_join(dev, config->filter.mac_address.addr)
			      : eth_tsnes_mcast_group_leave(dev, config->filter.mac_address.addr);
		if (ret == 0) {
			ret = eth_tsnes_group_filter_write(dev);
		}
		break;
#endif
	default:
		ret = -ENOTSUP;
		break;
	}

	k_mutex_unlock(&data->config_lock);

	return ret;
}

static int eth_tsnes_get_config(const struct device *dev, struct net_if *iface,
				enum ethernet_config_type type, struct ethernet_config *config)
{
	struct eth_tsnes_data *data = dev->data;

	ARG_UNUSED(iface);

	switch (type) {
	case ETHERNET_CONFIG_TYPE_PROMISC_MODE:
		config->promisc_mode = data->promisc_mode;
		return 0;
	case ETHERNET_CONFIG_TYPE_PRIORITY_QUEUES_NUM:
		config->priority_queues_num = (int)data->num_tx_queues;
		return 0;
	case ETHERNET_CONFIG_TYPE_QAV_PARAM:
		return eth_tsnes_get_qav(dev, &config->qav_param);
	default:
		return -ENOTSUP;
	}
}

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
/*
 * The Ethernet L2 counts packets and bytes in data->stats and fetches it twice
 * per frame with ETHERNET_STATS_TYPE_COMMON, so that path only returns it. The
 * driver's error counters are folded in when more is asked for ("net stats").
 * The L2 also counts its own drops in errors.rx, so only the driver errors
 * since the last call are added to it.
 */
static struct net_stats_eth *eth_tsnes_get_stats_type(const struct device *dev,
						      struct net_if *iface, uint32_t type)
{
	struct eth_tsnes_data *data = dev->data;
	uint32_t errors = data->hw_rx_errors;
	uint32_t tx_errors = data->hw_tx_errors;
	uint32_t no_buffer = 0U;

	ARG_UNUSED(iface);

	if ((type & ~ETHERNET_STATS_TYPE_COMMON) == 0U) {
		return &data->stats;
	}

	for (uint32_t i = 0; i < data->num_rx_queues; i++) {
		errors += data->rx_queues[i].stats.rx_errors;
		no_buffer += data->rx_queues[i].stats.rx_dropped;
	}

	data->stats.errors.rx += errors - data->rx_errors_reported;
	data->rx_errors_reported = errors;
	data->stats.errors.tx += tx_errors - data->tx_errors_reported;
	data->tx_errors_reported = tx_errors;
	data->stats.error_details.rx_no_buffer_count = no_buffer;

	return &data->stats;
}

static struct net_stats_eth *eth_tsnes_stats(const struct device *dev, struct net_if *iface)
{
	return eth_tsnes_get_stats_type(dev, iface, ETHERNET_STATS_TYPE_ALL);
}
#endif

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
static const struct device *eth_tsnes_get_ptp_clock(const struct device *dev, struct net_if *iface)
{
	const struct eth_tsnes_config *cfg = dev->config;

	ARG_UNUSED(iface);
	return cfg->ptp_clock;
}
#endif

static const struct ethernet_api eth_tsnes_api = {
	.iface_api.init = eth_tsnes_iface_init,
	.get_capabilities = eth_tsnes_caps,
	.set_config = eth_tsnes_set_config,
	.get_config = eth_tsnes_get_config,
	.send = eth_tsnes_tx,
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	.get_stats = eth_tsnes_stats,
	.get_stats_type = eth_tsnes_get_stats_type,
#endif
#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	.get_ptp_clock = eth_tsnes_get_ptp_clock,
#endif
};

static int eth_tsnes_init(const struct device *dev)
{
	struct eth_tsnes_data *data = dev->data;
	const struct eth_tsnes_config *cfg = dev->config;
	int ret;

	ret = clock_control_on(cfg->clock_dev, RCAR_CLOCK_SUBSYS(cfg->mod_clk));
	if (ret < 0) {
		LOG_ERR("failed to enable TSNES clock (err %d)", ret);
		return ret;
	}

	if (data->initialized) {
		return 0;
	}

	k_sem_init(&data->rx_sem, 0, 1);
	k_mutex_init(&data->config_lock);

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret) {
		LOG_ERR("failed to configure pins");
		return ret;
	}

	data->dev = dev;
	data->link_up = false;
	data->is_started = false;
	memcpy(data->mac_addr, cfg->mac_addr, sizeof(data->mac_addr));

	ret = eth_tsnes_alloc_buffer_pool(dev);
	if (ret) {
		return ret;
	}

	ret = eth_tsnes_alloc_queues(dev);
	if (ret) {
		return ret;
	}

	ret = eth_tsnes_hw_init_tsnes(dev);
	if (ret) {
		return ret;
	}

	/* Switch MHD Mode to Operation after descriptors are setup */
	ret = eth_tsnes_mhd_mode_setting(&cfg->tsnes_base->stMHD, ETH_TSNES_MHD_DISABLE_MODE);
	if (ret) {
		return ret;
	}
	ret = eth_tsnes_mhd_mode_setting(&cfg->tsnes_base->stMHD, ETH_TSNES_MHD_OPERATION_MODE);
	if (ret) {
		return ret;
	}

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
	k_work_init(&data->process_work, eth_tsnes_process_work_handler);
#endif

	k_thread_create(
		&data->rx_thread, data->rx_stack, CONFIG_ETH_RENESAS_RCARSOC_TSNES_RX_THREAD_STACK,
		eth_tsnes_rx_thread, (void *)dev, NULL, NULL,
		K_PRIO_COOP(CONFIG_ETH_RENESAS_RCARSOC_TSNES_RX_THREAD_PRIORITY), 0, K_NO_WAIT);

	cfg->config_irq(dev);
	irq_enable(cfg->irq_data);
	irq_enable(cfg->irq_err);

	data->initialized = true;
	data->is_started = true;
	data->link_up = true;

	return 0;
}

#define ETH_TSNES_INIT_DESC(n)                                                                     \
	.rx_desc_rings = {LISTIFY(DT_INST_PROP(n, rx_queues),                                      \
				ETH_TSNES_RX_DESC_RING_PTR, (,), n)},    \
			  .tx_desc_rings = {LISTIFY(DT_INST_PROP(n, tx_queues),                    \
				ETH_TSNES_TX_DESC_RING_PTR, (,), n)}

#define ETH_TSNES_INIT_BUF_NODE(n)                                                                 \
	.rx_buf_nodes = {LISTIFY(DT_INST_PROP(n, rx_queues),                                       \
				  ETH_TSNES_RX_BUF_NODES_PTR, (,), n)},     \
			 .tx_buf_nodes = {LISTIFY(DT_INST_PROP(n, tx_queues),                      \
				  ETH_TSNES_TX_BUF_NODES_PTR, (,), n)}

#ifdef CONFIG_ETH_RENESAS_RCARSOC_TSNES_TIMESTAMP_CAPTURE
#define RENESAS_RCAR_PTP_DEFINE(n)                                                                 \
	.ts_desc_rings = {&eth_tsnes_##n##_ts_desc_ring[0]},                                       \
	.ts_pkt_nodes = {&eth_tsnes_##n##_ts_pkt_nodes[0]},                                        \
	.ptp_clock = DEVICE_DT_GET(DT_INST_PHANDLE(n, ptp_clock)),                                 \
	.ptp_clock_channel = DT_REG_ADDR(DT_INST_PHANDLE(n, ptp_clock)),
#else
#define RENESAS_RCAR_PTP_DEFINE(n)
#define PTP_CONFIG_BUILD_ASSERT(n)
#endif

#define ETH_TSNES_MOD_CLK(n) RCAR_DT_INST_CLOCKS_CELL_BY_NAME(n, module)
#define ETH_TSNES_INIT(n)                                                                          \
	BUILD_ASSERT(DT_INST_PROP(n, rx_queues) >= 1 &&                                            \
			     DT_INST_PROP(n, rx_queues) <= ETH_NUM_RX_QUEUES,                      \
		     "rx-queues out of range");                                                    \
	BUILD_ASSERT(DT_INST_PROP(n, tx_queues) >= 1 &&                                            \
			     DT_INST_PROP(n, tx_queues) <= ETH_NUM_TX_QUEUES,                      \
		     "tx-queues out of range");                                                    \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	static void eth_tsnes_config_irq_##n(const struct device *dev)                             \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(n, tdis, irq),                                     \
			    DT_INST_IRQ_BY_NAME(n, tdis, priority), eth_tsnes_isr,                 \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(n, tes_int_n, irq),                                \
			    DT_INST_IRQ_BY_NAME(n, tes_int_n, priority), eth_tsnes_err_isr,        \
			    DEVICE_DT_INST_GET(n), 0);                                             \
	}                                                                                          \
	ETH_TSNES_INIT_DESC_RING(n);                                                               \
	ETH_TSNES_INIT_TIMESTAMP_DESC_RING(n);                                                     \
	ETH_TSNES_INIT_BUF_NODES(n);                                                               \
	ETH_TSNES_INIT_TS_PKT_NODES(n);                                                            \
	ETH_TSNES_INIT_BUF_POOL(n);                                                                \
	ETH_TSNES_INIT_RX_BUF_TRACKING(n);                                                         \
	ETH_TSNES_INIT_DESC_CHAIN(n);                                                              \
	ETH_TSNES_INIT_DUMMY_BUF(n);                                                               \
                                                                                                   \
	static const struct eth_tsnes_config eth_tsnes_config_##n = {                              \
		.tsnes_base = (volatile eth_tsnes_reg_t *)DT_INST_REG_ADDR_BY_NAME(n, tsnes),      \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(n, module)),                \
		.mod_clk = ETH_TSNES_MOD_CLK(n),                                                   \
		.cbs_clk_hz = DT_INST_PROP(n, clock_frequency),                                    \
		.config_irq = eth_tsnes_config_irq_##n,                                            \
		.irq_data = DT_INST_IRQ_BY_NAME(n, tdis, irq),                                     \
		.irq_err = DT_INST_IRQ_BY_NAME(n, tes_int_n, irq),                                 \
		.mac_addr = DT_INST_PROP_OR(n, local_mac_address, {0}),                            \
		.num_rx_queues = DT_INST_PROP(n, rx_queues),                                       \
		.num_tx_queues = DT_INST_PROP(n, tx_queues),                                       \
		.rx_queue_size = DT_INST_PROP(n, rx_queue_size),                                   \
		.tx_queue_size = DT_INST_PROP(n, tx_queue_size),                                   \
		ETH_TSNES_INIT_DESC(n),                                                            \
		ETH_TSNES_INIT_BUF_NODE(n),                                                        \
		.buf_pool = eth_tsnes_##n##_buf_pool,                                              \
		.rx_lent = eth_tsnes_##n##_rx_lent,                                                \
		.rx_buf_pool = &eth_tsnes_##n##_rx_buf_pool,                                       \
		.rx_buf_meta = eth_tsnes_##n##_rx_buf_meta,                                        \
		.init_desc_chain = eth_tsnes_##n##_init_desc_chain,                                \
		.init_dummy_buf = eth_tsnes_##n##_init_dummy_buf,                                  \
		.channel = DT_INST_PROP(n, channel),                                               \
		RENESAS_RCAR_PTP_DEFINE(n)};                                                       \
                                                                                                   \
	static struct eth_tsnes_data eth_tsnes_data_##n;                                           \
                                                                                                   \
	ETH_NET_DEVICE_DT_INST_DEFINE(n, eth_tsnes_init, NULL, &eth_tsnes_data_##n,                \
				      &eth_tsnes_config_##n, CONFIG_ETH_INIT_PRIORITY,             \
				      &eth_tsnes_api, NET_ETH_MTU);

DT_INST_FOREACH_STATUS_OKAY(ETH_TSNES_INIT)

#if !defined(CONFIG_NOCACHE_MEMORY) && DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(ethdesc))
#define ETH_TSNES_DESC_BYTES(n)                                                                    \
	(ROUND_UP(sizeof(eth_tsnes_##n##_rx_desc_ring),                                            \
		  CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN) +                       \
	 ROUND_UP(sizeof(eth_tsnes_##n##_tx_desc_ring),                                            \
		  CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN) +                       \
	 ROUND_UP(sizeof(eth_tsnes_##n##_init_desc_chain),                                         \
		  CONFIG_ETH_RENESAS_RCARSOC_TSNES_DESCRIPTOR_CACHE_ALIGN) +                       \
	 ETH_TSNES_TS_DESC_BYTES(n)) +

BUILD_ASSERT((DT_INST_FOREACH_STATUS_OKAY(ETH_TSNES_DESC_BYTES) 0) <=
		     DT_REG_SIZE(DT_NODELABEL(ethdesc)),
	     "TSN-ES descriptor rings do not fit in ethdesc: reduce rx-queues, rx-queue-size, "
	     "tx-queues or tx-queue-size, or enlarge ethdesc");
#endif

#undef ETH_TSNES_MOD_CLK
