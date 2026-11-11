/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(eth_rswitch3, CONFIG_ETHERNET_LOG_LEVEL);

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/cache.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_event.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/phy.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <ethernet/eth_stats.h>
#include "eth_renesas_rswitch3.h"

#define DT_DRV_COMPAT renesas_rcarsoc_rswitch3

/* gPTP timer (channel) of the ptp-clock of port node @p node_id, 0 if it has none. */
#define RSWITCH3_PORT_PTP_TIMER(node_id)                                                           \
	COND_CODE_1(DT_NODE_HAS_PROP(node_id, ptp_clock),                                          \
		    (DT_REG_ADDR(DT_PHANDLE(node_id, ptp_clock))), (0))

/* Device behind the phandle property @p prop of node @p node_id, or NULL if it has none. */
#define RSWITCH3_DT_DEV_OR_NULL(node_id, prop)                                                     \
	COND_CODE_1(DT_NODE_HAS_PROP(node_id, prop), (DEVICE_DT_GET(DT_PHANDLE(node_id, prop))),   \
		    (NULL))

static inline uint32_t rswitch3_read(const struct device *dev, uint32_t reg)
{
	const struct rswitch3_config *config = dev->config;

	return sys_read32(config->secure_base + reg);
}

static inline void rswitch3_write(const struct device *dev, uint32_t reg, uint32_t val)
{
	const struct rswitch3_config *config = dev->config;

	sys_write32(val, config->secure_base + reg);
}

static void rswitch3_modify(const struct device *dev, uint32_t reg, uint32_t clear, uint32_t set)
{
	uint32_t val = rswitch3_read(dev, reg);

	rswitch3_write(dev, reg, (val & ~clear) | set);
}

static int rswitch3_reg_wait(const struct device *dev, uint32_t reg, uint32_t mask,
			     uint32_t expected)
{
	uint32_t val;
	bool ok;

	/* WAIT_FOR() returns the (truthy) expr on success, false on timeout. */
	ok = WAIT_FOR((val = rswitch3_read(dev, reg), (val & mask) == expected),
		      RSWITCH3_TIMEOUT_US, k_msleep(1));

	if (!ok) {
		LOG_ERR("Timeout waiting for reg 0x%x, mask 0x%x, expected 0x%x, value: 0x%x", reg,
			mask, expected, val);
	}

	return ok ? 0 : -ETIMEDOUT;
}

static bool rswitch3_agent_clock_is_enabled(const struct device *dev, uint32_t agent)
{
	uint32_t val = rswitch3_read(dev, RCEC);

	return (val & RCEC_RCE) && (val & BIT(agent));
}

static void rswitch3_agent_clock_ctrl(const struct device *dev, uint32_t agent, bool enable)
{
	if (enable) {
		rswitch3_modify(dev, RCEC, 0, RCEC_RCE | BIT(agent));
	} else {
		rswitch3_modify(dev, RCDC, 0, BIT(agent));
	}
}

static int rswitch3_etha_change_mode(const struct device *dev, uint32_t etha_port,
				     enum rsw3_etha_mode mode)
{
	const struct rswitch3_config *config = dev->config;
	mm_reg_t etha_base =
		config->secure_base + RSWITCH3_ETHA_OFFSET + etha_port * RSWITCH3_ETHA_SIZE;
	int ret;

	if (!rswitch3_agent_clock_is_enabled(dev, etha_port)) {
		rswitch3_agent_clock_ctrl(dev, etha_port, true);
	}

	sys_write32(mode, etha_base + EAMC);

	ret = rswitch3_reg_wait(dev, etha_base - config->secure_base + EAMS, EAMS_OPS_MASK, mode);

	if (mode == EAMC_OPC_DISABLE) {
		rswitch3_agent_clock_ctrl(dev, etha_port, false);
	}

	return ret;
}

static inline uint32_t rswitch3_etha_reg(uint32_t etha_port, uint32_t reg)
{
	return RSWITCH3_ETHA_OFFSET + etha_port * RSWITCH3_ETHA_SIZE + reg;
}

#define RSW3_INTC_ETHA_ALL GENMASK(RSWITCH3_NUM_AGENTS - 3, 0)

static void rswitch3_etha_err_irq_setup(const struct device *dev, uint32_t etha_port)
{
	const struct rswitch3_config *config = dev->config;
	struct rswitch3_data *data = dev->data;

	rswitch3_write(dev, rswitch3_etha_reg(etha_port, EAEIS0), EAEI0_ECC);
	rswitch3_write(dev, rswitch3_etha_reg(etha_port, EAEIS2), EAEI2_ECC);
	rswitch3_write(dev, rswitch3_etha_reg(etha_port, EAEIE0), EAEI0_ECC);
	rswitch3_write(dev, rswitch3_etha_reg(etha_port, EAEIE2), EAEI2_ECC);

	data->etha_irq_agents |= BIT(etha_port);
	sys_write32(sys_read32(config->intc_etha_cr_mask) & ~BIT(etha_port),
		    config->intc_etha_cr_mask);
}

static void rswitch3_etha_err_isr(const struct device *dev)
{
	const struct rswitch3_config *config = dev->config;
	struct rswitch3_data *data = dev->data;
	uint32_t agents = sys_read32(config->intc_etha_cr_status) & data->etha_irq_agents;

	while (agents != 0U) {
		uint32_t agent = find_lsb_set(agents) - 1U;
		uint32_t eis0 = rswitch3_read(dev, rswitch3_etha_reg(agent, EAEIS0)) & EAEI0_ECC;
		uint32_t eis2 = rswitch3_read(dev, rswitch3_etha_reg(agent, EAEIS2)) & EAEI2_ECC;

		rswitch3_write(dev, rswitch3_etha_reg(agent, EAEIS0), eis0);
		rswitch3_write(dev, rswitch3_etha_reg(agent, EAEIS2), eis2);

		data->etha_tx_errors[agent] += POPCOUNT(eis0) + POPCOUNT(eis2);

		LOG_ERR_RATELIMIT("ETHA%u error: EAEIS0 0x%x EAEIS2 0x%x", agent, eis0, eis2);

		agents &= ~BIT(agent);
	}
}

static void rswitch3_etha_init_tsn_egress_path(const struct device *dev, uint32_t etha_port,
					       uint32_t num_queues)
{
	const struct rswitch3_config *config = dev->config;
	mm_reg_t etha_base =
		config->secure_base + RSWITCH3_ETHA_OFFSET + etha_port * RSWITCH3_ETHA_SIZE;
	uint32_t ipv_map = 0U;
	int q;

	for (q = 0; q < RSWITCH3_NUM_PRIOS; q++) {
		ipv_map |= EAIRC_IPVR(q, MIN((uint32_t)q, num_queues - 1U));
	}

	sys_write32(0, etha_base + EATDRC);
	sys_write32(ipv_map, etha_base + EAIRC);
	sys_write32(0, etha_base + EATDQSC);
	sys_write32(0, etha_base + EATDQAC);
	sys_write32(0, etha_base + EATPEC);
	for (q = 0; q < RSWITCH3_NUM_PRIOS; q++) {
		sys_write32(RSWITCH3_TSNA_QUEUE_DEPTH, etha_base + EATDQDC(q));
		sys_write32(EATMFSC_MAX, etha_base + EATMFSC(q));
	}
	sys_write32(0, etha_base + EACTDQDC);
	sys_write32(0, etha_base + EATTFC);
}

static void rswitch3_etha_write_mac_address(const struct device *dev, uint32_t etha_port,
					    const uint8_t *mac)
{
	const struct rswitch3_config *config = dev->config;
	mm_reg_t etha_base =
		config->secure_base + RSWITCH3_ETHA_OFFSET + etha_port * RSWITCH3_ETHA_SIZE;

	sys_write32((mac[0] << 8) | mac[1], etha_base + MRMAC0);
	sys_write32((mac[2] << 24) | (mac[3] << 16) | (mac[4] << 8) | mac[5], etha_base + MRMAC1);
}

static int rswitch3_etha_wait_link_verification(const struct device *dev, uint32_t etha_port)
{
	const struct rswitch3_config *config = dev->config;
	mm_reg_t etha_base =
		config->secure_base + RSWITCH3_ETHA_OFFSET + etha_port * RSWITCH3_ETHA_SIZE;

	sys_write32(MLVC_PLV, etha_base + MLVC);

	return rswitch3_reg_wait(dev, etha_base - config->secure_base + MLVC, MLVC_PLV, 0);
}

void rswitch3_dump_fwd_counters(const struct device *dev, uint32_t port_id, const char *tag)
{
	uint32_t ctfdcn = rswitch3_read(dev, FWCTFDCN(port_id));
	uint32_t pbfdcn = rswitch3_read(dev, FWPBFDCN(port_id));
	uint32_t mhlcn = rswitch3_read(dev, FWMHLCN(port_id));
	uint32_t icrdcn = rswitch3_read(dev, FWICRDCN(port_id));
	uint32_t wmrdcn = rswitch3_read(dev, FWWMRDCN(port_id));
	uint32_t ctrdcn = rswitch3_read(dev, FWCTRDCN(port_id));
	uint32_t pbrdcn = rswitch3_read(dev, FWPBRDCN(port_id));

	LOG_DBG("%s: port %u fwd-discard  TX[cut-through=%u port-based=%u hop-limit=%u]  "
		"RX[ingress-class=%u watermark=%u cut-through=%u port-based=%u]",
		tag, port_id, ctfdcn, pbfdcn, mhlcn, icrdcn, wmrdcn, ctrdcn, pbrdcn);
}

/* Frames dropped at ingress because of an EACKSC checksum error (read clears the counter). */
static uint32_t __maybe_unused rswitch3_etha_cksum_err_read(const struct device *dev,
							    uint32_t etha_port)
{
	return rswitch3_read(dev, RSWITCH3_ETHA_OFFSET + etha_port * RSWITCH3_ETHA_SIZE + EACKSECN);
}

/* Frames dropped at egress because the ETHA TX descriptor queue overflowed (read clears). */
static uint32_t __maybe_unused rswitch3_etha_tx_qovf_read(const struct device *dev,
							  uint32_t etha_port)
{
	return rswitch3_read(dev, RSWITCH3_ETHA_OFFSET + etha_port * RSWITCH3_ETHA_SIZE + EADQOECN);
}

static void rswitch3_fwd_allow_ports(const struct device *dev, uint32_t src_port, uint32_t dst_mask)
{
	if (!dst_mask || src_port >= RSWITCH3_NUM_AGENTS) {
		return;
	}

	dst_mask &= GENMASK(RSWITCH3_NUM_AGENTS - 1, 0);

	/* Configure port-based forwarding */
	rswitch3_modify(dev, FWPBFC(src_port), 0, FIELD_PREP(FWPBFC_PBDV, dst_mask));
	rswitch3_modify(dev, FWPBFC1(src_port), FWPBFC1_PBRP,
			FIELD_PREP(FWPBFC1_PBRP, FWPBFC1_PBRP_TSN));

	/* Allow L2 forwarding to the destination ports */
	rswitch3_modify(dev, FWPC0(src_port), 0, FWPC0_MACSDA);
	rswitch3_modify(dev, FWPC2(src_port), FWPC2_LTWFM_TO_PORT(dst_mask), 0);

	/*
	 * Allow L3-table and direct-descriptor forwarding to the destination ports.
	 */
	rswitch3_modify(dev, FWPC1(src_port), FWCP1_LTHFW_TO_PORT(dst_mask), 0);
}

static void rswitch3_enable_tsn_forwarding(const struct device *dev, uint32_t rswitch_port,
					   uint32_t fwd_mask)
{
	uint32_t external_ports = fwd_mask & GENMASK(7, 0);
	int i;

	if (!external_ports) {
		LOG_ERR("Agent %u has no external ports to forward to.", rswitch_port);
		return;
	}

	/* Allow traffic from the internal (TSN-ES) agent to external ports */
	rswitch3_fwd_allow_ports(dev, rswitch_port, external_ports);

	/* Allow traffic from external ports back to the internal agent */
	for (i = 0; i < 8; i++) {
		if (!(external_ports & BIT(i))) {
			continue;
		}
		rswitch3_fwd_allow_ports(dev, i, BIT(rswitch_port));
	}

	LOG_INF("Configured forwarding between agent %u and external ports mask 0x%x", rswitch_port,
		external_ports);
}

static void rswitch3_fwd_disallow_ports(const struct device *dev, uint32_t src_port,
					uint32_t dst_mask)
{
	if (!dst_mask || src_port >= RSWITCH3_NUM_AGENTS) {
		return;
	}

	dst_mask &= GENMASK(RSWITCH3_NUM_AGENTS - 1, 0);

	/* Undo rswitch3_fwd_allow_ports(): port-based forwarding towards dst_mask */
	rswitch3_modify(dev, FWPBFC(src_port), FIELD_PREP(FWPBFC_PBDV, dst_mask), 0);

	/* ... and L2-table, L3-table and direct-descriptor forwarding */
	rswitch3_modify(dev, FWPC2(src_port), 0, FWPC2_LTWFM_TO_PORT(dst_mask));
	rswitch3_modify(dev, FWPC1(src_port), 0, FWCP1_LTHFW_TO_PORT(dst_mask));
}

static void rswitch3_disable_tsn_forwarding_port(const struct device *dev, uint32_t rswitch_port,
						 uint32_t ext_port_id)
{
	rswitch3_fwd_disallow_ports(dev, rswitch_port, BIT(ext_port_id));
	rswitch3_fwd_disallow_ports(dev, ext_port_id, BIT(rswitch_port));

	LOG_INF("Revoked forwarding between agent %u and external port %u (link down)",
		rswitch_port, ext_port_id);
}

/*
 * net_eth_carrier_on/off() submit the Ethernet L2 carrier work, which only
 * exists once ethernet_init() has run for @p iface. Link changes seen before
 * that are applied later: by rswitch3_port_iface_init() for a port net_if, and
 * by rswitch3_iface_event_handler() for a TSN-ES net_if.
 */
static void rswitch3_set_carrier(struct net_if *iface, bool is_up)
{
	const struct ethernet_context *ctx;

	if (iface == NULL) {
		return;
	}

	ctx = net_if_l2_data(iface);
	if (!ctx->is_init) {
		return;
	}

	if (is_up) {
		net_eth_carrier_on(iface);
	} else {
		net_eth_carrier_off(iface);
	}
}

/*
 * A TSN-ES net_if has carrier while any external port it forwards to has a
 * link. Called with data->lock held.
 */
static void rswitch3_update_tsnes_carrier(const struct rswitch3_data *data,
					  const struct rswitch3_internal_port *ip)
{
	rswitch3_set_carrier(net_if_lookup_by_dev(ip->tsnes_dev),
			     (ip->fwd_mask & data->port_link_mask) != 0U);
}

/* Opens or closes the forwarding between a port and the agents in agent_mask. */
static void rswitch3_set_port_forwarding(const struct device *dev, uint32_t port_id,
					 uint32_t agent_mask, bool open)
{
	uint32_t agent;

	for (agent = 0; agent < RSWITCH3_NUM_AGENTS; agent++) {
		if (!(agent_mask & BIT(agent))) {
			continue;
		}
		if (open) {
			rswitch3_fwd_allow_ports(dev, agent, BIT(port_id));
		} else {
			rswitch3_fwd_disallow_ports(dev, agent, BIT(port_id));
		}
	}

	if (open) {
		rswitch3_fwd_allow_ports(dev, port_id, agent_mask);
	} else {
		rswitch3_fwd_disallow_ports(dev, port_id, agent_mask);
	}

	LOG_INF("Port %u: forwarding to agent mask 0x%x %s", port_id, agent_mask,
		open ? "opened" : "closed");
}

static void rswitch3_update_forwarding_for_link(const struct device *dev, uint32_t port_id,
						bool is_up)
{
	struct rswitch3_data *data = dev->data;
	uint32_t agent;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (is_up) {
		data->port_link_mask |= BIT(port_id);
	} else {
		data->port_link_mask &= ~BIT(port_id);
	}

	for (agent = 0; agent < RSWITCH3_NUM_AGENTS; agent++) {
		struct rswitch3_internal_port *ip = &data->internal_ports[agent];

		if (!ip->tsnes_dev) {
			continue;
		}
		if (!(ip->fwd_mask & BIT(port_id))) {
			continue;
		}

		if (is_up) {
			rswitch3_enable_tsn_forwarding(dev, agent, BIT(port_id));
		} else {
			rswitch3_disable_tsn_forwarding_port(dev, agent, port_id);
		}

		rswitch3_update_tsnes_carrier(data, ip);
	}

	if (data->fwd_agent_mask[port_id] != 0U) {
		rswitch3_set_port_forwarding(dev, port_id, data->fwd_agent_mask[port_id], is_up);
	}

	k_mutex_unlock(&data->lock);
}

static int rswitch3_etha_hw_init_tsn_internal(const struct device *dev, uint32_t rswitch_port,
					      const uint8_t *tsnes_mac)
{
	const struct rswitch3_config *config = dev->config;
	mm_reg_t etha_base =
		config->secure_base + RSWITCH3_ETHA_OFFSET + rswitch_port * RSWITCH3_ETHA_SIZE;
	int ret;

	ret = rswitch3_etha_change_mode(dev, rswitch_port, EAMC_OPC_DISABLE);
	if (ret) {
		return ret;
	}

	ret = rswitch3_etha_change_mode(dev, rswitch_port, EAMC_OPC_CONFIG);
	if (ret) {
		return ret;
	}

	rswitch3_etha_init_tsn_egress_path(dev, rswitch_port, 1U);

	/* Configure internal ETHA port for TSN-ES connection */
	sys_write32(IS_ENABLED(CONFIG_NET_VLAN) ? EAVCC_VEM_SC_TAG : EAVCC_VEM_NO_TAG,
		    etha_base + EAVCC);
	rswitch3_etha_write_mac_address(dev, rswitch_port, tsnes_mac);
	sys_write32(RSW3_MRAFC_RX_PROMISC, etha_base + MRAFC);

	/* Force link up for internal connection */
	rswitch3_modify(dev, etha_base - config->secure_base + MIOC, 0, MIOC_FORCE_PHY_LINK);
	rswitch3_modify(dev, etha_base - config->secure_base + MPIC,
			MPIC_PIS | MPIC_LSC | MPIC_PLSPP,
			FIELD_PREP(MPIC_PIS, MPIC_PIS_GMII) | FIELD_PREP(MPIC_LSC, MPIC_LSC_2_5G) |
				MPIC_PLSPP);

	ret = rswitch3_etha_change_mode(dev, rswitch_port, EAMC_OPC_DISABLE);
	if (ret) {
		return ret;
	}

	ret = rswitch3_etha_change_mode(dev, rswitch_port, EAMC_OPC_OPERATION);
	if (ret) {
		return ret;
	}

	sys_write32(EATDQC_DISABLE_CUT_THROUGH, etha_base + EATDQC);

	rswitch3_etha_err_irq_setup(dev, rswitch_port);

	return 0;
}

static int rswitch3_etha_hw_init_physical(const struct device *dev, uint32_t port_id,
					  const char *phy_mode, uint8_t ptp_timer,
					  uint32_t num_queues)
{
	const struct rswitch3_config *config = dev->config;
	mm_reg_t etha_base =
		config->secure_base + RSWITCH3_ETHA_OFFSET + port_id * RSWITCH3_ETHA_SIZE;
	uint32_t mipc_pis_val;
	int ret;

	if (strcmp(phy_mode, "usxgmii") == 0) {
		/* Assuming XGMII for USXGMII based on some drivers */
		mipc_pis_val = 4; /* MPIC_PIS_XGMII */
	} else if (strcmp(phy_mode, "sgmii") == 0) {
		mipc_pis_val = 3; /* MPIC_PIS_SGMII */
	} else if (strcmp(phy_mode, "rgmii") == 0) {
		mipc_pis_val = 1; /* MPIC_PIS_RGMII */
	} else {
		LOG_ERR("Unsupported phy-mode '%s' for port %u", phy_mode, port_id);
		return -ENOTSUP;
	}

	LOG_INF("Initializing physical ETHA port %u with mode '%s'", port_id, phy_mode);

	ret = rswitch3_etha_change_mode(dev, port_id, EAMC_OPC_DISABLE);
	if (ret) {
		return ret;
	}

	ret = rswitch3_etha_change_mode(dev, port_id, EAMC_OPC_CONFIG);
	if (ret) {
		return ret;
	}

	/*
	 * Ports 5-7 share their SerDes lane between an external XPCS path and
	 * an internal TSN-ES path. MIOC bit 3 is the hardware
	 * selector that must be set for XPCS-attached ports in this range;
	 * ports 0-4 are hardwired to their external port and must not touch
	 * it.
	 */
	if (port_id >= 5 && port_id <= 7) {
		sys_write32(MIOC_BIT3_SET, etha_base + MIOC);
	}

	rswitch3_etha_init_tsn_egress_path(dev, port_id, num_queues);
	sys_write32(EAVCC_VEM_SC_TAG, etha_base + EAVCC);

	/* Received frames are timestamped with the gPTP timer of the port. */
	sys_write32(FIELD_PREP(MTRC_DTN, ptp_timer), etha_base + MTRC);

	/*
	 * Ingress checksum check: frames failing it are tagged CKSE and dropped
	 * by MFWD (FWCEPRC0.ECKSEEF = 0), so anything forwarded on to a CPU
	 * agent has a verified IPv4/TCP/UDP/ICMP checksum.
	 */
	sys_write32(IS_ENABLED(CONFIG_NET_CHECKSUM_OFFLOAD) ? EACKSC_ALL : 0, etha_base + EACKSC);

	/*
	 * Unlike the internal port, we don't force the link up.
	 * The link status will be controlled by the actual PHY device.
	 * We only set the PHY interface select (PIS).
	 */
	rswitch3_modify(dev, etha_base - config->secure_base + MPIC, MPIC_PIS,
			FIELD_PREP(MPIC_PIS, mipc_pis_val));

	rswitch3_etha_err_irq_setup(dev, port_id);

	return 0;
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PORT)
static uint32_t rswitch3_etha_cbs_civ(const struct device *dev, uint64_t idle_slope)
{
	const struct rswitch3_config *config = dev->config;

	return (uint32_t)((idle_slope << RSWITCH3_CBS_CIV_FRAC_BITS) / (8ULL * config->cbs_clk_hz));
}

static uint32_t rswitch3_etha_cbs_idle_slope(const struct device *dev, uint32_t civ)
{
	const struct rswitch3_config *config = dev->config;
	uint64_t idle_slope =
		((uint64_t)civ * 8U * config->cbs_clk_hz) >> RSWITCH3_CBS_CIV_FRAC_BITS;

	return (uint32_t)MIN(idle_slope, UINT32_MAX);
}

/* Upper limit of the credit of queue q, with every queue sending maximum size frames */
static uint32_t rswitch3_etha_cbs_cul(const struct device *dev,
				      const struct rswitch3_etha_egress *egress, uint32_t q,
				      uint32_t civ)
{
	const struct rswitch3_config *config = dev->config;
	uint32_t frames = 1U + ((q > 0U) ? 1U : 0U) + 2U * (egress->num_queues - 1U - q);
	uint64_t bits =
		(uint64_t)frames * (RSWITCH3_CBS_MAX_FRAME_SIZE + RSWITCH3_CBS_FRAME_OVERHEAD) * 8U;
	uint64_t cycles;
	uint64_t cul;

	if (egress->link_mbps == 0U) {
		return RSWITCH3_CBS_CUL_MAX;
	}

	cycles = bits * config->cbs_clk_hz / (egress->link_mbps * 1000000ULL) +
		 RSWITCH3_CBS_REQUEST_DELAY_CYC;
	cul = (cycles * civ) >> RSWITCH3_CBS_CIV_FRAC_BITS;

	return (uint32_t)CLAMP(cul, 1U, RSWITCH3_CBS_CUL_MAX);
}

/* Sum of the idle slopes of the queues in mask */
static uint64_t rswitch3_etha_cbs_total(const struct rswitch3_etha_egress *egress, uint32_t mask)
{
	uint64_t total = 0U;

	for (uint32_t q = 0U; q < egress->num_queues; q++) {
		if ((mask & BIT(q)) != 0U) {
			total += egress->cbs_idle_slope[q];
		}
	}

	return total;
}

static bool rswitch3_etha_cbs_total_ok(uint64_t total, uint64_t rate)
{
	return total * 100U < rate * RSWITCH3_CBS_MAX_BW_PERCENT;
}

/* Called with the lock of the switch held. */
static void rswitch3_etha_cbs_apply(const struct device *dev, uint32_t port_id, uint32_t q,
				    bool enable)
{
	struct rswitch3_data *data = dev->data;
	const struct rswitch3_etha_egress *egress = &data->egress[port_id];
	uint32_t civ = rswitch3_etha_cbs_civ(dev, egress->cbs_idle_slope[q]);

	rswitch3_write(dev, RSWITCH3_ETHA_REG(port_id, EACAIVC(q)), civ);
	rswitch3_write(dev, RSWITCH3_ETHA_REG(port_id, EACAULC(q)),
		       rswitch3_etha_cbs_cul(dev, egress, q, civ));
	rswitch3_modify(dev, RSWITCH3_ETHA_REG(port_id, EACAEC), BIT(q), enable ? BIT(q) : 0U);
	rswitch3_write(dev, RSWITCH3_ETHA_REG(port_id, EACC), BIT(q));
}

/* Called with the lock of the switch held. */
static void rswitch3_etha_cbs_set_link(const struct device *dev, uint32_t port_id,
				       uint16_t link_mbps)
{
	struct rswitch3_data *data = dev->data;
	struct rswitch3_etha_egress *egress = &data->egress[port_id];
	uint32_t enabled;
	uint64_t total;

	egress->link_mbps = link_mbps;
	if (link_mbps == 0U) {
		return;
	}

	enabled = rswitch3_read(dev, RSWITCH3_ETHA_REG(port_id, EACAEC));
	total = rswitch3_etha_cbs_total(egress, enabled);
	if (!rswitch3_etha_cbs_total_ok(total, link_mbps * 1000000ULL)) {
		LOG_WRN("Port %u: idle slopes total %u Mbit/s, not below %u%% of the %u Mbit/s "
			"link",
			port_id, (uint32_t)(total / 1000000U), RSWITCH3_CBS_MAX_BW_PERCENT,
			link_mbps);
	}

	for (uint32_t q = 0U; q < egress->num_queues; q++) {
		if (egress->cbs_idle_slope[q] == 0U) {
			continue;
		}

		if (((enabled & BIT(q)) != 0U) &&
		    (egress->cbs_idle_slope[q] > link_mbps * 1000000ULL)) {
			LOG_WRN("Port %u queue %u: idle slope %u bit/s exceeds the %u Mbit/s link, "
				"not shaped",
				port_id, q, egress->cbs_idle_slope[q], link_mbps);
		}

		rswitch3_etha_cbs_apply(dev, port_id, q, (enabled & BIT(q)) != 0U);
	}
}
#else
static inline void rswitch3_etha_cbs_set_link(const struct device *dev, uint32_t port_id,
					      uint16_t link_mbps)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(port_id);
	ARG_UNUSED(link_mbps);
}
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_PORT */

static int rswitch3_set_link_state(const struct device *dev, uint32_t port_id,
				   const struct phy_link_state *state)
{
	const struct rswitch3_config *config = dev->config;
	mm_reg_t etha_base =
		config->secure_base + RSWITCH3_ETHA_OFFSET + port_id * RSWITCH3_ETHA_SIZE;
	uint32_t mpic_lsc_val;
	uint32_t mpic_set = 0;
	uint16_t link_mbps;
	int ret;

	if (!state->is_up) {
		/* Force link down on the MAC side */
		rswitch3_modify(dev, etha_base - config->secure_base + MIOC, MIOC_FORCE_PHY_LINK,
				0);
		rswitch3_etha_cbs_set_link(dev, port_id, 0U);
		return 0;
	}

	/*
	 * struct phy_link_state only reports full-duplex speed grades above
	 * 10Base (see enum phy_link_speed in zephyr/net/phy.h), so a match
	 * here always implies full duplex.
	 */
	switch (state->speed) {
	case LINK_FULL_100BASE:
		mpic_lsc_val = MPIC_LSC_100M;
		link_mbps = 100U;
		break;
	case LINK_FULL_1000BASE:
		mpic_lsc_val = MPIC_LSC_1G;
		link_mbps = 1000U;
		break;
	case LINK_FULL_2500BASE:
		mpic_lsc_val = MPIC_LSC_2_5G;
		link_mbps = RSWITCH3_PORT_MAX_RATE_MBPS;
		break;
	default:
		LOG_ERR("Port %u: Unsupported link speed 0x%x", port_id, state->speed);
		return -ENOTSUP;
	}

	mpic_set |= FIELD_PREP(MPIC_LSC, mpic_lsc_val) | MPIC_PLSPP;

	ret = rswitch3_etha_change_mode(dev, port_id, EAMC_OPC_DISABLE);
	if (ret) {
		return ret;
	}

	ret = rswitch3_etha_change_mode(dev, port_id, EAMC_OPC_CONFIG);
	if (ret) {
		return ret;
	}

	rswitch3_modify(dev, etha_base - config->secure_base + MPIC, MPIC_LSC | MPIC_PLSPP,
			mpic_set);
	rswitch3_modify(dev, etha_base - config->secure_base + MIOC, 0, MIOC_FORCE_PHY_LINK);

	ret = rswitch3_etha_change_mode(dev, port_id, EAMC_OPC_DISABLE);
	if (ret) {
		return ret;
	}

	ret = rswitch3_etha_change_mode(dev, port_id, EAMC_OPC_OPERATION);
	if (ret) {
		return ret;
	}

	ret = rswitch3_etha_wait_link_verification(dev, port_id);
	if (ret) {
		LOG_ERR("Port %u: link verification (MLVC) failed", port_id);
		return ret;
	}

	LOG_INF("rswitch3_etha_wait_link_verification successful");

	sys_write32(EATDQC_DISABLE_CUT_THROUGH, etha_base + EATDQC);

	rswitch3_etha_cbs_set_link(dev, port_id, link_mbps);

	return 0;
}

static void rswitch3_phys_port_link_changed(const struct device *phy_dev,
					    struct phy_link_state *state, void *user_data)
{
	const struct rswitch3_phys_port_ctx *ctx = user_data;
	struct rswitch3_data *data = ctx->rswitch_dev->data;
	int ret;

	ARG_UNUSED(phy_dev);

	LOG_INF("rswitch_port: %d, link up: %d, speed: %d", ctx->port_id, state->is_up,
		state->speed);

	if (!state->is_up) {
		/*
		 * Close forwarding first so MFWD stops routing new traffic
		 * into this port before its MAC link is forced down.
		 */
		rswitch3_update_forwarding_for_link(ctx->rswitch_dev, ctx->port_id, false);
	}

	/* The ETHA leaves OPERATION meanwhile: no CBS update may write to it. */
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = rswitch3_set_link_state(ctx->rswitch_dev, ctx->port_id, state);
	k_mutex_unlock(&data->lock);
	if (ret) {
		LOG_ERR("Port %u: failed to update MAC link state (err %d)", ctx->port_id, ret);
		return;
	}

	if (state->is_up) {
		if (ctx->pcs_dev) {
			ret = phy_configure_link(ctx->pcs_dev, state->speed, 0);
			if (ret) {
				LOG_ERR("Port %u: failed to bring up PCS for speed 0x%x (err %d)",
					ctx->port_id, state->speed, ret);
				return;
			}
		}

		rswitch3_update_forwarding_for_link(ctx->rswitch_dev, ctx->port_id, true);
	}

	if (ctx->port_net_dev != NULL) {
		rswitch3_set_carrier(net_if_lookup_by_dev(ctx->port_net_dev), state->is_up);
	}
}

static void rswitch3_wire_physical_port(const struct device *dev, uint32_t port_id,
					const struct device *phy_dev, const struct device *pcs_dev)
{
	struct rswitch3_data *data = dev->data;
	struct rswitch3_phys_port_ctx *ctx = &data->phys_ports[port_id];

	if (!device_is_ready(phy_dev)) {
		LOG_ERR("Port %u: external PHY device not ready, link will not be wired up",
			port_id);
		return;
	}

	if (pcs_dev && !device_is_ready(pcs_dev)) {
		LOG_ERR("Port %u: PCS channel device not ready, link will not be wired up",
			port_id);
		return;
	}

	*ctx = (struct rswitch3_phys_port_ctx){
		.rswitch_dev = dev,
		.pcs_dev = pcs_dev,
		.port_id = port_id,
	};

	phy_link_callback_set(phy_dev, rswitch3_phys_port_link_changed, ctx);
}

static int __maybe_unused rswitch3_init_tsnes_port(const struct device *dev, uint32_t rswitch_port,
						   const struct device *tsnes_dev,
						   const uint8_t *mac_addr, uint32_t fwd_mask)
{
	struct rswitch3_data *data = dev->data;
	struct rswitch3_internal_port *ip = &data->internal_ports[rswitch_port];
	uint32_t ready_ports;
	int ret;

	/* Initialize the internal ETHA port connected to the TSN-ES */
	ret = rswitch3_etha_hw_init_tsn_internal(dev, rswitch_port, mac_addr);
	if (ret) {
		LOG_ERR("Agent %u: internal ETHA init for %s failed (err %d)", rswitch_port,
			tsnes_dev->name, ret);
		return ret;
	}

	LOG_INF("Agent %u: internal port for %s, MAC %02x:%02x:%02x:%02x:%02x:%02x, "
		"forward-ports mask 0x%x",
		rswitch_port, tsnes_dev->name, mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3],
		mac_addr[4], mac_addr[5], fwd_mask);

	k_mutex_lock(&data->lock, K_FOREVER);

	ip->tsnes_dev = tsnes_dev;
	ip->fwd_mask = fwd_mask;

	/*
	 * Only open forwarding to external ports that already have a
	 * confirmed physical link; any port still down stays closed until
	 * rswitch3_phys_port_link_changed() sees it come up, so MFWD never
	 * forwards into a port whose MAC link is down.
	 */
	ready_ports = fwd_mask & data->port_link_mask;
	if (ready_ports != 0U) {
		rswitch3_enable_tsn_forwarding(dev, rswitch_port, ready_ports);
	}

	rswitch3_update_tsnes_carrier(data, ip);

	k_mutex_unlock(&data->lock);

	return 0;
}

/*
 * A TSN-ES net_if is initialized after this driver, so rswitch3_set_carrier()
 * skips link changes reported before its ethernet_init(). Apply the current
 * link state once the net_if is brought up.
 */
static void rswitch3_iface_event_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
					 struct net_if *iface)
{
	struct rswitch3_data *data = CONTAINER_OF(cb, struct rswitch3_data, iface_event_cb);
	const struct device *if_dev = net_if_get_device(iface);
	uint32_t agent;

	ARG_UNUSED(mgmt_event);

	k_mutex_lock(&data->lock, K_FOREVER);

	for (agent = 0U; agent < RSWITCH3_NUM_AGENTS; agent++) {
		const struct rswitch3_internal_port *ip = &data->internal_ports[agent];

		if ((ip->tsnes_dev != NULL) && (ip->tsnes_dev == if_dev)) {
			rswitch3_update_tsnes_carrier(data, ip);
		}
	}

	k_mutex_unlock(&data->lock);
}

static int rswitch3_coma_init(const struct device *dev)
{
	int ret;

	/* Request the shared buffer pool used by the forwarding engine */
	if (!(rswitch3_read(dev, CABPIRM) & CABPIRM_BPR)) {
		rswitch3_write(dev, CABPIRM, CABPIRM_BPIOG);

		ret = rswitch3_reg_wait(dev, CABPIRM, CABPIRM_BPR, CABPIRM_BPR);
		if (ret) {
			LOG_ERR("Timeout waiting for buffer pool configuration");
			return ret;
		}
	}

	rswitch3_write(dev, CABPPFLC0, CABPPFLC_INIT_VALUE);

	return 0;
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
static int rswitch3_vlan_table_write(const struct device *dev, uint16_t vid, bool del)
{
	int ret;

	rswitch3_write(dev, FWVLANTL0,
		       del ? FWVLANTL0_VLANED : FWVLANTL0_VLANSLL | FWVLANTL0_VLANHLDL);
	rswitch3_write(dev, FWVLANTL1, FIELD_PREP(FWVLANTL1_VLANVIDL, vid));
	rswitch3_write(dev, FWVLANTL2, 0U);
	rswitch3_write(dev, FWVLANTL3, 0U);
	rswitch3_write(dev, FWVLANTL4,
		       FIELD_PREP(FWVLANTL4_VLANSLVL, GENMASK(RSWITCH3_NUM_AGENTS - 1, 0)));
	rswitch3_write(dev, FWVLANTL5, 0U);
	rswitch3_write(dev, FWVLANTL6(0), 0U);
	rswitch3_write(dev, FWVLANTL6(1), 0U);
	rswitch3_write(dev, FWVLANTL7,
		       FIELD_PREP(FWVLANTL7_VLANDVL,
				  GENMASK(RSWITCH3_NUM_AGENTS - 1, RSWITCH3_NUM_AGENTS - 2)));

	ret = rswitch3_reg_wait(dev, FWVLANTLR, FWVLANTLR_VLANTL, 0);
	if (ret) {
		return ret;
	}

	if ((rswitch3_read(dev, FWVLANTLR) & FWVLANTLR_FAILED) != 0U) {
		LOG_ERR("VLAN %u: %s failed (0x%08x)", vid, del ? "delete" : "learn",
			rswitch3_read(dev, FWVLANTLR));
		return -EIO;
	}

	return 0;
}

/*
 * Returns -ENOSPC when the table is full, or when the VLAN has no entry yet and
 * new_entry is false. Called with data->lock held, or at init.
 */
static int rswitch3_vlan_filter_add(const struct device *dev, uint16_t vid, bool new_entry)
{
	struct rswitch3_data *data = dev->data;
	struct rswitch3_vlan_filter_entry *entry = NULL;
	int ret;

	for (uint32_t i = 0U; i < ARRAY_SIZE(data->vlan_filter); i++) {
		struct rswitch3_vlan_filter_entry *e = &data->vlan_filter[i];

		if ((e->users != 0U) && (e->vid == vid)) {
			e->users++;
			return 0;
		}

		if ((e->users == 0U) && (entry == NULL)) {
			entry = e;
		}
	}

	if ((entry == NULL) || !new_entry) {
		return -ENOSPC;
	}

	ret = rswitch3_vlan_table_write(dev, vid, false);
	if (ret == 0) {
		entry->vid = vid;
		entry->users = 1U;
	}

	return ret;
}

/* Returns -ENOENT when the VLAN is not in the table. Called with data->lock held. */
static int rswitch3_vlan_filter_remove(const struct device *dev, uint16_t vid)
{
	struct rswitch3_data *data = dev->data;

	for (uint32_t i = 0U; i < ARRAY_SIZE(data->vlan_filter); i++) {
		struct rswitch3_vlan_filter_entry *e = &data->vlan_filter[i];

		if ((e->users == 0U) || (e->vid != vid)) {
			continue;
		}

		e->users--;
		if (e->users != 0U) {
			return 0;
		}

		return rswitch3_vlan_table_write(dev, vid, true);
	}

	return -ENOENT;
}

static int rswitch3_vlan_filter_init(const struct device *dev)
{
	int ret;

	rswitch3_write(dev, FWVLANTIM, FWVLANTIM_VLANTIOG);
	ret = rswitch3_reg_wait(dev, FWVLANTIM, FWVLANTIM_VLANTR, FWVLANTIM_VLANTR);
	if (ret) {
		LOG_ERR("Timeout waiting for VLAN table initialization");
		return ret;
	}

	rswitch3_modify(dev, FWGC, FWGC_SVM, FIELD_PREP(FWGC_SVM, FWGC_SVM_CTAG));

	/* Never removed: untagged frames always reach the port net_ifs. */
	return rswitch3_vlan_filter_add(dev, RSWITCH3_UNTAGGED_VID, true);
}
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER */

static int rswitch3_fwd_init(const struct device *dev)
{
	uint32_t all_ports_mask = GENMASK(RSWITCH3_NUM_AGENTS - 1, 0);
	int i, ret;

	/* Start with an empty forwarding configuration instead of relying on HW reset state */
	for (i = 0; i < RSWITCH3_NUM_AGENTS; i++) {
		rswitch3_write(dev, FWPC0(i), 0);
		rswitch3_write(dev, FWPC1(i), FIELD_PREP(FWCP1_LTHFW, all_ports_mask));
		rswitch3_write(dev, FWPC2(i), FIELD_PREP(FWPC2_LTWFM, all_ports_mask));
		rswitch3_write(dev, FWPBFC(i), 0);
		rswitch3_write(dev, FWPBFC1(i), 0);
	}

	rswitch3_write(dev, FWMACTIM, FWMACTIM_MACTIOG);
	ret = rswitch3_reg_wait(dev, FWMACTIM, FWMACTIM_MACTR, FWMACTIM_MACTR);
	if (ret) {
		LOG_ERR("Timeout waiting for MAC table initialization");
		return ret;
	}

	if (RSWITCH3_HW_RX_FILTER) {
		rswitch3_modify(dev, FWGC, FWGC_LTWUFRP,
				FIELD_PREP(FWGC_LTWUFRP, FWGC_LTWUFRP_MAX));
	}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
	ret = rswitch3_vlan_filter_init(dev);
	if (ret) {
		return ret;
	}
#endif

	return 0;
}

/*
 * Every gateway source is merged onto one interrupt line. The line is level
 * sensitive, so a source with no handler here would keep it asserted. Mask
 * both engines at switch init, then let each gateway unmask its own engine
 * as it comes up.
 */
#define RSW3_INTC_GWDIS_BITS(gw)   (GENMASK(7, 0) << ((gw) * 8U))
#define RSW3_INTC_GWTSDIS_BITS(gw) (GENMASK(1, 0) << (16U + (gw) * 2U))
#define RSW3_INTC_GWCA_BITS(gw)    (RSW3_INTC_GWDIS_BITS(gw) | RSW3_INTC_GWTSDIS_BITS(gw))
#define RSW3_INTC_GWCA_ALL         (RSW3_INTC_GWCA_BITS(0) | RSW3_INTC_GWCA_BITS(1))

/* Masks the gateways and every ETHA, called once before any of them starts. */
static void rswitch3_mask_merged_interrupts(const struct device *dev)
{
	const struct rswitch3_config *cfg = dev->config;

	sys_write32(sys_read32(cfg->intc_gwca_cr_mask) | RSW3_INTC_GWCA_ALL,
		    cfg->intc_gwca_cr_mask);
	sys_write32(sys_read32(cfg->intc_etha_cr_mask) | RSW3_INTC_ETHA_ALL,
		    cfg->intc_etha_cr_mask);
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_GWCA)
/* The switch has to be up before a gateway, and a gateway before a port attaches. */
BUILD_ASSERT(CONFIG_ETH_RENESAS_RSWITCH3_INIT_PRIORITY <
			     CONFIG_ETH_RENESAS_RSWITCH3_GWCA_INIT_PRIORITY &&
		     CONFIG_ETH_RENESAS_RSWITCH3_GWCA_INIT_PRIORITY < CONFIG_ETH_INIT_PRIORITY,
	     "init priority order must be switch < gateway < port");

/* Clears the bits of this gateway's own channel, called once it reaches operation. */
static void rswitch3_unmask_gwca_interrupts(const struct device *gw)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	const struct rswitch3_config *cfg = gw_cfg->rswitch_dev->config;
	uint32_t bits = RSW3_INTC_GWCA_BITS(gw_cfg->instance);

	sys_write32(sys_read32(cfg->intc_gwca_cr_mask) & ~bits, cfg->intc_gwca_cr_mask);
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
/* The gPTP timer is clocked through the switch module clock the switch enables. */
BUILD_ASSERT(CONFIG_ETH_RENESAS_RSWITCH3_INIT_PRIORITY < CONFIG_PTP_CLOCK_INIT_PRIORITY,
	     "the switch must come up before the PTP clock");
#endif

/*
 * GWCA (Gateway CPU Agent) core.
 *
 * A gateway is a device of its own. Its register window is at a fixed offset
 * inside the parent switch register block.
 */
static inline uint32_t rswitch3_gwca_read(const struct device *gw, uint32_t offs)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;

	return rswitch3_read(gw_cfg->rswitch_dev, gw_cfg->reg_base + offs);
}

static inline void rswitch3_gwca_write(const struct device *gw, uint32_t offs, uint32_t val)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;

	rswitch3_write(gw_cfg->rswitch_dev, gw_cfg->reg_base + offs, val);
}

static inline void rswitch3_gwca_modify(const struct device *gw, uint32_t offs, uint32_t clear,
					uint32_t set)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;

	rswitch3_modify(gw_cfg->rswitch_dev, gw_cfg->reg_base + offs, clear, set);
}

static inline int rswitch3_gwca_reg_wait(const struct device *gw, uint32_t offs, uint32_t mask,
					 uint32_t expected)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;

	return rswitch3_reg_wait(gw_cfg->rswitch_dev, gw_cfg->reg_base + offs, mask, expected);
}

static inline struct rswitch3_gwca_tx_slot *
rswitch3_gwca_tx_ring(const struct rswitch3_gwca_config *gw_cfg, uint32_t txq)
{
	return &gw_cfg->tx_rings[txq * gw_cfg->tx_ring_size];
}

static inline uint8_t *rswitch3_gwca_tx_buf(const struct rswitch3_gwca_config *gw_cfg, uint32_t txq,
					    uint32_t idx)
{
	return &gw_cfg->tx_bufs[(txq * gw_cfg->tx_ring_size + idx) * RSWITCH3_GWCA_FRAME_BUF_SIZE];
}

static inline struct rswitch3_gwca_rx_slot *
rswitch3_gwca_rx_ring(const struct rswitch3_gwca_config *gw_cfg, uint32_t row)
{
	return &gw_cfg->rx_rings[row * gw_cfg->rx_ring_size];
}

static inline uint8_t *rswitch3_gwca_rx_buf(const struct rswitch3_gwca_config *gw_cfg, uint32_t row,
					    uint32_t idx)
{
	return &gw_cfg->rx_bufs[(row * gw_cfg->rx_ring_size + idx) * RSWITCH3_GWCA_FRAME_BUF_SIZE];
}

/* Cache maintenance around GWCA DMA, unless DMA is coherent or buffers are uncached. */
#define RSWITCH3_GWCA_CACHE_OPS                                                                    \
	(IS_ENABLED(CONFIG_ETH_RENESAS_RSWITCH3_GWCA_ENABLE_DMA_CACHE_OPS) &&                      \
	 !IS_ENABLED(CONFIG_NOCACHE_MEMORY))

static inline void rswitch3_gwca_dcache_flush(const void *addr, size_t size)
{
	if (RSWITCH3_GWCA_CACHE_OPS) {
		sys_cache_data_flush_range((void *)addr, size);
	}
}

static inline void rswitch3_gwca_dcache_invalidate(const void *addr, size_t size)
{
	if (RSWITCH3_GWCA_CACHE_OPS) {
		sys_cache_data_flush_and_invd_range((void *)addr, size);
	}
}

static void rswitch3_gwca_desc_set_addr(struct rswitch3_gwca_desc *desc, uintptr_t addr)
{
	desc->addr_lo = (uint32_t)addr;
	desc->addr_hi = (uint8_t)((uint64_t)addr >> 32);
}

static int rswitch3_gwca_change_mode(const struct device *gw, enum rsw3_gwca_mode mode)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	int ret;

	if (!rswitch3_agent_clock_is_enabled(gw_cfg->rswitch_dev, gw_cfg->agent)) {
		rswitch3_agent_clock_ctrl(gw_cfg->rswitch_dev, gw_cfg->agent, true);
	}

	rswitch3_gwca_write(gw, GWMC, mode);

	ret = rswitch3_gwca_reg_wait(gw, GWMS, GWMS_OPS_MASK, mode);

	if (mode == GWMC_OPC_DISABLE) {
		rswitch3_agent_clock_ctrl(gw_cfg->rswitch_dev, gw_cfg->agent, false);
	}

	return ret;
}

static int rswitch3_gwca_mcast_table_reset(const struct device *gw)
{
	rswitch3_gwca_write(gw, GWMTIRM, GWMTIRM_MTIOG);

	return rswitch3_gwca_reg_wait(gw, GWMTIRM, GWMTIRM_MTR, GWMTIRM_MTR);
}

static int rswitch3_gwca_axi_ram_reset(const struct device *gw)
{
	rswitch3_gwca_write(gw, GWARIRM, GWARIRM_ARIOG);

	return rswitch3_gwca_reg_wait(gw, GWARIRM, GWARIRM_ARR, GWARIRM_ARR);
}

static void rswitch3_gwca_linkfix_init(const struct device *gw)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	uint32_t num_queues = gw_cfg->num_ports * (gw_cfg->num_tx_queues + 1U);
	int i;

	for (i = 0; i < num_queues; i++) {
		gw_cfg->linkfix_table[i].type = RSWITCH3_GWCA_DESC_EOS;
	}
	rswitch3_gwca_dcache_flush(gw_cfg->linkfix_table,
				   num_queues * sizeof(*gw_cfg->linkfix_table));

	/* GWDCBAC1 = lower 32 bits, GWDCBAC0 = upper 32 bits of the table's DMA address. */
	rswitch3_gwca_write(gw, GWDCBAC1, (uint32_t)(uintptr_t)gw_cfg->linkfix_table);
	rswitch3_gwca_write(gw, GWDCBAC0,
			    (uint32_t)((uint64_t)(uintptr_t)gw_cfg->linkfix_table >> 32));
}

static void rswitch3_gwca_tx_queue_format(const struct device *gw, uint32_t txq)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_tx_queue *q = &gw_cfg->tx_queues[txq];
	size_t ring_bytes;
	uint32_t i;

	q->ring = rswitch3_gwca_tx_ring(gw_cfg, txq);
	q->bufs = rswitch3_gwca_tx_buf(gw_cfg, txq, 0);
	ring_bytes = gw_cfg->tx_ring_size * sizeof(*q->ring);

	memset(q->ring, 0, ring_bytes);

	for (i = 0; i < gw_cfg->tx_ring_size; i++) {
		struct rswitch3_gwca_tx_slot *slot = &q->ring[i];
		struct rswitch3_gwca_tx_slot *next = &q->ring[(i + 1) % gw_cfg->tx_ring_size];

		rswitch3_gwca_desc_set_addr(
			&slot->desc.hdr, (uintptr_t)(q->bufs + i * RSWITCH3_GWCA_FRAME_BUF_SIZE));
		slot->desc.hdr.type = RSWITCH3_GWCA_DESC_EEMPTY;

		/* Last slot links back to the first, so the ring is cyclic. */
		rswitch3_gwca_desc_set_addr(&slot->link.hdr, (uintptr_t)next);
		slot->link.hdr.type = RSWITCH3_GWCA_DESC_LINKFIX;
	}

	rswitch3_gwca_dcache_flush(q->ring, ring_bytes);

	rswitch3_gwca_desc_set_addr(&gw_cfg->linkfix_table[q->index], (uintptr_t)q->ring);
	gw_cfg->linkfix_table[q->index].type = RSWITCH3_GWCA_DESC_LINKFIX;
	rswitch3_gwca_dcache_flush(&gw_cfg->linkfix_table[q->index],
				   sizeof(gw_cfg->linkfix_table[0]));

	/* No TX data interrupt: a completed slot reads back as FEMPTY, which is
	 * both "free" for SW and a terminate descriptor for HW, so nothing needs
	 * reaping. The queue of traffic class tc gets chain priority tc.
	 */
	rswitch3_gwca_write(gw, GWDCC_OFFS(q->index),
			    GWDCC_BALR | GWDCC_DCP(txq % gw_cfg->num_tx_queues) | GWDCC_DQT |
				    GWDCC_EDE);
}

static void rswitch3_gwca_rx_desc_arm(struct rswitch3_gwca_rx_queue *q, uint32_t idx)
{
	struct rswitch3_gwca_rx_desc *desc = &q->ring[idx].desc;
	uint8_t *buf = q->bufs + idx * RSWITCH3_GWCA_FRAME_BUF_SIZE;

	/* The stack may have written into a lent buffer (header rewrites):
	 * write back and drop those lines before HW DMAs into it again.
	 */
	rswitch3_gwca_dcache_invalidate(buf, RSWITCH3_GWCA_FRAME_BUF_SIZE);

	desc->hdr.size = RSWITCH3_GWCA_FRAME_BUF_SIZE - RSWITCH3_GWCA_RX_HEADROOM;
	rswitch3_gwca_desc_set_addr(&desc->hdr, (uintptr_t)(buf + RSWITCH3_GWCA_RX_HEADROOM));
	desc->meta_lo = 0;
	desc->meta_hi = RSWITCH3_GWCA_META_SPN(q->port_id);
	desc->tsns = 0;
	desc->tss = 0;
	desc->hdr.type = RSWITCH3_GWCA_DESC_FEMPTY | RSWITCH3_GWCA_DESC_DIE;

	rswitch3_gwca_dcache_flush(desc, sizeof(*desc));
}

static void rswitch3_gwca_rx_queue_format(const struct device *gw, uint32_t row)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_data *gw_data = gw->data;
	struct rswitch3_gwca_rx_queue *q = &gw_cfg->rx_queues[row];
	uint32_t i;

	q->ring = rswitch3_gwca_rx_ring(gw_cfg, row);
	q->bufs = rswitch3_gwca_rx_buf(gw_cfg, row, 0);

	memset(q->ring, 0, gw_cfg->rx_ring_size * sizeof(*q->ring));

	for (i = 0; i < gw_cfg->rx_ring_size; i++) {
		struct rswitch3_gwca_rx_slot *slot = &q->ring[i];
		struct rswitch3_gwca_rx_slot *next = &q->ring[(i + 1) % gw_cfg->rx_ring_size];

		/* Last slot links back to the first, so the ring is cyclic. */
		rswitch3_gwca_desc_set_addr(&slot->link.hdr, (uintptr_t)next);
		slot->link.hdr.type = RSWITCH3_GWCA_DESC_LINKFIX;
		rswitch3_gwca_dcache_flush(&slot->link, sizeof(slot->link));

		rswitch3_gwca_rx_desc_arm(q, i);
	}

	rswitch3_gwca_desc_set_addr(&gw_cfg->linkfix_table[q->index], (uintptr_t)q->ring);
	gw_cfg->linkfix_table[q->index].type = RSWITCH3_GWCA_DESC_LINKFIX;
	rswitch3_gwca_dcache_flush(&gw_cfg->linkfix_table[q->index],
				   sizeof(gw_cfg->linkfix_table[0]));

	rswitch3_gwca_write(gw, GWDCC_OFFS(q->index), GWDCC_BALR | GWDCC_ETS | GWDCC_EDE);
	/* One TPDEMIMC register per chain holds a field for each engine, so only
	 * this engine's field may change.
	 */
	rswitch3_modify(gw_cfg->rswitch_dev, TPDEMIMC(q->index),
			TPDEMIMC_GDICM(gw_cfg->instance, 0xf),
			TPDEMIMC_GDICM(gw_cfg->instance, q->index % RSWITCH3_GWCA_NUM_IRQS));
	rswitch3_gwca_write(gw, GWIDC(q->index), CONFIG_ETH_RENESAS_RSWITCH3_GWCA_RX_IRQ_DELAY);
	gw_data->rx_irq_mask[q->index / 32U] |= GWCA_Q_BIT(q->index);
}

/* Returns the first of the num_tx_queues TX queues of the port, one per traffic class. */
static struct rswitch3_gwca_tx_queue *rswitch3_gwca_tx_queue_alloc(const struct device *gw,
								   uint32_t port_id)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_data *gw_data = gw->data;
	uint8_t row;
	uint32_t first;

	if (port_id >= RSWITCH3_NUM_AGENTS) {
		return NULL;
	}

	row = gw_data->port_row[port_id];
	if (row == RSWITCH3_GWCA_ROW_INVALID) {
		return NULL;
	}

	first = row * gw_cfg->num_tx_queues;
	for (uint32_t txq = first; txq < first + gw_cfg->num_tx_queues; txq++) {
		struct rswitch3_gwca_tx_queue *q = &gw_cfg->tx_queues[txq];

		if (!q->used) {
			q->index = txq;
			q->port_id = port_id;
			q->cur = 0;
			rswitch3_gwca_tx_queue_format(gw, txq);
			/* Publish the queue only once its ring is formatted. */
			barrier_dmem_fence_full();
			q->used = true;
		}
	}

	return &gw_cfg->tx_queues[first];
}

static struct rswitch3_gwca_rx_queue *rswitch3_gwca_rx_queue_alloc(const struct device *gw,
								   uint32_t port_id,
								   rswitch_gwca_rx_cb_t rx_cb,
								   void *user_data)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_data *gw_data = gw->data;
	uint8_t row;
	struct rswitch3_gwca_rx_queue *q;

	if (port_id >= RSWITCH3_NUM_AGENTS) {
		return NULL;
	}

	row = gw_data->port_row[port_id];
	if (row == RSWITCH3_GWCA_ROW_INVALID) {
		return NULL;
	}

	q = &gw_cfg->rx_queues[row];
	if (!q->used) {
		/* After the TX queues of every port */
		q->index = gw_cfg->num_ports * gw_cfg->num_tx_queues + row;
		q->port_id = port_id;
		q->cur = 0;
		q->rx_cb = rx_cb;
		q->rx_cb_user_data = user_data;
		q->lent = &gw_cfg->rx_lent[row * ATOMIC_BITMAP_SIZE(gw_cfg->rx_ring_size)];
		memset(q->lent, 0, ATOMIC_BITMAP_SIZE(gw_cfg->rx_ring_size) * sizeof(atomic_t));
		rswitch3_gwca_rx_queue_format(gw, row);
		/* The RX thread polls a queue as soon as it reads used, so publish it
		 * only once its ring is formatted, and enable its interrupt after that.
		 */
		barrier_dmem_fence_full();
		q->used = true;
		rswitch3_gwca_write(gw, GWDIE(q->index), GWCA_Q_BIT(q->index));
	}

	return q;
}

/* The stack is done with a lent buffer: give the slot back to hardware. */
static void rswitch3_gwca_rx_buf_release(const struct device *gw, struct net_buf *buf)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_data *gw_data = gw->data;
	struct rswitch3_gwca_rx_buf_meta *meta = &gw_cfg->rx_buf_meta[net_buf_id(buf)];
	struct rswitch3_gwca_rx_queue *q = meta->q;

	rswitch3_gwca_rx_desc_arm(q, meta->idx);
	atomic_clear_bit(q->lent, meta->idx);

	net_buf_destroy(buf);

	/* The poll loop may be parked on this slot. */
	k_sem_give(&gw_data->rx_sem);
}

/*
 * Hands every completed frame to rx_cb without copying; at most one ring's
 * worth per call. A slot whose buffer is still lent to the stack stops the
 * walk (HW cannot have refilled it either), and is resumed from the destroy
 * callback.
 */
static void rswitch3_gwca_rx_poll(const struct device *gw, struct rswitch3_gwca_rx_queue *q)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	uint32_t i;

	for (i = 0; i < gw_cfg->rx_ring_size; i++) {
		uint32_t idx = q->cur;
		struct rswitch3_gwca_rx_desc *desc = &q->ring[idx].desc;
		struct rswitch3_gwca_rx_buf_meta *meta;
		const struct net_ptp_time *tsp = NULL;
		struct net_ptp_time ts = {0};
		struct net_buf *buf = NULL;
		uint32_t len = 0;

		if (atomic_test_bit(q->lent, idx)) {
			break;
		}

		rswitch3_gwca_dcache_invalidate(desc, sizeof(*desc));

		if ((desc->hdr.type & RSWITCH3_GWCA_DESC_TYPE_MASK) != RSWITCH3_GWCA_DESC_FSINGLE) {
			break;
		}

		q->cur = (idx + 1) % gw_cfg->rx_ring_size;

		/* Drop frames whose descriptor reports an AXI, data size or frame error. */
		if (((desc->hdr.type & RSWITCH3_GWCA_DESC_ERR_MASK) == 0U) && (q->rx_cb != NULL)) {
			len = MIN(desc->hdr.size,
				  RSWITCH3_GWCA_FRAME_BUF_SIZE - RSWITCH3_GWCA_RX_HEADROOM);
			buf = net_buf_alloc_with_data(gw_cfg->rx_buf_pool,
						      q->bufs + idx * RSWITCH3_GWCA_FRAME_BUF_SIZE +
							      RSWITCH3_GWCA_RX_HEADROOM,
						      len, K_NO_WAIT);
		}

		if (buf == NULL) {
			/* Error frame, no consumer or no net_buf header: drop it. */
			rswitch3_gwca_rx_desc_arm(q, idx);
			continue;
		}

		rswitch3_gwca_dcache_invalidate(buf->data, len);

		meta = &gw_cfg->rx_buf_meta[net_buf_id(buf)];
		meta->q = q;
		meta->idx = idx;
		if (IS_ENABLED(CONFIG_ETH_RENESAS_RSWITCH3_PTP) &&
		    ((desc->tsns & RSWITCH3_GWCA_TSNS_TSV) != 0U)) {
			ts.second = desc->tss;
			ts.nanosecond = desc->tsns & RSWITCH3_GWCA_TSNS_MASK;
			tsp = &ts;
		}

		/* Mark before the callback: it may free the buffer synchronously. */
		atomic_set_bit(q->lent, idx);

		q->rx_cb(gw_cfg->rswitch_dev, q->port_id, buf, tsp, q->rx_cb_user_data);
	}
}

static void rswitch3_gwca_rx_thread(void *arg1, void *arg2, void *arg3)
{
	const struct device *gw = (const struct device *)arg1;
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_data *gw_data = gw->data;
	uint32_t i;

	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (1) {
		/* Given by the ISR. No timeout poll is needed: GWDIS latches a frame
		 * that lands while its queue is masked, and the unmask below raises
		 * the interrupt for it.
		 */
		(void)k_sem_take(&gw_data->rx_sem, K_FOREVER);

		for (i = 0; i < gw_cfg->num_ports; i++) {
			if (gw_cfg->rx_queues[i].used) {
				rswitch3_gwca_rx_poll(gw, &gw_cfg->rx_queues[i]);
			}
		}

		/* Unmask only now: frames that landed while masked have already
		 * latched GWDIS, so the ISR fires again straight away.
		 */
		for (i = 0U; i < RSWITCH3_GWCA_NUM_DI_REGS; i++) {
			if (gw_data->rx_irq_mask[i] != 0U) {
				rswitch3_gwca_write(gw, GWDIE(i * 32U), gw_data->rx_irq_mask[i]);
			}
		}
	}
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
static void rswitch3_gwca_ts_desc_arm(struct rswitch3_gwca_ts_desc *desc)
{
	desc->hdr.size = 0;
	rswitch3_gwca_desc_set_addr(&desc->hdr, 0);
	desc->tsns = 0;
	desc->tss = 0;
	desc->hdr.type = RSWITCH3_GWCA_DESC_FEMPTY_ND | RSWITCH3_GWCA_DESC_DIE;

	rswitch3_gwca_dcache_flush(desc, sizeof(*desc));
}

/*
 * Hands the TX timestamps the gateway wrote back to the stack, then gives up
 * on those that never came (frame dropped, link down). Runs from the TS
 * interrupt, and every RSWITCH3_GWCA_TS_POLL_MS while timestamps are
 * outstanding, so that a lost interrupt only delays a timestamp.
 */
static void rswitch3_gwca_ts_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct rswitch3_gwca_data *gw_data =
		CONTAINER_OF(dwork, struct rswitch3_gwca_data, ts_work);
	const struct device *gw = gw_data->dev;
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	uint32_t now = k_uptime_get_32();
	uint32_t inflight = 0U;
	k_spinlock_key_t key;
	uint32_t i;

	for (i = 0U; i < RSWITCH3_GWCA_TS_RING_SIZE; i++) {
		struct rswitch3_gwca_ts_desc *desc = &gw_cfg->ts_ring[gw_data->ts_cur].desc;
		struct net_pkt *pkt = NULL;
		uint32_t tsun;
		uint32_t spn;

		rswitch3_gwca_dcache_invalidate(desc, sizeof(*desc));

		if ((desc->hdr.type & RSWITCH3_GWCA_DESC_TYPE_MASK) != RSWITCH3_GWCA_DESC_FSINGLE) {
			break;
		}

		tsun = FIELD_GET(RSWITCH3_GWCA_TS_TSUN_MASK, desc->hdr.addr_lo);
		spn = FIELD_GET(RSWITCH3_GWCA_TS_SPN_MASK, desc->hdr.addr_lo);
		if ((spn == gw_cfg->agent) && (tsun < RSWITCH3_GWCA_TS_SLOTS)) {
			key = k_spin_lock(&gw_data->tx_lock);
			pkt = gw_data->ts_pkt[tsun];
			if (pkt != NULL) {
				gw_data->ts_pkt[tsun] = NULL;
				gw_data->ts_inflight--;
			}
			k_spin_unlock(&gw_data->tx_lock, key);
		}

		if (pkt != NULL) {
			pkt->timestamp.second = desc->tss;
			pkt->timestamp.nanosecond = desc->tsns & RSWITCH3_GWCA_TSNS_MASK;
			net_if_add_tx_timestamp(pkt);
			net_pkt_unref(pkt);
		}

		/* One descriptor per cache line, so it can be re-armed on its own. */
		rswitch3_gwca_ts_desc_arm(desc);
		gw_data->ts_cur = (gw_data->ts_cur + 1U) % RSWITCH3_GWCA_TS_RING_SIZE;
	}

	for (i = 0U; i < RSWITCH3_GWCA_TS_SLOTS; i++) {
		struct net_pkt *pkt = NULL;

		key = k_spin_lock(&gw_data->tx_lock);
		if ((gw_data->ts_pkt[i] != NULL) &&
		    ((now - gw_data->ts_sent_ms[i]) >= RSWITCH3_GWCA_TS_TIMEOUT_MS)) {
			pkt = gw_data->ts_pkt[i];
			gw_data->ts_pkt[i] = NULL;
			gw_data->ts_inflight--;
		}
		inflight = gw_data->ts_inflight;
		k_spin_unlock(&gw_data->tx_lock, key);

		if (pkt != NULL) {
			LOG_DBG("GWCA%u: TX timestamp %u timed out", gw_cfg->instance, i);
			net_pkt_unref(pkt);
		}
	}

	if (inflight != 0U) {
		k_work_schedule(dwork, K_MSEC(RSWITCH3_GWCA_TS_POLL_MS));
	}
}

/* All timers the ports of this gateway capture with go to one TS chain. */
static void rswitch3_gwca_ts_init(const struct device *gw)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_data *gw_data = gw->data;
	struct rswitch3_gwca_ts_slot *ring = gw_cfg->ts_ring;
	uint32_t t;
	uint32_t i;

	k_work_init_delayable(&gw_data->ts_work, rswitch3_gwca_ts_work_handler);

	if (gw_cfg->ts_timers == 0U) {
		return;
	}

	memset(ring, 0, RSWITCH3_GWCA_TS_RING_SIZE * sizeof(*ring));

	for (i = 0U; i < RSWITCH3_GWCA_TS_RING_SIZE; i++) {
		struct rswitch3_gwca_ts_slot *next = &ring[(i + 1U) % RSWITCH3_GWCA_TS_RING_SIZE];

		/* Last slot links back to the first, so the ring is cyclic. */
		rswitch3_gwca_desc_set_addr(&ring[i].link.hdr, (uintptr_t)next);
		ring[i].link.hdr.type = RSWITCH3_GWCA_DESC_LINKFIX;
		rswitch3_gwca_dcache_flush(&ring[i].link, sizeof(ring[i].link));

		rswitch3_gwca_ts_desc_arm(&ring[i].desc);
	}

	/* GWTDCAC1 = lower 32 bits, GWTDCAC0 = upper bits of the chain address. */
	rswitch3_gwca_write(gw, GWTDCAC1(RSWITCH3_GWCA_TS_CHAIN), (uint32_t)(uintptr_t)ring);
	rswitch3_gwca_write(gw, GWTDCAC0(RSWITCH3_GWCA_TS_CHAIN),
			    (uint32_t)((uint64_t)(uintptr_t)ring >> 32));

	for (t = 0U; t < RSWITCH3_PTP_TN; t++) {
		if ((gw_cfg->ts_timers & BIT(t)) != 0U) {
			rswitch3_gwca_write(gw, GWTSDCC(t),
					    GWTSDCC_TE | GWTSDCC_DCS(RSWITCH3_GWCA_TS_CHAIN));
		}
	}

	/* TPTEMIMC stays at reset: the TS interrupt shares the gateway data interrupt. */
	rswitch3_gwca_write(gw, GWTSDIE, BIT(RSWITCH3_GWCA_TS_CHAIN));
}
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_PTP */

/* Every gateway of this switch is merged onto one line, so each one is polled. */
static void rswitch3_gwca_isr(const struct device *dev)
{
	const struct rswitch3_config *cfg = dev->config;
	uint8_t g;

	for (g = 0; g < cfg->num_gwca; g++) {
		const struct device *gw = cfg->gwca_dev[g];
		struct rswitch3_gwca_data *gw_data = gw->data;
		bool pending = false;
		uint32_t status;
		uint32_t i;

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
		if (((const struct rswitch3_gwca_config *)gw->config)->ts_timers != 0U) {
			status = rswitch3_gwca_read(gw, GWTSDIS) & BIT(RSWITCH3_GWCA_TS_CHAIN);
			if (status != 0U) {
				/* Write-1-to-clear; ts_work drains the whole ring. */
				rswitch3_gwca_write(gw, GWTSDIS, status);
				k_work_reschedule(&gw_data->ts_work, K_NO_WAIT);
			}
		}
#endif

		/* Only RX queues raise data interrupts; rx_irq_mask has a bit for each of them. */
		for (i = 0U; i < RSWITCH3_GWCA_NUM_DI_REGS; i++) {
			/* i * 32 is the first descriptor chain held by register i */
			if (gw_data->rx_irq_mask[i] == 0U) {
				continue;
			}

			status = rswitch3_gwca_read(gw, GWDIS(i * 32U)) & gw_data->rx_irq_mask[i];
			if (status == 0U) {
				continue;
			}

			/* Mask and ack (write-1-to-clear) the RX queues just seen; the RX
			 * thread unmasks them once their rings are drained.
			 */
			rswitch3_gwca_write(gw, GWDID(i * 32U), status);
			rswitch3_gwca_write(gw, GWDIS(i * 32U), status);

			pending = true;
		}

		if (pending) {
			k_sem_give(&gw_data->rx_sem);
		}
	}
}

static void rswitch3_gwca_err_irq_setup(const struct device *gw)
{
	rswitch3_gwca_write(gw, GWEIS0, GWEI0_ERRORS);
	rswitch3_gwca_write(gw, GWEIS1, GWEI1_ERRORS);
	rswitch3_gwca_write(gw, GWEIS4, GWEI4_ERRORS);
	rswitch3_gwca_write(gw, GWEIS5, GWEI5_ERRORS);

	rswitch3_gwca_write(gw, GWEIE0, GWEI0_ERRORS);
	rswitch3_gwca_write(gw, GWEIE1, GWEI1_ERRORS);
	rswitch3_gwca_write(gw, GWEIE4, GWEI4_ERRORS);
	rswitch3_gwca_write(gw, GWEIE5, GWEI5_ERRORS);
}

static void rswitch3_gwca_err_isr(const struct device *gw)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_data *gw_data = gw->data;
	uint32_t eis0 = rswitch3_gwca_read(gw, GWEIS0) & GWEI0_ERRORS;
	uint32_t eis1 = rswitch3_gwca_read(gw, GWEIS1) & GWEI1_ERRORS;
	uint32_t eis4 = rswitch3_gwca_read(gw, GWEIS4) & GWEI4_ERRORS;
	uint32_t eis5 = rswitch3_gwca_read(gw, GWEIS5) & GWEI5_ERRORS;

	rswitch3_gwca_write(gw, GWEIS0, eis0);
	rswitch3_gwca_write(gw, GWEIS1, eis1);
	rswitch3_gwca_write(gw, GWEIS4, eis4);
	rswitch3_gwca_write(gw, GWEIS5, eis5);

	gw_data->hw_tx_errors += POPCOUNT(eis0) + POPCOUNT(eis1);
	gw_data->hw_rx_errors += POPCOUNT(eis4) + POPCOUNT(eis5);

	if ((eis0 | eis1 | eis4 | eis5) != 0U) {
		LOG_ERR_RATELIMIT("GWCA%u error: GWEIS0 0x%x GWEIS1 0x%x GWEIS4 0x%x GWEIS5 0x%x",
				  gw_cfg->instance, eis0, eis1, eis4, eis5);
	}
}

/*
 * IRQ_CONNECT() needs a compile-time instance number, which this runtime
 * ISR-registration code doesn't have -- RSWITCH3_GWCA_IRQ_INIT(inst) is
 * therefore invoked directly from the RSWITCH3_INIT(inst) macro instead of
 * from a plain function; see the #undef block at the end of this file.
 */
#define RSWITCH3_GWCA_IRQ_INIT(inst)                                                               \
	do {                                                                                       \
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, gwca_gwdis, irq),                            \
			    DT_INST_IRQ_BY_NAME(inst, gwca_gwdis, priority), rswitch3_gwca_isr,    \
			    DEVICE_DT_INST_GET(inst), 0);                                          \
		irq_enable(DT_INST_IRQ_BY_NAME(inst, gwca_gwdis, irq));                            \
	} while (0)

#define RSWITCH3_GWCA_RX_PRIO CONFIG_ETH_RENESAS_RSWITCH3_GWCA_RX_THREAD_PRIORITY

BUILD_ASSERT((RSWITCH3_GWCA_RX_PRIO >= 0) && (RSWITCH3_GWCA_RX_PRIO < CONFIG_NUM_COOP_PRIORITIES),
	     "GWCA RX thread priority must be below CONFIG_NUM_COOP_PRIORITIES");

static int rswitch3_gwca_init(const struct device *gw)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_data *gw_data = gw->data;
	uint32_t i;
	int ret;

	if (!device_is_ready(gw_cfg->rswitch_dev)) {
		LOG_ERR("GWCA%u: parent R-Switch device not ready", gw_cfg->instance);
		return -ENODEV;
	}

	gw_data->dev = gw;

	memset(gw_data->port_row, RSWITCH3_GWCA_ROW_INVALID, sizeof(gw_data->port_row));
	for (i = 0; i < gw_cfg->num_ports; i++) {
		gw_data->port_row[gw_cfg->port_ids[i]] = i;
	}

	rswitch3_modify(gw_cfg->rswitch_dev, FWPC1(gw_cfg->agent), 0, FWPC1_DDE);

	ret = rswitch3_gwca_change_mode(gw, GWMC_OPC_DISABLE);
	if (ret) {
		return ret;
	}

	ret = rswitch3_gwca_change_mode(gw, GWMC_OPC_CONFIG);
	if (ret) {
		return ret;
	}

	ret = rswitch3_gwca_mcast_table_reset(gw);
	if (ret) {
		LOG_ERR("Timeout waiting for GWCA multicast table reset");
		return ret;
	}

	ret = rswitch3_gwca_axi_ram_reset(gw);
	if (ret) {
		LOG_ERR("Timeout waiting for GWCA AXI RAM reset");
		return ret;
	}

	rswitch3_gwca_write(gw, GWVCC, GWVCC_VEM_SC_TAG);
	rswitch3_gwca_write(gw, GWTTFC, 0);
	rswitch3_gwca_write(gw, GWMDNC,
			    GWMDNC_TSDMN(RSWITCH3_GWCA_TSDMN) | GWMDNC_TXDMN(0x1e) |
				    GWMDNC_RXDMN(0x1f));
	/* Pause the queues of every priority when the switch is about to overflow. */
	rswitch3_gwca_write(gw, GWTPC0, BIT_MASK(gw_cfg->num_tx_queues));
	rswitch3_gwca_modify(gw, GWCKSC, 0, GWCKSC_USMFSPE);
	rswitch3_gwca_write(gw, GWIDPC, CONFIG_ETH_RENESAS_RSWITCH3_GWCA_IRQ_DELAY_PRESCALER);

	rswitch3_gwca_linkfix_init(gw);

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
	rswitch3_gwca_ts_init(gw);
#endif

	ret = rswitch3_gwca_change_mode(gw, GWMC_OPC_DISABLE);
	if (ret) {
		return ret;
	}

	ret = rswitch3_gwca_change_mode(gw, GWMC_OPC_OPERATION);
	if (ret) {
		return ret;
	}

	/* IRQ_CONNECT() itself happens in the per-instance init wrapper
	 * generated by RSWITCH3_INIT(inst), via RSWITCH3_GWCA_IRQ_INIT(inst)
	 */
	k_sem_init(&gw_data->rx_sem, 0, 1);
	k_thread_create(&gw_data->rx_thread_data, gw_data->rx_stack,
			K_KERNEL_STACK_SIZEOF(gw_data->rx_stack), rswitch3_gwca_rx_thread,
			(void *)gw, NULL, NULL, K_PRIO_COOP(RSWITCH3_GWCA_RX_PRIO), 0, K_NO_WAIT);

	rswitch3_unmask_gwca_interrupts(gw);

	rswitch3_gwca_err_irq_setup(gw);
	gw_cfg->irq_config();

	LOG_INF("Renesas R-Switch 3 GWCA%u initialized", gw_cfg->instance);

	return 0;
}

static int rswitch3_gwca_attach_port(const struct device *gw, uint32_t port_id,
				     rswitch_gwca_rx_cb_t rx_cb, void *user_data)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	const struct device *dev = gw_cfg->rswitch_dev;
	struct rswitch3_data *data = dev->data;
	struct rswitch3_gwca_tx_queue *txq;
	struct rswitch3_gwca_rx_queue *rxq;
	int ret = 0;

	if (!rx_cb || port_id >= RSWITCH3_NUM_AGENTS) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	txq = rswitch3_gwca_tx_queue_alloc(gw, port_id);
	if (!txq) {
		LOG_ERR("Port %u: no free GWCA TX queue", port_id);
		ret = -ENOSPC;
		goto out_unlock;
	}

	rxq = rswitch3_gwca_rx_queue_alloc(gw, port_id, rx_cb, user_data);
	if (!rxq) {
		LOG_ERR("Port %u: no free GWCA RX queue", port_id);
		for (uint32_t tc = 0U; tc < gw_cfg->num_tx_queues; tc++) {
			txq[tc].used = false;
		}
		ret = -ENOSPC;
		goto out_unlock;
	}

	/* Default MFWD steering: this port's CPU-bound traffic lands in its GWCA RX queue. */
	rswitch3_write(dev, FWPBFCSDC(gw_cfg->instance, port_id), rxq->index);

	/*
	 * The forwarding between the port and the gateway is not opened here.
	 * As for TSN-ES, the link of the port decides it: the mask is recorded
	 * and rswitch3_update_forwarding_for_link() opens the forwarding on link
	 * up and closes it again on link down, so MFWD never forwards frames
	 * still in the TX ring into a port whose MAC link is down.
	 */
	data->fwd_agent_mask[port_id] = BIT(gw_cfg->agent);

	if (data->port_link_mask & BIT(port_id)) {
		rswitch3_set_port_forwarding(dev, port_id, BIT(gw_cfg->agent), true);
	}

	/* The net_if is not initialized yet; rswitch3_port_iface_init() sets its carrier. */
	data->phys_ports[port_id].port_net_dev = user_data;

	LOG_INF("Port %u attached to GWCA%u (tx queues %u-%u, rx queue %u)", port_id,
		gw_cfg->instance, txq->index, txq->index + gw_cfg->num_tx_queues - 1U, rxq->index);

out_unlock:
	k_mutex_unlock(&data->lock);
	return ret;
}

/*
 * Running totals of the RX frames GWCA had to drop, per cause:
 * - queue_overflow: the switch-side CPU descriptor queue overflowed;
 * - ring_full: the CPU ring had no armed slot (driver/stack too slow).
 * Both counters are per GWCA instance and clear on read, and HW has no
 * per-chain variant, so they are accumulated here for all ports of the gateway.
 */
static void __maybe_unused rswitch3_gwca_rx_drops_read(const struct device *gw,
						       uint32_t *queue_overflow,
						       uint32_t *ring_full)
{
	struct rswitch3_gwca_data *gw_data = gw->data;
	k_spinlock_key_t key;

	key = k_spin_lock(&gw_data->rx_drops_lock);
	gw_data->rx_queue_overflow += rswitch3_gwca_read(gw, GWDQOECN);
	gw_data->rx_ring_full += rswitch3_gwca_read(gw, GWDFECN);
	*queue_overflow = gw_data->rx_queue_overflow;
	*ring_full = gw_data->rx_ring_full;
	k_spin_unlock(&gw_data->rx_drops_lock, key);
}

#if defined(CONFIG_NET_CHECKSUM_OFFLOAD)
/*
 * Pick the L3CC/L4CC descriptor flags for an outgoing frame. Must cover every
 * frame type the port net_if advertises as checksum-offloaded, because the
 * stack leaves those checksum fields zero. L3CC on a non-IPv4 frame, or L4CC
 * on an IPv4 fragment or an IPv6 frame with extension headers, is a GWCA
 * format error (the flags get silently dropped), so those cases are filtered
 * out here.
 */
static uint32_t rswitch3_gwca_tx_chksum_flags(const uint8_t *frame, size_t len)
{
	size_t off = 2 * NET_ETH_ADDR_LEN;
	uint16_t type;
	uint8_t ihl;
	uint8_t proto;

	if (len < off + sizeof(uint16_t)) {
		return 0;
	}

	type = sys_get_be16(&frame[off]);
	off += sizeof(uint16_t);

	if (type == NET_ETH_PTYPE_VLAN) {
		if (len < off + 4) {
			return 0;
		}
		type = sys_get_be16(&frame[off + 2]);
		off += 4;
	}

	if (type == NET_ETH_PTYPE_IP) {
		if (len < off + sizeof(struct net_ipv4_hdr) || (frame[off] >> 4) != 4) {
			return 0;
		}

		ihl = (frame[off] & 0x0f) * 4;
		if (ihl < sizeof(struct net_ipv4_hdr) || len < off + ihl) {
			return 0;
		}

		/* Fragment (MF set or offset != 0): the stack already did the L4 checksum */
		if (sys_get_be16(&frame[off + 6]) & 0x3fff) {
			return RSWITCH3_GWCA_META_L3CC;
		}

		proto = frame[off + 9];
		if (proto == NET_IPPROTO_TCP || proto == NET_IPPROTO_UDP ||
		    proto == NET_IPPROTO_ICMP) {
			return RSWITCH3_GWCA_META_L3CC | RSWITCH3_GWCA_META_L4CC;
		}

		return RSWITCH3_GWCA_META_L3CC;
	}

	return 0;
}
#endif /* CONFIG_NET_CHECKSUM_OFFLOAD */

/*
 * Where to start the frame in its DMA buffer. memcpy() is fastest when source
 * and destination share the same word offset (aligned word or multi-word
 * accesses on both sides). Pick the offset that aligns the fragment carrying
 * most of the frame (without NET_L2_ETHERNET_RESERVE_HEADER the Ethernet
 * header is a separate 14-byte fragment). PTR is a byte address (GWCA HWUM,
 * descriptor format), so the frame need not start at the beginning of the
 * buffer.
 */
static size_t rswitch3_gwca_tx_copy_offset(struct net_pkt *pkt)
{
	struct net_buf *big = pkt->frags;
	size_t big_at = 0;
	size_t at = 0;

	for (struct net_buf *frag = pkt->frags; frag != NULL; frag = frag->frags) {
		if (frag->len > big->len) {
			big = frag;
			big_at = at;
		}
		at += frag->len;
	}

	if (big == NULL) {
		return 0;
	}

	return ((uintptr_t)big->data - big_at) & (sizeof(uint32_t) - 1U);
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
/* First TSUN slot from ts_next on with no frame waiting, or RSWITCH3_GWCA_TS_SLOTS. */
static uint32_t rswitch3_gwca_ts_slot_find(const struct rswitch3_gwca_data *gw_data)
{
	for (uint32_t i = 0U; i < RSWITCH3_GWCA_TS_SLOTS; i++) {
		uint32_t slot = (gw_data->ts_next + i) % RSWITCH3_GWCA_TS_SLOTS;

		if (gw_data->ts_pkt[slot] == NULL) {
			return slot;
		}
	}

	return RSWITCH3_GWCA_TS_SLOTS;
}
#endif

/*
 * Queues @p pkt on the TX ring of traffic class @p tc of @p port_id. With
 * @p ts_timer >= 0 the port captures the TX timestamp with that gPTP timer,
 * and the packet is passed to net_if_add_tx_timestamp() once it comes back.
 */
static int rswitch3_gwca_port_send(const struct device *gw, uint32_t port_id, uint32_t tc,
				   struct net_pkt *pkt, int ts_timer)
{
	const struct rswitch3_gwca_config *gw_cfg = gw->config;
	struct rswitch3_gwca_data *gw_data = gw->data;
	size_t len = net_pkt_get_len(pkt);
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
	uint32_t ts_slot = 0U;
#endif
	struct rswitch3_gwca_tx_queue *q;
	struct rswitch3_gwca_tx_desc *desc;
	k_spinlock_key_t key;
	uint32_t meta_lo;
	size_t off;
	uint8_t type;
	uint8_t *buf;
	uint8_t row;
	int ret = 0;

	if (port_id >= RSWITCH3_NUM_AGENTS) {
		return -ENODEV;
	}

	row = gw_data->port_row[port_id];
	if (row == RSWITCH3_GWCA_ROW_INVALID) {
		return -ENODEV;
	}

	if (tc >= gw_cfg->num_tx_queues) {
		return -EINVAL;
	}

	q = &gw_cfg->tx_queues[row * gw_cfg->num_tx_queues + tc];
	if (!q->used) {
		return -ENODEV;
	}

	off = rswitch3_gwca_tx_copy_offset(pkt);

	if (len + off > RSWITCH3_GWCA_FRAME_BUF_SIZE) {
		return -EMSGSIZE;
	}

	key = k_spin_lock(&gw_data->tx_lock);

	desc = &q->ring[q->cur].desc;
	buf = q->bufs + q->cur * RSWITCH3_GWCA_FRAME_BUF_SIZE + off;

	/* EEMPTY: never used. FEMPTY: HW has fetched the frame and written the
	 * descriptor back. Anything else is still queued: the ring is full.
	 */
	rswitch3_gwca_dcache_invalidate(desc, sizeof(*desc));
	type = desc->hdr.type & RSWITCH3_GWCA_DESC_TYPE_MASK;
	if (type != RSWITCH3_GWCA_DESC_EEMPTY && type != RSWITCH3_GWCA_DESC_FEMPTY) {
		ret = -ENOSPC;
		goto out_unlock;
	}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
	/* A TSUN still waiting for its timestamp must not be reused. */
	if (ts_timer >= 0) {
		ts_slot = rswitch3_gwca_ts_slot_find(gw_data);
		if (ts_slot == RSWITCH3_GWCA_TS_SLOTS) {
			ret = -ENOBUFS;
			goto out_unlock;
		}
	}
#endif

	/* Single copy, straight into the DMA buffer. */
	if (net_pkt_read(pkt, buf, len) < 0) {
		ret = -EIO;
		goto out_unlock;
	}
	rswitch3_gwca_dcache_flush(buf, len);

	/* The ETHA of the port queues the frame by its IPV. */
	meta_lo = RSWITCH3_GWCA_META_FMT | RSWITCH3_GWCA_META_IPV(tc);
#if defined(CONFIG_NET_CHECKSUM_OFFLOAD)
	meta_lo |= rswitch3_gwca_tx_chksum_flags(buf, len);
#endif
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
	if (ts_timer >= 0) {
		gw_data->ts_next = (ts_slot + 1U) % RSWITCH3_GWCA_TS_SLOTS;
		gw_data->ts_inflight++;
		gw_data->ts_pkt[ts_slot] = net_pkt_ref(pkt);
		gw_data->ts_sent_ms[ts_slot] = k_uptime_get_32();

		meta_lo |= RSWITCH3_GWCA_META_TXC | RSWITCH3_GWCA_META_TN(ts_timer) |
			   RSWITCH3_GWCA_META_TSUN(ts_slot);
	}
#else
	ARG_UNUSED(ts_timer);
#endif

	desc->hdr.size = (uint16_t)len;
	rswitch3_gwca_desc_set_addr(&desc->hdr, (uintptr_t)buf);
	desc->meta_lo = meta_lo;
	desc->meta_hi = RSWITCH3_GWCA_META_DV(BIT(port_id));
	rswitch3_gwca_dcache_flush(desc, sizeof(*desc));

	/* type written last so hardware never observes a partially-filled descriptor. */
	desc->hdr.type = RSWITCH3_GWCA_DESC_FSINGLE;
	rswitch3_gwca_dcache_flush(&desc->hdr.type, sizeof(desc->hdr.type));

	q->cur = (q->cur + 1) % gw_cfg->tx_ring_size;

out_unlock:
	k_spin_unlock(&gw_data->tx_lock, key);

	if (ret == 0) {
		/* Kick. GWTRCi.TSRt is write-1-to-set, so no read-modify-write is needed. */
		rswitch3_gwca_write(gw, GWTRC(q->index), GWCA_Q_BIT(q->index));
	}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
	if ((ret == 0) && (ts_timer >= 0)) {
		/* Polls for the timestamp in case the TS interrupt does not come. */
		k_work_schedule(&gw_data->ts_work, K_MSEC(RSWITCH3_GWCA_TS_POLL_MS));
	}
#endif

	return ret;
}
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_GWCA */

/*
 * Brings up one physical ETHA port and, if it has an external PHY, wires its
 * link-state callback. Necessary for TSN-ES forwarding to work.
 */
static int __maybe_unused rswitch3_init_physical_port(const struct device *dev, uint32_t port_id,
						      const char *phy_mode, uint8_t ptp_timer,
						      uint32_t num_queues,
						      const struct device *phy_dev,
						      const struct device *pcs_dev, int peer_gwca,
						      uint32_t peer_rx_chain, int peer_tsnes)
{
	int ret;

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PORT)
	((struct rswitch3_data *)dev->data)->egress[port_id].num_queues = num_queues;
#endif

	ret = rswitch3_etha_hw_init_physical(dev, port_id, phy_mode, ptp_timer, num_queues);
	if (ret) {
		LOG_ERR("Port %u: physical ETHA init failed (err %d)", port_id, ret);
		return ret;
	}

	/*
	 * Another core carries this port's traffic, through its own gateway or
	 * its own TSN-ES endpoint. That core sets its own agent up. This core
	 * creates no interface for the port. It only forwards between the port
	 * and that agent.
	 *
	 * This core drives the PHY of the port, so only this core sees the link.
	 * The agent mask is recorded here and the link callback opens it.
	 */
	if (peer_gwca >= 0 || peer_tsnes >= 0) {
		struct rswitch3_data *data = dev->data;
		uint32_t mask = 0;

		if (peer_gwca >= 0) {
			uint32_t agent = RSWITCH3_NUM_AGENTS - 2 + (uint32_t)peer_gwca;

			rswitch3_write(dev, FWPBFCSDC(peer_gwca, port_id), peer_rx_chain);
			mask |= BIT(agent);
		}

		if (peer_tsnes >= 0) {
			mask |= BIT(peer_tsnes);
		}

		data->fwd_agent_mask[port_id] = mask;

		if (data->port_link_mask & BIT(port_id)) {
			rswitch3_set_port_forwarding(dev, port_id, mask, true);
		}

		LOG_INF("Port %u: handed to another core, agent mask 0x%x", port_id, mask);
	}

	if (phy_dev) {
		rswitch3_wire_physical_port(dev, port_id, phy_dev, pcs_dev);
	}

	return 0;
}

/* TX queues of the gateway of port n: one egress queue per queue. */
#define RSWITCH3_PORT_TX_QUEUES(n)                                                                 \
	COND_CODE_1(DT_NODE_HAS_PROP(n, renesas_gwca),                                             \
		    (DT_PROP(DT_PHANDLE(n, renesas_gwca), renesas_tx_queues)), (1))

#define RSWITCH3_INIT_PHYSICAL_PORT(n)                                                             \
	if (ret == 0) {                                                                            \
		ret = rswitch3_init_physical_port(                                                 \
			dev, DT_REG_ADDR(n), DT_PROP(n, phy_mode), RSWITCH3_PORT_PTP_TIMER(n),     \
			RSWITCH3_PORT_TX_QUEUES(n), RSWITCH3_DT_DEV_OR_NULL(n, phy_handle),        \
			RSWITCH3_DT_DEV_OR_NULL(n, xpcs),                                          \
			DT_PROP_OR(n, renesas_peer_gwca_instance, -1),                             \
			DT_PROP_OR(n, renesas_peer_rx_chain, 0),                                   \
			DT_PROP_OR(n, renesas_peer_tsnes, -1));                                    \
	}

/*
 * Counts the ports that feed the same chain of the same peer gateway as port
 * n. The caller runs this over every child of the switch, so port n counts
 * itself and a chain claimed once totals 1. A total above 1 means two ports
 * share one chain, and the peer OS reads the frames of both on one interface.
 * A gwca child of the switch is not a port, so it adds nothing to the total.
 * A port that carries no renesas,peer-gwca-instance was handed to no peer
 * gateway, so it claims no chain and adds nothing either.
 */
#define RSWITCH3_PEER_CHAIN_SHARED(other, n)                                                       \
	COND_CODE_1(RSWITCH3_IS_PORT(other),                                                       \
		    (((DT_PROP_OR(other, renesas_peer_gwca_instance, -1) ==                        \
			      DT_PROP_OR(n, renesas_peer_gwca_instance, -2) &&                     \
		      DT_PROP_OR(other, renesas_peer_rx_chain, 0) ==                               \
			      DT_PROP_OR(n, renesas_peer_rx_chain, 0))                             \
			     ? 1                                                                   \
			     : 0) +),                                                              \
		    ())

#define RSWITCH3_CHECK_PEER_CHAIN(n)                                                               \
	BUILD_ASSERT(                                                                              \
		(DT_FOREACH_CHILD_STATUS_OKAY_VARGS(DT_PARENT(n), RSWITCH3_PEER_CHAIN_SHARED,      \
						    n) 0) <= 1,                                    \
		DT_NODE_FULL_NAME(n) ": another port already uses this renesas,peer-rx-chain");

/* Validates the renesas,peer-* properties of a port handed to another core. */
#define RSWITCH3_CHECK_PEER_PROPS(n)                                                               \
	BUILD_ASSERT(!DT_NODE_HAS_PROP(n, renesas_peer_tsnes) ||                                   \
			     DT_PROP_OR(n, renesas_peer_tsnes, 0) < RSWITCH3_NUM_AGENTS,           \
		     DT_NODE_FULL_NAME(n) ": renesas,peer-tsnes must be a valid agent index");     \
	BUILD_ASSERT(!DT_NODE_HAS_PROP(n, renesas_peer_gwca_instance) ||                           \
			     DT_NODE_HAS_PROP(n, renesas_peer_rx_chain),                           \
		     DT_NODE_FULL_NAME(n) ": renesas,peer-gwca-instance needs "                    \
					  "renesas,peer-rx-chain");                                \
	BUILD_ASSERT(DT_PROP_OR(n, renesas_peer_rx_chain, 0) < RSWITCH3_GWCA_NUM_CHAINS,           \
		     DT_NODE_FULL_NAME(n) ": renesas,peer-rx-chain is past the last chain");       \
	BUILD_ASSERT((!DT_NODE_HAS_PROP(n, renesas_peer_gwca_instance) &&                          \
		      !DT_NODE_HAS_PROP(n, renesas_peer_tsnes)) ||                                 \
			     !DT_NODE_HAS_PROP(n, renesas_gwca),                                   \
		     DT_NODE_FULL_NAME(n) ": a port handed to another core must not set "          \
					  "renesas,gwca");

#define RSWITCH3_INIT_TSNES_PORT(n)                                                                \
	if (ret == 0) {                                                                            \
		ret = rswitch3_init_tsnes_port(                                                    \
			dev, DT_REG_ADDR(n), DEVICE_DT_GET(DT_PHANDLE(n, renesas_tsnes)),          \
			(const uint8_t[NET_ETH_ADDR_LEN])DT_PROP_OR(DT_PHANDLE(n, renesas_tsnes),  \
								    local_mac_address, {0}),       \
			DT_PROP_OR(n, renesas_forward_ports, 0));                                  \
	}

#define RSWITCH3_IS_PORT(n) DT_NODE_HAS_COMPAT(n, renesas_rcarsoc_rswitch3_port)

/*
 * A port node is either external (phy-mode + phy-handle, optional xpcs) or
 * internal (renesas,tsnes); see renesas,rcarsoc-rswitch3-port.yaml.
 */
#define RSWITCH3_CHECK_PORT_EXTERNAL(n)                                                            \
	BUILD_ASSERT(DT_NODE_HAS_PROP(n, phy_mode) && DT_NODE_HAS_PROP(n, phy_handle),             \
		     DT_NODE_FULL_NAME(n) ": external port needs phy-mode and phy-handle");        \
	COND_CODE_1(DT_NODE_HAS_PROP(n, renesas_gwca),                                             \
		    (BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(DT_PHANDLE(n, renesas_gwca)),            \
				  DT_NODE_FULL_NAME(n) ": gateway in renesas,gwca is disabled");), \
		    ())
#define RSWITCH3_CHECK_PORT_INTERNAL(n)                                                            \
	BUILD_ASSERT(!DT_NODE_HAS_PROP(n, xpcs) && !DT_NODE_HAS_PROP(n, phy_handle) &&             \
			     !DT_NODE_HAS_PROP(n, phy_mode) && !DT_NODE_HAS_PROP(n, renesas_gwca), \
		     DT_NODE_FULL_NAME(n) ": renesas,tsnes port must not set xpcs, phy-handle, "   \
					  "phy-mode or renesas,gwca");
#define RSWITCH3_CHECK_PORT(n)                                                                     \
	COND_CODE_1(RSWITCH3_IS_PORT(n),                                                           \
		    (RSWITCH3_CHECK_PEER_PROPS(n)                                                  \
		     RSWITCH3_CHECK_PEER_CHAIN(n)                                                  \
		     COND_CODE_1(DT_NODE_HAS_PROP(n, renesas_tsnes),                               \
				 (RSWITCH3_CHECK_PORT_INTERNAL(n)),                                \
				 (RSWITCH3_CHECK_PORT_EXTERNAL(n)))),                              \
		    ())

#define RSWITCH3_INIT_PORT_EXTERNAL(n)                                                             \
	COND_CODE_1(RSWITCH3_IS_PORT(n),                                                           \
		    (COND_CODE_1(DT_NODE_HAS_PROP(n, renesas_tsnes), (),                           \
				 (RSWITCH3_INIT_PHYSICAL_PORT(n)))),                               \
		    ())
#define RSWITCH3_INIT_PORT_INTERNAL(n)                                                             \
	COND_CODE_1(RSWITCH3_IS_PORT(n),                                                           \
		    (COND_CODE_1(DT_NODE_HAS_PROP(n, renesas_tsnes),                               \
				 (RSWITCH3_INIT_TSNES_PORT(n)), ())),                              \
		    ())

static int rswitch3_init_common(const struct device *dev)
{
	const struct rswitch3_config *config = dev->config;
	struct rswitch3_data *data = dev->data;
	int ret;

	ret = clock_control_on(config->clock_dev, RCAR_CLOCK_SUBSYS(config->mod_clk));
	if (ret < 0) {
		LOG_ERR("Failed to enable RSwitch3 clock (err %d)", ret);
		return ret;
	}

	k_mutex_init(&data->lock);

	if (IS_ENABLED(CONFIG_NET_MGMT_EVENT)) {
		net_mgmt_init_event_callback(&data->iface_event_cb, rswitch3_iface_event_handler,
					     NET_EVENT_IF_ADMIN_UP);
		net_mgmt_add_event_callback(&data->iface_event_cb);
	}

	ret = rswitch3_coma_init(dev);
	if (ret) {
		return ret;
	}

	ret = rswitch3_fwd_init(dev);
	if (ret) {
		return ret;
	}

	rswitch3_mask_merged_interrupts(dev);

	return 0;
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_GWCA)

/* The gateway children of this switch, in devicetree order. */
#define RSWITCH3_GWCA_DEV_ENTRY(n)                                                                 \
	COND_CODE_1(DT_NODE_HAS_COMPAT(n, renesas_rcarsoc_rswitch3_gwca), (DEVICE_DT_GET(n),), ())

#define RSWITCH3_GWCA_DEV_LIST(inst)                                                               \
	static const struct device *const rswitch3_gwca_devs_##inst[] = {                          \
		DT_FOREACH_CHILD_STATUS_OKAY(DT_DRV_INST(inst), RSWITCH3_GWCA_DEV_ENTRY)}

#define RSWITCH3_GWCA_DEV_LIST_INIT(inst)                                                          \
	.gwca_dev = rswitch3_gwca_devs_##inst, .num_gwca = ARRAY_SIZE(rswitch3_gwca_devs_##inst),

#else
#define RSWITCH3_GWCA_DEV_LIST(inst)
#define RSWITCH3_GWCA_DEV_LIST_INIT(inst)
#define RSWITCH3_GWCA_IRQ_INIT(inst)
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_GWCA */

/*
 * True when this core ends up with a net_if for the port, no matter which
 * driver creates it. A port that names a gateway with renesas,gwca is true,
 * and so is a port wired to a TSN-ES agent. A port handed to another core
 * names neither and is false. A gwca child of the switch is false.
 */
#define RSWITCH3_PORT_IS_OURS(n)                                                                   \
	COND_CODE_1(RSWITCH3_IS_PORT(n),                                                           \
		    (COND_CODE_1(DT_NODE_HAS_PROP(n, renesas_gwca), (1),                           \
				 (DT_NODE_HAS_PROP(n, renesas_tsnes)))),                           \
		    (0))

#define RSWITCH3_PORT_COUNT_OURS(n) RSWITCH3_PORT_IS_OURS(n) +

/*
 * This core needs at least one interface of its own. A port with renesas,gwca
 * gets one from this driver. A port with renesas,tsnes gets one from the
 * TSN-ES driver. A port with neither only forwards, and a switch built from
 * those alone leaves this image with no interface at all.
 */
#define RSWITCH3_CHECK_ANY_PORT_OURS(inst)                                                         \
	BUILD_ASSERT(                                                                              \
		(DT_FOREACH_CHILD_STATUS_OKAY(DT_DRV_INST(inst), RSWITCH3_PORT_COUNT_OURS) 0) > 0, \
		"no port of this switch gives this core an interface; name a gateway"              \
		" with renesas,gwca on a port, or keep a renesas,tsnes port");
#define RSWITCH3_INIT(inst)                                                                        \
	RSWITCH3_CHECK_ANY_PORT_OURS(inst)                                                         \
	DT_FOREACH_CHILD_STATUS_OKAY(DT_DRV_INST(inst), RSWITCH3_CHECK_PORT)                       \
	RSWITCH3_GWCA_DEV_LIST(inst);                                                              \
                                                                                                   \
	static struct rswitch3_data rswitch3_data_##inst;                                          \
                                                                                                   \
	static const struct rswitch3_config rswitch3_config_##inst = {                             \
		.base = DT_INST_REG_ADDR_BY_NAME(inst, base),                                      \
		.secure_base = DT_INST_REG_ADDR_BY_NAME(inst, secure_base),                        \
		.intc_gwca_cr_mask = DT_INST_REG_ADDR_BY_NAME(inst, intc_gwca_cr_mask),            \
		.intc_etha_cr_status = DT_INST_REG_ADDR_BY_NAME(inst, intc_etha_cr_status),        \
		.intc_etha_cr_mask = DT_INST_REG_ADDR_BY_NAME(inst, intc_etha_cr_mask),            \
		.cbs_clk_hz = DT_INST_PROP(inst, clock_frequency),                                 \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_IDX(inst, 0)),                   \
		.mod_clk = RCAR_DT_INST_CLOCKS_CELL_BY_IDX(inst, 0),                               \
		RSWITCH3_GWCA_DEV_LIST_INIT(inst)};                                                \
                                                                                                   \
	static int rswitch3_init_##inst(const struct device *dev)                                  \
	{                                                                                          \
		int ret;                                                                           \
                                                                                                   \
		ret = rswitch3_init_common(dev);                                                   \
		if (ret) {                                                                         \
			return ret;                                                                \
		}                                                                                  \
                                                                                                   \
		RSWITCH3_GWCA_IRQ_INIT(inst);                                                      \
                                                                                                   \
		DT_FOREACH_CHILD_STATUS_OKAY(DT_DRV_INST(inst), RSWITCH3_INIT_PORT_EXTERNAL)       \
		DT_FOREACH_CHILD_STATUS_OKAY(DT_DRV_INST(inst), RSWITCH3_INIT_PORT_INTERNAL)       \
		if (ret) {                                                                         \
			return ret;                                                                \
		}                                                                                  \
                                                                                                   \
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, etha, irq),                                  \
			    DT_INST_IRQ_BY_NAME(inst, etha, priority), rswitch3_etha_err_isr,      \
			    DEVICE_DT_INST_GET(inst), 0);                                          \
		irq_enable(DT_INST_IRQ_BY_NAME(inst, etha, irq));                                  \
                                                                                                   \
		LOG_INF("Renesas R-Switch 3 initialized");                                         \
                                                                                                   \
		return 0;                                                                          \
	}                                                                                          \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, &rswitch3_init_##inst, NULL, &rswitch3_data_##inst,            \
			      &rswitch3_config_##inst, POST_KERNEL,                                \
			      CONFIG_ETH_RENESAS_RSWITCH3_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(RSWITCH3_INIT)

#undef RSWITCH3_INIT
#undef RSWITCH3_INIT_PHYSICAL_PORT
#undef RSWITCH3_PORT_TX_QUEUES
#undef RSWITCH3_INIT_TSNES_PORT
#undef RSWITCH3_INIT_PORT_EXTERNAL
#undef RSWITCH3_INIT_PORT_INTERNAL
#undef RSWITCH3_CHECK_PORT
#undef RSWITCH3_CHECK_PORT_EXTERNAL
#undef RSWITCH3_CHECK_PORT_INTERNAL
#undef RSWITCH3_GWCA_IRQ_INIT
#undef RSWITCH3_GWCA_DEV_LIST
#undef RSWITCH3_GWCA_DEV_LIST_INIT
#undef RSWITCH3_GWCA_DEV_ENTRY
#undef DT_DRV_COMPAT

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_GWCA)
/*
 * One device per gateway. Which gateways run is which gwca children of the
 * switch are okay, and a port names the one it uses with renesas,gwca.
 */
#define DT_DRV_COMPAT renesas_rcarsoc_rswitch3_gwca

/* GWCA0 is agent 13 and GWCA1 is agent 14, so the engine number is the offset. */
#define RSWITCH3_GWCA_INSTANCE(inst) (DT_INST_REG_ADDR(inst) - (RSWITCH3_NUM_AGENTS - 2))

/* Parent switch node of this gateway. */
#define RSWITCH3_GWCA_RSWITCH(inst) DT_INST_PARENT(inst)

/* A port without renesas,gwca has no net_if and uses no gateway. */
#define RSWITCH3_PORT_USES_GWCA(n, gwca_node)                                                      \
	COND_CODE_1(DT_NODE_HAS_PROP(n, renesas_gwca),                                             \
		    (DT_SAME_NODE(DT_PHANDLE(n, renesas_gwca), gwca_node)), (0))

/* One row per external port of the parent switch that this gateway serves. */
#define RSWITCH3_GWCA_PORT_ID_ENTRY(n, gwca_node)                                                  \
	COND_CODE_1(DT_NODE_HAS_PROP(n, renesas_tsnes), (),                                        \
		    (COND_CODE_1(DT_NODE_HAS_COMPAT(n, renesas_rcarsoc_rswitch3_port),             \
				 (COND_CODE_1(RSWITCH3_PORT_USES_GWCA(n, gwca_node),               \
					      (DT_REG_ADDR(n),), ())),                             \
				 ())))

#define RSWITCH3_GWCA_NUM_ROWS(inst) ARRAY_SIZE(rswitch3_gwca_port_ids_##inst)

/* Each ring size and the TX queue count come from this gateway's own node. */
#define RSWITCH3_GWCA_TX_QUEUES(inst) DT_INST_PROP(inst, renesas_tx_queues)
#define RSWITCH3_GWCA_TX_RING(inst) DT_INST_PROP(inst, renesas_tx_ring_size)
#define RSWITCH3_GWCA_RX_RING(inst) DT_INST_PROP(inst, renesas_rx_ring_size)

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
/* BIT(timer) for an external port of the parent switch on this gateway with a ptp-clock, else 0. */
#define RSWITCH3_GWCA_PORT_TS_TIMER(n, gwca_node)                                                  \
	COND_CODE_1(DT_NODE_HAS_PROP(n, renesas_tsnes), (0),                                       \
		    (COND_CODE_1(DT_NODE_HAS_COMPAT(n, renesas_rcarsoc_rswitch3_port),             \
				 (COND_CODE_1(RSWITCH3_PORT_USES_GWCA(n, gwca_node),               \
					      (COND_CODE_1(DT_NODE_HAS_PROP(n, ptp_clock),         \
							   (BIT(RSWITCH3_PORT_PTP_TIMER(n))),      \
							   (0))),                                  \
					      (0))),                                               \
				 (0))))

/* The gateway itself is a child of the switch, so the list is never empty. */
#define RSWITCH3_GWCA_TS_TIMERS(inst)                                                              \
	(DT_FOREACH_CHILD_STATUS_OKAY_SEP_VARGS(                                                   \
		RSWITCH3_GWCA_RSWITCH(inst), RSWITCH3_GWCA_PORT_TS_TIMER, (|), DT_DRV_INST(inst)))

/* The TS ring of a gateway none of whose ports timestamps is never used. */
#define RSWITCH3_GWCA_TS_RING_LEN(inst)                                                            \
	((RSWITCH3_GWCA_TS_TIMERS(inst) != 0) ? RSWITCH3_GWCA_TS_RING_SIZE : 1)

#define RSWITCH3_GWCA_TS_RING_DEFINE(inst)                                                         \
	static struct rswitch3_gwca_ts_slot                                                        \
		rswitch3_gwca_ts_ring_##inst[RSWITCH3_GWCA_TS_RING_LEN(inst)]                      \
			RSWITCH3_GWCA_RAM_SECTION __aligned(RSWITCH3_GWCA_DESC_ALIGN);

#define RSWITCH3_GWCA_TS_CONFIG(inst)                                                              \
	.ts_ring = rswitch3_gwca_ts_ring_##inst, .ts_timers = RSWITCH3_GWCA_TS_TIMERS(inst),
#else
#define RSWITCH3_GWCA_TS_RING_DEFINE(inst)
#define RSWITCH3_GWCA_TS_CONFIG(inst)
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_PTP */

#define RSWITCH3_GWCA_INIT(inst)                                                                   \
	BUILD_ASSERT(RSWITCH3_GWCA_TX_RING(inst) >= 8 && RSWITCH3_GWCA_TX_RING(inst) <= 2048,      \
		     "renesas,tx-ring-size must be 8..2048");                                      \
	BUILD_ASSERT(RSWITCH3_GWCA_RX_RING(inst) >= 8 && RSWITCH3_GWCA_RX_RING(inst) <= 4096,      \
		     "renesas,rx-ring-size must be 8..4096");                                      \
	static const uint8_t rswitch3_gwca_port_ids_##inst[] = {                                   \
		DT_FOREACH_CHILD_STATUS_OKAY_VARGS(RSWITCH3_GWCA_RSWITCH(inst),                    \
						   RSWITCH3_GWCA_PORT_ID_ENTRY,                    \
						   DT_DRV_INST(inst))};                            \
	BUILD_ASSERT(RSWITCH3_GWCA_NUM_ROWS(inst) > 0,                                             \
		     DT_NODE_FULL_NAME(DT_DRV_INST(inst)) ": no port names this gateway");         \
	BUILD_ASSERT(RSWITCH3_GWCA_NUM_ROWS(inst) * (RSWITCH3_GWCA_TX_QUEUES(inst) + 1) <=         \
			     RSWITCH3_GWCA_NUM_CHAINS,                                             \
		     DT_NODE_FULL_NAME(DT_DRV_INST(inst)) ": more queues than descriptor chains"); \
	static struct rswitch3_gwca_tx_queue                                                       \
		rswitch3_gwca_tx_queues_##inst[RSWITCH3_GWCA_NUM_ROWS(inst) *                      \
					       RSWITCH3_GWCA_TX_QUEUES(inst)];                     \
	static struct rswitch3_gwca_rx_queue                                                       \
		rswitch3_gwca_rx_queues_##inst[RSWITCH3_GWCA_NUM_ROWS(inst)];                      \
	static atomic_t rswitch3_gwca_rx_lent_##inst[RSWITCH3_GWCA_NUM_ROWS(                       \
		inst)][ATOMIC_BITMAP_SIZE(RSWITCH3_GWCA_RX_RING(inst))];                           \
	static void rswitch3_gwca_rx_buf_destroy_##inst(struct net_buf *buf)                       \
	{                                                                                          \
		rswitch3_gwca_rx_buf_release(DEVICE_DT_INST_GET(inst), buf);                       \
	}                                                                                          \
	NET_BUF_POOL_FIXED_DEFINE(rswitch3_gwca_rx_buf_pool_##inst,                                \
				  RSWITCH3_GWCA_NUM_ROWS(inst) * RSWITCH3_GWCA_RX_RING(inst), 0,   \
				  CONFIG_NET_PKT_BUF_USER_DATA_SIZE,                               \
				  rswitch3_gwca_rx_buf_destroy_##inst);                            \
	static struct rswitch3_gwca_rx_buf_meta                                                    \
		rswitch3_gwca_rx_buf_meta_##inst[RSWITCH3_GWCA_NUM_ROWS(inst) *                    \
						 RSWITCH3_GWCA_RX_RING(inst)];                     \
	static struct rswitch3_gwca_tx_slot rswitch3_gwca_tx_rings_##inst                          \
		[RSWITCH3_GWCA_NUM_ROWS(inst) * RSWITCH3_GWCA_TX_QUEUES(inst)]                     \
		[RSWITCH3_GWCA_TX_RING(inst)] RSWITCH3_GWCA_RAM_SECTION                            \
		__aligned(RSWITCH3_GWCA_DESC_ALIGN);                                               \
	static uint8_t                                                                             \
		rswitch3_gwca_tx_bufs_##inst[RSWITCH3_GWCA_NUM_ROWS(inst) *                        \
					     RSWITCH3_GWCA_TX_QUEUES(inst)][RSWITCH3_GWCA_TX_RING( \
			inst)][RSWITCH3_GWCA_FRAME_BUF_SIZE] RSWITCH3_GWCA_RAM_SECTION             \
		__aligned(RSWITCH3_GWCA_DESC_ALIGN);                                               \
	static struct rswitch3_gwca_rx_slot rswitch3_gwca_rx_rings_##inst[RSWITCH3_GWCA_NUM_ROWS(  \
		inst)][RSWITCH3_GWCA_RX_RING(inst)] RSWITCH3_GWCA_RAM_SECTION                      \
		__aligned(RSWITCH3_GWCA_DESC_ALIGN);                                               \
	static uint8_t                                                                             \
		rswitch3_gwca_rx_bufs_##inst[RSWITCH3_GWCA_NUM_ROWS(inst)][RSWITCH3_GWCA_RX_RING(  \
			inst)][RSWITCH3_GWCA_FRAME_BUF_SIZE] RSWITCH3_GWCA_RAM_SECTION             \
		__aligned(RSWITCH3_GWCA_DESC_ALIGN);                                               \
	static struct rswitch3_gwca_desc                                                           \
		rswitch3_gwca_linkfix_table_##inst[RSWITCH3_GWCA_NUM_ROWS(inst) *                  \
						   (RSWITCH3_GWCA_TX_QUEUES(inst) +                \
						    1)] RSWITCH3_GWCA_RAM_SECTION                  \
		__aligned(RSWITCH3_GWCA_DESC_ALIGN);                                               \
	RSWITCH3_GWCA_TS_RING_DEFINE(inst)                                                         \
	static void rswitch3_gwca_irq_config_##inst(void)                                          \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, error, irq),                                 \
			    DT_INST_IRQ_BY_NAME(inst, error, priority), rswitch3_gwca_err_isr,     \
			    DEVICE_DT_INST_GET(inst), 0);                                          \
		irq_enable(DT_INST_IRQ_BY_NAME(inst, error, irq));                                 \
	}                                                                                          \
	static struct rswitch3_gwca_data rswitch3_gwca_data_##inst;                                \
	static const struct rswitch3_gwca_config rswitch3_gwca_config_##inst = {                   \
		.rswitch_dev = DEVICE_DT_GET(RSWITCH3_GWCA_RSWITCH(inst)),                         \
		.tx_rings = (struct rswitch3_gwca_tx_slot *)rswitch3_gwca_tx_rings_##inst,         \
		.tx_bufs = (uint8_t *)rswitch3_gwca_tx_bufs_##inst,                                \
		.rx_rings = (struct rswitch3_gwca_rx_slot *)rswitch3_gwca_rx_rings_##inst,         \
		.rx_bufs = (uint8_t *)rswitch3_gwca_rx_bufs_##inst,                                \
		.linkfix_table = rswitch3_gwca_linkfix_table_##inst,                               \
		.tx_queues = rswitch3_gwca_tx_queues_##inst,                                       \
		.rx_queues = rswitch3_gwca_rx_queues_##inst,                                       \
		.rx_lent = (atomic_t *)rswitch3_gwca_rx_lent_##inst,                               \
		.rx_buf_pool = &rswitch3_gwca_rx_buf_pool_##inst,                                  \
		.rx_buf_meta = rswitch3_gwca_rx_buf_meta_##inst,                                   \
		.port_ids = rswitch3_gwca_port_ids_##inst,                                         \
		.num_ports = RSWITCH3_GWCA_NUM_ROWS(inst),                                         \
		.reg_base = RSWITCH3_GWCA_INSTANCE(inst) ? RSWITCH3_GWCA1_OFFSET                   \
							 : RSWITCH3_GWCA0_OFFSET,                  \
		.agent = DT_INST_REG_ADDR(inst),                                                   \
		.instance = RSWITCH3_GWCA_INSTANCE(inst),                                          \
		.irq_config = rswitch3_gwca_irq_config_##inst,                                     \
		.num_tx_queues = RSWITCH3_GWCA_TX_QUEUES(inst),                                    \
		.tx_ring_size = RSWITCH3_GWCA_TX_RING(inst),                                       \
		.rx_ring_size = RSWITCH3_GWCA_RX_RING(inst),                                       \
		RSWITCH3_GWCA_TS_CONFIG(inst)};                                                    \
	DEVICE_DT_INST_DEFINE(inst, rswitch3_gwca_init, NULL, &rswitch3_gwca_data_##inst,          \
			      &rswitch3_gwca_config_##inst, POST_KERNEL,                           \
			      CONFIG_ETH_RENESAS_RSWITCH3_GWCA_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(RSWITCH3_GWCA_INIT)

#undef RSWITCH3_GWCA_INIT
#undef RSWITCH3_GWCA_NUM_ROWS
#undef RSWITCH3_GWCA_PORT_ID_ENTRY
#undef RSWITCH3_PORT_USES_GWCA
#undef RSWITCH3_GWCA_RSWITCH
#undef RSWITCH3_GWCA_INSTANCE
#undef RSWITCH3_GWCA_TX_QUEUES
#undef RSWITCH3_GWCA_TX_RING
#undef RSWITCH3_GWCA_RX_RING
#undef RSWITCH3_GWCA_PORT_TS_TIMER
#undef RSWITCH3_GWCA_TS_TIMERS
#undef RSWITCH3_GWCA_TS_RING_LEN
#undef RSWITCH3_GWCA_TS_RING_DEFINE
#undef RSWITCH3_GWCA_TS_CONFIG
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_GWCA */

#undef DT_DRV_COMPAT

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PORT)
/*
 * Per-port net_if driver.
 */
#define DT_DRV_COMPAT renesas_rcarsoc_rswitch3_port

#define RSWITCH3_PORT_MAC_ADDR_LEN 6

struct rswitch3_port_config {
	const struct device *rswitch_dev;
	const struct device *gwca; /* gateway device this interface transfers through */
	uint32_t port_id;
	uint8_t mac_addr[RSWITCH3_PORT_MAC_ADDR_LEN];
	const struct device *phy_dev;
	uint8_t num_tx_queues; /* of the gateway, one per traffic class */
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
	const struct device *ptp_clock; /* NULL: the port does not timestamp */
	uint8_t ptp_timer;              /* gPTP timer of ptp_clock */
#endif
};

struct rswitch3_port_data {
	struct net_if *iface;
	bool is_started;
	bool promisc_mode;
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER)
	uint8_t mac_addr[RSWITCH3_PORT_MAC_ADDR_LEN];
	bool mac_filter_ready;
	uint16_t mac_filter_overflow; /* joined groups without a MAC table entry */
#endif
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
	uint16_t vlan_filter_overflow; /* enabled VLANs without a VLAN table entry */
#endif
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	struct net_stats_eth stats;
	/* Hardware error totals already added to stats.errors */
	uint32_t gw_rx_errors_reported;
	uint32_t gw_tx_errors_reported;
	uint32_t etha_tx_errors_reported;
#endif
};

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER) ||                                             \
	defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
#define RSWITCH3_PORT_PEER_PROPS(n)                                                                \
	DT_NODE_HAS_PROP(n, renesas_peer_gwca_instance) + DT_NODE_HAS_PROP(n, renesas_peer_tsnes) +

BUILD_ASSERT((DT_FOREACH_STATUS_OKAY(renesas_rcarsoc_rswitch3_port, RSWITCH3_PORT_PEER_PROPS) 0) ==
		     0,
	     "the RX filters change state shared by the whole switch: no port can be handed "
	     "to another OS");
#endif

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER)

/* Entry 0 is the reset value of the hardware learning range, where a learn fails. */
#define RSWITCH3_MAC_TABLE_ENTRY(idx) ((idx) + 1U)

static int rswitch3_mac_table_write(const struct device *dev, uint32_t idx, const uint8_t *mac,
				    bool del)
{
	int ret;

	rswitch3_write(dev, FWMACTL0, RSWITCH3_MAC_TABLE_ENTRY(idx));
	rswitch3_write(dev, FWMACTL1, del ? FWMACTL1_MACED : FWMACTL1_MACHLDL);
	rswitch3_write(dev, FWMACTL2, 0U);
	rswitch3_write(dev, FWMACTL3, 0U);
	rswitch3_write(dev, FWMACTL4,
		       FIELD_PREP(FWMACTL4_MACDSLVL, GENMASK(RSWITCH3_NUM_AGENTS - 1, 0)));
	rswitch3_write(dev, FWMACTL5, sys_get_be16(&mac[0]));
	rswitch3_write(dev, FWMACTL6, sys_get_be32(&mac[2]));
	rswitch3_write(dev, FWMACTL7(0), 0U);
	rswitch3_write(dev, FWMACTL7(1), 0U);
	rswitch3_write(dev, FWMACTL8,
		       FIELD_PREP(FWMACTL8_MACDVL,
				  GENMASK(RSWITCH3_NUM_AGENTS - 1, RSWITCH3_NUM_AGENTS - 2)));

	ret = rswitch3_reg_wait(dev, FWMACTLR, FWMACTLR_MACTL, 0);
	if (ret) {
		return ret;
	}

	if ((rswitch3_read(dev, FWMACTLR) & FWMACTLR_FAILED) != 0U) {
		LOG_ERR("MAC table entry %u: %s failed (0x%08x)", idx, del ? "delete" : "learn",
			rswitch3_read(dev, FWMACTLR));
		return -EIO;
	}

	return 0;
}

/*
 * Returns -ENOSPC when the table is full, or when the address has no entry yet and
 * new_entry is false. Called with data->lock held.
 */
static int rswitch3_mac_filter_add(const struct device *dev, const uint8_t *mac, bool new_entry)
{
	struct rswitch3_data *data = dev->data;
	struct rswitch3_mac_filter_entry *entry = NULL;
	int ret;

	for (uint32_t i = 0U; i < ARRAY_SIZE(data->mac_filter); i++) {
		struct rswitch3_mac_filter_entry *e = &data->mac_filter[i];

		if ((e->users != 0U) && (memcmp(e->mac_addr, mac, sizeof(e->mac_addr)) == 0)) {
			e->users++;
			return 0;
		}

		if ((e->users == 0U) && (entry == NULL)) {
			entry = e;
		}
	}

	if ((entry == NULL) || !new_entry) {
		return -ENOSPC;
	}

	ret = rswitch3_mac_table_write(dev, entry - data->mac_filter, mac, false);
	if (ret == 0) {
		memcpy(entry->mac_addr, mac, sizeof(entry->mac_addr));
		entry->users = 1U;
	}

	return ret;
}

/* Returns -ENOENT when the address is not in the table. Called with data->lock held. */
static int rswitch3_mac_filter_remove(const struct device *dev, const uint8_t *mac)
{
	struct rswitch3_data *data = dev->data;

	for (uint32_t i = 0U; i < ARRAY_SIZE(data->mac_filter); i++) {
		struct rswitch3_mac_filter_entry *e = &data->mac_filter[i];

		if ((e->users == 0U) || (memcmp(e->mac_addr, mac, sizeof(e->mac_addr)) != 0)) {
			continue;
		}

		e->users--;
		if (e->users != 0U) {
			return 0;
		}

		return rswitch3_mac_table_write(dev, i, mac, true);
	}

	return -ENOENT;
}
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER */

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
static bool rswitch3_port_is_ptp_frame(struct net_pkt *pkt)
{
	struct net_eth_hdr *hdr = NET_ETH_HDR(pkt);
	uint16_t type = net_ntohs(hdr->type);

	if (type == NET_ETH_PTYPE_VLAN) {
		type = net_ntohs(((struct net_eth_vlan_hdr *)hdr)->type);
	}

	return type == NET_ETH_PTYPE_PTP;
}
#endif

static void rswitch3_port_rx_cb(const struct device *rswitch_dev, uint32_t port_id,
				struct net_buf *buf, const struct net_ptp_time *ts, void *user_data)
{
	const struct device *dev = user_data;
	struct rswitch3_port_data *port_data = dev->data;
	size_t len = buf->len;
	struct net_pkt *pkt;

	ARG_UNUSED(rswitch_dev);

	if ((port_data->iface == NULL) || !port_data->is_started) {
		/* iface_init() hasn't run yet, or the interface is stopped. */
		net_buf_unref(buf);
		return;
	}

	if (IS_ENABLED(CONFIG_ETH_RENESAS_RSWITCH3_GWCA_RX_ZERO_COPY)) {
		pkt = net_pkt_rx_alloc_on_iface(port_data->iface, K_NO_WAIT);
		if (pkt != NULL) {
			net_pkt_append_buffer(pkt, buf);
		} else {
			net_buf_unref(buf);
		}
	} else {
		pkt = net_pkt_rx_alloc_with_buffer(port_data->iface, len, AF_UNSPEC, 0, K_NO_WAIT);
		if ((pkt != NULL) && (net_pkt_write(pkt, buf->data, len) < 0)) {
			net_pkt_unref(pkt);
			pkt = NULL;
		}
		net_buf_unref(buf);
	}

	if (!pkt) {
		LOG_DBG("Port %u: net_pkt alloc failed, len %u", port_id, (unsigned int)len);
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
		port_data->stats.error_details.rx_no_buffer_count++;
#endif
		return;
	}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
	const struct rswitch3_port_config *cfg = dev->config;

	/* A port without ptp-clock still gets timer 0 timestamps (MTRC.DTN = 0). */
	if (cfg->ptp_clock != NULL) {
		if (ts != NULL) {
			pkt->timestamp = *ts;
			net_pkt_set_rx_timestamping(pkt, true);
		}

		if (rswitch3_port_is_ptp_frame(pkt)) {
			net_pkt_set_priority(pkt, NET_PRIORITY_CA);
		}
	}
#else
	ARG_UNUSED(ts);
#endif

	/* Packet/byte counters are updated by the Ethernet L2 (ethernet.c). */
	if (net_recv_data(port_data->iface, pkt) < 0) {
		net_pkt_unref(pkt);
	}
}

#if defined(CONFIG_NET_CHECKSUM_OFFLOAD)
/*
 * Checksums offloaded to hardware: IPv4 header, and TCP, UDP and ICMP over
 * IPv4. Without ETHERNET_CHECKSUM_SUPPORT_IPV6_HEADER the stack computes and
 * verifies TCP/UDP checksums over IPv6 itself: L4CC on an IPv6 frame with
 * extension headers is a GWCA format error, and the stack cannot leave only
 * those frames to software.
 */
#define RSWITCH3_PORT_CHKSUM_SUPPORT                                                               \
	(ETHERNET_CHECKSUM_SUPPORT_IPV4_HEADER | ETHERNET_CHECKSUM_SUPPORT_IPV4_ICMP |             \
	 ETHERNET_CHECKSUM_SUPPORT_TCP | ETHERNET_CHECKSUM_SUPPORT_UDP)
#endif /* CONFIG_NET_CHECKSUM_OFFLOAD */

static int rswitch3_port_send(const struct device *dev, struct net_pkt *pkt)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_port_data *data = dev->data;
	/* Queue tc has chain priority and egress queue tc, so the highest class goes first. */
	uint32_t tc =
		MIN((uint32_t)net_tx_priority2tc(net_pkt_priority(pkt)), cfg->num_tx_queues - 1U);
	int ts_timer = -1;
	int ret;

	if (!data->is_started) {
		return -ENETDOWN;
	}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
	if ((cfg->ptp_clock != NULL) &&
	    (rswitch3_port_is_ptp_frame(pkt) || net_pkt_is_tx_timestamping(pkt))) {
		ts_timer = cfg->ptp_timer;
	}
#endif

	ret = rswitch3_gwca_port_send(cfg->gwca, cfg->port_id, tc, pkt, ts_timer);
	if (ret) {
		LOG_DBG("Port %u: send failed (err %d)", cfg->port_id, ret);
		return ret;
	}

	/* Packet/byte counters are updated by the Ethernet L2 (ethernet.c). */
	return 0;
}

static bool rswitch3_port_link_is_up(const struct device *rswitch_dev, uint32_t port_id)
{
	struct rswitch3_data *rswitch_data = rswitch_dev->data;

	return (rswitch_data->port_link_mask & BIT(port_id)) != 0U;
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER) ||                                             \
	defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
/* A port that also feeds TSN-ES has to keep passing the frames TSN-ES filters itself. */
static bool rswitch3_port_feeds_tsnes(const struct device *dev)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_data *rswitch_data = cfg->rswitch_dev->data;

	for (uint32_t agent = 0U; agent < RSWITCH3_NUM_AGENTS; agent++) {
		const struct rswitch3_internal_port *ip = &rswitch_data->internal_ports[agent];

		if ((ip->tsnes_dev != NULL) && ((ip->fwd_mask & BIT(cfg->port_id)) != 0U)) {
			return true;
		}
	}

	return false;
}

/* Called with the lock of the switch held. */
static void rswitch3_port_apply_filters(const struct device *dev)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_port_data *data = dev->data;
	bool filter = !data->promisc_mode && !rswitch3_port_feeds_tsnes(dev);
	uint32_t set = 0U;

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER)
	if (filter && data->mac_filter_ready && (data->mac_filter_overflow == 0U)) {
		set |= FWPC0_MACSDA | FWPC0_MACRUDA;
	}
#endif
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
	if (filter && (data->vlan_filter_overflow == 0U)) {
		set |= FWPC0_VLANSA | FWPC0_VLANRU;
	}
#endif

	rswitch3_modify(cfg->rswitch_dev, FWPC0(cfg->port_id), FWPC0_MACRUDA | FWPC0_VLANRU, set);
}

static void rswitch3_port_refresh_filters(const struct device *dev)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_data *rswitch_data = cfg->rswitch_dev->data;

	k_mutex_lock(&rswitch_data->lock, K_FOREVER);
	rswitch3_port_apply_filters(dev);
	k_mutex_unlock(&rswitch_data->lock);
}
#endif

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
static int rswitch3_port_vlan_setup(const struct device *dev, struct net_if *iface, uint16_t tag,
				    bool enable)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_port_data *data = dev->data;
	struct rswitch3_data *rswitch_data = cfg->rswitch_dev->data;
	int ret;

	ARG_UNUSED(iface);

	k_mutex_lock(&rswitch_data->lock, K_FOREVER);

	/*
	 * The table is shared: no new entry while a VLAN of any port has none. The L2
	 * ignores the result, so a VLAN without an entry turns the filter off instead.
	 */
	if (enable) {
		ret = rswitch3_vlan_filter_add(cfg->rswitch_dev, tag,
					       rswitch_data->vlan_filter_overflow == 0U);
		if (ret != 0) {
			if (ret != -ENOSPC) {
				LOG_ERR("Port %u: VLAN %u not in the VLAN table (err %d)",
					cfg->port_id, tag, ret);
			}
			data->vlan_filter_overflow++;
			rswitch_data->vlan_filter_overflow++;
			ret = 0;
		}
	} else {
		ret = rswitch3_vlan_filter_remove(cfg->rswitch_dev, tag);
		if (ret == -ENOENT) {
			if (data->vlan_filter_overflow > 0U) {
				data->vlan_filter_overflow--;
				rswitch_data->vlan_filter_overflow--;
			}
			ret = 0;
		} else if (ret != 0) {
			/* The entry stays, so the VLAN is still received */
			LOG_WRN("Port %u: VLAN %u not removed from the VLAN table (err %d)",
				cfg->port_id, tag, ret);
			ret = 0;
		}
	}

	rswitch3_port_apply_filters(dev);

	k_mutex_unlock(&rswitch_data->lock);

	return ret;
}
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER */

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER)
static void rswitch3_port_mac_filter_init(const struct device *dev)
{
	static const uint8_t broadcast[] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
	static const uint8_t link_local[] = {0x01, 0x80, 0xc2, 0x00, 0x00, 0x0e};
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_port_data *data = dev->data;
	struct rswitch3_data *rswitch_data = cfg->rswitch_dev->data;
	int ret;

	memcpy(data->mac_addr, cfg->mac_addr, sizeof(data->mac_addr));

	k_mutex_lock(&rswitch_data->lock, K_FOREVER);

	ret = rswitch3_mac_filter_add(cfg->rswitch_dev, broadcast, true);
	if (ret == 0) {
		ret = rswitch3_mac_filter_add(cfg->rswitch_dev, link_local, true);
	}
	if (ret == 0) {
		ret = rswitch3_mac_filter_add(cfg->rswitch_dev, data->mac_addr, true);
	}

	if (ret == 0) {
		data->mac_filter_ready = true;
	} else {
		LOG_ERR("Port %u: MAC filter not enabled (err %d)", cfg->port_id, ret);
	}

	k_mutex_unlock(&rswitch_data->lock);
}

static int rswitch3_port_set_mac_filter_address(const struct device *dev, const uint8_t *mac)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_port_data *data = dev->data;
	struct rswitch3_data *rswitch_data = cfg->rswitch_dev->data;
	int ret;

	k_mutex_lock(&rswitch_data->lock, K_FOREVER);

	ret = rswitch3_mac_filter_add(cfg->rswitch_dev, mac, true);
	if (ret == 0) {
		/* A stale entry only lets extra frames through: keep the new address. */
		if ((rswitch3_mac_filter_remove(cfg->rswitch_dev, data->mac_addr) != 0) &&
		    data->mac_filter_ready) {
			LOG_WRN("Port %u: old MAC table entry not removed", cfg->port_id);
		}

		memcpy(data->mac_addr, mac, sizeof(data->mac_addr));
	}

	k_mutex_unlock(&rswitch_data->lock);

	return ret;
}

static int rswitch3_port_set_mac_filter_group(const struct device *dev,
					      const struct ethernet_filter *filter)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_port_data *data = dev->data;
	struct rswitch3_data *rswitch_data = cfg->rswitch_dev->data;
	const uint8_t *mac = filter->mac_address.addr;
	int ret;

	if ((filter->type != ETHERNET_FILTER_TYPE_DST_MAC_ADDRESS) ||
	    !net_eth_is_addr_multicast((struct net_eth_addr *)&filter->mac_address)) {
		return -ENOTSUP;
	}

	k_mutex_lock(&rswitch_data->lock, K_FOREVER);

	/* The table is shared: no new entry while a join of any port has none. */
	if (filter->set) {
		ret = rswitch3_mac_filter_add(cfg->rswitch_dev, mac,
					      rswitch_data->mac_filter_overflow == 0U);
		if (ret == -ENOSPC) {
			data->mac_filter_overflow++;
			rswitch_data->mac_filter_overflow++;
			ret = 0;
		}
	} else {
		ret = rswitch3_mac_filter_remove(cfg->rswitch_dev, mac);
		if (ret == -ENOENT) {
			if (data->mac_filter_overflow > 0U) {
				data->mac_filter_overflow--;
				rswitch_data->mac_filter_overflow--;
			}
			ret = 0;
		}
	}

	rswitch3_port_apply_filters(dev);

	k_mutex_unlock(&rswitch_data->lock);

	return ret;
}
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER */

static void rswitch3_port_iface_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_port_data *data = dev->data;

	data->iface = iface;

	net_if_set_link_addr(iface, (uint8_t *)cfg->mac_addr, RSWITCH3_PORT_MAC_ADDR_LEN,
			     NET_LINK_ETHERNET);

	ethernet_init(iface);

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER)
	rswitch3_port_mac_filter_init(dev);
#endif
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER) ||                                             \
	defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
	rswitch3_port_refresh_filters(dev);
#endif

	/*
	 * Link changes reported before ethernet_init() were not applied to this
	 * iface (see rswitch3_set_carrier()), so take the current state here.
	 */
	if (rswitch3_port_link_is_up(cfg->rswitch_dev, cfg->port_id)) {
		net_eth_carrier_on(iface);
	} else {
		net_if_carrier_off(iface);
	}
}

static enum ethernet_hw_caps rswitch3_port_get_capabilities(const struct device *dev,
							    struct net_if *iface)
{
	const struct rswitch3_port_config *cfg = dev->config;
	enum ethernet_hw_caps caps;

	ARG_UNUSED(iface);

	/* Matches the speeds rswitch3_set_link_state() actually programs into MPIC. */
	caps = ETHERNET_LINK_100BASE | ETHERNET_LINK_1000BASE | ETHERNET_LINK_2500BASE;

	if (cfg->num_tx_queues > 1U) {
		caps |= ETHERNET_PRIORITY_QUEUES | ETHERNET_QAV;
	}

	if (IS_ENABLED(CONFIG_NET_CHECKSUM_OFFLOAD)) {
		/* TX: GWCA direct descriptor L3CC/L4CC. RX: ETHA EACKSC ingress check. */
		caps |= ETHERNET_HW_TX_CHKSUM_OFFLOAD | ETHERNET_HW_RX_CHKSUM_OFFLOAD;
	}

	if (IS_ENABLED(CONFIG_NET_PROMISCUOUS_MODE)) {
		caps |= ETHERNET_PROMISC_MODE;
	}

	if (IS_ENABLED(CONFIG_NET_VLAN)) {
		caps |= ETHERNET_HW_VLAN;
	}

	if (IS_ENABLED(CONFIG_NET_LLDP)) {
		caps |= ETHERNET_LLDP;
	}

	if (IS_ENABLED(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER)) {
		caps |= ETHERNET_HW_FILTERING;
	}

	return caps;
}

static int rswitch3_port_set_qav(const struct device *dev, const struct ethernet_qav_param *param)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_data *rswitch_data = cfg->rswitch_dev->data;
	struct rswitch3_etha_egress *egress = &rswitch_data->egress[cfg->port_id];
	uint32_t q = (uint32_t)param->queue_id;
	uint32_t eacaec;
	uint32_t enabled;
	uint64_t others;
	uint64_t max_rate;
	uint64_t idle_slope;
	int ret = 0;

	if ((param->queue_id < 0) || (q >= cfg->num_tx_queues)) {
		return -EINVAL;
	}

	k_mutex_lock(&rswitch_data->lock, K_FOREVER);

	eacaec = rswitch3_read(cfg->rswitch_dev, RSWITCH3_ETHA_REG(cfg->port_id, EACAEC));
	enabled = eacaec & BIT(q);
	others = rswitch3_etha_cbs_total(egress, eacaec & ~BIT(q));
	max_rate = (egress->link_mbps != 0U ? egress->link_mbps : RSWITCH3_PORT_MAX_RATE_MBPS) *
		   1000000ULL;

	switch (param->type) {
	case ETHERNET_QAV_PARAM_TYPE_STATUS:
		/* An increment of 0 would stop the queue. */
		if (param->enabled && (egress->cbs_idle_slope[q] == 0U)) {
			ret = -EINVAL;
			break;
		}

		if (param->enabled &&
		    !rswitch3_etha_cbs_total_ok(others + egress->cbs_idle_slope[q], max_rate)) {
			ret = -EINVAL;
			break;
		}

		rswitch3_etha_cbs_apply(cfg->rswitch_dev, cfg->port_id, q, param->enabled);
		break;
	case ETHERNET_QAV_PARAM_TYPE_DELTA_BANDWIDTH:
	case ETHERNET_QAV_PARAM_TYPE_IDLE_SLOPE:
		if (param->type == ETHERNET_QAV_PARAM_TYPE_IDLE_SLOPE) {
			idle_slope = param->idle_slope;
		} else if (egress->link_mbps != 0U) {
			idle_slope = max_rate * param->delta_bandwidth / 100U;
		} else {
			/* The bandwidth is a share of the link rate. */
			ret = -ENETDOWN;
			break;
		}

		if ((idle_slope > max_rate) ||
		    ((enabled != 0U) &&
		     !rswitch3_etha_cbs_total_ok(others + idle_slope, max_rate)) ||
		    ((rswitch3_etha_cbs_civ(cfg->rswitch_dev, idle_slope) == 0U) &&
		     ((idle_slope != 0U) || enabled))) {
			ret = -EINVAL;
			break;
		}

		egress->cbs_idle_slope[q] = (uint32_t)idle_slope;
		rswitch3_etha_cbs_apply(cfg->rswitch_dev, cfg->port_id, q, enabled != 0U);
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	k_mutex_unlock(&rswitch_data->lock);

	return ret;
}

static int rswitch3_port_get_qav(const struct device *dev, struct ethernet_qav_param *param)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_data *rswitch_data = cfg->rswitch_dev->data;
	const struct rswitch3_etha_egress *egress = &rswitch_data->egress[cfg->port_id];
	uint32_t q = (uint32_t)param->queue_id;
	int ret = 0;

	if ((param->queue_id < 0) || (q >= cfg->num_tx_queues)) {
		return -EINVAL;
	}

	k_mutex_lock(&rswitch_data->lock, K_FOREVER);

	switch (param->type) {
	case ETHERNET_QAV_PARAM_TYPE_STATUS:
		param->enabled =
			(rswitch3_read(cfg->rswitch_dev, RSWITCH3_ETHA_REG(cfg->port_id, EACAEC)) &
			 BIT(q)) != 0U;
		break;
	case ETHERNET_QAV_PARAM_TYPE_IDLE_SLOPE:
		param->idle_slope = egress->cbs_idle_slope[q];
		break;
	case ETHERNET_QAV_PARAM_TYPE_DELTA_BANDWIDTH:
		if (egress->link_mbps == 0U) {
			ret = -ENETDOWN;
			break;
		}

		param->delta_bandwidth =
			(unsigned int)MIN((uint64_t)egress->cbs_idle_slope[q] * 100U /
						  (egress->link_mbps * 1000000ULL),
					  100U);
		break;
	case ETHERNET_QAV_PARAM_TYPE_OPER_IDLE_SLOPE:
		param->oper_idle_slope = rswitch3_etha_cbs_idle_slope(
			cfg->rswitch_dev,
			rswitch3_read(cfg->rswitch_dev,
				      RSWITCH3_ETHA_REG(cfg->port_id, EACOIVM(q))) &
				RSWITCH3_CBS_CIV_MAX);
		break;
	case ETHERNET_QAV_PARAM_TYPE_TRAFFIC_CLASS:
		param->traffic_class = q;
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	k_mutex_unlock(&rswitch_data->lock);

	return ret;
}

static int rswitch3_port_set_config(const struct device *dev, struct net_if *iface,
				    enum ethernet_config_type type,
				    const struct ethernet_config *config)
{
	struct rswitch3_port_data *data = dev->data;

	ARG_UNUSED(iface);

	switch (type) {
	case ETHERNET_CONFIG_TYPE_MAC_ADDRESS:
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER)
		return rswitch3_port_set_mac_filter_address(dev, config->mac_address.addr);
#else
		/* Forwarding to the CPU is port based: no hardware state uses this address. */
		return 0;
#endif
	case ETHERNET_CONFIG_TYPE_PROMISC_MODE:
		if (data->promisc_mode == config->promisc_mode) {
			return -EALREADY;
		}

		data->promisc_mode = config->promisc_mode;
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER) ||                                             \
	defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
		rswitch3_port_refresh_filters(dev);
#endif
		return 0;
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_MAC_FILTER)
	case ETHERNET_CONFIG_TYPE_FILTER:
		return rswitch3_port_set_mac_filter_group(dev, &config->filter);
#endif
	case ETHERNET_CONFIG_TYPE_QAV_PARAM:
		return rswitch3_port_set_qav(dev, &config->qav_param);
	default:
		return -ENOTSUP;
	}
}

static int rswitch3_port_get_config(const struct device *dev, struct net_if *iface,
				    enum ethernet_config_type type, struct ethernet_config *config)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_port_data *data = dev->data;

	ARG_UNUSED(iface);

	switch (type) {
	case ETHERNET_CONFIG_TYPE_PROMISC_MODE:
		config->promisc_mode = data->promisc_mode;
		return 0;
	case ETHERNET_CONFIG_TYPE_PRIORITY_QUEUES_NUM:
		config->priority_queues_num = cfg->num_tx_queues;
		return 0;
	case ETHERNET_CONFIG_TYPE_QAV_PARAM:
		return rswitch3_port_get_qav(dev, &config->qav_param);
#if defined(CONFIG_NET_CHECKSUM_OFFLOAD)
	case ETHERNET_CONFIG_TYPE_RX_CHECKSUM_SUPPORT:
	case ETHERNET_CONFIG_TYPE_TX_CHECKSUM_SUPPORT:
		/* IPv6 checksums are left to software in both directions. */
		config->chksum_support = RSWITCH3_PORT_CHKSUM_SUPPORT;
		return 0;
#endif
	default:
		return -ENOTSUP;
	}
}

static int rswitch3_port_start(const struct device *dev, struct net_if *iface)
{
	struct rswitch3_port_data *data = dev->data;

	ARG_UNUSED(iface);

	data->is_started = true;

	return 0;
}

static int rswitch3_port_stop(const struct device *dev, struct net_if *iface)
{
	struct rswitch3_port_data *data = dev->data;

	ARG_UNUSED(iface);

	data->is_started = false;

	return 0;
}

static const struct device *rswitch3_port_get_phy(const struct device *dev, struct net_if *iface)
{
	const struct rswitch3_port_config *cfg = dev->config;

	ARG_UNUSED(iface);

	return cfg->phy_dev;
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
static const struct device *rswitch3_port_get_ptp_clock(const struct device *dev,
							struct net_if *iface)
{
	const struct rswitch3_port_config *cfg = dev->config;

	ARG_UNUSED(iface);

	return cfg->ptp_clock;
}
#endif

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
/*
 * The Ethernet L2 calls this with ETHERNET_STATS_TYPE_COMMON for every frame
 * it counts (twice per frame), so that path must not touch the hardware: the
 * switch counter reads below are slow APB accesses (~0.5 us each). They are
 * folded in only when a caller asks for more than the common counters
 * ("net stats" and the net_mgmt request both use ETHERNET_STATS_TYPE_ALL).
 * The counters clear on read, so nothing is lost in between.
 */
static struct net_stats_eth *rswitch3_port_get_stats_type(const struct device *dev,
							  struct net_if *iface, uint32_t type)
{
	const struct rswitch3_port_config *cfg = dev->config;
	struct rswitch3_port_data *data = dev->data;
	const struct rswitch3_data *sw_data = cfg->rswitch_dev->data;
	const struct rswitch3_gwca_data *gw_data = cfg->gwca->data;
	uint32_t gw_rx_errors;
	uint32_t gw_tx_errors;
	uint32_t etha_tx_errors;
	uint32_t queue_overflow;
	uint32_t ring_full;

	ARG_UNUSED(iface);

	if ((type & ~ETHERNET_STATS_TYPE_COMMON) == 0U) {
		return &data->stats;
	}

	gw_rx_errors = gw_data->hw_rx_errors;
	gw_tx_errors = gw_data->hw_tx_errors;
	etha_tx_errors = sw_data->etha_tx_errors[cfg->port_id];

	/* Errors of the gateway are not per port, so every port of it reports the totals. */
	data->stats.errors.rx += gw_rx_errors - data->gw_rx_errors_reported;
	data->gw_rx_errors_reported = gw_rx_errors;
	data->stats.errors.tx += (gw_tx_errors - data->gw_tx_errors_reported) +
				 (etha_tx_errors - data->etha_tx_errors_reported);
	data->gw_tx_errors_reported = gw_tx_errors;
	data->etha_tx_errors_reported = etha_tx_errors;

	if (IS_ENABLED(CONFIG_NET_CHECKSUM_OFFLOAD)) {
		/* Frames the switch dropped on a bad checksum never reach rx_cb. */
		data->stats.errors.rx +=
			rswitch3_etha_cksum_err_read(cfg->rswitch_dev, cfg->port_id);
	}

	/* Frames GWCA dropped before they reached the CPU ring ("Over") or
	 * because no ring slot was armed in time ("Miss"). HW cannot tell which
	 * port they were for, so every port of a gateway reports the gateway's
	 * totals; errors.rx gets only what was added since this port last looked.
	 */
	rswitch3_gwca_rx_drops_read(cfg->gwca, &queue_overflow, &ring_full);
	data->stats.errors.rx += (queue_overflow - data->stats.error_details.rx_over_errors) +
				 (ring_full - data->stats.error_details.rx_missed_errors);
	data->stats.error_details.rx_over_errors = queue_overflow;
	data->stats.error_details.rx_missed_errors = ring_full;

	/* Frames accepted by send() but dropped by the ETHA egress queue. */
	data->stats.tx_dropped += rswitch3_etha_tx_qovf_read(cfg->rswitch_dev, cfg->port_id);

	return &data->stats;
}

static struct net_stats_eth *rswitch3_port_get_stats(const struct device *dev, struct net_if *iface)
{
	return rswitch3_port_get_stats_type(dev, iface, ETHERNET_STATS_TYPE_ALL);
}
#endif

static const struct ethernet_api rswitch3_port_api = {
	.iface_api.init = rswitch3_port_iface_init,
	.get_capabilities = rswitch3_port_get_capabilities,
	.set_config = rswitch3_port_set_config,
	.get_config = rswitch3_port_get_config,
	.send = rswitch3_port_send,
	.get_phy = rswitch3_port_get_phy,
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_VLAN_FILTER)
	.vlan_setup = rswitch3_port_vlan_setup,
#endif
	.start = rswitch3_port_start,
	.stop = rswitch3_port_stop,
#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
	.get_ptp_clock = rswitch3_port_get_ptp_clock,
#endif
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	.get_stats = rswitch3_port_get_stats,
	.get_stats_type = rswitch3_port_get_stats_type,
#endif
};

static int rswitch3_port_init(const struct device *dev)
{
	const struct rswitch3_port_config *cfg = dev->config;
	int ret;

	if (!device_is_ready(cfg->rswitch_dev)) {
		LOG_ERR("Port %u: parent R-Switch device not ready", cfg->port_id);
		return -ENODEV;
	}

	if (!device_is_ready(cfg->gwca)) {
		LOG_ERR("Port %u: gateway device not ready", cfg->port_id);
		return -ENODEV;
	}

	ret = rswitch3_gwca_attach_port(cfg->gwca, cfg->port_id, rswitch3_port_rx_cb, (void *)dev);
	if (ret) {
		LOG_ERR("Port %u: attach_port failed (err %d)", cfg->port_id, ret);
		return ret;
	}

	return 0;
}

#if defined(CONFIG_ETH_RENESAS_RSWITCH3_PTP)
/*
 * The RMAC of a port captures with the gPTP timers of the switch, so the
 * ptp-clock of a port must be a channel of the gptp_base block of its switch.
 */
#define RSWITCH3_PORT_CHECK_PTP_CLOCK(n)                                                           \
	BUILD_ASSERT(DT_NODE_HAS_COMPAT(DT_INST_PHANDLE(n, ptp_clock),                             \
					renesas_rcar_ptp_clock_channel) &&                         \
			     (DT_REG_ADDR(DT_PARENT(DT_INST_PHANDLE(n, ptp_clock))) ==             \
			      DT_REG_ADDR_BY_NAME(DT_INST_PARENT(n), gptp_base)) &&                \
			     (DT_REG_ADDR(DT_INST_PHANDLE(n, ptp_clock)) < RSWITCH3_PTP_TN),       \
		     DT_NODE_FULL_NAME(DT_DRV_INST(n)) ": ptp-clock must be a channel of the "     \
						       "R-Switch 3 gPTP timer");

#define RSWITCH3_PORT_PTP_CONFIG(n)                                                                \
	.ptp_clock = RSWITCH3_DT_DEV_OR_NULL(DT_DRV_INST(n), ptp_clock),                           \
	.ptp_timer = RSWITCH3_PORT_PTP_TIMER(DT_DRV_INST(n)),

#define RSWITCH3_PORT_PTP_CHECK(n)                                                                 \
	IF_ENABLED(DT_INST_NODE_HAS_PROP(n, ptp_clock), (RSWITCH3_PORT_CHECK_PTP_CLOCK(n)))
#else
#define RSWITCH3_PORT_PTP_CONFIG(n)
#define RSWITCH3_PORT_PTP_CHECK(n)
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_PTP */

/*
 * Only external rswitch3-port instances that name a gateway with renesas,gwca.
 */
#define RSWITCH3_PORT_INIT_EXTERNAL(n)                                                             \
	RSWITCH3_PORT_PTP_CHECK(n)                                                                 \
	static struct rswitch3_port_data rswitch3_port_data_##n;                                   \
	static const struct rswitch3_port_config rswitch3_port_config_##n = {                      \
		.rswitch_dev = DEVICE_DT_GET(DT_INST_PARENT(n)),                                   \
		.gwca = DEVICE_DT_GET(DT_INST_PHANDLE(n, renesas_gwca)),                           \
		.port_id = DT_INST_REG_ADDR(n),                                                    \
		.mac_addr = DT_INST_PROP_OR(n, local_mac_address, {0}),                            \
		.phy_dev = RSWITCH3_DT_DEV_OR_NULL(DT_DRV_INST(n), phy_handle),                    \
		.num_tx_queues = DT_PROP(DT_INST_PHANDLE(n, renesas_gwca), renesas_tx_queues),     \
		RSWITCH3_PORT_PTP_CONFIG(n)};                                                      \
	ETH_NET_DEVICE_DT_INST_DEFINE(n, rswitch3_port_init, NULL, &rswitch3_port_data_##n,        \
				      &rswitch3_port_config_##n, CONFIG_ETH_INIT_PRIORITY,         \
				      &rswitch3_port_api, NET_ETH_MTU);

#define RSWITCH3_PORT_INIT(n)                                                                      \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, renesas_gwca), (RSWITCH3_PORT_INIT_EXTERNAL(n)), ())

DT_INST_FOREACH_STATUS_OKAY(RSWITCH3_PORT_INIT)

#undef RSWITCH3_PORT_INIT
#undef RSWITCH3_PORT_INIT_EXTERNAL
#undef RSWITCH3_PORT_CHECK_PTP_CLOCK
#undef RSWITCH3_PORT_PTP_CONFIG
#undef RSWITCH3_PORT_PTP_CHECK
#undef DT_DRV_COMPAT
#endif /* CONFIG_ETH_RENESAS_RSWITCH3_PORT */
