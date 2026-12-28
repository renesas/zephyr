/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Renesas R-Car Multi Protocol PHY (MP-PHY) header file
 * @ingroup renesas_rcar_mp_phy_interface
 */

#ifndef ZEPHYR_DRIVERS_MISC_RENESAS_RCAR_MP_PHY_H_
#define ZEPHYR_DRIVERS_MISC_RENESAS_RCAR_MP_PHY_H_

/**
 * @defgroup renesas_rcar_mp_phy_interface Renesas R-Car MP-PHY
 * @ingroup misc_interfaces
 * @{
 */

/** @brief Protocol an MP-PHY channel is used for */
enum mp_phy_renesas_rcar_type {
	MP_PHY_TYPE_PCIE, /**< PCIe */
	MP_PHY_TYPE_ETH,  /**< Ethernet */
	MP_PHY_TYPE_USB,  /**< USB */
};

/** @brief MP-PHY channel and lane selection of a PHY consumer */
struct mp_phy_renesas_rcar_cfg {
	/** Channel index, less than @kconfig{CONFIG_RENESAS_RCAR_MP_PHY_NUM_CHANNELS} */
	uint8_t channel;
	/** Lane index within the channel */
	uint8_t lane;
	/** Protocol, must match the interface assigned to the channel in the devicetree */
	enum mp_phy_renesas_rcar_type type;
};

/**
 * @brief Prepare an MP-PHY channel for power on.
 *
 * Load the PHY firmware and set up the channel for the requested protocol. Return immediately
 * if the channel is already prepared. Only @ref MP_PHY_TYPE_ETH is supported.
 *
 * @param dev MP-PHY device
 * @param phy_cfg Channel to prepare
 *
 * @retval 0 Success, or channel already prepared
 * @retval -EINVAL Channel index out of range, or protocol invalid or not matching the interface
 *         assigned to the channel
 * @retval -ENOTSUP Protocol not supported
 */
int mp_phy_renesas_rcar_prepare(const struct device *dev, struct mp_phy_renesas_rcar_cfg phy_cfg);

/**
 * @brief Power on an MP-PHY channel.
 *
 * Start the PHY firmware and wait for the channel to complete its initialization. The channel
 * must have been prepared with mp_phy_renesas_rcar_prepare(), and its index is not checked.
 * Only @ref MP_PHY_TYPE_ETH is supported.
 *
 * @param dev MP-PHY device
 * @param phy_cfg Channel to power on
 *
 * @retval 0 Success
 * @retval -ETIME Channel initialization timed out
 * @retval -ENOTSUP Protocol not supported
 */
int mp_phy_renesas_rcar_power_on(const struct device *dev, struct mp_phy_renesas_rcar_cfg phy_cfg);

/**
 * @brief Get the run status of an MP-PHY channel.
 *
 * The channel index is not checked.
 *
 * @param dev MP-PHY device
 * @param phy_cfg Channel to query
 *
 * @retval 1 Channel powered on by mp_phy_renesas_rcar_power_on()
 * @retval 0 Channel not powered on
 */
uint8_t mp_phy_renesas_rcar_get_run_status(const struct device *dev,
					   struct mp_phy_renesas_rcar_cfg phy_cfg);

/** @} */

#endif /* ZEPHYR_DRIVERS_MISC_RENESAS_RCAR_MP_PHY_H_ */
