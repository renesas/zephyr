/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief TI DP83869 Ethernet PHY devicetree constants
 * @ingroup ti_dp83869_dt
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_ETHERNET_PHY_TI_DP83869_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_ETHERNET_PHY_TI_DP83869_H_

/**
 * @defgroup ti_dp83869_dt TI DP83869 devicetree constants
 * @ingroup ethernet_phy
 * @{
 */

/**
 * @name PHY CTRL bits
 * @{
 */

/** @brief FIFO depth of 4 bytes/nibbles */
#define DP83869_FIFO_DEPTH_4B_NIB 0x01U
/** @} */

/**
 * @name Operation mode
 *
 * Values of the "ti,op-mode" property.
 * @{
 */

/** @brief RGMII to copper Ethernet */
#define DP83869_OP_MODE_RGMII_COPPER_ETHERNET 0
/** @brief SGMII to copper Ethernet */
#define DP83869_OP_MODE_SGMII_COPPER_ETHERNET 6
/** @} */

/** @} */

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_ETHERNET_PHY_TI_DP83869_H_ */
