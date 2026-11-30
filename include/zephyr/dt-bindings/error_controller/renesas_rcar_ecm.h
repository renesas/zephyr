/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @ingroup error_controller_renesas_rcar_ecm
 * @brief Renesas R-Car ECM error source encoding.
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_ERROR_CONTROLLER_RENESAS_RCAR_ECM_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_ERROR_CONTROLLER_RENESAS_RCAR_ECM_H_

/**
 * @defgroup error_controller_renesas_rcar_ecm Renesas R-Car ECM Devicetree helpers
 * @ingroup error_controller_interface
 *
 * @details Devicetree macros for error sources on Renesas R-Car devices,
 * for use with the <tt>renesas,rcar-ecm</tt> binding.
 *
 * @{
 */

/**
 * Encode an R-Car ECM error source as expected for the devicetree `errctls` property.
 *
 * @param bank Index n of the ECMERRSTSRn register that holds the source
 * @param bit Bit of the source in that register, 0 to 31
 */
#define RCAR_ECM_SOURCE(bank, bit) (((bank) * 32U) + (bit))

/** @} */

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_ERROR_CONTROLLER_RENESAS_RCAR_ECM_H_ */
