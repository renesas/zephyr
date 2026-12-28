/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Renesas R-Car Audio Clock Generator (ADG) header file
 * @ingroup clock_control_renesas_rcar_adg
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_CLOCK_CONTROL_RENESAS_RCAR_ADG_H_
#define ZEPHYR_INCLUDE_DRIVERS_CLOCK_CONTROL_RENESAS_RCAR_ADG_H_

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/renesas_rcar_generic.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/dt-bindings/clock/renesas_rcar_adg.h>

/**
 * @defgroup clock_control_renesas_rcar_adg Renesas R-Car ADG
 * @ingroup clock_control_interface_ext
 * @{
 */

/**
 * @name ADG registers offset
 * ADG registers offset
 * @{
 */

/** @brief BRGA Baud Rate Setting Register offset */
#define ADG_BRRA_OFFSET            0x00
/** @brief BRGB Baud Rate Setting Register offset */
#define ADG_BRRB_OFFSET            0x04
/** @brief BRG Clock Select Register offset */
#define ADG_BRGCKR_OFFSET          0x08
/** @brief Timing Signal Enable Register offset */
#define ADG_TIM_EN_OFFSET          0x30
/** @brief AVB Clock Select Register offset */
#define ADG_AVBCKR_OFFSET          0x100
/** @brief AVB Sync Select Register 0 offset */
#define ADG_AVB_SYNC_SEL0_OFFSET   0x104
/** @brief AVB Sync Select Register 1 offset */
#define ADG_AVB_SYNC_SEL1_OFFSET   0x10C
/** @brief AVB Sync Select Register 2 offset */
#define ADG_AVB_SYNC_SEL2_OFFSET   0x110
/** @brief AVB Sync Divide Register 0 offset */
#define ADG_AVB_SYNC0_DIV0_OFFSET  0x114
/** @brief AVB Sync Divide Register 1 offset */
#define ADG_AVB_SYNC_DIV1_OFFSET   0x118
/** @brief AVB Clock Divider Comparison Value Register 0 offset */
#define ADG_AVB_CLK_DIV0_OFFSET    0x11C
/** @brief AVB Clock Divider Comparison Value Register 1 offset */
#define ADG_AVB_CLK_DIV1_OFFSET    0x120
/** @brief AVB Clock Divider Comparison Value Register 2 offset */
#define ADG_AVB_CLK_DIV2_OFFSET    0x124
/** @brief AVB Clock Divider Comparison Value Register 3 offset */
#define ADG_AVB_CLK_DIV3_OFFSET    0x128
/** @brief AVB Clock Divider Comparison Value Register 4 offset */
#define ADG_AVB_CLK_DIV4_OFFSET    0x12C
/** @brief AVB Clock Divider Comparison Value Register 5 offset */
#define ADG_AVB_CLK_DIV5_OFFSET    0x130
/** @brief AVB Clock Divider Comparison Value Register 6 offset */
#define ADG_AVB_CLK_DIV6_OFFSET    0x134
/** @brief AVB Clock Divider Comparison Value Register 7 offset */
#define ADG_AVB_CLK_DIV7_OFFSET    0x138
/** @brief AVB Clock Divider Configuration Register offset */
#define ADG_AVB_CLK_CONFIG_OFFSET  0x13C
/**
 * @brief AVB Clock Divider Comparison Value Register x offset
 *
 * @param x Register index, 0 to 7
 */
#define ADG_AVB_CLK_DIVx_OFFSET(x) (ADG_AVB_CLK_DIV0_OFFSET + 4 * x)
/** @} */

/**
 * @name BRGx Baud Rate Setting Register
 * @{
 */

/** @brief CKS bit field position */
#define ADG_BRRx_CKS_POS  8
/** @brief CKS bit field mask */
#define ADG_BRRx_CKS_MSK  (0x3UL << ADG_BRRx_CKS_POS)
/** @brief BRRx bit field position */
#define ADG_BRRx_BRRx_POS 0
/** @brief BRRx bit field mask */
#define ADG_BRRx_BRRx_MSK (0xFFUL << ADG_BRRx_BRRx_POS)
/** @} */

/**
 * @name BRG Clock Select Register
 * @{
 */

/** @brief BRGCKR[31] bit field position */
#define ADG_BRGCKR_BRGCKR_31_POS    31
/** @brief BRGCKR[31] bit field mask */
#define ADG_BRGCKR_BRGCKR_31_MSK    (0x1UL << ADG_BRGCKR_BRGCKR_31_POS)
/** @brief BRGCKR[22:20] bit field position */
#define ADG_BRGCKR_BRGCKR_20_22_POS 20
/** @brief BRGCKR[22:20] bit field mask */
#define ADG_BRGCKR_BRGCKR_20_22_MSK (0x7UL << ADG_BRGCKR_BRGCKR_20_22_POS)
/** @brief BRGCKR[18:16] bit field position */
#define ADG_BRGCKR_BRGCKR_16_18_POS 16
/** @brief BRGCKR[18:16] bit field mask */
#define ADG_BRGCKR_BRGCKR_16_18_MSK (0x7UL << ADG_BRGCKR_BRGCKR_16_18_POS)
/** @} */

/**
 * @name Timing Signal Enable Register
 * @{
 */

/** @brief BRGB_TIM_EN bit field position */
#define ADG_TIM_EN_BRGB_TIM_EN_POS       5
/** @brief BRGB_TIM_EN bit field mask */
#define ADG_TIM_EN_BRGB_TIM_EN_MSK       (0x1UL << ADG_TIM_EN_BRGB_TIM_EN_POS)
/** @brief BRGA_TIM_EN bit field position */
#define ADG_TIM_EN_BRGA_TIM_EN_POS       4
/** @brief BRGA_TIM_EN bit field mask */
#define ADG_TIM_EN_BRGA_TIM_EN_MSK       (0x1UL << ADG_TIM_EN_BRGA_TIM_EN_POS)
/** @brief AUDIO_CLKC_TIM_EN bit field position */
#define ADG_TIM_EN_AUDIO_CLKC_TIM_EN_POS 3
/** @brief AUDIO_CLKC_TIM_EN bit field mask */
#define ADG_TIM_EN_AUDIO_CLKC_TIM_EN_MSK (0x1UL << ADG_TIM_EN_AUDIO_CLKC_TIM_EN_POS)
/** @brief AUDIO_CLKB_TIM_EN bit field position */
#define ADG_TIM_EN_AUDIO_CLKB_TIM_EN_POS 2
/** @brief AUDIO_CLKB_TIM_EN bit field mask */
#define ADG_TIM_EN_AUDIO_CLKB_TIM_EN_MSK (0x1UL << ADG_TIM_EN_AUDIO_CLKB_TIM_EN_POS)
/** @brief AUDIO_CLKA_TIM_EN bit field position */
#define ADG_TIM_EN_AUDIO_CLKA_TIM_EN_POS 1
/** @brief AUDIO_CLKA_TIM_EN bit field mask */
#define ADG_TIM_EN_AUDIO_CLKA_TIM_EN_MSK (0x1UL << ADG_TIM_EN_AUDIO_CLKA_TIM_EN_POS)
/** @} */

/**
 * @name AVB Clock Select Register
 * @{
 */

/** @brief AUDIO_CLKOUT3 bit field position */
#define ADG_AVBCKR_AUDIO_CLKOUT3_POS 24
/** @brief AUDIO_CLKOUT3 bit field mask */
#define ADG_AVBCKR_AUDIO_CLKOUT3_MSK (0xFUL << ADG_AVBCKR_AUDIO_CLKOUT3_POS)
/** @brief AUDIO_CLKOUT2 bit field position */
#define ADG_AVBCKR_AUDIO_CLKOUT2_POS 16
/** @brief AUDIO_CLKOUT2 bit field mask */
#define ADG_AVBCKR_AUDIO_CLKOUT2_MSK (0xFUL << ADG_AVBCKR_AUDIO_CLKOUT2_POS)
/** @brief AUDIO_CLKOUT1 bit field position */
#define ADG_AVBCKR_AUDIO_CLKOUT1_POS 8
/** @brief AUDIO_CLKOUT1 bit field mask */
#define ADG_AVBCKR_AUDIO_CLKOUT1_MSK (0xFUL << ADG_AVBCKR_AUDIO_CLKOUT1_POS)
/** @brief AUDIO_CLKOUT0 bit field position */
#define ADG_AVBCKR_AUDIO_CLKOUT0_POS 0
/** @brief AUDIO_CLKOUT0 bit field mask */
#define ADG_AVBCKR_AUDIO_CLKOUT0_MSK (0xFUL << ADG_AVBCKR_AUDIO_CLKOUT0_POS)

/**
 * @brief AUDIO_CLKOUTx bit field position
 *
 * @param x AUDIO_CLKOUT pin index, 0 to 3
 */
#define ADG_AVBCKR_AUDIO_CLKOUTx_POS(x) (8 * x)
/**
 * @brief AUDIO_CLKOUTx bit field mask
 *
 * @param x AUDIO_CLKOUT pin index, 0 to 3
 */
#define ADG_AVBCKR_AUDIO_CLKOUTx_MSK(x) (0xFUL << (8 * x))
/** @} */

/**
 * @name AVB Sync Select Register 0
 * @{
 */

/** @brief AVB_ADG11_SYNC bit field position */
#define ADG_AVB_SYNC_SEL0_AVB_ADG11_SYNC_POS 24
/** @brief AVB_ADG11_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL0_AVB_ADG11_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL0_AVB_ADG11_SYNC_POS)
/** @brief AVB_ADG10_SYNC bit field position */
#define ADG_AVB_SYNC_SEL0_AVB_ADG10_SYNC_POS 16
/** @brief AVB_ADG10_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL0_AVB_ADG10_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL0_AVB_ADG10_SYNC_POS)
/** @brief AVB_ADG9_SYNC bit field position */
#define ADG_AVB_SYNC_SEL0_AVB_ADG9_SYNC_POS  8
/** @brief AVB_ADG9_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL0_AVB_ADG9_SYNC_MSK  (0xFFUL << ADG_AVB_SYNC_SEL0_AVB_ADG9_SYNC_POS)
/** @brief AVB_ADG8_SYNC bit field position */
#define ADG_AVB_SYNC_SEL0_AVB_ADG8_SYNC_POS  0
/** @brief AVB_ADG8_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL0_AVB_ADG8_SYNC_MSK  (0xFFUL << ADG_AVB_SYNC_SEL0_AVB_ADG8_SYNC_POS)
/** @} */

/**
 * @name AVB Sync Select Register 1
 * @{
 */

/** @brief AVB_ADG7_SYNC bit field position */
#define ADG_AVB_SYNC_SEL1_AVB_ADG7_SYNC_POS 24
/** @brief AVB_ADG7_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL1_AVB_ADG7_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL1_AVB_ADG7_SYNC_POS)
/** @brief AVB_ADG6_SYNC bit field position */
#define ADG_AVB_SYNC_SEL1_AVB_ADG6_SYNC_POS 16
/** @brief AVB_ADG6_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL1_AVB_ADG6_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL1_AVB_ADG6_SYNC_POS)
/** @brief AVB_ADG5_SYNC bit field position */
#define ADG_AVB_SYNC_SEL1_AVB_ADG5_SYNC_POS 8
/** @brief AVB_ADG5_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL1_AVB_ADG5_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL1_AVB_ADG5_SYNC_POS)
/** @brief AVB_ADG4_SYNC bit field position */
#define ADG_AVB_SYNC_SEL1_AVB_ADG4_SYNC_POS 0
/** @brief AVB_ADG4_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL1_AVB_ADG4_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL1_AVB_ADG4_SYNC_POS)
/** @} */

/**
 * @name AVB Sync Select Register 2
 * @{
 */

/** @brief AVB_ADG3_SYNC bit field position */
#define ADG_AVB_SYNC_SEL2_AVB_ADG3_SYNC_POS 24
/** @brief AVB_ADG3_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL2_AVB_ADG3_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL2_AVB_ADG3_SYNC_POS)
/** @brief AVB_ADG2_SYNC bit field position */
#define ADG_AVB_SYNC_SEL2_AVB_ADG2_SYNC_POS 16
/** @brief AVB_ADG2_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL2_AVB_ADG2_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL2_AVB_ADG2_SYNC_POS)
/** @brief AVB_ADG1_SYNC bit field position */
#define ADG_AVB_SYNC_SEL2_AVB_ADG1_SYNC_POS 8
/** @brief AVB_ADG1_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL2_AVB_ADG1_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL2_AVB_ADG1_SYNC_POS)
/** @brief AVB_ADG0_SYNC bit field position */
#define ADG_AVB_SYNC_SEL2_AVB_ADG0_SYNC_POS 0
/** @brief AVB_ADG0_SYNC bit field mask */
#define ADG_AVB_SYNC_SEL2_AVB_ADG0_SYNC_MSK (0xFFUL << ADG_AVB_SYNC_SEL2_AVB_ADG0_SYNC_POS)
/** @} */

/**
 * @name AVB Sync Divide Register 0
 * @{
 */

/** @brief DIV2 bit field position */
#define ADG_AVB_SYNC0_DIV0_DIV2_POS 8
/** @brief DIV2 bit field mask */
#define ADG_AVB_SYNC0_DIV0_DIV2_MSK (0xFUL << ADG_AVB_SYNC0_DIV0_DIV2_POS)
/** @brief DIV1 bit field position */
#define ADG_AVB_SYNC0_DIV0_DIV1_POS 4
/** @brief DIV1 bit field mask */
#define ADG_AVB_SYNC0_DIV0_DIV1_MSK (0xFUL << ADG_AVB_SYNC0_DIV0_DIV1_POS)
/** @brief DIV0 bit field position */
#define ADG_AVB_SYNC0_DIV0_DIV0_POS 0
/** @brief DIV0 bit field mask */
#define ADG_AVB_SYNC0_DIV0_DIV0_MSK (0xFUL << ADG_AVB_SYNC0_DIV0_DIV0_POS)
/** @} */

/**
 * @name AVB Sync Divide Register 1
 * @{
 */

/** @brief DIV7 bit field position */
#define ADG_AVB_SYNC_DIV1_DIV7_POS 28
/** @brief DIV7 bit field mask */
#define ADG_AVB_SYNC_DIV1_DIV7_MSK (0xFUL << ADG_AVB_SYNC_DIV1_DIV7_POS)
/** @brief DIV6 bit field position */
#define ADG_AVB_SYNC_DIV1_DIV6_POS 24
/** @brief DIV6 bit field mask */
#define ADG_AVB_SYNC_DIV1_DIV6_MSK (0xFUL << ADG_AVB_SYNC_DIV1_DIV6_POS)
/** @brief DIV5 bit field position */
#define ADG_AVB_SYNC_DIV1_DIV5_POS 20
/** @brief DIV5 bit field mask */
#define ADG_AVB_SYNC_DIV1_DIV5_MSK (0xFUL << ADG_AVB_SYNC_DIV1_DIV5_POS)
/** @brief DIV4 bit field position */
#define ADG_AVB_SYNC_DIV1_DIV4_POS 16
/** @brief DIV4 bit field mask */
#define ADG_AVB_SYNC_DIV1_DIV4_MSK (0xFUL << ADG_AVB_SYNC_DIV1_DIV4_POS)
/** @brief DIV3 bit field position */
#define ADG_AVB_SYNC_DIV1_DIV3_POS 12
/** @brief DIV3 bit field mask */
#define ADG_AVB_SYNC_DIV1_DIV3_MSK (0xFUL << ADG_AVB_SYNC_DIV1_DIV3_POS)
/** @brief DIV2 bit field position */
#define ADG_AVB_SYNC_DIV1_DIV2_POS 8
/** @brief DIV2 bit field mask */
#define ADG_AVB_SYNC_DIV1_DIV2_MSK (0xFUL << ADG_AVB_SYNC_DIV1_DIV2_POS)
/** @brief DIV1 bit field position */
#define ADG_AVB_SYNC_DIV1_DIV1_POS 4
/** @brief DIV1 bit field mask */
#define ADG_AVB_SYNC_DIV1_DIV1_MSK (0xFUL << ADG_AVB_SYNC_DIV1_DIV1_POS)
/** @brief DIV0 bit field position */
#define ADG_AVB_SYNC_DIV1_DIV0_POS 0
/** @brief DIV0 bit field mask */
#define ADG_AVB_SYNC_DIV1_DIV0_MSK (0xFUL << ADG_AVB_SYNC_DIV1_DIV0_POS)
/** @} */

/**
 * @name AVB Clock Divider Comparison Value Register 0
 * @{
 */

/** @brief COMP_VALUE bit field position */
#define ADG_AVB_CLK_DIV0_COMP_VALUE_POS 0
/** @brief COMP_VALUE bit field mask */
#define ADG_AVB_CLK_DIV0_COMP_VALUE_MSK (0x3FFFFUL << ADG_AVB_CLK_DIV0_COMP_VALUE_POS)
/** @} */

/**
 * @name AVB Clock Divider Comparison Value Register 1
 * @{
 */

/** @brief COMP_VALUE bit field position */
#define ADG_AVB_CLK_DIV1_COMP_VALUE_POS 0
/** @brief COMP_VALUE bit field mask */
#define ADG_AVB_CLK_DIV1_COMP_VALUE_MSK (0x3FFFFUL << ADG_AVB_CLK_DIV1_COMP_VALUE_POS)
/** @} */

/**
 * @name AVB Clock Divider Comparison Value Register 2
 * @{
 */

/** @brief COMP_VALUE bit field position */
#define ADG_AVB_CLK_DIV2_COMP_VALUE_POS 0
/** @brief COMP_VALUE bit field mask */
#define ADG_AVB_CLK_DIV2_COMP_VALUE_MSK (0x3FFFFUL << ADG_AVB_CLK_DIV2_COMP_VALUE_POS)
/** @} */

/**
 * @name AVB Clock Divider Comparison Value Register 3
 * @{
 */

/** @brief COMP_VALUE bit field position */
#define ADG_AVB_CLK_DIV3_COMP_VALUE_POS 0
/** @brief COMP_VALUE bit field mask */
#define ADG_AVB_CLK_DIV3_COMP_VALUE_MSK (0x3FFFFUL << ADG_AVB_CLK_DIV3_COMP_VALUE_POS)
/** @} */

/**
 * @name AVB Clock Divider Comparison Value Register 4
 * @{
 */

/** @brief COMP_VALUE bit field position */
#define ADG_AVB_CLK_DIV4_COMP_VALUE_POS 0
/** @brief COMP_VALUE bit field mask */
#define ADG_AVB_CLK_DIV4_COMP_VALUE_MSK (0x3FFFFUL << ADG_AVB_CLK_DIV4_COMP_VALUE_POS)
/** @} */

/**
 * @name AVB Clock Divider Comparison Value Register 5
 * @{
 */

/** @brief COMP_VALUE bit field position */
#define ADG_AVB_CLK_DIV5_COMP_VALUE_POS 0
/** @brief COMP_VALUE bit field mask */
#define ADG_AVB_CLK_DIV5_COMP_VALUE_MSK (0x3FFFFUL << ADG_AVB_CLK_DIV5_COMP_VALUE_POS)
/** @} */

/**
 * @name AVB Clock Divider Comparison Value Register 6
 * @{
 */

/** @brief COMP_VALUE bit field position */
#define ADG_AVB_CLK_DIV6_COMP_VALUE_POS 0
/** @brief COMP_VALUE bit field mask */
#define ADG_AVB_CLK_DIV6_COMP_VALUE_MSK (0x3FFFFUL << ADG_AVB_CLK_DIV6_COMP_VALUE_POS)
/** @} */

/**
 * @name AVB Clock Divider Comparison Value Register 7
 * @{
 */

/** @brief COMP_VALUE bit field position */
#define ADG_AVB_CLK_DIV7_COMP_VALUE_POS 0
/** @brief COMP_VALUE bit field mask */
#define ADG_AVB_CLK_DIV7_COMP_VALUE_MSK (0x3FFFFUL << ADG_AVB_CLK_DIV7_COMP_VALUE_POS)
/** @} */

/**
 * @name AVB Clock Divider Configuration Register
 * @{
 */

/** @brief DIV_EN_COM bit field position */
#define ADG_AVB_CLK_CONFIG_DIV_EN_COM_POS 31
/** @brief DIV_EN_COM bit field mask */
#define ADG_AVB_CLK_CONFIG_DIV_EN_COM_MSK (0x1UL << ADG_AVB_CLK_CONFIG_DIV_EN_COM_POS)
/** @brief DIV_EN bit field position */
#define ADG_AVB_CLK_CONFIG_DIV_EN_POS     0
/** @brief DIV_EN bit field mask */
#define ADG_AVB_CLK_CONFIG_DIV_EN_MSK     (0xFFUL << ADG_AVB_CLK_CONFIG_DIV_EN_POS)
/** @} */

/**
 * @name AVB Clock Divider Comparison Value Fields
 * @{
 */

/** @brief INTEGRAL bit field position */
#define ADG_AVB_CLK_DIV_INTEGRAL_POS   6
/** @brief INTEGRAL bit field mask */
#define ADG_AVB_CLK_DIV_INTEGRAL_MSK   (0xFFFUL << ADG_AVB_CLK_DIV_INTEGRAL_POS)
/** @brief FRACTIONAL bit field position */
#define ADG_AVB_CLK_DIV_FRACTIONAL_POS 0
/** @brief FRACTIONAL bit field mask */
#define ADG_AVB_CLK_DIV_FRACTIONAL_MSK (0x3FUL << ADG_AVB_CLK_DIV_FRACTIONAL_POS)
/** @} */

/**
 * @brief Clock input source of a BRG unit.
 *
 * Values match the BRGCKR.BRGCKR[22:20] (BRGA) and BRGCKR.BRGCKR[18:16] (BRGB) bit fields.
 */
enum i2s_rcar_audio_brg_clkin {
	BRG_CLKIN_AUDIO_CLKA = 0, /**< External clock on the AUDIO_CLKA pin */
	BRG_CLKIN_AUDIO_CLKB = 1, /**< External clock on the AUDIO_CLKB pin */
	BRG_CLKIN_S0D4 = 2,       /**< S0D4 internal clock */
	BRG_CLKIN_S0D4_x = 3,     /**< S0D4 internal clock (alias of BRG_CLKIN_S0D4) */
	BRG_CLKIN_AUDIO_CLKC = 4, /**< External clock on the AUDIO_CLKC pin */
};

/**
 * @brief Clock source driving an AUDIO_CLKOUTx pin.
 *
 * Values match the AVBCKR.AUDIO_CLKOUTx bit fields. BRGA and BRGB are also used as BRG unit
 * indexes into the brg_rate[] and brg_clk_sel[] arrays. Since BRGCKR.BRGCKR[31] selects a
 * single BRG unit for all AUDIO_CLKOUT pins, BRGA and BRGB cannot be mixed across pins.
 */
enum i2s_rcar_audio_clkout {
	BRGA = 0,            /**< BRGA output */
	BRGB = 1,            /**< BRGB output */
	AVB_COUNTER8_0 = 8,  /**< avb_counter8 channel 0 output */
	AVB_COUNTER8_1 = 9,  /**< avb_counter8 channel 1 output */
	AVB_COUNTER8_2 = 10, /**< avb_counter8 channel 2 output */
	AVB_COUNTER8_3 = 11, /**< avb_counter8 channel 3 output */
	AVB_COUNTER8_4 = 12, /**< avb_counter8 channel 4 output */
	AVB_COUNTER8_5 = 13, /**< avb_counter8 channel 5 output */
	AVB_COUNTER8_6 = 14, /**< avb_counter8 channel 6 output */
	AVB_COUNTER8_7 = 15, /**< avb_counter8 channel 7 output */
};

/** @brief Reference to a CPG clock the ADG driver depends on */
struct rcar_adg_clock_config {
	const struct device *clock_dev; /**< CPG clock controller device */
	rcar_generic_clk_t cpg;         /**< Clock identifier */
};

/** @brief Rates of the clock signals the ADG can output on the AUDIO_CLKOUT pins */
struct i2s_rcar_adg_clkout {
	uint32_t brga_hz;            /**< BRGA output rate */
	uint32_t brgb_hz;            /**< BRGB output rate */
	uint32_t avb_counter8_hz[8]; /**< avb_counter8 per-channel output rates */
};

/** @brief Rates of the clock signals that can feed the ADG clock generators */
struct i2s_rcar_adg_clk_rate {
	uint32_t audio_clka_hz; /**< Frequency of the signal input to AUDIO_CLKA pin */
	uint32_t audio_clkb_hz; /**< Frequency of the signal input to AUDIO_CLKB pin */
	uint32_t audio_clkc_hz; /**< Frequency of the signal input to AUDIO_CLKC pin */
	uint32_t audio_s0d4_hz; /**< Frequency of the S0D4 internal clock, a BRGx input */
	uint32_t audio_s0d1_hz; /**< Frequency of the S0D1 internal clock, avb_counter8 input */
};

/** @brief Device tree derived configuration of an ADG instance */
struct clock_control_renesas_adg_cfg {
	DEVICE_MMIO_ROM;                         /**< ADG register region, must be first */
	const struct pinctrl_dev_config *pincfg; /**< ADG pin config */
	/** ADG module clock, gates register access */
	struct rcar_adg_clock_config dev_pclk;
	struct rcar_adg_clock_config dev_s0d4;        /**< S0D4 internal clock control instance */
	struct rcar_adg_clock_config dev_s0d1;        /**< S0D1 internal clock control instance */
	struct i2s_rcar_adg_clk_rate *clkin_src_rate; /**< Rates of the ADG clock input sources */
	uint8_t brg_clk_sel[2];                       /**< Input clock source of each BRG unit */
};

/** @brief Run time state of an ADG instance */
struct clock_control_renesas_adg_data {
	DEVICE_MMIO_RAM;              /**< ADG register region, must be first */
	uint32_t brg_rate[2];         /**< Current BRGA/BRGB output rates */
	uint32_t avbcounter8_rate[8]; /**< Current avb_counter8 channel output rates */
	uint32_t clkout_src[4];       /**< Clock source routed to each AUDIO_CLKOUT pin */
	struct k_mutex lock;          /**< Mutex lock for this device API */
};

/** @} */

#endif /* ZEPHYR_INCLUDE_DRIVERS_CLOCK_CONTROL_RENESAS_RCAR_ADG_H_ */
