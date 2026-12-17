/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Renesas R-Car Audio Clock Generator (ADG) clock identifiers
 * @ingroup renesas_rcar_adg_clocks
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_CLOCK_RENESAS_RCAR_ADG_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_CLOCK_RENESAS_RCAR_ADG_H_

/**
 * @defgroup renesas_rcar_adg_clocks Renesas R-Car ADG clock identifiers
 * @brief Clock identifiers for the Renesas R-Car Audio Clock Generator (ADG).
 * @ingroup devicetree-clocks
 *
 * A clock identifier is the single clock cell of an ADG consumer, and the subsystem value
 * passed to the clock_control API. It is split in two byte wide fields, of which at most one
 * is non-zero:
 *
 * - [15:8] AUDIO_CLKOUT pin, see RCAR_ADG_AUDIO_CLKOUTx. Acting on a pin acts on whichever
 *   clock source the device tree routed to it through "audio-clkout-sel".
 * - [7:0] ADG internal clock source, see RCAR_ADG_AUDIO_*. Acting on a source acts on the
 *   generator itself, no matter which pin it is routed to.
 *
 * The values below are driver level ids, they are not the values of the matching ADG register
 * fields. The driver translates them, see enum i2s_rcar_audio_clkout in
 * `<zephyr/drivers/clock_control/renesas_rcar_adg.h>`.
 *
 * @{
 */

/** @brief Mask of the AUDIO_CLKOUT pin field */
#define RCAR_ADG_CLKOUT_MASK      (0xFF00)
/** @brief Mask of the clock source field */
#define RCAR_ADG_SOURCECLOCK_MASK (0x00FF)

/** @brief Position of the AUDIO_CLKOUT pin field */
#define RCAR_ADG_CLKOUT_POS (8)
/** @brief Position of the clock source field */
#define RCAR_ADG_CLKSRC_POS (0)

/**
 * @name ADG output pin
 *
 * Encoded one based so that a pin id is never 0, which would collide with a plain clock
 * source id. The driver recovers the pin index by subtracting RCAR_ADG_AUDIO_CLKOUT0.
 * @{
 */

/** @brief AUDIO_CLKOUT0 pin */
#define RCAR_ADG_AUDIO_CLKOUT0 ((1 << RCAR_ADG_CLKOUT_POS) & RCAR_ADG_CLKOUT_MASK)
/** @brief AUDIO_CLKOUT1 pin */
#define RCAR_ADG_AUDIO_CLKOUT1 ((2 << RCAR_ADG_CLKOUT_POS) & RCAR_ADG_CLKOUT_MASK)
/** @brief AUDIO_CLKOUT2 pin */
#define RCAR_ADG_AUDIO_CLKOUT2 ((3 << RCAR_ADG_CLKOUT_POS) & RCAR_ADG_CLKOUT_MASK)
/** @brief AUDIO_CLKOUT3 pin */
#define RCAR_ADG_AUDIO_CLKOUT3 ((4 << RCAR_ADG_CLKOUT_POS) & RCAR_ADG_CLKOUT_MASK)
/** @} */

/**
 * @brief Helper to reference an AUDIO_CLKOUT pin by number
 *
 * Example: `clocks = <&adg0 ADG_CLKOUT(0)>;`
 *
 * @param SOURCE Literal pin number in the 0 to 3 range
 */
#define ADG_CLKOUT(SOURCE) (RCAR_ADG_AUDIO_CLKOUT##SOURCE)

/**
 * @name ADG clock output sources
 *
 * BRGA and BRGB are the two baud rate generators, AVB0 to AVB7 the eight avb_counter8
 * channels. RCAR_ADG_AUDIO_NONE is 0, so it sets neither field and marks an AUDIO_CLKOUT pin
 * as unused in "audio-clkout-sel".
 * @{
 */

/** @brief No clock source */
#define RCAR_ADG_AUDIO_NONE ((0 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief BRGA baud rate generator */
#define RCAR_ADG_AUDIO_BRGA ((1 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief BRGB baud rate generator */
#define RCAR_ADG_AUDIO_BRGB ((2 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief avb_counter8 channel 0 */
#define RCAR_ADG_AUDIO_AVB0 ((3 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief avb_counter8 channel 1 */
#define RCAR_ADG_AUDIO_AVB1 ((4 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief avb_counter8 channel 2 */
#define RCAR_ADG_AUDIO_AVB2 ((5 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief avb_counter8 channel 3 */
#define RCAR_ADG_AUDIO_AVB3 ((6 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief avb_counter8 channel 4 */
#define RCAR_ADG_AUDIO_AVB4 ((7 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief avb_counter8 channel 5 */
#define RCAR_ADG_AUDIO_AVB5 ((8 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief avb_counter8 channel 6 */
#define RCAR_ADG_AUDIO_AVB6 ((9 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief avb_counter8 channel 7 */
#define RCAR_ADG_AUDIO_AVB7 ((10 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/*
 * External clocks on the AUDIO_CLKA, AUDIO_CLKB and AUDIO_CLKC pins. They are inputs of the ADG,
 * so they can only be read (clock_control_get_rate() returns the clock-frequency of the clock
 * node of the ADG), not enabled or set.
 */
/** @brief External AUDIO_CLKA clock input */
#define RCAR_ADG_AUDIO_CLKA ((11 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief External AUDIO_CLKB clock input */
#define RCAR_ADG_AUDIO_CLKB ((12 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @brief External AUDIO_CLKC clock input */
#define RCAR_ADG_AUDIO_CLKC ((13 << RCAR_ADG_CLKSRC_POS) & RCAR_ADG_SOURCECLOCK_MASK)
/** @} */

/**
 * @brief Helper to reference a clock source by name
 *
 * Example: `clocks = <&adg0 ADG_CLKSRC(BRGA)>;`
 *
 * @param SOURCE One of NONE, BRGA, BRGB, AVB0 to AVB7, CLKA, CLKB or CLKC
 */
#define ADG_CLKSRC(SOURCE) (RCAR_ADG_AUDIO_##SOURCE)

/**
 * @name BRG input clock select
 *
 * Values of the "brga-clk-sel" and "brgb-clk-sel" properties. Unlike the ids above these are
 * the raw BRGCKR clock select field values, see enum i2s_rcar_audio_brg_clkin. CLKA, CLKB and
 * CLKC are the external clocks on the AUDIO_CLKA, AUDIO_CLKB and AUDIO_CLKC pins, S0D4 is an
 * internal clock supplied by the CPG.
 * @{
 */

/** @brief External clock on the AUDIO_CLKA pin */
#define RCAR_ADG_BRG_CLKIN_CLKA 0
/** @brief External clock on the AUDIO_CLKB pin */
#define RCAR_ADG_BRG_CLKIN_CLKB 1
/** @brief S0D4 internal clock */
#define RCAR_ADG_BRG_CLKIN_S0D4 2
/** @brief External clock on the AUDIO_CLKC pin */
#define RCAR_ADG_BRG_CLKIN_CLKC 4
/** @} */

/**
 * @brief Helper to select a BRG input clock
 *
 * Example: `brga-clk-sel = <ADG_BRGSRC(CLKA)>;`
 *
 * @param SOURCE One of CLKA, CLKB, CLKC or S0D4
 */
#define ADG_BRGSRC(SOURCE) (RCAR_ADG_BRG_CLKIN_##SOURCE)

/** @} */

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_CLOCK_RENESAS_RCAR_ADG_H_ */
