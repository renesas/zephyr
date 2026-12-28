/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Renesas R-Car Serial Sound Interface (SSI) header file
 * @ingroup i2s_renesas_rcar_ssi
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_I2S_RENESAS_RCAR_SSI_H
#define ZEPHYR_INCLUDE_DRIVERS_I2S_RENESAS_RCAR_SSI_H

/**
 * @defgroup i2s_renesas_rcar_ssi Renesas R-Car SSI
 * @ingroup i2s_interface
 * @{
 */

/**
 * @name SSI register offsets
 * @{
 */

/** @brief Control Register offset */
#define SSI_SSICR_OFFSET  0x00
/** @brief Status Register offset */
#define SSI_SSISR_OFFSET  0x04
/** @brief Transmit Data Register offset */
#define SSI_SSITDR_OFFSET 0x08
/** @brief Receive Data Register offset */
#define SSI_SSIRDR_OFFSET 0x0C
/** @brief WS Mode Register offset */
#define SSI_SSIWSR_OFFSET 0x20
/** @brief Frequency Switching Detection Mode Register offset */
#define SSI_SSIFMR_OFFSET 0x24
/** @brief Frequency Switching Detection Status Register offset */
#define SSI_SSIFSR_OFFSET 0x28
/** @brief Control Register Extended offset */
#define SSI_SSICRE_OFFSET 0x30
/** @} */

/**
 * @name SSI SSICR Register
 * @{
 */

/** @brief FORCE bit field position */
#define SSI_SSICR_FORCE_POS 31
/** @brief FORCE bit field mask: Fixed value (write 1) */
#define SSI_SSICR_FORCE_MSK (0x1UL << SSI_SSICR_FORCE_POS)
/** @brief FIEN bit field position */
#define SSI_SSICR_FIEN_POS  29
/** @brief FIEN bit field mask: Frequency Switching Detection Interrupt Enable */
#define SSI_SSICR_FIEN_MSK  (0x1UL << SSI_SSICR_FIEN_POS)
/** @brief DMEN bit field position */
#define SSI_SSICR_DMEN_POS  28
/** @brief DMEN bit field mask: DMA Enable */
#define SSI_SSICR_DMEN_MSK  (0x1UL << SSI_SSICR_DMEN_POS)
/** @brief UIEN bit field position */
#define SSI_SSICR_UIEN_POS  27
/** @brief UIEN bit field mask: Underflow Interrupt Enable */
#define SSI_SSICR_UIEN_MSK  (0x1UL << SSI_SSICR_UIEN_POS)
/** @brief OIEN bit field position */
#define SSI_SSICR_OIEN_POS  26
/** @brief OIEN bit field mask: Overflow Interrupt Enable */
#define SSI_SSICR_OIEN_MSK  (0x1UL << SSI_SSICR_OIEN_POS)
/** @brief IIEN bit field position */
#define SSI_SSICR_IIEN_POS  25
/** @brief IIEN bit field mask: Idle Mode Interrupt Enable */
#define SSI_SSICR_IIEN_MSK  (0x1UL << SSI_SSICR_IIEN_POS)
/** @brief DIEN bit field position */
#define SSI_SSICR_DIEN_POS  24
/** @brief DIEN bit field mask: Data Interrupt Enable */
#define SSI_SSICR_DIEN_MSK  (0x1UL << SSI_SSICR_DIEN_POS)
/** @brief CHNL bit field position */
#define SSI_SSICR_CHNL_POS  22
/** @brief CHNL bit field mask: Channels per system word (23:22) */
#define SSI_SSICR_CHNL_MSK  (0x3UL << SSI_SSICR_CHNL_POS)
/** @brief DWL bit field position */
#define SSI_SSICR_DWL_POS   19
/** @brief DWL bit field mask: Data Word Length (bits 21:19) */
#define SSI_SSICR_DWL_MSK   (0x7UL << SSI_SSICR_DWL_POS)
/** @brief SWL bit field position */
#define SSI_SSICR_SWL_POS   16
/** @brief SWL bit field mask: System Word Length (bits 18:16) */
#define SSI_SSICR_SWL_MSK   (0x7UL << SSI_SSICR_SWL_POS)
/** @brief SCKD bit field position */
#define SSI_SSICR_SCKD_POS  15
/** @brief SCKD bit field mask: Serial Bit Clock Direction */
#define SSI_SSICR_SCKD_MSK  (0x1UL << SSI_SSICR_SCKD_POS)
/** @brief SWSD bit field position */
#define SSI_SSICR_SWSD_POS  14
/** @brief SWSD bit field mask: Serial WS Direction */
#define SSI_SSICR_SWSD_MSK  (0x1UL << SSI_SSICR_SWSD_POS)
/** @brief SCKP bit field position */
#define SSI_SSICR_SCKP_POS  13
/** @brief SCKP bit field mask: Serial Bit Clock Polarity */
#define SSI_SSICR_SCKP_MSK  (0x1UL << SSI_SSICR_SCKP_POS)
/** @brief SWSP bit field position */
#define SSI_SSICR_SWSP_POS  12
/** @brief SWSP bit field mask: Serial WS Polarity */
#define SSI_SSICR_SWSP_MSK  (0x1UL << SSI_SSICR_SWSP_POS)
/** @brief SPDP bit field position */
#define SSI_SSICR_SPDP_POS  11
/** @brief SPDP bit field mask: Serial Padding Polarity */
#define SSI_SSICR_SPDP_MSK  (0x1UL << SSI_SSICR_SPDP_POS)
/** @brief SDTA bit field position */
#define SSI_SSICR_SDTA_POS  10
/** @brief SDTA bit field mask: Serial Data Alignment */
#define SSI_SSICR_SDTA_MSK  (0x1UL << SSI_SSICR_SDTA_POS)
/** @brief PDTA bit field position */
#define SSI_SSICR_PDTA_POS  9
/** @brief PDTA bit field mask: Parallel Data Alignment */
#define SSI_SSICR_PDTA_MSK  (0x1UL << SSI_SSICR_PDTA_POS)
/** @brief DEL bit field position */
#define SSI_SSICR_DEL_POS   8
/** @brief DEL bit field mask: Serial Data Delay */
#define SSI_SSICR_DEL_MSK   (0x1UL << SSI_SSICR_DEL_POS)
/** @brief CKDV bit field position */
#define SSI_SSICR_CKDV_POS  4
/** @brief CKDV bit field mask: Serial Oversampling Clock Division Ratio (bits 6:4) */
#define SSI_SSICR_CKDV_MSK  (0x7UL << SSI_SSICR_CKDV_POS)
/** @brief MUEN bit field position */
#define SSI_SSICR_MUEN_POS  3
/** @brief MUEN bit field mask: Mute (Serial Data Output Disable) */
#define SSI_SSICR_MUEN_MSK  (0x1UL << SSI_SSICR_MUEN_POS)
/** @brief TRMD bit field position */
#define SSI_SSICR_TRMD_POS  1
/** @brief TRMD bit field mask: Transmit/Receive Mode Select */
#define SSI_SSICR_TRMD_MSK  (0x1UL << SSI_SSICR_TRMD_POS)
/** @brief EN bit field position */
#define SSI_SSICR_EN_POS    0
/** @brief EN bit field mask: SSI Module Enable */
#define SSI_SSICR_EN_MSK    (0x1UL << SSI_SSICR_EN_POS)
/** @} */

/**
 * @name SSI SSISR Register
 * @{
 */

/** @brief DMRQ bit field position */
#define SSI_SSISR_DMRQ_POS 28
/** @brief DMRQ bit field mask: DMA Request Status Flag */
#define SSI_SSISR_DMRQ_MSK (0x1UL << SSI_SSISR_DMRQ_POS)
/** @brief UIRQ bit field position */
#define SSI_SSISR_UIRQ_POS 27
/** @brief UIRQ bit field mask: Underflow Interrupt Status Flag */
#define SSI_SSISR_UIRQ_MSK (0x1UL << SSI_SSISR_UIRQ_POS)
/** @brief OIRQ bit field position */
#define SSI_SSISR_OIRQ_POS 26
/** @brief OIRQ bit field mask: Overflow Interrupt Status Flag */
#define SSI_SSISR_OIRQ_MSK (0x1UL << SSI_SSISR_OIRQ_POS)
/** @brief IIRQ bit field position */
#define SSI_SSISR_IIRQ_POS 25
/** @brief IIRQ bit field mask: Idle Mode Interrupt Status Flag */
#define SSI_SSISR_IIRQ_MSK (0x1UL << SSI_SSISR_IIRQ_POS)
/** @brief DIRQ bit field position */
#define SSI_SSISR_DIRQ_POS 24
/** @brief DIRQ bit field mask: Data Interrupt Status Flag */
#define SSI_SSISR_DIRQ_MSK (0x1UL << SSI_SSISR_DIRQ_POS)
/** @brief CHNO bit field position */
#define SSI_SSISR_CHNO_POS 2
/** @brief CHNO bit field mask: Channel Number (bits 3:2) */
#define SSI_SSISR_CHNO_MSK (0x3UL << SSI_SSISR_CHNO_POS)
/** @brief SWNO bit field position */
#define SSI_SSISR_SWNO_POS 1
/** @brief SWNO bit field mask: System Word Number */
#define SSI_SSISR_SWNO_MSK (0x1UL << SSI_SSISR_SWNO_POS)
/** @brief IDST bit field position */
#define SSI_SSISR_IDST_POS 0
/** @brief IDST bit field mask: Idle Mode Status Flag */
#define SSI_SSISR_IDST_MSK (0x1UL << SSI_SSISR_IDST_POS)
/** @} */

/**
 * @name SSI SSITDR Register
 * @{
 */

/** @brief SSITDR bit field position */
#define SSI_SSITDR_SSITDR_POS 0
/** @brief SSITDR bit field mask: Transmit Data */
#define SSI_SSITDR_SSITDR_MSK (0xFFFFFFFFUL << SSI_SSITDR_SSITDR_POS)
/** @} */

/**
 * @name SSI SSIRDR Register
 * @{
 */

/** @brief SSIRDR bit field position */
#define SSI_SSIRDR_SSIRDR_POS 0
/** @brief SSIRDR bit field mask: Receive Data */
#define SSI_SSIRDR_SSIRDR_MSK (0xFFFFFFFFUL << SSI_SSIRDR_SSIRDR_POS)
/** @} */

/**
 * @name SSI SSIWSR Register
 * @{
 */

/** @brief WIDTH bit field position */
#define SSI_SSIWSR_WIDTH_POS   16
/** @brief WIDTH bit field mask: SYNC Pulse Width Change */
#define SSI_SSIWSR_WIDTH_MSK   (0x1FUL << SSI_SSIWSR_WIDTH_POS)
/** @brief CONT bit field position */
#define SSI_SSIWSR_CONT_POS    8
/** @brief CONT bit field mask: WS Continue Function */
#define SSI_SSIWSR_CONT_MSK    (0x1UL << SSI_SSIWSR_CONT_POS)
/** @brief MONO bit field position */
#define SSI_SSIWSR_MONO_POS    1
/** @brief MONO bit field mask: TDM Format/Monaural Format */
#define SSI_SSIWSR_MONO_MSK    (0x1UL << SSI_SSIWSR_MONO_POS)
/** @brief WS_MODE bit field position */
#define SSI_SSIWSR_WS_MODE_POS 0
/** @brief WS_MODE bit field mask: WS Mode */
#define SSI_SSIWSR_WS_MODE_MSK (0x1UL << SSI_SSIWSR_WS_MODE_POS)
/** @} */

/**
 * @name SSI SSIFMR Register
 * @{
 */

/** @brief DTCT bit field position */
#define SSI_SSIFMR_DTCT_POS 16
/** @brief DTCT bit field mask: Frequency Switching Detection Range */
#define SSI_SSIFMR_DTCT_MSK (0x3FUL << SSI_SSIFMR_DTCT_POS)
/** @brief CTDV bit field position */
#define SSI_SSIFMR_CTDV_POS 4
/** @brief CTDV bit field mask: Bus Clock Division Ratio */
#define SSI_SSIFMR_CTDV_MSK (0x3UL << SSI_SSIFMR_CTDV_POS)
/** @brief FSEN bit field position */
#define SSI_SSIFMR_FSEN_POS 0
/** @brief FSEN bit field mask: Frequency Switching Detection Function Enable */
#define SSI_SSIFMR_FSEN_MSK (0x1UL << SSI_SSIFMR_FSEN_POS)
/** @} */

/**
 * @name SSI SSIFSR Register
 * @{
 */

/** @brief FCST bit field position */
#define SSI_SSIFSR_FCST_POS 15
/** @brief FCST bit field mask: WS Stopped Status */
#define SSI_SSIFSR_FCST_MSK (0x1UL << SSI_SSIFSR_FCST_POS)
/** @brief DSDT bit field position */
#define SSI_SSIFSR_DSDT_POS 14
/** @brief DSDT bit field mask: Frequency Switching Detection Status */
#define SSI_SSIFSR_DSDT_MSK (0x1UL << SSI_SSIFSR_DSDT_POS)
/** @brief FCNT bit field position */
#define SSI_SSIFSR_FCNT_POS 0
/** @brief FCNT bit field mask: Frequency Count Monitor */
#define SSI_SSIFSR_FCNT_MSK (0xFFFUL << SSI_SSIFSR_FCNT_POS)
/** @} */

/**
 * @name SSI SSICRE Register
 * @{
 */

/** @brief CHL2 bit field position */
#define SSI_SSICRE_CHL2_POS 0
/** @brief CHL2 bit field mask: SYNC Pulse Width (bits 1:0) */
#define SSI_SSICRE_CHL2_MSK (0x3UL << SSI_SSICRE_CHL2_POS)
/** @} */

/**
 * @name SSIU register offsets
 * @{
 */

/**
 * @brief SSI_BUSIF[x]_MODE offset
 *
 * @param x BUSIF index
 */
#define SSIU_BUSIF_MODE_OFFSET(x)   (0x00 + 0x1000 * (x))
/**
 * @brief SSI_BUSIF[x]_ADINR offset
 *
 * @param x BUSIF index
 */
#define SSIU_BUSIF_ADINR_OFFSET(x)  (0x04 + 0x1000 * (x))
/**
 * @brief SSI_CTRL[x] offset
 *
 * @param x BUSIF index
 */
#define SSIU_CONTROL_OFFSET(x)      (0x10 + 0x1000 * (x))
/** @brief SSI_BUSIF0_DALIGN offset */
#define SSIU_0_BUSIF_DALIGN_OFFSET  0x20
/** @brief SSI_BUSIF0_DALIGN2 offset */
#define SSIU_0_BUSIF_DALIGN2_OFFSET 0x24
/** @brief SSI_BUSIF1_DALIGN offset */
#define SSIU_1_BUSIF_DALIGN_OFFSET  0x1020
/** @brief SSI_BUSIF2_DALIGN offset */
#define SSIU_2_BUSIF_DALIGN_OFFSET  0x2020
/** @brief SSI_BUSIF3_DALIGN offset */
#define SSIU_3_BUSIF_DALIGN_OFFSET  0x3020
/** @brief SSI_BUSIF4_DALIGN offset */
#define SSIU_4_BUSIF_DALIGN_OFFSET  0x4020
/** @brief SSI_BUSIF5_DALIGN offset */
#define SSIU_5_BUSIF_DALIGN_OFFSET  0x5020
/** @brief SSI_BUSIF6_DALIGN offset */
#define SSIU_6_BUSIF_DALIGN_OFFSET  0x6020
/** @brief SSI_BUSIF7_DALIGN offset */
#define SSIU_7_BUSIF_DALIGN_OFFSET  0x7020
/** @brief SSIU_MODE1 offset */
#define SSIU_MODE1_OFFSET           0x8004
/** @brief SSIU_MODE2 offset */
#define SSIU_MODE2_OFFSET           0x8008
/** @brief SSIU_MODE3 offset */
#define SSIU_MODE3_OFFSET           0x800C
/** @brief SSIU_MODE4 offset */
#define SSIU_MODE4_OFFSET           0x8010
/** @brief SSIU_MODE5 offset */
#define SSIU_MODE5_OFFSET           0x8014
/** @brief SSIU_0_CONTROL offset */
#define SSIU_0_CONTROL_OFFSET       0x8018
/** @brief SSIU_STATUS offset */
#define SSIU_STATUS_OFFSET          0x8040
/** @brief SSIU_INT_ENABLE offset */
#define SSIU_INT_ENABLE_OFFSET      0x8090
/** @brief SSIU_AUDIO_CLK_SEL offset */
#define SSIU_AUDIO_CLK_SEL_OFFSET   0xA000
/**
 * @brief SSIP[x] BUSIF Data Register offset
 *
 * @param x SSIP index
 */
#define SSIP_BUSIF_OFFSET(x)        (0x00 + 0x1000 * (x))
/**
 * @brief PDMA[x] BUSIFp Data Register offset
 *
 * @param x PDMA index
 */
#define PDMA_BUSIFP_OFFSET(x)       (0x00 + 0x400 * (x))
/** @} */

/**
 * @name SSIU BUSIF Mode Register
 * @{
 */

/** @brief SFT_DIR bit field position */
#define SSIU_BUSIF_MODE_SFT_DIR_POS   20
/** @brief SFT_DIR bit field mask: Shift direction */
#define SSIU_BUSIF_MODE_SFT_DIR_MSK   (0x1UL << SSIU_BUSIF_MODE_SFT_DIR_POS)
/** @brief SFT_NUM bit field position */
#define SSIU_BUSIF_MODE_SFT_NUM_POS   16
/** @brief SFT_NUM bit field mask: Shift number */
#define SSIU_BUSIF_MODE_SFT_NUM_MSK   (0xFUL << SSIU_BUSIF_MODE_SFT_NUM_POS)
/** @brief WORD_SWAP bit field position */
#define SSIU_BUSIF_MODE_WORD_SWAP_POS 8
/** @brief WORD_SWAP bit field mask: Word swap enable */
#define SSIU_BUSIF_MODE_WORD_SWAP_MSK (0x1UL << SSIU_BUSIF_MODE_WORD_SWAP_POS)
/** @brief DMA bit field position */
#define SSIU_BUSIF_MODE_DMA_POS       0
/** @brief DMA bit field mask: DMA enable */
#define SSIU_BUSIF_MODE_DMA_MSK       (0x1UL << SSIU_BUSIF_MODE_DMA_POS)
/** @} */

/**
 * @name SSIU BUSIF Audio Information Register (ADINR)
 * @{
 */

/** @brief OTBL bit field position */
#define SSIU_BUSIF_ADINR_OTBL_POS  16
/** @brief OTBL bit field mask: Output bit length */
#define SSIU_BUSIF_ADINR_OTBL_MSK  (0x1FUL << SSIU_BUSIF_ADINR_OTBL_POS)
/** @brief CHNUM bit field position */
#define SSIU_BUSIF_ADINR_CHNUM_POS 0
/** @brief CHNUM bit field mask: Number of channels */
#define SSIU_BUSIF_ADINR_CHNUM_MSK (0xFUL << SSIU_BUSIF_ADINR_CHNUM_POS)
/** @} */

/**
 * @name SSIU Control Register
 * @{
 */

/** @brief START bit field position */
#define SSIU_CONTROL_START_POS 0
/** @brief START bit field mask: BUSIF transfer start */
#define SSIU_CONTROL_START_MSK (0x1UL << SSIU_CONTROL_START_POS)
/** @} */

/**
 * @name SSIU Status Register
 * @{
 */

/** @brief FCST bit field position */
#define SSIU_STATUS_FCST_POS 29
/** @brief FCST bit field mask: WS Stopped Status */
#define SSIU_STATUS_FCST_MSK (0x1UL << SSIU_STATUS_FCST_POS)
/** @brief DTST bit field position */
#define SSIU_STATUS_DTST_POS 28
/** @brief DTST bit field mask: Frequency Detection Status */
#define SSIU_STATUS_DTST_MSK (0x1UL << SSIU_STATUS_DTST_POS)
/** @brief UIRQ bit field position */
#define SSIU_STATUS_UIRQ_POS 27
/** @brief UIRQ bit field mask: Underflow Interrupt Status */
#define SSIU_STATUS_UIRQ_MSK (0x1UL << SSIU_STATUS_UIRQ_POS)
/** @brief OIRQ bit field position */
#define SSIU_STATUS_OIRQ_POS 26
/** @brief OIRQ bit field mask: Overflow Interrupt Status */
#define SSIU_STATUS_OIRQ_MSK (0x1UL << SSIU_STATUS_OIRQ_POS)
/** @brief IIRQ bit field position */
#define SSIU_STATUS_IIRQ_POS 25
/** @brief IIRQ bit field mask: Idle Mode Interrupt Status */
#define SSIU_STATUS_IIRQ_MSK (0x1UL << SSIU_STATUS_IIRQ_POS)
/** @brief DIRQ bit field position */
#define SSIU_STATUS_DIRQ_POS 24
/** @brief DIRQ bit field mask: Data Interrupt Status */
#define SSIU_STATUS_DIRQ_MSK (0x1UL << SSIU_STATUS_DIRQ_POS)
/** @brief UF7 bit field position */
#define SSIU_STATUS_UF7_POS  23
/** @brief UF7 bit field mask: BUSIF7 Underflow Status */
#define SSIU_STATUS_UF7_MSK  (0x1UL << SSIU_STATUS_UF7_POS)
/** @brief UF6 bit field position */
#define SSIU_STATUS_UF6_POS  22
/** @brief UF6 bit field mask: BUSIF6 Underflow Status */
#define SSIU_STATUS_UF6_MSK  (0x1UL << SSIU_STATUS_UF6_POS)
/** @brief UF5 bit field position */
#define SSIU_STATUS_UF5_POS  21
/** @brief UF5 bit field mask: BUSIF5 Underflow Status */
#define SSIU_STATUS_UF5_MSK  (0x1UL << SSIU_STATUS_UF5_POS)
/** @brief UF4 bit field position */
#define SSIU_STATUS_UF4_POS  20
/** @brief UF4 bit field mask: BUSIF4 Underflow Status */
#define SSIU_STATUS_UF4_MSK  (0x1UL << SSIU_STATUS_UF4_POS)
/** @brief UF3 bit field position */
#define SSIU_STATUS_UF3_POS  19
/** @brief UF3 bit field mask: BUSIF3 Underflow Status */
#define SSIU_STATUS_UF3_MSK  (0x1UL << SSIU_STATUS_UF3_POS)
/** @brief UF2 bit field position */
#define SSIU_STATUS_UF2_POS  18
/** @brief UF2 bit field mask: BUSIF2 Underflow Status */
#define SSIU_STATUS_UF2_MSK  (0x1UL << SSIU_STATUS_UF2_POS)
/** @brief UF1 bit field position */
#define SSIU_STATUS_UF1_POS  17
/** @brief UF1 bit field mask: BUSIF1 Underflow Status */
#define SSIU_STATUS_UF1_MSK  (0x1UL << SSIU_STATUS_UF1_POS)
/** @brief UF0 bit field position */
#define SSIU_STATUS_UF0_POS  16
/** @brief UF0 bit field mask: BUSIF0 Underflow Status */
#define SSIU_STATUS_UF0_MSK  (0x1UL << SSIU_STATUS_UF0_POS)
/** @brief OF7 bit field position */
#define SSIU_STATUS_OF7_POS  7
/** @brief OF7 bit field mask: BUSIF7 Overflow Status */
#define SSIU_STATUS_OF7_MSK  (0x1UL << SSIU_STATUS_OF7_POS)
/** @brief OF6 bit field position */
#define SSIU_STATUS_OF6_POS  6
/** @brief OF6 bit field mask: BUSIF6 Overflow Status */
#define SSIU_STATUS_OF6_MSK  (0x1UL << SSIU_STATUS_OF6_POS)
/** @brief OF5 bit field position */
#define SSIU_STATUS_OF5_POS  5
/** @brief OF5 bit field mask: BUSIF5 Overflow Status */
#define SSIU_STATUS_OF5_MSK  (0x1UL << SSIU_STATUS_OF5_POS)
/** @brief OF4 bit field position */
#define SSIU_STATUS_OF4_POS  4
/** @brief OF4 bit field mask: BUSIF4 Overflow Status */
#define SSIU_STATUS_OF4_MSK  (0x1UL << SSIU_STATUS_OF4_POS)
/** @brief OF3 bit field position */
#define SSIU_STATUS_OF3_POS  3
/** @brief OF3 bit field mask: BUSIF3 Overflow Status */
#define SSIU_STATUS_OF3_MSK  (0x1UL << SSIU_STATUS_OF3_POS)
/** @brief OF2 bit field position */
#define SSIU_STATUS_OF2_POS  2
/** @brief OF2 bit field mask: BUSIF2 Overflow Status */
#define SSIU_STATUS_OF2_MSK  (0x1UL << SSIU_STATUS_OF2_POS)
/** @brief OF1 bit field position */
#define SSIU_STATUS_OF1_POS  1
/** @brief OF1 bit field mask: BUSIF1 Overflow Status */
#define SSIU_STATUS_OF1_MSK  (0x1UL << SSIU_STATUS_OF1_POS)
/** @brief OF0 bit field position */
#define SSIU_STATUS_OF0_POS  0
/** @brief OF0 bit field mask: BUSIF0 Overflow Status */
#define SSIU_STATUS_OF0_MSK  (0x1UL << SSIU_STATUS_OF0_POS)
/** @} */

/**
 * @name SSIU Interrupt Enable Register
 * @{
 */

/** @brief FCST_IE bit field position */
#define SSIU_INT_ENABLE_FCST_IE_POS 29
/** @brief FCST_IE bit field mask: WS Stopped Interrupt Enable */
#define SSIU_INT_ENABLE_FCST_IE_MSK (0x1UL << SSIU_INT_ENABLE_FCST_IE_POS)
/** @brief DTST_IE bit field position */
#define SSIU_INT_ENABLE_DTST_IE_POS 28
/** @brief DTST_IE bit field mask: Frequency Detection Interrupt Enable */
#define SSIU_INT_ENABLE_DTST_IE_MSK (0x1UL << SSIU_INT_ENABLE_DTST_IE_POS)
/** @brief UIRQ_IE bit field position */
#define SSIU_INT_ENABLE_UIRQ_IE_POS 27
/** @brief UIRQ_IE bit field mask: Underflow Interrupt Enable */
#define SSIU_INT_ENABLE_UIRQ_IE_MSK (0x1UL << SSIU_INT_ENABLE_UIRQ_IE_POS)
/** @brief OIRQ_IE bit field position */
#define SSIU_INT_ENABLE_OIRQ_IE_POS 26
/** @brief OIRQ_IE bit field mask: Overflow Interrupt Enable */
#define SSIU_INT_ENABLE_OIRQ_IE_MSK (0x1UL << SSIU_INT_ENABLE_OIRQ_IE_POS)
/** @brief IIRQ_IE bit field position */
#define SSIU_INT_ENABLE_IIRQ_IE_POS 25
/** @brief IIRQ_IE bit field mask: Idle Mode Interrupt Enable */
#define SSIU_INT_ENABLE_IIRQ_IE_MSK (0x1UL << SSIU_INT_ENABLE_IIRQ_IE_POS)
/** @brief DIRQ_IE bit field position */
#define SSIU_INT_ENABLE_DIRQ_IE_POS 24
/** @brief DIRQ_IE bit field mask: Data Interrupt Enable */
#define SSIU_INT_ENABLE_DIRQ_IE_MSK (0x1UL << SSIU_INT_ENABLE_DIRQ_IE_POS)
/** @brief UF7_IE bit field position */
#define SSIU_INT_ENABLE_UF7_IE_POS  23
/** @brief UF7_IE bit field mask: BUSIF7 Underflow Interrupt Enable */
#define SSIU_INT_ENABLE_UF7_IE_MSK  (0x1UL << SSIU_INT_ENABLE_UF7_IE_POS)
/** @brief UF6_IE bit field position */
#define SSIU_INT_ENABLE_UF6_IE_POS  22
/** @brief UF6_IE bit field mask: BUSIF6 Underflow Interrupt Enable */
#define SSIU_INT_ENABLE_UF6_IE_MSK  (0x1UL << SSIU_INT_ENABLE_UF6_IE_POS)
/** @brief UF5_IE bit field position */
#define SSIU_INT_ENABLE_UF5_IE_POS  21
/** @brief UF5_IE bit field mask: BUSIF5 Underflow Interrupt Enable */
#define SSIU_INT_ENABLE_UF5_IE_MSK  (0x1UL << SSIU_INT_ENABLE_UF5_IE_POS)
/** @brief UF4_IE bit field position */
#define SSIU_INT_ENABLE_UF4_IE_POS  20
/** @brief UF4_IE bit field mask: BUSIF4 Underflow Interrupt Enable */
#define SSIU_INT_ENABLE_UF4_IE_MSK  (0x1UL << SSIU_INT_ENABLE_UF4_IE_POS)
/** @brief UF3_IE bit field position */
#define SSIU_INT_ENABLE_UF3_IE_POS  19
/** @brief UF3_IE bit field mask: BUSIF3 Underflow Interrupt Enable */
#define SSIU_INT_ENABLE_UF3_IE_MSK  (0x1UL << SSIU_INT_ENABLE_UF3_IE_POS)
/** @brief UF2_IE bit field position */
#define SSIU_INT_ENABLE_UF2_IE_POS  18
/** @brief UF2_IE bit field mask: BUSIF2 Underflow Interrupt Enable */
#define SSIU_INT_ENABLE_UF2_IE_MSK  (0x1UL << SSIU_INT_ENABLE_UF2_IE_POS)
/** @brief UF1_IE bit field position */
#define SSIU_INT_ENABLE_UF1_IE_POS  17
/** @brief UF1_IE bit field mask: BUSIF1 Underflow Interrupt Enable */
#define SSIU_INT_ENABLE_UF1_IE_MSK  (0x1UL << SSIU_INT_ENABLE_UF1_IE_POS)
/** @brief UF0_IE bit field position */
#define SSIU_INT_ENABLE_UF0_IE_POS  16
/** @brief UF0_IE bit field mask: BUSIF0 Underflow Interrupt Enable */
#define SSIU_INT_ENABLE_UF0_IE_MSK  (0x1UL << SSIU_INT_ENABLE_UF0_IE_POS)
/** @brief OF7_IE bit field position */
#define SSIU_INT_ENABLE_OF7_IE_POS  7
/** @brief OF7_IE bit field mask: BUSIF7 Overflow Interrupt Enable */
#define SSIU_INT_ENABLE_OF7_IE_MSK  (0x1UL << SSIU_INT_ENABLE_OF7_IE_POS)
/** @brief OF6_IE bit field position */
#define SSIU_INT_ENABLE_OF6_IE_POS  6
/** @brief OF6_IE bit field mask: BUSIF6 Overflow Interrupt Enable */
#define SSIU_INT_ENABLE_OF6_IE_MSK  (0x1UL << SSIU_INT_ENABLE_OF6_IE_POS)
/** @brief OF5_IE bit field position */
#define SSIU_INT_ENABLE_OF5_IE_POS  5
/** @brief OF5_IE bit field mask: BUSIF5 Overflow Interrupt Enable */
#define SSIU_INT_ENABLE_OF5_IE_MSK  (0x1UL << SSIU_INT_ENABLE_OF5_IE_POS)
/** @brief OF4_IE bit field position */
#define SSIU_INT_ENABLE_OF4_IE_POS  4
/** @brief OF4_IE bit field mask: BUSIF4 Overflow Interrupt Enable */
#define SSIU_INT_ENABLE_OF4_IE_MSK  (0x1UL << SSIU_INT_ENABLE_OF4_IE_POS)
/** @brief OF3_IE bit field position */
#define SSIU_INT_ENABLE_OF3_IE_POS  3
/** @brief OF3_IE bit field mask: BUSIF3 Overflow Interrupt Enable */
#define SSIU_INT_ENABLE_OF3_IE_MSK  (0x1UL << SSIU_INT_ENABLE_OF3_IE_POS)
/** @brief OF2_IE bit field position */
#define SSIU_INT_ENABLE_OF2_IE_POS  2
/** @brief OF2_IE bit field mask: BUSIF2 Overflow Interrupt Enable */
#define SSIU_INT_ENABLE_OF2_IE_MSK  (0x1UL << SSIU_INT_ENABLE_OF2_IE_POS)
/** @brief OF1_IE bit field position */
#define SSIU_INT_ENABLE_OF1_IE_POS  1
/** @brief OF1_IE bit field mask: BUSIF1 Overflow Interrupt Enable */
#define SSIU_INT_ENABLE_OF1_IE_MSK  (0x1UL << SSIU_INT_ENABLE_OF1_IE_POS)
/** @brief OF0_IE bit field position */
#define SSIU_INT_ENABLE_OF0_IE_POS  0
/** @brief OF0_IE bit field mask: BUSIF0 Overflow Interrupt Enable */
#define SSIU_INT_ENABLE_OF0_IE_MSK  (0x1UL << SSIU_INT_ENABLE_OF0_IE_POS)
/** @} */

/**
 * @name SSIU Mode Register 4
 * @{
 */

/** @brief FS_MODE bit field position */
#define SSIU_MODE4_FS_MODE_POS   13
/** @brief FS_MODE bit field mask: FS Mode */
#define SSIU_MODE4_FS_MODE_MSK   (0x1UL << SSIU_MODE4_FS_MODE_POS)
/** @brief TDM_SPLIT bit field position */
#define SSIU_MODE4_TDM_SPLIT_POS 8
/** @brief TDM_SPLIT bit field mask: TDM Split */
#define SSIU_MODE4_TDM_SPLIT_MSK (0x1UL << SSIU_MODE4_TDM_SPLIT_POS)
/** @brief TDM_EXT bit field position */
#define SSIU_MODE4_TDM_EXT_POS   0
/** @brief TDM_EXT bit field mask: TDM Extension */
#define SSIU_MODE4_TDM_EXT_MSK   (0x1UL << SSIU_MODE4_TDM_EXT_POS)
/** @} */

/**
 * @name SSIU Mode Register 5
 * @{
 */

/** @brief EX_FUNC bit field position */
#define SSIU_MODE5_EX_FUNC_POS 0
/** @brief EX_FUNC bit field mask: Extended Function Enable */
#define SSIU_MODE5_EX_FUNC_MSK (0x1UL << SSIU_MODE5_EX_FUNC_POS)
/** @} */

/**
 * @name SSIU Unit-specific Control Register
 * @{
 */

/** @brief SSI0129 bit field position */
#define SSIU_0_CONTROL_SSI0129_POS 0
/** @brief SSI0129 bit field mask: SSI0,1,2,9 Enable */
#define SSIU_0_CONTROL_SSI0129_MSK (0x1UL << SSIU_0_CONTROL_SSI0129_POS)
/** @} */

/**
 * @name SSIU Unit-specific Mode Register 1
 * @{
 */

/** @brief SSI012_3MOD bit field position */
#define SSIU_0_MODE1_SSI012_3MOD_POS 4
/** @brief SSI012_3MOD bit field mask: SSI0-2 3-Module Mode */
#define SSIU_0_MODE1_SSI012_3MOD_MSK (0x1UL << SSIU_0_MODE1_SSI012_3MOD_POS)
/** @brief SSI2_PIN bit field position */
#define SSIU_0_MODE1_SSI2_PIN_POS    2
/** @brief SSI2_PIN bit field mask: SSI2 Pin Mode */
#define SSIU_0_MODE1_SSI2_PIN_MSK    (0x3UL << SSIU_0_MODE1_SSI2_PIN_POS)
/** @brief SSI1_PIN bit field position */
#define SSIU_0_MODE1_SSI1_PIN_POS    0
/** @brief SSI1_PIN bit field mask: SSI1 Pin Mode */
#define SSIU_0_MODE1_SSI1_PIN_MSK    (0x3UL << SSIU_0_MODE1_SSI1_PIN_POS)
/** @} */

/**
 * @name SSIU Unit-specific Mode Register 2
 * @{
 */

/** @brief SSI0129_4MOD bit field position */
#define SSIU_0_MODE2_SSI0129_4MOD_POS 4
/** @brief SSI0129_4MOD bit field mask: SSI0,1,2,9 4-Module Mode */
#define SSIU_0_MODE2_SSI0129_4MOD_MSK (0x1UL << SSIU_0_MODE2_SSI0129_4MOD_POS)
/** @brief SSI0_9_PIN bit field position */
#define SSIU_0_MODE2_SSI0_9_PIN_POS   0
/** @brief SSI0_9_PIN bit field mask: SSI0-9 Pin Mode */
#define SSIU_0_MODE2_SSI0_9_PIN_MSK   (0x3UL << SSIU_0_MODE2_SSI0_9_PIN_POS)
/** @} */

/**
 * @name SSIU Unit-specific Mode Register 3
 * @{
 */

/** @brief SSI3_PIN bit field position */
#define SSIU_0_MODE3_SSI3_PIN_POS 0
/** @brief SSI3_PIN bit field mask: SSI3 Pin Mode */
#define SSIU_0_MODE3_SSI3_PIN_MSK (0x3UL << SSIU_0_MODE3_SSI3_PIN_POS)
/** @} */

/**
 * @name SSIU Audio Clock Select Register
 * @{
 */

/** @brief DIVSEL bit field position */
#define SSIU_AUDIO_CLK_SEL_DIVSEL_POS     8
/** @brief DIVSEL bit field mask: SSI Frequency Divider Select */
#define SSIU_AUDIO_CLK_SEL_DIVSEL_MSK     (0x7UL << SSIU_AUDIO_CLK_SEL_DIVSEL_POS)
/** @brief ACLK_SEL bit field position */
#define SSIU_AUDIO_CLK_SEL_ACLK_SEL_POS   4
/** @brief ACLK_SEL bit field mask: SSI Audio Clock Source Select */
#define SSIU_AUDIO_CLK_SEL_ACLK_SEL_MSK   (0x3UL << SSIU_AUDIO_CLK_SEL_ACLK_SEL_POS)
/** @brief DIVCLK_SEL bit field position */
#define SSIU_AUDIO_CLK_SEL_DIVCLK_SEL_POS 0
/** @brief DIVCLK_SEL bit field mask: SSI Divided Clock Source Select */
#define SSIU_AUDIO_CLK_SEL_DIVCLK_SEL_MSK (0x7UL << SSIU_AUDIO_CLK_SEL_DIVCLK_SEL_POS)
/** @} */

/**
 * @name SSIP BUSIF Data Register
 * @{
 */

/** @brief DATA bit field position */
#define SSIP_BUSIF_DATA_POS 0
/** @brief DATA bit field mask: BUSIF data register */
#define SSIP_BUSIF_DATA_MSK (0xFFFFFFFFUL << SSIP_BUSIF_DATA_POS)
/** @} */

/**
 * @name PDMA BUSIFp Data Register
 * @{
 */

/** @brief DATA bit field position */
#define PDMA_BUSIFP_DATA_POS 0
/** @brief DATA bit field mask: BUSIFp data register */
#define PDMA_BUSIFP_DATA_MSK (0xFFFFFFFFUL << PDMA_BUSIFP_DATA_POS)
/** @} */

/**
 * @name SSIU BUSIF error masks
 *
 * SSIU_STATUS/SSIU_INT_ENABLE underflow and overflow bits owned by an SSI instance:
 * SSI0-4 and SSI9 expose 8 BUSIFs each, SSI5-8 expose a single BUSIF.
 *
 * @{
 */

/** @brief Error bits of SSI0-4, SSI9 */
#define RCAR_SSIU_BUSIF_ERR_MASK_WIDE   0x00FF00FFU
/** @brief Error bits of SSI5-8 */
#define RCAR_SSIU_BUSIF_ERR_MASK_NARROW 0x00010001U
/** @} */

/** @brief SSIU_AUDIO_CLK_SEL.ACLK_SEL clock source */
enum i2s_rcar_ssi_clock_select {
	I2S_RCAR_CLKSEL_DIVCLK = 0,      /**< Divided clock, see SSIU_AUDIO_CLK_SEL.DIVCLK_SEL */
	I2S_RCAR_CLKSEL_BRGA = 1,        /**< BRGA output */
	I2S_RCAR_CLKSEL_BRGB = 2,        /**< BRGB output */
	I2S_RCAR_CLKSEL_AVBCOUNTER8 = 3, /**< avb_counter8 output */
};

/** @brief Frame format the SSI is configured for, derived from the i2s_config data format */
enum i2s_rcar_ssi_format {
	I2S_RCAR_FORMAT_STEREO,   /**< Stereo format */
	I2S_RCAR_FORMAT_MONAURAL, /**< Monaural format */
	I2S_RCAR_FORMAT_TDM,      /**< TDM format */
};

/** @brief SSICR.DWL values in stereo/TDM format */
enum i2s_rcar_ssi_dwl_stereo {
	I2S_RCAR_SSICR_DWL_STEREO_8,  /**< 8-bit data word */
	I2S_RCAR_SSICR_DWL_STEREO_16, /**< 16-bit data word */
	I2S_RCAR_SSICR_DWL_STEREO_18, /**< 18-bit data word */
	I2S_RCAR_SSICR_DWL_STEREO_20, /**< 20-bit data word */
	I2S_RCAR_SSICR_DWL_STEREO_22, /**< 22-bit data word */
	I2S_RCAR_SSICR_DWL_STEREO_24, /**< 24-bit data word */
	I2S_RCAR_SSICR_DWL_STEREO_32, /**< 32-bit data word */
};

/** @brief SSICR.DWL values in monaural format */
enum i2s_rcar_ssi_dwl_mono {
	I2S_RCAR_SSICR_DWL_MONO_8,  /**< 8-bit data word */
	I2S_RCAR_SSICR_DWL_MONO_16, /**< 16-bit data word */
};

/** @brief SSICR.SWL values in stereo/TDM format */
enum i2s_rcar_ssi_swl_stereo {
	I2S_RCAR_SSICR_SWL_STEREO_8,   /**< 8-bit system word */
	I2S_RCAR_SSICR_SWL_STEREO_16,  /**< 16-bit system word */
	I2S_RCAR_SSICR_SWL_STEREO_24,  /**< 24-bit system word */
	I2S_RCAR_SSICR_SWL_STEREO_32,  /**< 32-bit system word */
	I2S_RCAR_SSICR_SWL_STEREO_48,  /**< 48-bit system word */
	I2S_RCAR_SSICR_SWL_STEREO_64,  /**< 64-bit system word */
	I2S_RCAR_SSICR_SWL_STEREO_128, /**< 128-bit system word */
	I2S_RCAR_SSICR_SWL_STEREO_256, /**< 256-bit system word */
};

/** @brief SSICR.SWL values in monaural format */
enum i2s_rcar_ssi_swl_mono {
	I2S_RCAR_SSICR_SWL_MONO_16,  /**< 16-bit system word */
	I2S_RCAR_SSICR_SWL_MONO_32,  /**< 32-bit system word */
	I2S_RCAR_SSICR_SWL_MONO_48,  /**< 48-bit system word */
	I2S_RCAR_SSICR_SWL_MONO_64,  /**< 64-bit system word */
	I2S_RCAR_SSICR_SWL_MONO_96,  /**< 96-bit system word */
	I2S_RCAR_SSICR_SWL_MONO_128, /**< 128-bit system word */
	I2S_RCAR_SSICR_SWL_MONO_256, /**< 256-bit system word */
	I2S_RCAR_SSICR_SWL_MONO_512, /**< 512-bit system word */
};

/** @brief SSIU BUSIF_ADINR.OTBL values, encoded as (24 - output bit length) */
enum i2s_rcar_ssiu_busif_bit_len {
	I2S_RCAR_SSIU_BUSIF_ADINR_BIT_LEN8 = 0x10, /**< 8-bit output length */
	I2S_RCAR_SSIU_BUSIF_ADINR_BIT_LEN16 = 0x8, /**< 16-bit output length */
	I2S_RCAR_SSIU_BUSIF_ADINR_BIT_LEN18 = 0x6, /**< 18-bit output length */
	I2S_RCAR_SSIU_BUSIF_ADINR_BIT_LEN20 = 0x4, /**< 20-bit output length */
	I2S_RCAR_SSIU_BUSIF_ADINR_BIT_LEN22 = 0x2, /**< 22-bit output length */
	I2S_RCAR_SSIU_BUSIF_ADINR_BIT_LEN24 = 0x0, /**< 24-bit output length */
};

/** @} */

#endif /* ZEPHYR_INCLUDE_DRIVERS_I2S_RENESAS_RCAR_SSI_H */
