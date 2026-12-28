/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Renesas R-Car R8A78000 DMA request source identifiers
 * @ingroup renesas_r8a78000_dma
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_DMA_R8A78000_R52_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_DMA_R8A78000_R52_H_

/**
 * @defgroup renesas_r8a78000_dma Renesas R-Car R8A78000 DMARS
 * @brief DMARS (DMA Request Source IDs)
 * @ingroup devicetree-dmas
 * @{
 */

/**
 * @name RT-DMAC (WCRC blocks)
 * @{
 */

/**
 * @brief WCRC request source ID
 *
 * Valid usage:
 * @code
 * DMA_RT_WCRC_DMARS(0, 1, 2) => wcrc0_kcrc_out_rx = 0x1e
 * @endcode
 *
 * @param unit WCRC unit, 0 to 10
 * @param channel 0 or 1 (crc or kcrc)
 * @param type 0 to 3 (res_rx, in_tx, out_rx, res_multi)
 */
#define DMA_RT_WCRC_DMARS(unit, channel, type)                                                     \
	((((unit) + 1) * 0x10 + 0x8) + ((channel) * 0x4) + (type))
/** @} */

/**
 * @name SYS-DMAC
 * @{
 */

/** @brief TPU request source ID */
#define DMA_SYS_TPU_DMARS 0x17

/**
 * @brief HSCIF request source ID
 *
 * Valid usage:
 * @code
 * DMA_SYS_HSCIF_DMARS(1, 0) => hscif1_rx = 0x32
 * @endcode
 *
 * @param channel HSCIF channel, 0 to 3
 * @param tx 0 or 1 (rx or tx)
 */
#define DMA_SYS_HSCIF_DMARS(channel, tx) (((channel) * 2) + (tx) + 0x30)

/**
 * @brief MSI request source ID
 *
 * Valid usage:
 * @code
 * DMA_SYS_MSI_DMARS(6, 1) => msi6_tx = 0x4d
 * @endcode
 *
 * @param channel MSI channel, 4 to 7
 * @param tx 0 or 1 (rx or tx)
 */
#define DMA_SYS_MSI_DMARS(channel, tx) (((channel) * 2) + (tx) + 0x40)

/**
 * @brief I2C request source ID
 *
 * Valid usage:
 * @code
 * DMA_SYS_I2C_DMARS(5, 0, 1) => i2c5_mst_tx = 0x9b
 * @endcode
 *
 * @param channel I2C channel, 1 to 8
 * @param slave 0 or 1 (master or slave)
 * @param tx 0 or 1 (rx or tx)
 */
#define DMA_SYS_I2C_DMARS(channel, slave, tx)                                                      \
	(((channel) < 8) ? (((slave) * 0x10) + ((channel) * 0x2) + (tx) + 0x90)                    \
			 : (((slave) * 0x2) + (tx) + 0xB0))

/**
 * @brief DRI request source ID
 *
 * Valid usage:
 * @code
 * DMA_SYS_DRI_DMARS(4, 0) => dri40 = 0xF0
 * @endcode
 *
 * @param unit DRI unit, 0 to 7
 * @param channel 0 or 1 (rx or tx)
 */
#define DMA_SYS_DRI_DMARS(unit, channel) (((unit) * 0x4) + ((channel) * 0x2) + 0xE0)
/** @} */

/**
 * @name SCP-DMAC
 * @{
 */

/**
 * @brief I2C0 request source ID
 *
 * Valid usage:
 * @code
 * DMA_SCP_I2C0_DMARS(0, 1) => i2c0_mst_tx = 0x31
 * @endcode
 *
 * @param slave 0 or 1 (master or slave)
 * @param tx 0 or 1 (rx or tx)
 */
#define DMA_SCP_I2C0_DMARS(slave, tx) (((slave) * 2) + (tx) + 0x30)

/**
 * @brief MSI request source ID
 *
 * Valid usage:
 * @code
 * DMA_SCP_MSI_DMARS(2, 0) => msi2_rx = 0x44
 * @endcode
 *
 * @param unit MSI unit, 0 to 3
 * @param tx 0 or 1 (rx or tx)
 */
#define DMA_SCP_MSI_DMARS(unit, tx) (((unit) * 2) + (tx) + 0x40)

/**
 * @brief CANFD request source ID
 *
 * Valid usage:
 * @code
 * DMA_SCP_CANFD_DMARS(0, 0, 3) => canfd0_rf3 = 0x76
 * @endcode
 *
 * @param unit CANFD unit, 0 to 1
 * @param type 0 or 1 (rf or cf)
 * @param channel CANFD channel, 0 to 7
 */
#define DMA_SCP_CANFD_DMARS(unit, type, channel)                                                   \
	(((unit) * 0x50) + ((type) * 0x10) + ((channel) * 0x2) + 0x70)
/** @} */

/**
 * @name AUDIO-DMAC
 * @{
 */

/**
 * @brief SCU SRC request source ID
 *
 * Valid usage:
 * @code
 * DMA_AUDIO_SCU_SRC_DMARS(8, 0) => scu_srcip8 = 3
 * @endcode
 *
 * @param src_num SRC number, 0 to 9
 * @param rx 0 or 1 (ip or op, HWUM spec)
 */
#define DMA_AUDIO_SCU_SRC_DMARS(src_num, rx) (2 * (9 - (src_num)) + (rx) + 0x1)

/**
 * @brief SSI SSID request source ID
 *
 * Valid usage:
 * @code
 * DMA_AUDIO_SSI_ID_DMARS(9, 5, 1) => ssi_ssid95_tx
 * DMA_AUDIO_SSI_ID_DMARS(7, 0, 0) => ssi_ssid7_rx (ssid 5 to 8 only have 1 bufid)
 * DMA_AUDIO_SSI_ID_DMARS(2, 4, 0) => ssi_ssid24_rx
 * @endcode
 *
 * @param channel SSI channel, 0 to 9
 * @param bufid Buffer ID, 0 to 7
 * @param tx 0 or 1 (rx or tx)
 */
#define DMA_AUDIO_SSI_ID_DMARS(channel, bufid, tx)                                                 \
	(((channel) == 9)                                                                          \
		 ? ((9 - (channel)) * 0x10 + (7 - (bufid)) * 2 + (tx) + 0x16)                      \
		 : (((channel) <= 4) ? ((4 - (channel)) * 0x10 + (7 - (bufid)) * 2 + (tx) + 0x2E)  \
				     : ((8 - (channel)) * 2 + 0x26 + (tx))))

/**
 * @brief SSI SSIINDD request source ID
 *
 * Valid usage:
 * @code
 * DMA_AUDIO_SSI_INDD_DMARS(3, 1) => ssi_ssiindd3_tx = 0x8B
 * @endcode
 *
 * @param channel SSI channel, 0 to 9
 * @param tx 0 or 1 (rx or tx)
 */
#define DMA_AUDIO_SSI_INDD_DMARS(channel, tx) ((9 - (channel)) * 2 + (tx) + 0x7E)

/**
 * @brief SCU CMD request source ID
 *
 * Valid usage:
 * @code
 * DMA_AUDIO_SCU_CMD_DMARS(1) => scu_cmdop1 = 0x92
 * @endcode
 *
 * @param channel 0 or 1
 */
#define DMA_AUDIO_SCU_CMD_DMARS(channel) ((1 - (channel)) * 2 + 0x92)
/** @} */

/** @} */

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_DMA_R8A78000_R52_H_ */
