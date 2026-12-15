/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_RENESAS_RH850U2A_PINCTRL_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_RENESAS_RH850U2A_PINCTRL_H_

#include "pinctrl-rh850-common.h"

/* Port definition */
#define PORT_00                                                                               \
	(1 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 0 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 00 */
#define PORT_01                                                                               \
	(2 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 1 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 01 */
#define PORT_02                                                                               \
	(3 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 2 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 02 */
#define PORT_03                                                                               \
	(4 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 3 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 03 */
#define PORT_04                                                                               \
	(5 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 4 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 04 */
#define PORT_05                                                                               \
	(6 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 5 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 05 */
#define PORT_06                                                                               \
	(7 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 6 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 06 */
#define PORT_08                                                                               \
	(8 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 8 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 08 */
#define PORT_09                                                                               \
	(9 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 9 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 09 */

#define PORT_10                                                                               \
	(10 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 10 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 10 */
#define PORT_11                                                                               \
	(11 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 11 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 11 */
#define PORT_12                                                                               \
	(12 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 12 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 12 */
#define PORT_17                                                                               \
	(13 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 17 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 17 */
#define PORT_18                                                                               \
	(14 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 18 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 18 */
#define PORT_19                                                                               \
	(15 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 19 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 19 */

#define PORT_20                                                                               \
	(16 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 20 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 20 */
#define PORT_21                                                                               \
	(17 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 21 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 21 */
#define PORT_22                                                                               \
	(18 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 22 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 22 */
#define PORT_23                                                                               \
	(19 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 23 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 23 */
#define PORT_24                                                                               \
	(20 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 24 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 24 */

#define PORT_JP00                                                                             \
	(255 << RH850_PORT_PWE_POS | 1 << RH850_PORT_TYPE_POS | 0 << RH850_PORT_GROUP_POS |       \
	 0) /* IO JP Group 00 */

#define PORT_AP00                                                                             \
	(21 << RH850_PORT_PWE_POS | 2 << RH850_PORT_TYPE_POS | 0 << RH850_PORT_GROUP_POS |        \
	 0) /* IO AP Group 00 */

#define PORT_AP01                                                                             \
	(22 << RH850_PORT_PWE_POS | 2 << RH850_PORT_TYPE_POS | 1 << RH850_PORT_GROUP_POS |        \
	 0) /* IO AP Group 01 */

#define PORT_AP02                                                                             \
	(23 << RH850_PORT_PWE_POS | 2 << RH850_PORT_TYPE_POS | 2 << RH850_PORT_GROUP_POS |        \
	 0) /* IO AP Group 02 */

#define PORT_AP03                                                                             \
	(24 << RH850_PORT_PWE_POS | 2 << RH850_PORT_TYPE_POS | 3 << RH850_PORT_GROUP_POS |        \
	 0) /* IO AP Group 03 */

#define PORT_AP04                                                                             \
	(25 << RH850_PORT_PWE_POS | 2 << RH850_PORT_TYPE_POS | 4 << RH850_PORT_GROUP_POS |        \
	 0) /* IO AP Group 04 */

#define PORT_AP05                                                                             \
	(26 << RH850_PORT_PWE_POS | 2 << RH850_PORT_TYPE_POS | 5 << RH850_PORT_GROUP_POS |        \
	 0) /* IO AP Group 05 */

/*
 * RH850U2A digital noise filter signals for renesas,dnf-signals.
 * A signal must exist on the selected SoC. Signals that share their sampling
 * settings (see the SoC hardware manual) must use the same renesas,dnf-samples
 * and renesas,dnf-clock-div values.
 */

#define RH850_DNF_RLIN30RX             RH850_DNF_SIG(0)
#define RH850_DNF_RLIN31RX             RH850_DNF_SIG(1)
#define RH850_DNF_CAN0RX               RH850_DNF_SIG(2)
#define RH850_DNF_CAN1RX               RH850_DNF_SIG(3)
#define RH850_DNF_FLXA0RXDA            RH850_DNF_SIG(4)
#define RH850_DNF_FLXA1RXDA            RH850_DNF_SIG(5)
#define RH850_DNF_SENT0RX              RH850_DNF_SIG(6)
#define RH850_DNF_SENT1RX              RH850_DNF_SIG(7)
#define RH850_DNF_SENT2RX              RH850_DNF_SIG(8)
#define RH850_DNF_SENT3RX              RH850_DNF_SIG(9)
#define RH850_DNF_SENT4RX              RH850_DNF_SIG(10)
#define RH850_DNF_SENT5RX              RH850_DNF_SIG(11)
#define RH850_DNF_SENT6RX              RH850_DNF_SIG(12)
#define RH850_DNF_SENT7RX              RH850_DNF_SIG(13)
#define RH850_DNF_PSI50RX              RH850_DNF_SIG(14)
#define RH850_DNF_PSI51RX              RH850_DNF_SIG(15)
#define RH850_DNF_PSI52RX              RH850_DNF_SIG(16)
#define RH850_DNF_PSI53RX              RH850_DNF_SIG(17)
#define RH850_DNF_INTTAPA0ESO_TAPA0ESO RH850_DNF_SIG(18)
#define RH850_DNF_INTTAPA1ESO_TAPA1ESO RH850_DNF_SIG(19)
#define RH850_DNF_ADCJ0TRG0            RH850_DNF_SIG(20)
#define RH850_DNF_ADCJ0TRG1            RH850_DNF_SIG(21)
#define RH850_DNF_ADCJ0TRG2            RH850_DNF_SIG(22)
#define RH850_DNF_ADCJ0TRG3            RH850_DNF_SIG(23)
#define RH850_DNF_ADCJ0TRG4            RH850_DNF_SIG(24)
#define RH850_DNF_ADCJ1TRG0            RH850_DNF_SIG(25)
#define RH850_DNF_ADCJ1TRG1            RH850_DNF_SIG(26)
#define RH850_DNF_ADCJ1TRG2            RH850_DNF_SIG(27)
#define RH850_DNF_ADCJ1TRG3            RH850_DNF_SIG(28)
#define RH850_DNF_ADCJ1TRG4            RH850_DNF_SIG(29)
#define RH850_DNF_ADCJ2TRG0            RH850_DNF_SIG(30)
#define RH850_DNF_ADCJ2TRG1            RH850_DNF_SIG(31)
#define RH850_DNF_ADCJ2TRG2            RH850_DNF_SIG(32)
#define RH850_DNF_ADCJ2TRG3            RH850_DNF_SIG(33)
#define RH850_DNF_ADCJ2TRG4            RH850_DNF_SIG(34)
#define RH850_DNF_ENCA0TIN0            RH850_DNF_SIG(35)
#define RH850_DNF_ENCA0TIN1            RH850_DNF_SIG(36)
#define RH850_DNF_ENCA1TIN0            RH850_DNF_SIG(37)
#define RH850_DNF_ENCA1TIN1            RH850_DNF_SIG(38)
#define RH850_DNF_TAUD0I0              RH850_DNF_SIG(39)
#define RH850_DNF_TAUD0I1              RH850_DNF_SIG(40)
#define RH850_DNF_TAUD0I2              RH850_DNF_SIG(41)
#define RH850_DNF_TAUD0I3              RH850_DNF_SIG(42)
#define RH850_DNF_TAUD0I4              RH850_DNF_SIG(43)
#define RH850_DNF_TAUD0I5              RH850_DNF_SIG(44)
#define RH850_DNF_TAUD0I6              RH850_DNF_SIG(45)
#define RH850_DNF_TAUD0I7              RH850_DNF_SIG(46)
#define RH850_DNF_TAUD0I8              RH850_DNF_SIG(47)
#define RH850_DNF_TAUD0I9              RH850_DNF_SIG(48)
#define RH850_DNF_TAUD0I10             RH850_DNF_SIG(49)
#define RH850_DNF_TAUD0I11             RH850_DNF_SIG(50)
#define RH850_DNF_TAUD0I12             RH850_DNF_SIG(51)
#define RH850_DNF_TAUD0I13             RH850_DNF_SIG(52)
#define RH850_DNF_TAUD0I14             RH850_DNF_SIG(53)
#define RH850_DNF_TAUD0I15             RH850_DNF_SIG(54)
#define RH850_DNF_TAUD1I0              RH850_DNF_SIG(55)
#define RH850_DNF_TAUD1I1              RH850_DNF_SIG(56)
#define RH850_DNF_TAUD1I2              RH850_DNF_SIG(57)
#define RH850_DNF_TAUD1I3              RH850_DNF_SIG(58)
#define RH850_DNF_TAUD1I4              RH850_DNF_SIG(59)
#define RH850_DNF_TAUD1I5              RH850_DNF_SIG(60)
#define RH850_DNF_TAUD1I6              RH850_DNF_SIG(61)
#define RH850_DNF_TAUD1I7              RH850_DNF_SIG(62)
#define RH850_DNF_TAUD1I8              RH850_DNF_SIG(63)
#define RH850_DNF_TAUD1I9              RH850_DNF_SIG(64)
#define RH850_DNF_TAUD1I10             RH850_DNF_SIG(65)
#define RH850_DNF_TAUD1I11             RH850_DNF_SIG(66)
#define RH850_DNF_TAUD1I12             RH850_DNF_SIG(67)
#define RH850_DNF_TAUD1I13             RH850_DNF_SIG(68)
#define RH850_DNF_TAUD1I14             RH850_DNF_SIG(69)
#define RH850_DNF_TAUD1I15             RH850_DNF_SIG(70)
#define RH850_DNF_TAUD2I0              RH850_DNF_SIG(71)
#define RH850_DNF_TAUD2I1              RH850_DNF_SIG(72)
#define RH850_DNF_TAUD2I2              RH850_DNF_SIG(73)
#define RH850_DNF_TAUD2I3              RH850_DNF_SIG(74)
#define RH850_DNF_TAUD2I4              RH850_DNF_SIG(75)
#define RH850_DNF_TAUD2I5              RH850_DNF_SIG(76)
#define RH850_DNF_TAUD2I6              RH850_DNF_SIG(77)
#define RH850_DNF_TAUD2I7              RH850_DNF_SIG(78)
#define RH850_DNF_TAUD2I8              RH850_DNF_SIG(79)
#define RH850_DNF_TAUD2I9              RH850_DNF_SIG(80)
#define RH850_DNF_TAUD2I10             RH850_DNF_SIG(81)
#define RH850_DNF_TAUD2I11             RH850_DNF_SIG(82)
#define RH850_DNF_TAUD2I12             RH850_DNF_SIG(83)
#define RH850_DNF_TAUD2I13             RH850_DNF_SIG(84)
#define RH850_DNF_TAUD2I14             RH850_DNF_SIG(85)
#define RH850_DNF_TAUD2I15             RH850_DNF_SIG(86)
#define RH850_DNF_TSG30PTSI0           RH850_DNF_SIG(87)
#define RH850_DNF_TSG30PTSI1           RH850_DNF_SIG(88)
#define RH850_DNF_TSG30PTSI2           RH850_DNF_SIG(89)
#define RH850_DNF_TSG30CLKI            RH850_DNF_SIG(90)
#define RH850_DNF_TSG31PTSI0           RH850_DNF_SIG(91)
#define RH850_DNF_TSG31PTSI1           RH850_DNF_SIG(92)
#define RH850_DNF_TSG31PTSI2           RH850_DNF_SIG(93)
#define RH850_DNF_TSG31CLKI            RH850_DNF_SIG(94)
#define RH850_DNF_ERRORIN0             RH850_DNF_SIG(136)
#define RH850_DNF_ERRORIN1             RH850_DNF_SIG(137)
#define RH850_DNF_ERRORIN2             RH850_DNF_SIG(138)
#define RH850_DNF_ERRORIN3             RH850_DNF_SIG(139)
#define RH850_DNF_TAUJ0I0              RH850_DNF_SIG(140)
#define RH850_DNF_TAUJ0I1              RH850_DNF_SIG(141)
#define RH850_DNF_TAUJ0I2              RH850_DNF_SIG(142)
#define RH850_DNF_TAUJ0I3              RH850_DNF_SIG(143)
#define RH850_DNF_TAUJ1I0              RH850_DNF_SIG(144)
#define RH850_DNF_TAUJ1I1              RH850_DNF_SIG(145)
#define RH850_DNF_TAUJ1I2              RH850_DNF_SIG(146)
#define RH850_DNF_TAUJ1I3              RH850_DNF_SIG(147)
#define RH850_DNF_TAUJ2I0              RH850_DNF_SIG(148)
#define RH850_DNF_TAUJ2I1              RH850_DNF_SIG(149)
#define RH850_DNF_TAUJ2I2              RH850_DNF_SIG(150)
#define RH850_DNF_TAUJ2I3              RH850_DNF_SIG(151)
#define RH850_DNF_TAUJ3I0              RH850_DNF_SIG(152)
#define RH850_DNF_TAUJ3I1              RH850_DNF_SIG(153)
#define RH850_DNF_TAUJ3I2              RH850_DNF_SIG(154)
#define RH850_DNF_TAUJ3I3              RH850_DNF_SIG(155)

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_RENESAS_RH850U2A_PINCTRL_H_ */
