/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_RENESAS_RH850U2B_PINCTRL_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_RENESAS_RH850U2B_PINCTRL_H_

#include "pinctrl-rh850-common.h"

/* Port definition */
#define PORT_00                                                                                    \
	(0 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 0 << RH850_PORT_GROUP_POS |          \
	 0) /* IO P Group 00 */
#define PORT_01                                                                                    \
	(1 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 1 << RH850_PORT_GROUP_POS |          \
	 0) /* IO P Group 01 */
#define PORT_02                                                                                    \
	(2 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 2 << RH850_PORT_GROUP_POS |          \
	 0) /* IO P Group 02 */

#define PORT_10                                                                                    \
	(3 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 10 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 10 */
#define PORT_11                                                                                    \
	(4 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 11 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 11 */
#define PORT_12                                                                                    \
	(5 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 12 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 12 */
#define PORT_13                                                                                    \
	(6 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 13 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 13 */
#define PORT_14                                                                                    \
	(7 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 14 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 14 */
#define PORT_15                                                                                    \
	(8 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 15 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 15 */

#define PORT_20                                                                                    \
	(9 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 20 << RH850_PORT_GROUP_POS |         \
	 0) /* IO P Group 20 */
#define PORT_21                                                                                    \
	(10 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 21 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 21 */
#define PORT_22                                                                                    \
	(11 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 22 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 22 */
#define PORT_23                                                                                    \
	(12 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 23 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 23 */
#define PORT_24                                                                                    \
	(13 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 24 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 24 */
#define PORT_25                                                                                    \
	(14 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 25 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 25 */
#define PORT_27                                                                                    \
	(16 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 27 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 27 */

#define PORT_30                                                                                    \
	(17 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 30 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 30 */
#define PORT_31                                                                                    \
	(18 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 31 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 31 */
#define PORT_32                                                                                    \
	(19 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 32 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 32 */
#define PORT_33                                                                                    \
	(20 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 33 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 33 */
#define PORT_34                                                                                    \
	(21 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 34 << RH850_PORT_GROUP_POS |        \
	 0) /* IO P Group 34 */
#define PORT_37                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 37 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 37 */
#define PORT_38                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 38 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 38 */
#define PORT_39                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 39 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 39 */

#define PORT_40                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 40 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 40 */
#define PORT_41                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 41 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 41 */
#define PORT_42                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 42 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 42 */
#define PORT_43                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 43 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 43 */
#define PORT_44                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 44 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 44 */
#define PORT_45                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 45 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 45 */
#define PORT_46                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 46 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 46 */
#define PORT_47                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 47 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 47 */
#define PORT_48                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 48 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 48 */
#define PORT_49                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 49 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 49 */

#define PORT_50                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 50 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 50 */
#define PORT_51                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 51 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 51 */
#define PORT_52                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 52 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 52 */
#define PORT_53                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 53 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 53 */
#define PORT_54                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 54 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 54 */
#define PORT_55                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 55 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 55 */
#define PORT_56                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 56 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 56 */
#define PORT_57                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 57 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 57 */
#define PORT_58                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 58 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 58 */
#define PORT_59                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 59 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 59 */

#define PORT_60                                                                                    \
	(255 << RH850_PORT_PWE_POS | 0 << RH850_PORT_TYPE_POS | 60 << RH850_PORT_GROUP_POS |       \
	 0) /* IO P Group 60 */

#define PORT_JP00                                                                                  \
	(255 << RH850_PORT_PWE_POS | 1 << RH850_PORT_TYPE_POS | 0 << RH850_PORT_GROUP_POS |        \
	 0) /* IO port JP00 */
#define PORT_JP01                                                                                  \
	(255 << RH850_PORT_PWE_POS | 1 << RH850_PORT_TYPE_POS | 1 << RH850_PORT_GROUP_POS |        \
	 0) /* IO port JP01 */

/*
 * RH850U2B digital noise filter signals for renesas,dnf-signals.
 * A signal must exist on the selected SoC. Signals that share their sampling
 * settings (see the SoC hardware manual) must use the same renesas,dnf-samples
 * and renesas,dnf-clock-div values.
 */

#define RH850_DNF_RLIN30RX             RH850_DNF_SIG(0)
#define RH850_DNF_RLIN31RX             RH850_DNF_SIG(1)
#define RH850_DNF_CAN0RX               RH850_DNF_SIG(2)
#define RH850_DNF_CAN1RX               RH850_DNF_SIG(3)
#define RH850_DNF_FLXA0RXDA            RH850_DNF_SIG(4)
#define RH850_DNF_SENT0RX              RH850_DNF_SIG(5)
#define RH850_DNF_SENT1RX              RH850_DNF_SIG(6)
#define RH850_DNF_SENT2RX              RH850_DNF_SIG(7)
#define RH850_DNF_SENT3RX              RH850_DNF_SIG(8)
#define RH850_DNF_SENT4RX              RH850_DNF_SIG(9)
#define RH850_DNF_SENT5RX              RH850_DNF_SIG(10)
#define RH850_DNF_SENT6RX              RH850_DNF_SIG(11)
#define RH850_DNF_SENT7RX              RH850_DNF_SIG(12)
#define RH850_DNF_SENT8RX              RH850_DNF_SIG(13)
#define RH850_DNF_SENT9RX              RH850_DNF_SIG(14)
#define RH850_DNF_SENT10RX             RH850_DNF_SIG(15)
#define RH850_DNF_SENT11RX             RH850_DNF_SIG(16)
#define RH850_DNF_SENT12RX             RH850_DNF_SIG(17)
#define RH850_DNF_SENT13RX             RH850_DNF_SIG(18)
#define RH850_DNF_SENT14RX             RH850_DNF_SIG(19)
#define RH850_DNF_SENT15RX             RH850_DNF_SIG(20)
#define RH850_DNF_SENT16RX             RH850_DNF_SIG(21)
#define RH850_DNF_SENT17RX             RH850_DNF_SIG(22)
#define RH850_DNF_SENT18RX             RH850_DNF_SIG(23)
#define RH850_DNF_SENT19RX             RH850_DNF_SIG(24)
#define RH850_DNF_SENT20RX             RH850_DNF_SIG(25)
#define RH850_DNF_SENT21RX             RH850_DNF_SIG(26)
#define RH850_DNF_SENT22RX             RH850_DNF_SIG(27)
#define RH850_DNF_SENT23RX             RH850_DNF_SIG(28)
#define RH850_DNF_SENT24RX             RH850_DNF_SIG(29)
#define RH850_DNF_SENT25RX             RH850_DNF_SIG(30)
#define RH850_DNF_SENT26RX             RH850_DNF_SIG(31)
#define RH850_DNF_SENT27RX             RH850_DNF_SIG(32)
#define RH850_DNF_SENT28RX             RH850_DNF_SIG(33)
#define RH850_DNF_SENT29RX             RH850_DNF_SIG(34)
#define RH850_DNF_PSI50RX              RH850_DNF_SIG(35)
#define RH850_DNF_PSI51RX              RH850_DNF_SIG(36)
#define RH850_DNF_PSI52RX              RH850_DNF_SIG(37)
#define RH850_DNF_PSI53RX              RH850_DNF_SIG(38)
#define RH850_DNF_INTTAPA0ESO_TAPA0ESO RH850_DNF_SIG(39)
#define RH850_DNF_INTTAPA1ESO_TAPA1ESO RH850_DNF_SIG(40)
#define RH850_DNF_INTTAPA2ESO_TAPA2ESO RH850_DNF_SIG(41)
#define RH850_DNF_INTTAPA3ESO_TAPA3ESO RH850_DNF_SIG(42)
#define RH850_DNF_INTTAPA4ESO_TAPA4ESO RH850_DNF_SIG(43)
#define RH850_DNF_INTTAPA5ESO_TAPA5ESO RH850_DNF_SIG(44)
#define RH850_DNF_ADCK0TRG0            RH850_DNF_SIG(45)
#define RH850_DNF_ADCK0TRG1            RH850_DNF_SIG(46)
#define RH850_DNF_ADCK0TRG2            RH850_DNF_SIG(47)
#define RH850_DNF_ADCK0TRG3            RH850_DNF_SIG(48)
#define RH850_DNF_ADCK0TRG4            RH850_DNF_SIG(49)
#define RH850_DNF_ADCK1TRG0            RH850_DNF_SIG(50)
#define RH850_DNF_ADCK1TRG1            RH850_DNF_SIG(51)
#define RH850_DNF_ADCK1TRG2            RH850_DNF_SIG(52)
#define RH850_DNF_ADCK1TRG3            RH850_DNF_SIG(53)
#define RH850_DNF_ADCK1TRG4            RH850_DNF_SIG(54)
#define RH850_DNF_ADCK2TRG0            RH850_DNF_SIG(55)
#define RH850_DNF_ADCK2TRG1            RH850_DNF_SIG(56)
#define RH850_DNF_ADCK2TRG2            RH850_DNF_SIG(57)
#define RH850_DNF_ADCK2TRG3            RH850_DNF_SIG(58)
#define RH850_DNF_ADCK2TRG4            RH850_DNF_SIG(59)
#define RH850_DNF_ADCK3TRG0            RH850_DNF_SIG(60)
#define RH850_DNF_ADCK3TRG1            RH850_DNF_SIG(61)
#define RH850_DNF_ADCK3TRG2            RH850_DNF_SIG(62)
#define RH850_DNF_ADCK3TRG3            RH850_DNF_SIG(63)
#define RH850_DNF_ADCK3TRG4            RH850_DNF_SIG(64)
#define RH850_DNF_ADCKATRG0            RH850_DNF_SIG(65)
#define RH850_DNF_ADCKATRG1            RH850_DNF_SIG(66)
#define RH850_DNF_ADCKATRG2            RH850_DNF_SIG(67)
#define RH850_DNF_ADCKATRG3            RH850_DNF_SIG(68)
#define RH850_DNF_ADCKATRG4            RH850_DNF_SIG(69)
#define RH850_DNF_RHSB0EMRG            RH850_DNF_SIG(70)
#define RH850_DNF_RHSB1EMRG            RH850_DNF_SIG(71)
#define RH850_DNF_RHSB2EMRG            RH850_DNF_SIG(72)
#define RH850_DNF_RHSB3EMRG            RH850_DNF_SIG(73)
#define RH850_DNF_ENCA0TIN0            RH850_DNF_SIG(74)
#define RH850_DNF_ENCA0TIN1            RH850_DNF_SIG(75)
#define RH850_DNF_ENCA1TIN0            RH850_DNF_SIG(76)
#define RH850_DNF_ENCA1TIN1            RH850_DNF_SIG(77)
#define RH850_DNF_TAUD0I0              RH850_DNF_SIG(78)
#define RH850_DNF_TAUD0I1              RH850_DNF_SIG(79)
#define RH850_DNF_TAUD0I2              RH850_DNF_SIG(80)
#define RH850_DNF_TAUD0I3              RH850_DNF_SIG(81)
#define RH850_DNF_TAUD0I4              RH850_DNF_SIG(82)
#define RH850_DNF_TAUD0I5              RH850_DNF_SIG(83)
#define RH850_DNF_TAUD0I6              RH850_DNF_SIG(84)
#define RH850_DNF_TAUD0I7              RH850_DNF_SIG(85)
#define RH850_DNF_TAUD0I8              RH850_DNF_SIG(86)
#define RH850_DNF_TAUD0I9              RH850_DNF_SIG(87)
#define RH850_DNF_TAUD0I10             RH850_DNF_SIG(88)
#define RH850_DNF_TAUD0I11             RH850_DNF_SIG(89)
#define RH850_DNF_TAUD0I12             RH850_DNF_SIG(90)
#define RH850_DNF_TAUD0I13             RH850_DNF_SIG(91)
#define RH850_DNF_TAUD0I14             RH850_DNF_SIG(92)
#define RH850_DNF_TAUD0I15             RH850_DNF_SIG(93)
#define RH850_DNF_TAUD1I0              RH850_DNF_SIG(94)
#define RH850_DNF_TAUD1I1              RH850_DNF_SIG(95)
#define RH850_DNF_TAUD1I2              RH850_DNF_SIG(96)
#define RH850_DNF_TAUD1I3              RH850_DNF_SIG(97)
#define RH850_DNF_TAUD1I4              RH850_DNF_SIG(98)
#define RH850_DNF_TAUD1I5              RH850_DNF_SIG(99)
#define RH850_DNF_TAUD1I6              RH850_DNF_SIG(100)
#define RH850_DNF_TAUD1I7              RH850_DNF_SIG(101)
#define RH850_DNF_TAUD1I8              RH850_DNF_SIG(102)
#define RH850_DNF_TAUD1I9              RH850_DNF_SIG(103)
#define RH850_DNF_TAUD1I10             RH850_DNF_SIG(104)
#define RH850_DNF_TAUD1I11             RH850_DNF_SIG(105)
#define RH850_DNF_TAUD1I12             RH850_DNF_SIG(106)
#define RH850_DNF_TAUD1I13             RH850_DNF_SIG(107)
#define RH850_DNF_TAUD1I14             RH850_DNF_SIG(108)
#define RH850_DNF_TAUD1I15             RH850_DNF_SIG(109)
#define RH850_DNF_TAUD2I0              RH850_DNF_SIG(110)
#define RH850_DNF_TAUD2I1              RH850_DNF_SIG(111)
#define RH850_DNF_TAUD2I2              RH850_DNF_SIG(112)
#define RH850_DNF_TAUD2I3              RH850_DNF_SIG(113)
#define RH850_DNF_TAUD2I4              RH850_DNF_SIG(114)
#define RH850_DNF_TAUD2I5              RH850_DNF_SIG(115)
#define RH850_DNF_TAUD2I6              RH850_DNF_SIG(116)
#define RH850_DNF_TAUD2I7              RH850_DNF_SIG(117)
#define RH850_DNF_TAUD2I8              RH850_DNF_SIG(118)
#define RH850_DNF_TAUD2I9              RH850_DNF_SIG(119)
#define RH850_DNF_TAUD2I10             RH850_DNF_SIG(120)
#define RH850_DNF_TAUD2I11             RH850_DNF_SIG(121)
#define RH850_DNF_TAUD2I12             RH850_DNF_SIG(122)
#define RH850_DNF_TAUD2I13             RH850_DNF_SIG(123)
#define RH850_DNF_TAUD2I14             RH850_DNF_SIG(124)
#define RH850_DNF_TAUD2I15             RH850_DNF_SIG(125)
#define RH850_DNF_TAUD3I0              RH850_DNF_SIG(126)
#define RH850_DNF_TAUD3I1              RH850_DNF_SIG(127)
#define RH850_DNF_TAUD3I2              RH850_DNF_SIG(128)
#define RH850_DNF_TAUD3I3              RH850_DNF_SIG(129)
#define RH850_DNF_TAUD3I4              RH850_DNF_SIG(130)
#define RH850_DNF_TAUD3I5              RH850_DNF_SIG(131)
#define RH850_DNF_TAUD3I6              RH850_DNF_SIG(132)
#define RH850_DNF_TAUD3I7              RH850_DNF_SIG(133)
#define RH850_DNF_TAUD3I8              RH850_DNF_SIG(134)
#define RH850_DNF_TAUD3I9              RH850_DNF_SIG(135)
#define RH850_DNF_TAUD3I10             RH850_DNF_SIG(136)
#define RH850_DNF_TAUD3I11             RH850_DNF_SIG(137)
#define RH850_DNF_TAUD3I12             RH850_DNF_SIG(138)
#define RH850_DNF_TAUD3I13             RH850_DNF_SIG(139)
#define RH850_DNF_TAUD3I14             RH850_DNF_SIG(140)
#define RH850_DNF_TAUD3I15             RH850_DNF_SIG(141)
#define RH850_DNF_TSG30PTSI0           RH850_DNF_SIG(142)
#define RH850_DNF_TSG30PTSI1           RH850_DNF_SIG(143)
#define RH850_DNF_TSG30PTSI2           RH850_DNF_SIG(144)
#define RH850_DNF_TSG30CLKI            RH850_DNF_SIG(145)
#define RH850_DNF_TSG31PTSI0           RH850_DNF_SIG(146)
#define RH850_DNF_TSG31PTSI1           RH850_DNF_SIG(147)
#define RH850_DNF_TSG31PTSI2           RH850_DNF_SIG(148)
#define RH850_DNF_TSG31CLKI            RH850_DNF_SIG(149)
#define RH850_DNF_TSG32CLKI            RH850_DNF_SIG(150)
#define RH850_DNF_ERRORIN0             RH850_DNF_SIG(196)
#define RH850_DNF_ERRORIN1             RH850_DNF_SIG(197)
#define RH850_DNF_ERRORIN2             RH850_DNF_SIG(198)
#define RH850_DNF_ERRORIN3             RH850_DNF_SIG(199)
#define RH850_DNF_ERRORIN4             RH850_DNF_SIG(200)
#define RH850_DNF_ERRORIN5             RH850_DNF_SIG(201)
#define RH850_DNF_ERRORIN6             RH850_DNF_SIG(202)
#define RH850_DNF_ERRORIN7             RH850_DNF_SIG(203)
#define RH850_DNF_TAUJ2I0              RH850_DNF_SIG(204)
#define RH850_DNF_TAUJ2I1              RH850_DNF_SIG(205)
#define RH850_DNF_TAUJ2I2              RH850_DNF_SIG(206)
#define RH850_DNF_TAUJ2I3              RH850_DNF_SIG(207)
#define RH850_DNF_TAUJ3I0              RH850_DNF_SIG(208)
#define RH850_DNF_TAUJ3I1              RH850_DNF_SIG(209)
#define RH850_DNF_TAUJ3I2              RH850_DNF_SIG(210)
#define RH850_DNF_TAUJ3I3              RH850_DNF_SIG(211)
#define RH850_DNF_TSGTRG               RH850_DNF_SIG(212)
#define RH850_DNF_EM00_IN_A            RH850_DNF_SIG(213)
#define RH850_DNF_EM00_IN_B            RH850_DNF_SIG(214)
#define RH850_DNF_EM00_IN_Z            RH850_DNF_SIG(215)
#define RH850_DNF_EM10_IN_A            RH850_DNF_SIG(216)
#define RH850_DNF_EM10_IN_B            RH850_DNF_SIG(217)
#define RH850_DNF_EM10_IN_Z            RH850_DNF_SIG(218)

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_PINCTRL_RENESAS_RH850U2B_PINCTRL_H_ */
