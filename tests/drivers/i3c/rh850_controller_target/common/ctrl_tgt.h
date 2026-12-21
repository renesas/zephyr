/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef CTRL_TGT_H_
#define CTRL_TGT_H_

#include <stddef.h>
#include <stdint.h>

/*
 * Protocol between the controller board and the target board:
 * - the target board keeps a memory of CTRL_TGT_MEM_SIZE bytes;
 * - a private write [off, d0, d1, ...] stores d0.. at mem[off..] and sets the
 *   read offset to off;
 * - a private read returns mem[off .. CTRL_TGT_MEM_SIZE - 1], then the target
 *   board ends the read with the T-bit.
 * The driver of the target board asks for the read data after each write and
 * after each read. A read after a repeated START returns the data loaded before
 * the write, of the offset set before that write.
 *
 * A private write of two bytes or more whose first byte is CTRL_TGT_CMD_OFF
 * is a command: it changes neither the memory nor the read offset, so the
 * memory cannot be written with offset CTRL_TGT_CMD_OFF.
 * - [CMD_OFF, CMD_IBI, seq, type, len, delay_ms, flags]: the target board waits
 *   delay_ms, then raises an IBI of type with len payload bytes
 *   ctrl_tgt_ibi_byte(seq, i), or a NULL payload if flags has
 *   CTRL_TGT_IBI_FLAG_NULL. A command received while the previous IBI is
 *   still being raised is ignored.
 * - [CMD_OFF, CMD_STATUS]: the target board loads the status of the last IBI
 *   command for the next read (CTRL_TGT_STATUS_LEN bytes), then reloads its
 *   memory after that read as usual.
 * - [CMD_OFF, CMD_TX_TWICE]: the target board loads CTRL_TGT_TX_LEN bytes
 *   ctrl_tgt_tx_byte(i) with i3c_target_tx_write(), then calls it again with
 *   the inverted bytes. The next read returns the first data. The result of the
 *   second call is in the status.
 * - [CMD_OFF, CMD_STOPS]: the next read returns the stop report
 *   (CTRL_TGT_STOPS_LEN bytes). The R-Car MCU target application does not
 *   have this command.
 */
#define CTRL_TGT_MEM_SIZE 256U

/* Identity of the target board: tgt-pid, bcr, dcr of target/boards/pb_rh850u2c_common.overlay */
#define CTRL_TGT_TGT_PID 0x000100000002ULL
/*
 * BCR[1] IBI request capable, BCR[2] IBI payload (target/ibi_no_payload.overlay clears it),
 * BCR[7:6] = 01b controller capable (target/handoff.overlay)
 */
#ifdef CONFIG_CTRL_TGT_IBI_PAYLOAD
#define CTRL_TGT_TGT_BCR_IBI 0x06U
#else
#define CTRL_TGT_TGT_BCR_IBI 0x02U
#endif
#ifdef CONFIG_CTRL_TGT_HANDOFF
#define CTRL_TGT_TGT_BCR (CTRL_TGT_TGT_BCR_IBI | 0x40U)
#else
#define CTRL_TGT_TGT_BCR CTRL_TGT_TGT_BCR_IBI
#endif
#define CTRL_TGT_TGT_DCR 0x00U

/* IBI payload limit of the target board, CONFIG_I3C_IBI_MAX_PAYLOAD_SIZE of target/prj.conf */
#define CTRL_TGT_TGT_IBI_MAX 32U

/* Commands */
#define CTRL_TGT_CMD_OFF     0xFFU
#define CTRL_TGT_CMD_STATUS  0x00U
#define CTRL_TGT_CMD_IBI     0x01U
#define CTRL_TGT_CMD_HANDOFF 0x02U
#define CTRL_TGT_CMD_TX_TWICE 0x03U
#define CTRL_TGT_CMD_STOPS    0x04U

#define CTRL_TGT_CMD_STATUS_LEN 2U
#define CTRL_TGT_CMD_IBI_LEN    7U

/* Byte positions in a command */
#define CTRL_TGT_CMD_POS_ID       1U
#define CTRL_TGT_CMD_POS_SEQ      2U
#define CTRL_TGT_CMD_POS_TYPE     3U
#define CTRL_TGT_CMD_POS_LEN      4U
#define CTRL_TGT_CMD_POS_DELAY_MS 5U
#define CTRL_TGT_CMD_POS_FLAGS    6U

/* flags of CTRL_TGT_CMD_IBI: raise with a NULL payload pointer */
#define CTRL_TGT_IBI_FLAG_NULL 0x01U

/*
 * Status: [MAGIC0, MAGIC1, seq, done, -ret, elapsed_ms (LE 16 bit), -tx_ret].
 * ret is the return value of i3c_ibi_raise(), stored as its magnitude: errno values such as
 * ENOTSUP (134) do not fit in a signed byte. elapsed_ms is the time i3c_ibi_raise() took.
 * tx_ret is the result of the second i3c_target_tx_write() of the last CMD_TX_TWICE, 0 on
 * success.
 */
#define CTRL_TGT_STATUS_LEN    8U
#define CTRL_TGT_STATUS_MAGIC0 0x5AU
#define CTRL_TGT_STATUS_MAGIC1 0xC3U

#define CTRL_TGT_STATUS_POS_SEQ  2U
#define CTRL_TGT_STATUS_POS_DONE 3U
#define CTRL_TGT_STATUS_POS_RET  4U
#define CTRL_TGT_STATUS_POS_MS   5U
#define CTRL_TGT_STATUS_POS_TX_RET 7U

/*
 * Stop report: [MAGIC0, MAGIC1, stops]. stops is the number of stop_cb calls of the target
 * board so far, modulo 256.
 */
#define CTRL_TGT_STOPS_LEN    3U
#define CTRL_TGT_STOPS_MAGIC1 0x96U
#define CTRL_TGT_STOPS_POS    2U

/* Length of the data of CTRL_TGT_CMD_TX_TWICE */
#define CTRL_TGT_TX_LEN 16U

/*
 * Handoff (CONFIG_CTRL_TGT_HANDOFF). When the target board (secondary
 * controller) takes the controller role it waits CTRL_TGT_HO_SETTLE_MS, enables
 * the IBIs of the controller board (ENEC INTR and CR), writes CTRL_TGT_HO_LEN
 * bytes ctrl_tgt_ho_tgt_byte(round, i) to it, reads CTRL_TGT_HO_LEN bytes from
 * it, which returns ctrl_tgt_ho_ctrl_byte(i). The controller board then raises
 * a TIR and CR, and the driver of the target board hands the role back. round
 * counts the takeovers from 1.
 *
 * [CMD_OFF, CMD_HANDOFF]: the next read returns the handoff report
 * (CTRL_TGT_HO_REP_LEN bytes): [MAGIC0, MAGIC2, DEFTGTS stored, DEFTGTS
 * refreshed, count, active controller DA, BCR, DCR, target 0 DA, BCR, DCR, SA,
 * takeovers, handbacks, controller board DA, BCR, PID (6 bytes, MSB first),
 * -ret write, -ret read, read data equal, -ret handback, -ret IBI enable of the
 * controller board, TIRs received from the controller board]. Addresses are
 * 7-bit. The results are those of the last takeover. The handback counts when
 * the target board is in the target role at the report; until then
 * -ret handback is EINPROGRESS.
 */
#define CTRL_TGT_HO_LEN       16U
#define CTRL_TGT_HO_SETTLE_MS 20U

#define CTRL_TGT_HO_REP_LEN    28U
#define CTRL_TGT_HO_REP_MAGIC2 0x3CU

#define CTRL_TGT_HO_POS_DEFTGTS     2U
#define CTRL_TGT_HO_POS_REFRESHED   3U
#define CTRL_TGT_HO_POS_COUNT       4U
#define CTRL_TGT_HO_POS_AC_DA       5U
#define CTRL_TGT_HO_POS_AC_BCR      6U
#define CTRL_TGT_HO_POS_AC_DCR      7U
#define CTRL_TGT_HO_POS_T0_DA       8U
#define CTRL_TGT_HO_POS_T0_BCR      9U
#define CTRL_TGT_HO_POS_T0_DCR      10U
#define CTRL_TGT_HO_POS_T0_SA       11U
#define CTRL_TGT_HO_POS_TAKEOVERS   12U
#define CTRL_TGT_HO_POS_HANDBACKS   13U
#define CTRL_TGT_HO_POS_CTRL_DA     14U
#define CTRL_TGT_HO_POS_CTRL_BCR    15U
#define CTRL_TGT_HO_POS_CTRL_PID    16U
#define CTRL_TGT_HO_POS_WR_RET      22U
#define CTRL_TGT_HO_POS_RD_RET      23U
#define CTRL_TGT_HO_POS_RD_EQUAL    24U
#define CTRL_TGT_HO_POS_HANDBACK    25U
#define CTRL_TGT_HO_POS_CTRL_ENEC   26U
#define CTRL_TGT_HO_POS_CTRL_TIR    27U

static inline uint8_t ctrl_tgt_ho_tgt_byte(uint8_t round, size_t i)
{
	return (uint8_t)(((uint32_t)round * 53U) + ((uint32_t)i * 3U) + 0x21U);
}

static inline uint8_t ctrl_tgt_ho_ctrl_byte(size_t i)
{
	return (uint8_t)(i ^ 0x5CU);
}

/* Byte i of the first data of CTRL_TGT_CMD_TX_TWICE; the second data is its inverse */
static inline uint8_t ctrl_tgt_tx_byte(size_t i)
{
	return (uint8_t)(((uint32_t)i * 11U) + 0x37U);
}

static inline uint8_t ctrl_tgt_init_byte(size_t i)
{
	return (uint8_t)(i ^ 0xA5U);
}

/* Byte i of the payload of IBI command seq; byte 0 is the mandatory data byte */
static inline uint8_t ctrl_tgt_ibi_byte(uint8_t seq, size_t i)
{
	return (uint8_t)(((uint32_t)seq * 29U) + ((uint32_t)i * 7U) + 0x11U);
}

#endif /* CTRL_TGT_H_ */
