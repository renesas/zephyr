/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef PSI5_RX_PSI5_EMU_H_
#define PSI5_RX_PSI5_EMU_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* One frame of a multislot pattern; all frames are sent in the same sync period */
struct psi5_emu_slot {
	uint32_t data;
	uint8_t data_len;
	bool has_parity;
	uint16_t gap_us; /* idle time before this frame, ignored for the first frame */
};

int psi5_emu_send_slots_synced(const struct psi5_emu_slot *slots, size_t num_slots);

uint8_t psi5_emu_crc3(uint32_t data, uint8_t data_len);
int psi5_emu_send_frame_crc_synced(uint32_t data, uint8_t data_len, uint8_t crc_xor);

#endif /* PSI5_RX_PSI5_EMU_H_ */
