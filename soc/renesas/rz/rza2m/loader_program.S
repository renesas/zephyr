/*
 * SPDX-FileCopyrightText: Copyright (c) 2025-2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/devicetree.h>
#include <zephyr/linker/sections.h>

_ASM_FILE_PROLOGUE

GTEXT(loader_program)

#define RAM_START DT_CHOSEN_SRAM_ADDR
#define ROM_START DT_REG_ADDR(DT_CHOSEN(zephyr_code_partition))
#define APP_SIZE  _flash_used

/*
 * Loader program
 */
SECTION_FUNC(loader_text, loader_program)
#ifndef CONFIG_XIP
	ldr r0, =ROM_START /* Src in ROM */
	ldr r1, =RAM_START /* Des in RAM */
	ldr r2, =APP_SIZE

	cmp r2, #0
	beq exit

loop:
	ldrb r3, [r0], #1 /* Load byte from src and increment src pointer */
	strb r3, [r1], #1 /* Store byte to des and increment des pointer */
	subs r2, r2, #1   /* Decrement size and updates the condition flags */
	bne loop          /* If size is not 0, repeat loop */
#endif /* !CONFIG_XIP */

done:
	dsb sy
	ldr pc, =__start

exit:
	wfi
