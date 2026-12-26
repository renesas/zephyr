/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/arch/rh850/g4x/g4x.h>

/* Definition of PE number */
#define PE0       0

  extern ___kernel_ram_end
  extern __vector_start
  extern __irq_vector_table
  extern _z_interrupt_stacks
  extern Region$$Table$$Base
  extern Region$$Table$$Limit
  extern __iar_static_base$$TP
#ifdef CONFIG_SMP
  extern _g4x_cpu_sp
  extern _g4x_cpu_wake_flag
  extern _arch_secondary_cpu_init
  extern _g4x_num_pe
#endif

  extern _z_prep_c
  extern _exit
  extern ___iar_data_init2
  section .text:CODE(2)

/* Common Startup Routine */
  public _z_rh850_reset
  public __start
__start:
_z_rh850_reset:
/* Secondary PEs are released later by arch_cpu_start() */
  synci

_PE_RESET:
/* CPU function group program registers initialization */
  mov r0, r2
  mov r0, r3
  mov r0, r4
  mov r0, r5
  mov r0, r6
  mov r0, r7
  mov r0, r8
  mov r0, r9
  mov r0, r10
  mov r0, r11
  mov r0, r12
  mov r0, r13
  mov r0, r14
  mov r0, r15
  mov r0, r16
  mov r0, r17
  mov r0, r18
  mov r0, r19
  mov r0, r20
  mov r0, r21
  mov r0, r22
  mov r0, r23
  mov r0, r24
  mov r0, r25
  mov r0, r26
  mov r0, r27
  mov r0, r28
  mov r0, r29
  mov r0, r30
  mov r0, r31

/* CPU function group system registers initialization */
  ldsr r0, EIPC
  ldsr r0, EIPSW
  ldsr r0, FEPC
  ldsr r0, FEPSW
  ldsr r0, EIIC
  ldsr r0, FEIC
  ldsr r0, CTPC
  ldsr r0, CTPSW
  ldsr r0, CTBP
  ldsr r0, EIWR
  ldsr r0, FEWR
  ldsr r0, RBASE
  ldsr r0, EBASE
  ldsr r0, INTBP
  ldsr r0, SCCFG
  ldsr r0, SCBP
  ldsr r0, MEA
  ldsr r0, MEI

/* Disable EI-level interrupt */
  mov 0x20, r6
  ldsr r6, PSW

#if defined(CONFIG_INIT_ARCH_HW_AT_BOOT)
#if defined(CONFIG_CPU_HAS_MPU)
/* Every PE: disable an MPU left enabled by a debugger restart or chain load. */
  stsr 0, r1, 5            /* r1 = MPM (SR0, selID 5) */
  mov  -2, r12             /* ~MPM.MPE */
  and  r12, r1
  ldsr r1, 0, 5            /* MPM = MPM & ~MPE */
  synci                    /* Apply MPM to instruction fetch (U2B p.444) */
#endif /* CONFIG_CPU_HAS_MPU */
#endif /* CONFIG_INIT_ARCH_HW_AT_BOOT */

/* Jump to PEn Startup Routine */
  stsr CPU_REG_PEID, r10, 2
  andi 0x07, r10, r10

	cmp	PE0, r10
	be __start_pe0
  jr _RESET_PEn

__start_pe0:
  jr _RESET_PE0

/* Initialize SRAM areas with a known value (0xaa) */
_Init_SRAM:
  mov 0xAAAAAAAA, r6
  mov CONFIG_SRAM_BASE_ADDRESS, r7
  mov ___kernel_ram_end, r8

_cram_loop:
  cmp r7, r8
  bne _cram_loop_exit
  jmp [lp]
_cram_loop_exit:
  st.w r6, 0[r7]
  add 0x04, r7
  br _cram_loop

/*
 * Initialization common to all PEs: pointers, vector bases, FPU and FXU.
 * Called with jarl by PE0 and by the secondary PEs.
 * Clobbers r11 and r12 only: r10 holds the PEID of a secondary PE.
 */
_Init_PE:
/* Initialization of the global pointer */
  mov 0x00, gp

/* Initialization of the text pointer */
  mov __iar_static_base$$TP, tp

/* Initialization of the element pointer */
  mov 0x00, ep

/* Initialization of the interrupt base pointer */
  mov __irq_vector_table, r11
  ldsr r11, INTBP

/* First set EBASE register address */
  mov __vector_start, r11
  ldsr r11, EBASE

/* Set PSW.EBV bit to 1 -> RBASE != EBASE */
  stsr CPU_REG_PSW, r11, 0            /* Read PSW register */
  mov PSW_EBV, r12                    /* PSW.EBV bit mask */
  or r12, r11                         /* Set EBV bit */
  ldsr r11, PSW                       /* Write back to PSW */

/* Initialization of the FPU */
#if defined(CONFIG_CPU_HAS_FPU) && defined(CONFIG_FPU)
  stsr CPU_REG_PSW, r11, 0            /* Read current PSW */
  movhi 0x01, r0, r12                 /* PSW.CU0 bit (FPU enable) */
  or r12, r11                         /* Enable FPU in PSW */
  ldsr r11, PSW                       /* Write back to PSW */

  movhi 0x02, r0, r12
  ldsr r12, CPU_REG_FPSR, 0           /* initialize FPSR */
  ldsr r0, CPU_REG_FPEPC, 0           /* initialize FPEPC */
#endif

/* Initialization of the FXU */
#if defined(CONFIG_CPU_HAS_FXU) && defined(CONFIG_FXU)
  stsr CPU_REG_PSW, r11, 0            /* Read current PSW */
  movhi 0x02, r0, r12                 /* PSW.CU1 bit (FXU enable) */
  or r12, r11                         /* Enable FXU in PSW */
  ldsr r11, PSW                       /* Write back to PSW */

  movhi 0x02, r0, r12
  ldsr r12, CPU_REG_FXSR, 10          /* initialize FXSR */
#endif

  jmp [lp]

/* PE0 Specific Startup Routine */
  public _RESET_PE0
_RESET_PE0:
#ifdef CONFIG_RH850_RAM_INIT
#ifdef CONFIG_RH850_RAM_INIT_CHECK_RESET
/* Check system reset cause before process Memory initialization */
  mov     CONFIG_RH850_RESET_CAUSE_REG_ADDR, r10
  ld.w    0[r10], r11
  mov     CONFIG_RH850_RESET_CAUSE_MASK, r12
  and     r12, r11
  bne     skip_init_sram
#endif /* CONFIG_RH850_RAM_INIT_CHECK_RESET */

/* Memory Initialization */
/* Initialize SRAM */
  jarl _Init_SRAM, lp
#endif /* CONFIG_RH850_RAM_INIT */

skip_init_sram:
/* PE0 Initialization */
/* Initialization of the stack pointer */
  mov _z_interrupt_stacks, r1
#ifdef CONFIG_MPU_STACK_GUARD
/* Same top as cpu->irq_stack (K_KERNEL_STACK_BUFFER + K_KERNEL_STACK_SIZEOF):
 * skip the reserved guard at the bottom of z_interrupt_stacks. The C/asm
 * agreement is pinned by BUILD_ASSERTs in rh850_core_mpu.c.
 */
  mov CONFIG_RH850_MPU_STACK_GUARD_SIZE, r6
  add r6, r1
#endif
  mov CONFIG_ISR_STACK_SIZE, r6
  add r6, r1
  mov r1, sp

/* Pointers, vector bases, FPU and FXU */
  jarl _Init_PE, lp

#ifdef CONFIG_IAR_DATA_INIT
/* Prepare arguments before initialize global data with __iar_data_init2 */
  mov Region$$Table$$Base, r6
  mov Region$$Table$$Limit, r7
#endif

/* Jump to z_prep_c */
  jarl _z_prep_c, lp
  mov _exit, lp
  jmp [lp]

/*
 * Secondary PE (PEn, n != 0) Startup Routine: wait until arch_cpu_start()
 * publishes the startup data, then enter arch_secondary_cpu_init().
 */
_RESET_PEn:
#ifdef CONFIG_SMP
  /* r10 retains this secondary's hardware PEID. */

  /*
   * A PE outside the startup tables (started by a debugger or a boot
   * loader, not by arch_cpu_start()) must not index them: halt it.
   */
	mov	_g4x_num_pe, r11
	ld.w	0[r11], r11
	cmp	r11, r10
	bnl	_secondary_halt

  mov _g4x_cpu_wake_flag, r12
  mov r10, r13
  shl 2, r13
  add r13, r12
  /* Expected wake value: peid + 1 (G4X_CPU_WAKE_VALUE() in smp.c) */
  mov r10, r13
  add 1, r13

_secondary_wait:
  ld.w 0[r12], r11
  cmp r13, r11
  bne _secondary_wait

  /* Startup data was published before the wake flag. */
  syncm

  mov _g4x_cpu_sp, r12
  mov r10, r13
  shl 2, r13
  add r13, r12
  ld.w 0[r12], sp

  /* Establish per-PE C runtime and exception/interrupt bases (keeps r10). */
  jarl _Init_PE, lp

  /* RH850/IAR first C argument is r6. */
  mov r10, r6
  jarl _arch_secondary_cpu_init, lp
#endif

/* PE not used by Zephyr: stay in HALT mode (low power) */
_secondary_halt:
  halt
  br _secondary_halt

  end
