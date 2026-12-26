/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

  section  .text:CODE(2)
#include "context_macros.inc"

#ifdef CONFIG_IRQ_OFFLOAD
  extern _z_rh850_offload_isr
#endif

/* -----------------------------------------------------------------------------
 * TRAP0: yield path
 *-----------------------------------------------------------------------------*/
#ifdef CONFIG_MPU_STACK_GUARD
#ifdef CONFIG_SMP
  extern _z_rh850_mpu_irq_stack_top
#else
  extern __kernel
#endif
  extern _z_rh850_mpu_switch_current
#endif
  public _z_rh850_switch
_z_rh850_switch:
  SAVE_FULL_CONTEXT_EI

#ifdef CONFIG_IRQ_OFFLOAD
/* The trap of arch_irq_offload() also enters here: tell it apart by EIIC */
  stsr CPU_REG_EIIC, r18, 0
  mov  RH850_EIIC_IRQ_OFFLOAD, r19
  cmp  r19, r18
  bne  do_switch
  jr   _z_rh850_offload_isr

do_switch:
#endif
/* Perform context switch */
  jarl _z_rh850_arch_switch_isr, lp

#ifdef CONFIG_MPU_STACK_GUARD
/* SP is now the frame of the incoming thread (_current is already the
 * incoming thread). Reload its MPU regions on the interrupt stack, so that the
 * thread stacks hold only the exception frame. TRAP0 sets PSW.ID and z_swap()
 * never runs in an ISR, so the interrupt stack is free. r20 is restored from
 * the incoming frame afterwards.
 */
  mov sp, r20
#ifdef CONFIG_SMP
/* Interrupt stack of the running PE: z_rh850_mpu_irq_stack_top[PEID]. */
  stsr 0, r6, 2
  andi 0x1F, r6, r6
  shl 2, r6
  mov _z_rh850_mpu_irq_stack_top, r7
  add r7, r6
  ld.w 0[r6], sp
#else
  mov __kernel, r6
  ld.w ___cpu_t_irq_stack_OFFSET[r6], sp
#endif
  jarl _z_rh850_mpu_switch_current, lp
  mov r20, sp
#endif

  RESTORE_FULL_CONTEXT_EIRET

/* void z_rh850_arch_switch_thread(void *switch_to, void **switched_from)
 * IAR RH850 ABI:
 *   a1 (r6) = switch_to      (context handle = frame pointer)
 *   a2 (r7) = switched_from  (pointer to handle output) */
  public _z_rh850_arch_switch_thread

_z_rh850_arch_switch_thread:
/* Trigger TRAP0 to call _z_rh850_switch */
  trap 0

/* When return, restore the current context thread */
  jmp [lp]

/* void z_rh850_arch_switch_isr(void *switch_to, void **switched_from)
 *  r6 = switch_to (new handle = frame ptr)
 *  r7 = switched_from (void **) */
  public _z_rh850_arch_switch_isr
_z_rh850_arch_switch_isr:
/* Save current SP (frame of the current thread) into *switched_from */
#ifdef CONFIG_SMP
  /* Publish the saved context before the switch handle */
  syncm
#endif
  st.w sp, 0[r7]

/* Switch SP to new handle */
  mov r6, sp
  jmp [lp]

  end
