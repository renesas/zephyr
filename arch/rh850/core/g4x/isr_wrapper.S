/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "context_macros.inc"

  extern __sw_isr_table
  extern _z_rh850_irq_switch
  extern _z_rh850_isr_enter
  extern _z_rh850_isr_exit
  extern _z_rh850_arch_switch_isr
  extern _z_rh850_isr_stack_enter
  extern _z_rh850_isr_stack_exit
#ifdef CONFIG_MPU_STACK_GUARD
  extern _z_rh850_isr_saved_sp
#ifdef CONFIG_SMP
  extern _z_rh850_mpu_irq_stack_top
#else
  extern __kernel
#endif
#endif
#ifdef CONFIG_IRQ_OFFLOAD
  extern _z_irq_do_offload
#endif
  section .text:CODE(2)
  public __isr_wrapper
#ifdef CONFIG_IRQ_OFFLOAD
  public _z_rh850_offload_isr
#endif

__isr_wrapper:
/* Context save */
  SAVE_FULL_CONTEXT_EI

#ifdef CONFIG_MPU_STACK_GUARD
/* Switch stacks without calling C while SP may be at the thread guard. */
  ENTER_IRQ_STACK
  jarl _z_rh850_isr_enter, lp
#else
/* Keep the baseline entry order when no stack guard can fault. */
  jarl _z_rh850_isr_enter, lp
  mov sp, r6
  jarl _z_rh850_isr_stack_enter, lp
  mov r10, sp
#endif

/* Get irq number and call corresponding handler */
/* Get current irq number */
  stsr CPU_REG_EIIC,r1,0
  addi -4096,r1,r1

/* Enable interrupts */
  ei

/* Call corresponding handler from _sw_isr_table */
  shl 3,r1
  movhi hi1(__sw_isr_table),r1,r28
  movea lw1(__sw_isr_table),r28,r28
  ld.w 0[r28],r6
  ld.w 4[r28],r1
  jarl [r1],lp

/* Disable interrupts */
  di

isr_common_exit:
/* IRQ EXIT / SCHEDULING, still on irq_stack */
/* bool z_rh850_irq_switch(void **switch_to, void **switch_from); */
  addi    -8, sp, sp
  mov     sp, r6             /* a1 (r6) = &switch_to */
  addi    4, sp, r7          /* a2 (r7) = &switch_from */
#if defined(CONFIG_RH850_MPU) && defined(CONFIG_SMP)
/* z_rh850_irq_switch() publishes the interrupted frame as the switch handle:
 * make the saved context visible to the other CPUs first.
 */
  syncm
#endif
  jarl    _z_rh850_irq_switch, lp

/* Keep results in callee-saved regs across isr_stack_exit */
  mov     r10, r22           /* r22 = need switch */
  ld.w    0[sp], r20         /* r20 = switch_to */
  ld.w    4[sp], r21         /* r21 = switch_from */
  addi    8, sp, sp

/* exit stack switch: get the target SP (needs nested == 1), stay on irq_stack */
  mov sp, r6
  jarl _z_rh850_isr_stack_exit, lp
  mov r10, r23

/* nested-- while SP is still on irq_stack */
  jarl    _z_rh850_isr_exit, lp

/* SP moves to the thread stack last */
  mov     r23, sp

  cmp     0, r22
  be      no_switch

/* Perform the ISR-based context switch */
#ifdef CONFIG_RH850_MPU
/* z_get_next_switch_handle() already stored the interrupted frame as the
 * switch_handle of the old thread. Storing it again here could publish it
 * after another CPU has resumed that thread: only move SP to the new frame.
 */
  mov     r20, sp
#else
  mov     r20, r6
  mov     r21, r7
  jarl    _z_rh850_arch_switch_isr, lp
#endif

no_switch:

/* Context restore */
  RESTORE_FULL_CONTEXT_EIRET
  nop

#ifdef CONFIG_IRQ_OFFLOAD
/* irq_offload: entered from TRAP0 handler (trap 1), context already saved */
_z_rh850_offload_isr:
#ifdef CONFIG_MPU_STACK_GUARD
  ENTER_IRQ_STACK
  jarl    _z_rh850_isr_enter, lp
#else
  jarl    _z_rh850_isr_enter, lp
  mov     sp, r6
  jarl    _z_rh850_isr_stack_enter, lp
  mov     r10, sp
#endif
  jarl    _z_irq_do_offload, lp
  br      isr_common_exit
#endif /* CONFIG_IRQ_OFFLOAD */

  end
