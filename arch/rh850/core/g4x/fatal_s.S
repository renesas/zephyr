/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "context_macros.inc"

  extern _z_rh850_fatal_error
  extern _z_rh850_isr_stack_enter
  extern _z_rh850_isr_stack_exit
#ifdef CONFIG_RH850_MPU
  extern _z_rh850_mpu_fault
  extern _z_rh850_irq_switch
  extern _z_rh850_isr_enter
  extern _z_rh850_isr_exit
#endif
#ifdef CONFIG_MPU_STACK_GUARD
  extern _z_rh850_fault_stack
  extern _z_rh850_mpu_fault_depth
  extern _z_rh850_isr_saved_sp
#ifdef CONFIG_SMP
  extern _z_rh850_mpu_irq_stack_top
#else
  extern __kernel
#endif
#endif
  section .text:CODE(2)
  public _z_rh850_rie
  public _z_rh850_ucpop
  public _z_rh850_mae
#ifdef CONFIG_RH850_MPU
  public _z_rh850_mip_mdp
#endif
  public _z_rh850_fatal

#ifdef CONFIG_RH850_MPU
/*
 * MIP/MDP use interrupt nesting so z_fatal_error() defers aborting the
 * faulting thread until the fault exit can restore the next thread frame.
 * MIP/MDP are resumable, so a plain FERET would re-execute the faulting
 * instruction forever. They set PSW.EP = 1, so FERET does not touch ISPR.
 */

/*
 * Fault exit with rescheduling. z_rh850_irq_switch() runs on the ISR stack; its
 * result is kept in r22 and the switch handles in r20/r21 (callee-saved).
 * z_rh850_isr_stack_exit() only returns the target SP (it needs nested == 1),
 * which is parked in r23. z_rh850_isr_exit() (nested--) then runs while SP is
 * still on the ISR stack, so its prologue never touches the thread stack. SP
 * moves to the thread stack last. r22 tells whether a switch is requested.
 * z_get_next_switch_handle() already stored the interrupted frame as the
 * switch_handle of the old thread, so a switch only moves SP to the new frame.
 */
FAULT_EXIT_RESCHEDULE MACRO
    LOCAL fault_exit_no_switch
    addi -8, sp, sp
    mov sp, r6
    addi 4, sp, r7
#ifdef CONFIG_SMP
/* The interrupted frame is published as the switch handle: make it visible. */
    syncm
#endif
    jarl _z_rh850_irq_switch, lp
    mov r10, r22
    ld.w 0[sp], r20
    ld.w 4[sp], r21
    addi 8, sp, sp

/* exit stack switch: get the target SP, stay on the ISR stack */
    mov sp, r6
    jarl _z_rh850_isr_stack_exit, lp
    mov r10, r23

/* nested-- while SP is still on the ISR stack */
    jarl _z_rh850_isr_exit, lp

/* SP moves to the thread stack last */
    mov r23, sp

    cmp 0, r22
    be fault_exit_no_switch
    mov r20, sp
fault_exit_no_switch:
 ENDM

/*
 * MIP (FEIC 0x90, HV 0x98) / MDP (0x91, HV 0x99; table 0x95, HV 0x9D):
 * MPU protection violation. HV codes: FSP bsp_fault_trace.c.
 */
_z_rh850_mip_mdp:
#ifdef CONFIG_MPU_STACK_GUARD
/* Switch to the fault stack before the first store. */
  ENTER_FE_FAULT_STACK
#endif
  SAVE_FULL_CONTEXT_FE
#ifdef CONFIG_MPU_STACK_GUARD
/* The frame is saved: count this MIP/MDP (nested entries keep their stack). */
  FE_FAULT_DEPTH_INC
#endif

/* Fault registers first, before any C code. */
  stsr FEIC, r21
  stsr MEA, r22
  stsr MEI, r23
  mov sp, r20

#ifdef CONFIG_MPU_STACK_GUARD
  ENTER_IRQ_STACK
  jarl _z_rh850_isr_enter, lp
#else
  jarl _z_rh850_isr_enter, lp
  mov sp, r6
  jarl _z_rh850_isr_stack_enter, lp
  mov r10, sp
#endif

/* z_rh850_mpu_fault(esf, feic, mea, mei) */
  mov r20, r6
  mov r21, r7
  mov r22, r8
  mov r23, r9
  jarl _z_rh850_mpu_fault, lp

  FAULT_EXIT_RESCHEDULE

#ifdef CONFIG_MPU_STACK_GUARD
/* Lower the depth on both paths. r22 is the saved result of
 * z_rh850_irq_switch(): with a switch, restore the frame of the selected
 * thread; without, resume the interrupted code on its own stack.
 */
  FE_FAULT_DEPTH_DEC
  cmp 0, r22
  be mip_mdp_resume
  RESTORE_FULL_CONTEXT_FERET
mip_mdp_resume:
  RESTORE_FULL_CONTEXT_FERET_FAULT
#else
  RESTORE_FULL_CONTEXT_FERET
#endif
#endif /* CONFIG_RH850_MPU */

_z_rh850_rie:
_z_rh850_ucpop:
_z_rh850_mae:
  SAVE_FULL_CONTEXT_FE

/* Keep esf/reason in callee-saved registers across the C call */
  mov sp, r20
  mov r0, r21

/* entry stack switch */
  mov sp, r6
  jarl _z_rh850_isr_stack_enter, lp
/* sp = returned SP (irq_stack or same) */
  mov r10, sp

  mov r20, r6
  mov r21, r7
  jarl _z_rh850_fatal_error, lp

/* exit stack switch */
  mov sp, r6
  jarl _z_rh850_isr_stack_exit, lp
/* sp = thread SP or irq_stack */
  mov r10, sp

  RESTORE_FULL_CONTEXT_FERET


_z_rh850_fatal:
  SAVE_FULL_CONTEXT_EI

  /* Keep esf/reason in callee-saved registers across the C call */
  mov sp, r20
  mov r6, r21

#ifdef CONFIG_RH850_MPU
#ifdef CONFIG_MPU_STACK_GUARD
  ENTER_IRQ_STACK
  jarl _z_rh850_isr_enter, lp
#else
  jarl _z_rh850_isr_enter, lp
  mov sp, r6
  jarl _z_rh850_isr_stack_enter, lp
  mov r10, sp
#endif
#else
/* Without the MPU, keep the current stack. From a thread (nested == 0)
 * z_rh850_isr_stack_enter() would keep SP anyway. From an ISR exit (stack
 * sentinel check, nested == 1) SP is already on the irq_stack: switching
 * would overwrite the saved thread SP and the frames of the interrupted ISR.
 */
#endif

  mov r20, r6
  mov r21, r7
  jarl _z_rh850_fatal_error, lp

#ifdef CONFIG_RH850_MPU
  FAULT_EXIT_RESCHEDULE
#endif

  RESTORE_FULL_CONTEXT_EIRET

  end
