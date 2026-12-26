/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Common context save/restore macros for RH850 G4X (IAR) */

#include <zephyr/arch/rh850/g4x/g4x.h>
#include <zephyr/offsets.h>

/* Exception stack frame layout (top of stack = ctpc)
 *
 * Pushed in this order (first -> last), so ctpc is at the lowest address
 * when the frame is complete:
 *
 *   r1, r2, r5, r6, r7, r8, r9, r10, r11, r12,
 *   r13, r14, r15, r16, r17, r18, r19, r20,
 *   r21, r22, r23, r24, r25, r26, r27, r28,
 *   r29, r30,
 * #ifdef CONFIG_FXU
 *   fxxc, fxsr,
 * #endif
 * #ifdef CONFIG_FPU_SHARING
 *   fpepc, fpsr,
 * #endif
 *   lp, eipsw/fepsw, eipc/fepc, eiic/feic, ctpsw, ctpc
 *
 *  This must MATCH struct arch_esf in exception.h
 */

SAVE_FULL_CONTEXT_EI MACRO
    pushsp r1-r2
    pushsp r5-r30

#ifdef CONFIG_FPU_SHARING
    stsr FPSR, r18
    stsr FPEPC, r19
    pushsp r18-r19
#endif

#ifdef CONFIG_FXU
    stsr CPU_REG_FXSR, r18, 10
    stsr CPU_REG_FXXC, r19, 10
    pushsp r18-r19
#endif

    mov lp, r14
    stsr EIPSW, r15
    stsr EIPC, r16
    stsr EIWR, r17
    stsr CTPSW, r18
    stsr CTPC, r19
    pushsp r14-r19

    stsr EIIC, r18
    ldsr r18, EIWR
 ENDM

RESTORE_FULL_CONTEXT_EIRET MACRO
    popsp r14-r19
    ldsr r19, CTPC
    ldsr r18, CTPSW
    ldsr r17, EIWR
    ldsr r16, EIPC
    ldsr r15, EIPSW
    mov r14, lp

    stsr EIWR, r18
    ldsr r18, EIIC

#ifdef CONFIG_FXU
    popsp r18-r19
    ldsr r19, CPU_REG_FXXC, 10
    ldsr r18, CPU_REG_FXSR, 10
#endif

#ifdef CONFIG_FPU_SHARING
    popsp r18-r19
    ldsr r19, FPEPC
    ldsr r18, FPSR
#endif

    popsp r5-r30
    popsp r1-r2
    eiret
 ENDM

SAVE_FULL_CONTEXT_FE MACRO
    pushsp r1-r2
    pushsp r5-r30

#ifdef CONFIG_FPU_SHARING
    stsr FPSR, r18
    stsr FPEPC, r19
    pushsp r18-r19
#endif

#ifdef CONFIG_FXU
    stsr CPU_REG_FXSR, r18, 10
    stsr CPU_REG_FXXC, r19, 10
    pushsp r18-r19
#endif

    mov lp, r14
    stsr FEPSW, r15
    stsr FEPC, r16
    stsr FEWR, r17
    stsr CTPSW, r18
    stsr CTPC, r19
    pushsp r14-r19

    stsr FEIC, r18
    ldsr r18, FEWR
 ENDM

RESTORE_FULL_CONTEXT_FERET MACRO
    popsp r14-r19
    ldsr r19, CTPC
    ldsr r18, CTPSW
    ldsr r17, FEWR
    ldsr r16, FEPC
    ldsr r15, FEPSW
    mov r14, lp

    stsr FEWR, r18
    ldsr r18, FEIC

#ifdef CONFIG_FXU
    popsp r18-r19
    ldsr r19, CPU_REG_FXXC, 10
    ldsr r18, CPU_REG_FXSR, 10
#endif

#ifdef CONFIG_FPU_SHARING
    popsp r18-r19
    ldsr r19, FPEPC
    ldsr r18, FPSR
#endif

    popsp r5-r30
    popsp r1-r2
    feret
 ENDM

#ifdef CONFIG_MPU_STACK_GUARD

/*
 * Move an outermost interrupt to its IRQ stack without calling C or storing
 * through the interrupted SP. A nonzero saved SP marks an active outer ISR.
 * r6-r9 may be clobbered: their interrupted values are already in the frame.
 */
ENTER_IRQ_STACK MACRO
    LOCAL irq_stack_selected
#ifdef CONFIG_SMP
    stsr 0, r6, 2
    andi 0x1F, r6, r6
    shl 2, r6
    mov r6, r8
    mov _z_rh850_isr_saved_sp, r7
    add r7, r6
    ld.w 0[r6], r9
    cmp 0, r9
    bne irq_stack_selected
    st.w sp, 0[r6]
    mov _z_rh850_mpu_irq_stack_top, r7
    add r7, r8
    ld.w 0[r8], r9
#else
    mov _z_rh850_isr_saved_sp, r6
    ld.w 0[r6], r9
    cmp 0, r9
    bne irq_stack_selected
    st.w sp, 0[r6]
    mov __kernel, r6
    ld.w ___cpu_t_irq_stack_OFFSET[r6], r9
#endif
    cmp 0, r9
    be irq_stack_selected
    mov r9, sp
irq_stack_selected:
 ENDM

/* Move the first MIP/MDP to the fault stack before storing through SP. */
#ifdef CONFIG_SMP
/* Only SP is free here, so branch on PEID instead of indexing with a register. */
ENTER_FE_FAULT_STACK MACRO
    LOCAL fe_fault_nested, fe_fault_selected
#if CONFIG_MP_MAX_NUM_CPUS > 1
    LOCAL fe_pe1
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 2
    LOCAL fe_pe2
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 3
    LOCAL fe_pe3
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 4
    LOCAL fe_pe4
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 5
    LOCAL fe_pe5
#endif
    ldsr sp, FEWR
    stsr 0, sp, 2
    andi 0x1F, sp, sp
#if CONFIG_MP_MAX_NUM_CPUS > 1
    cmp 1, sp
    be fe_pe1
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 2
    cmp 2, sp
    be fe_pe2
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 3
    cmp 3, sp
    be fe_pe3
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 4
    cmp 4, sp
    be fe_pe4
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 5
    cmp 5, sp
    be fe_pe5
#endif
    mov _z_rh850_mpu_fault_depth, sp
    ld.w 0[sp], sp
    cmp 0, sp
    bne fe_fault_nested
    mov _z_rh850_fault_stack + CONFIG_RH850_MPU_FAULT_STACK_SIZE, sp
    br fe_fault_selected
#if CONFIG_MP_MAX_NUM_CPUS > 1
fe_pe1:
    mov _z_rh850_mpu_fault_depth + 4, sp
    ld.w 0[sp], sp
    cmp 0, sp
    bne fe_fault_nested
    mov _z_rh850_fault_stack + 2 * CONFIG_RH850_MPU_FAULT_STACK_SIZE, sp
    br fe_fault_selected
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 2
fe_pe2:
    mov _z_rh850_mpu_fault_depth + 8, sp
    ld.w 0[sp], sp
    cmp 0, sp
    bne fe_fault_nested
    mov _z_rh850_fault_stack + 3 * CONFIG_RH850_MPU_FAULT_STACK_SIZE, sp
    br fe_fault_selected
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 3
fe_pe3:
    mov _z_rh850_mpu_fault_depth + 12, sp
    ld.w 0[sp], sp
    cmp 0, sp
    bne fe_fault_nested
    mov _z_rh850_fault_stack + 4 * CONFIG_RH850_MPU_FAULT_STACK_SIZE, sp
    br fe_fault_selected
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 4
fe_pe4:
    mov _z_rh850_mpu_fault_depth + 16, sp
    ld.w 0[sp], sp
    cmp 0, sp
    bne fe_fault_nested
    mov _z_rh850_fault_stack + 5 * CONFIG_RH850_MPU_FAULT_STACK_SIZE, sp
    br fe_fault_selected
#endif
#if CONFIG_MP_MAX_NUM_CPUS > 5
fe_pe5:
    mov _z_rh850_mpu_fault_depth + 20, sp
    ld.w 0[sp], sp
    cmp 0, sp
    bne fe_fault_nested
    mov _z_rh850_fault_stack + 6 * CONFIG_RH850_MPU_FAULT_STACK_SIZE, sp
    br fe_fault_selected
#endif
fe_fault_nested:
    stsr FEWR, sp
fe_fault_selected:
 ENDM

/* Raise/lower the MIP/MDP depth of this PE; clobbers r6 and r7. */
FE_FAULT_DEPTH_INC MACRO
    stsr 0, r6, 2
    andi 0x1F, r6, r6
    shl 2, r6
    mov _z_rh850_mpu_fault_depth, r7
    add r7, r6
    ld.w 0[r6], r7
    add 1, r7
    st.w r7, 0[r6]
 ENDM

FE_FAULT_DEPTH_DEC MACRO
    stsr 0, r6, 2
    andi 0x1F, r6, r6
    shl 2, r6
    mov _z_rh850_mpu_fault_depth, r7
    add r7, r6
    ld.w 0[r6], r7
    add -1, r7
    st.w r7, 0[r6]
 ENDM
#else /* !CONFIG_SMP */
ENTER_FE_FAULT_STACK MACRO
    LOCAL fe_fault_nested, fe_fault_selected
    ldsr sp, FEWR
    mov _z_rh850_mpu_fault_depth, sp
    ld.w 0[sp], sp
    cmp 0, sp
    bne fe_fault_nested
    mov _z_rh850_fault_stack + CONFIG_RH850_MPU_FAULT_STACK_SIZE, sp
    br fe_fault_selected
fe_fault_nested:
    stsr FEWR, sp
fe_fault_selected:
 ENDM

/* Raise/lower MIP/MDP depth after saving and before restoring the frame. */
FE_FAULT_DEPTH_INC MACRO
    mov _z_rh850_mpu_fault_depth, r6
    ld.w 0[r6], r7
    add 1, r7
    st.w r7, 0[r6]
 ENDM

FE_FAULT_DEPTH_DEC MACRO
    mov _z_rh850_mpu_fault_depth, r6
    ld.w 0[r6], r7
    add -1, r7
    st.w r7, 0[r6]
 ENDM
#endif /* CONFIG_SMP */

/* Restore the interrupted SP parked in the frame's FEWR slot. */
RESTORE_FULL_CONTEXT_FERET_FAULT MACRO
    popsp r14-r19
    ldsr r19, CTPC
    ldsr r18, CTPSW
    ldsr r17, FEWR
    ldsr r16, FEPC
    ldsr r15, FEPSW
    mov r14, lp

    stsr FEWR, r18
    ldsr r18, FEIC

#ifdef CONFIG_FXU
    popsp r18-r19
    ldsr r19, CPU_REG_FXXC, 10
    ldsr r18, CPU_REG_FXSR, 10
#endif

#ifdef CONFIG_FPU_SHARING
    popsp r18-r19
    ldsr r19, FPEPC
    ldsr r18, FPSR
#endif

    popsp r5-r30
    popsp r1-r2
    stsr FEWR, sp
    feret
 ENDM
#endif /* CONFIG_MPU_STACK_GUARD */
