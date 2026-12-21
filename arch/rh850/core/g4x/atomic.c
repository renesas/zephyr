/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief RH850 G4MH atomic operations using the LDL.W/STC.W instructions.
 *
 * Needed for SMP: the generic atomic_c.c backend relies on k_spin_lock(),
 * which itself uses atomic_cas() on SMP.
 *
 * LDL/STC only work on the local RAM of the executing PE and on cluster RAM
 * (HWUM "Operation of the LDL and STC Instructions" and "Target for LDL, STC
 * and CAXI Instructions"). On any other memory STC.W never succeeds, so an
 * atomic_t, in particular one shared between PEs, must be in cluster RAM.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/sys/atomic.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/util.h>

BUILD_ASSERT(sizeof(atomic_t) == sizeof(uint32_t),
	     "RH850 atomic_t must be 32 bits");

BUILD_ASSERT(sizeof(atomic_val_t) == sizeof(uint32_t),
	     "RH850 atomic_val_t must be 32 bits");

BUILD_ASSERT(sizeof(uintptr_t) == sizeof(atomic_val_t),
	     "RH850 pointer atomics require 32-bit pointers");

BUILD_ASSERT(sizeof(atomic_ptr_t) == sizeof(atomic_t),
	     "RH850 atomic pointer size must match atomic word size");

/*
 * Label for the inline assembly below. IAR does not accept digits in inline
 * assembly labels (so no "%="), but makes plain labels local to each inlined
 * copy. GCC and clang keep the name as is, so "%=" makes it unique there.
 * In both cases a label must prefix an instruction on the same line.
 */
#if defined(__IAR_SYSTEMS_ICC__)
#define RH850_ASM_LABEL(name) name
#else
#define RH850_ASM_LABEL(name) name "%="
#endif

/*
 * One LDL.W/STC.W attempt: store new_value only if *target equals expected.
 *
 * The link set by LDL.W is lost by any store, from this PE or another bus
 * master, to the 32-byte block that holds the linked address, and by exception
 * acknowledgment, EIRET and FERET (HWUM "Link Loss Conditions"). LDL.W and
 * STC.W are therefore issued from a single asm statement, so the compiler
 * cannot place a store (such as a register spill next to an atomic_t on the
 * stack) between them, which would make STC.W fail forever.
 *
 * STC.W leaves a nonzero value in its data register when the store succeeded
 * and zero when it did not (HWUM LDL/STC sample code). On a mismatch no store
 * is attempted and CLL drops the link.
 *
 * Returns the value read by LDL.W. *stored is nonzero only if new_value was
 * stored.
 */
static ALWAYS_INLINE atomic_val_t rh850_cas_attempt(atomic_t *target, atomic_val_t expected,
						    atomic_val_t new_value, atomic_val_t *stored)
{
	atomic_val_t current;
	atomic_val_t result;

	__asm__ volatile("    ldl.w   [%2], %0\n" /* current = *target, set link */
			 "    mov     r0, %1\n"   /* result = 0 (not stored) */
			 "    cmp     %3, %0\n"
			 "    bnz     " RH850_ASM_LABEL("_L_cas_fail") "\n"
			 "    mov     %4, %1\n"
			 "    stc.w   %1, [%2]\n" /* result != 0 if stored */
			 "    br      " RH850_ASM_LABEL("_L_cas_done") "\n"
			 RH850_ASM_LABEL("_L_cas_fail") ":cll\n" /* drop the link */
			 RH850_ASM_LABEL("_L_cas_done") ":nop\n"
			 : "=&r"(current), "=&r"(result)
			 : "r"(target), "r"(expected), "r"(new_value)
			 : "memory", "cc");

	*stored = result;

	return current;
}

enum rh850_atomic_op {
	RH850_ATOMIC_SET,
	RH850_ATOMIC_ADD,
	RH850_ATOMIC_SUB,
	RH850_ATOMIC_OR,
	RH850_ATOMIC_XOR,
	RH850_ATOMIC_AND,
	RH850_ATOMIC_NAND,
};

static ALWAYS_INLINE atomic_val_t rh850_atomic_apply(enum rh850_atomic_op op,
						     atomic_val_t old_value,
						     atomic_val_t value)
{
	switch (op) {
	case RH850_ATOMIC_ADD:
		return old_value + value;
	case RH850_ATOMIC_SUB:
		return old_value - value;
	case RH850_ATOMIC_OR:
		return old_value | value;
	case RH850_ATOMIC_XOR:
		return old_value ^ value;
	case RH850_ATOMIC_AND:
		return old_value & value;
	case RH850_ATOMIC_NAND:
		return ~(old_value & value);
	case RH850_ATOMIC_SET:
	default:
		return value;
	}
}

/*
 * Sequentially consistent read-modify-write, returning the previous value.
 *
 * The value read by a failed attempt is used for the next one, so there is no
 * separate atomic_get() per retry, and only one SYNCM on each side.
 */
static ALWAYS_INLINE atomic_val_t rh850_atomic_update(atomic_t *target,
						      enum rh850_atomic_op op,
						      atomic_val_t value)
{
	atomic_val_t old_value;
	atomic_val_t stored;

	barrier_dmem_fence_full();

	old_value = *(volatile atomic_t *)target;

	for (;;) {
		atomic_val_t current = rh850_cas_attempt(target, old_value,
							 rh850_atomic_apply(op, old_value, value),
							 &stored);

		if (stored != 0) {
			break;
		}

		/* Value changed or link lost: retry with what LDL.W read */
		old_value = current;
	}

	barrier_dmem_fence_full();

	return old_value;
}

bool atomic_cas(atomic_t *target,
		atomic_val_t old_value,
		atomic_val_t new_value)
{
	atomic_val_t current;
	atomic_val_t stored;
	bool ret;

	/* Publish all accesses preceding this atomic operation. */
	barrier_dmem_fence_full();

	for (;;) {
		current = rh850_cas_attempt(target, old_value, new_value, &stored);

		if (stored != 0) {
			ret = true;
			break;
		}

		if (current != old_value) {
			ret = false;
			break;
		}

		/* Value matched but the link was lost: retry */
	}

	/* Also on failure, to keep sequentially consistent load semantics */
	barrier_dmem_fence_full();

	return ret;
}

bool atomic_ptr_cas(atomic_ptr_t *target,
		    void *old_value,
		    void *new_value)
{
	return atomic_cas((atomic_t *)target,
			  (atomic_val_t)(uintptr_t)old_value,
			  (atomic_val_t)(uintptr_t)new_value);
}

/*
 * An aligned 32-bit load is used for the value read. SYNCM before and after
 * supplies the full sequentially consistent ordering required by this
 * backend.
 */
atomic_val_t atomic_get(const atomic_t *target)
{
	atomic_val_t value;

	barrier_dmem_fence_full();
	value = *(const volatile atomic_t *)target;
	barrier_dmem_fence_full();

	return value;
}

void *atomic_ptr_get(const atomic_ptr_t *target)
{
	return (void *)(uintptr_t)atomic_get((const atomic_t *)target);
}

/* Return the previous value, matching the Zephyr atomic API contract. */
atomic_val_t atomic_set(atomic_t *target, atomic_val_t value)
{
	return rh850_atomic_update(target, RH850_ATOMIC_SET, value);
}

void *atomic_ptr_set(atomic_ptr_t *target, void *value)
{
	return (void *)(uintptr_t)atomic_set((atomic_t *)target,
					     (atomic_val_t)(uintptr_t)value);
}

atomic_val_t atomic_clear(atomic_t *target)
{
	return atomic_set(target, 0);
}

void *atomic_ptr_clear(atomic_ptr_t *target)
{
	return atomic_ptr_set(target, NULL);
}

atomic_val_t atomic_add(atomic_t *target, atomic_val_t value)
{
	return rh850_atomic_update(target, RH850_ATOMIC_ADD, value);
}

atomic_val_t atomic_sub(atomic_t *target, atomic_val_t value)
{
	return rh850_atomic_update(target, RH850_ATOMIC_SUB, value);
}

atomic_val_t atomic_inc(atomic_t *target)
{
	return atomic_add(target, 1);
}

atomic_val_t atomic_dec(atomic_t *target)
{
	return atomic_sub(target, 1);
}

atomic_val_t atomic_or(atomic_t *target, atomic_val_t value)
{
	return rh850_atomic_update(target, RH850_ATOMIC_OR, value);
}

atomic_val_t atomic_xor(atomic_t *target, atomic_val_t value)
{
	return rh850_atomic_update(target, RH850_ATOMIC_XOR, value);
}

atomic_val_t atomic_and(atomic_t *target, atomic_val_t value)
{
	return rh850_atomic_update(target, RH850_ATOMIC_AND, value);
}

atomic_val_t atomic_nand(atomic_t *target, atomic_val_t value)
{
	return rh850_atomic_update(target, RH850_ATOMIC_NAND, value);
}
