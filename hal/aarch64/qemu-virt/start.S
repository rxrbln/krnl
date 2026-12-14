/* AArch64 QEMU virt early boot entry and MMU/EL1 setup */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text.boot, "ax"
.global _start

/* QEMU can enter the boot CPU and PSCI secondaries at EL2. Use no stack
 * until both paths reach EL1h, preserving the caller's argument in x0. */
.macro enter_el1
    msr daifset, #0xf
    mrs x1, CurrentEL
    cmp x1, #8
    b.ne .Lel1\@

    mov x1, #(1 << 31)              /* HCR.RW: AArch64 EL1, IRQs to EL1 */
    msr hcr_el2, x1
    isb
    mov x1, #3                      /* EL1 physical counter and timer */
    msr cnthctl_el2, x1
    msr cntvoff_el2, xzr
    mov x1, #0x33ff                 /* CPTR RES1 bits, no FP/SIMD trap */
    msr cptr_el2, x1
    mrs x1, midr_el1
    msr vpidr_el2, x1
    mrs x1, mpidr_el1
    msr vmpidr_el2, x1

    mov  x1, #0x0800                /* SCTLR_EL1 RES1, MMU and caches off */
    movk x1, #0x30d0, lsl #16
    msr sctlr_el1, x1
    mov x1, #0x3c5                  /* EL1h, DAIF masked */
    msr spsr_el2, x1
    adr x1, .Lel1\@
    msr elr_el2, x1
    eret
.Lel1\@:
    msr spsel, #1
.endm

/* x0 = physical address of the device tree. */
_start:
    enter_el1

    /* Set up EL1 boot stack (SP_EL1) */
    adrp x1, _stack_top
    add  x1, x1, :lo12:_stack_top
    mov  sp, x1

    /* Zero kernel .bss while preserving x0 (dtb_addr) */
    adrp x1, _bss_start
    add  x1, x1, :lo12:_bss_start
    adrp x2, _bss_end
    add  x2, x2, :lo12:_bss_end
1:
    cmp  x1, x2
    b.hs 2f
    str  xzr, [x1], #8
    b    1b
2:
    bl   hal_main

3:
    wfe
    b    3b

.global hal_secondary_start
/*
 * Entry for secondary CPU from PSCI CPU_ON:
 *   x0 = context_id (entry function pointer)
 */
hal_secondary_start:
    enter_el1
    mrs  x1, mpidr_el1
    and  x1, x1, #7
    add  x1, x1, #1
    lsl  x1, x1, #14
    adrp x2, g_cpu_stacks
    add  x2, x2, :lo12:g_cpu_stacks
    add  sp, x2, x1
    bl   hal_secondary_main
4:
    wfe
    b    4b
