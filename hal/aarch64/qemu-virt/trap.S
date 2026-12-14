/* AArch64 exception vector table and user-mode trap entry/exit */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text, "ax"
.global hal_vectors
.global hal_enter_user_mode_asm

/*
 * TrapFrame layout (34 * 8 = 272 bytes, 16-byte aligned):
 *   0..240:  x0..x30
 *   248:     sp_el0
 *   256:     elr_el1
 *   264:     spsr_el1
 */
.macro SAVE_REGS
    sub  sp, sp, #272
    stp  x0,  x1,  [sp, #0]
    stp  x2,  x3,  [sp, #16]
    stp  x4,  x5,  [sp, #32]
    stp  x6,  x7,  [sp, #48]
    stp  x8,  x9,  [sp, #64]
    stp  x10, x11, [sp, #80]
    stp  x12, x13, [sp, #96]
    stp  x14, x15, [sp, #112]
    stp  x16, x17, [sp, #128]
    stp  x18, x19, [sp, #144]
    stp  x20, x21, [sp, #160]
    stp  x22, x23, [sp, #176]
    stp  x24, x25, [sp, #192]
    stp  x26, x27, [sp, #208]
    stp  x28, x29, [sp, #224]
    mrs  x0,  sp_el0
    stp  x30, x0,  [sp, #240]
    mrs  x0,  elr_el1
    mrs  x1,  spsr_el1
    stp  x0,  x1,  [sp, #256]
.endm

.macro RESTORE_REGS
    ldp  x0,  x1,  [sp, #256]
    msr  elr_el1,  x0
    msr  spsr_el1, x1
    ldp  x30, x0,  [sp, #240]
    msr  sp_el0,   x0
    ldp  x28, x29, [sp, #224]
    ldp  x26, x27, [sp, #208]
    ldp  x24, x25, [sp, #192]
    ldp  x22, x23, [sp, #176]
    ldp  x20, x21, [sp, #160]
    ldp  x18, x19, [sp, #144]
    ldp  x16, x17, [sp, #128]
    ldp  x14, x15, [sp, #112]
    ldp  x12, x13, [sp, #96]
    ldp  x10, x11, [sp, #80]
    ldp  x8,  x9,  [sp, #64]
    ldp  x6,  x7,  [sp, #48]
    ldp  x4,  x5,  [sp, #32]
    ldp  x2,  x3,  [sp, #16]
    ldp  x0,  x1,  [sp, #0]
    add  sp,  sp,  #272
    eret
.endm

.balign 2048
hal_vectors:
    /* Current EL with SP0 */
    .balign 128
    b el1_sync_entry
    .balign 128
    b el1_irq_entry
    .balign 128
    b el1_sync_entry
    .balign 128
    b el1_sync_entry

    /* Current EL with SPx */
    .balign 128
    b el1_sync_entry
    .balign 128
    b el1_irq_entry
    .balign 128
    b el1_sync_entry
    .balign 128
    b el1_sync_entry

    /* Lower EL using AArch64 (EL0) */
    .balign 128
    b el0_sync_entry
    .balign 128
    b el0_irq_entry
    .balign 128
    b el0_sync_entry
    .balign 128
    b el0_sync_entry

    /* Lower EL using AArch32 */
    .balign 128
    b el0_sync_entry
    .balign 128
    b el0_irq_entry
    .balign 128
    b el0_sync_entry
    .balign 128
    b el0_sync_entry

el0_sync_entry:
    SAVE_REGS
    mov  x0, sp
    mov  x1, #0 /* kind = 0 (EL0 sync) */
    bl   hal_trap_handler
    RESTORE_REGS

el0_irq_entry:
    SAVE_REGS
    mov  x0, sp
    mov  x1, #1 /* kind = 1 (EL0 IRQ) */
    bl   hal_trap_handler
    RESTORE_REGS

el1_sync_entry:
    SAVE_REGS
    mov  x0, sp
    mov  x1, #2 /* kind = 2 (EL1 sync) */
    bl   hal_trap_handler
    RESTORE_REGS

el1_irq_entry:
    SAVE_REGS
    mov  x0, sp
    mov  x1, #3 /* kind = 3 (EL1 IRQ) */
    bl   hal_trap_handler
    RESTORE_REGS

/* x0 points to a complete frame on this CPU's kernel stack. */
hal_enter_user_mode_asm:
    mov  sp, x0
    RESTORE_REGS
