/* RISC-V 64-bit supervisor trap vector and user-mode context switch */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text, "ax"
.align 2
.global hal_trap_entry
.global hal_enter_user_mode_asm

/*
 * TrapFrame layout (36 * 8 = 288 bytes):
 *   0..240:  x1..x31 (ra=0, sp=8, gp=16, tp=24, t0=32, ..., t6=240)
 *   248:     sepc
 *   256:     sstatus
 *   264:     scause
 *   272:     stval
 */
hal_trap_entry:
    /* Swap sp with sscratch. In U-mode, sscratch = _trap_stack_top (non-zero).
       In S-mode, sscratch = 0. */
    csrrw sp, sscratch, sp
    bnez sp, .Lfrom_user

    /* Trapped from S-mode: restore kernel sp and keep sscratch = 0 */
    csrrw sp, sscratch, sp
    addi sp, sp, -288
    sd x1,   0(sp)
    sd x3,  16(sp)
    sd x4,  24(sp)
    sd x5,  32(sp)
    addi x5, sp, 288
    sd x5,   8(sp) /* saved kernel sp */
    j .Lsave_rest

.Lfrom_user:
    /* sp = _trap_stack_top, sscratch = user sp */
    addi sp, sp, -288
    sd x1,   0(sp)
    sd x3,  16(sp)
    sd x4,  24(sp)
    sd x5,  32(sp)
    csrrw x5, sscratch, zero /* x5 = user sp, sscratch = 0 while in S-mode */
    sd x5,   8(sp)

.Lsave_rest:
    sd x6,   40(sp)
    sd x7,   48(sp)
    sd x8,   56(sp)
    sd x9,   64(sp)
    sd x10,  72(sp)
    sd x11,  80(sp)
    sd x12,  88(sp)
    sd x13,  96(sp)
    sd x14, 104(sp)
    sd x15, 112(sp)
    sd x16, 120(sp)
    sd x17, 128(sp)
    sd x18, 136(sp)
    sd x19, 144(sp)
    sd x20, 152(sp)
    sd x21, 160(sp)
    sd x22, 168(sp)
    sd x23, 176(sp)
    sd x24, 184(sp)
    sd x25, 192(sp)
    sd x26, 200(sp)
    sd x27, 208(sp)
    sd x28, 216(sp)
    sd x29, 224(sp)
    sd x30, 232(sp)
    sd x31, 240(sp)

    csrr t0, sepc
    sd t0, 248(sp)
    csrr t0, sstatus
    sd t0, 256(sp)
    csrr t0, scause
    sd t0, 264(sp)
    csrr t0, stval
    sd t0, 272(sp)

    mv a0, sp
    call hal_trap_handler

    /* Restore sepc and sstatus */
    ld t0, 248(sp)
    csrw sepc, t0
    ld t0, 256(sp)
    csrw sstatus, t0

    /* If returning to U-mode (sstatus.SPP == 0), arm sscratch = kernel trap stack top */
    andi t1, t0, (1 << 8)
    bnez t1, .Lrestore_regs
    addi t0, sp, 288
    csrw sscratch, t0

.Lrestore_regs:
    ld x1,    0(sp)
    ld x3,   16(sp)
    ld x4,   24(sp)
    ld x5,   32(sp)
    ld x6,   40(sp)
    ld x7,   48(sp)
    ld x8,   56(sp)
    ld x9,   64(sp)
    ld x10,  72(sp)
    ld x11,  80(sp)
    ld x12,  88(sp)
    ld x13,  96(sp)
    ld x14, 104(sp)
    ld x15, 112(sp)
    ld x16, 120(sp)
    ld x17, 128(sp)
    ld x18, 136(sp)
    ld x19, 144(sp)
    ld x20, 152(sp)
    ld x21, 160(sp)
    ld x22, 168(sp)
    ld x23, 176(sp)
    ld x24, 184(sp)
    ld x25, 192(sp)
    ld x26, 200(sp)
    ld x27, 208(sp)
    ld x28, 216(sp)
    ld x29, 224(sp)
    ld x30, 232(sp)
    ld x31, 240(sp)
    /* Restore sp last */
    ld x2,    8(sp)
    sret

/* The first task on this hart may already have run on another hart.
   a0 = saved trap frame, a1 = this hart's kernel trap stack top. */
hal_enter_user_mode_asm:
    csrw sscratch, a1
    mv sp, a0
    ld t0, 248(sp)
    csrw sepc, t0
    ld t0, 256(sp)
    csrw sstatus, t0
    j .Lrestore_regs
