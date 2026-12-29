/* PowerPC 64-bit POWER8 pseries exception vectors and trap entry/exit (BE & LE) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text, "ax"

.global hal_vec_dsi
.global hal_vec_dslb
.global hal_vec_isi
.global hal_vec_islb
.global hal_vec_prog
.global hal_vec_ext
.global hal_vec_dec
.global hal_vec_sc
.global hal_vec_trace
.global hal_enter_user_mode_asm

/*
 * TrapFrame64 layout (40 * 8 = 320 bytes, 16-byte aligned):
 *   0..248:  r0..r31
 *   256:     lr
 *   264:     ctr
 *   272:     cr
 *   280:     xer
 *   288:     srr0
 *   296:     srr1
 *   304:     vector
 *
 * Vector trampoline at 0x00000X00 saves r0 -> SPRG0, ctr -> SPRG1, then jumps here
 * in 64-bit Real Mode (MSR.SF=1, IR=0, DR=0; MSR.LE=1 on ppc64le via H_SET_MODE).
 * The entries are aligned: clang takes the low three bits of a function's address for zero on ppc64 (BE).
 */
.balign 8
hal_vec_dsi:
    mtsprg  3, %r3
    li      %r3, 0x300
    b       hal_trap_common

.balign 8
hal_vec_dslb:
    mtsprg  3, %r3
    li      %r3, 0x380
    b       hal_trap_common

.balign 8
hal_vec_isi:
    mtsprg  3, %r3
    li      %r3, 0x400
    b       hal_trap_common

.balign 8
hal_vec_islb:
    mtsprg  3, %r3
    li      %r3, 0x480
    b       hal_trap_common

.balign 8
hal_vec_prog:
    mtsprg  3, %r3
    li      %r3, 0x700
    b       hal_trap_common

.balign 8
hal_vec_ext:
    mtsprg  3, %r3
    li      %r3, 0x500
    b       hal_trap_common

.balign 8
hal_vec_dec:
    mtsprg  3, %r3
    li      %r3, 0x900
    b       hal_trap_common

.balign 8
hal_vec_sc:
    mtsprg  3, %r3
    li      %r3, 0xC00
    b       hal_trap_common

.balign 8
hal_vec_trace:
    mtsprg  3, %r3
    li      %r3, 0xD00
    b       hal_trap_common

hal_trap_common:
    mfcr    %r0
    mtctr   %r0
    mfsrr1  %r0
    andi.   %r0, %r0, 0x4000
    mr      %r0, %r1
    beq     .Lfrom_super
    mfsprg  %r1, 2
.Lfrom_super:
    addi    %r1, %r1, -320

    std     %r0, 8(%r1)      /* r1 (old sp) */
    mfctr   %r0
    std     %r0, 272(%r1)    /* cr */
    mfsprg  %r0, 0
    std     %r0, 0(%r1)      /* r0 */
    std     %r2, 16(%r1)     /* r2 */
    mfsprg  %r0, 3
    std     %r0, 24(%r1)     /* r3 */
    std     %r3, 304(%r1)    /* vector */

    std     %r4,  32(%r1)
    std     %r5,  40(%r1)
    std     %r6,  48(%r1)
    std     %r7,  56(%r1)
    std     %r8,  64(%r1)
    std     %r9,  72(%r1)
    std     %r10, 80(%r1)
    std     %r11, 88(%r1)
    std     %r12, 96(%r1)
    std     %r13, 104(%r1)
    std     %r14, 112(%r1)
    std     %r15, 120(%r1)
    std     %r16, 128(%r1)
    std     %r17, 136(%r1)
    std     %r18, 144(%r1)
    std     %r19, 152(%r1)
    std     %r20, 160(%r1)
    std     %r21, 168(%r1)
    std     %r22, 176(%r1)
    std     %r23, 184(%r1)
    std     %r24, 192(%r1)
    std     %r25, 200(%r1)
    std     %r26, 208(%r1)
    std     %r27, 216(%r1)
    std     %r28, 224(%r1)
    std     %r29, 232(%r1)
    std     %r30, 240(%r1)
    std     %r31, 248(%r1)

    mflr    %r0
    std     %r0, 256(%r1)
    mfsprg  %r0, 1
    std     %r0, 264(%r1)
    mfxer   %r0
    std     %r0, 280(%r1)
    mfsrr0  %r0
    std     %r0, 288(%r1)
    mfsrr1  %r0
    std     %r0, 296(%r1)

    lis     %r2, .TOC.@ha
    addi    %r2, %r2, .TOC.@l
    clrldi  %r2, %r2, 32
    mr      %r31, %r1
    mr      %r3, %r1
    addi    %r1, %r31, -32
    li      %r0, 0
    std     %r0, 0(%r1)
    bl      hal_trap_handler
    nop
    mr      %r1, %r31

    ld      %r0, 256(%r1)
    mtlr    %r0
    ld      %r0, 264(%r1)
    mtctr   %r0
    ld      %r0, 272(%r1)
    mtcr    %r0
    ld      %r0, 280(%r1)
    mtxer   %r0
    ld      %r0, 288(%r1)
    mtsrr0  %r0
    ld      %r0, 296(%r1)
    mtsrr1  %r0

    ld      %r0,  0(%r1)
    ld      %r2,  16(%r1)
    ld      %r3,  24(%r1)
    ld      %r4,  32(%r1)
    ld      %r5,  40(%r1)
    ld      %r6,  48(%r1)
    ld      %r7,  56(%r1)
    ld      %r8,  64(%r1)
    ld      %r9,  72(%r1)
    ld      %r10, 80(%r1)
    ld      %r11, 88(%r1)
    ld      %r12, 96(%r1)
    ld      %r13, 104(%r1)
    ld      %r14, 112(%r1)
    ld      %r15, 120(%r1)
    ld      %r16, 128(%r1)
    ld      %r17, 136(%r1)
    ld      %r18, 144(%r1)
    ld      %r19, 152(%r1)
    ld      %r20, 160(%r1)
    ld      %r21, 168(%r1)
    ld      %r22, 176(%r1)
    ld      %r23, 184(%r1)
    ld      %r24, 192(%r1)
    ld      %r25, 200(%r1)
    ld      %r26, 208(%r1)
    ld      %r27, 216(%r1)
    ld      %r28, 224(%r1)
    ld      %r29, 232(%r1)
    ld      %r30, 240(%r1)
    ld      %r31, 248(%r1)
    ld      %r1,  8(%r1)
    rfid

/*
 * void hal_enter_user_mode_asm(uint64_t entry, uint64_t user_sp, uint64_t arg0, uint64_t srr1)
 */
hal_enter_user_mode_asm:
    mtsrr0  %r3
    mtsrr1  %r6
    mr      %r12, %r3        /* ELFv2 global entry address for r2 TOC calculation */
    mr      %r1, %r4
    mr      %r3, %r5
    li      %r0, 0
    mtlr    %r0
    mtctr   %r0
    mtcr    %r0
    mtxer   %r0
    li      %r2, 0
    li      %r4, 0
    li      %r5, 0
    li      %r6, 0
    li      %r7, 0
    li      %r8, 0
    li      %r9, 0
    li      %r10, 0
    li      %r11, 0
    li      %r13, 0
    li      %r14, 0
    li      %r15, 0
    li      %r16, 0
    li      %r17, 0
    li      %r18, 0
    li      %r19, 0
    li      %r20, 0
    li      %r21, 0
    li      %r22, 0
    li      %r23, 0
    li      %r24, 0
    li      %r25, 0
    li      %r26, 0
    li      %r27, 0
    li      %r28, 0
    li      %r29, 0
    li      %r30, 0
    li      %r31, 0
    rfid
