/* Calls of Open Firmware from the 64-bit kernel, both byte orders */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#ifdef __LITTLE_ENDIAN__
#define KERNEL_MSR_LOW 0x1001   /* ME, LE */
#else
#define KERNEL_MSR_LOW 0x1000
#endif

/* For code that is entered in big-endian mode by a little-endian kernel, or in either; changes r10, r11 and LR. */
.macro KERNEL_ENDIAN
#ifdef __LITTLE_ENDIAN__
    .long   0x48000008      /* LE: b .+8 (to 0x08); BE: tdi 0, 0, 0x48 (NOP) */
    .long   0x08000048      /* BE: b .+8 (to 0x0C) */
    b       . + 36          /* LE: already little-endian, to 0x2C */
    .long   0xa600607d      /* BE: mfmsr  r11 */
    .long   0x01006b69      /* BE: xori   r11, r11, 1 (toggle MSR.LE) */
    .long   0x05009f42      /* BE: bcl    20, 31, .+4 (LR = 0x18) */
    .long   0xa602487d      /* BE: mflr   r10 */
    .long   0x14004a39      /* BE: addi   r10, r10, 20 (0x18 + 20 = 0x2C) */
    .long   0xa6035a7d      /* BE: mtsrr0 r10 */
    .long   0xa6037b7d      /* BE: mtsrr1 r11 */
    .long   0x2400004c      /* BE: rfid */
#endif
.endm

/* At the entry: keeps the client interface entry in r5, the stack and the big-endian MSR for hal_ofw_call. */
.macro OFW_SAVE
    lis     %r6, hal_ofw_entry@ha
    addi    %r6, %r6, hal_ofw_entry@l
    clrldi  %r6, %r6, 32
    stw     %r5, 0(%r6)
    stw     %r1, 4(%r6)
    mfmsr   %r7
    rldicr  %r7, %r7, 0, 62
    stw     %r7, 8(%r6)
.endm

/* 64-bit real mode, on to \label */
.macro REAL_MODE label
    li      %r4, 1
    sldi    %r4, %r4, 63
    ori     %r4, %r4, KERNEL_MSR_LOW
    mtsrr1  %r4
    lis     %r4, \label@ha
    addi    %r4, %r4, \label@l
    clrldi  %r4, %r4, 32
    mtsrr0  %r4
    rfid
.endm

/*
 * void hal_ofw_call(uint32_t* args)
 * From 64-bit real mode into the 32-bit big-endian client interface and back; the cells of args are big endian.
 * Only valid during early boot before the kernel's vectors and MMU setup.
 */
.section .text.ofw, "ax"
.global hal_ofw_call
hal_ofw_call:
    mflr    %r0
    mfcr    %r12
    stdu    %r1, -208(%r1)
    std     %r0,  224(%r1)
    std     %r2,   24(%r1)
    stw     %r12,  32(%r1)
    .irp n, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
    std     %r\n, 40 + 8 * (\n - 14)(%r1)
    .endr

    lis     %r6, hal_ofw_entry@ha
    addi    %r6, %r6, hal_ofw_entry@l
    clrldi  %r6, %r6, 32
    std     %r1, 16(%r6)
    lwz     %r12, 0(%r6)        /* entry */
    lwz     %r1,  4(%r6)        /* its stack */
    lwz     %r7,  8(%r6)        /* and MSR */
    cmplwi  %r12, 0
    beq     .Lofw_back
    addi    %r1, %r1, -64
    lis     %r8, .Lofw_return@ha
    addi    %r8, %r8, .Lofw_return@l
    clrldi  %r8, %r8, 32
    mtlr    %r8
    mtsrr0  %r12
    mtsrr1  %r7
    rfid

.Lofw_return:
    KERNEL_ENDIAN
    REAL_MODE .Lofw_back

.Lofw_back:
    lis     %r6, hal_ofw_entry@ha
    addi    %r6, %r6, hal_ofw_entry@l
    clrldi  %r6, %r6, 32
    ld      %r1, 16(%r6)
    .irp n, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
    ld      %r\n, 40 + 8 * (\n - 14)(%r1)
    .endr
    lwz     %r12,  32(%r1)
    ld      %r2,   24(%r1)
    ld      %r0,  224(%r1)
    addi    %r1, %r1, 208
    mtcr    %r12
    mtlr    %r0
    blr

.section .data
.balign 8
hal_ofw_entry: .long 0          /* entry, stack, MSR, 0, the kernel's stack */
               .long 0, 0, 0
               .quad 0
