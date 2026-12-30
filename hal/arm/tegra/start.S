/* NVIDIA Tegra 2/3 entry: zImage header, self-relocation, FDT/ATAG staging, higher-half MMU */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.syntax unified
.arch armv7-a
.arm
.section .text.boot, "ax"

.equ KERN_VIRT_BASE, KRNL_KERN_VIRT_BASE
.equ KERN_OFF,       0x00100000     /* kernel runs at RAM base + 1 MiB */
.equ FDT_MAGIC_LE,   0xEDFE0DD0     /* 0xd00dfeed stored big-endian */
.equ ATAG_CORE,      0x54410001
.equ BLOB_FDT,       1
.equ BLOB_ATAGS,     2

/* Linux zImage header (arch/arm/boot/compressed/head.S): 8 nops, branch, magic table at 0x24 */
.global _start
_start:
    .rept 8
    mov r0, r0
    .endr
    b .Lentry
    .word 0x016F2818            /* zImage magic */
    .word 0                     /* load address: position independent */
    .word _image_size           /* image size, appended DTB follows */
    .word 0x04030201            /* little-endian */
    .word 0x45454545
    .word 0

.Lentry:
    cpsid if, #0x13             /* SVC, IRQ/FIQ masked (no Hyp on Cortex-A9) */
    mov r10, r1                 /* machine id */
    mov r9, r2                  /* FDT or ATAG list */

    mrc p15, 0, r0, c1, c0, 0
    bic r0, r0, #0x00000005     /* M=0, C=0 */
    bic r0, r0, #0x00001000     /* I=0 */
    orr r0, r0, #0x00000020     /* CP15BEN: the ARMv6K kernel uses CP15 barriers */
    mcr p15, 0, r0, c1, c0, 0
    mov r0, #0
    mcr p15, 0, r0, c7, c5, 0   /* ICIALLU */
    mcr p15, 0, r0, c8, c7, 0   /* TLBIALL */
    dsb
    isb

    /* r4 = S (load address), r5 = RAM base as Linux AUTO_ZRELADDR, r6 = D (final address) */
    adr r4, _start
    and r5, r4, #0xF8000000
    add r6, r5, #KERN_OFF
    ldr r7, .Limg_size
    ldr r8, .Ltotal_size

    /* Blob: r11 = source, r12 = bytes, r3 = kind */
    mov r3, #0
    mov r12, #0
    add r11, r4, r7             /* appended DTB right after the image */
    ldr r0, [r11]
    ldr r1, =FDT_MAGIC_LE
    cmp r0, r1
    beq .Lfdt
    mov r11, r9
    tst r11, #3
    bne .Lstage
    cmp r11, #0
    beq .Lstage
    ldr r0, [r11]
    cmp r0, r1
    beq .Lfdt
    ldr r0, [r11, #4]
    ldr r1, =ATAG_CORE
    cmp r0, r1
    bne .Lstage
    /* ATAG list: tags of size words until a zero size, at most 16 KiB */
    mov r0, r11
    add r2, r11, #16384
1:  ldr r1, [r0]
    cmp r1, #0
    beq 2f
    add r0, r0, r1, lsl #2
    cmp r0, r2
    blo 1b
    b .Lstage                   /* no terminator: ignore the list */
2:  add r0, r0, #8
    sub r12, r0, r11
    mov r3, #BLOB_ATAGS
    b .Lstage
.Lfdt:
    ldr r0, [r11, #4]           /* totalsize, big-endian */
    rev r12, r0
    add r12, r12, #3
    bic r12, r12, #3
    mov r3, #BLOB_FDT

.Lstage:
    /* X = 4 KiB aligned above the image source, the final kernel and the blob source */
    add r0, r4, r7
    add r0, r0, r12
    add r1, r6, r8
    add r1, r1, r12
    add r1, r1, #8
    cmp r1, r0
    movhi r0, r1
    add r1, r11, r12
    cmp r3, #0
    beq 3f
    cmp r1, r0
    movhi r0, r1
3:  add r0, r0, #0x1000
    bic r0, r0, #0x0FF0
    bic r0, r0, #0x000F
    mov r9, r0                  /* r9 = X */
    cmp r3, #0
    beq .Lmove_image
    mov r0, r11                 /* blob -> X, X lies above its end */
    mov r1, r9
    add r2, r11, r12
4:  cmp r0, r2
    ldrlo r14, [r0], #4
    strlo r14, [r1], #4
    blo 4b

.Lmove_image:
    /* The move may overwrite this code: run it from a copy above the staged blob */
    add r0, r9, r12
    add r0, r0, #63
    bic r0, r0, #63
    mov r2, r0
    adr r1, .Ltramp
    adr r14, .Ltramp_end
14: ldr r11, [r1], #4
    str r11, [r2], #4
    cmp r1, r14
    blo 14b
    mov r1, #0
    mcr p15, 0, r1, c7, c5, 0   /* ICIALLU */
    dsb
    isb
    bx r0

/* Position independent: moves [S, S + size) to D, then continues at .Lplace_blob in the copy at D */
.Ltramp:
    cmp r4, r6
    beq 7f
    bhi 6f
    add r0, r4, r7              /* D > S: copy downwards from the end */
    add r1, r6, r7
5:  cmp r0, r4
    ldrhi r14, [r0, #-4]!
    strhi r14, [r1, #-4]!
    bhi 5b
    b 7f
6:  mov r0, r4                  /* D < S: copy upwards */
    mov r1, r6
    add r2, r4, r7
8:  cmp r0, r2
    ldrlo r14, [r0], #4
    strlo r14, [r1], #4
    blo 8b
7:  mov r0, #0
    mcr p15, 0, r0, c7, c5, 0   /* ICIALLU */
    dsb
    isb
    ldr r0, .Lcont_off
    add r0, r0, r6
    bx r0
.Lcont_off:
    .word .Lplace_blob - _start
.Ltramp_end:

.Lplace_blob:
    /* F = D + total size, 8 byte aligned; X lies above F + blob */
    add r1, r6, r8
    add r1, r1, #7
    bic r1, r1, #7
    mov r11, r1                 /* r11 = F */
    cmp r3, #0
    moveq r11, #0
    beq .Lmmu
    mov r0, r9
    add r2, r9, r12
9:  cmp r0, r2
    ldrlo r14, [r0], #4
    strlo r14, [r1], #4
    blo 9b

.Lmmu:
    /* r8 = VA_TO_PA offset (VA - PA of the kernel image) */
    ldr r8, =KERN_VIRT_BASE
    sub r8, r8, r5

    /* Zero _boot_l1 (16 KiB) and _vec_l2 (4 KiB) */
    ldr r4, =_boot_l1
    sub r4, r4, r8
    mov r1, r4
    add r2, r4, #20480
    mov r0, #0
10: str r0, [r1], #4
    cmp r1, r2
    blo 10b

    /* Temporary identity map of 4 MiB at D */
    mov r1, r6, lsr #20
    add r2, r4, r1, lsl #2
    mov r1, r1, lsl #20
    ldr r0, =0x40E              /* Priv RW, C=1, B=1, section */
    orr r1, r1, r0
    mov r0, #4
11: str r1, [r2], #4
    add r1, r1, #0x00100000
    subs r0, r0, #1
    bne 11b

    /* Direct map of the first 768 MiB from the RAM base on, hal_main maps the rest */
    ldr r0, =0x40E
    orr r1, r5, r0
    add r2, r4, #((KERN_VIRT_BASE >> 20) * 4)
    mov r0, #768
12: str r1, [r2], #4
    add r1, r1, #0x00100000
    subs r0, r0, #1
    bne 12b

    /* Device sections: 0xFFC00000 -> 0x50000000 (host1x, Cortex-A9 private, PL310),
     * 0xFFD00000 -> 0x60000000 (ictlr, timers, CAR, flow controller),
     * 0xFFE00000 -> 0x70000000 (UARTs, PMC, MC) */
    ldr r2, =(0xFFC * 4)
    add r2, r4, r2
    ldr r1, =0x50000416         /* Device (B=1), XN, Priv RW, section */
    str r1, [r2, #0]
    ldr r1, =0x60000416
    str r1, [r2, #4]
    ldr r1, =0x70000416
    str r1, [r2, #8]

    /* High vectors at 0xFFFF0000 via _vec_l2 */
    ldr r7, =_vec_l2
    sub r7, r7, r8
    orr r1, r7, #0x1
    ldr r2, =0xFFF
    str r1, [r4, r2, lsl #2]
    ldr r1, =hal_vectors
    sub r1, r1, r8
    orr r1, r1, #0x1E           /* small page, Priv RWX, C=1, B=1 */
    str r1, [r7, #(0xF0 * 4)]

    ldr r0, =0x55555555
    mcr p15, 0, r0, c3, c0, 0   /* DACR: client */
    mov r0, #2
    mcr p15, 0, r0, c2, c0, 2   /* TTBCR.N = 2 */
    mcr p15, 0, r4, c2, c0, 0   /* TTBR0 */
    mcr p15, 0, r4, c2, c0, 1   /* TTBR1 */
    mov r0, #0
    mcr p15, 0, r0, c13, c0, 1  /* CONTEXTIDR */
    mcr p15, 0, r0, c8, c7, 0   /* TLBIALL */
    dsb
    isb

    mrc p15, 0, r0, c1, c0, 0
    orr r0, r0, #0x00800000     /* XP */
    orr r0, r0, #0x00002000     /* V: high vectors */
    orr r0, r0, #0x00001000     /* I */
    orr r0, r0, #0x00000005     /* C, M */
    mcr p15, 0, r0, c1, c0, 0
    isb
    ldr pc, =.Lhigh

.Lhigh:
    /* Drop the identity map, which on Tegra 3 is the direct map */
    cmp r8, #0
    beq 13f
    ldr r4, =_boot_l1
    mov r1, r6, lsr #20
    add r2, r4, r1, lsl #2
    mov r0, #0
    str r0, [r2, #0]
    str r0, [r2, #4]
    str r0, [r2, #8]
    str r0, [r2, #12]
    mcr p15, 0, r0, c8, c7, 0   /* TLBIALL */
    dsb
    isb

13: ldr r1, =_bss_start
    ldr r2, =_bss_end
    mov r0, #0
14: cmp r1, r2
    strlo r0, [r1], #4
    blo 14b

    ldr r0, =hal_mode_scratch
    cps #0x12                   /* IRQ */
    mov sp, r0
    cps #0x17                   /* ABT */
    mov sp, r0
    cps #0x1B                   /* UND */
    mov sp, r0
    cps #0x13                   /* SVC */

    ldr sp, =_stack_top
    bic sp, sp, #7
    mov r0, r11                 /* blob PA or 0 */
    mov r1, r5                  /* RAM base */
    mov r2, r3                  /* blob kind */
    mov r3, r10                 /* machine id */
    bl hal_main

.Lhalt:
    cpsid if
    wfi
    b .Lhalt

.Limg_size:
    .word _image_size
.Ltotal_size:
    .word _total_size
.ltorg
