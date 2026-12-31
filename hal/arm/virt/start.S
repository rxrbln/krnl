/* ARMv7-A QEMU virt entry: build TTBR1 tables that map the RAM at its own addresses, enable MMU */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.syntax unified
.arch armv7-a
.arm
.section .text.boot, "ax"

.equ RAM_BASE,  0x40000000
.equ MMIO_VIRT, 0xFFC00000      /* 3 MiB, below the high vectors */

.global _start
_start:
    /* Ensure SVC mode with IRQ/FIQ masked (QEMU virt enters in SVC or Hyp). */
    cpsid if
    mrs r4, cpsr
    and r5, r4, #0x1F
    cmp r5, #0x1A              /* Hyp mode? */
    bne .Lin_svc
    /* Drop from Hyp to SVC via eret */
    bic r4, r4, #0x1F
    orr r4, r4, #0xD3          /* SVC + IRQ/FIQ masked */
    msr spsr_cxsf, r4
    adr r4, .Lin_svc
    .arch_extension virt
    msr elr_hyp, r4
    eret

.Lin_svc:
    cpsid if, #0x13
    mov r9, r2                 /* save DTB physical address */

    /* Disable MMU and caches before building page tables. */
    mrc p15, 0, r0, c1, c0, 0
    bic r0, r0, #0x00000005    /* M=0, C=0 */
    bic r0, r0, #0x00001000    /* I=0 */
    mcr p15, 0, r0, c1, c0, 0
    mov r0, #0
    mcr p15, 0, r0, c7, c5, 0  /* ICIALLU */
    mcr p15, 0, r0, c8, c7, 0  /* TLBIALL */
    dsb
    isb

    /* Zero _boot_l1 (16 KiB) and _vec_l2 (4 KiB). */
    ldr r4, =_boot_l1
    mov r5, r4
    add r6, r4, #20480         /* 16384 + 4096 */
    mov r0, #0
1:
    str r0, [r5], #4
    cmp r5, r6
    blo 1b

    /* RAM [0x40000000, 0xFFC00000) at its own addresses. */
    ldr r1, =(RAM_BASE + 0x40E) /* Priv RW, C=1, B=1, Section */
    add r2, r4, #((RAM_BASE >> 20) * 4)
    ldr r3, =((MMIO_VIRT - RAM_BASE) >> 20)
2:
    str r1, [r2], #4
    add r1, r1, #0x00100000
    subs r3, r3, #1
    bne 2b

    /* MMIO map:
     *   0xFFC00000 -> 0x0A000000 (virtio-mmio slots)
     *   0xFFD00000 -> 0x08000000 (GICv2: GICD +0x00000, GICC +0x10000)
     *   0xFFE00000 -> 0x09000000 (PL011 UART0 +0x00000, PL031 RTC +0x10000)
     */
    ldr r1, =0x0A000416        /* Device (B=1, XN=1, Priv RW, Section) */
    str r1, [r2], #4
    ldr r1, =0x08000416
    str r1, [r2], #4
    ldr r1, =0x09000416
    str r1, [r2]

    /* High exception vectors at 0xFFFF0000 via _vec_l2 (L1[4095], L2[0xF0]). */
    ldr r5, =_vec_l2
    orr r1, r5, #0x1           /* Coarse L2 page table */
    ldr r2, =0xFFF
    str r1, [r4, r2, lsl #2]

    ldr r1, =hal_vectors
    orr r1, r1, #0x1E          /* Small page, Priv RWX, C=1, B=1, Global */
    str r1, [r5, #(0xF0 * 4)]

    /* Configure TTBCR.N=2 (1 GiB TTBR0 / 3 GiB TTBR1), DACR=Client, TTBR0/TTBR1. */
    ldr r0, =0x55555555
    mcr p15, 0, r0, c3, c0, 0  /* DACR */
    mov r0, #2
    mcr p15, 0, r0, c2, c0, 2  /* TTBCR */
    mcr p15, 0, r4, c2, c0, 0  /* TTBR0 */
    mcr p15, 0, r4, c2, c0, 1  /* TTBR1 */
    mov r0, #0
    mcr p15, 0, r0, c13, c0, 1 /* CONTEXTIDR = 0 */
    mcr p15, 0, r0, c8, c7, 0  /* TLBIALL */
    dsb
    isb

    /* Enable MMU + I/D caches + XP=1 (bit 23) + High Vectors V=1 (bit 13). */
    mrc p15, 0, r0, c1, c0, 0
    orr r0, r0, #0x00800000    /* XP = 1 */
    orr r0, r0, #0x00002000    /* V  = 1 (vectors at 0xFFFF0000) */
    orr r0, r0, #0x00001000    /* I  = 1 */
    orr r0, r0, #0x00000005    /* C  = 1, M = 1 */
    mcr p15, 0, r0, c1, c0, 0
    isb

    /* Zero .bss */
    ldr r1, =_bss_start
    ldr r2, =_bss_end
    mov r0, #0
3:
    cmp r1, r2
    strlo r0, [r1], #4
    blo 3b

    /* Set per-mode scratch stacks for IRQ, ABT, UND, then return to SVC. */
    ldr r0, =hal_mode_scratch
    cps #0x12                  /* IRQ */
    mov sp, r0
    cps #0x17                  /* ABT */
    mov sp, r0
    cps #0x1B                  /* UND */
    mov sp, r0
    cps #0x13                  /* SVC */

    ldr sp, =_stack_top
    bic sp, sp, #7
    mov r0, r9                 /* arg0 = dtb_pa */
    bl hal_main

.Lhalt:
    cpsid if
    mov r0, #0
    mcr p15, 0, r0, c7, c0, 4
    b .Lhalt
