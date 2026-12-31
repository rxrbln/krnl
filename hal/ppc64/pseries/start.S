/* PowerPC 64-bit POWER8 pseries (PAPR) boot entry (BE & LE) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#include "../common/ofw_call.S"

.section .text.boot, "ax"
.global _start

/*
 * Entry on pseries, in real mode and mostly big-endian also for a ppc64le kernel:
 *   r5 = Open Firmware client interface entry, 0 without
 *   r3 = else the physical address of a flattened device tree, or 0
 */
_start:
    KERNEL_ENDIAN
    OFW_SAVE
    mr      %r30, %r3
    clrldi  %r31, %r5, 32
    REAL_MODE .Lreal_mode

.Lreal_mode:
    /* Set up ELFv2 TOC pointer (r2 = .TOC.) and 64-bit kernel boot stack */
    lis     %r2, .TOC.@ha
    addi    %r2, %r2, .TOC.@l
    clrldi  %r2, %r2, 32
    lis     %r1, _stack_top@ha
    addi    %r1, %r1, _stack_top@l
    clrldi  %r1, %r1, 32
    li      %r0, 0
    stdu    %r0, -32(%r1)

    /* Zero kernel .bss (8 bytes at a time) while preserving r30 and r31 */
    lis     %r6, _bss_start@ha
    addi    %r6, %r6, _bss_start@l
    clrldi  %r6, %r6, 32
    lis     %r7, _bss_end@ha
    addi    %r7, %r7, _bss_end@l
    clrldi  %r7, %r7, 32
1:
    cmpld   %r6, %r7
    bge     2f
    std     %r0, 0(%r6)
    addi    %r6, %r6, 8
    b       1b
2:
    mr      %r3, %r30
    mr      %r4, %r31
    bl      hal_main
    nop

3:
    b       3b
