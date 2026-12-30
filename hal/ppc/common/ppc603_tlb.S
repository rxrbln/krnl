/* PowerPC 603 / 603e Software TLB Miss Handlers (copied directly to 0x1000/0x1100/0x1200)
 * Copyright (C) 2026 René Rebe <rene@exactco.de>
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Executed in real mode with MSR[TGPR]=1 (temporary r0..r3, CR0 saved in SRR1[0:3]).
 */

.global hal_603_itlb_miss
.global hal_603_itlb_miss_end
.global hal_603_dlb_miss
.global hal_603_dlb_miss_end
.global hal_603_dsb_miss
.global hal_603_dsb_miss_end

.balign 4
hal_603_itlb_miss:
    mfspr   %r2, 978            /* HASH1 */
    mfspr   %r1, 981            /* ICMP */
    addi    %r2, %r2, -8
    li      %r0, 8
1:
    lwzu    %r3, 8(%r2)
    cmpw    %r3, %r1
    beq     3f
    addi    %r0, %r0, -1
    cmpwi   %r0, 0
    bne     1b
    andi.   %r3, %r1, 0x40
    bne     4f
    ori     %r1, %r1, 0x40
    mfspr   %r2, 979            /* HASH2 */
    addi    %r2, %r2, -8
    li      %r0, 8
    b       1b
3:
    lwz     %r3, 4(%r2)         /* PTE1 */
    mtspr   982, %r3            /* RPA */
    mfspr   %r3, 980            /* IMISS */
    tlbli   %r3
    mfsrr1  %r3
    mtcrf   0x80, %r3
    rfi
4:
    mfsrr1  %r3
    mtcrf   0x80, %r3
    rlwinm  %r3, %r3, 0, 16, 31
    oris    %r3, %r3, 0x4000    /* ISI page fault */
    mtsrr1  %r3
    mfmsr   %r0
    xoris   %r0, %r0, 0x0002    /* clear MSR[TGPR] */
    mtmsr   %r0
    isync
    ba      0x400
hal_603_itlb_miss_end:

.balign 4
hal_603_dlb_miss:
    mfspr   %r2, 978            /* HASH1 */
    mfspr   %r1, 977            /* DCMP */
    addi    %r2, %r2, -8
    li      %r0, 8
1:
    lwzu    %r3, 8(%r2)
    cmpw    %r3, %r1
    beq     3f
    addi    %r0, %r0, -1
    cmpwi   %r0, 0
    bne     1b
    andi.   %r3, %r1, 0x40
    bne     4f
    ori     %r1, %r1, 0x40
    mfspr   %r2, 979            /* HASH2 */
    addi    %r2, %r2, -8
    li      %r0, 8
    b       1b
3:
    lwz     %r3, 4(%r2)
    mtspr   982, %r3            /* RPA */
    mfspr   %r3, 976            /* DMISS */
    tlbld   %r3
    mfsrr1  %r3
    mtcrf   0x80, %r3
    rfi
4:
    mfsrr1  %r3
    mtcrf   0x80, %r3
    mfspr   %r0, 976            /* DMISS -> DAR */
    mtdar   %r0
    lis     %r0, 0x4000         /* DSISR: translation not found */
    mtdsisr %r0
    mfmsr   %r0
    xoris   %r0, %r0, 0x0002
    mtmsr   %r0
    isync
    ba      0x300
hal_603_dlb_miss_end:

.balign 4
hal_603_dsb_miss:
    mfspr   %r2, 978            /* HASH1 */
    mfspr   %r1, 977            /* DCMP */
    addi    %r2, %r2, -8
    li      %r0, 8
1:
    lwzu    %r3, 8(%r2)
    cmpw    %r3, %r1
    beq     3f
    addi    %r0, %r0, -1
    cmpwi   %r0, 0
    bne     1b
    andi.   %r3, %r1, 0x40
    bne     4f
    ori     %r1, %r1, 0x40
    mfspr   %r2, 979            /* HASH2 */
    addi    %r2, %r2, -8
    li      %r0, 8
    b       1b
3:
    lwz     %r3, 4(%r2)
    /* Check write permission: PP==3 is read-only -> forward protection fault (CoW) to DSI! */
    andi.   %r0, %r3, 3
    cmpwi   %r0, 3
    beq     5f
    ori     %r3, %r3, 0x80      /* set C (changed) bit */
    stw     %r3, 4(%r2)
    mtspr   982, %r3            /* RPA */
    mfspr   %r3, 976            /* DMISS */
    tlbld   %r3
    mfsrr1  %r3
    mtcrf   0x80, %r3
    rfi
5:
    mfsrr1  %r3
    mtcrf   0x80, %r3
    mfspr   %r0, 976
    mtdar   %r0
    lis     %r0, 0x0A00         /* DSISR: protection + store */
    mtdsisr %r0
    mfmsr   %r0
    xoris   %r0, %r0, 0x0002
    mtmsr   %r0
    isync
    ba      0x300
4:
    mfsrr1  %r3
    mtcrf   0x80, %r3
    mfspr   %r0, 976
    mtdar   %r0
    lis     %r0, 0x4200         /* DSISR: translation not found + store */
    mtdsisr %r0
    mfmsr   %r0
    xoris   %r0, %r0, 0x0002
    mtmsr   %r0
    isync
    ba      0x300
hal_603_dsb_miss_end:
