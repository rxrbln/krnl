/* RISC-V 32-bit Sv32 S-mode higher-half (0xC0000000) boot entry */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text.boot, "ax"
.global _start

/*
 * Entry from OpenSBI in S-mode (MMU off):
 *   a0 = boot hart ID
 *   a1 = physical address of Device Tree Blob (DTB)
 */
_start:
    csrw sie, zero

    /* Build early Sv32 L1 table at physical boot_l1 (1024 x 4-byte PTEs, 4 MiB each):
     *   L1[512..607] (0x80000000..0x98000000) = 384 MiB identity trampoline
     *   L1[768..863] (0xC0000000..0xD8000000) = 384 MiB higher-half RAM, where the device tree may be
     *   L1[896..1023](0xE0000000..0xFFFFFFFF) = 512 MiB MMIO [0x00000000..0x1FFFFFFF]
     */
    lla  t0, boot_l1

    /* Map 96 x 4 MiB RAM megapages (PA 0x80000000..0x97FFFFFF) */
    li   t1, 0                    /* i = 0..95 */
    li   t2, 96
1:
    /* PPN = (0x80000000 >> 12) + (i << 10) = 0x80000 + (i << 10); PTE = (PPN << 10) | 0xEF */
    li   t3, 0x20000000           /* 0x80000 << 10 */
    slli t4, t1, 20               /* (i << 10) << 10 */
    or   t3, t3, t4
    ori  t3, t3, 0xEF             /* V | R | W | X | G | A | D */

    /* Identity slot L1[512 + i] */
    addi t5, t1, 512
    slli t5, t5, 2
    add  t5, t0, t5
    sw   t3, 0(t5)

    /* Higher-half slot L1[768 + i] */
    addi t5, t1, 768
    slli t5, t5, 2
    add  t5, t0, t5
    sw   t3, 0(t5)

    addi t1, t1, 1
    bltu t1, t2, 1b

    /* Map 128 x 4 MiB MMIO megapages (PA 0x00000000..0x1FFFFFFF -> VA 0xE0000000..0xFFFFFFFF) */
    li   t1, 0
    li   t2, 128
2:
    slli t3, t1, 20               /* (i << 10) << 10 */
    ori  t3, t3, 0xE7             /* V | R | W | G | A | D */
    addi t5, t1, 896
    slli t5, t5, 2
    add  t5, t0, t5
    sw   t3, 0(t5)
    addi t1, t1, 1
    bltu t1, t2, 2b

    /* Enable Sv32: satp = (1 << 31) | (boot_l1 >> 12) */
    srli t0, t0, 12
    li   t1, 0x80000000
    or   t0, t0, t1
    sfence.vma
    csrw satp, t0
    sfence.vma

    lw   t0, .Lstart_hi_addr
    jr   t0

.align 2
.Lstart_hi_addr:
    .word _start_hi
.Lsec_hi_addr:
    .word _secondary_hi

.global hal_secondary_start
/*
 * Entry for secondary hart from OpenSBI HSM (MMU off):
 *   a0 = hart ID
 *   a1 = opaque (higher-half Cpu* record, first word = stack top)
 */
hal_secondary_start:
    csrw sie, zero
    lla  t0, boot_l1
    srli t0, t0, 12
    li   t1, 0x80000000
    or   t0, t0, t1
    sfence.vma
    csrw satp, t0
    sfence.vma
    lw   t0, .Lsec_hi_addr
    jr   t0

.section .data.boot, "aw"
.align 12
.global boot_l1
boot_l1:
    .space 4096

.section .rodata, "a"
.align 2
.global hal_secondary_start_pa
hal_secondary_start_pa:
    .word hal_secondary_start

.section .text, "ax"
_start_hi:
    la   sp, _stack_top

    /* Zero .bss while preserving a0 (hart_id) and a1 (dtb_addr) */
    la   t0, _bss_start
    la   t1, _bss_end
3:
    bgeu t0, t1, 4f
    sw   zero, 0(t0)
    addi t0, t0, 4
    j    3b
4:
    call hal_main
5:
    wfi
    j    5b

_secondary_hi:
    lw   sp, 0(a1)                /* Cpu::stack_top */
    mv   a0, a1                   /* Cpu* */
    call hal_secondary_main
6:
    wfi
    j    6b
