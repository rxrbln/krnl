/* RISC-V 64-bit S-mode higher-half (0xFFFFFFFF80000000) boot entry */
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

    /* Build early Sv39 root table at physical boot_l2:
     *   L2[KRNL_GIGA >> 30]        = 1 GiB identity gigapage (temporary trampoline)
     *   L2[510] (0xFFFFFFFF80000000) = 1 GiB higher-half kernel gigapage
     *   L2[256] (0xFFFFFFC000000000) = 1 GiB MMIO [0..1 GiB)
     *   L2[256 + (KRNL_GIGA >> 30)]  = 1 GiB RAM direct map (for DTB & kernel)
     */
    lla  t0, boot_l2
    lla  t1, _start
    srli t2, t1, 30               /* t2 = KRNL_GIGA >> 30 (e.g. 2 for 0x80000000) */
    slli t3, t2, 28               /* PPN << 10 for 1 GiB gigapage = (giga_idx << 30) >> 2 = idx << 28 */
    ori  t3, t3, 0xEF             /* V | R | W | X | G | A | D */

    slli t4, t2, 3
    add  t5, t0, t4
    sd   t3, 0(t5)                /* L2[giga_idx] = identity */
    li   t4, 510 * 8
    add  t5, t0, t4
    sd   t3, 0(t5)                /* L2[510] = 0xFFFFFFFF80000000 */
    addi t4, t2, 256
    slli t4, t4, 3
    add  t5, t0, t4
    sd   t3, 0(t5)                /* L2[256 + giga_idx] = 0xFFFFFFC000000000 + RAM */

    li   t3, 0xE7                 /* PA=0, V | R | W | G | A | D (MMIO 0..1 GiB) */
    li   t4, 256 * 8
    add  t5, t0, t4
    sd   t3, 0(t5)                /* L2[256] = 0xFFFFFFC000000000 (MMIO) */

    srli t0, t0, 12
    li   t1, 8
    slli t1, t1, 60               /* Sv39 mode */
    or   t0, t0, t1
    sfence.vma
    csrw satp, t0
    sfence.vma

    ld   t0, .Lstart_hi_addr
    jr   t0

.align 3
.Lstart_hi_addr:
    .quad _start_hi
.Lsec_hi_addr:
    .quad _secondary_hi

.global hal_secondary_start
/*
 * Entry for secondary hart from OpenSBI HSM (MMU off):
 *   a0 = hart ID
 *   a1 = opaque (higher-half Cpu* record, its first word is the higher-half stack top)
 */
hal_secondary_start:
    csrw sie, zero
    lla  t0, boot_l2
    srli t0, t0, 12
    li   t1, 8
    slli t1, t1, 60               /* Sv39 boot_l2 has temporary identity + 0xFFFFFFFF80000000 */
    or   t0, t0, t1
    sfence.vma
    csrw satp, t0
    sfence.vma
    ld   t0, .Lsec_hi_addr
    jr   t0

.section .data.boot, "aw"
.align 12
boot_l2:
    .space 4096
.align 3
boot_satp:
    .quad 0

.section .rodata, "a"
.align 3
.global hal_secondary_start_pa
hal_secondary_start_pa:
    .quad hal_secondary_start
.global hal_boot_satp_pa
hal_boot_satp_pa:
    .quad boot_satp
.global hal_kernel_phys_offset
hal_kernel_phys_offset:
    .quad _kernel_phys_offset

.section .text, "ax"
_start_hi:
    la   sp, _stack_top

    /* Zero .bss while preserving a0 (hart_id) and a1 (dtb_addr) */
    la   t0, _bss_start
    la   t1, _bss_end
1:
    bgeu t0, t1, 2f
    sd   zero, 0(t0)
    addi t0, t0, 8
    j    1b
2:
    call hal_main
3:
    wfi
    j    3b

_secondary_hi:
    la   t0, hal_boot_satp_pa
    ld   t0, 0(t0)
    li   t1, 0xFFFFFFC000000000   /* Sv39 direct map (mapped in boot_l2) */
    add  t0, t0, t1
    ld   t0, 0(t0)                /* load full g_kernel_satp (Sv48 or Sv39) */
    sfence.vma
    csrw satp, t0
    sfence.vma
    ld   sp, 0(a1)
    mv   a0, a1
    call hal_secondary_main
4:
    wfi
    j    4b
