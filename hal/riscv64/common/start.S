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
     *   L2[256 + (a1 >> 30)]         = the DTB's GiB, where firmware put it higher in RAM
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

    srli t4, a1, 30
    addi t5, t4, -1
    li   t6, 253
    bgeu t5, t6, 1f               /* GiB 0 is MMIO, the direct map ends before L2[510] */
    slli t5, t4, 28
    ori  t5, t5, 0xEF             /* as the kernel's GiB */
    addi t4, t4, 256
    slli t4, t4, 3
    add  t4, t0, t4
    sd   t5, 0(t4)
1:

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
.Ls3_hi_addr:
    .quad hal_s3_resume_hi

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

.balign 4
.global hal_s3_resume_phys
/*
 * Entry from SBI SYSTEM_SUSPEND / HSM HART_SUSPEND non-retentive resume (MMU off):
 *   a0 = hart ID
 *   a1 = opaque (physical address of SuspendContextRv64)
 */
hal_s3_resume_phys:
    csrw sie, zero
    csrw sscratch, zero
    lla  t0, boot_l2
    srli t0, t0, 12
    li   t1, 8
    slli t1, t1, 60               /* Sv39 boot_l2 maps identity + 0xFFFFFFFF80000000 */
    or   t0, t0, t1
    sfence.vma
    csrw satp, t0
    sfence.vma
    ld   t0, .Ls3_hi_addr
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
.global hal_s3_resume_phys_pa
hal_s3_resume_phys_pa:
    .quad hal_s3_resume_phys
.global hal_kernel_phys_start_pa
hal_kernel_phys_start_pa:
    .quad _kernel_phys_start
.global hal_boot_data_start_pa
hal_boot_data_start_pa:
    .quad _boot_data_start
.global hal_boot_data_end_pa
hal_boot_data_end_pa:
    .quad _boot_data_end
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

/*
 * S3 Suspend-to-RAM and S4 Hibernation assembly helpers (SuspendContextRv64):
 *   0x00..0x58: s0..s11
 *   0x60: ra, 0x68: sp, 0x70: gp, 0x78: tp
 *   0x80: satp, 0x88: stvec, 0x90: sstatus, 0x98: sie, 0xA0: sscratch, 0xA8: scounteren
 */
.global hal_s3_sbi_enter
/*
 * intptr_t hal_s3_sbi_enter(SuspendContextRv64* ctx, uint64_t ctx_pa,
 *                           uintptr_t eid, uintptr_t fid, uint32_t type);
 */
hal_s3_sbi_enter:
    sd   s0,  0x00(a0)
    sd   s1,  0x08(a0)
    sd   s2,  0x10(a0)
    sd   s3,  0x18(a0)
    sd   s4,  0x20(a0)
    sd   s5,  0x28(a0)
    sd   s6,  0x30(a0)
    sd   s7,  0x38(a0)
    sd   s8,  0x40(a0)
    sd   s9,  0x48(a0)
    sd   s10, 0x50(a0)
    sd   s11, 0x58(a0)
    sd   ra,  0x60(a0)
    sd   sp,  0x68(a0)
    sd   gp,  0x70(a0)
    sd   tp,  0x78(a0)
    csrr t0,  satp
    sd   t0,  0x80(a0)
    csrr t0,  stvec
    sd   t0,  0x88(a0)
    csrr t0,  sstatus
    sd   t0,  0x90(a0)
    csrr t0,  sie
    sd   t0,  0x98(a0)
    csrr t0,  sscratch
    sd   t0,  0xA0(a0)
    csrr t0,  scounteren
    sd   t0,  0xA8(a0)
    fence rw, rw

    la   t0,  hal_s3_resume_phys_pa
    ld   t0,  0(t0)
    mv   a7,  a2                  /* SBI EID */
    mv   a6,  a3                  /* SBI FID */
    mv   a2,  a1                  /* opaque = ctx_pa */
    mv   a1,  t0                  /* resume_addr = &hal_s3_resume_phys */
    mv   a0,  a4                  /* sleep_type or suspend_type */
    ecall
    ret

hal_s3_resume_hi:
    la   t0,  hal_kernel_phys_offset
    ld   t0,  0(t0)
    add  a0,  a1,  t0             /* ctx_pa -> higher-half VA */
    ld   t0,  0x80(a0)            /* saved satp */
    sfence.vma
    csrw satp, t0
    sfence.vma
    ld   t0,  0x88(a0)
    csrw stvec, t0
    ld   t0,  0x90(a0)
    andi t0,  t0,  ~2             /* keep SIE masked on return */
    csrw sstatus, t0
    ld   t0,  0x98(a0)
    csrw sie, t0
    ld   t0,  0xA0(a0)
    csrw sscratch, t0
    ld   t0,  0xA8(a0)
    csrw scounteren, t0
    ld   ra,  0x60(a0)
    ld   sp,  0x68(a0)
    ld   gp,  0x70(a0)
    ld   tp,  0x78(a0)
    ld   s0,  0x00(a0)
    ld   s1,  0x08(a0)
    ld   s2,  0x10(a0)
    ld   s3,  0x18(a0)
    ld   s4,  0x20(a0)
    ld   s5,  0x28(a0)
    ld   s6,  0x30(a0)
    ld   s7,  0x38(a0)
    ld   s8,  0x40(a0)
    ld   s9,  0x48(a0)
    ld   s10, 0x50(a0)
    ld   s11, 0x58(a0)
    li   a0,  0
    ret

/*
 * int32_t hal_s4_snapshot_enter(SuspendContextRv64* ctx):
 *   Returns 0 when capturing the snapshot, 1 when resumed from disk via hal_s4_resume_entry.
 */
.global hal_s4_snapshot_enter
.global hal_s4_resume_entry
hal_s4_snapshot_enter:
    sd   s0,  0x00(a0)
    sd   s1,  0x08(a0)
    sd   s2,  0x10(a0)
    sd   s3,  0x18(a0)
    sd   s4,  0x20(a0)
    sd   s5,  0x28(a0)
    sd   s6,  0x30(a0)
    sd   s7,  0x38(a0)
    sd   s8,  0x40(a0)
    sd   s9,  0x48(a0)
    sd   s10, 0x50(a0)
    sd   s11, 0x58(a0)
    sd   ra,  0x60(a0)
    sd   sp,  0x68(a0)
    sd   gp,  0x70(a0)
    sd   tp,  0x78(a0)
    csrr t0,  satp
    sd   t0,  0x80(a0)
    csrr t0,  stvec
    sd   t0,  0x88(a0)
    csrr t0,  sstatus
    sd   t0,  0x90(a0)
    csrr t0,  sie
    sd   t0,  0x98(a0)
    csrr t0,  sscratch
    sd   t0,  0xA0(a0)
    csrr t0,  scounteren
    sd   t0,  0xA8(a0)
    li   a0,  0
    ret

/* a0 = resume_ctx (&g_s4_ctx), a1 = resume_cr3 (Boot #1 g_kernel_satp) */
hal_s4_resume_entry:
    csrc sstatus, 2
    csrw sie, zero
    sfence.vma
    csrw satp, a1
    sfence.vma
    fence.i
    ld   t0,  0x80(a0)            /* saved satp */
    sfence.vma
    csrw satp, t0
    sfence.vma
    ld   t0,  0x88(a0)
    csrw stvec, t0
    ld   t0,  0x90(a0)
    andi t0,  t0,  ~2
    csrw sstatus, t0
    ld   t0,  0x98(a0)
    csrw sie, t0
    ld   t0,  0xA0(a0)
    csrw sscratch, t0
    ld   t0,  0xA8(a0)
    csrw scounteren, t0
    ld   ra,  0x60(a0)
    ld   sp,  0x68(a0)
    ld   gp,  0x70(a0)
    ld   tp,  0x78(a0)
    ld   s0,  0x00(a0)
    ld   s1,  0x08(a0)
    ld   s2,  0x10(a0)
    ld   s3,  0x18(a0)
    ld   s4,  0x20(a0)
    ld   s5,  0x28(a0)
    ld   s6,  0x30(a0)
    ld   s7,  0x38(a0)
    ld   s8,  0x40(a0)
    ld   s9,  0x48(a0)
    ld   s10, 0x50(a0)
    ld   s11, 0x58(a0)
    li   a0,  1
    ret

/*
 * Position-independent S4 page-copy restore trampoline copied to safe_pt_pas[0].
 * Mailbox at +0xF00:
 *   0x00: ops_pa, 0x08: op_count, 0x10: scratch_pa (replaces 0x9000),
 *   0x18: resume_cr3 (g_kernel_satp), 0x20: resume_entry, 0x28: resume_ctx,
 *   0x30: safe_satp (Sv39 mapping tramp_pa + higher-half kernel L2[510]).
 */
.balign 16
.global hal_s4_restore_trampoline_start, hal_s4_restore_trampoline_end
hal_s4_restore_trampoline_start:
    auipc s0, 0
    csrc sstatus, 2
    csrw sie, zero
    li   t0,  0xF00
    add  s0,  s0,  t0
    sfence.vma
    csrw satp, zero               /* Bare mode: direct access to all 64-bit PAs */
    sfence.vma
    ld   s1,  0x00(s0)            /* ops_pa */
    ld   s2,  0x08(s0)            /* op_count */
    ld   s3,  0x10(s0)            /* scratch_pa */
    li   s4,  0x9000              /* kS4ScratchPa sentinel */
    li   s5,  -1                  /* chain sentinel (~0ULL) */
.Ls4_rv_loop:
    beqz s2,  .Ls4_rv_done
    ld   t0,  0x00(s1)            /* src_pa */
    ld   t1,  0x08(s1)            /* dst_pa */
    beq  t1,  s5,  .Ls4_rv_chain
    bne  t0,  s4,  1f
    mv   t0,  s3
1:
    bne  t1,  s4,  2f
    mv   t1,  s3
2:
    li   t2,  4096
    add  t2,  t1,  t2
    beqz t0,  .Ls4_rv_zero
.Ls4_rv_copy:
    ld   t3,  0(t0)
    ld   t4,  8(t0)
    sd   t3,  0(t1)
    sd   t4,  8(t1)
    addi t0,  t0,  16
    addi t1,  t1,  16
    bltu t1,  t2,  .Ls4_rv_copy
    j    .Ls4_rv_next
.Ls4_rv_zero:
    sd   zero, 0(t1)
    sd   zero, 8(t1)
    addi t1,  t1,  16
    bltu t1,  t2,  .Ls4_rv_zero
.Ls4_rv_next:
    addi s1,  s1,  16
    addi s2,  s2,  -1
    j    .Ls4_rv_loop
.Ls4_rv_chain:
    mv   s1,  t0
    j    .Ls4_rv_loop
.Ls4_rv_done:
    fence rw, rw
    fence.i
    ld   t0,  0x30(s0)            /* safe_satp */
    sfence.vma
    csrw satp, t0
    sfence.vma
    ld   a0,  0x28(s0)            /* resume_ctx */
    ld   a1,  0x18(s0)            /* resume_cr3 */
    ld   t0,  0x20(s0)            /* resume_entry */
    jr   t0
hal_s4_restore_trampoline_end:
