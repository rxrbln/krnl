/* AArch64 early boot entry and MMU/EL1 setup */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#include "../../common/arm_el2.h"

.section .text.boot, "ax"
.global _start

/* Firmware can enter the boot CPU and the secondaries at EL2. Use no stack
 * until both paths reach EL1h, preserving the caller's argument in x0.
 * x19 = 1 where EL2 keeps the stub that runs guests (trap.S), else 0. */
.macro enter_el1
    msr daifset, #0xf
    mov x19, #0
    mrs x1, CurrentEL
    cmp x1, #8
    b.ne .Lel1\@

    mov x1, #KRNL_HCR_RW            /* AArch64 EL1, IRQs to EL1 */
    msr hcr_el2, x1
    isb
    mov x1, #KRNL_CNTHCTL_HOST
    msr cnthctl_el2, x1
    msr cntvoff_el2, xzr
    mov x1, #KRNL_CPTR_EL2
    msr cptr_el2, x1
    mrs x1, midr_el1
    msr vpidr_el2, x1
    mrs x1, mpidr_el1
    msr vmpidr_el2, x1
#ifndef KRNL_APPLE_SILICON
    msr vttbr_el2, xzr              /* VMID 0 */
    msr hstr_el2, xzr
    mrs x1, id_aa64dfr0_el1
    ubfx x1, x1, #8, #4             /* PMUVer: none, or one that is not PMUv3 */
    cmp x1, #0xf
    csel x1, xzr, x1, eq
    cbz x1, .Lpmu\@
    mrs x1, pmcr_el0
    ubfx x1, x1, #11, #5            /* N: EL1 has all event counters */
.Lpmu\@:
    msr mdcr_el2, x1
    mrs x1, id_aa64pfr0_el1
    ubfx x1, x1, #24, #4            /* GIC: EL1 uses the system registers of a GICv3 */
    cbz x1, .Lgic\@
    mrs x1, KRNL_ICC_SRE_EL2
    orr x1, x1, #1                  /* SRE */
    orr x1, x1, #8                  /* Enable: EL1 may use ICC_SRE_EL1 */
    msr KRNL_ICC_SRE_EL2, x1
    isb
    mrs x1, KRNL_ICC_SRE_EL2        /* SRE stays 0 where the firmware forbids it */
    tbz x1, #0, .Lgic\@
    msr KRNL_ICH_HCR_EL2, xzr
.Lgic\@:
    mov x1, #(KRNL_SCTLR_EL2 & 0xffff)
    movk x1, #(KRNL_SCTLR_EL2 >> 16), lsl #16
    msr sctlr_el2, x1
    adrp x1, hal_el2_vectors
    add x1, x1, :lo12:hal_el2_vectors
    msr vbar_el2, x1
    mov x19, #1
#endif

    mov  x1, #(KRNL_SCTLR_EL1 & 0xffff)
    movk x1, #(KRNL_SCTLR_EL1 >> 16), lsl #16
    msr sctlr_el1, x1
    mov x1, #KRNL_SPSR_EL1H
    msr spsr_el2, x1
    adr x1, .Lel1\@
    msr elr_el2, x1
    eret
.Lel1\@:
    msr spsel, #1
.endm

/* x0 = physical address of Device Tree Blob (DTB). */
_start:
    /* ARM64 Image header for firmware and direct handoff. */
    b    .Lboot
    nop
#if defined(KRNL_RASPI) || defined(KRNL_RK3326_R36S)
    .quad 0x80000                   /* Load offset from 0x00000000 */
#else
    .quad 0x200000                  /* Load offset from 0x40000000 */
#endif
    .quad _kernel_size              /* Full image, including BSS and stacks */
    .quad 2                         /* Little-endian, 4 KiB pages, RAM base placement */
    .quad 0
    .quad 0
    .quad 0
    .long 0x644d5241                /* ARM64 Image magic */
    .long 0
    .ascii "KRNLFB01"
    .long 0, 0                      /* File size and Adler-32, filled after objcopy */
#ifdef KRNL_PINE_A64_PLUS
    .ascii "PINE"
#elif defined(KRNL_RASPI)
    .ascii "RASP"
#elif defined(KRNL_RK3326_R36S)
    .ascii "R36S"
#else
    .ascii "VIRT"
#endif
.Lboot:
#ifdef KRNL_RASPI
    /* The firmware may load the image elsewhere than it is linked, only higher up. This first page moves
     * before the rest, so that the loop is not overwritten while it runs. MMU and data cache are off. */
    adr  x1, _start
    ldr  x2, =_start
    cmp  x1, x2
    b.eq .Lplaced
    ldr  x3, =_data_end_phys
    add  x4, x2, #4096
1:  ldp  x6, x7, [x1], #16
    stp  x6, x7, [x2], #16
    cmp  x2, x4
    b.lo 1b
    dsb  sy
    ic   iallu
    dsb  sy
    isb
    ldr  x6, =.Lmove
    br   x6
.Lmove:
    cmp  x2, x3
    b.hs 2f
    ldp  x6, x7, [x1], #16
    stp  x6, x7, [x2], #16
    b    .Lmove
2:  dsb  sy
    ic   iallu
    dsb  sy
    isb
.Lplaced:
#endif
    enter_el1

    /* Build early TTBR0/TTBR1 tables (PC-relative physical addresses) mapping
     * [0..1 GiB) Device + [1..2 GiB) Normal WB RAM at both 0x0 and 0xFFFF000000000000. */
    adrp x1, boot_l0
    add  x1, x1, :lo12:boot_l0
    adrp x2, boot_l1
    add  x2, x2, :lo12:boot_l1
    orr  x3, x2, #3                 /* Valid | Table */
    str  x3, [x1]

#ifdef KRNL_RASPI
    /* Only the 128 MiB at 0x00000000 that have the kernel: the devices of the BCM2837 are in the same GiB. */
    adrp x4, boot_l2
    add  x4, x4, :lo12:boot_l2
    orr  x3, x4, #3
    str  x3, [x2]
    mov  x3, #0x0705                /* Normal WB (AttrIdx=1), ISH (3<<8), AF=1, Valid|Block */
    add  x5, x4, #(64 * 8)
3:  str  x3, [x4], #8
    add  x3, x3, #0x200000
    cmp  x4, x5
    b.lo 3b
#elif defined(KRNL_RK3326_R36S)
    /* RAM starts at 0x00000000, SoC peripherals at top of [3..4 GiB) in L1[3]. */
    mov  x3, #0x0705                /* Normal WB (AttrIdx=1), ISH (3<<8), AF=1, Valid|Block */
    str  x3, [x2]                   /* [0..1 GiB) RAM */
    mov  x3, #0x0401                /* Device nGnRnE (AttrIdx=0), AF=1, Valid|Block */
    movk x3, #0x0060, lsl #48       /* PXN | UXN */
    orr  x3, x3, #0xc0000000        /* PA = 0xC0000000 ([3..4 GiB) MMIO) */
    str  x3, [x2, #24]              /* L1[3] */
#else
    mov  x3, #0x0401                /* Device nGnRnE (AttrIdx=0), AF=1, Valid|Block */
    movk x3, #0x0060, lsl #48       /* PXN | UXN */
    str  x3, [x2]                   /* [0..1 GiB) MMIO */
    mov  x3, #0x0705                /* Normal WB (AttrIdx=1), ISH (3<<8), AF=1, Valid|Block */
    orr  x3, x3, #0x40000000        /* PA = 0x40000000 */
    str  x3, [x2, #8]               /* [1..2 GiB) RAM */
#endif

    mov  x3, #0xff00                /* MAIR: kMair in hal.cc, for CPUs that start with its tables */
    movk x3, #0x0044, lsl #16
    msr  mair_el1, x3
    /* TCR: T0SZ=25 (39-bit TTBR0), T1SZ=16 (48-bit TTBR1), 4K granules, ISH WBWA, IPS=40-bit */
    mov  x3, #0x3519                /* T0SZ=25 | IRGN0=1 | ORGN0=1 | SH0=3 */
    movk x3, #0xb510, lsl #16       /* T1SZ=16 | IRGN1=1 | ORGN1=1 | SH1=3 | TG1=2(4K) */
    movk x3, #0x0002, lsl #32       /* IPS=2 (40-bit) */
    msr  tcr_el1, x3
    msr  ttbr0_el1, x2              /* 39-bit TTBR0 starts at L1 */
    msr  ttbr1_el1, x1              /* 48-bit TTBR1 starts at L0 */
    isb
    mrs  x3, sctlr_el1
    orr  x3, x3, #(1 << 0)          /* M */
    orr  x3, x3, #(1 << 2)          /* C */
    orr  x3, x3, #(1 << 12)         /* I */
    msr  sctlr_el1, x3
    isb

    ldr  x1, =_start_hi
    br   x1

#ifdef KRNL_RASPI
.global hal_raspi_spin_entry
hal_raspi_spin_entry:
    mrs  x1, mpidr_el1
    and  x1, x1, #3                  /* core id 1..3 */
    adrp x2, hal_raspi_cpu_pa
    add  x2, x2, :lo12:hal_raspi_cpu_pa
    ldr  x0, [x2, x1, lsl #3]        /* physical Cpu* for this core */
    b    hal_secondary_start
#endif

.section .data.boot, "aw"
.align 12
boot_l0:
    .space 4096
boot_l1:
    .space 4096
#ifdef KRNL_RASPI
boot_l2:
    .space 4096
#endif
#ifdef KRNL_RASPI
.align 3
.global hal_raspi_cpu_pa
hal_raspi_cpu_pa:
    .quad 0, 0, 0, 0
#endif

.section .text, "ax"
_start_hi:
    /* Set up higher-half EL1 boot stack (SP_EL1) */
    ldr  x1, =_stack_top
    mov  sp, x1

    /* Zero kernel .bss while preserving x0 (dtb_addr) */
    ldr  x1, =_bss_start
    ldr  x2, =_bss_end
1:
    cmp  x1, x2
    b.hs 2f
    str  xzr, [x1], #8
    b    1b
2:
    mov  x1, x19
    bl   hal_main

3:
    wfe
    b    3b

.section .text.boot, "ax"
.global hal_secondary_start
/*
 * Entry for secondary CPU from PSCI CPU_ON (EL2 or EL1, MMU off):
 *   x0 = physical address of this CPU's record (its first word is the higher-half stack top)
 */
hal_secondary_start:
    enter_el1
    adrp x1, boot_l0
    add  x1, x1, :lo12:boot_l0
    adrp x2, boot_l1
    add  x2, x2, :lo12:boot_l1
    mov  x3, #0xff00
    movk x3, #0x0044, lsl #16
    msr  mair_el1, x3
    mov  x3, #0x3519
    movk x3, #0xb510, lsl #16
    movk x3, #0x0002, lsl #32
    msr  tcr_el1, x3
    msr  ttbr0_el1, x2
    msr  ttbr1_el1, x1
    isb
    mrs  x3, sctlr_el1
    orr  x3, x3, #(1 << 0)
    orr  x3, x3, #(1 << 2)
    orr  x3, x3, #(1 << 12)
    msr  sctlr_el1, x3
    isb
    ldr  x1, =_secondary_hi
    br   x1

.section .rodata, "a"
.align 3
.global hal_secondary_start_pa
hal_secondary_start_pa:
    .quad hal_secondary_start
#ifdef KRNL_RASPI
.global hal_raspi_spin_entry_pa
hal_raspi_spin_entry_pa:
    .quad hal_raspi_spin_entry
.global hal_raspi_cpu_pa_addr
hal_raspi_cpu_pa_addr:
    .quad hal_raspi_cpu_pa
.global hal_boot_l0_pa
hal_boot_l0_pa:
    .quad boot_l0
#endif

.section .text, "ax"
_secondary_hi:
    mov  x1, #0xFFFF000000000000
    orr  x0, x0, x1                 /* physical Cpu* -> higher-half Cpu* */
    ldr  x1, [x0]
    mov  sp, x1
    mov  x1, x19
    bl   hal_secondary_main
4:
    wfe
    b    4b

.section .text, "ax"
.global hal_psci_suspend
/*
 * int64_t hal_psci_suspend(function, state, context, smc): returns the status of a call that came back
 * at once, or 0 after the CPU was powered down and started again at hal_cpu_resume.
 *   context: x19..x30, sp, daif, then the system registers in the order below
 */
hal_psci_suspend:
    stp  x19, x20, [x2, #0]
    stp  x21, x22, [x2, #16]
    stp  x23, x24, [x2, #32]
    stp  x25, x26, [x2, #48]
    stp  x27, x28, [x2, #64]
    stp  x29, x30, [x2, #80]
    mov  x9,  sp
    mrs  x10, daif
    stp  x9,  x10, [x2, #96]
    mrs  x9,  mair_el1
    mrs  x10, tcr_el1
    stp  x9,  x10, [x2, #112]
    mrs  x9,  ttbr0_el1
    mrs  x10, ttbr1_el1
    stp  x9,  x10, [x2, #128]
    mrs  x9,  cpacr_el1
    mrs  x10, vbar_el1
    stp  x9,  x10, [x2, #144]
    mrs  x9,  tpidr_el1
    mrs  x10, cntkctl_el1
    stp  x9,  x10, [x2, #160]
    mrs  x9,  sctlr_el1
    str  x9,  [x2, #176]
    /* It is read back with the caches off. */
    add  x10, x2, #192
    mov  x9,  x2
1:  dc   cvac, x9
    add  x9,  x9, #16
    cmp  x9,  x10
    b.lo 1b
    dsb  sy
    mov  x9,  x3
    mov  x3,  x2
    adrp x2,  hal_cpu_resume
    add  x2,  x2, :lo12:hal_cpu_resume
    tbnz w9,  #0, 2f
    hvc  #0
    ret
2:  smc  #0
    ret

/* Entry in EL1 with the MMU off, x0 = context */
.global hal_cpu_resume
hal_cpu_resume:
    msr  daifset, #0xf
    tlbi vmalle1
    ic   iallu
    dsb  nsh
    ldp  x9,  x10, [x0, #112]
    msr  mair_el1, x9
    msr  tcr_el1,  x10
    ldp  x9,  x10, [x0, #128]
    msr  ttbr0_el1, x9
    msr  ttbr1_el1, x10
    ldp  x9,  x10, [x0, #144]
    msr  cpacr_el1, x9
    msr  vbar_el1,  x10
    ldp  x9,  x10, [x0, #160]
    msr  tpidr_el1, x9
    msr  cntkctl_el1, x10
    isb
    ldr  x9,  [x0, #176]
    msr  sctlr_el1, x9
    isb
    mrs  x9,  id_aa64mmfr1_el1
    ubfx x9,  x9, #20, #4
    cbz  x9,  9f
    .inst 0xd500419f                /* msr pan, #1 */
    isb
9:
    ldp  x9,  x10, [x0, #96]
    mov  sp,  x9
    msr  daif, x10
    ldp  x19, x20, [x0, #0]
    ldp  x21, x22, [x0, #16]
    ldp  x23, x24, [x0, #32]
    ldp  x25, x26, [x0, #48]
    ldp  x27, x28, [x0, #64]
    ldp  x29, x30, [x0, #80]
    mov  x0,  #0
    ret

/* Copied to an identity-mapped scratch page. No stack or references back
 * into the old image once cache maintenance begins.
 * x0 = DTB, x1 = staged image, x2 = file size, x3 = destination,
 * x4 = end of destination including BSS, x5 = end of DTB,
 * x6 = 1: go on in EL2 while its stub is there, so that the new kernel starts there as this one did. */
.section .text, "ax"
.balign 16
.global hal_reboot_start, hal_reboot_end
hal_reboot_start:
    msr daifset, #0xf
    cbz x6, 0f
    mov x16, #KRNL_EL2_STAY
    hvc #0
0:
    msr cntp_ctl_el0, xzr
    mrs x6, ctr_el0
    ubfx x6, x6, #16, #4
    mov x7, #4
    lsl x7, x7, x6
    mov x8, x1
    add x9, x1, x2
1:
    dc civac, x8
    add x8, x8, x7
    cmp x8, x9
    b.lo 1b
    mov x8, x3
2:
    dc civac, x8
    add x8, x8, x7
    cmp x8, x4
    b.lo 2b
    sub x8, x7, #1
    bic x8, x0, x8
3:
    dc civac, x8
    add x8, x8, x7
    cmp x8, x5
    b.lo 3b
    dsb sy
    mrs x6, sctlr_el1
    bic x6, x6, #1
    bic x6, x6, #4
    bic x6, x6, #(1 << 12)
    msr sctlr_el1, x6
    isb
    tlbi vmalle1
    dsb sy
    isb
    mov x8, x3
4:
    ldr x6, [x1], #8
    str x6, [x8], #8
    subs x2, x2, #8
    b.hi 4b
    dsb sy
    ic iallu
    dsb sy
    isb
    mov x6, x3
    mov x1, xzr
    mov x2, xzr
    mov x3, xzr
    br x6
hal_reboot_end:

/*
 * S3 Suspend-to-RAM and S4 Hibernation assembly helpers (SuspendContextA64):
 *   0x00..0x58: x19..x30
 *   0x60: sp, 0x68: daif
 *   0x70: mair_el1, 0x78: tcr_el1
 *   0x80: ttbr0_el1, 0x88: ttbr1_el1
 *   0x90: cpacr_el1, 0x98: vbar_el1
 *   0xA0: tpidr_el1, 0xA8: cntkctl_el1
 *   0xB0: sctlr_el1, 0xB8: tpidr_el0
 *   0xC0: resumed_el2, 0xC8: reserved
 */
.section .text.boot, "ax"
.global hal_s3_resume_phys
/* Entry from PSCI SYSTEM_SUSPEND / CPU_SUSPEND (EL2 or EL1, MMU off): x0 = ctx_pa */
hal_s3_resume_phys:
    enter_el1
    ldp  x9,  x10, [x0, #0x70]      /* mair_el1, tcr_el1 */
    msr  mair_el1, x9
    msr  tcr_el1,  x10
    adrp x2,  boot_l1
    add  x2,  x2,  :lo12:boot_l1    /* temporary identity TTBR0_EL1 */
    ldr  x10, [x0, #0x88]           /* saved ttbr1_el1 */
    msr  ttbr0_el1, x2
    msr  ttbr1_el1, x10
    tlbi vmalle1
    ic   iallu
    dsb  nsh
    isb
    ldr  x9,  [x0, #0xB0]           /* saved sctlr_el1 */
    msr  sctlr_el1, x9
    isb
    mrs  x9,  id_aa64mmfr1_el1
    ubfx x9,  x9, #20, #4
    cbz  x9,  9f
    .inst 0xd500419f                /* msr pan, #1 */
    isb
9:
    ldr  x1,  =hal_s3_resume_hi
    br   x1

.section .rodata, "a"
.align 3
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

.section .text, "ax"
.global hal_s3_psci_enter
/*
 * int64_t hal_s3_psci_enter(SuspendContextA64* ctx, uint64_t ctx_pa,
 *                           uint64_t psci_func, uint64_t arg1, bool smc);
 */
hal_s3_psci_enter:
    stp  x19, x20, [x0, #0x00]
    stp  x21, x22, [x0, #0x10]
    stp  x23, x24, [x0, #0x20]
    stp  x25, x26, [x0, #0x30]
    stp  x27, x28, [x0, #0x40]
    stp  x29, x30, [x0, #0x50]
    mov  x9,  sp
    mrs  x10, daif
    stp  x9,  x10, [x0, #0x60]
    mrs  x9,  mair_el1
    mrs  x10, tcr_el1
    stp  x9,  x10, [x0, #0x70]
    mrs  x9,  ttbr0_el1
    mrs  x10, ttbr1_el1
    stp  x9,  x10, [x0, #0x80]
    mrs  x9,  cpacr_el1
    mrs  x10, vbar_el1
    stp  x9,  x10, [x0, #0x90]
    mrs  x9,  tpidr_el1
    mrs  x10, cntkctl_el1
    stp  x9,  x10, [x0, #0xA0]
    mrs  x9,  sctlr_el1
    mrs  x10, tpidr_el0
    stp  x9,  x10, [x0, #0xB0]
    stp  xzr, xzr, [x0, #0xC0]
    /* Clean saved context to PoC so hal_s3_resume_phys reads it with caches off. */
    add  x10, x0,  #0xD0
    mov  x9,  x0
1:  dc   cvac, x9
    add  x9,  x9,  #16
    cmp  x9,  x10
    b.lo 1b
    dsb  sy

    adrp x9,  hal_s3_resume_phys_pa
    ldr  x9,  [x9, :lo12:hal_s3_resume_phys_pa]
    mov  x10, x4                    /* smc flag */
    mov  x11, x1                    /* ctx_pa */
    mov  x0,  x2                    /* psci_func */
    and  x12, x2,  #0xFF
    cmp  x12, #0x0E                 /* kSystemSuspend (0xC400000E) */
    b.eq 2f
    mov  x1,  x3                    /* power_state for CPU_SUSPEND */
    mov  x2,  x9                    /* entry_pa */
    mov  x3,  x11                   /* ctx_pa */
    b    3f
2:  mov  x1,  x9                    /* entry_pa for SYSTEM_SUSPEND */
    mov  x2,  x11                   /* ctx_pa */
    mov  x3,  xzr
3:  tbnz w10, #0, 4f
    hvc  #0
    ret
4:  smc  #0
    ret

hal_s3_resume_hi:
    mov  x1,  #0xFFFF000000000000
    orr  x0,  x0,  x1               /* ctx_pa -> higher-half VA */
    str  x19, [x0, #0xC0]           /* record resumed_el2 */
    ldr  x9,  [x0, #0x80]           /* saved ttbr0_el1 */
    msr  ttbr0_el1, x9
    isb
    tlbi vmalle1
    dsb  ish
    isb
    ldp  x9,  x10, [x0, #0x90]      /* cpacr_el1, vbar_el1 */
    msr  cpacr_el1, x9
    msr  vbar_el1,  x10
    ldp  x9,  x10, [x0, #0xA0]      /* tpidr_el1, cntkctl_el1 */
    msr  tpidr_el1, x9
    msr  cntkctl_el1, x10
    ldr  x9,  [x0, #0xB8]           /* tpidr_el0 */
    msr  tpidr_el0, x9
    msr  mdscr_el1, xzr
    isb
    ldr  x9,  [x0, #0x60]           /* sp */
    mov  sp,  x9
    msr  daifset, #0xf
    ldp  x19, x20, [x0, #0x00]
    ldp  x21, x22, [x0, #0x10]
    ldp  x23, x24, [x0, #0x20]
    ldp  x25, x26, [x0, #0x30]
    ldp  x27, x28, [x0, #0x40]
    ldp  x29, x30, [x0, #0x50]
    mov  x0,  #0
    ret

/*
 * int32_t hal_s4_snapshot_enter(SuspendContextA64* ctx):
 *   Returns 0 when capturing the snapshot, 1 when resumed from disk via hal_s4_resume_entry.
 */
.global hal_s4_snapshot_enter
.global hal_s4_resume_entry
hal_s4_snapshot_enter:
    stp  x19, x20, [x0, #0x00]
    stp  x21, x22, [x0, #0x10]
    stp  x23, x24, [x0, #0x20]
    stp  x25, x26, [x0, #0x30]
    stp  x27, x28, [x0, #0x40]
    stp  x29, x30, [x0, #0x50]
    mov  x9,  sp
    mrs  x10, daif
    stp  x9,  x10, [x0, #0x60]
    mrs  x9,  mair_el1
    mrs  x10, tcr_el1
    stp  x9,  x10, [x0, #0x70]
    mrs  x9,  ttbr0_el1
    mrs  x10, ttbr1_el1
    stp  x9,  x10, [x0, #0x80]
    mrs  x9,  cpacr_el1
    mrs  x10, vbar_el1
    stp  x9,  x10, [x0, #0x90]
    mrs  x9,  tpidr_el1
    mrs  x10, cntkctl_el1
    stp  x9,  x10, [x0, #0xA0]
    mrs  x9,  sctlr_el1
    mrs  x10, tpidr_el0
    stp  x9,  x10, [x0, #0xB0]
    mov  x0,  #0
    ret

hal_s4_resume_entry:
    msr  daifset, #0xf
    ldp  x9,  x10, [x0, #0x70]      /* mair_el1, tcr_el1 */
    msr  mair_el1, x9
    msr  tcr_el1,  x10
    ldp  x9,  x10, [x0, #0x80]      /* ttbr0_el1, ttbr1_el1 */
    msr  ttbr0_el1, x9
    msr  ttbr1_el1, x10
    ldp  x9,  x10, [x0, #0x90]      /* cpacr_el1, vbar_el1 */
    msr  cpacr_el1, x9
    msr  vbar_el1,  x10
    ldp  x9,  x10, [x0, #0xA0]      /* tpidr_el1, cntkctl_el1 */
    msr  tpidr_el1, x9
    msr  cntkctl_el1, x10
    ldp  x9,  x10, [x0, #0xB0]      /* sctlr_el1, tpidr_el0 */
    msr  tpidr_el0, x10
    msr  mdscr_el1, xzr
    isb
    msr  sctlr_el1, x9
    isb
    mrs  x9,  id_aa64mmfr1_el1
    ubfx x9,  x9, #20, #4
    cbz  x9,  9f
    .inst 0xd500419f                /* msr pan, #1 */
    isb
9:
    tlbi vmalle1
    ic   iallu
    dsb  ish
    isb
    ldr  x9,  [x0, #0x60]           /* sp */
    mov  sp,  x9
    ldp  x19, x20, [x0, #0x00]
    ldp  x21, x22, [x0, #0x10]
    ldp  x23, x24, [x0, #0x20]
    ldp  x25, x26, [x0, #0x30]
    ldp  x27, x28, [x0, #0x40]
    ldp  x29, x30, [x0, #0x50]
    mov  x0,  #1
    ret

/*
 * Position-independent S4 page-copy restore trampoline copied to safe_pt_pas[0].
 * Runs identity-mapped via TTBR0_EL1 = safe_pt_pas[2] with mailbox at +0xF00:
 *   0x00: ops_pa, 0x08: op_count, 0x10: scratch_pa (replaces 0x9000),
 *   0x18: resume_cr3 (TTBR1_EL1), 0x20: resume_entry, 0x28: resume_ctx.
 */
.balign 16
.global hal_s4_restore_trampoline_start, hal_s4_restore_trampoline_end
hal_s4_restore_trampoline_start:
    msr  daifset, #0xf
    adr  x10, hal_s4_restore_trampoline_start
    add  x10, x10, #0xF00
    ldp  x11, x12, [x10, #0x00]     /* x11 = ops_pa, x12 = op_count */
    ldr  x13, [x10, #0x10]          /* x13 = scratch_pa */
    mov  x16, #0x9000               /* kS4ScratchPa sentinel */
    mrs  x17, ctr_el0
    ubfx x17, x17, #16, #4
    mov  x9,  #4
    lsl  x17, x9,  x17              /* D-cache line size */
.Ls4_a64_loop:
    cbz  x12, .Ls4_a64_done
    ldp  x14, x15, [x11]            /* x14 = src_pa, x15 = dst_pa */
    cmn  x15, #1
    b.eq .Ls4_a64_chain
    cmp  x14, x16
    csel x14, x13, x14, eq
    cmp  x15, x16
    csel x15, x13, x15, eq
    mov  x4,  x15
    add  x5,  x15, #4096
    cbz  x14, .Ls4_a64_zero
.Ls4_a64_copy:
    ldp  x0,  x1,  [x14], #16
    stp  x0,  x1,  [x15], #16
    cmp  x15, x5
    b.lo .Ls4_a64_copy
    b    .Ls4_a64_clean
.Ls4_a64_zero:
    stp  xzr, xzr, [x15], #16
    cmp  x15, x5
    b.lo .Ls4_a64_zero
.Ls4_a64_clean:
    dc   cvau, x4
    add  x4,  x4,  x17
    cmp  x4,  x5
    b.lo .Ls4_a64_clean
    add  x11, x11, #16
    sub  x12, x12, #1
    b    .Ls4_a64_loop
.Ls4_a64_chain:
    mov  x11, x14
    b    .Ls4_a64_loop
.Ls4_a64_done:
    dsb  ish
    ldr  x14, [x10, #0x18]          /* resume_cr3 (Boot #1 TTBR1_EL1) */
    msr  ttbr1_el1, x14
    isb
    tlbi vmalle1
    ic   iallu
    dsb  ish
    isb
    ldr  x0,  [x10, #0x28]          /* resume_ctx */
    ldr  x1,  [x10, #0x20]          /* resume_entry */
    br   x1
hal_s4_restore_trampoline_end:
