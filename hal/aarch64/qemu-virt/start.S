/* AArch64 early boot entry and MMU/EL1 setup */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text.boot, "ax"
.global _start

/* QEMU can enter the boot CPU and PSCI secondaries at EL2. Use no stack
 * until both paths reach EL1h, preserving the caller's argument in x0. */
.macro enter_el1
    msr daifset, #0xf
    mrs x1, CurrentEL
    cmp x1, #8
    b.ne .Lel1\@

    mov x1, #(1 << 31)              /* HCR.RW: AArch64 EL1, IRQs to EL1 */
    msr hcr_el2, x1
    isb
    mov x1, #3                      /* EL1 physical counter and timer */
    msr cnthctl_el2, x1
    msr cntvoff_el2, xzr
    mov x1, #0x33ff                 /* CPTR RES1 bits, no FP/SIMD trap */
    msr cptr_el2, x1
    mrs x1, midr_el1
    msr vpidr_el2, x1
    mrs x1, mpidr_el1
    msr vmpidr_el2, x1

    mov  x1, #0x0800                /* SCTLR_EL1 RES1, MMU and caches off */
    movk x1, #0x30d0, lsl #16
    msr sctlr_el1, x1
    mov x1, #0x3c5                  /* EL1h, DAIF masked */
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
    .quad 0x200000                  /* Load offset from 0x40000000 */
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
#else
    .ascii "VIRT"
#endif
.Lboot:
    enter_el1

    /* Build early TTBR0/TTBR1 tables (PC-relative physical addresses) mapping
     * [0..1 GiB) Device + [1..2 GiB) Normal WB RAM at both 0x0 and 0xFFFF000000000000. */
    adrp x1, boot_l0
    add  x1, x1, :lo12:boot_l0
    adrp x2, boot_l1
    add  x2, x2, :lo12:boot_l1
    orr  x3, x2, #3                 /* Valid | Table */
    str  x3, [x1]

    mov  x3, #0x0405                /* Device nGnRE (AttrIdx=1), AF=1, Valid|Block */
    movk x3, #0x0060, lsl #48       /* PXN | UXN */
    str  x3, [x2]                   /* [0..1 GiB) MMIO */
    mov  x3, #0x0701                /* Normal WB (AttrIdx=0), ISH (3<<8), AF=1, Valid|Block */
    orr  x3, x3, #0x40000000        /* PA = 0x40000000 */
    str  x3, [x2, #8]               /* [1..2 GiB) RAM */

    mov  x3, #0x04ff                /* MAIR: idx0=0xFF (WB), idx1=0x04 (nGnRE) */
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

.section .data.boot, "aw"
.align 12
boot_l0:
    .space 4096
boot_l1:
    .space 4096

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
    mov  x3, #0x04ff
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

.section .text, "ax"
_secondary_hi:
    mov  x1, #0xFFFF000000000000
    orr  x0, x0, x1                 /* physical Cpu* -> higher-half Cpu* */
    ldr  x1, [x0]
    mov  sp, x1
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
 * x4 = end of destination including BSS, x5 = end of DTB. */
.section .text, "ax"
.balign 16
.global hal_reboot_start, hal_reboot_end
hal_reboot_start:
    msr daifset, #0xf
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
