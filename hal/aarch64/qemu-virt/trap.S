/* AArch64 exception vector table and user-mode trap entry/exit */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#include "../../common/arm_el2.h"

.section .text, "ax"
.global hal_vectors
.global hal_enter_user_mode_asm

/*
 * TrapFrame layout (34 * 8 = 272 bytes, 16-byte aligned):
 *   0..240:  x0..x30
 *   248:     sp_el0
 *   256:     elr_el1
 *   264:     spsr_el1
 */
.macro SAVE_REGS
    sub  sp, sp, #272
    stp  x0,  x1,  [sp, #0]
    stp  x2,  x3,  [sp, #16]
    stp  x4,  x5,  [sp, #32]
    stp  x6,  x7,  [sp, #48]
    stp  x8,  x9,  [sp, #64]
    stp  x10, x11, [sp, #80]
    stp  x12, x13, [sp, #96]
    stp  x14, x15, [sp, #112]
    stp  x16, x17, [sp, #128]
    stp  x18, x19, [sp, #144]
    stp  x20, x21, [sp, #160]
    stp  x22, x23, [sp, #176]
    stp  x24, x25, [sp, #192]
    stp  x26, x27, [sp, #208]
    stp  x28, x29, [sp, #224]
    mrs  x0,  sp_el0
    stp  x30, x0,  [sp, #240]
    mrs  x0,  elr_el1
    mrs  x1,  spsr_el1
    stp  x0,  x1,  [sp, #256]
.endm

.macro RESTORE_REGS
    ldp  x0,  x1,  [sp, #256]
    msr  elr_el1,  x0
    msr  spsr_el1, x1
    ldp  x30, x0,  [sp, #240]
    msr  sp_el0,   x0
    ldp  x28, x29, [sp, #224]
    ldp  x26, x27, [sp, #208]
    ldp  x24, x25, [sp, #192]
    ldp  x22, x23, [sp, #176]
    ldp  x20, x21, [sp, #160]
    ldp  x18, x19, [sp, #144]
    ldp  x16, x17, [sp, #128]
    ldp  x14, x15, [sp, #112]
    ldp  x12, x13, [sp, #96]
    ldp  x10, x11, [sp, #80]
    ldp  x8,  x9,  [sp, #64]
    ldp  x6,  x7,  [sp, #48]
    ldp  x4,  x5,  [sp, #32]
    ldp  x2,  x3,  [sp, #16]
    ldp  x0,  x1,  [sp, #0]
    add  sp,  sp,  #272
    eret
.endm

.balign 2048
hal_vectors:
    /* Current EL with SP0 */
    .balign 128
    b el1_sync_entry
    .balign 128
    b el1_irq_entry
    .balign 128
    b el1_sync_entry
    .balign 128
    b el1_sync_entry

    /* Current EL with SPx */
    .balign 128
    b el1_sync_entry
    .balign 128
    b el1_irq_entry
    .balign 128
    b el1_sync_entry
    .balign 128
    b el1_sync_entry

    /* Lower EL using AArch64 (EL0) */
    .balign 128
    b el0_sync_entry
    .balign 128
    b el0_irq_entry
    .balign 128
    b el0_sync_entry
    .balign 128
    b el0_sync_entry

    /* Lower EL using AArch32 */
    .balign 128
    b el0_sync_entry
    .balign 128
    b el0_irq_entry
    .balign 128
    b el0_sync_entry
    .balign 128
    b el0_sync_entry

el0_sync_entry:
    SAVE_REGS
    mov  x0, sp
    mov  x1, #0 /* kind = 0 (EL0 sync) */
    bl   hal_trap_handler
    RESTORE_REGS

el0_irq_entry:
    SAVE_REGS
    mov  x0, sp
    mov  x1, #1 /* kind = 1 (EL0 IRQ) */
    bl   hal_trap_handler
    RESTORE_REGS

el1_sync_entry:
    SAVE_REGS
    mov  x0, sp
    mov  x1, #2 /* kind = 2 (EL1 sync) */
    bl   hal_trap_handler
    RESTORE_REGS

el1_irq_entry:
    SAVE_REGS
    mov  x0, sp
    mov  x1, #3 /* kind = 3 (EL1 IRQ) */
    bl   hal_trap_handler
    RESTORE_REGS

/* x0 points to a complete frame on this CPU's kernel stack. */
hal_enter_user_mode_asm:
    mov  sp, x0
    RESTORE_REGS

/* x0 = physical address of a guest's Hyp::Switch. Returns KRNL_EL2_EXIT_* at the guest's next exception to EL2. */
.global hal_guest_enter
hal_guest_enter:
    stp  x29, x30, [sp, #-96]!
    stp  x19, x20, [sp, #16]
    stp  x21, x22, [sp, #32]
    stp  x23, x24, [sp, #48]
    stp  x25, x26, [sp, #64]
    stp  x27, x28, [sp, #80]
    mov  x16, #KRNL_EL2_RUN
    hvc  #0
    ldp  x19, x20, [sp, #16]
    ldp  x21, x22, [sp, #32]
    ldp  x23, x24, [sp, #48]
    ldp  x25, x26, [sp, #64]
    ldp  x27, x28, [sp, #80]
    ldp  x29, x30, [sp], #96
    ret

/* ICH_VTR_EL2 of this CPU, which only EL2 reads. */
.global hal_el2_gic_vtr
hal_el2_gic_vtr:
    mov  x16, #KRNL_EL2_VTR
    hvc  #0
    ret

/*
 * The stub in EL2 (the kernel stays in EL1, as CPUs without VHE need it): it runs at physical addresses without
 * an MMU and without a stack. SP_EL2 is the Hyp::Switch of the guest that runs.
 */
.section .text.boot, "ax"

/* Stores (op = save) or loads the EL1 registers at x16, which moves on; x17 is lost. */
.macro el2_sys op
    .irp reg, KRNL_EL2_SYS_REGS
    .ifc \op, save
    mrs  x17, \reg
    str  x17, [x16], #8
    .else
    ldr  x17, [x16], #8
    msr  \reg, x17
    .endif
    .endr
.endm

/* One of the registers at x16 that exists if \count is above \n; x17 is lost. */
.macro el2_gic_reg op, reg, offset, count, n
    cmp  \count, #\n
    b.ls 1f
    .ifc \op, save
    mrs  x17, \reg
    str  x17, [x16, #(\offset + \n * 8)]
    .else
    ldr  x17, [x16, #(\offset + \n * 8)]
    msr  \reg, x17
    .endif
1:
.endm

/* The active priorities and the list registers of a GICv3's virtual CPU interface, x14 and x15 of them, at x16 */
.macro el2_gic op
    .irp n, 0, 1, 2, 3
    el2_gic_reg \op, s3_4_c12_c8_\n, KRNL_EL2_GIC_ACTIVE0, x15, \n
    el2_gic_reg \op, s3_4_c12_c9_\n, KRNL_EL2_GIC_ACTIVE1, x15, \n
    .endr
    .irp n, 0, 1, 2, 3, 4, 5, 6, 7
    el2_gic_reg \op, s3_4_c12_c12_\n, KRNL_EL2_GIC_LR, x14, \n
    .endr
    .irp n, 0, 1, 2, 3, 4, 5, 6, 7
    el2_gic_reg \op, s3_4_c12_c13_\n, KRNL_EL2_GIC_LR, x14, (\n + 8)
    .endr
.endm

.macro el2_unexpected count
    .rept \count
    .balign 128
    b    .
    .endr
.endm

.macro el2_exit kind
    .balign 128
    stp  x0, x1, [sp]
    mov  x1, #\kind
    b    el2_guest_exit
.endm

.global hal_el2_vectors
.balign 2048
hal_el2_vectors: /* while the host runs: only its calls come */
    el2_unexpected 8
    .balign 128
    b    el2_host_call
    el2_unexpected 7

.balign 2048
el2_guest_vectors: /* while a guest runs (both AArch64 and AArch32 lower ELs) */
    el2_unexpected 8
    el2_exit KRNL_EL2_EXIT_SYNC
    el2_exit KRNL_EL2_EXIT_IRQ
    el2_exit KRNL_EL2_EXIT_FIQ
    el2_exit KRNL_EL2_EXIT_SERROR
    el2_exit KRNL_EL2_EXIT_SYNC
    el2_exit KRNL_EL2_EXIT_IRQ
    el2_exit KRNL_EL2_EXIT_FIQ
    el2_exit KRNL_EL2_EXIT_SERROR

.balign 128
el2_host_call:
    mrs  x17, esr_el2
    lsr  x17, x17, #26
    cmp  x17, #0x16                 /* HVC of AArch64 */
    b.ne 1f
    mov  x17, #KRNL_EL2_RUN
    cmp  x16, x17
    b.eq el2_guest_enter
    mov  x17, #KRNL_EL2_STAY
    cmp  x16, x17
    b.ne 2f
    mov  x16, #KRNL_SPSR_EL2H
    msr  spsr_el2, x16
    eret
2:  mov  x17, #KRNL_EL2_VTR
    cmp  x16, x17
    b.ne 1f
    mrs  x0, KRNL_ICH_VTR_EL2
    eret
1:  mov  x0, #-1                    /* as a firmware call that is not known */
    eret

el2_guest_enter:
    mov  sp, x0
    add  x16, x0, #KRNL_EL2_HOST
    el2_sys save
    mrs  x14, elr_el2
    mrs  x15, spsr_el2
    stp  x14, x15, [x16], #16
    mrs  x14, mdcr_el2
    str  x14, [x16]
    mov  x15, #KRNL_MDCR_TRAPS
    orr  x14, x14, x15
    msr  mdcr_el2, x14
    add  x16, x0, #KRNL_EL2_SYS
    el2_sys load
    ldp  x14, x15, [x16], #16       /* CNTV_CTL_EL0, CNTV_CVAL_EL0 */
    ldr  x17, [x16], #8
    msr  cntvoff_el2, x17
    msr  cntv_cval_el0, x15
    msr  cntv_ctl_el0, x14
    mov  x17, #KRNL_CNTHCTL_GUEST   /* the physical timer is the host's: it traps */
    msr  cnthctl_el2, x17
    ldp  x14, x15, [x16], #16
    msr  hcr_el2, x14
    msr  vttbr_el2, x15
    ldp  x14, x15, [x16], #16       /* VTCR_EL2, and whether the TLB may hold old entries of the guests' VMID */
    msr  vtcr_el2, x14
    isb
    cbz  x15, 1f
    tlbi vmalls12e1
    dsb  nsh
1:  add  x16, x0, #KRNL_EL2_GIC
    ldp  x14, x15, [x16]            /* list registers of a GICv3 (0: none to switch) and registers of active priorities */
    cbz  x14, 2f
    mrs  x17, KRNL_ICC_SRE_EL2      /* ICC_SRE_EL1 is the host's: it traps */
    bic  x17, x17, #KRNL_ICC_SRE_ENABLE
    msr  KRNL_ICC_SRE_EL2, x17
    ldr  x17, [x16, #KRNL_EL2_GIC_VMCR]
    msr  KRNL_ICH_VMCR_EL2, x17
    el2_gic load
    ldr  x17, [x16, #KRNL_EL2_GIC_HCR]
    msr  KRNL_ICH_HCR_EL2, x17
2:  ldp  x14, x15, [x0, #KRNL_EL2_PC]
    msr  elr_el2, x14
    msr  spsr_el2, x15
    adr  x17, el2_guest_vectors
    msr  vbar_el2, x17
    ldp  x2,  x3,  [x0, #16]
    ldp  x4,  x5,  [x0, #32]
    ldp  x6,  x7,  [x0, #48]
    ldp  x8,  x9,  [x0, #64]
    ldp  x10, x11, [x0, #80]
    ldp  x12, x13, [x0, #96]
    ldp  x14, x15, [x0, #112]
    ldp  x16, x17, [x0, #128]
    ldp  x18, x19, [x0, #144]
    ldp  x20, x21, [x0, #160]
    ldp  x22, x23, [x0, #176]
    ldp  x24, x25, [x0, #192]
    ldp  x26, x27, [x0, #208]
    ldp  x28, x29, [x0, #224]
    ldr  x30, [x0, #240]
    ldp  x0,  x1,  [x0]
    eret

/* x1 = KRNL_EL2_EXIT_*, the guest's x0 and x1 are stored */
el2_guest_exit:
    mov  x0, sp
    stp  x2,  x3,  [x0, #16]
    stp  x4,  x5,  [x0, #32]
    stp  x6,  x7,  [x0, #48]
    stp  x8,  x9,  [x0, #64]
    stp  x10, x11, [x0, #80]
    stp  x12, x13, [x0, #96]
    stp  x14, x15, [x0, #112]
    stp  x16, x17, [x0, #128]
    stp  x18, x19, [x0, #144]
    stp  x20, x21, [x0, #160]
    stp  x22, x23, [x0, #176]
    stp  x24, x25, [x0, #192]
    stp  x26, x27, [x0, #208]
    stp  x28, x29, [x0, #224]
    str  x30, [x0, #240]
    mrs  x14, elr_el2
    mrs  x15, spsr_el2
    stp  x14, x15, [x0, #KRNL_EL2_PC]
    add  x16, x0, #KRNL_EL2_SYS
    el2_sys save
    add  x16, x0, #KRNL_EL2_GIC
    ldp  x14, x15, [x16]
    cbz  x14, 2f
    msr  KRNL_ICH_HCR_EL2, xzr      /* no maintenance interrupt for the host */
    mrs  x17, KRNL_ICH_VMCR_EL2
    str  x17, [x16, #KRNL_EL2_GIC_VMCR]
    el2_gic save
    mrs  x17, KRNL_ICC_SRE_EL2
    orr  x17, x17, #KRNL_ICC_SRE_ENABLE
    msr  KRNL_ICC_SRE_EL2, x17
2:  add  x16, x0, #KRNL_EL2_TIMER
    mrs  x14, cntv_ctl_el0
    msr  cntv_ctl_el0, xzr          /* its interrupt is not one of the host */
    mrs  x15, cntv_cval_el0
    stp  x14, x15, [x16]
    msr  cntvoff_el2, xzr
    mrs  x2, esr_el2
    mrs  x3, far_el2
    mrs  x4, hpfar_el2
    /* HPFAR_EL2 is not valid for a permission fault of stage 2 itself (DDI 0601, HPFAR_EL2: UNKNOWN): the guest's
     * stage 1, which is still loaded, translates the address. */
    cbnz x1, 1f
    lsr  x5, x2, #26
    bic  x5, x5, #4                 /* instruction and data abort of a lower EL */
    cmp  x5, #0x20
    b.ne 1f
    and  x5, x2, #0x3c
    cmp  x5, #0x0c
    b.ne 1f
    tbnz x2, #7, 1f                 /* S1PTW */
    at   s1e1r, x3
    isb
    mrs  x5, par_el1
    mov  x4, #-1
    tbnz x5, #0, 1f
    ubfx x5, x5, #12, #36
    lsl  x4, x5, #4
1:  add  x16, x0, #KRNL_EL2_ESR
    stp  x2, x3, [x16], #16
    str  x4, [x16], #8
    mov  x17, #KRNL_HCR_RW
    msr  hcr_el2, x17
    msr  vttbr_el2, xzr
    mov  x17, #KRNL_CNTHCTL_HOST
    msr  cnthctl_el2, x17
    el2_sys load
    ldp  x14, x15, [x16], #16
    msr  elr_el2, x14
    msr  spsr_el2, x15
    ldr  x14, [x16]
    msr  mdcr_el2, x14
    adr  x17, hal_el2_vectors
    msr  vbar_el2, x17
    mov  x0, x1
    eret
