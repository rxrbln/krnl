/* MIPS32 exception entry and exit, TLB refill from two-level tables, idle wait */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#include "frame.h"

.section .text, "ax"
.set noreorder
.set noat

/*
 * TLB refill: g_cur_pgd[cpu][va >> 22] is a table of EntryLo words, or 0. Only $k0 and $k1 are used.
 * Misses at 0xC0000000 and above are in the kernel window, which has tables of its own.
 */
.globl hal_tlb_refill
hal_tlb_refill:
    mfc0    $k0, $8                 /* BadVAddr */
    bltz    $k0, 2f
     mfc0   $k1, $4                 /* Context: CPU number from bit 25 */
    srl     $k1, $k1, 23
    lui     $k0, %hi(g_cur_pgd)
    addu    $k1, $k1, $k0
    lw      $k1, %lo(g_cur_pgd)($k1)
    mfc0    $k0, $8
1:
    srl     $k0, $k0, 22
    sll     $k0, $k0, 2
    addu    $k1, $k1, $k0
    lw      $k1, 0($k1)
    beqz    $k1, hal_vec_general
     mfc0   $k0, $8
    srl     $k0, $k0, 10
    andi    $k0, $k0, 0xff8         /* the pair of the even and the odd page */
    addu    $k1, $k1, $k0
    lw      $k0, 0($k1)
    lw      $k1, 4($k1)
    mtc0    $k0, $2
    mtc0    $k1, $3
    ehb
    tlbwr
    eret
2:
    lui     $k1, %hi(g_window_tables - 768 * 4)
    b       1b
     addiu  $k1, $k1, %lo(g_window_tables - 768 * 4)

/* Enables interrupts for the wait only. The handler moves an EPC inside the marked range to its end. */
.globl hal_wait_for_interrupt
.globl hal_wait_begin
.globl hal_wait_end
hal_wait_for_interrupt:
    mfc0    $t0, $12
    ori     $t1, $t0, 1
hal_wait_begin:
    mtc0    $t1, $12
    ehb
    wait
hal_wait_end:
    mtc0    $t0, $12
    ehb
    jr      $ra
     nop

/*
 * General exception: a trap from user mode starts on the trap stack of the CPU, one from the kernel
 * stays on its stack. hal_trap_handler returns the frame to resume.
 */
.globl hal_vec_general
hal_vec_general:
    mfc0    $k0, $12
    andi    $k0, $k0, 0x10          /* KSU: user */
    beqz    $k0, 1f
     move   $k1, $sp
    mfc0    $k0, $4                 /* Context: CPU number from bit 25 */
    srl     $k0, $k0, 23
    lui     $sp, %hi(g_trap_sp)
    addu    $sp, $sp, $k0
    lw      $sp, %lo(g_trap_sp)($sp)
1:
    addiu   $sp, $sp, -(FR_SIZE + 16)
    sw      $k1, (16 + FR_GPR + 29 * 4)($sp)
    sw      $zero, (16 + FR_GPR + 0 * 4)($sp)
    sw      $1,  (16 + FR_GPR + 1 * 4)($sp)
    sw      $2,  (16 + FR_GPR + 2 * 4)($sp)
    sw      $3,  (16 + FR_GPR + 3 * 4)($sp)
    sw      $4,  (16 + FR_GPR + 4 * 4)($sp)
    sw      $5,  (16 + FR_GPR + 5 * 4)($sp)
    sw      $6,  (16 + FR_GPR + 6 * 4)($sp)
    sw      $7,  (16 + FR_GPR + 7 * 4)($sp)
    sw      $8,  (16 + FR_GPR + 8 * 4)($sp)
    sw      $9,  (16 + FR_GPR + 9 * 4)($sp)
    sw      $10, (16 + FR_GPR + 10 * 4)($sp)
    sw      $11, (16 + FR_GPR + 11 * 4)($sp)
    sw      $12, (16 + FR_GPR + 12 * 4)($sp)
    sw      $13, (16 + FR_GPR + 13 * 4)($sp)
    sw      $14, (16 + FR_GPR + 14 * 4)($sp)
    sw      $15, (16 + FR_GPR + 15 * 4)($sp)
    sw      $16, (16 + FR_GPR + 16 * 4)($sp)
    sw      $17, (16 + FR_GPR + 17 * 4)($sp)
    sw      $18, (16 + FR_GPR + 18 * 4)($sp)
    sw      $19, (16 + FR_GPR + 19 * 4)($sp)
    sw      $20, (16 + FR_GPR + 20 * 4)($sp)
    sw      $21, (16 + FR_GPR + 21 * 4)($sp)
    sw      $22, (16 + FR_GPR + 22 * 4)($sp)
    sw      $23, (16 + FR_GPR + 23 * 4)($sp)
    sw      $24, (16 + FR_GPR + 24 * 4)($sp)
    sw      $25, (16 + FR_GPR + 25 * 4)($sp)
    sw      $zero, (16 + FR_GPR + 26 * 4)($sp)
    sw      $zero, (16 + FR_GPR + 27 * 4)($sp)
    sw      $28, (16 + FR_GPR + 28 * 4)($sp)
    sw      $30, (16 + FR_GPR + 30 * 4)($sp)
    sw      $31, (16 + FR_GPR + 31 * 4)($sp)
    mflo    $k0
    sw      $k0, (16 + FR_LO)($sp)
    mfhi    $k0
    sw      $k0, (16 + FR_HI)($sp)
    mfc0    $k0, $14
    sw      $k0, (16 + FR_EPC)($sp)
    mfc0    $k0, $13
    sw      $k0, (16 + FR_CAUSE)($sp)
    mfc0    $k0, $8
    sw      $k0, (16 + FR_BADVADDR)($sp)
    mfc0    $k0, $12
    sw      $k0, (16 + FR_STATUS)($sp)

    /* kernel mode, interrupts off; the interrupt mask and the coprocessor bits stay */
    ori     $k1, $zero, 0x1f
    nor     $k1, $zero, $k1
    and     $k0, $k0, $k1
    mtc0    $k0, $12
    ehb

    jal     hal_trap_handler
     addiu  $a0, $sp, 16
    b       hal_restore_and_eret
     move   $k0, $v0

/* [[noreturn]] void hal_enter_user_mode_asm(const TrapFrame* frame) */
.globl hal_enter_user_mode_asm
hal_enter_user_mode_asm:
    move    $k0, $a0

hal_restore_and_eret:
    /* EXL first: it keeps kernel mode and masks interrupts until the eret */
    lw      $k1, FR_STATUS($k0)
    ori     $k1, $k1, 0x2
    mtc0    $k1, $12
    ehb
    lw      $k1, FR_EPC($k0)
    mtc0    $k1, $14
    lw      $k1, FR_LO($k0)
    mtlo    $k1
    lw      $k1, FR_HI($k0)
    mthi    $k1
    lw      $1,  (FR_GPR + 1 * 4)($k0)
    lw      $2,  (FR_GPR + 2 * 4)($k0)
    lw      $3,  (FR_GPR + 3 * 4)($k0)
    lw      $4,  (FR_GPR + 4 * 4)($k0)
    lw      $5,  (FR_GPR + 5 * 4)($k0)
    lw      $6,  (FR_GPR + 6 * 4)($k0)
    lw      $7,  (FR_GPR + 7 * 4)($k0)
    lw      $8,  (FR_GPR + 8 * 4)($k0)
    lw      $9,  (FR_GPR + 9 * 4)($k0)
    lw      $10, (FR_GPR + 10 * 4)($k0)
    lw      $11, (FR_GPR + 11 * 4)($k0)
    lw      $12, (FR_GPR + 12 * 4)($k0)
    lw      $13, (FR_GPR + 13 * 4)($k0)
    lw      $14, (FR_GPR + 14 * 4)($k0)
    lw      $15, (FR_GPR + 15 * 4)($k0)
    lw      $16, (FR_GPR + 16 * 4)($k0)
    lw      $17, (FR_GPR + 17 * 4)($k0)
    lw      $18, (FR_GPR + 18 * 4)($k0)
    lw      $19, (FR_GPR + 19 * 4)($k0)
    lw      $20, (FR_GPR + 20 * 4)($k0)
    lw      $21, (FR_GPR + 21 * 4)($k0)
    lw      $22, (FR_GPR + 22 * 4)($k0)
    lw      $23, (FR_GPR + 23 * 4)($k0)
    lw      $24, (FR_GPR + 24 * 4)($k0)
    lw      $25, (FR_GPR + 25 * 4)($k0)
    lw      $28, (FR_GPR + 28 * 4)($k0)
    lw      $29, (FR_GPR + 29 * 4)($k0)
    lw      $30, (FR_GPR + 30 * 4)($k0)
    lw      $31, (FR_GPR + 31 * 4)($k0)
    move    $k1, $zero
    move    $k0, $zero
    eret

/* Where a started CPU enters cached kernel code: its stack is in g_secondary_sp */
.globl hal_secondary_start
hal_secondary_start:
    mtc0    $zero, $12
    mtc0    $zero, $13
    ehb
    lui     $sp, %hi(g_secondary_sp)
    lw      $sp, %lo(g_secondary_sp)($sp)
    lui     $t9, %hi(hal_secondary_main)
    addiu   $t9, $t9, %lo(hal_secondary_main)
    jr      $t9
     addiu  $sp, $sp, -16
