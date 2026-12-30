/* Shared MIPS64 exception vectors and user-mode trap entry/exit (KSEG0 & XKPHYS) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text, "ax"
.set noreorder
.set noat

/*
 * Fast software-managed TLB / XTLB refill handler for 64-bit XUSEG
 * window [0x0000001000000000, 0x0000001000400000).
 * Clobbers ONLY $k0 ($26) and $k1 ($27).
 */
.globl hal_xtlb_refill
hal_xtlb_refill:
    dmfc0   $k0, $8                 /* CP0_BadVAddr */
    ori     $k1, $zero, 0x10
    dsll32  $k1, $k1, 0             /* $k1 = 0x0000001000000000 */
    dsubu   $k0, $k0, $k1
    dsrl    $k1, $k0, 22            /* Must be < 4 MiB (1 << 22) */
    bne     $k1, $zero, hal_vec_general
    nop

    /* Chunk = g_cur_pt[offset >> 21]: each 4 KiB chunk maps 2 MiB; none loaded -> general vector */
    dsrl    $k1, $k0, 21
    dsll    $k1, $k1, 3
    dla     $k0, g_cur_pt
    daddu   $k1, $k1, $k0
    ld      $k1, 0($k1)
    beq     $k1, $zero, hal_vec_general
    nop

    /* Pair byte offset within the chunk = ((BadVAddr >> 13) & 0xff) * 16 */
    dmfc0   $k0, $8                 /* CP0_BadVAddr */
    dsrl    $k0, $k0, 13
    andi    $k0, $k0, 0xff
    dsll    $k0, $k0, 4
    daddu   $k0, $k0, $k1

    ld      $k1, 0($k0)             /* EntryLo0 (even 4 KiB page) */
    dmtc0   $k1, $2
    ld      $k1, 8($k0)             /* EntryLo1 (odd 4 KiB page) */
    dmtc0   $k1, $3
    nop
    nop
    tlbwr
    nop
    nop
    eret

/* Only enable IP7 while waiting. An interrupt may arrive before WAIT. */
.globl hal_wait_for_interrupt
hal_wait_for_interrupt:
    ori     $k0, $zero, 0x80a1      /* IM7 | KX | UX | IE */
    mtc0    $k0, $12
    nop
    nop
    .set push
    .set mips64
    wait
    .set pop
.Lidle_resume:
    ori     $k0, $zero, 0x00a0
    mtc0    $k0, $12
    nop
    nop
    jr      $ra
    nop

/*
 * General Exception vector (0xffffffff80000180):
 * Handles syscall, CP0_Compare timer interrupt (IP7), platform IRQs, and faults.
 *
 * TrapFrame layout (304 bytes, matches hal::TaskContext storage[320]):
 *   0..248 : gpr[0..31] (32 x 8 bytes = 256 bytes)
 *   256    : lo
 *   264    : hi
 *   272    : epc
 *   280    : status
 *   288    : cause
 *   296    : badvaddr
 */
.globl hal_vec_general
hal_vec_general:
    /* An idle IP7 must leave the outer user trap frame and kernel stack intact.
     * Resume past WAIT even when the interrupt beat us to it. */
    mfc0    $k0, $12
    andi    $k0, $k0, 0x18          /* KSU */
    bnez    $k0, .Lsave_frame
    nop
    mfc0    $k0, $13
    andi    $k0, $k0, 0x7c          /* ExcCode */
    bnez    $k0, .Lsave_frame
    nop
    ori     $k0, $zero, 0x00a2      /* KX | UX | EXL, IE masked */
    mtc0    $k0, $12
    dla     $k0, .Lidle_resume
    dmtc0   $k0, $14
    nop
    nop
    eret

.Lsave_frame:
    move    $k1, $sp                /* Save interrupted $sp */
    mfc0    $k0, $12
    andi    $k0, $k0, 0x18          /* KSU: switch to _trap_stack_top only on user traps */
    beqz    $k0, .Lkeep_ksp
    nop
    dla     $sp, _trap_stack_top
.Lkeep_ksp:
    daddiu  $sp, $sp, -320

    sd      $zero,   0($sp)
    sd      $1,      8($sp)
    sd      $2,     16($sp)
    sd      $3,     24($sp)
    sd      $4,     32($sp)
    sd      $5,     40($sp)
    sd      $6,     48($sp)
    sd      $7,     56($sp)
    sd      $8,     64($sp)
    sd      $9,     72($sp)
    sd      $10,    80($sp)
    sd      $11,    88($sp)
    sd      $12,    96($sp)
    sd      $13,   104($sp)
    sd      $14,   112($sp)
    sd      $15,   120($sp)
    sd      $16,   128($sp)
    sd      $17,   136($sp)
    sd      $18,   144($sp)
    sd      $19,   152($sp)
    sd      $20,   160($sp)
    sd      $21,   168($sp)
    sd      $22,   176($sp)
    sd      $23,   184($sp)
    sd      $24,   192($sp)
    sd      $25,   200($sp)
    sd      $zero, 208($sp)         /* k0 */
    sd      $zero, 216($sp)         /* k1 */
    sd      $28,   224($sp)
    sd      $k1,   232($sp)         /* saved $sp */
    sd      $30,   240($sp)
    sd      $31,   248($sp)

    mflo    $k0
    sd      $k0,   256($sp)
    mfhi    $k0
    sd      $k0,   264($sp)
    dmfc0   $k0, $14                /* CP0_EPC */
    sd      $k0,   272($sp)
    mfc0    $k0, $12                /* CP0_Status */
    sd      $k0,   280($sp)
    mfc0    $k0, $13                /* CP0_Cause */
    sd      $k0,   288($sp)
    dmfc0   $k0, $8                 /* CP0_BadVAddr */
    sd      $k0,   296($sp)

    /* Enter clean Kernel mode (KX=1, UX=1, EXL=0, IE=0, KSU=0). */
    ori     $k0, $zero, 0x00a0
    mtc0    $k0, $12
    nop
    nop

    move    $a0, $sp
    dla     $t9, hal_trap_handler
    jalr    $t9
    nop

    /* Fall through into context restore + eret. */
    move    $k0, $sp
    b       hal_restore_and_eret
    nop

/*
 * [[noreturn]] void hal_enter_user_mode_asm(const TrapFrame* frame)
 */
.globl hal_enter_user_mode_asm
hal_enter_user_mode_asm:
    move    $k0, $a0

hal_restore_and_eret:
    /* Set EXL=1 before modifying EPC/Status so interrupts stay masked until eret. */
    ld      $k1,   280($k0)         /* status */
    ori     $k1, $k1, 0x0002        /* Ensure EXL=1 for eret */
    mtc0    $k1, $12
    nop
    nop

    ld      $k1,   272($k0)         /* epc */
    dmtc0   $k1, $14
    ld      $k1,   256($k0)         /* lo */
    mtlo    $k1
    ld      $k1,   264($k0)         /* hi */
    mthi    $k1

    ld      $1,      8($k0)
    ld      $2,     16($k0)
    ld      $3,     24($k0)
    ld      $4,     32($k0)
    ld      $5,     40($k0)
    ld      $6,     48($k0)
    ld      $7,     56($k0)
    ld      $8,     64($k0)
    ld      $9,     72($k0)
    ld      $10,    80($k0)
    ld      $11,    88($k0)
    ld      $12,    96($k0)
    ld      $13,   104($k0)
    ld      $14,   112($k0)
    ld      $15,   120($k0)
    ld      $16,   128($k0)
    ld      $17,   136($k0)
    ld      $18,   144($k0)
    ld      $19,   152($k0)
    ld      $20,   160($k0)
    ld      $21,   168($k0)
    ld      $22,   176($k0)
    ld      $23,   184($k0)
    ld      $24,   192($k0)
    ld      $25,   200($k0)
    ld      $28,   224($k0)
    ld      $29,   232($k0)
    ld      $30,   240($k0)
    ld      $31,   248($k0)
    move    $k1, $zero
    move    $k0, $zero
    nop
    nop
    eret
