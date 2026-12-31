/* SPARC32 Sun4m (SPARCv8) trap table, window spill/fill, and user-mode entry */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * TrapFrame32 layout (96 bytes, 8-byte aligned):
 *   +0x00: g[0..7]  (32 bytes; g[0] unused, g[1..7] = %g1..%g7)
 *   +0x20: o[0..7]  (32 bytes; trapped %o0..%o7 == trap window %i0..%i7)
 *   +0x40: psr      (4 bytes)
 *   +0x44: pc       (4 bytes)
 *   +0x48: npc      (4 bytes)
 *   +0x4C: y        (4 bytes)
 *   +0x50: tt       (4 bytes)
 *   +0x54: sfsr     (4 bytes)
 *   +0x58: sfar     (4 bytes)
 *   +0x5C: pad      (4 bytes)
 */
.equ TF_SIZE, 96
.equ TF_G,    0x00
.equ TF_O,    0x20
.equ TF_PSR,  0x40
.equ TF_PC,   0x44
.equ TF_NPC,  0x48
.equ TF_Y,    0x4C
.equ TF_TT,   0x50
.equ TF_SFSR, 0x54
.equ TF_SFAR, 0x58

/*
 * Branches to \bad unless the 64-byte window save area at \sp is user accessible:
 * the SRMMU probe of its page(s) must find a PTE with user access (\mask, \want).
 */
.macro USER_WIN_PROBE sp, t1, t2, mask, want, bad
    andcc   \sp, 7, %g0
    bnz     \bad
    andn    \sp, 0xfff, \t1
    or      \t1, 0x400, \t1
    lda     [\t1] 0x03, \t2
    and     \t2, \mask, \t2
    cmp     \t2, \want
    bne     \bad
    and     \sp, 0xfff, \t1
    cmp     \t1, 0xfc0
    bleu    .Lprobe_ok\@
    add     \sp, 0x3c, \t1
    andn    \t1, 0xfff, \t1
    or      \t1, 0x400, \t1
    lda     [\t1] 0x03, \t2
    and     \t2, \mask, \t2
    cmp     \t2, \want
    bne     \bad
    nop
.Lprobe_ok\@:
.endm
/* PTE with ET=2 and ACC 1 or 3 (user RW), or ACC 0 to 3 (user readable) */
.equ PTE_W_MASK, 0x17
.equ PTE_W_WANT, 0x06
.equ PTE_R_MASK, 0x13
.equ PTE_R_WANT, 0x02

/* Each SPARCv8 trap table entry is 16 bytes (4 instructions). */
.macro TRAP_VEC tt
    rd      %psr, %l0
    ba      sparc32_common_trap
    mov     \tt, %l3
    nop
.endm

.macro TRAP_JUMP target
    rd      %psr, %l0
    ba      \target
    nop
    nop
.endm

.section .text.traptable, "ax"
.balign 4096
.global sparc32_trap_table
sparc32_trap_table:
    /* 0x00 - 0x0F */
    TRAP_VEC 0x00                       /* 0x00: Reset */
    TRAP_VEC 0x01                       /* 0x01: Instruction access exception */
    TRAP_VEC 0x02                       /* 0x02: Illegal instruction */
    TRAP_VEC 0x03                       /* 0x03: Privileged instruction */
    TRAP_VEC 0x04                       /* 0x04: FP disabled */
    TRAP_JUMP sparc32_win_overflow      /* 0x05: Window overflow */
    TRAP_JUMP sparc32_win_underflow     /* 0x06: Window underflow */
    TRAP_VEC 0x07                       /* 0x07: Mem address not aligned */
    TRAP_VEC 0x08                       /* 0x08: FP exception */
    TRAP_VEC 0x09                       /* 0x09: Data access exception */
    TRAP_VEC 0x0A                       /* 0x0A: Tag overflow */
    TRAP_VEC 0x0B                       /* 0x0B: Watchpoint */
    TRAP_VEC 0x0C
    TRAP_VEC 0x0D
    TRAP_VEC 0x0E
    TRAP_VEC 0x0F

    /* 0x10 - 0x1F: Hardware interrupts (IRL 1..15) */
    TRAP_VEC 0x10
    TRAP_VEC 0x11                       /* IRL 1 */
    TRAP_VEC 0x12                       /* IRL 2 */
    TRAP_VEC 0x13                       /* IRL 3 */
    TRAP_VEC 0x14                       /* IRL 4 */
    TRAP_VEC 0x15                       /* IRL 5 */
    TRAP_VEC 0x16                       /* IRL 6 */
    TRAP_VEC 0x17                       /* IRL 7 */
    TRAP_VEC 0x18                       /* IRL 8 */
    TRAP_VEC 0x19                       /* IRL 9 */
    TRAP_VEC 0x1A                       /* IRL 10: System timer */
    TRAP_VEC 0x1B                       /* IRL 11 */
    TRAP_VEC 0x1C                       /* IRL 12: Serial ZS0 */
    TRAP_VEC 0x1D                       /* IRL 13 */
    TRAP_VEC 0x1E                       /* IRL 14: CPU timer */
    TRAP_VEC 0x1F                       /* IRL 15: NMI */

    /* 0x20 - 0x7F */
    .set _v, 0x20
    .rept 0x60
        TRAP_VEC _v
        .set _v, _v + 1
    .endr

    /* 0x80 - 0xFF: Software traps (ta 0x00 .. ta 0x7F) */
    TRAP_VEC 0x80                       /* ta 0 */
    TRAP_VEC 0x81                       /* ta 1: debug breakpoint */
    TRAP_VEC 0x82                       /* ta 2 */
    TRAP_VEC 0x83                       /* ta 3: ST_FLUSH_WINDOWS */
    .set _v, 0x84
    .rept 0x6A
        TRAP_VEC _v                     /* 0xED, ta 0x6d: system call */
        .set _v, _v + 1
    .endr
    TRAP_JUMP sparc32_cas               /* ta 0x6e */
    TRAP_JUMP sparc32_cas_double        /* ta 0x6f */
    .set _v, 0xF0
    .rept 0x10
        TRAP_VEC _v
        .set _v, _v + 1
    .endr

.section .text

/*
 * Window Overflow (trap 0x05):
 * Entered with ET=0, CWP already decremented into the invalid window.
 * Save %g1 in %l7, rotate WIM right by 1 (mod 8), spill the window at CWP-1.
 * A user window whose stack the probe rejects goes to the common trap as tt 0x05,
 * which stashes it and retries the save after the C++ side resolved the page.
 */
sparc32_win_overflow:
    mov     %g1, %l7
    mov     %g2, %l6
    mov     %g3, %l5
    rd      %wim, %l3
    srl     %l3, 1, %l4
    sll     %l3, 7, %g1
    or      %l4, %g1, %g1
    and     %g1, 0xFF, %g1
    andcc   %l0, 0x40, %g0
    save
    bnz     2f
    nop
    USER_WIN_PROBE %sp, %g2, %g3, PTE_W_MASK, PTE_W_WANT, .Lwof_bad
2:
    wr      %g1, %g0, %wim
    nop; nop; nop
    st      %l0, [%sp + 0x00]
    st      %l1, [%sp + 0x04]
    st      %l2, [%sp + 0x08]
    st      %l3, [%sp + 0x0C]
    st      %l4, [%sp + 0x10]
    st      %l5, [%sp + 0x14]
    st      %l6, [%sp + 0x18]
    st      %l7, [%sp + 0x1C]
    st      %i0, [%sp + 0x20]
    st      %i1, [%sp + 0x24]
    st      %i2, [%sp + 0x28]
    st      %i3, [%sp + 0x2C]
    st      %i4, [%sp + 0x30]
    st      %i5, [%sp + 0x34]
    st      %i6, [%sp + 0x38]
    st      %i7, [%sp + 0x3C]
    restore
    mov     %l7, %g1
    mov     %l6, %g2
    mov     %l5, %g3
    wr      %l0, %g0, %psr
    nop; nop; nop
    jmpl    %l1, %g0
    rett    %l2
.Lwof_bad:
    sethi   %hi(g_sparc32_win_fault_va), %g2
    st      %sp, [%g2 + %lo(g_sparc32_win_fault_va)]
    /* the trap window is the invalid one: RESTORE into it would trap */
    wr      %g0, %g0, %wim
    nop; nop; nop
    restore
    wr      %l3, %g0, %wim
    nop; nop; nop
    mov     %l7, %g1
    mov     %l6, %g2
    mov     %l5, %g3
    ba      sparc32_common_trap
    mov     0x05, %l3

/*
 * Window Underflow (trap 0x06):
 * Rotate WIM left by 1 (mod 8), restore twice into target window, reload 16 regs.
 * A user window whose stack the probe rejects goes to the common trap as tt 0x06.
 */
sparc32_win_underflow:
    rd      %wim, %l6
    sll     %l6, 1, %l4
    srl     %l6, 7, %l5
    or      %l4, %l5, %l3
    and     %l3, 0xFF, %l3
    wr      %l3, %g0, %wim
    nop; nop; nop
    andcc   %l0, 0x40, %g0
    restore
    restore
    bnz     2f
    nop
    /* the target window's registers are free until they are loaded */
    USER_WIN_PROBE %sp, %l0, %l1, PTE_R_MASK, PTE_R_WANT, .Lwuf_bad
2:
    ld      [%sp + 0x00], %l0
    ld      [%sp + 0x04], %l1
    ld      [%sp + 0x08], %l2
    ld      [%sp + 0x0C], %l3
    ld      [%sp + 0x10], %l4
    ld      [%sp + 0x14], %l5
    ld      [%sp + 0x18], %l6
    ld      [%sp + 0x1C], %l7
    ld      [%sp + 0x20], %i0
    ld      [%sp + 0x24], %i1
    ld      [%sp + 0x28], %i2
    ld      [%sp + 0x2C], %i3
    ld      [%sp + 0x30], %i4
    ld      [%sp + 0x34], %i5
    ld      [%sp + 0x38], %i6
    ld      [%sp + 0x3C], %i7
    save
    save
    wr      %l0, %g0, %psr
    nop; nop; nop
    jmpl    %l1, %g0
    rett    %l2
.Lwuf_bad:
    sethi   %hi(g_sparc32_win_fault_va), %l0
    st      %sp, [%l0 + %lo(g_sparc32_win_fault_va)]
    save
    save
    wr      %l6, %g0, %wim
    nop; nop; nop
    ba      sparc32_common_trap
    mov     0x06, %l3

/*
 * Compare and exchange for user programs (ta 0x6e), whole as traps stay off: %i0 address, %i1 expected, %i2 new, the old value
 * goes to %i0. Doubleword (ta 0x6f): %i2:%i3 expected, %i4:%i5 new, the old value to %i0:%i1. A page that cannot be written goes
 * to the common trap as tt 0xEE, then the trap instruction runs again.
 */
.macro CAS_PROBE align
    andcc   %i0, \align, %g0
    bnz     .Lcas_bad
    andn    %i0, 0xfff, %l4
    or      %l4, 0x400, %l4
    lda     [%l4] 0x03, %l4
    and     %l4, PTE_W_MASK, %l4
    cmp     %l4, PTE_W_WANT
    bne     .Lcas_bad
    nop
.endm
sparc32_cas:
    CAS_PROBE 3
    ld      [%i0], %l4
    cmp     %l4, %i1
    be,a    1f
    st      %i2, [%i0]
1:
    ba      .Lcas_done
    mov     %l4, %i0
sparc32_cas_double:
    CAS_PROBE 7
    ldd     [%i0], %l4
    cmp     %l4, %i2
    bne     1f
    cmp     %l5, %i3
    be,a    1f
    std     %i4, [%i0]
1:
    mov     %l4, %i0
    mov     %l5, %i1
.Lcas_done:
    wr      %l0, %g0, %psr
    nop; nop; nop
    jmpl    %l2, %g0
    rett    %l2 + 4
.Lcas_bad:
    sethi   %hi(g_sparc32_win_fault_va), %l4
    st      %i0, [%l4 + %lo(g_sparc32_win_fault_va)]
    ba      sparc32_common_trap
    mov     0xEE, %l3

/*
 * Common trap handler:
 * On entry: ET=0, %l0 = %psr, %l1 = PC, %l2 = nPC, %l3 = tt.
 */
sparc32_common_trap:
    /* Check PS (bit 6 of %psr): 0 = from user, 1 = from kernel. */
    andcc   %l0, 0x40, %g0
    bnz     1f
    nop
    /*
     * From user: frame on the kernel trap stack. %sp is set once the user windows are
     * spilled: in the invalid trap window the outs are the ins of the oldest user window.
     */
    sethi   %hi(_trap_stack_top), %l4
    or      %l4, %lo(_trap_stack_top), %l4
    ba      2f
    sub     %l4, TF_SIZE, %l4
1:
    /* From kernel: an invalid trap window first spills the kernel window below it, as overflow does. */
    rd      %wim, %l4
    and     %l0, 0x07, %l5
    srl     %l4, %l5, %l5
    andcc   %l5, 1, %g0
    bz      11f
    srl     %l4, 1, %l5
    sll     %l4, 7, %l6
    or      %l5, %l6, %l5
    and     %l5, 0xFF, %l5
    save
    st      %l0, [%sp + 0x00]
    st      %l1, [%sp + 0x04]
    st      %l2, [%sp + 0x08]
    st      %l3, [%sp + 0x0C]
    st      %l4, [%sp + 0x10]
    st      %l5, [%sp + 0x14]
    st      %l6, [%sp + 0x18]
    st      %l7, [%sp + 0x1C]
    st      %i0, [%sp + 0x20]
    st      %i1, [%sp + 0x24]
    st      %i2, [%sp + 0x28]
    st      %i3, [%sp + 0x2C]
    st      %i4, [%sp + 0x30]
    st      %i5, [%sp + 0x34]
    st      %i6, [%sp + 0x38]
    st      %i7, [%sp + 0x3C]
    restore
    wr      %l5, %g0, %wim
    nop; nop; nop
11:
    /* allocate frame below trapped %sp (%i6) */
    sub     %i6, TF_SIZE + 96, %sp
    add     %sp, 96, %l4
2:
    /* Save globals, trapped %o0..%o7 (%i0..%i7), PSR, PC, nPC, Y, TT into [%l4]. */
    st      %g0, [%l4 + TF_G + 0x00]
    st      %g1, [%l4 + TF_G + 0x04]
    st      %g2, [%l4 + TF_G + 0x08]
    st      %g3, [%l4 + TF_G + 0x0C]
    st      %g4, [%l4 + TF_G + 0x10]
    st      %g5, [%l4 + TF_G + 0x14]
    st      %g6, [%l4 + TF_G + 0x18]
    st      %g7, [%l4 + TF_G + 0x1C]

    st      %i0, [%l4 + TF_O + 0x00]
    st      %i1, [%l4 + TF_O + 0x04]
    st      %i2, [%l4 + TF_O + 0x08]
    st      %i3, [%l4 + TF_O + 0x0C]
    st      %i4, [%l4 + TF_O + 0x10]
    st      %i5, [%l4 + TF_O + 0x14]
    st      %i6, [%l4 + TF_O + 0x18]
    st      %i7, [%l4 + TF_O + 0x1C]

    st      %l0, [%l4 + TF_PSR]
    st      %l1, [%l4 + TF_PC]
    st      %l2, [%l4 + TF_NPC]
    rd      %y, %l5
    st      %l5, [%l4 + TF_Y]
    st      %l3, [%l4 + TF_TT]

    /* Read SRMMU SFSR (ASI 0x04, 0x300) and SFAR (ASI 0x04, 0x400) for fault traps. */
    cmp     %l3, 0x01
    be      3f
    cmp     %l3, 0x09
    bne     4f
    nop
3:
    mov     0x300, %g1
    lda     [%g1] 0x04, %g2             /* SFSR */
    mov     0x400, %g1
    lda     [%g1] 0x04, %g3             /* SFAR */
    st      %g2, [%l4 + TF_SFSR]
    ba      5f
    st      %g3, [%l4 + TF_SFAR]
4:
    /* tt 0x05/0x06 from the window handlers, 0xEE from the compare and exchange: the user address they could not reach */
    st      %g0, [%l4 + TF_SFSR]
    cmp     %l3, 0x05
    be      41f
    cmp     %l3, 0x06
    be      41f
    cmp     %l3, 0xEE
    bne     5f
    st      %g0, [%l4 + TF_SFAR]
41:
    sethi   %hi(g_sparc32_win_fault_va), %g1
    ld      [%g1 + %lo(g_sparc32_win_fault_va)], %g2
    st      %g2, [%l4 + TF_SFAR]
5:
    /*
     * If trapped from user mode, spill ALL valid user register windows to their
     * user stacks right now while the user SRMMU context is still active!
     * Then set WIM = 1 << ((trap_cwp + 1) & 7) so kernel code has 7 free windows
     * and zero user windows remain in the register file.
     */
    andcc   %l0, 0x40, %g0
    bnz     6f
    nop

    /* Spill user windows using %g1=old_wim, %g2=steps, %g3..%g6=tmp, %g7=stash (all saved in TrapFrame). */
    rd      %wim, %g1
    mov     0, %g2
    sethi   %hi(g_sparc32_win_stash), %g7
    or      %g7, %lo(g_sparc32_win_stash), %g7
    st      %g0, [%g7]
    wr      %g0, %g0, %wim
    nop; nop; nop
.Lspill_user:
    restore
    add     %g2, 1, %g2
    rd      %psr, %g3
    and     %g3, 0x07, %g3
    mov     1, %g4
    sll     %g4, %g3, %g4
    andcc   %g1, %g4, %g0
    bnz     .Lspill_done
    nop
    /* Spill this user window to [%sp], or stash it when its stack is not mapped writable. */
    USER_WIN_PROBE %sp, %g3, %g4, PTE_W_MASK, PTE_W_WANT, .Lspill_stash
    st      %l0, [%sp + 0x00]
    st      %l1, [%sp + 0x04]
    st      %l2, [%sp + 0x08]
    st      %l3, [%sp + 0x0C]
    st      %l4, [%sp + 0x10]
    st      %l5, [%sp + 0x14]
    st      %l6, [%sp + 0x18]
    st      %l7, [%sp + 0x1C]
    st      %i0, [%sp + 0x20]
    st      %i1, [%sp + 0x24]
    st      %i2, [%sp + 0x28]
    st      %i3, [%sp + 0x2C]
    st      %i4, [%sp + 0x30]
    st      %i5, [%sp + 0x34]
    st      %i6, [%sp + 0x38]
    st      %i7, [%sp + 0x3C]
    ba      .Lspill_user
    nop
.Lspill_stash:
    /* entry n at 4 + n * 68: %sp, %l0..%l7, %i0..%i7 */
    ld      [%g7], %g3
    add     %g3, 1, %g4
    st      %g4, [%g7]
    sll     %g3, 6, %g4
    sll     %g3, 2, %g5
    add     %g4, %g5, %g4
    add     %g4, %g7, %g4
    st      %sp, [%g4 + 0x04]
    st      %l0, [%g4 + 0x08]
    st      %l1, [%g4 + 0x0C]
    st      %l2, [%g4 + 0x10]
    st      %l3, [%g4 + 0x14]
    st      %l4, [%g4 + 0x18]
    st      %l5, [%g4 + 0x1C]
    st      %l6, [%g4 + 0x20]
    st      %l7, [%g4 + 0x24]
    st      %i0, [%g4 + 0x28]
    st      %i1, [%g4 + 0x2C]
    st      %i2, [%g4 + 0x30]
    st      %i3, [%g4 + 0x34]
    st      %i4, [%g4 + 0x38]
    st      %i5, [%g4 + 0x3C]
    st      %i6, [%g4 + 0x40]
    st      %i7, [%g4 + 0x44]
    ba      .Lspill_user
    nop
.Lspill_done:
    /* Walk back %g2 windows via `save` to return to the trap window. */
    subcc   %g2, 1, %g2
    save
    bnz     .Lspill_done
    nop
    /* Set WIM = 1 << ((trap_cwp + 1) & 7). */
    and     %l0, 0x07, %g1
    add     %g1, 1, %g1
    and     %g1, 0x07, %g1
    mov     1, %g2
    sll     %g2, %g1, %g2
    wr      %g2, %g0, %wim
    nop; nop; nop
    sub     %l4, 96, %sp

6:
    /* Re-enable traps (ET=1) with PIL=15 so nested window traps work in C++. PIL first: with one
     * WRPSR an interrupt may still come at the old level (SPARC V8 manual, B.29). */
    rd      %psr, %g1
    or      %g1, 0x0F00, %g1            /* PIL=15 */
    wr      %g1, %g0, %psr
    nop; nop; nop
    wr      %g1, 0x20, %psr             /* ET=1 (WRPSR exclusive-ors) */
    nop; nop; nop

    /* Call C++ dispatcher: hal_trap_dispatch(TrapFrame32* frame). */
    call    hal_trap_dispatch
    mov     %l4, %o0

    /* Disable traps (ET=0) for return sequence. */
    rd      %psr, %g1
    andn    %g1, 0x20, %g1
    wr      %g1, %g0, %psr
    nop; nop; nop

    /* Reload trapped window's %o0..%o7 (%i0..%i7), PC, nPC, Y, PSR. */
    ld      [%l4 + TF_O + 0x00], %i0
    ld      [%l4 + TF_O + 0x04], %i1
    ld      [%l4 + TF_O + 0x08], %i2
    ld      [%l4 + TF_O + 0x0C], %i3
    ld      [%l4 + TF_O + 0x10], %i4
    ld      [%l4 + TF_O + 0x14], %i5
    ld      [%l4 + TF_O + 0x18], %i6
    ld      [%l4 + TF_O + 0x1C], %i7

    ld      [%l4 + TF_PC], %l1
    ld      [%l4 + TF_NPC], %l2
    ld      [%l4 + TF_Y], %l5
    wr      %l5, %g0, %y
    ld      [%l4 + TF_PSR], %l0

    /* Patch %l0 with current CWP and ET=0, S=1. */
    rd      %psr, %g1
    and     %g1, 0x07, %g1              /* current CWP */
    andn    %l0, 0x3F, %l0              /* clear old CWP + ET */
    or      %l0, %g1, %l0
    or      %l0, 0x80, %l0              /* ensure S=1 before rett */

    /* If returning to user (PS==0), fill target user window (CWP+1) from [%i6] and set WIM=1<<((CWP+2)&7). */
    andcc   %l0, 0x40, %g0
    bnz     7f
    nop

    /* Set WIM = 1 << ((CWP + 2) & 7) so window CWP+1 is valid. */
    add     %g1, 2, %g2
    and     %g2, 0x07, %g2
    mov     1, %g3
    sll     %g3, %g2, %g3
    wr      %g3, %g0, %wim
    nop; nop; nop
    ba      8f
    nop

7:
    /* Returning to kernel (PS==1): if target window (CWP+1) was spilled into WIM, rotate WIM left and reload it. */
    add     %g1, 1, %g2
    and     %g2, 0x07, %g2
    mov     1, %g3
    sll     %g3, %g2, %g3
    rd      %wim, %g2
    andcc   %g2, %g3, %g0
    bz      9f
    nop
    sll     %g2, 1, %g3
    srl     %g2, 7, %g2
    or      %g2, %g3, %g2
    and     %g2, 0xFF, %g2
    wr      %g2, %g0, %wim
    nop; nop; nop
    restore
    ba      .Lret_win_load
    nop

8:
    restore
    USER_WIN_PROBE %sp, %g1, %g2, PTE_R_MASK, PTE_R_WANT, .Lret_win_bad
.Lret_win_load:
    ld      [%sp + 0x00], %l0
    ld      [%sp + 0x04], %l1
    ld      [%sp + 0x08], %l2
    ld      [%sp + 0x0C], %l3
    ld      [%sp + 0x10], %l4
    ld      [%sp + 0x14], %l5
    ld      [%sp + 0x18], %l6
    ld      [%sp + 0x1C], %l7
    ld      [%sp + 0x20], %i0
    ld      [%sp + 0x24], %i1
    ld      [%sp + 0x28], %i2
    ld      [%sp + 0x2C], %i3
    ld      [%sp + 0x30], %i4
    ld      [%sp + 0x34], %i5
    ld      [%sp + 0x38], %i6
    ld      [%sp + 0x3C], %i7
    ba      .Lret_win_done
    nop
.Lret_win_bad:
    clr     %l0; clr %l1; clr %l2; clr %l3
    clr     %l4; clr %l5; clr %l6; clr %l7
    clr     %i0; clr %i1; clr %i2; clr %i3
    clr     %i4; clr %i5; clr %i6; clr %i7
.Lret_win_done:
    save
9:
    /* Restore globals %g1..%g7 last (after using %g1..%g3). */
    ld      [%l4 + TF_G + 0x04], %g1
    ld      [%l4 + TF_G + 0x08], %g2
    ld      [%l4 + TF_G + 0x0C], %g3
    ld      [%l4 + TF_G + 0x10], %g4
    ld      [%l4 + TF_G + 0x14], %g5
    ld      [%l4 + TF_G + 0x18], %g6
    ld      [%l4 + TF_G + 0x1C], %g7

    wr      %l0, %g0, %psr
    nop; nop; nop
    jmpl    %l1, %g0
    rett    %l2

/*
 * [[noreturn]] void hal_enter_user_mode_asm(const TrapFrame32* frame);
 * Enters user mode directly from a TrapFrame32 (used for initial task start).
 */
.global hal_enter_user_mode_asm
hal_enter_user_mode_asm:
    /* Disable traps (ET=0) and reset CWP=0, S=1, PS=0, PIL=0, EF=1. */
    mov     %o0, %g4                    /* frame pointer in %g4 */
    rd      %psr, %g1
    sethi   %hi(0xFF000000), %g2
    and     %g1, %g2, %g1
    sethi   %hi(0x00001080), %g2        /* EF=1, S=1, PS=0, ET=0, PIL=0, CWP=0 */
    or      %g2, %lo(0x00001080), %g2
    or      %g1, %g2, %g1
    wr      %g1, %g0, %psr
    nop; nop; nop

    /* WIM = 1 << 2 (window 1 is user window, window 2 is invalid). */
    mov     4, %g2
    wr      %g2, %g0, %wim
    nop; nop; nop

    ld      [%g4 + TF_O + 0x00], %i0
    ld      [%g4 + TF_O + 0x04], %i1
    ld      [%g4 + TF_O + 0x08], %i2
    ld      [%g4 + TF_O + 0x0C], %i3
    ld      [%g4 + TF_O + 0x10], %i4
    ld      [%g4 + TF_O + 0x14], %i5
    ld      [%g4 + TF_O + 0x18], %i6
    ld      [%g4 + TF_O + 0x1C], %i7

    ld      [%g4 + TF_PC], %l1
    ld      [%g4 + TF_NPC], %l2
    ld      [%g4 + TF_Y], %l5
    wr      %l5, %g0, %y

    /* Load user window (window 1) from [user_sp] only if probe proves user-readable & aligned. */
    restore
    USER_WIN_PROBE %sp, %g1, %g2, PTE_R_MASK, PTE_R_WANT, .Lenter_win_bad
    ld      [%sp + 0x00], %l0
    ld      [%sp + 0x04], %l1
    ld      [%sp + 0x08], %l2
    ld      [%sp + 0x0C], %l3
    ld      [%sp + 0x10], %l4
    ld      [%sp + 0x14], %l5
    ld      [%sp + 0x18], %l6
    ld      [%sp + 0x1C], %l7
    ld      [%sp + 0x20], %i0
    ld      [%sp + 0x24], %i1
    ld      [%sp + 0x28], %i2
    ld      [%sp + 0x2C], %i3
    ld      [%sp + 0x30], %i4
    ld      [%sp + 0x34], %i5
    ld      [%sp + 0x38], %i6
    ld      [%sp + 0x3C], %i7
    ba      .Lenter_win_done
    nop
.Lenter_win_bad:
    clr     %l0; clr %l1; clr %l2; clr %l3
    clr     %l4; clr %l5; clr %l6; clr %l7
    clr     %i0; clr %i1; clr %i2; clr %i3
    clr     %i4; clr %i5; clr %i6; clr %i7
.Lenter_win_done:
    save

    ld      [%g4 + TF_G + 0x04], %g1
    ld      [%g4 + TF_G + 0x08], %g2
    ld      [%g4 + TF_G + 0x0C], %g3
    ld      [%g4 + TF_G + 0x14], %g5
    ld      [%g4 + TF_G + 0x18], %g6
    ld      [%g4 + TF_G + 0x1C], %g7
    ld      [%g4 + TF_G + 0x10], %g4    /* restore %g4 last */

    jmpl    %l1, %g0
    rett    %l2
