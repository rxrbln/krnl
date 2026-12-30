/* SPARC64 Sun4u trap table and user-mode context switch */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.set USER_VIRT_SHIFT, 30           /* kUserVirtSize in hal.cc */
.set DIRECT_MAP_SHIFT, 43          /* kDirectBase = -1 << 43 in hal.cc */

.section .text.traptable, "ax"
.balign 32768
.global hal_trap_table
.global hal_enter_user_mode_asm

/*
 * SPARCv9 Trap Table (32 KiB aligned: TL=0 at +0x0000, TL>0 at +0x4000).
 * Each standard entry is 32 bytes (8 instructions); spill/fill entries are 128 bytes (32 instructions).
 *
 * TrapFrame64 layout (256 bytes, 16-byte aligned):
 *   0..56:   g1..g7 (g0=0 at 0, g1 at 8..g7 at 56)
 *   64..120: o0..o7 (o6=sp at 112, o7=ra at 120)
 *   128:     tpc
 *   136:     tnpc
 *   144:     tstate
 *   152:     y
 *   160:     tt (trap type)
 *   168:     sfar (faulting VA)
 */

.macro BAD_TRAP tt
    ba      %xcc, hal_trap_common
    mov     \tt, %g2
    .balign 32
.endm

.macro SPILL_64_KERN
    stx     %l0, [%sp + 2047 + 0]
    stx     %l1, [%sp + 2047 + 8]
    stx     %l2, [%sp + 2047 + 16]
    stx     %l3, [%sp + 2047 + 24]
    stx     %l4, [%sp + 2047 + 32]
    stx     %l5, [%sp + 2047 + 40]
    stx     %l6, [%sp + 2047 + 48]
    stx     %l7, [%sp + 2047 + 56]
    stx     %i0, [%sp + 2047 + 64]
    stx     %i1, [%sp + 2047 + 72]
    stx     %i2, [%sp + 2047 + 80]
    stx     %i3, [%sp + 2047 + 88]
    stx     %i4, [%sp + 2047 + 96]
    stx     %i5, [%sp + 2047 + 104]
    stx     %i6, [%sp + 2047 + 112]
    stx     %i7, [%sp + 2047 + 120]
    saved
    retry
    .balign 128
.endm

.macro SPILL_64_SAVE
    /* Keeps a user window in hal_user_windows; unlike the user stack this cannot fault. */
    sethi   %hi(hal_user_windows), %g1
    or      %g1, %lo(hal_user_windows), %g1
    ldx     [%g1], %g2
    mulx    %g2, 136, %g3
    add     %g3, %g1, %g3
    stx     %l0, [%g3 + 8]
    stx     %l1, [%g3 + 16]
    stx     %l2, [%g3 + 24]
    stx     %l3, [%g3 + 32]
    stx     %l4, [%g3 + 40]
    stx     %l5, [%g3 + 48]
    stx     %l6, [%g3 + 56]
    stx     %l7, [%g3 + 64]
    stx     %i0, [%g3 + 72]
    stx     %i1, [%g3 + 80]
    stx     %i2, [%g3 + 88]
    stx     %i3, [%g3 + 96]
    stx     %i4, [%g3 + 104]
    stx     %i5, [%g3 + 112]
    stx     %i6, [%g3 + 120]
    stx     %i7, [%g3 + 128]
    stx     %sp, [%g3 + 136]
    add     %g2, 1, %g2
    stx     %g2, [%g1]
    saved
    retry
    .balign 128
.endm

.macro FILL_64_KERN
    ldx     [%sp + 2047 + 0], %l0
    ldx     [%sp + 2047 + 8], %l1
    ldx     [%sp + 2047 + 16], %l2
    ldx     [%sp + 2047 + 24], %l3
    ldx     [%sp + 2047 + 32], %l4
    ldx     [%sp + 2047 + 40], %l5
    ldx     [%sp + 2047 + 48], %l6
    ldx     [%sp + 2047 + 56], %l7
    ldx     [%sp + 2047 + 64], %i0
    ldx     [%sp + 2047 + 72], %i1
    ldx     [%sp + 2047 + 80], %i2
    ldx     [%sp + 2047 + 88], %i3
    ldx     [%sp + 2047 + 96], %i4
    ldx     [%sp + 2047 + 104], %i5
    ldx     [%sp + 2047 + 112], %i6
    ldx     [%sp + 2047 + 120], %i7
    restored
    retry
    .balign 128
.endm

.macro SPILL_64_USER
    wr      %g0, 0x10, %asi
    stxa    %l0, [%sp + 2047 + 0] %asi
    stxa    %l1, [%sp + 2047 + 8] %asi
    stxa    %l2, [%sp + 2047 + 16] %asi
    stxa    %l3, [%sp + 2047 + 24] %asi
    stxa    %l4, [%sp + 2047 + 32] %asi
    stxa    %l5, [%sp + 2047 + 40] %asi
    stxa    %l6, [%sp + 2047 + 48] %asi
    stxa    %l7, [%sp + 2047 + 56] %asi
    stxa    %i0, [%sp + 2047 + 64] %asi
    stxa    %i1, [%sp + 2047 + 72] %asi
    stxa    %i2, [%sp + 2047 + 80] %asi
    stxa    %i3, [%sp + 2047 + 88] %asi
    stxa    %i4, [%sp + 2047 + 96] %asi
    stxa    %i5, [%sp + 2047 + 104] %asi
    stxa    %i6, [%sp + 2047 + 112] %asi
    stxa    %i7, [%sp + 2047 + 120] %asi
    saved
    retry
    .balign 128
.endm

.macro FILL_64_USER
    wr      %g0, 0x10, %asi
    ldxa    [%sp + 2047 + 0] %asi, %l0
    ldxa    [%sp + 2047 + 8] %asi, %l1
    ldxa    [%sp + 2047 + 16] %asi, %l2
    ldxa    [%sp + 2047 + 24] %asi, %l3
    ldxa    [%sp + 2047 + 32] %asi, %l4
    ldxa    [%sp + 2047 + 40] %asi, %l5
    ldxa    [%sp + 2047 + 48] %asi, %l6
    ldxa    [%sp + 2047 + 56] %asi, %l7
    ldxa    [%sp + 2047 + 64] %asi, %i0
    ldxa    [%sp + 2047 + 72] %asi, %i1
    ldxa    [%sp + 2047 + 80] %asi, %i2
    ldxa    [%sp + 2047 + 88] %asi, %i3
    ldxa    [%sp + 2047 + 96] %asi, %i4
    ldxa    [%sp + 2047 + 104] %asi, %i5
    ldxa    [%sp + 2047 + 112] %asi, %i6
    ldxa    [%sp + 2047 + 120] %asi, %i7
    restored
    retry
    .balign 128
.endm

.macro CLEAN_WINDOW
    rdpr    %cleanwin, %l0
    add     %l0, 1, %l0
    wrpr    %l0, 0, %cleanwin
    clr     %l0
    clr     %l1
    clr     %l2
    clr     %l3
    clr     %l4
    clr     %l5
    clr     %l6
    clr     %l7
    clr     %o0
    clr     %o1
    clr     %o2
    clr     %o3
    clr     %o4
    clr     %o5
    clr     %o6
    clr     %o7
    retry
    .balign 128
.endm

hal_trap_table:
    .org hal_trap_table + 0x008 * 32
    BAD_TRAP 0x08
    .org hal_trap_table + 0x010 * 32
    BAD_TRAP 0x10
    .org hal_trap_table + 0x011 * 32
    BAD_TRAP 0x11
    .org hal_trap_table + 0x020 * 32
    /* 0x020: fp_disabled — enable FPRS.FEF and retry */
    wr      %g0, 4, %fprs
    retry
    .org hal_trap_table + 0x021 * 32
    BAD_TRAP 0x21                   /* fp_exception_ieee_754 */
    BAD_TRAP 0x22                   /* fp_exception_other */
    BAD_TRAP 0x23                   /* tag_overflow */
    /* 0x024..0x027: clean_window (128 bytes) */
    CLEAN_WINDOW
    .org hal_trap_table + 0x028 * 32
    BAD_TRAP 0x28                   /* division_by_zero */
    .org hal_trap_table + 0x030 * 32
    BAD_TRAP 0x30
    .org hal_trap_table + 0x034 * 32
    BAD_TRAP 0x34
    BAD_TRAP 0x35                   /* LDDF_mem_address_not_aligned */
    BAD_TRAP 0x36                   /* STDF_mem_address_not_aligned */
    BAD_TRAP 0x37                   /* privileged_action */

    /* TL=0: 0x04E */
    .org hal_trap_table + 0x04E * 32
    /* 0x04E: interrupt_level_14 (%tick_cmpr timer) */
    ba      %xcc, hal_trap_common
    mov     0x4E, %g2

    .org hal_trap_table + 0x064 * 32
    /* 0x064: fast_instruction_access_MMU_miss */
    ba      %xcc, hal_immu_miss
    nop

    .org hal_trap_table + 0x068 * 32
    /* 0x068: fast_data_access_MMU_miss */
    ba      %xcc, hal_dmmu_miss
    nop

    .org hal_trap_table + 0x06C * 32
    /* 0x06C: fast_data_access_protection (COW / RO write fault) */
    ba      %xcc, hal_trap_common
    mov     0x6C, %g2

    .org hal_trap_table + 0x080 * 32
    /* 0x080 = spill_0_normal (WSTATE.NORMAL=0 -> kernel), 0x084 = spill_1_normal (WSTATE.NORMAL=1 -> user),
       0x088 = spill_2_normal (WSTATE.NORMAL=2 -> user window on kernel entry) */
    SPILL_64_KERN
    SPILL_64_USER
    SPILL_64_SAVE
    SPILL_64_KERN
    SPILL_64_KERN
    SPILL_64_KERN
    SPILL_64_KERN
    SPILL_64_KERN

    .org hal_trap_table + 0x0C0 * 32
    /* 0x0C0 = fill_0_normal (WSTATE.NORMAL=0 -> kernel), 0x0C4 = fill_1_normal (WSTATE.NORMAL=1 -> user) */
    FILL_64_KERN
    FILL_64_USER
    FILL_64_KERN
    FILL_64_KERN
    FILL_64_KERN
    FILL_64_KERN
    FILL_64_KERN
    FILL_64_KERN

    .org hal_trap_table + 0x100 * 32
    /* 0x100..0x17F: ta 0..127, among them the breakpoint 1 and the system call 0x6d (as on Linux) */
    .rept 128
    ba      %xcc, hal_trap_common
    rdpr    %tt, %g2
    .balign 32
    .endr

    /* TL>0 (offset +0x4000): handle nested IMMU/DMMU miss, clean_window & spill/fill */
    .org hal_trap_table + 0x4000 + 0x024 * 32
    CLEAN_WINDOW
    .org hal_trap_table + 0x4000 + 0x064 * 32
    ba      %xcc, hal_immu_miss
    nop

    .org hal_trap_table + 0x4000 + 0x068 * 32
    ba      %xcc, hal_dmmu_miss
    nop

    .org hal_trap_table + 0x4000 + 0x06C * 32
    ba      %xcc, hal_dmmu_fault
    mov     0x6C, %g2

    .org hal_trap_table + 0x4000 + 0x080 * 32
    SPILL_64_KERN
    SPILL_64_USER
    SPILL_64_SAVE
    SPILL_64_KERN
    SPILL_64_KERN
    SPILL_64_KERN
    SPILL_64_KERN
    SPILL_64_KERN

    .org hal_trap_table + 0x4000 + 0x0C0 * 32
    FILL_64_KERN
    FILL_64_USER
    FILL_64_KERN
    FILL_64_KERN
    FILL_64_KERN
    FILL_64_KERN
    FILL_64_KERN
    FILL_64_KERN

    .org hal_trap_table + 0x8000

/*
 * Fast UltraSPARC IMMU miss handler (uses alternate globals %g1..%g7, never touches window regs):
 *   ASI 0x50 [0x30] = IMMU Tag Access (VA[63:13] | Context[12:0])
 *   ASI 0x54 [0x00] = IMMU Data In (64-bit TTE)
 */
hal_immu_miss:
    mov     0x30, %g1
    ldxa    [%g1] 0x50, %g1         /* %g1 = tag_access */
    srlx    %g1, 13, %g3
    sllx    %g3, 13, %g3            /* %g3 = va_page (8 KiB aligned) */
    sub     %g1, %g3, %g2           /* %g2 = ctx (low 13 bits) */
    /* A user address with ctx != 0 always resolves through the loaded page table */
    brz     %g2, .Limmu_kern
    sethi   %hi(0x10000000), %g4
    sub     %g3, %g4, %g5
    srlx    %g5, 13, %g5
    srlx    %g5, USER_VIRT_SHIFT - 13, %g6
    brnz    %g6, .Limmu_kern
    nop
    /* Primary context == loaded address space: two levels of 512 entries, the root is in g_cur_tte */
    sethi   %hi(g_cur_tte), %g7
    or      %g7, %lo(g_cur_tte), %g7
    ldxa    [%g7] 0x14, %g7
    brz     %g7, .Limmu_fault
    srlx    %g5, 9, %g6
    sllx    %g6, 3, %g6
    ldxa    [%g7 + %g6] 0x14, %g7   /* physical address of the second level */
    brz     %g7, .Limmu_fault
    and     %g5, 511, %g6
    sllx    %g6, 3, %g6
    ldxa    [%g7 + %g6] 0x14, %g4   /* the page's TTE */
    brz     %g4, .Limmu_fault
    nop
    stxa    %g4, [%g0] 0x54
    retry

.Limmu_kern:
    rdpr    %tstate, %g4
    andcc   %g4, 0x400, %g0         /* TSTATE.PSTATE.PRIV (bit 10) */
    bz      %xcc, .Limmu_fault
    /* Only the kernel image runs at its identity address */
    sethi   %hi(_kernel_start), %g5
    or      %g5, %lo(_kernel_start), %g5
    cmp     %g3, %g5
    blu,pn  %xcc, .Limmu_fault
    sethi   %hi(_kernel_end), %g5
    or      %g5, %lo(_kernel_end), %g5
    cmp     %g3, %g5
    bgeu,pn %xcc, .Limmu_fault
    nop
    /* Kernel identity map: V(63) | PA | CV(5) | CP(4) | P(2) | W(1) | G(0) = 0x8000000000000037 */
    mov     1, %g4
    sllx    %g4, 63, %g4
    or      %g3, %g4, %g4
    or      %g4, 0x37, %g4
    stxa    %g4, [%g0] 0x54
    retry

.Limmu_fault:
    ba      %xcc, hal_trap_common
    mov     0x64, %g2

/*
 * Fast UltraSPARC DMMU miss handler:
 *   ASI 0x58 [0x30] = DMMU Tag Access
 *   ASI 0x5C [0x00] = DMMU Data In
 */
hal_dmmu_miss:
    mov     0x30, %g1
    ldxa    [%g1] 0x58, %g1
    srlx    %g1, 13, %g3
    sllx    %g3, 13, %g3
    sub     %g1, %g3, %g2
    /* A user address with ctx != 0 always resolves through the loaded page table (incl. SPILL/FILL!) */
    brz     %g2, .Ldmmu_kern
    sethi   %hi(0x10000000), %g4
    sub     %g3, %g4, %g5
    srlx    %g5, 13, %g5
    srlx    %g5, USER_VIRT_SHIFT - 13, %g6
    brnz    %g6, .Ldmmu_kern
    nop
    sethi   %hi(g_cur_tte), %g7
    or      %g7, %lo(g_cur_tte), %g7
    ldxa    [%g7] 0x14, %g7
    brz     %g7, .Ldmmu_fault
    srlx    %g5, 9, %g6
    sllx    %g6, 3, %g6
    ldxa    [%g7 + %g6] 0x14, %g7   /* physical address of the second level */
    brz     %g7, .Ldmmu_fault
    and     %g5, 511, %g6
    sllx    %g6, 3, %g6
    ldxa    [%g7 + %g6] 0x14, %g4   /* the page's TTE */
    brz     %g4, .Ldmmu_fault
    nop
    stxa    %g4, [%g0] 0x5C
    retry

.Ldmmu_kern:
    rdpr    %tstate, %g4
    andcc   %g4, 0x400, %g0         /* TSTATE.PSTATE.PRIV (bit 10) */
    bz      %xcc, .Ldmmu_fault
    mov     -1, %g5
    sllx    %g5, DIRECT_MAP_SHIFT, %g5
    cmp     %g3, %g5
    blu,pn  %xcc, 2f
    nop
    /* RAM at kDirectBase + PA up to g_direct_end, I/O space never */
    sub     %g3, %g5, %g3
    sethi   %hi(g_direct_end), %g7
    or      %g7, %lo(g_direct_end), %g7
    ldxa    [%g7] 0x14, %g7
    cmp     %g3, %g7
    bgeu,pn %xcc, .Ldmmu_fault
    nop
    ba,pt   %xcc, 3f
    nop
2:  /* The kernel image at its identity address */
    sethi   %hi(_kernel_start), %g5
    or      %g5, %lo(_kernel_start), %g5
    cmp     %g3, %g5
    blu,pn  %xcc, .Ldmmu_fault
    sethi   %hi(_kernel_end), %g5
    or      %g5, %lo(_kernel_end), %g5
    cmp     %g3, %g5
    bgeu,pn %xcc, .Ldmmu_fault
    nop
3:
    mov     1, %g4
    sllx    %g4, 63, %g4
    or      %g3, %g4, %g4
    or      %g4, 0x37, %g4
    stxa    %g4, [%g0] 0x5C
    retry

.Ldmmu_fault:
    mov     0x68, %g2
/* %g2 = tt. A fault in SPILL_64_USER or FILL_64_USER (TL=2) becomes one of the user's save or restore, in its window. */
hal_dmmu_fault:
    rdpr    %tl, %g1
    cmp     %g1, 2
    bne     %xcc, hal_trap_common
    nop
    wrpr    %g0, 1, %tl
    rdpr    %tstate, %g1
    and     %g1, 0x1F, %g1
    ba      %xcc, hal_trap_common
    wrpr    %g1, 0, %cwp

/*
 * Common trap handler (called at TL=1, PSTATE.AG=1 with %g2 = trap type).
 * Saves normal globals + %o0..%o7 + %tpc/%tnpc/%tstate onto _trap_stack_top,
 * drops to TL=0 so C++ hal_trap_handler can use register windows normally,
 * then restores and executes done (syscall) or retry (timer/fault).
 */
hal_trap_common:
    /* Save trap info in scratch alternate globals %g3..%g6 */
    mov     %g2, %g3                /* %g3 = tt */
    rdpr    %tpc, %g4
    rdpr    %tnpc, %g5
    rdpr    %tstate, %g6
    mov     0x30, %g7
    ldxa    [%g7] 0x58, %g7         /* %g7 = DMMU SFAR / tag_access */

    /* Switch to kernel trap stack in %g1 (use -640 if nested in the kernel, else -320) */
    sethi   %hi(_trap_stack_top), %g1
    or      %g1, %lo(_trap_stack_top), %g1
    andcc   %g6, 0x400, %g0         /* TSTATE.PSTATE.PRIV */
    bnz,a   %xcc, 1f
    sub     %g1, 640, %g1
    sub     %g1, 320, %g1
1:

    /* Store %tpc, %tnpc, %tstate, %y, tt, sfar at offsets 256..296 */
    stx     %g4, [%g1 + 256]
    stx     %g5, [%g1 + 264]
    stx     %g6, [%g1 + 272]
    rd      %y, %g4
    stx     %g4, [%g1 + 280]
    stx     %g3, [%g1 + 288]
    stx     %g7, [%g1 + 296]

    /* Store current window %o0..%o7 (64..120), %l0..%l7 (128..184), %i0..%i7 (192..248) */
    stx     %o0, [%g1 + 64]
    stx     %o1, [%g1 + 72]
    stx     %o2, [%g1 + 80]
    stx     %o3, [%g1 + 88]
    stx     %o4, [%g1 + 96]
    stx     %o5, [%g1 + 104]
    stx     %o6, [%g1 + 112]
    stx     %o7, [%g1 + 120]
    stx     %l0, [%g1 + 128]
    stx     %l1, [%g1 + 136]
    stx     %l2, [%g1 + 144]
    stx     %l3, [%g1 + 152]
    stx     %l4, [%g1 + 160]
    stx     %l5, [%g1 + 168]
    stx     %l6, [%g1 + 176]
    stx     %l7, [%g1 + 184]
    stx     %i0, [%g1 + 192]
    stx     %i1, [%g1 + 200]
    stx     %i2, [%g1 + 208]
    stx     %i3, [%g1 + 216]
    stx     %i4, [%g1 + 224]
    stx     %i5, [%g1 + 232]
    stx     %i6, [%g1 + 240]
    stx     %i7, [%g1 + 248]

    /* Switch from Alternate Globals (AG=1) to Normal Globals (AG=0) so we can save user %g1..%g7 */
    mov     %g1, %o0                /* pass frame ptr via %o0 across AG switch */
    wrpr    %g0, 0x14, %pstate      /* PRIV=1, PEF=1, AG=0, IE=0 */
    stx     %g1, [%o0 + 8]
    stx     %g2, [%o0 + 16]
    stx     %g3, [%o0 + 24]
    stx     %g4, [%o0 + 32]
    stx     %g5, [%o0 + 40]
    stx     %g6, [%o0 + 48]
    stx     %g7, [%o0 + 56]

    /* Drop to TL=0. The other windows of a user go to hal_user_windows, for hal_trap_handler to store. */
    wrpr    %g0, 0, %tl
    wrpr    %g0, 2, %wstate
    ldx     [%o0 + 272], %g1
    andcc   %g1, 0x400, %g0
    bnz     %xcc, 2f
    nop
    flushw
2:
    /* Now switch to WSTATE=0 (kernel spill/fill) before running C++ hal_trap_handler */
    wrpr    %g0, 0, %wstate

    /* Switch %sp to kernel trap stack below TrapFrame64 (biased by 2047 + 192-byte frame) */
    sub     %o0, 2047 + 192, %sp
    mov     %o0, %l0                /* preserve TrapFrame64 ptr across C++ call */
    call    hal_trap_handler
    nop

    /* Return from C++: %l0 = TrapFrame64* (possibly updated to a different task!). Flush kernel windows. */
    flushw
    mov     %l0, %o0
    /* Restore normal globals %g1..%g7 */
    ldx     [%o0 + 8],  %g1
    ldx     [%o0 + 16], %g2
    ldx     [%o0 + 24], %g3
    ldx     [%o0 + 32], %g4
    ldx     [%o0 + 40], %g5
    ldx     [%o0 + 48], %g6
    ldx     [%o0 + 56], %g7

    /* Enter TL=1 with AG=1 to load %tpc/%tnpc/%tstate and full current window safely */
    wrpr    %g0, 0x15, %pstate      /* PRIV=1, PEF=1, AG=1, IE=0 */
    mov     %o0, %g1
    wrpr    %g0, 1, %tl
    ldx     [%g1 + 256], %g4
    ldx     [%g1 + 264], %g5
    ldx     [%g1 + 272], %g6
    ldx     [%g1 + 280], %g7
    wrpr    %g4, 0, %tpc
    wrpr    %g5, 0, %tnpc
    wrpr    %g6, 0, %tstate
    wr      %g7, 0, %y

    /* Switch %cwp to match TSTATE.CWP so %o/%l/%i are restored into the exact window retry enters! */
    and     %g6, 0x1F, %g2
    wrpr    %g2, 0, %cwp
    wrpr    %g0, 6, %cansave
    wrpr    %g0, 0, %canrestore
    wrpr    %g0, 0, %otherwin
    wrpr    %g0, 0, %cleanwin       /* force clean_window trap so kernel register windows never leak */
    /* WSTATE.NORMAL=1 (ASI_AIUP spill/fill) for user mode, 0 when a kernel fault resumes */
    srlx    %g6, 10, %g3
    and     %g3, 1, %g3
    xor     %g3, 1, %g3
    wrpr    %g3, 0, %wstate

    ldx     [%g1 + 64],  %o0
    ldx     [%g1 + 72],  %o1
    ldx     [%g1 + 80],  %o2
    ldx     [%g1 + 88],  %o3
    ldx     [%g1 + 96],  %o4
    ldx     [%g1 + 104], %o5
    ldx     [%g1 + 112], %o6
    ldx     [%g1 + 120], %o7
    ldx     [%g1 + 128], %l0
    ldx     [%g1 + 136], %l1
    ldx     [%g1 + 144], %l2
    ldx     [%g1 + 152], %l3
    ldx     [%g1 + 160], %l4
    ldx     [%g1 + 168], %l5
    ldx     [%g1 + 176], %l6
    ldx     [%g1 + 184], %l7
    ldx     [%g1 + 192], %i0
    ldx     [%g1 + 200], %i1
    ldx     [%g1 + 208], %i2
    ldx     [%g1 + 216], %i3
    ldx     [%g1 + 224], %i4
    ldx     [%g1 + 232], %i5
    ldx     [%g1 + 240], %i6
    ldx     [%g1 + 248], %i7
    retry

/*
 * void hal_enter_user_mode_asm(uint64_t entry, uint64_t user_sp, uint64_t arg0)
 *   %o0 = entry, %o1 = user_sp (already biased by -2047), %o2 = arg0
 */
hal_enter_user_mode_asm:
    flushw
    wrpr    %g0, 0x15, %pstate      /* PRIV=1, PEF=1, AG=1, IE=0 */
    mov     %o0, %g4                /* save entry in AG %g4 */
    mov     %o1, %g5                /* save user_sp in AG %g5 */
    mov     %o2, %g6                /* save arg0 in AG %g6 */
    wrpr    %g0, 0, %cwp            /* switch to CWP=0 matching TSTATE.CWP=0! */
    wrpr    %g0, 6, %cansave
    wrpr    %g0, 0, %canrestore
    wrpr    %g0, 0, %otherwin
    wrpr    %g0, 0, %cleanwin       /* force clean_window trap so kernel register windows never leak */
    wrpr    %g0, 1, %wstate         /* user mode uses WSTATE.NORMAL=1 (ASI_AIUP spill/fill) */
    wrpr    %g0, 1, %tl
    wrpr    %g4, 0, %tpc
    add     %g4, 4, %g2
    wrpr    %g2, 0, %tnpc
    /* TSTATE: PSTATE = PEF(0x10) | IE(0x02) = 0x12 (PRIV=0 user mode!) << 8 = 0x1200, CWP=0 */
    set     0x1200, %g3
    wrpr    %g3, 0, %tstate
    mov     %g5, %sp
    mov     %g6, %o0
    clr     %o1
    clr     %o2
    clr     %o3
    clr     %o4
    clr     %o5
    clr     %o7
    clr     %l0; clr %l1; clr %l2; clr %l3
    clr     %l4; clr %l5; clr %l6; clr %l7
    clr     %i0; clr %i1; clr %i2; clr %i3
    clr     %i4; clr %i5; clr %i6; clr %i7
    wrpr    %g0, 0x14, %pstate      /* AG=0: scrub normal globals %g1..%g7 */
    clr     %g1; clr %g2; clr %g3; clr %g4
    clr     %g5; clr %g6; clr %g7
    wrpr    %g0, 0x15, %pstate      /* AG=1 */
    retry

.section .text
/* uint64_t hal_probe_load(uint64_t va): 1 after a load from va; a DTLB fault there resumes at hal_probe_fail (hal.cc) */
.global hal_probe_load
.global hal_probe_insn
.global hal_probe_fail
hal_probe_load:
hal_probe_insn:
    ldx     [%o0], %g0
    retl
    mov     1, %o0
hal_probe_fail:
    retl
    mov     0, %o0
