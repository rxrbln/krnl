/* Blackfin kernel entry: any memory, supervisor mode, interrupts in any state */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#include "bfin.h"

    .section .text.start, "ax"
    .global __start
__start:
    CLI R7;
    R7 = 0;
    LC0 = R7;
    LC1 = R7;
    L0 = R7;
    L1 = R7;
    L2 = R7;
    L3 = R7;
    SP.H = _bfin_stack_top;
    SP.L = _bfin_stack_top;
    FP = SP;

    /* .bss */
    P1.H = _bfin_bss_start;
    P1.L = _bfin_bss_start;
    P2.H = _bfin_bss_end;
    P2.L = _bfin_bss_end;
1:  CC = P1 < P2 (IU);
    IF !CC JUMP 2f;
    [P1++] = R7;
    JUMP 1b;
2:
    /* event vectors 2 (NMI), 3 (exceptions), 5 to 15; 4 is reserved */
    P0.H = 0xFFE0;
    P0.L = 0x2000;
    P1.H = _bfin_vectors;
    P1.L = _bfin_vectors;
    P2 = 14;
    P0 += 8;
    LSETUP (3f, 4f) LC0 = P2;
3:  R0 = [P1++];
4:  [P0++] = R0;
    SSYNC;

    /* the kernel runs at the lowest level, 15: leave the reset level (or the loader's) for it */
    R0 = BFIN_IMASK_KERNEL (Z);
    STI R0;
    RAISE 15;
    R0.H = 5f;
    R0.L = 5f;
    RETI = R0;
    RTI;
5:  JUMP 5b;

    .global _bfin_first
_bfin_first:
    CLI R0;
    [--SP] = RETI;              /* later interrupts depend on IMASK alone */
    SP += -12;
    P0.H = _hal_main;
    P0.L = _hal_main;
    CALL (P0);
6:  IDLE;
    JUMP 6b;
