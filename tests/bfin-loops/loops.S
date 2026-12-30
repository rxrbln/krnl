// loops: kLoops pages that end with a loop and 0 to 3 NOPs, each with a page for what follows; amid: the same within a page;
// pages: kPages pages. All pages begin with a return.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

    .global _loops, _amid, _pages
    .section .text.loops, "ax", @progbits
    .macro counted
    LSETUP (1f, 2f) LC0 = P2;
1:  R0 += 5;
2:  P0 += 4;
    .endm
    .macro rest gap
    .rept \gap
    NOP;
    .endr
    R3 = P0;
    R0 = R0 ^ R3;
    RTS;
    .endm
    .p2align 12
_loops:
    .irp gap, 0, 1, 2, 3
    RTS;
    .p2align 11
    .skip 2048 - 8 - 2 * \gap
    counted
    rest \gap
    .p2align 12
    .endr
_amid:
    .irp gap, 0, 1, 2, 3
    .p2align 6
    counted
    rest \gap
    .endr
    .p2align 12
_pages:
    .rept 20
    RTS;
    .p2align 12
    .endr
