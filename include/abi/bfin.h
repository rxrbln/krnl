// Blackfin: what programs find in a page at a fixed address
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

// Atomic operations on the word at P0; the old value is returned in R0, R2 and CC are changed. Programs have no instruction
// for them, so an operation that is interrupted before its store starts again: it has 16 bytes, the store is in the first
// eight and RTS follows.
#define KRNL_BFIN_USER_PAGE        0x00400000
#define KRNL_BFIN_EXCHANGE         0x00400000 /* R1 the new value */
#define KRNL_BFIN_COMPARE_EXCHANGE 0x00400010 /* R1 expected, R2 the new value */
#define KRNL_BFIN_ADD              0x00400020 /* R1 the operand, as for the others */
#define KRNL_BFIN_AND              0x00400030
#define KRNL_BFIN_OR               0x00400040
#define KRNL_BFIN_XOR              0x00400050
#define KRNL_BFIN_CODE_END         0x00400060

// The registers of the chip's devices as drivers get them: a page for each device, which only the kernel can reach
#define KRNL_BFIN_DEVICES 0xF0000000

// B3 is the thread pointer: what the thread gave to kSetTls. Programs are compiled without it (-ffixed-B3).
