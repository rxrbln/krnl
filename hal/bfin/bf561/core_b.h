// Core B of the BF561 runs programs only: what core A, whose kernel works for both, and core_b.S tell each other
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

// Offsets in CoreB
#define CORE_B_COMMAND  0
#define CORE_B_HALT     4
#define CORE_B_RIGHTS   8
#define CORE_B_RAM_END  12
#define CORE_B_CYCLES   16
#define CORE_B_CODE_PAGE 24
#define CORE_B_CODE     28
#define CORE_B_WHY      32
#define CORE_B_ADDRESS  36
#define CORE_B_FRAME    64

#ifndef __ASSEMBLER__

#include "../common/bfin.h"

// Each part is written by one core, the frame by the one that the other one waits for
struct alignas(32) CoreB {
    uint32_t command; // a new value starts the program of the frame, an odd one with new rights or code
    uint32_t halt;    // the command to end
    uint32_t rights, ram_end;
    uint64_t cycles; // the time: both counters are one for the programs
    uint32_t code_page, code; // the descriptor for where the program goes on
    uint32_t why, address, unused_b[6]; // of core B: why the program has stopped (BFIN_EXCEPTION ...), DCPLB_FAULT_ADDR
    bfin::Frame frame;
};
static_assert(offsetof(CoreB, halt) == CORE_B_HALT && offsetof(CoreB, rights) == CORE_B_RIGHTS && offsetof(CoreB, ram_end) == CORE_B_RAM_END &&
              offsetof(CoreB, cycles) == CORE_B_CYCLES && offsetof(CoreB, code_page) == CORE_B_CODE_PAGE && offsetof(CoreB, code) == CORE_B_CODE);
static_assert(offsetof(CoreB, why) == CORE_B_WHY && offsetof(CoreB, address) == CORE_B_ADDRESS && offsetof(CoreB, frame) == CORE_B_FRAME);

extern "C" {
extern CoreB bfin_core_b;
extern char bfin_core_b_code[], bfin_core_b_end[], bfin_core_b_load[];
}

#endif
