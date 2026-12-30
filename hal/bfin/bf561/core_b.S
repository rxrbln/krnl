/* What runs on core B besides programs: it takes the frame of one from core A, serves the misses in its descriptors and gives the frame back
 * with the next exception or when core A asks for it. The code lies in the core's own memory from 0xFF600000, the data in its scratchpad. */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#include "../common/bfin.h"
#include "../common/frame.h"

#include "core_b.h"

#define KERNEL_CPLB (BFIN_CPLB_VALID | BFIN_CPLB_LOCK | BFIN_CPLB_DIRTY | BFIN_CPLB_SUPV_WRITE | BFIN_CPLB_4M)
#define CODE_CPLB   (BFIN_CPLB_VALID | BFIN_CPLB_LOCK | BFIN_CPLB_1M)

#define SCRATCH 0xFF70
#define LAST    BFIN_EVENT /* the last command: only core A's scratchpad holds an event */

.macro own_stack
    SP.H = SCRATCH;
    SP.L = 0x0FF0;
.endm

    .section .text.core_b, "ax"
    .align 8
    .global _bfin_core_b_code
_bfin_core_b_code:
    CLI R0;
    R7 = 0;
    LC0 = R7;
    LC1 = R7;
    P5.H = 0xFFE0;
    P5.L = 0x2000;              /* event vectors: NMI, exceptions, hardware errors, level 7 */
    R6.H = hwerror;
    R6.L = hwerror;
    [P5 + 8] = R6;
    [P5 + 20] = R6;
    R6.H = exception;
    R6.L = exception;
    [P5 + 12] = R6;
    R6.H = asked;
    R6.L = asked;
    [P5 + 28] = R6;

    /* fixed descriptors: the kernel's memory, whose tables may stay in the cache for as long as a program runs, and the core's own */
    P5.L = 0x0100;
    [P5] = R7;
    R6.H = (KERNEL_CPLB | BFIN_CPLB_CACHE | BFIN_CPLB_WRITE_THROUGH) >> 16;
    R6.L = (KERNEL_CPLB | BFIN_CPLB_CACHE | BFIN_CPLB_WRITE_THROUGH) & 0xFFFF;
    [P5 + 0x100] = R6;
    R6.H = KERNEL_CPLB >> 16;
    R6.L = KERNEL_CPLB & 0xFFFF;
    [P5 + 0x104] = R6;
    R6.H = 0xFF40;
    R6.L = 0;
    [P5 + 4] = R6;
    P5.L = 0x1100;
    R6.H = 0xFF60;
    [P5] = R6;
    R6.H = CODE_CPLB >> 16;
    R6.L = CODE_CPLB & 0xFFFF;
    [P5 + 0x100] = R6;
    [P5 + 0x104] = R7;
    CSYNC;

    P4.H = SCRATCH;
    P4.L = LAST;
    [P4] = R7;
    P4.L = BFIN_DATA_CPLB;
    P5.H = _bfin_cplb_words;
    P5.L = _bfin_cplb_words;
    P3 = 32;
1:  R6 = [P5++];
    [P4++] = R6;
    P3 += -1;
    CC = P3 == 0;
    IF !CC JUMP 1b;
    P5.H = 0xFFC0;              /* SICB: only the interrupt of core A, at level 7 */
    P5.L = 0x110C;
    [P5] = R7;
    [P5 + 0x34] = R7;           /* IAR7 */
    BITSET (R7, 30);
    [P5 + 4] = R7;
    SSYNC;
    own_stack
    CALL drop;
    R7 = 0xA0;
    STI R7;                     /* for the programs: here all of it waits, at the level where the last one stopped */

park:
    own_stack
    R7 = BFIN_SYSCFG;
    SYSCFG = R7;
    P5.H = 0xFFC0;
    P5.L = 0x1104;              /* SICB_SYSCR. ILAT stays as it is: without a handler that takes this interrupt there is no other one. */
1:  P4 = 16;
2:  P4 += -1;                   /* core A needs this bus, too */
    CC = P4 == 0;
    IF !CC JUMP 2b;
    R7 = W[P5] (Z);
    CC = BITTST (R7, 7);
    IF !CC JUMP 1b;
    CALL bell;
    CC = R5 == R6;
    IF CC JUMP park;            /* the request to stop was too late */
    [P4] = R6;
    CC = BITTST (R6, 0);
    IF CC JUMP 2f;
    CALL drop_data;
    JUMP 3f;
2:  CALL drop;
    P4.H = 0xFFE0;
    P4.L = 0x1100 + 4 * BFIN_CPLB_FIXED;
    R7 = [P5 + CORE_B_CODE_PAGE];
    NOP;                        /* anomaly 05000198: no device register right behind a slow load */
    [P4] = R7;
    R7 = [P5 + CORE_B_CODE];
    P4.L = 0x1200 + 4 * BFIN_CPLB_FIXED;
    [P4] = R7;
    CSYNC;
    P4.H = SCRATCH;
    P4.L = BFIN_NEXT_CODE;
    R7 = BFIN_CPLB_FIXED + 1;
    [P4] = R7;
3:  R7 = [P5 + CORE_B_HALT];
    CC = R7 == R6;
    R6 = BFIN_ASKED;
    IF !CC JUMP 4f;
    JUMP tell;                  /* the interrupts for the command and for its end were one */
4:  P4.H = SCRATCH;
    P4.L = 0;
    R7 = [P5 + CORE_B_RAM_END];
    [P4 + BFIN_RAM_END] = R7;
    R7 = [P5 + CORE_B_RIGHTS];
    [P4 + BFIN_RIGHTS] = R7;
    R7 = 0;                     /* the lower half must not run over between the two */
    CYCLES = R7;
    [P4 + BFIN_FIRST_AT] = R7;
    R7 = [P5 + CORE_B_CYCLES + 4];
    CYCLES2 = R7;
    R7 = [P5 + CORE_B_CYCLES];
    CYCLES = R7;
    P5.H = 0xFFE0;
    P5.L = 0x2108;              /* IPEND */
    R6 = [P5];
    SP.H = _bfin_core_b + CORE_B_FRAME + 4;
    SP.L = _bfin_core_b + CORE_B_FRAME + 4;
    SYSCFG = [SP++];
    R7 = [SP++];
    CC = BITTST (R6, 3);
    IF CC JUMP 5f;
    RETI = R7;
    restore_registers
    (R7:0, P5:0) = [SP++];
    own_stack
    RTI;
5:  RETX = R7;
    restore_registers
    (R7:0, P5:0) = [SP++];
    own_stack
    RTX;

/* Acknowledges the interrupt of core A: P5 its words, R6 the command, P4 and R5 the last one. R7 is lost. */
bell:
    P5.H = 0xFFC0;
    P5.L = 0x1104;              /* SICB_SYSCR */
    R7 = 0;
    BITSET (R7, 11);
    W[P5] = R7;
    SSYNC;
    P5.H = _bfin_core_b;
    P5.L = _bfin_core_b;
    FLUSHINV [P5];
    NOP;
    SSYNC;
    R6 = [P5];
    P4.H = SCRATCH;
    P4.L = LAST;
    R5 = [P4];
    RTS;

/* The data cache, as core A may have written: off and on, each with an SSYNC. After a CSYNC the lines stay, or the cache stays off.
 * R7 and P4 are lost. */
    .align 8
drop_data:
    P4.H = 0xFFE0;
    P4.L = 0x0004;              /* DMEM_CONTROL */
    R7 = 0x1002 (Z);
    SSYNC;
    [P4] = R7;
    SSYNC;
    R7 = BFIN_DMEM_CACHE (Z);
    [P4] = R7;
    SSYNC;
    RTS;

/* Both caches and all descriptors of programs. R7, P3 and P4 are lost. */
    .align 8
drop:
    P4.H = 0xFFE0;
    P4.L = 0x0000;
    R7 = 0;
    SSYNC;
    [P4 + 4] = R7;
    SSYNC;
    P3 = BFIN_CPLB_COUNT - BFIN_CPLB_FIXED;
    P4.L = 0x0200 + 4 * BFIN_CPLB_FIXED;
1:  [P4++] = R7;
    P3 += -1;
    CC = P3 == 0;
    IF !CC JUMP 1b;
    P4.L = 0x1004;
    [P4] = R7;                  /* IMEM_CONTROL */
    NOP;                        /* anomaly 05000244 */
    SSYNC;
    P3 = BFIN_CPLB_COUNT - BFIN_CPLB_FIXED;
    P4.L = 0x1200 + 4 * BFIN_CPLB_FIXED;
2:  [P4++] = R7;
    P3 += -1;
    CC = P3 == 0;
    IF !CC JUMP 2b;
    NOP;
    NOP;
    NOP;
    CSYNC;
    P4.L = 0x1004;
    R7 = 6;                     /* descriptors, cache */
    [P4] = R7;
    CSYNC;
    P4.L = 0x0004;
    R7 = BFIN_DMEM_CACHE (Z);
    [P4] = R7;
    SSYNC;
    P4.H = SCRATCH;
    P4.L = 0;
    R7 = BFIN_CPLB_FIXED;
    [P4 + BFIN_NEXT_DATA] = R7;
    [P4 + BFIN_NEXT_CODE] = R7;
    [P4 + BFIN_DATA_FIXED] = R7;
    [P4 + BFIN_CODE_FIXED] = R7;
    RTS;

#include "../common/miss.h"

/* The program stops: its registers go into the frame, which does not enable nesting as a push of RETI would */
.macro stop ret, why
    SP.H = _bfin_core_b + CORE_B_FRAME + 4 * BFIN_FRAME_WORDS;
    SP.L = _bfin_core_b + CORE_B_FRAME + 4 * BFIN_FRAME_WORDS;
    save_registers
    R7 = \ret;
    R6 = \why;
.endm

other:
    ASTAT = [SP++];
    (R7:4, P5:3) = [SP++];
    stop RETX, BFIN_EXCEPTION
    JUMP report;

hwerror:
    stop RETI, BFIN_HWERROR
    JUMP report;

asked:
    [--SP] = (R7:4, P5:3);
    [--SP] = ASTAT;
    [--SP] = RETS;
    CALL bell;
    R7 = [P5 + CORE_B_HALT];
    CC = R7 == R5;
    RETS = [SP++];
    IF CC JUMP 1f;
    ASTAT = [SP++];             /* that was the start, which park has seen, or for the one before */
    (R7:4, P5:3) = [SP++];
    RTI;
1:  ASTAT = [SP++];
    (R7:4, P5:3) = [SP++];
    stop RETI, BFIN_ASKED

report:
    [--SP] = R7;
    [--SP] = SYSCFG;
    R7 = SEQSTAT;
    [--SP] = R7;
    P5.H = 0xFFE0;
    P5.L = 0x000C;              /* DCPLB_FAULT_ADDR */
    R7 = [P5];
    P5.H = _bfin_core_b;
    P5.L = _bfin_core_b;
    [P5 + CORE_B_ADDRESS] = R7;
tell:
    [P5 + CORE_B_WHY] = R6;
    SSYNC;
    P5.H = 0xFFC0;
    P5.L = 0x1104;
    R7 = 0x40 (Z);              /* an interrupt for core A */
    W[P5] = R7;
    SSYNC;
    JUMP park;

    .align 4
    .global _bfin_core_b_end
_bfin_core_b_end:
