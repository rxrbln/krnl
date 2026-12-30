/* Exceptions of a core up to the misses in its descriptors, which it serves by the rights of the program's pages. SCRATCH is the upper
 * half of the core's scratchpad with their variables (bfin.h); at "other" all registers are as they were. */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

/* R5 an address: R6 becomes the word of TABLE for the program's rights there; to "other" if it is not in the programs' memory */
.macro rights table
    P4.H = SCRATCH;
    P4.L = 0;
    R6 = [P4 + BFIN_RAM_END];
    CC = R5 < R6 (IU);
    IF !CC JUMP other;
    R6 = R5 >> 22;
    CC = R6 == 0;               /* the kernel's: its descriptor is fixed */
    IF CC JUMP other;
    P4 = [P4 + BFIN_RIGHTS];
    R6 = R5 >> 25;
    P3 = R6;
    P4 = P4 + (P3 << 2);
    P4 = [P4];
    R6 = 0;
    CC = P4 == 0;
    IF CC JUMP 1f;
    R6 = R5 << 7;
    R6 >>= 22;
    P3 = R6;
    P4 = P4 + (P3 << 2);
    R6 = [P4];
    R7 = R5 << 17;
    R7 >>= 29;
    R7 <<= 2;
    R6 >>= R7;
    R7 = 15;
    R6 = R6 & R7;
1:  P4.H = SCRATCH;
    P4.L = \table;
    P3 = R6;
    P4 = P4 + (P3 << 2);
    R6 = [P4];
.endm

/* The page of R5 gets the next descriptor with the data R6; P5 the unit's registers, `fixed` the word with the number of those that stay */
.macro describe next fixed
    P4.H = SCRATCH;
    P4.L = \next;
    R7 = [P4];
    P3 = R7;
    R7 += 1;
    BITCLR (R7, 4);
    CC = R7 == 0;
    R4 = [P4 + (\fixed - \next)];
    IF CC R7 = R4;
    [P4] = R7;
    P5 = P5 + (P3 << 2);
    R7 = 0;
    [P5 + 0x200] = R7;
    CSYNC;
    R5 >>= 12;
    R5 <<= 12;
    [P5 + 0x100] = R5;
    [P5 + 0x200] = R6;
    CSYNC;
.endm

exception:
    [--SP] = (R7:4, P5:3);
    [--SP] = ASTAT;
    CC = R7 == R7;              /* anomaly 05000315: a killed read of CHIPID clears a killed write to a device register */
    P4.H = 0xFFC0;
    P4.L = 0x0014;
    IF CC JUMP 1f;
    R6 = [P4];
1:  P5.H = 0xFFE0;
    P5.L = 0x0000;
    R7 = SEQSTAT;
    R7 <<= 26;
    R7 >>= 26;
#ifdef BFIN_EARLY               /* anomalies 05000189, 05000261: an address counts, and is right, with the second report from the same place */
    R6 = 0x23;
    CC = R7 < R6;
    IF CC JUMP 6f;
    P4.H = SCRATCH;
    P4.L = BFIN_FIRST_AT;
    R5 = [P4];
    R6 = RETX;
    CC = R5 == R6;
    IF CC JUMP 7f;
    [P4] = R6;
    JUMP 2f;
7:  R6 = 0;
    [P4] = R6;
6:
#endif
    R6 = 0x26;                  /* no descriptor for the data */
    CC = R7 == R6;
    IF CC JUMP data_miss;
    R6 = 0x2C;                  /* nor for the code */
    CC = R7 == R6;
    IF !CC JUMP other;

    R5 = [P5 + 0x2108];         /* IPEND: the kernel does not run the programs' code */
    CC = BITTST (R5, 15);
    IF CC JUMP other;
    P5.L = 0x1000;
    R5 = [P5 + 0x0C];           /* ICPLB_FAULT_ADDR */
    R6 = R5 << 20;
    R6 >>= 20;
    R7 = 0xFF8 (X);
    CC = R6 <= R7 (IU);
    IF CC JUMP 4f;
    /* The instruction may reach into the next page: that one is missing if this one has its descriptor */
    R6 = R5 >> 12;
    R6 <<= 12;
    P4 = P5;
    P3 = BFIN_CPLB_COUNT;
3:  R7 = [P4 + 0x200];
    CC = BITTST (R7, 0);
    R7 = [P4 + 0x100];
    IF !CC R7 = R5;             /* odd in its page: equal to none */
    P4 += 4;
    P3 += -1;
    CC = R7 == R6;
    IF CC JUMP 5f;
    CC = P3 == 0;
    IF !CC JUMP 3b;
    JUMP 4f;
5:  R5 += 8;
4:
    rights BFIN_CODE_CPLB
    CC = R6 == 0;
    IF CC JUMP other;
    CC = BITTST (R6, 17);       /* BFIN_CPLB_1M */
    IF !CC JUMP 3f;
    R5 >>= 20;
    R5 <<= 20;
3:
    describe BFIN_NEXT_CODE BFIN_CODE_FIXED
    JUMP 2f;

data_miss:
    R5 = [P5 + 0x0C];           /* DCPLB_FAULT_ADDR */
    rights BFIN_DATA_CPLB
#ifdef FAR_PAGES                /* what the other core writes must not stay in this one's cache */
    P4.H = FAR_PAGES;
    P4.L = FAR_PAGES;
    R7 = R5 >> 12;
    P3 = R7;
    P4 = P4 + P3;
    R7 = B[P4] (Z);
    CC = R7 == 0;
    IF CC JUMP 3f;
    BITCLR (R6, 12);
    BITCLR (R6, 14);
    BITCLR (R6, 15);
3:
#endif
    describe BFIN_NEXT_DATA BFIN_DATA_FIXED
2:  R7 = LC0;                   /* anomaly 05000257: a short hardware loop would go on with wrong instructions */
    LC0 = R7;
    R7 = LC1;
    LC1 = R7;
8:  ASTAT = [SP++];
    (R7:4, P5:3) = [SP++];
    RTX;
