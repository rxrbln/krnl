/* The registers of a program as bfin::Frame (bfin.h) holds them, all but SEQSTAT, SYSCFG and the address */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.macro save_registers
    SP += -4;
    [--SP] = (R7:0, P5:0);
    [--SP] = FP;
    [--SP] = USP;
    [--SP] = I0;
    [--SP] = I1;
    [--SP] = I2;
    [--SP] = I3;
    [--SP] = M0;
    [--SP] = M1;
    [--SP] = M2;
    [--SP] = M3;
    [--SP] = L0;
    [--SP] = L1;
    [--SP] = L2;
    [--SP] = L3;
    [--SP] = B0;
    [--SP] = B1;
    [--SP] = B2;
    [--SP] = B3;
    [--SP] = A0.X;
    [--SP] = A0.W;
    [--SP] = A1.X;
    [--SP] = A1.W;
    [--SP] = LC0;
    [--SP] = LC1;
    [--SP] = LT0;
    [--SP] = LT1;
    [--SP] = LB0;
    [--SP] = LB1;
    [--SP] = ASTAT;
    [--SP] = RETS;
.endm

/* Not R7 to R0 and P5 to P0, which come last: (R7:0, P5:0) = [SP++]; SP += 4 */
.macro restore_registers
    RETS = [SP++];
    ASTAT = [SP++];
    LB1 = [SP++];
    LB0 = [SP++];
    LT1 = [SP++];
    LT0 = [SP++];
    LC1 = [SP++];
    LC0 = [SP++];
    A1.W = [SP++];
    A1.X = [SP++];
    A0.W = [SP++];
    A0.X = [SP++];
    B3 = [SP++];
    B2 = [SP++];
    B1 = [SP++];
    B0 = [SP++];
    L3 = [SP++];
    L2 = [SP++];
    L1 = [SP++];
    L0 = [SP++];
    M3 = [SP++];
    M2 = [SP++];
    M1 = [SP++];
    M0 = [SP++];
    I3 = [SP++];
    I2 = [SP++];
    I1 = [SP++];
    I0 = [SP++];
    USP = [SP++];
    FP = [SP++];
.endm
