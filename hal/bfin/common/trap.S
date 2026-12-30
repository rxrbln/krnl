/* Blackfin events. Exceptions, device interrupts and the core timer only leave a note and raise level 15, where the
 * kernel runs with all interrupts masked; a miss in the kernel's memory or a wait would be fatal at the higher levels. */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#include "bfin.h"

#include "abi/bfin.h"

    .section .rodata.vectors, "a"
    .align 4
    .global _bfin_vectors
_bfin_vectors:
    .long nmi, exception, nmi, hwerror
    .long interrupt, interrupt, interrupt, interrupt, interrupt, interrupt, interrupt, interrupt, interrupt
    .global _bfin_vector15
_bfin_vector15:
    .long _bfin_first           /* then _bfin_kernel */

    .text
    .align 4
/* The program has stopped: BFIN_EVENT in the scratchpad; an event in the kernel is an error of its own */
.macro note pc, ret, why
    [--SP] = (R7:5, P5:4);
    [--SP] = ASTAT;
    R7 = SEQSTAT;
    R6 = \pc;
    P5.H = 0xFFE0;
    P5.L = 0x2108;              /* IPEND */
    R5 = [P5];
    CC = BITTST (R5, 15);
    IF CC JUMP in_kernel;
    P4.H = BFIN_SCRATCH;
    P4.L = BFIN_EVENT;
    [P4 + 4] = R7;
    [P4 + 8] = R6;
    P5.L = 0x000C;              /* DCPLB_FAULT_ADDR */
    R5 = [P5];
    [P4 + 12] = R5;
    R5 = \why;
    [P4] = R5;
    RAISE 15;
    CSYNC;
    ASTAT = [SP++];
    (R7:5, P5:4) = [SP++];
    \ret;
.endm

#include "frame.h"
#define SCRATCH BFIN_SCRATCH
#if BFIN_CPUS > 1
#define FAR_PAGES _bfin_far
#endif
#include "miss.h"

other:
    R7 = SEQSTAT;
    R7 <<= 26;
    R7 >>= 26;
    R6 = 1;
    CC = R7 == R6;
    IF CC JUMP device_register;
stopped:
    ASTAT = [SP++];
    (R7:4, P5:3) = [SP++];
    note RETX, RTX, BFIN_EXCEPTION

/* EXCPT 1, a driver's access to a register: P0 the address, R0 the value, R1 the bytes and 0x100 for a write. What is refused
 * goes to the kernel, which ends the program. */
device_register:
    P4.H = SCRATCH;
    P4.L = BFIN_DEVICES;
    P3 = [P4 + BFIN_RIGHTS - BFIN_DEVICES];
    R5 = [P3 - 4];              /* the devices it has mapped */
    R7 = P0;
    R6 = R7 >> 12;
    R4.H = KRNL_BFIN_DEVICES >> 28;
    R4.L = (KRNL_BFIN_DEVICES >> 12) & 0xFFFF;
    R6 = R6 - R4;
    R4 = 32;
    CC = R6 < R4 (IU);
    IF !CC JUMP stopped;
    R5 >>= R6;
    CC = BITTST (R5, 0);
    IF !CC JUMP stopped;
    P3 = R6;
    P4 = P4 + (P3 << 2);
    P4 = P4 + (P3 << 2);
    R6 = [P4];                  /* where the device is, its size */
    R5 = [P4 + 4];
    R7 = R7 - R6;
    R7 <<= 20;
    R7 >>= 20;
    R4 = R1 << 24;
    R4 >>= 24;
    CC = R4 <= R5 (IU);
    IF !CC JUMP stopped;
    R5 = R5 - R4;
    CC = R7 <= R5 (IU);
    IF !CC JUMP stopped;
    R6 = R6 + R7;
    P5 = R6;
    R7 = R6 << 30;
    R5 = 4;
    CC = R1 == R5;
    IF CC JUMP 4f;
    R5 = 0x104 (X);
    CC = R1 == R5;
    IF CC JUMP 5f;
    R7 <<= 1;
    CC = R7 == 0;
    IF !CC JUMP stopped;
    R5 = 2;
    CC = R1 == R5;
    IF CC JUMP 2f;
    R5 = 0x102 (X);
    CC = R1 == R5;
    IF !CC JUMP stopped;
    NOP;                        /* anomaly 05000244 */
    NOP;
    NOP;
    CSYNC;                      /* no access before it is certain */
    W[P5] = R0;
    SSYNC;
    JUMP 6f;
2:  NOP;                        /* anomaly 05000244 */
    NOP;
    NOP;
    CSYNC;
    R0 = W[P5] (Z);
    JUMP 6f;
4:  CC = R7 == 0;
    IF !CC JUMP stopped;
    NOP;
    NOP;
    NOP;
    CSYNC;
    R0 = [P5];
    JUMP 6f;
5:  CC = R7 == 0;
    IF !CC JUMP stopped;
    NOP;
    NOP;
    NOP;
    CSYNC;
    [P5] = R0;
    SSYNC;
6:  ASTAT = [SP++];
    (R7:4, P5:3) = [SP++];
    RTX;

hwerror:
    note RETI, RTI, BFIN_HWERROR

interrupt:
    [--SP] = R0;
    R0 = BFIN_IMASK_KERNEL (Z);
    STI R0;                     /* the others wait: level 15 looks at all causes */
    RAISE 15;
    CSYNC;
    R0 = [SP++];
    RTI;

/* void bfin_take(): the handler of a device interrupt that waits. No SSYNC or CSYNC with open interrupts (anomaly 05000312) */
    .global _bfin_take
_bfin_take:
    R0 = BFIN_IMASK_KERNEL | 0x80 (Z);
    R1 = BFIN_IMASK_KERNEL (Z);
    STI R0;
    .rept 12
    NOP;
    .endr
    STI R1;
    RTS;

nmi:
    R7 = SEQSTAT;
    R6 = RETN;
/* R7 SEQSTAT, R6 the address: the kernel's own error, it ends here on what is left of the stack */
in_kernel:
    [--SP] = RETS;
    [--SP] = (R7:0, P5:0);
    R0 = 0;
    L0 = R0;
    L1 = R0;
    L2 = R0;
    L3 = R0;
    LC0 = R0;
    LC1 = R0;
    R0 = R7;
    R1 = R6;
    R2 = SP;
    SP += -12;
    P0.H = _hal_kernel_fault;
    P0.L = _hal_kernel_fault;
    CALL (P0);
1:  JUMP 1b;

/* Level 15, always from user mode: the frame goes on the kernel's stack, which is empty then */
    .global _bfin_kernel
_bfin_kernel:
    save_registers
    CLI R0;
    [--SP] = RETI;              /* nesting is possible from here on, IMASK decides */
    [--SP] = SYSCFG;
    [--SP] = SEQSTAT;
    R7 = SYSCFG;
    BITCLR (R7, 0);             /* no single steps in the kernel */
    SYSCFG = R7;
    R7 = 0;
    L0 = R7;
    L1 = R7;
    L2 = R7;
    L3 = R7;
    LC0 = R7;
    LC1 = R7;
    R0 = SP;
    FP = SP;
    SP += -20;
    P5.H = BFIN_SCRATCH;
    P5.L = BFIN_EVENT;
    R1 = [P5];
    [P5] = R7;
    [P5 + BFIN_FIRST_AT - BFIN_EVENT] = R7;
    R2 = [P5 + 4];
    R3 = [P5 + 8];
    [SP + 12] = R3;
    R3 = [P5 + 12];
    [SP + 16] = R3;
    P0.H = _hal_trap;
    P0.L = _hal_trap;
    CALL (P0);
    SP += 20;

restore:
    SP += 4;                    /* SEQSTAT */
    SYSCFG = [SP++];
    RETI = [SP++];              /* interrupts wait for the RTI */
    restore_registers
    R0 = BFIN_IMASK_USER (Z);
    STI R0;
    (R7:0, P5:0) = [SP++];
    SP += 4;
    RTI;

/* [[noreturn]] void bfin_enter_user(const Frame*): the frame lies at the top of the kernel's stack */
    .global _bfin_enter_user
_bfin_enter_user:
    SP = R0;
    JUMP restore;

#if BFIN_CPUS > 1
/* void bfin_switch(uint32_t* from, uint32_t to): to another kernel stack, *from is the pointer of this one */
    .global _bfin_switch
_bfin_switch:
    P0 = R0;
    [--SP] = RETS;
    [--SP] = (R7:4, P5:3);
    [--SP] = FP;
    [P0] = SP;
    SP = R1;
    FP = [SP++];
    (R7:4, P5:3) = [SP++];
    RETS = [SP++];
    RTS;

/* The first return of a new stack: P5 the function, R7 its argument */
    .global _bfin_begin
_bfin_begin:
    R0 = R7;
    SP += -12;
    CALL (P5);
#endif

/* Descriptors by the rights of the page, for the data and the code: copied to BFIN_DATA_CPLB */
    .section .rodata.cplb, "a"
    .align 4
    .global _bfin_cplb_words
_bfin_cplb_words:               /* the kernel reads and writes all of them */
    .set right, 0
    .rept 16
    .set word, BFIN_CPLB_VALID + BFIN_CPLB_DIRTY + BFIN_CPLB_SUPV_WRITE + BFIN_CPLB_4K
    .if (right & (BFIN_RIGHT_UNCACHED | BFIN_RIGHT_EXEC)) != BFIN_RIGHT_UNCACHED
    .set word, word + BFIN_CPLB_CACHE + BFIN_CPLB_WRITE_THROUGH
    .endif
    .if right & BFIN_RIGHT_READ
    .set word, word + BFIN_CPLB_USER_READ
    .endif
    .if right & BFIN_RIGHT_WRITE
    .set word, word + BFIN_CPLB_USER_WRITE
    .endif
    .long word
    .set right, right + 1
    .endr
    .set right, 0
    .rept 16
    .if (right & (BFIN_RIGHT_BLOCK | BFIN_RIGHT_EXEC)) == (BFIN_RIGHT_BLOCK | BFIN_RIGHT_EXEC)
    .long BFIN_CPLB_VALID + BFIN_CPLB_USER_READ + BFIN_CPLB_CODE_CACHE + BFIN_CPLB_1M
    .elseif right & BFIN_RIGHT_EXEC
    .long BFIN_CPLB_VALID + BFIN_CPLB_USER_READ + BFIN_CPLB_CODE_CACHE + BFIN_CPLB_4K
    .else
    .long 0
    .endif
    .set right, right + 1
    .endr

/* The operations of abi/bfin.h, copied to the page of the programs */
    .section .rodata.user, "a"
    .align 4
    .global _bfin_user_code
_bfin_user_code:
    NOP; NOP; R0 = [P0]; [P0] = R1; RTS;
    .align 16
    R0 = [P0]; CC = R0 == R1; IF !CC JUMP 1f; [P0] = R2;
1:  RTS;
    .align 16
    NOP; R0 = [P0]; R2 = R0 + R1; [P0] = R2; RTS;
    .align 16
    NOP; R0 = [P0]; R2 = R0 & R1; [P0] = R2; RTS;
    .align 16
    NOP; R0 = [P0]; R2 = R0 | R1; [P0] = R2; RTS;
    .align 16
    NOP; R0 = [P0]; R2 = R0 ^ R1; [P0] = R2; RTS;
    .org _bfin_user_code + KRNL_BFIN_CODE_END - KRNL_BFIN_USER_PAGE
