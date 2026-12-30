// Blackfin core registers and the frame that trap.S saves (ADSP-BF5xx Blackfin Processor Programming Reference)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

// Interrupt levels: 5 hardware errors, 6 the core timer, 7 the devices, 15 the kernel
#define BFIN_IMASK_KERNEL 0x8000
#define BFIN_IMASK_USER   0x80e0

// The cycle counter runs; not as after reset, level 15 would interrupt itself (SNEN)
#define BFIN_SYSCFG 0x32

// Words of BfinFrame, in the order of memory
#define BFIN_FRAME_WORDS 48

// Early silicon, up to 0.4 (BF537: 0.2), with faults of its own: its workarounds are in the image for "any" revision, too (GCC's -mcpu=CHIP-REVISION)
#if __SILICON_REVISION__ == 0xffff || __SILICON_REVISION__ < 3 || (__SILICON_REVISION__ < 5 && !defined(__ADSPBF537__))
#define BFIN_EARLY 1
#endif

// Protection descriptors (CPLBs), 16 for data and 16 for code: the first ones are fixed, a miss replaces the others in turn.
// Those for devices on the external bus come on top.
#define BFIN_CPLB_COUNT 16
#define BFIN_CPLB_FIXED 2
#define BFIN_CPLB_VALID      (1 << 0)
#define BFIN_CPLB_LOCK       (1 << 1)
#define BFIN_CPLB_USER_READ  (1 << 2)
#define BFIN_CPLB_USER_WRITE (1 << 3)
#define BFIN_CPLB_SUPV_WRITE (1 << 4)
#define BFIN_CPLB_DIRTY      (1 << 7)
#define BFIN_CPLB_CACHE      (1 << 12)
#ifdef BFIN_EARLY
#define BFIN_CPLB_CODE_CACHE    (1 << 12 | 1 << 9)  // anomaly 05000258
#define BFIN_CPLB_WRITE_THROUGH (1 << 14 | 1 << 15) // anomaly 05000204: a line for writes, too
#define BFIN_DMEM_CACHE         0x300E              // DMEM_CONTROL: descriptors, both banks as cache; anomaly 05000287: one port for all
#else
#define BFIN_CPLB_CODE_CACHE    (1 << 12)
#define BFIN_CPLB_WRITE_THROUGH (1 << 14)
#define BFIN_DMEM_CACHE         0x100E // and a port for each address generator
#endif
#define BFIN_CPLB_4K         (1 << 16)
#define BFIN_CPLB_1M         (2 << 16)
#define BFIN_CPLB_4M         (3 << 16)

// Rights of a program's page, 4 bits each; a table of one page describes 32 MB
#define BFIN_RIGHT_READ     1
#define BFIN_RIGHT_WRITE    2
#define BFIN_RIGHT_EXEC     4
#define BFIN_RIGHT_UNCACHED 8 // alone: mapped without rights
#define BFIN_RIGHT_BLOCK    8 // with BFIN_RIGHT_EXEC: in a megabyte of programs' code, opened by one descriptor

#define BFIN_SCRATCH 0xFFB0 // the upper half of the address of the scratchpad
// There, read by assembly alone (anomaly 05000227): for the misses the end of the memory, the tables of the running program, the next descriptors to replace and the
// descriptors by the rights of a page; why the program has stopped (0 until it does), SEQSTAT, pc, data address
#define BFIN_RAM_END    0
#define BFIN_RIGHTS     4
#define BFIN_NEXT_DATA  8
#define BFIN_NEXT_CODE  12
#define BFIN_EVENT      16
#define BFIN_DATA_CPLB  32
#define BFIN_CODE_CPLB  96
#define BFIN_DEVICES    160 // address and size of the registers of each device, up to:
#define BFIN_FIRST_AT   416 // BFIN_EARLY: where an exception has been reported once
#define BFIN_DATA_FIXED 420 // the number of descriptors that a miss does not replace
#define BFIN_CODE_FIXED 424

// CPUs that run programs; the kernel runs on one core
#ifndef BFIN_CPUS
#define BFIN_CPUS 1
#endif

// Why a program has stopped
#define BFIN_EXCEPTION 1
#define BFIN_HWERROR   2
#define BFIN_ASKED     3 // an interrupt

#ifndef __ASSEMBLER__

#include <stddef.h>
#include <stdint.h>

namespace bfin {

constexpr uint32_t kDmemControl = 0xFFE00004u, kDcplbFaultAddr = 0xFFE0000Cu, kDcplbAddr0 = 0xFFE00100u, kDcplbData0 = 0xFFE00200u;
constexpr uint32_t kImemControl = 0xFFE01004u, kIcplbFaultAddr = 0xFFE0100Cu, kIcplbAddr0 = 0xFFE01100u, kIcplbData0 = 0xFFE01200u;
constexpr uint32_t kEvt0 = 0xFFE02000u, kIlat = 0xFFE0210Cu;
constexpr uint32_t kTcntl = 0xFFE03000u, kTperiod = 0xFFE03004u, kTscale = 0xFFE03008u, kTcount = 0xFFE0300Cu;

constexpr uint32_t kTcntlPower = 1u << 0, kTcntlEnable = 1u << 1, kTcntlInt = 1u << 3;

struct Frame {
    uint32_t seqstat, syscfg, pc, rets, astat;
    uint32_t lb1, lb0, lt1, lt0, lc1, lc0;
    uint32_t a1w, a1x, a0w, a0x;
    uint32_t b[4], l[4], m[4], i[4]; // each from register 3 down to 0
    uint32_t usp, fp;
    uint32_t p[6]; // P5 to P0
    uint32_t r[8]; // R7 to R0
    uint32_t pad;
    uint32_t& reg(uint32_t n) { return r[7u - n]; }
    uint32_t& preg(uint32_t n) { return p[5u - n]; }
};
static_assert(sizeof(Frame) == BFIN_FRAME_WORDS * 4u);

// One access of the register's width by an instruction of its own: the compiler may pair a plain load or store with
// another one, which these registers do not take. SSYNC is the fourth instruction behind a conditional branch at
// the earliest (anomaly 05000244). Early silicon loses an access right behind a load (anomaly 05000198).
#ifdef BFIN_EARLY
#define BFIN_APART "NOP; "
#else
#define BFIN_APART
#endif
inline uint32_t read32(uint32_t addr) {
    uint32_t v;
    asm volatile(BFIN_APART "%0 = [%1];" : "=d"(v) : "a"(addr) : "memory");
    return v;
}
inline uint16_t read16(uint32_t addr) {
    uint32_t v;
    asm volatile(BFIN_APART "%0 = W[%1] (Z);" : "=d"(v) : "a"(addr) : "memory");
    return static_cast<uint16_t>(v);
}
inline void write32(uint32_t addr, uint32_t v) { asm volatile("NOP; NOP; [%0] = %1; SSYNC;" :: "a"(addr), "d"(v) : "memory"); }
inline void write16(uint32_t addr, uint16_t v) { asm volatile("NOP; NOP; W[%0] = %1; SSYNC;" :: "a"(addr), "d"(v) : "memory"); }

inline void ssync() { asm volatile("NOP; NOP; NOP; SSYNC;" ::: "memory"); }
inline void csync() { asm volatile("NOP; NOP; NOP; CSYNC;" ::: "memory"); }
inline void set16(uint32_t addr, uint16_t bits) { write16(addr, static_cast<uint16_t>(read16(addr) | bits)); }

// Reading CYCLES holds the upper half until it is read.
inline uint64_t cycles() {
    uint32_t lo, hi;
    asm volatile("%0 = CYCLES; %1 = CYCLES2;" : "=d"(lo), "=d"(hi));
    return static_cast<uint64_t>(hi) << 32 | lo;
}

// 0 first: the lower half must not run over between the two
inline void set_cycles(uint64_t v) {
    asm volatile("CYCLES = %0; CYCLES2 = %1; CYCLES = %2;" :: "d"(0), "d"(static_cast<uint32_t>(v >> 32)), "d"(static_cast<uint32_t>(v)));
}

} // namespace bfin

#endif
