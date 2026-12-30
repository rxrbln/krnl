// Vivante GC shader instructions: 128-bit encoding of ALU, texture and control flow instructions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

// Bit positions from Mesa src/etnaviv/isa/etnaviv.xml (#instruction-alu, -tex, -cf, #instruction-src)
namespace fb::viv::isa {

// 7-bit opcodes, bit 6 goes to instruction bit 80 (etnaviv.xml:1342-1936)
enum class Opc : uint8_t {
    kNop = 0x00, kAdd = 0x01, kMad = 0x02, kMul = 0x03, kDp3 = 0x05, kDp4 = 0x06, kDsx = 0x07, kDsy = 0x08,
    kMov = 0x09, kMovar = 0x0a, kRcp = 0x0c, kRsq = 0x0d, kSelect = 0x0f, kSet = 0x10, kExp = 0x11, kLog = 0x12,
    kFrc = 0x13, kCall = 0x14, kRet = 0x15, kBranch = 0x16, kTexkill = 0x17, kTexld = 0x18, kTexldb = 0x19,
    kTexldd = 0x1a, kTexldl = 0x1b, kSqrt = 0x21, kSin = 0x22, kCos = 0x23, kFloor = 0x25, kCeil = 0x26,
    kSign = 0x27, kBarrier = 0x2a, kI2f = 0x2d, kF2i = 0x2e, kCmp = 0x31, kLoad = 0x32, kStore = 0x33, kImullo0 = 0x3c, kTxf = 0x49, kMovai = 0x56, kIabs = 0x57,
    kLeadzero = 0x58, kLshift = 0x59, kRshift = 0x5a, kOr = 0x5c, kAnd = 0x5d, kXor = 0x5e, kNot = 0x5f,
    kAtomicAdd = 0x65, kAtomicXchg = 0x66, kAtomicCmpXchg = 0x67, kAtomicMin = 0x68, kAtomicMax = 0x69, kAtomicOr = 0x6a,
    kAtomicAnd = 0x6b, kAtomicXor = 0x6c,
    kTexldlpcf = 0x6f, kTexldgpcf = 0x70, kDp2 = 0x73,
};

enum class Cond : uint8_t {
    kTrue = 0, kGt = 1, kLt = 2, kGe = 3, kLe = 4, kEq = 5, kNe = 6, kAnd = 7, kOr = 8, kXor = 9, kNot = 10, kNz = 11,
    kGez = 12, kGz = 13, kLez = 14, kLz = 15,
};

enum class Type : uint8_t { kF32 = 0, kS32 = 1, kS8 = 2, kU16 = 3, kF16 = 4, kS16 = 5, kU32 = 6, kU8 = 7 };

enum class Group : uint8_t { kTemp = 0, kInternal = 1, kUniform = 2, kUniformHi = 3, kImm = 7 };

// Immediate kinds of register group 7: float with the low 12 bits 0, signed or unsigned 20-bit
enum class ImmKind : uint8_t { kF20 = 0, kS20 = 1, kU20 = 2, kF16 = 3 };

constexpr uint8_t swiz(uint8_t x, uint8_t y, uint8_t z, uint8_t w) {
    return static_cast<uint8_t>(x | y << 2 | z << 4 | w << 6);
}
constexpr uint8_t kSwzId = swiz(0, 1, 2, 3);
constexpr uint8_t swiz_rep(uint8_t c) { return swiz(c, c, c, c); }

struct Src {
    bool use = false;
    Group group = Group::kTemp;
    uint16_t reg = 0; // 9 bits
    uint8_t swz = kSwzId;
    bool neg = false, abs = false;
    uint8_t amode = 0; // 0 direct, 1..4: + a.x..a.w
};

struct Dst {
    bool use = false;
    uint8_t reg = 0; // 7 bits
    uint8_t mask = 0xf;
    uint8_t amode = 0;
};

// Operands by hardware slot: e.g. ADD reads slots 0 and 2, MOV and the scalar ops slot 2
struct Inst {
    Opc op = Opc::kNop;
    Cond cond = Cond::kTrue;
    Type type = Type::kF32;
    bool sat = false;
    Dst dst;
    Src src[3];
    uint8_t tex_id = 0, tex_swz = kSwzId; // texture instructions
    uint32_t target = 0;                   // BRANCH and CALL: absolute instruction index, 15 bits
    uint8_t rounding = 0;                  // ALU: 1 = round toward zero
    bool skphp = false, local = false, denorm = false; // STORE, LOAD and atomics (bits 39, 40, 42)
};

constexpr Src temp(uint32_t reg, uint8_t s = kSwzId) { return {true, Group::kTemp, static_cast<uint16_t>(reg), s, false, false, 0}; }
constexpr Src uniform(uint32_t reg, uint8_t s = kSwzId) { return {true, Group::kUniform, static_cast<uint16_t>(reg), s, false, false, 0}; }
// The 20 bits go to reg (9), swizzle (8), neg, abs and the low bit of the addressing mode
constexpr Src immediate(ImmKind kind, uint32_t v) {
    return {true, Group::kImm, static_cast<uint16_t>(v & 0x1ff), static_cast<uint8_t>(v >> 9 & 0xff), (v >> 17 & 1) != 0,
            (v >> 18 & 1) != 0, static_cast<uint8_t>(static_cast<uint8_t>(kind) << 1 | (v >> 19 & 1))};
}
constexpr Dst temp_dst(uint32_t reg, uint8_t mask = 0xf) { return {true, static_cast<uint8_t>(reg), mask, 0}; }

constexpr bool is_tex(Opc o) {
    return o == Opc::kTexld || o == Opc::kTexldb || o == Opc::kTexldd || o == Opc::kTexldl || o == Opc::kTxf ||
           o == Opc::kTexldlpcf || o == Opc::kTexldgpcf;
}
constexpr bool is_cf(Opc o) { return o == Opc::kBranch || o == Opc::kCall; }
// MOVAR and MOVAI write the address register: DST_USE 0, the components in COMPS (Mesa disasm.cpp:181)
constexpr bool is_mova(Opc o) { return o == Opc::kMovar || o == Opc::kMovai; }

namespace detail {
inline void put(uint32_t* w, uint32_t pos, uint32_t bits, uint32_t v) {
    for (uint32_t i = 0; i < bits; ++i)
        if (v >> i & 1) w[(pos + i) >> 5] |= 1u << ((pos + i) & 31);
}
inline void src(uint32_t* w, const Src& s, uint32_t use, uint32_t reg, uint32_t sw, uint32_t amode, uint32_t group) {
    if (!s.use) return;
    put(w, use, 1, 1), put(w, reg, 9, s.reg), put(w, sw, 8, s.swz), put(w, sw + 8, 1, s.neg), put(w, sw + 9, 1, s.abs);
    put(w, amode, 3, s.amode), put(w, group, 3, static_cast<uint32_t>(s.group));
}
} // namespace detail

// Little-endian words of the instruction
inline void encode(const Inst& in, uint32_t out[4]) {
    using detail::put;
    out[0] = out[1] = out[2] = out[3] = 0;
    const uint32_t op = static_cast<uint32_t>(in.op), type = static_cast<uint32_t>(in.type);
    put(out, 0, 6, op), put(out, 80, 1, op >> 6);
    put(out, 6, 5, static_cast<uint32_t>(in.cond));
    put(out, 53, 1, type >> 2), put(out, 94, 2, type);
    detail::src(out, in.src[0], 43, 44, 54, 64, 67);
    if (is_cf(in.op)) {
        detail::src(out, in.src[1], 70, 71, 81, 91, 96);
        put(out, 103, 15, in.target);
        return;
    }
    put(out, 11, 1, in.sat);
    if (in.dst.use) put(out, 12, 1, 1), put(out, 13, 3, in.dst.amode), put(out, 16, 7, in.dst.reg), put(out, 23, 4, in.dst.mask);
    else if (is_mova(in.op) || in.op == Opc::kStore) put(out, 23, 4, in.dst.mask);
    put(out, 39, 1, in.skphp), put(out, 40, 1, in.local), put(out, 42, 1, in.denorm);
    detail::src(out, in.src[1], 70, 71, 81, 91, 96);
    detail::src(out, in.src[2], 99, 100, 110, 121, 124);
    if (is_tex(in.op)) {
        put(out, 27, 5, in.tex_id), put(out, 35, 8, in.tex_swz);
    } else {
        // PMODE is inverted: set for full-precision results (etnaviv.xml #instruction-alu, disasm.cpp:125); the
        // blob's MOVAI leaves it clear (disasm.cpp:181)
        put(out, 32, 2, in.rounding), put(out, 34, 1, in.op != Opc::kMovai);
    }
}

} // namespace fb::viv::isa
