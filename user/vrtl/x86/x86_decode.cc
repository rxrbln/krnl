// vrtl: x86 instructions, decoded for the interpreter and the JIT
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "x86_decode.h"

#include <array>

namespace vrtl {

namespace {

enum Form : uint8_t {
    kKnown = 1u << 0,
    kModrm = 1u << 1,
    kImm8 = 1u << 2,
    kImm16 = 1u << 3,
    kImm = 1u << 4,     // of the operand size, at most 4 bytes
    kImmFull = 1u << 5, // of the operand size
    kByte = 1u << 6,    // the operands are bytes
    kStack = 1u << 7,   // 64 bits in 64-bit code
};

constexpr uint8_t form_compute(uint16_t op, bool code64) {
    const uint8_t byte = op & 1u ? 0 : kByte;
    if (op < 0x40) {
        if ((op & 7u) < 4) return kKnown | kModrm | byte;
        if ((op & 7u) == 4) return kKnown | kImm8 | kByte;
        if ((op & 7u) == 5) return kKnown | kImm;
        if (op == 0x06 || op == 0x07 || op == 0x0E || op == 0x16 || op == 0x17 || op == 0x1E || op == 0x1F) return code64 ? 0 : kKnown;
        if (op == 0x27 || op == 0x2F || op == 0x37 || op == 0x3F) return code64 ? 0 : kKnown;
        return 0;
    }
    if (op < 0x50) return code64 ? 0 : kKnown;
    if (op < 0x60) return kKnown | kStack;
    if (op >= 0x70 && op < 0x80) return kKnown | kImm8 | kStack;
    if (op >= 0xB0 && op < 0xB8) return kKnown | kImm8 | kByte;
    if (op >= 0xB8 && op < 0xC0) return kKnown | kImmFull;
    switch (op) {
    case 0x60: case 0x61: return code64 ? 0 : kKnown;
    case 0x63: return kKnown | kModrm;
    case 0x68: return kKnown | kImm | kStack;
    case 0x69: return kKnown | kModrm | kImm;
    case 0x6A: return kKnown | kImm8 | kStack;
    case 0x6B: return kKnown | kModrm | kImm8;
    case 0x6C: case 0x6D: case 0x6E: case 0x6F: return kKnown | byte;
    case 0x80: return kKnown | kModrm | kImm8 | kByte;
    case 0x81: return kKnown | kModrm | kImm;
    case 0x83: return kKnown | kModrm | kImm8;
    case 0x84: case 0x85: case 0x86: case 0x87: case 0x88: case 0x89: case 0x8A: case 0x8B: return kKnown | kModrm | byte;
    case 0x8C: case 0x8D: case 0x8E: return kKnown | kModrm;
    case 0x8F: return kKnown | kModrm | kStack;
    case 0x90: case 0x91: case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x97: case 0x98: case 0x99: case 0x9B: case 0x9E: case 0x9F: return kKnown;
    case 0x9A: case 0xEA: return code64 ? 0 : kKnown;
    case 0x9C: case 0x9D: return kKnown | kStack;
    case 0xA0: case 0xA1: case 0xA2: case 0xA3: case 0xA4: case 0xA5: case 0xA6: case 0xA7: case 0xAA: case 0xAB: case 0xAC: case 0xAD: case 0xAE: case 0xAF: return kKnown | byte;
    case 0xA8: return kKnown | kImm8 | kByte;
    case 0xA9: return kKnown | kImm;
    case 0xC0: case 0xC1: return kKnown | kModrm | kImm8 | byte;
    case 0xC2: return kKnown | kImm16 | kStack;
    case 0xCA: return kKnown | kImm16;
    case 0xC3: case 0xC9: return kKnown | kStack;
    case 0xCB: case 0xCF: return kKnown;
    case 0xC4: case 0xC5: return code64 ? 0 : kKnown | kModrm;
    case 0xC6: return kKnown | kModrm | kImm8 | kByte;
    case 0xC7: return kKnown | kModrm | kImm;
    case 0xC8: return kKnown | kStack;
    case 0xCC: return kKnown;
    case 0xCD: return kKnown | kImm8;
    case 0xD0: case 0xD1: case 0xD2: case 0xD3: return kKnown | kModrm | byte;
    case 0xD4: case 0xD5: return code64 ? 0 : kKnown | kImm8;
    case 0xD7: return kKnown;
    case 0xD8: case 0xD9: case 0xDA: case 0xDB: case 0xDC: case 0xDD: case 0xDE: case 0xDF: return kKnown | kModrm;
    case 0xE0: case 0xE1: case 0xE2: case 0xE3: case 0xEB: return kKnown | kImm8 | kStack;
    case 0xE4: case 0xE5: case 0xE6: case 0xE7: return kKnown | kImm8 | byte;
    case 0xE8: case 0xE9: return kKnown | kImm | kStack;
    case 0xEC: case 0xED: case 0xEE: case 0xEF: return kKnown | byte;
    case 0xF4: case 0xF5: case 0xF8: case 0xF9: case 0xFA: case 0xFB: case 0xFC: case 0xFD: return kKnown;
    case 0xF6: case 0xF7: case 0xFE: case 0xFF: return kKnown | kModrm | byte;
    default: break;
    }
    if ((op & ~0xFFu) == kOp0F38) {
        const uint32_t o3 = op & 0xFFu;
        if (o3 <= 0x0B || o3 == 0x10 || o3 == 0x14 || o3 == 0x15 || o3 == 0x17 || (o3 >= 0x1C && o3 <= 0x1E) ||
            (o3 >= 0x20 && o3 <= 0x25) || (o3 >= 0x28 && o3 <= 0x2B) || (o3 >= 0x30 && o3 <= 0x35) ||
            (o3 >= 0x37 && o3 <= 0x41) || o3 == 0xF0 || o3 == 0xF1)
            return kKnown | kModrm;
        return 0;
    }
    if ((op & ~0xFFu) == kOp0F3A) {
        const uint32_t o3 = op & 0xFFu;
        if ((o3 >= 0x08 && o3 <= 0x0F) || (o3 >= 0x14 && o3 <= 0x17) || (o3 >= 0x20 && o3 <= 0x22) ||
            (o3 >= 0x40 && o3 <= 0x42) || (o3 >= 0x60 && o3 <= 0x63))
            return kKnown | kModrm | kImm8;
        return 0;
    }
    if (op >= (kOp0F | 0x10) && op <= (kOp0F | 0x1F)) return kKnown | kModrm; // SSE MOV/UNPCK, PREFETCH, multi-byte NOP
    if (op >= (kOp0F | 0x28) && op <= (kOp0F | 0x2F)) return kKnown | kModrm; // SSE MOVAP/CVT/COMIS
    if (op >= (kOp0F | 0x40) && op < (kOp0F | 0x50)) return kKnown | kModrm;
    if (op >= (kOp0F | 0x50) && op <= (kOp0F | 0x6F)) return kKnown | kModrm; // SSE/SSE2 arithmetic & packed ops
    if (op >= (kOp0F | 0x70) && op <= (kOp0F | 0x73)) return kKnown | kModrm | kImm8; // PSHUF/PSRL/PSRA/PSLL imm8
    if (op >= (kOp0F | 0x74) && op <= (kOp0F | 0x76)) return kKnown | kModrm; // PCMPEQ
    if (op >= (kOp0F | 0x80) && op < (kOp0F | 0x90)) return kKnown | kImm | kStack;
    if (op >= (kOp0F | 0x90) && op < (kOp0F | 0xA0)) return kKnown | kModrm | kByte;
    if (op >= (kOp0F | 0xC8) && op < (kOp0F | 0xD0)) return kKnown;
    if (op >= (kOp0F | 0xD0) && op <= (kOp0F | 0xFF)) return kKnown | kModrm; // SSE2/SSE3 packed integer/ADDSUB/MOVQ
    switch (op & 0xFFu) {
    case 0x00: case 0x01: case 0x02: case 0x03: case 0x0D: case 0x20: case 0x21: case 0x22: case 0x23: case 0x7C: case 0x7D: case 0x7E: case 0x7F: case 0xAE: case 0xB8: case 0xB9: case 0xC7: return op & kOp0F ? kKnown | kModrm : 0;
    case 0x05: case 0x06: case 0x07: case 0x08: case 0x09: case 0x0B: case 0x30: case 0x31: case 0x32: case 0x34: case 0x35: case 0x77: case 0xA2: return op & kOp0F ? kKnown : 0;
    case 0xB0: case 0xC0: return op & kOp0F ? kKnown | kModrm | kByte : 0;
    case 0xB1: case 0xC1: return op & kOp0F ? kKnown | kModrm : 0;
    case 0xA0: case 0xA1: case 0xA8: case 0xA9: return op & kOp0F ? kKnown | kStack : 0;
    case 0xA4: case 0xAC: case 0xBA: case 0xC2: case 0xC4: case 0xC5: case 0xC6: return op & kOp0F ? kKnown | kModrm | kImm8 : 0;
    case 0xA3: case 0xA5: case 0xAB: case 0xAD: case 0xAF: case 0xB2: case 0xB3: case 0xB4: case 0xB5: case 0xB6: case 0xB7: case 0xBB: case 0xBC: case 0xBD: case 0xBE: case 0xBF: return op & kOp0F ? kKnown | kModrm : 0;
    default: return 0;
    }
}

template <uint16_t Base, bool Code64>
constexpr std::array<uint8_t, 256> make_form_table() {
    std::array<uint8_t, 256> t{};
    for (uint32_t i = 0; i < 256; ++i) t[i] = form_compute(static_cast<uint16_t>(Base | i), Code64);
    return t;
}

constexpr auto kForm1_32 = make_form_table<0, false>();
constexpr auto kForm1_64 = make_form_table<0, true>();
constexpr auto kForm0F = make_form_table<kOp0F, false>();
constexpr auto kForm0F38 = make_form_table<kOp0F38, false>();
constexpr auto kForm0F3A = make_form_table<kOp0F3A, false>();

inline uint8_t form(uint16_t op, bool code64) {
    if (__builtin_expect(op < 0x100u, 1)) return (code64 ? kForm1_64 : kForm1_32)[op];
    if ((op & ~0xFFu) == kOp0F) return kForm0F[op & 0xFFu];
    if ((op & ~0xFFu) == kOp0F38) return kForm0F38[op & 0xFFu];
    if ((op & ~0xFFu) == kOp0F3A) return kForm0F3A[op & 0xFFu];
    return 0;
}

struct Bytes {
    const uint8_t* p;
    size_t n, at = 0;
    bool ok = true;

    uint8_t next() { return at < n ? p[at++] : (ok = false, uint8_t{0}); }
    int64_t number(uint32_t bytes) {
        if (!bytes) return 0;
        if (at + bytes > n) {
            at = n;
            ok = false;
            return 0;
        }
        const uint8_t* const s = p + at;
        at += bytes;
        if (bytes == 1) return static_cast<int8_t>(s[0]);
        if (bytes == 2) {
            int16_t v = 0;
            __builtin_memcpy(&v, s, 2);
            return v;
        }
        if (bytes == 4) {
            int32_t v = 0;
            __builtin_memcpy(&v, s, 4);
            return v;
        }
        if (bytes == 8) {
            int64_t v = 0;
            __builtin_memcpy(&v, s, 8);
            return v;
        }
        uint64_t v = 0;
        __builtin_memcpy(&v, s, bytes);
        const uint32_t unused = 64u - bytes * 8u;
        return static_cast<int64_t>(v << unused) >> unused;
    }
};

void memory_operand(Bytes& b, Insn& in, uint8_t rex, bool code64) {
    constexpr uint8_t kBx = 3, kSp = 4, kBp = 5, kSi = 6, kDi = 7;
    auto displace = [&](uint8_t bytes) { in.disp = b.number(bytes), in.disp_bytes = bytes; };
    if (in.address == 2) {
        constexpr uint8_t kBase[] = {kBx, kBx, kBp, kBp, kSi, kDi, kBp, kBx}, kIndex[] = {kSi, kDi, kSi, kDi, kNoReg, kNoReg, kNoReg, kNoReg};
        if (in.mod == 0 && in.rm == 6) {
            displace(2);
            return;
        }
        in.base = kBase[in.rm], in.index = kIndex[in.rm];
        displace(in.mod == 0 ? 0 : in.mod == 1 ? 1 : 2);
        return;
    }
    in.base = in.rm;
    if (in.rm == kSp) {
        const uint8_t sib = b.next(), index = static_cast<uint8_t>((sib >> 3 & 7u) | (rex & 2u) << 2);
        in.base = sib & 7u, in.scale = sib >> 6;
        if (index != kSp) in.index = index;
    }
    if (in.mod == 0 && in.base == kBp) {
        in.rip = code64 && in.rm == kBp, in.base = kNoReg;
        displace(4);
        return;
    }
    in.base = static_cast<uint8_t>(in.base | (rex & 1u) << 3);
    displace(in.mod == 0 ? 0 : in.mod == 1 ? 1 : 4);
}

} // namespace

static constexpr uint8_t kPrefixTable[256] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, // 0x26 ES, 0x2E CS
    0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, // 0x36 SS, 0x3E DS
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, // 0x64 FS, 0x65 GS, 0x66, 0x67
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // 0xF0 LOCK, 0xF2 REPNE, 0xF3 REP
};

bool decode(const uint8_t* p, size_t n, uint8_t mode, Insn& in) {
    const bool code64 = mode == 8;
    Bytes b{p, n < kMaxInsn ? n : kMaxInsn};
    in = Insn{};
    bool other_size = false, other_address = false, segment = false;
    uint8_t c = b.next(), rex = 0;
    while (__builtin_expect(kPrefixTable[c], 0)) {
        if (c == 0x66) other_size = true;
        else if (c == 0x67) other_address = true;
        else if (c == 0xF2 || c == 0xF3) in.rep = c;
        else if ((c & 0xE7u) == 0x26) in.seg = static_cast<Seg>(c >> 3 & 3u), segment = true;
        else if (c == 0x64 || c == 0x65) in.seg = c == 0x64 ? kFs : kGs, segment = true;
        if (!b.ok) return false;
        c = b.next();
    }
    if (code64 && (c & 0xF0u) == 0x40) rex = c, in.rex = true, c = b.next();
    if (c == 0x0F) {
        const uint8_t c2 = b.next();
        if (c2 == 0x38) in.op = static_cast<uint16_t>(kOp0F38 | b.next());
        else if (c2 == 0x3A) in.op = static_cast<uint16_t>(kOp0F3A | b.next());
        else in.op = static_cast<uint16_t>(kOp0F | c2);
    } else {
        in.op = c;
    }
    const uint8_t f = form(in.op, code64);
    if (!(f & kKnown)) return false;

    in.p66 = other_size;
    in.address = code64 ? (other_address ? 4 : 8) : (mode == 4) != other_address ? 4 : 2;
    const bool force64 = code64 && ((in.op >= 0x70 && in.op < 0x80) || (in.op >= 0xE0 && in.op <= 0xE3) || in.op == 0xEB);
    const uint8_t wide = (rex & 8u) || force64 || (code64 && (f & kStack) && !other_size) ? 8 : (mode != 2) != other_size ? 4 : 2;
    in.size = f & kByte ? 1 : wide;
    uint32_t immediate = f & kImm8 ? 1 : f & kImm16 ? 2 : f & kImm ? (wide == 8 ? 4 : wide) : f & kImmFull ? wide : 0;
    if (f & kModrm) {
        const uint8_t m = b.next();
        in.mod = m >> 6, in.reg = static_cast<uint8_t>((m >> 3 & 7u) | (rex & 4u) << 1), in.rm = m & 7u;
        if (in.mod == 3) in.rm = static_cast<uint8_t>(in.rm | (rex & 1u) << 3);
        else memory_operand(b, in, rex, code64);
        constexpr uint8_t kSp = 4, kBp = 5;
        if (!segment && (in.base == kSp || in.base == kBp)) in.seg = kSs;
        if ((in.op == 0xF6 || in.op == 0xF7) && (m >> 3 & 7u) < 2) immediate = in.size == 8 ? 4 : in.size;
        if (in.op == 0xFF && code64) {
            const uint32_t sub = m >> 3 & 7u;
            if (sub == 2 || sub == 4 || (sub == 6 && !other_size)) in.size = 8;
        }
    } else {
        in.rm = static_cast<uint8_t>((in.op & 7u) | (rex & 1u) << 3); // of the opcodes with a register
        if ((in.op & ~3u) == 0xA0) in.disp = b.number(in.address), in.disp_bytes = in.address;
        else if (in.op == 0x9A || in.op == 0xEA) in.disp = b.number(in.size), in.disp_bytes = in.size, immediate = 2;
        else if (in.op == 0xC8) in.disp = b.number(2), in.disp_bytes = 2, immediate = 1;
    }
    in.imm = b.number(immediate), in.imm_bytes = static_cast<uint8_t>(immediate);
    in.len = static_cast<uint8_t>(b.at);
    return b.ok;
}

} // namespace vrtl
