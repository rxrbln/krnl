// What a debugger has to know about instructions: breakpoints, and where the next one is
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "libdbg/dbg.h"
#if defined(__hppa__)
#include "abi/hppa.h"
#endif

namespace dbg {

// The breakpoint instruction in memory order
#if defined(__x86_64__) || defined(__i386__)
inline constexpr uint8_t kBreak[] = {0xCC};             // int3
#elif defined(__aarch64__)
inline constexpr uint8_t kBreak[] = {0, 0, 0x20, 0xD4}; // brk #0
#elif defined(__arm__)
inline constexpr uint8_t kBreak[] = {0x70, 0x00, 0x20, 0xE1}; // bkpt #0
#elif defined(__riscv)
inline constexpr uint8_t kBreak[] = {0x02, 0x90};       // c.ebreak, also fits below a 2-byte instruction
#elif defined(__powerpc__)
inline constexpr uint8_t kBreak[] = {0x7F, 0xE0, 0, 8}; // trap
#elif defined(__mips__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
inline constexpr uint8_t kBreak[] = {0x0D, 0, 0, 0};    // break
#elif defined(__mips__)
inline constexpr uint8_t kBreak[] = {0, 0, 0, 0x0D};    // break
#elif defined(__sparc__)
inline constexpr uint8_t kBreak[] = {0x91, 0xD0, 0x20, 1}; // ta 1
#elif defined(__ia64__)
inline constexpr uint8_t kBreak[] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}; // break.m 0 bundle
#elif defined(__alpha__)
inline constexpr uint8_t kBreak[] = {0x80, 0x00, 0x00, 0x00}; // call_pal 0x80 (bpt)
#elif defined(__hppa__)
inline constexpr uint8_t kBreak[] = {0x00, 0x00, 0x00, 0x00}; // break 0, 0
#elif defined(__m68k__)
inline constexpr uint8_t kBreak[] = {0x4E, 0x41};             // trap #1
#elif defined(__i860__)
inline constexpr uint8_t kBreak[] = {0x00, 0x00, 0x01, 0x44}; // trap r0,r0,r1
#endif

#if defined(__x86_64__) || defined(__i386__)
inline constexpr uint32_t kInsnAlign = 1;
#elif defined(__riscv) || defined(__m68k__)
inline constexpr uint32_t kInsnAlign = 2;
#elif defined(__ia64__)
inline constexpr uint32_t kInsnAlign = 16;
#else
inline constexpr uint32_t kInsnAlign = 4;
#endif

// Without a trap flag in the CPU, stepping needs breakpoints at all places the instruction can lead to.
#if defined(__riscv) || defined(__mips__) || defined(__sparc__) || defined(__arm__) || defined(__i860__) || defined(__alpha__) || \
    defined(__hppa__)
inline constexpr bool kStepsInHardware = false;
#else
inline constexpr bool kStepsInHardware = true;
#endif

inline int64_t sign_extend(uint64_t v, unsigned bits) {
    return static_cast<int64_t>(v << (64u - bits)) >> (64u - bits);
}

// Where an instruction leads to. next = 0: never to the one behind it.
struct Flow {
    uint64_t next = 0, target = 0;
    uint64_t target_at = 0; // where in memory the target is, for a jump that loads it
    bool locks = false, stores = false; // load-reserved, store-conditional
};

// Length of a breakpoint instruction that is part of the program at code, otherwise 0.
inline uint32_t break_length([[maybe_unused]] const uint8_t* code) {
#if defined(__x86_64__) || defined(__i386__)
    return code[0] == 0xCC ? 1u : 0u;
#elif defined(__m68k__)
    return code[0] == 0x4Eu && code[1] == 0x41u ? 2u : 0u;
#elif defined(__riscv)
    if (code[0] == 0x02 && code[1] == 0x90) return 2;
    return code[0] == 0x73 && code[1] == 0 && code[2] == 0x10 && code[3] == 0 ? 4u : 0u;
#else
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
#if defined(__aarch64__)
    return (w & 0xFFE0001Fu) == 0xD4200000u ? 4u : 0u;
#elif defined(__arm__)
    return (w & 0xFFF000F0u) == 0xE1200070u ? 4u : 0u;
#elif defined(__powerpc__)
    return w == 0x7FE00008u ? 4u : 0u;
#elif defined(__mips__)
    return (w & 0xFC00003Fu) == 0x0000000Du ? 4u : 0u;
#elif defined(__ia64__)
    return w == 0u ? 16u : 0u;
#elif defined(__alpha__)
    return w == 0x00000080u ? 4u : 0u;
#elif defined(__hppa__)
    return w == 0x00000000u ? 4u : 0u;
#elif defined(__i860__)
    return w == 0x44010000u ? 4u : 0u;
#else
    return w == 0x91D02001u ? 4u : 0u;
#endif
#endif
}

#if defined(__riscv)

// regs: x0..x31
inline Flow decode(uint64_t pc, const uint8_t* code, const uint64_t* regs) {
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
    if ((w & 3u) != 3u) {
        Flow f{pc + 2u};
        const uint32_t op = (w >> 13 & 7u) << 2 | (w & 3u), rs1 = w >> 7 & 31u;
        auto bit = [&](unsigned from, unsigned to) { return static_cast<uint64_t>(w >> from & 1u) << to; };
        if (op == (5u << 2 | 1u)) { // c.j
            const uint64_t off = bit(12, 11) | bit(11, 4) | bit(10, 9) | bit(9, 8) | bit(8, 10) | bit(7, 6) | bit(6, 7) |
                                 static_cast<uint64_t>(w >> 3 & 7u) << 1 | bit(2, 5);
            f.next = 0, f.target = pc + static_cast<uint64_t>(sign_extend(off, 12));
        } else if (op == (6u << 2 | 1u) || op == (7u << 2 | 1u)) { // c.beqz, c.bnez
            const uint64_t off = bit(12, 8) | static_cast<uint64_t>(w >> 10 & 3u) << 3 | static_cast<uint64_t>(w >> 5 & 3u) << 6 |
                                 static_cast<uint64_t>(w >> 3 & 3u) << 1 | bit(2, 5);
            f.target = pc + static_cast<uint64_t>(sign_extend(off, 9));
        } else if (op == (4u << 2 | 2u) && (w >> 2 & 31u) == 0 && rs1 != 0) { // c.jr, c.jalr
            f.next = 0, f.target = regs[rs1] & ~uint64_t{1};
        }
        return f;
    }
    Flow f{pc + 4u};
    const uint32_t op = w & 0x7Fu, rs1 = w >> 15 & 31u;
    if (op == 0x6Fu) { // jal
        const uint64_t off = (w >> 31 & 1u) << 20 | (w >> 12 & 0xFFu) << 12 | (w >> 20 & 1u) << 11 | (w >> 21 & 0x3FFu) << 1;
        f.next = 0, f.target = pc + static_cast<uint64_t>(sign_extend(off, 21));
    } else if (op == 0x67u) { // jalr
        f.next = 0, f.target = (regs[rs1] + static_cast<uint64_t>(sign_extend(w >> 20, 12))) & ~uint64_t{1};
    } else if (op == 0x63u) { // branches
        const uint64_t off = (w >> 31 & 1u) << 12 | (w >> 7 & 1u) << 11 | (w >> 25 & 0x3Fu) << 5 | (w >> 8 & 15u) << 1;
        f.target = pc + static_cast<uint64_t>(sign_extend(off, 13));
    } else if (op == 0x2Fu) {
        f.locks = w >> 27 == 2u, f.stores = w >> 27 == 3u; // lr, sc
    }
    return f;
}

#elif defined(__mips__)

// A branch executes together with the instruction in its delay slot. regs: $0..$31
inline Flow decode(uint64_t pc, const uint8_t* code, const uint64_t* regs) {
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
    Flow f{pc + 4u};
    const uint32_t op = w >> 26, rs = w >> 21 & 31u, rt = w >> 16 & 31u, fn = w & 63u;
    if (op == 2 || op == 3) { // j, jal
        f.next = 0, f.target = ((pc + 4u) & ~uint64_t{0xFFFFFFF}) | (w & 0x3FFFFFFu) << 2;
    } else if (op == 0 && (fn == 8 || fn == 9)) { // jr, jalr
        f.next = 0, f.target = regs[rs];
    } else if ((op >= 4 && op <= 7) || (op >= 20 && op <= 23) || (op == 1 && (rt & 0xCu) == 0) || (op == 17 && rs == 8)) {
        f.next = pc + 8u, f.target = pc + 4u + static_cast<uint64_t>(sign_extend(w & 0xFFFFu, 16)) * 4u;
    }
    f.locks = op == 48 || op == 52, f.stores = op == 56 || op == 60; // ll, lld, sc, scd
    return f;
}

#elif defined(__alpha__)

// regs: $0..$31
inline Flow decode(uint64_t pc, const uint8_t* code, const uint64_t* regs) {
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
    Flow f{pc + 4u};
    const uint32_t op = w >> 26;
    if (op == 0x1Au) { // jmp, jsr, ret
        f.next = 0, f.target = regs[w >> 16 & 31u] & ~uint64_t{3};
    } else if (op >= 0x30u) { // branches; br and bsr always
        f.target = pc + 4u + static_cast<uint64_t>(sign_extend(w & 0x1FFFFFu, 21)) * 4u;
        if (op == 0x30u || op == 0x34u) f.next = 0;
    }
    f.locks = (op & ~1u) == 0x2Au, f.stores = (op & ~1u) == 0x2Eu; // ldl_l, ldq_l, stl_c, stq_c
    return f;
}

#elif defined(__i860__)

// A delayed branch executes together with the instruction in its slot; bc.t and bnc.t skip the slot when not
// taken. regs: r0..r31
inline Flow decode(uint64_t pc, const uint8_t* code, const uint64_t* regs) {
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
    Flow f{pc + 4u};
    const uint32_t op = w >> 26, src1 = w >> 11 & 31u;
    const uint64_t far = pc + 4u + static_cast<uint64_t>(sign_extend(w & 0x3FFFFFFu, 26)) * 4u;
    const uint64_t near = pc + 4u + static_cast<uint64_t>(sign_extend((w >> 5 & 0xF800u) | (w & 0x7FFu), 16)) * 4u;
    if (op == 0x10 || (op == 0x13 && (w & 31u) == 2)) { // bri, calli
        f.next = 0, f.target = regs[src1];
    } else if (op == 0x1A || op == 0x1B) { // br, call
        f.next = 0, f.target = far;
    } else if (op == 0x1C || op == 0x1E) { // bc, bnc
        f.target = far;
    } else if (op == 0x1D || op == 0x1F) { // bc.t, bnc.t
        f.next = pc + 8u, f.target = far;
    } else if (op >= 0x14 && op <= 0x17) { // btne, bte
        f.target = near;
    } else if (op == 0x2D) { // bla
        f.next = pc + 8u, f.target = near;
    } else if (w == 0x4C000001u) { // lock
        f.locks = true;
    } else if (w == 0x4C000007u) { // unlock: the sequence ends with the instruction behind it
        f.stores = true, f.next = pc + 8u;
    }
    return f;
}

#elif defined(__sparc__)

// The CPU knows the next address already; only branches that annul their delay slot lead elsewhere. npc = regs[0]
inline Flow decode(uint64_t pc, const uint8_t* code, const uint64_t* regs) {
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
    Flow f{regs[0]};
    const uint32_t kind = w >> 22 & 7u;
    if (w >> 30 != 0 || (w >> 29 & 1u) == 0 || (kind != 1 && kind != 2 && kind != 3 && kind != 5 && kind != 6)) return f;
    if (kind == 3 || (w >> 25 & 7u) != 0) { // conditional: the slot is executed if the branch is taken
        f.target = regs[0] + 4u;
        return f;
    }
    f.next = 0, f.target = regs[0] + 4u; // never
    if (w >> 28 & 1u) f.target = pc + static_cast<uint64_t>((kind & 3u) == 2u ? sign_extend(w & 0x3FFFFFu, 22) : sign_extend(w & 0x7FFFFu, 19)) * 4u;
    return f;
}

#elif defined(__hppa__)

// npc = regs[0], r1..r31, ipsw. The CPU knows the next address; a branch or any other instruction may annul the one there.
inline Flow decode(uint64_t pc, const uint8_t* code, const uint64_t* regs) {
    const uint64_t npc = regs[0], start = regs[31] & ~uint64_t{3}, bytes = regs[29] - KRNL_HPPA_RESTART;
    if (bytes < 64u && pc - start < bytes) return {start + bytes}; // stops in there would start it again and again
    if (regs[32] >> 21 & 1u) return {npc}; // annulled itself
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
#ifdef __LP64__
    using Addr = uint64_t;
#else
    using Addr = uint32_t;
#endif
    const auto reg = [&](uint32_t n) { return static_cast<Addr>(n ? regs[n] : 0u); };
    const auto here = static_cast<Addr>(pc) + 8u;
    const uint32_t op = w >> 26, x = w >> 16 & 31u, low = (w >> 2 & 1u) << 10 | (w >> 3 & 0x3FFu);
    const auto far = static_cast<Addr>(sign_extend((w & 1u) << 16 | x << 11 | low, 17)) * 4u;
    const bool annuls = w & 2u;
    Addr to = 0;
    if (op == 0x38u || op == 0x39u) { // be, ble
        to = reg(w >> 21 & 31u) + far;
    } else if (op == 0x3Au) {
        const uint32_t kind = w >> 13 & 7u;
        if ((kind == 6u || kind == 7u) && (w & (1u << 12))) { // PA 2.0 bve / bve,l
            to = reg(w >> 21 & 31u);
        } else {
            to = kind == 6u ? reg(w >> 21 & 31u) + (reg(x) << 3) : kind == 2u ? here + (reg(x) << 3) : here + far; // bv, blr, bl
        }
    } else if ((op & 0x34u) == 0x20u || (op & 0x3Cu) == 0x30u) { // compare, add, move or test, and branch
        const auto near = static_cast<Addr>(sign_extend((w & 1u) << 11 | low, 12)) * 4u;
        if (!annuls) return {npc};
        return {npc, w & 1u ? npc + 4u : here + near}; // annuls when it goes forward, or does not go back
    } else {
        return {npc, npc + 4u};
    }
    return annuls ? Flow{0, to & ~Addr{3}} : Flow{npc};
}

#elif defined(__aarch64__)

// Enough to find the end of a load-exclusive sequence; other branches are stepped by the CPU.
inline Flow decode(uint64_t pc, const uint8_t* code, const uint64_t*) {
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
    Flow f{pc + 4u};
    const bool exclusive = (w & 0x3F800000u) == 0x08000000u && !((w >> 21 & 1u) != 0 && w >> 31 == 0); // not casp
    f.locks = exclusive && (w >> 22 & 1u) != 0, f.stores = exclusive && !f.locks;
    if ((w & 0xFF000010u) == 0x54000000u || (w & 0x7E000000u) == 0x34000000u) // b.cond, cbz, cbnz
        f.target = pc + static_cast<uint64_t>(sign_extend(w >> 5 & 0x7FFFFu, 19)) * 4u;
    else if ((w & 0x7E000000u) == 0x36000000u) // tbz, tbnz
        f.target = pc + static_cast<uint64_t>(sign_extend(w >> 5 & 0x3FFFu, 14)) * 4u;
    else if ((w & 0xFC000000u) == 0x14000000u) // b
        f.next = 0, f.target = pc + static_cast<uint64_t>(sign_extend(w & 0x3FFFFFFu, 26)) * 4u;
    return f;
}

#elif defined(__arm__)

// Second operand of a data processing instruction, or the register offset of a load. DDI 0406C A5.2.4, A8.4
inline uint32_t shifted(uint32_t w, uint32_t rm, uint32_t rs, bool carry) {
    const uint32_t kind = w >> 5 & 3u;
    uint32_t n = w >> 7 & 31u;
    if (w & 0x10u) { // by a register
        n = rs & 255u;
        if (n == 0) return rm;
    } else if (n == 0) {
        if (kind == 0) return rm;
        if (kind == 3) return (carry ? 0x80000000u : 0u) | rm >> 1; // rrx
        n = 32;
    }
    if (kind == 3) return rm >> (n & 31u) | rm << (-n & 31u);
    if (kind == 2) return static_cast<uint32_t>(static_cast<int32_t>(rm) >> (n < 32u ? n : 31u));
    return n >= 32u ? 0u : kind ? rm >> n : rm << n;
}

// regs: r0..r15, cpsr. For ARM code: the bit that selects Thumb in the target of a jump is only cut off.
inline Flow decode(uint64_t pc, const uint8_t* code, const uint64_t* regs) {
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
    Flow f{pc + 4u};
    const uint32_t cond = w >> 28;
    const bool carry = regs[16] >> 29 & 1u;
    const auto reg = [&](uint32_t n) { return static_cast<uint32_t>(n == 15u ? pc + 8u : regs[n]); };
    if ((w & 0x0E000000u) == 0x0A000000u) { // b, bl
        const int64_t off = sign_extend(w & 0xFFFFFFu, 24) * 4;
        if (cond == 0xEu) f.next = 0;
        f.target = static_cast<uint64_t>(static_cast<int64_t>(pc) + 8 + off);
    } else if ((w & 0x0FFFFFF0u) == 0x012FFF10u || (w & 0x0FFFFFF0u) == 0x012FFF30u) { // bx, blx reg
        if (cond == 0xEu) f.next = 0;
        f.target = regs[w & 15u] & ~uint64_t{1};
    } else if (cond != 0xFu && (w & 0x0C50F000u) == 0x0410F000u && (w & 0x02000010u) != 0x02000010u) { // ldr pc
        if (cond == 0xEu) f.next = 0;
        const uint32_t off = w & 0x02000000u ? shifted(w, reg(w & 15u), 0, carry) : w & 0xFFFu;
        const uint32_t base = reg(w >> 16 & 15u);
        f.target_at = !(w & 1u << 24) ? base : w & 1u << 23 ? base + off : base - off;
    } else if (cond != 0xFu && (w & 0x0E108000u) == 0x08108000u) { // ldm, pop with pc, which is the highest
        if (cond == 0xEu) f.next = 0;
        const uint32_t base = reg(w >> 16 & 15u), size = 4u * static_cast<uint32_t>(__builtin_popcount(w & 0xFFFFu));
        const bool up = w & 1u << 23, before = w & 1u << 24;
        f.target_at = up ? base + size - (before ? 0u : 4u) : base - (before ? 4u : 0u);
    } else if (cond != 0xFu && (w & 0x0C00F000u) == 0x0000F000u && (w & 0x01800000u) != 0x01000000u &&
               (w & 0x02000090u) != 0x00000090u) { // mov, add ... with pc as the result
        if (cond == 0xEu) f.next = 0;
        const uint32_t turn = w >> 7 & 30u;
        const uint32_t b = w & 0x02000000u ? (w & 255u) >> turn | (w & 255u) << (-turn & 31u)
                                           : shifted(w, reg(w & 15u), reg(w >> 8 & 15u), carry);
        const uint32_t a = reg(w >> 16 & 15u);
        switch (w >> 21 & 15u) {
        case 0: f.target = a & b; break;
        case 1: f.target = a ^ b; break;
        case 2: f.target = a - b; break;
        case 3: f.target = b - a; break;
        case 4: f.target = a + b; break;
        case 5: f.target = a + b + carry; break;
        case 6: f.target = a - b - !carry; break;
        case 7: f.target = b - a - !carry; break;
        case 12: f.target = a | b; break;
        case 13: f.target = b; break;
        case 14: f.target = a & ~b; break;
        default: f.target = ~b; break;
        }
        f.target = static_cast<uint32_t>(f.target) & ~3u;
    } else if ((w & 0x0F900FF0u) == 0x01900F90u) { // ldrex*
        f.locks = true;
    } else if ((w & 0x0F900FF0u) == 0x01800F90u) { // strex*
        f.stores = true;
    }
    return f;
}

#elif defined(__powerpc__)

inline Flow decode(uint64_t pc, const uint8_t* code, const uint64_t*) {
    uint32_t w = 0;
    __builtin_memcpy(&w, code, sizeof(w));
    Flow f{pc + 4u};
    const uint32_t op = w >> 26, fn = w >> 1 & 0x3FFu;
    f.locks = op == 31 && (fn == 20 || fn == 84), f.stores = op == 31 && (fn == 150 || fn == 214); // lwarx, ldarx, stwcx., stdcx.
    if ((op == 16 || op == 18) && (w & 2u) == 0) {
        f.target = pc + static_cast<uint64_t>(op == 16 ? sign_extend(w & 0xFFFCu, 16) : sign_extend(w & 0x3FFFFFCu, 26));
        if (op == 18) f.next = 0;
    }
    return f;
}

#else

inline Flow decode(uint64_t pc, const uint8_t*, const uint64_t*) { return {pc + 1u}; }

#endif

} // namespace dbg
