// vrtl: x86 instructions, decoded for the interpreter and the JIT
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace vrtl {

enum Seg : uint8_t { kEs, kCs, kSs, kDs, kFs, kGs };

constexpr uint16_t kOp0F   = 0x100; // of the opcodes after 0Fh
constexpr uint16_t kOp0F38 = 0x300; // of the opcodes after 0Fh 38h (includes kOp0F)
constexpr uint16_t kOp0F3A = 0x500; // of the opcodes after 0Fh 3Ah (includes kOp0F)
constexpr size_t kMaxInsn = 15;
constexpr uint8_t kNoReg = 0xFF;

struct Insn {
    uint16_t op = 0;
    uint8_t len = 0;
    uint8_t size = 0;    // bytes of the operands
    uint8_t address = 0; // bytes of addresses
    uint8_t rep = 0;     // F2h or F3h
    bool p66 = false;    // 66h operand-size / SSE prefix
    bool rex = false;    // registers 4 to 7 are SPL to DIL
    uint8_t mod = 3, reg = 0, rm = 0;
    // The memory operand
    uint8_t base = kNoReg, index = kNoReg, scale = 0;
    Seg seg = kDs;
    bool rip = false; // relative to the next instruction
    int64_t disp = 0;
    int64_t imm = 0; // sign extended
    uint8_t disp_bytes = 0, imm_bytes = 0; // in the code; the immediate is last, the displacement before it

    bool mmx() const { // or one without registers of the kind
        return (op & kOp0F) && !p66 && !rep && (((op & 0xFFu) >= 0x60 && (op & 0xFFu) < 0x80) || (op & 0xFFu) >= 0xD0 || (op & 0xFEu) == 0xC4 || (op & 0xFFu) == 0x2A || (op & 0xFEu) == 0x2C);
    }
    bool xmm() const { // or one without registers of the kind
        const uint32_t n = op & 0xFFu;
        return op >= kOp0F38 || ((op & kOp0F) && ((n & 0xF8u) == 0x10 || (n & 0xF8u) == 0x28 || (n >= 0x50 && n < 0x80) || n == 0xC2 || (n >= 0xC4 && n < 0xC7) || n >= 0xD0));
    }
    bool touches_x87() const { return (op >= 0xD8 && op <= 0xDF) || (op & kOp0F); }
    bool same_form(const Insn& o) const { // all but the values of these
        Insn n = o;
        n.disp = disp, n.imm = imm;
        return *this == n;
    }
    bool operator==(const Insn&) const = default;
};

constexpr int64_t extend(uint64_t v, uint32_t bytes) {
    if (!bytes) return 0;
    if (bytes >= 8u) return static_cast<int64_t>(v);
    const uint32_t unused = 64u - bytes * 8u;
    return static_cast<int64_t>(v << unused) >> unused;
}

// Decodes the instruction in the n bytes at p of code with addresses of mode (2, 4 or 8) bytes.
// False if they are too few or it is none of those that the interpreter knows.
bool decode(const uint8_t* p, size_t n, uint8_t mode, Insn& in);

} // namespace vrtl
