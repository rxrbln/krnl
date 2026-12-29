// IA-64 128-bit bundle and 41-bit instruction decoder for VT-i MMIO & privileged-instruction emulation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hal::ia64_vti {

enum class SlotUnit : uint8_t {
    kNone = 0,
    kM,
    kI,
    kB,
    kF,
    kL,
    kX,
};

// Extract the 41-bit instruction word for slot 0, 1, or 2 from a 128-bit IA-64 bundle.
inline uint64_t bundle_slot(uint64_t lo, uint64_t hi, uint8_t slot) {
    constexpr uint64_t kMask41 = (1ULL << 41) - 1ULL;
    switch (slot) {
    case 0: return (lo >> 5) & kMask41;
    case 1: return ((lo >> 46) | (hi << 18)) & kMask41;
    case 2: return (hi >> 23) & kMask41;
    default: return 0ULL;
    }
}

// Return the execution unit type of slot 0..2 for the 5-bit bundle template lo[4:0].
inline SlotUnit bundle_slot_unit(uint64_t lo, uint8_t slot) {
    if (slot > 2u) return SlotUnit::kNone;
    static constexpr SlotUnit kTable[16][3] = {
        /* 0x00/0x01 */ {SlotUnit::kM, SlotUnit::kI, SlotUnit::kI},
        /* 0x02/0x03 */ {SlotUnit::kM, SlotUnit::kI, SlotUnit::kI},
        /* 0x04/0x05 */ {SlotUnit::kM, SlotUnit::kL, SlotUnit::kX},
        /* 0x06/0x07 */ {SlotUnit::kNone, SlotUnit::kNone, SlotUnit::kNone},
        /* 0x08/0x09 */ {SlotUnit::kM, SlotUnit::kM, SlotUnit::kI},
        /* 0x0A/0x0B */ {SlotUnit::kM, SlotUnit::kM, SlotUnit::kI},
        /* 0x0C/0x0D */ {SlotUnit::kM, SlotUnit::kF, SlotUnit::kI},
        /* 0x0E/0x0F */ {SlotUnit::kM, SlotUnit::kM, SlotUnit::kF},
        /* 0x10/0x11 */ {SlotUnit::kM, SlotUnit::kI, SlotUnit::kB},
        /* 0x12/0x13 */ {SlotUnit::kM, SlotUnit::kB, SlotUnit::kB},
        /* 0x14/0x15 */ {SlotUnit::kNone, SlotUnit::kNone, SlotUnit::kNone},
        /* 0x16/0x17 */ {SlotUnit::kB, SlotUnit::kB, SlotUnit::kB},
        /* 0x18/0x19 */ {SlotUnit::kM, SlotUnit::kM, SlotUnit::kB},
        /* 0x1A/0x1B */ {SlotUnit::kNone, SlotUnit::kNone, SlotUnit::kNone},
        /* 0x1C/0x1D */ {SlotUnit::kM, SlotUnit::kF, SlotUnit::kB},
        /* 0x1E/0x1F */ {SlotUnit::kNone, SlotUnit::kNone, SlotUnit::kNone},
    };
    return kTable[(lo & 0x1Fu) >> 1][slot];
}

// ============================================================================
// MMIO Load / Store / Semaphore Decoder (M-unit opcodes 4 and 5)
// ============================================================================
enum class MmioKind : uint8_t {
    kNone = 0,
    kLoad,
    kStore,
    kXchg,
    kCmpxchg,
};

struct DecodedMmio {
    MmioKind kind = MmioKind::kNone;
    uint8_t  qp = 0;         // qualifying predicate [0..63]
    uint8_t  size = 0;       // 1, 2, 4, or 8 bytes
    uint8_t  val_reg = 0;    // dst GR for load/xchg/cmpxchg (r1), src GR for store (r2)
    uint8_t  xchg_reg = 0;   // store operand GR for xchg/cmpxchg (r2)
    uint8_t  base_reg = 0;   // base address GR (r3)
    uint8_t  post_reg = 0;   // register post-increment GR (r2) when has_reg_inc
    bool     has_imm_inc = false;
    bool     has_reg_inc = false;
    int32_t  imm_inc = 0;    // sign-extended 9-bit immediate post-increment
};

inline int32_t sign_ext9(uint32_t v) {
    v &= 0x1FFu;
    return (v & 0x100u) ? static_cast<int32_t>(v | ~0x1FFu) : static_cast<int32_t>(v);
}

inline bool decode_mmio_insn(uint64_t lo, uint64_t hi, uint8_t slot, DecodedMmio& out) {
    out = DecodedMmio{};
    if (bundle_slot_unit(lo, slot) != SlotUnit::kM) return false;
    const uint64_t inst = bundle_slot(lo, hi, slot);
    const uint8_t op = static_cast<uint8_t>((inst >> 37) & 0xFu);
    if (op != 4u && op != 5u) return false;

    const uint8_t x6_m = static_cast<uint8_t>((inst >> 30) & 0x3Fu);
    const uint8_t x_bit = static_cast<uint8_t>((inst >> 27) & 1u);
    const uint8_t m_bit = static_cast<uint8_t>((inst >> 36) & 1u);
    const uint8_t qp = static_cast<uint8_t>(inst & 0x3Fu);
    const uint8_t r1 = static_cast<uint8_t>((inst >> 6) & 0x7Fu);
    const uint8_t r2 = static_cast<uint8_t>((inst >> 13) & 0x7Fu);
    const uint8_t r3 = static_cast<uint8_t>((inst >> 20) & 0x7Fu);

    out.qp = qp;
    out.base_reg = r3;

    // Semaphores: op == 4, x_bit == 1
    if (op == 4u && x_bit == 1u) {
        if (x6_m <= 0x07u) {
            out.kind = MmioKind::kCmpxchg;
            out.size = static_cast<uint8_t>(1u << (x6_m & 3u));
            out.val_reg = r1;
            out.xchg_reg = r2;
            return true;
        }
        if (x6_m >= 0x08u && x6_m <= 0x0Bu) {
            out.kind = MmioKind::kXchg;
            out.size = static_cast<uint8_t>(1u << (x6_m & 3u));
            out.val_reg = r1;
            out.xchg_reg = r2;
            return true;
        }
        return false;
    }

    // Integer loads: x6_m in 0x00..0x17, 0x1B (ld8.fill), 0x20..0x2B
    const bool is_load = (x6_m <= 0x17u) || (x6_m == 0x1Bu) || (x6_m >= 0x20u && x6_m <= 0x2Bu);
    if (is_load) {
        out.kind = MmioKind::kLoad;
        out.size = (x6_m == 0x1Bu) ? 8u : static_cast<uint8_t>(1u << (x6_m & 3u));
        out.val_reg = r1;
        if (op == 4u && m_bit == 1u) {
            out.has_reg_inc = true;
            out.post_reg = r2;
        } else if (op == 5u) {
            out.has_imm_inc = true;
            out.imm_inc = sign_ext9((static_cast<uint32_t>(m_bit) << 8) | (static_cast<uint32_t>(x_bit) << 7) | r2);
        }
        return true;
    }

    // Integer stores: x6_m in 0x30..0x37, 0x3B (st8.spill)
    const bool is_store = (x6_m >= 0x30u && x6_m <= 0x37u) || (x6_m == 0x3Bu);
    if (is_store) {
        out.kind = MmioKind::kStore;
        out.size = (x6_m == 0x3Bu) ? 8u : static_cast<uint8_t>(1u << (x6_m & 3u));
        out.val_reg = r2;
        if (op == 5u) {
            out.has_imm_inc = true;
            out.imm_inc = sign_ext9((static_cast<uint32_t>(m_bit) << 8) | (static_cast<uint32_t>(x_bit) << 7) | r1);
        }
        return true;
    }

    return false;
}

// ============================================================================
// Privileged / Virtualized Instruction Decoder (M-unit & B-unit & Break)
// ============================================================================
enum class PrivOp : uint8_t {
    kNone = 0,
    kBreak,
    kSsm,
    kRsm,
    kSum,
    kRum,
    kMovToCr,
    kMovFromCr,
    kMovToRr,
    kMovFromRr,
    kMovToPkr,
    kMovFromPkr,
    kMovToPsrL,
    kMovFromPsr,
    kMovToPsrUm,
    kMovFromPsrUm,
    kMovToAr,
    kMovFromAr,
    kMovFromCpuid,
    kItcD,
    kItcI,
    kItrD,
    kItrI,
    kPtcE,
    kPtcL,
    kPtcG,
    kPtcGa,
    kPtrD,
    kPtrI,
    kThash,
    kTtag,
    kTpa,
    kTak,
    kFc,
    kRfi,
    kBsw0,
    kBsw1,
    kCover,
    kVmsw0,
    kVmsw1,
};

struct DecodedPriv {
    PrivOp   op = PrivOp::kNone;
    uint8_t  qp = 0;
    uint8_t  r1 = 0;
    uint8_t  r2 = 0;
    uint8_t  r3 = 0; // also cr3 / ar3
    uint32_t imm = 0;
};

inline bool decode_priv_insn(uint64_t lo, uint64_t hi, uint8_t slot, DecodedPriv& out) {
    out = DecodedPriv{};
    const SlotUnit unit = bundle_slot_unit(lo, slot);
    if (unit == SlotUnit::kNone) return false;
    const uint64_t inst = bundle_slot(lo, hi, slot);
    const uint8_t op = static_cast<uint8_t>((inst >> 37) & 0xFu);
    const uint8_t x3 = static_cast<uint8_t>((inst >> 33) & 0x7u);
    const uint8_t x6 = static_cast<uint8_t>((inst >> 27) & 0x3Fu);
    const uint8_t x4 = static_cast<uint8_t>((inst >> 27) & 0xFu);
    out.qp = static_cast<uint8_t>(inst & 0x3Fu);
    out.r1 = static_cast<uint8_t>((inst >> 6) & 0x7Fu);
    out.r2 = static_cast<uint8_t>((inst >> 13) & 0x7Fu);
    out.r3 = static_cast<uint8_t>((inst >> 20) & 0x7Fu);

    if (unit == SlotUnit::kM) {
        if (op == 0u && x3 == 0u) {
            if (x6 == 0x00u) {
                out.op = PrivOp::kBreak;
                out.imm = static_cast<uint32_t>((((inst >> 36) & 1ULL) << 20) | ((inst >> 6) & 0xFFFFFULL));
                return true;
            }
            if (x4 >= 0x04u && x4 <= 0x07u) {
                out.imm = static_cast<uint32_t>((((inst >> 36) & 1ULL) << 23) |
                                                (((inst >> 31) & 3ULL) << 21) |
                                                ((inst >> 6) & 0x1FFFFFULL));
                if (x4 == 0x04u) out.op = PrivOp::kSum;
                else if (x4 == 0x05u) out.op = PrivOp::kRum;
                else if (x4 == 0x06u) out.op = PrivOp::kSsm;
                else out.op = PrivOp::kRsm;
                return true;
            }
            return false;
        }
        if (op == 1u && x3 == 0u) {
            switch (x6) {
            case 0x00u: out.op = PrivOp::kMovToRr;      return true;
            case 0x03u: out.op = PrivOp::kMovToPkr;     return true;
            case 0x09u: out.op = PrivOp::kPtcL;         return true;
            case 0x0Au: out.op = PrivOp::kPtcG;         return true;
            case 0x0Bu: out.op = PrivOp::kPtcGa;        return true;
            case 0x0Cu: out.op = PrivOp::kPtrD;         return true;
            case 0x0Du: out.op = PrivOp::kPtrI;         return true;
            case 0x0Eu: out.op = PrivOp::kItrD;         return true;
            case 0x0Fu: out.op = PrivOp::kItrI;         return true;
            case 0x10u: out.op = PrivOp::kMovFromRr;    return true;
            case 0x13u: out.op = PrivOp::kMovFromPkr;   return true;
            case 0x17u: out.op = PrivOp::kMovFromCpuid; return true;
            case 0x1Au: out.op = PrivOp::kThash;        return true;
            case 0x1Bu: out.op = PrivOp::kTtag;         return true;
            case 0x1Eu: out.op = PrivOp::kTpa;          return true;
            case 0x1Fu: out.op = PrivOp::kTak;          return true;
            case 0x21u: out.op = PrivOp::kMovFromPsrUm; return true;
            case 0x22u: out.op = PrivOp::kMovFromAr;    return true;
            case 0x24u: out.op = PrivOp::kMovFromCr;    return true;
            case 0x25u: out.op = PrivOp::kMovFromPsr;   return true;
            case 0x29u: out.op = PrivOp::kMovToPsrUm;   return true;
            case 0x2Au: out.op = PrivOp::kMovToAr;      return true;
            case 0x2Cu: out.op = PrivOp::kMovToCr;      return true;
            case 0x2Du: out.op = PrivOp::kMovToPsrL;    return true;
            case 0x2Eu: out.op = PrivOp::kItcD;         return true;
            case 0x2Fu: out.op = PrivOp::kItcI;         return true;
            case 0x30u: out.op = PrivOp::kFc;           return true;
            case 0x34u: out.op = PrivOp::kPtcE;         return true;
            default: return false;
            }
        }
        return false;
    }

    if (unit == SlotUnit::kB) {
        if (op == 0u && x3 == 0u) {
            switch (x6) {
            case 0x00u:
                out.op = PrivOp::kBreak;
                out.imm = static_cast<uint32_t>((((inst >> 36) & 1ULL) << 20) | ((inst >> 6) & 0xFFFFFULL));
                return true;
            case 0x02u: out.op = PrivOp::kCover;  return true;
            case 0x08u: out.op = PrivOp::kRfi;    return true;
            case 0x0Cu: out.op = PrivOp::kBsw0;   return true;
            case 0x0Du: out.op = PrivOp::kBsw1;   return true;
            case 0x18u: out.op = PrivOp::kVmsw0;  return true;
            case 0x19u: out.op = PrivOp::kVmsw1;  return true;
            default: return false;
            }
        }
        return false;
    }

    if ((unit == SlotUnit::kI || unit == SlotUnit::kF || unit == SlotUnit::kX) && op == 0u && x3 == 0u && x6 == 0x00u) {
        out.op = PrivOp::kBreak;
        out.imm = static_cast<uint32_t>((((inst >> 36) & 1ULL) << 20) | ((inst >> 6) & 0xFFFFFULL));
        return true;
    }

    return false;
}

} // namespace hal::ia64_vti
