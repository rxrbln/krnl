// AMD R600/R700 shader core model (SQ control flow, ALU, texture and vertex fetch) for host tests
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Written from the AMD R600 / R700 ISA and R6xx 3D register documents. Float model: denormal inputs
// and outputs flush to zero, round to nearest even, transcendental approximations are computed
// exactly in double precision and rounded once; non-IEEE MUL, MULADD and DOT4 treat 0 * x as 0.
#pragma once

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "abi/endian.h"
#include "tiling.h"

namespace emu::r600 {

enum class Family { kR600, kR700 }; // R600, RV610/630/670/620/635, RS780/880 = kR600; RV770/730/710/740 = kR700

struct Mem {
    // kTextureDisp, kTextureNonDisp: tiled textures of TILE_TYPE 0 and 1
    enum Kind { kInstruction, kConstant, kVertex, kTexture, kTextureDisp, kTextureNonDisp };
    std::function<uint8_t*(uint64_t addr, uint64_t bytes)> at;  // nullptr = fault
    // optional: every read the shader core makes; helper: for a helper pixel, whose result is discarded
    std::function<void(Kind, uint64_t addr, uint64_t bytes, bool helper)> read;
};

struct Stage {
    Family family = Family::kR600;
    bool pixel = false;
    uint64_t start = 0;     // SQ_PGM_START_* in bytes
    uint64_t fetch_start = 0;   // SQ_PGM_START_FS in bytes
    uint32_t gprs = 0;      // NUM_GPRS
    uint32_t stack = 0;     // STACK_SIZE in entries
    uint32_t clause_temps = 0;  // NUM_CLAUSE_TEMP_GPRS (SQ_GPR_RESOURCE_MGMT_1)
    uint32_t wave = 64;     // physical thread-group width (16, 32, 64), sets subentries per stack entry
    bool dx9_consts = true;     // SQ_CONFIG.DX9_CONSTS
    bool alu_prefer_vector = false; // SQ_CONFIG.ALU_INST_PREFER_VECTOR
    bool dx10_clamp = false;    // SQ_CONFIG.DX10_CLAMP
    bool cube_wrap = false;     // TA_CNTL_AUX.DISABLE_CUBE_WRAP clear: cube maps filter across faces
    Tiling tiling; // GB_TILING_CONFIG: mip layout and alignment
    const uint32_t* cfile = nullptr;    // DX9: 256 x 4 dwords
    const uint64_t* cbuf = nullptr;     // DX10: 16 constant buffer byte addresses (SQ_ALU_CONST_CACHE_*)
    const uint32_t* cbuf_size = nullptr;    // 16 SQ_ALU_CONST_BUFFER_SIZE_* values (16-constant lines)
    const uint32_t* loop_const = nullptr;   // 32 SQ_LOOP_CONST_* dwords of this stage
    uint32_t bool_const = 0;        // SQ_BOOL_CONST_* of this stage
    uint32_t base_vtx = 0;          // SQ_VTX_BASE_VTX_LOC
    uint32_t start_inst = 0;        // SQ_VTX_START_INST_LOC
    // Resource, sampler and border tables start at the stage base and are indexed by RESOURCE_ID,
    // BUFFER_ID and SAMPLER_ID directly; UNVERIFIED stage bases (mesa r600d.h:3823 and r600 sampler
    // setup): resources PS 0, VS 160, FS 320, GS 336; samplers PS 0, VS 18, GS 36
    const uint32_t* res = nullptr;      // SQ_TEX_RESOURCE / SQ_VTX_CONSTANT, 7 dwords each
    uint32_t nres = 0;
    const uint32_t* fetch_res = nullptr;    // resources of VTX clauses inside the fetch shader (CALL_FS)
    uint32_t nfetch_res = 0;
    const uint32_t* samp = nullptr;     // SQ_TEX_SAMPLER_WORD0-2, 3 dwords each
    uint32_t nsamp = 0;
    const uint32_t* border = nullptr;   // TD_*_SAMPLER*_BORDER_RED..ALPHA, 4 dwords per sampler
    uint64_t max_cf = 1u << 22;     // executed CF instruction limit, guards endless loops
    bool size_faults = false;       // a VTX fetch beyond the resource SIZE is an error, not a zero read
    Mem mem;
    std::function<void(uint32_t type, uint32_t array_base, uint32_t lane, const uint32_t v[4],
        uint32_t comp_mask)> exp;
    // MEM_STREAM0-3 of a vertex shader: value of lane to dword `dword` of its vertex in stream buffer `buffer`
    std::function<void(uint32_t buffer, uint32_t dword, uint32_t lane, uint32_t value)> stream;
    bool es = false, gs = false; // a VS before a geometry shader (export shader), a geometry shader
    // MEM_RING of an ES or GS: the components in mask of v to dword `dword` of the lane's ring item
    std::function<void(uint32_t dword, uint32_t lane, const uint32_t v[4], uint32_t mask)> ring;
    // EMIT_VERTEX (emit), CUT_VERTEX (cut) or EMIT_CUT_VERTEX (both) of a GS lane
    std::function<void(uint32_t lane, bool emit, bool cut)> emit;
    // optional: the texels of every TEX instruction, in place of the resources
    std::function<bool(uint32_t res, uint32_t samp, uint32_t lane, float out[4])> tex_override;
    // optional: whether the CB compressed the multisampled colour at this base since its last SPECIAL_EXPAND_SAMPLES
    std::function<bool(uint64_t base)> ms_compressed;
    std::function<void(const std::string&)> error;
};

// Pixel stages: lane 4q+0..3 is the top-left, top-right, bottom-left, bottom-right pixel of quad q
struct Lanes {
    uint32_t n = 0;
    std::vector<uint32_t> gpr;  // n * 128 * 4
    std::vector<uint8_t> active;    // covered pixel / valid vertex
    void resize(uint32_t lanes) { n = lanes; gpr.assign(size_t{lanes} * 128 * 4, 0); active.assign(lanes, 1); }
    uint32_t* reg(uint32_t lane, uint32_t r) { return &gpr[(size_t{lane} * 128 + r) * 4]; }
};

namespace sqi {

inline float uf(uint32_t u) { return std::bit_cast<float>(u); }
inline uint32_t fu(float f) { return std::bit_cast<uint32_t>(f); }
inline uint32_t bf(uint32_t v, unsigned lo, unsigned n) { return (v >> lo) & ((n >= 32) ? ~0u : ((1u << n) - 1)); }
inline float ftz(float f) { return std::fpclassify(f) == FP_SUBNORMAL ? std::copysign(0.0f, f) : f; }
constexpr float kMaxFloat = std::numeric_limits<float>::max();
constexpr uint32_t kOne = 0x3f800000;

inline std::string hex(uint64_t v)
{
    char b[24];
    snprintf(b, sizeof(b), "0x%llx", (unsigned long long)v);
    return b;
}

inline float half_to_float(uint32_t h)
{
    uint32_t s = (h >> 15) & 1, e = (h >> 10) & 31, m = h & 1023;
    float v;
    if (e == 0)
        v = std::ldexp(float(m), -24);
    else if (e == 31)
        v = m ? std::numeric_limits<float>::quiet_NaN() : std::numeric_limits<float>::infinity();
    else
        v = std::ldexp(float(m | 1024), int(e) - 25);
    return s ? -v : v;
}

inline float srgb_to_linear(float c)
{
    return c <= 0.04045f ? c / 12.92f : float(std::pow((c + 0.055) / 1.055, 2.4));
}

struct Abort {};

// ALU opcode properties
constexpr uint32_t kTrans = 1, kVector = 2, kReduce = 4, kPred = 8, kKill = 16, kMova = 32, kFloat = 64, kPush = 128,
    kNoModel = 256;

struct OpInfo {
    const char* name;
    uint32_t nsrc;
    uint32_t flags;
};

inline OpInfo op_info(bool op3, uint32_t op, Family fam)
{
    const bool r7 = fam == Family::kR700;
    if (op3) {
        switch (op) {
        case 8: case 9: case 10: case 11: return {"MULADD_64", 3, kVector | kNoModel};
        case 12: return {"MUL_LIT", 3, kTrans | kFloat};
        case 13: return {"MUL_LIT_M2", 3, kTrans | kFloat};
        case 14: return {"MUL_LIT_M4", 3, kTrans | kFloat};
        case 15: return {"MUL_LIT_D2", 3, kTrans | kFloat};
        case 16: return {"MULADD", 3, kFloat};
        case 17: return {"MULADD_M2", 3, kFloat};
        case 18: return {"MULADD_M4", 3, kFloat};
        case 19: return {"MULADD_D2", 3, kFloat};
        case 20: return {"MULADD_IEEE", 3, kFloat};
        case 21: return {"MULADD_IEEE_M2", 3, kFloat};
        case 22: return {"MULADD_IEEE_M4", 3, kFloat};
        case 23: return {"MULADD_IEEE_D2", 3, kFloat};
        case 24: return {"CNDE", 3, kFloat};
        case 25: return {"CNDGT", 3, kFloat};
        case 26: return {"CNDGE", 3, kFloat};
        case 28: return {"CNDE_INT", 3, 0};
        case 29: return {"CNDGT_INT", 3, 0};
        case 30: return {"CNDGE_INT", 3, 0};
        }
        return {nullptr, 0, 0};
    }
    const uint32_t shift = r7 ? 0 : kTrans;
    switch (op) {
    case 0: return {"ADD", 2, kFloat};
    case 1: return {"MUL", 2, kFloat};
    case 2: return {"MUL_IEEE", 2, kFloat};
    case 3: return {"MAX", 2, kFloat};
    case 4: return {"MIN", 2, kFloat};
    case 5: return {"MAX_DX10", 2, kFloat};
    case 6: return {"MIN_DX10", 2, kFloat};
    case 7: return {"FREXP_64", 1, kVector | kNoModel};
    case 8: return {"SETE", 2, kFloat};
    case 9: return {"SETGT", 2, kFloat};
    case 10: return {"SETGE", 2, kFloat};
    case 11: return {"SETNE", 2, kFloat};
    case 12: return {"SETE_DX10", 2, 0};
    case 13: return {"SETGT_DX10", 2, 0};
    case 14: return {"SETGE_DX10", 2, 0};
    case 15: return {"SETNE_DX10", 2, 0};
    case 16: return {"FRACT", 1, kFloat};
    case 17: return {"TRUNC", 1, kFloat};
    case 18: return {"CEIL", 1, kFloat};
    case 19: return {"RNDNE", 1, kFloat};
    case 20: return {"FLOOR", 1, kFloat};
    case 21: return {"MOVA", 1, kVector | kMova};
    case 22: return {"MOVA_FLOOR", 1, kVector | kMova};
    case 23: return {"ADD_64", 2, kVector | kNoModel};
    case 24: return {"MOVA_INT", 1, kVector | kMova};
    case 25: return {"MOV", 1, kFloat};
    case 26: return {"NOP", 0, 0};
    case 27: return {"MUL_64", 2, kVector | kNoModel};
    case 28: return {"FLT64_TO_FLT32", 1, kVector | kNoModel};
    case 29: return {"FLT32_TO_FLT64", 1, kVector | kNoModel};
    case 30: return {"PRED_SETGT_UINT", 2, kPred};
    case 31: return {"PRED_SETGE_UINT", 2, kPred};
    case 32: return {"PRED_SETE", 2, kPred};
    case 33: return {"PRED_SETGT", 2, kPred};
    case 34: return {"PRED_SETGE", 2, kPred};
    case 35: return {"PRED_SETNE", 2, kPred};
    case 36: return {"PRED_SET_INV", 1, kPred};
    case 37: return {"PRED_SET_POP", 2, kPred};
    case 38: return {"PRED_SET_CLR", 0, kPred};
    case 39: return {"PRED_SET_RESTORE", 1, kPred};
    case 40: return {"PRED_SETE_PUSH", 2, kPred | kPush};
    case 41: return {"PRED_SETGT_PUSH", 2, kPred | kPush};
    case 42: return {"PRED_SETGE_PUSH", 2, kPred | kPush};
    case 43: return {"PRED_SETNE_PUSH", 2, kPred | kPush};
    case 44: return {"KILLE", 2, kKill};
    case 45: return {"KILLGT", 2, kKill};
    case 46: return {"KILLGE", 2, kKill};
    case 47: return {"KILLNE", 2, kKill};
    case 48: return {"AND_INT", 2, 0};
    case 49: return {"OR_INT", 2, 0};
    case 50: return {"XOR_INT", 2, 0};
    case 51: return {"NOT_INT", 1, 0};
    case 52: return {"ADD_INT", 2, 0};
    case 53: return {"SUB_INT", 2, 0};
    case 54: return {"MAX_INT", 2, 0};
    case 55: return {"MIN_INT", 2, 0};
    case 56: return {"MAX_UINT", 2, 0};
    case 57: return {"MIN_UINT", 2, 0};
    case 58: return {"SETE_INT", 2, 0};
    case 59: return {"SETGT_INT", 2, 0};
    case 60: return {"SETGE_INT", 2, 0};
    case 61: return {"SETNE_INT", 2, 0};
    case 62: return {"SETGT_UINT", 2, 0};
    case 63: return {"SETGE_UINT", 2, 0};
    case 64: return {"KILLGT_UINT", 2, kKill};
    case 65: return {"KILLGE_UINT", 2, kKill};
    case 66: return {"PRED_SETE_INT", 2, kPred};
    case 67: return {"PRED_SETGT_INT", 2, kPred};
    case 68: return {"PRED_SETGE_INT", 2, kPred};
    case 69: return {"PRED_SETNE_INT", 2, kPred};
    case 70: return {"KILLE_INT", 2, kKill};
    case 71: return {"KILLGT_INT", 2, kKill};
    case 72: return {"KILLGE_INT", 2, kKill};
    case 73: return {"KILLNE_INT", 2, kKill};
    case 74: return {"PRED_SETE_PUSH_INT", 2, kPred | kPush};
    case 75: return {"PRED_SETGT_PUSH_INT", 2, kPred | kPush};
    case 76: return {"PRED_SETGE_PUSH_INT", 2, kPred | kPush};
    case 77: return {"PRED_SETNE_PUSH_INT", 2, kPred | kPush};
    case 78: return {"PRED_SETLT_PUSH_INT", 2, kPred | kPush};
    case 79: return {"PRED_SETLE_PUSH_INT", 2, kPred | kPush};
    case 80: return {"DOT4", 2, kVector | kReduce | kFloat};
    case 81: return {"DOT4_IEEE", 2, kVector | kReduce | kFloat};
    case 82: return {"CUBE", 2, kVector | kReduce | kFloat};
    case 83: return {"MAX4", 1, kVector | kReduce | kFloat};
    case 96: return {"MOVA_GPR_INT", 1, kTrans | kMova | kNoModel};
    case 97: return {"EXP_IEEE", 1, kTrans | kFloat};
    case 98: return {"LOG_CLAMPED", 1, kTrans | kFloat};
    case 99: return {"LOG_IEEE", 1, kTrans | kFloat};
    case 100: return {"RECIP_CLAMPED", 1, kTrans | kFloat};
    case 101: return {"RECIP_FF", 1, kTrans | kFloat};
    case 102: return {"RECIP_IEEE", 1, kTrans | kFloat};
    case 103: return {"RECIPSQRT_CLAMPED", 1, kTrans | kFloat};
    case 104: return {"RECIPSQRT_FF", 1, kTrans | kFloat};
    case 105: return {"RECIPSQRT_IEEE", 1, kTrans | kFloat};
    case 106: return {"SQRT_IEEE", 1, kTrans | kFloat};
    case 107: return {"FLT_TO_INT", 1, kTrans};
    case 108: return {"INT_TO_FLT", 1, kTrans | kFloat};
    case 109: return {"UINT_TO_FLT", 1, kTrans | kFloat};
    case 110: return {"SIN", 1, kTrans | kFloat};
    case 111: return {"COS", 1, kTrans | kFloat};
    case 112: return {"ASHR_INT", 2, shift};
    case 113: return {"LSHR_INT", 2, shift};
    case 114: return {"LSHL_INT", 2, shift};
    case 115: return {"MULLO_INT", 2, kTrans};
    case 116: return {"MULHI_INT", 2, kTrans};
    case 117: return {"MULLO_UINT", 2, kTrans};
    case 118: return {"MULHI_UINT", 2, kTrans};
    case 119: return {"RECIP_INT", 1, kTrans | kNoModel};
    case 120: return {"RECIP_UINT", 1, kTrans};
    case 121: return {"FLT_TO_UINT", 1, kTrans};
    case 122: return {"LDEXP_64", 2, kVector | kNoModel};
    case 123: return {"FRACT_64", 1, kVector | kNoModel};
    case 124: return {"PRED_SETGT_64", 2, kVector | kNoModel};
    case 125: return {"PRED_SETE_64", 2, kVector | kNoModel};
    case 126: return {"PRED_SETGE_64", 2, kVector | kNoModel};
    }
    return {nullptr, 0, 0};
}

// Data formats shared by texture and vertex fetch; channel widths LSB first, X in the lowest bits
// UNVERIFIED: channel order convention from mesa src/gallium/drivers/r600/r600_formats.h and
// r600_state_common.c r600_translate_texformat (e.g. Z24S8 -> FMT_8_24 with depth in bits 23:0)
struct Fmt {
    uint32_t bytes = 0;
    uint32_t nch = 0;
    uint8_t w[4] = {};
    bool flt = false;   // IEEE float channels (16 or 32 bit)
    uint32_t bc = 0;    // 1..5 for BC1..BC5 4x4 blocks
    uint8_t pf = 0;     // 1: unsigned floats of a 5-bit exponent (10_11_11_FLOAT), 2: 5_9_9_9_SHAREDEXP
};

// Unsigned float of a 5-bit exponent (bias 15) and `m` mantissa bits (EXT_packed_float, R700 ISA FMT_10_11_11_FLOAT)
inline float ufloat_value(uint32_t v, uint32_t m)
{
    const uint32_t e = v >> m & 31, f = v & ((1u << m) - 1);
    if (e == 31)
        return f ? std::numeric_limits<float>::quiet_NaN() : std::numeric_limits<float>::infinity();
    return float(std::ldexp(e ? 1.0 + double(f) / double(1u << m) : double(f) / double(1u << m), e ? int(e) - 15 : -14));
}
// UNVERIFIED (rounding of the CB): to nearest even, negatives 0, beyond the largest finite value saturated
inline uint32_t ufloat_bits(double v, uint32_t m)
{
    const uint32_t max = (31u << m) - 1;
    if (std::isnan(v))
        return 31u << m | 1;
    if (!(v > 0))
        return 0;
    if (std::isinf(v))
        return 31u << m;
    int ex;
    std::frexp(v, &ex); // v = f * 2^ex, f in [0.5, 1)
    const int e = std::max(ex - 1, -14);
    const double q = std::nearbyint(std::ldexp(v, int(m) - e)); // the mantissa with its leading one
    uint64_t bits = e == -14 && q < double(1u << m) ? uint64_t(q) : (uint64_t(e + 15) << m) + uint64_t(q) - (uint64_t(1) << m);
    return uint32_t(std::min<uint64_t>(bits, max));
}

inline Fmt fmt_info(uint32_t f)
{
    auto m = [](uint32_t bytes, std::initializer_list<int> w, bool flt = false) {
        Fmt r;
        r.bytes = bytes;
        r.flt = flt;
        for (int x : w)
            r.w[r.nch++] = uint8_t(x);
        return r;
    };
    switch (f) {
    case 1: return m(1, {8});
    case 2: return m(1, {4, 4});
    case 3: return m(1, {2, 3, 3});
    case 5: return m(2, {16});
    case 6: return m(2, {16}, true);
    case 7: return m(2, {8, 8});
    case 8: return m(2, {5, 6, 5});
    case 9: return m(2, {5, 5, 6});
    case 10: return m(2, {5, 5, 5, 1});
    case 11: return m(2, {4, 4, 4, 4});
    case 12: return m(2, {1, 5, 5, 5});
    case 13: return m(4, {32});
    case 14: return m(4, {32}, true);
    case 15: return m(4, {16, 16});
    case 16: return m(4, {16, 16}, true);
    case 17: return m(4, {24, 8});
    case 19: return m(4, {8, 24});
    case 23: return m(4, {10, 11, 11});
    case 21: return m(4, {11, 11, 10});
    case 22: { Fmt r = m(4, {11, 11, 10}, true); r.pf = 1; return r; }
    case 24: { Fmt r = m(4, {10, 11, 11}, true); r.pf = 1; return r; }
    case 43: { Fmt r = m(4, {9, 9, 9, 5}); r.nch = 3; r.pf = 2; return r; }
    case 25: return m(4, {10, 10, 10, 2});
    case 26: return m(4, {8, 8, 8, 8});
    case 27: return m(4, {2, 10, 10, 10});
    case 28: return m(8, {32, 8, 24}, true); // X24_8_32_FLOAT: the float, then stencil; read through X only
    case 29: return m(8, {32, 32});
    case 30: return m(8, {32, 32}, true);
    case 31: return m(8, {16, 16, 16, 16});
    case 32: return m(8, {16, 16, 16, 16}, true);
    case 34: return m(16, {32, 32, 32, 32});
    case 35: return m(16, {32, 32, 32, 32}, true);
    case 44: return m(3, {8, 8, 8});
    case 45: return m(6, {16, 16, 16});
    case 46: return m(6, {16, 16, 16}, true);
    case 47: return m(12, {32, 32, 32});
    case 48: return m(12, {32, 32, 32}, true);
    case 49: { Fmt r; r.bytes = 8; r.nch = 4; r.bc = 1; return r; }
    case 50: { Fmt r; r.bytes = 16; r.nch = 4; r.bc = 2; return r; }
    case 51: { Fmt r; r.bytes = 16; r.nch = 4; r.bc = 3; return r; }
    case 52: { Fmt r; r.bytes = 8; r.nch = 1; r.bc = 4; return r; }
    case 53: { Fmt r; r.bytes = 16; r.nch = 2; r.bc = 5; return r; }
    }
    return {};
}

// NUM_FORMAT_ALL, FORMAT_COMP_* and SRF_MODE_ALL conversion of the raw element bytes to 4 dwords
struct Conv {
    uint32_t num = 0;       // 0 NORM, 1 INT, 2 SCALED
    uint32_t comp[4] = {};      // 0 unsigned, 1 signed, 2 unsigned biased
    uint32_t srf = 0;       // 0 ZERO_CLAMP_MINUS_ONE, 1 NO_ZERO
    bool degamma = false;
};

inline void byte_swap(uint8_t* p, uint32_t n, uint32_t mode)
{
    if (mode == 1)
        for (uint32_t i = 0; i + 1 < n; i += 2)
            std::swap(p[i], p[i + 1]);
    else if (mode == 2)
        for (uint32_t i = 0; i + 3 < n; i += 4) {
            std::swap(p[i], p[i + 3]);
            std::swap(p[i + 1], p[i + 2]);
        }
}

inline uint32_t one_for(const Conv& c) { return c.num == 1 ? 1u : kOne; }

// Returns false for an unsupported conversion, why says which
inline bool convert(const Fmt& f, const uint8_t* p, const Conv& c, uint32_t out[4], std::string& why)
{
    out[0] = out[1] = out[2] = 0;
    out[3] = one_for(c);
    if (f.pf == 2) { // three 9-bit mantissas, the exponent in bits 31:27 (bias 15, mantissas without a leading one)
        const uint32_t v = abi::rd_le32(p);
        for (uint32_t ch = 0; ch < 3; ++ch)
            out[ch] = fu(float(std::ldexp(double(v >> 9 * ch & 511), int(v >> 27) - 15 - 9)));
        out[3] = fu(1.0f);
        return true;
    }
    uint32_t bit = 0;
    for (uint32_t ch = 0; ch < f.nch; ++ch) {
        uint32_t w = f.w[ch];
        uint64_t raw = 0;
        for (uint32_t b = 0; b < w; ++b) {
            uint32_t pos = bit + b;
            raw |= uint64_t((p[pos / 8] >> (pos % 8)) & 1) << b;
        }
        bit += w;
        if (f.pf == 1) {
            out[ch] = fu(ufloat_value(uint32_t(raw), w - 5));
            continue;
        }
        if (f.flt) {
            out[ch] = w == 16 ? fu(half_to_float(uint32_t(raw))) : uint32_t(raw);
            continue;
        }
        if (c.comp[ch] == 2) {
            why = "FORMAT_COMP_UNSIGNED_BIASED is not modeled";
            return false;
        }
        bool sgn = c.comp[ch] == 1;
        int64_t sv = sgn && (raw >> (w - 1)) & 1 ? int64_t(raw) - (int64_t(1) << w) : int64_t(raw);
        if (c.num == 1) {
            out[ch] = uint32_t(sv);
        } else if (c.num == 2) {
            out[ch] = fu(float(sv));
        } else if (!sgn) {
            out[ch] = fu(float(double(raw) / double((w == 32) ? 4294967295.0 : double((1ull << w) - 1))));
        } else if (c.srf == 0) {
            double d = double(sv) / double((int64_t(1) << (w - 1)) - 1);
            out[ch] = fu(float(std::max(d, -1.0)));
        } else {
            out[ch] = fu(float((2.0 * double(sv) + 1.0) / double((uint64_t(1) << w) - 1)));
        }
    }
    // UNVERIFIED: FORCE_DEGAMMA applied to channels X..Z (mesa r600_state.c sets it for sRGB formats)
    if (c.degamma && !f.flt && c.num == 0)
        for (uint32_t ch = 0; ch < std::min(f.nch, 3u); ++ch)
            out[ch] = fu(srgb_to_linear(uf(out[ch])));
    return true;
}

inline void rgb565(uint32_t v, float c[3])
{
    c[0] = float((v >> 11) & 31) / 31.0f;
    c[1] = float((v >> 5) & 63) / 63.0f;
    c[2] = float(v & 31) / 31.0f;
}

// One channel of a BC4 block (as the BC3 alpha block, RGTC): unsigned, or signed with endpoints -127..127 (-128 is -1)
inline float bc4_channel(const uint8_t* b, uint32_t x, uint32_t y, bool sgn)
{
    const int32_t e0 = sgn ? int8_t(b[0]) : b[0], e1 = sgn ? int8_t(b[1]) : b[1];
    const double scale = sgn ? 127.0 : 255.0, lo = sgn ? -1.0 : 0.0;
    const double a0 = std::max(e0 / scale, lo), a1 = std::max(e1 / scale, lo);
    const uint64_t bits = abi::rd_le16(b + 2) | uint64_t(abi::rd_le32(b + 4)) << 16;
    const uint32_t i = (bits >> (3 * (y * 4 + x))) & 7;
    double v;
    if (i < 2)
        v = i ? a1 : a0;
    else if (e0 > e1)
        v = ((8 - i) * a0 + (i - 1) * a1) / 7;
    else
        v = i == 6 ? lo : i == 7 ? 1.0 : ((6 - i) * a0 + (i - 1) * a1) / 5;
    return float(v);
}

// BC1-5 texel (x, y) of a 4x4 block as RGBA floats (S3TC, RGTC); sgn: BC4/BC5 with FORMAT_COMP_SIGNED
inline void bc_texel(uint32_t kind, const uint8_t* b, uint32_t x, uint32_t y, float out[4], bool sgn = false)
{
    if (kind >= 4) {
        out[0] = bc4_channel(b, x, y, sgn), out[1] = kind == 5 ? bc4_channel(b + 8, x, y, sgn) : 0.0f;
        out[2] = 0.0f, out[3] = 1.0f;
        return;
    }
    const uint8_t* cb = kind == 1 ? b : b + 8;
    uint32_t c0 = abi::rd_le16(cb), c1 = abi::rd_le16(cb + 2);
    float e0[3], e1[3];
    rgb565(c0, e0);
    rgb565(c1, e1);
    uint32_t idx = (abi::rd_le32(cb + 4) >> (2 * (y * 4 + x))) & 3;
    bool four = kind != 1 || c0 > c1;
    out[3] = 1.0f;
    for (int i = 0; i < 3; ++i) {
        switch (idx) {
        case 0: out[i] = e0[i]; break;
        case 1: out[i] = e1[i]; break;
        case 2: out[i] = four ? (2 * e0[i] + e1[i]) / 3 : (e0[i] + e1[i]) / 2; break;
        default: out[i] = four ? (e0[i] + 2 * e1[i]) / 3 : 0.0f; break;
        }
    }
    if (kind == 1 && !four && idx == 3)
        out[3] = 0.0f;
    if (kind == 2) {
        uint32_t a = (b[(y * 4 + x) / 2] >> (4 * (x & 1))) & 15;
        out[3] = float(a) / 15.0f;
    } else if (kind == 3) {
        float a0 = b[0] / 255.0f, a1 = b[1] / 255.0f;
        uint64_t bits = abi::rd_le16(b + 2) | uint64_t(abi::rd_le32(b + 4)) << 16;
        uint32_t ai = (bits >> (3 * (y * 4 + x))) & 7;
        if (ai == 0)
            out[3] = a0;
        else if (ai == 1)
            out[3] = a1;
        else if (b[0] > b[1])
            out[3] = ((8 - ai) * a0 + (ai - 1) * a1) / 7;
        else if (ai == 6)
            out[3] = 0.0f;
        else if (ai == 7)
            out[3] = 1.0f;
        else
            out[3] = ((6 - ai) * a0 + (ai - 1) * a1) / 5;
    }
}

// Lane states of ISA 3.6.1
constexpr uint8_t kActive = 0, kBranch = 1, kContinue = 2, kBreak = 3;

struct Loop {
    bool on = false;
    bool dx10 = false;
    bool no_al = false;
    uint32_t count = 0;
    int32_t al = 0;
    int32_t inc = 0;
    uint64_t iterations = 0;
};

enum class Ek { kPush, kPushWqm, kLoop, kCall };

struct Entry {
    Ek kind = Ek::kPush;
    std::vector<uint8_t> st;
    Loop loop;
    uint64_t ret_base = 0;
    uint32_t ret_pc = 0;
    uint32_t call_depth = 0;
    bool fetch = false;
};

struct Src {
    uint32_t sel = 0, chan = 0;
    bool rel = false, neg = false, abs = false;
};

struct Ins {
    bool op3 = false;
    uint32_t op = 0;
    OpInfo info{};
    Src src[3];
    uint32_t dst = 0, elem = 0;
    bool dst_rel = false, clamp = false, wmask = false, uem = false, up = false, last = false;
    uint32_t omod = 0, bs = 0, index_mode = 0, pred_sel = 0;
    uint32_t slot = 0;
};

// Resource and sampler views
struct TexRes {
    uint32_t dim, tile_mode, tile_type, pitch, width, height, depth, format;
    uint64_t base, mip;
    Conv conv;
    uint32_t endian, sel[4], base_level, last_level, base_array, last_array, type;
};

struct Sampler {
    uint32_t clamp[3], mag, min, zf, mip, border_type, compare;
    float min_lod, max_lod, bias;
};

class Machine {
public:
    Machine(const Stage& st, Lanes& ln) : s(st), l(ln) {}

    void run()
    {
        try {
            setup();
            execute();
        } catch (const Abort&) {
        }
    }

private:
    const Stage& s;
    Lanes& l;
    bool r7() const { return s.family == Family::kR700; }

    // Diagnostics
    std::string where;
    void err(const std::string& m)
    {
        if (s.error)
            s.error(where.empty() ? m : where + ": " + m);
    }
    [[noreturn]] void fatal(const std::string& m)
    {
        err(m);
        throw Abort{};
    }

    // Per-lane state
    std::vector<uint8_t> st, valid, alu_st;
    std::vector<uint8_t> pred, next_pred;
    std::vector<int32_t> ar;    // 4 per lane
    std::vector<uint32_t> pv, next_pv;  // 5 per lane: x, y, z, w, trans
    std::vector<float> grad;    // SET_GRADIENTS_H/V: 6 per lane
    bool pv_ok[5] = {};
    bool ar_ok = false;
    std::vector<uint8_t> temp_ok;

    // Control flow
    uint64_t base = 0;
    uint32_t pc = 0;
    bool fetch = false;
    uint32_t call_depth = 0;
    Loop loop;
    std::vector<Entry> stack;
    bool stack_reported = false;
    uint64_t steps = 0;
    bool exported[3] = {}, done[3] = {};

    uint32_t sub_per_entry() const { return s.wave <= 32 ? 8 : 4; }

    void setup()
    {
        if (!s.mem.at)
            fatal("Stage.mem.at is not set");
        if (l.gpr.size() < size_t{l.n} * 512 || l.active.size() < l.n)
            fatal("Lanes storage smaller than n lanes");
        if (s.pixel && l.n % 4)
            fatal("pixel stage lane count " + std::to_string(l.n) + " is not a multiple of 4 (quads)");
        if (s.gprs > 128 || s.gprs + s.clause_temps > 128)
            err("NUM_GPRS " + std::to_string(s.gprs) + " + NUM_CLAUSE_TEMP_GPRS " + std::to_string(s.clause_temps) +
                " exceeds 128");
        st.assign(l.n, kBranch);
        valid.assign(l.n, 0);
        pred.assign(l.n, 0);
        ar.assign(size_t{l.n} * 4, 0);
        pv.assign(size_t{l.n} * 5, 0);
        grad.assign(size_t{l.n} * 6, 0.0f);
        temp_ok.assign(128 * 4, 0);
        for (uint32_t i = 0; i < l.n; ++i)
            valid[i] = l.active[i] != 0;
        // Helper pixels: every pixel of a quad with a covered pixel starts active, only valid ones export
        for (uint32_t i = 0; i < l.n; ++i) {
            bool on = valid[i];
            if (s.pixel) {
                uint32_t q = i & ~3u;
                on = valid[q] || valid[q + 1] || valid[q + 2] || valid[q + 3];
            }
            st[i] = on ? kActive : kBranch;
        }
        base = s.start;
    }

    // Memory
    bool helper_fetch = false;
    const uint8_t* mem(uint64_t addr, uint64_t bytes, const char* what, Mem::Kind kind)
    {
        if (s.mem.read)
            s.mem.read(kind, addr, bytes, kind >= Mem::kVertex && helper_fetch);
        const uint8_t* p = s.mem.at(addr, bytes);
        if (!p)
            err(std::string("memory fault reading ") + what + " at " + hex(addr) + " (" + std::to_string(bytes) +
                " bytes)");
        return p;
    }
    uint32_t ins32(uint64_t addr)
    {
        if (s.mem.read)
            s.mem.read(Mem::kInstruction, addr, 4, false);
        const uint8_t* p = s.mem.at(addr, 4);
        if (!p)
            fatal("instruction fetch fault at " + hex(addr));
        return abi::rd_le32(p);
    }

    // Condition test of ISA table 3.4
    std::vector<uint8_t> cond_test(uint32_t cond, uint32_t cf_const, bool wqm, bool vpm)
    {
        std::vector<uint8_t> r(l.n, 0);
        bool b = (s.bool_const >> (cf_const & 31)) & 1;
        bool pass = cond == 0 || (cond == 2 && b) || (cond == 3 && !b);
        if (!pass)
            return r;
        for (uint32_t i = 0; i < l.n; ++i) {
            if (wqm && s.pixel) {
                uint32_t q = i & ~3u;
                r[i] = st[q] == kActive || st[q + 1] == kActive || st[q + 2] == kActive || st[q + 3] == kActive;
            } else {
                r[i] = st[i] == kActive && (!vpm || valid[i]);
            }
        }
        return r;
    }
    static bool any(const std::vector<uint8_t>& v)
    {
        return std::any_of(v.begin(), v.end(), [](uint8_t x) { return x != 0; });
    }

    // Stack (ISA 3.6.5, tables 3.5 and 3.6)
    void check_stack()
    {
        uint32_t a = 0, b = 0, pushes = 0;
        for (const Entry& e : stack) {
            if (e.kind == Ek::kPush) {
                ++b;
                ++pushes;
            } else if (e.kind == Ek::kCall) {
                b += s.wave <= 16 ? 2 : 1;
            } else {
                ++a;
            }
        }
        // Two subentries hold the current active masks once a non-WQM PUSH is used
        if (pushes)
            b += 2;
        uint32_t sub = sub_per_entry();
        if (a * sub + b > s.stack * sub && !stack_reported) {
            stack_reported = true;
            err("stack overflow: " + std::to_string(a) + " entries + " + std::to_string(b) + " subentries (" +
                std::to_string(sub) + " per entry) exceed STACK_SIZE " + std::to_string(s.stack));
        }
    }
    void push(Ek kind)
    {
        Entry e;
        e.kind = kind;
        e.st = st;
        if (kind == Ek::kLoop)
            e.loop = loop;
        stack.push_back(std::move(e));
        check_stack();
    }
    void pop(uint32_t n, const char* what)
    {
        for (uint32_t k = 0; k < n; ++k) {
            if (stack.empty())
                fatal(std::string(what) + " pops an empty stack");
            Entry& e = stack.back();
            if (e.kind != Ek::kPush && e.kind != Ek::kPushWqm)
                fatal(std::string(what) + " pops a " + (e.kind == Ek::kLoop ? "loop" : "call") + " entry");
            for (uint32_t i = 0; i < l.n; ++i)
                if (!(loop.on && (st[i] == kBreak || st[i] == kContinue)))
                    st[i] = e.st[i];
            stack.pop_back();
        }
    }
    // Pops back to the innermost loop entry without leaving it
    void pop_to_loop(const char* what)
    {
        while (!stack.empty() && stack.back().kind != Ek::kLoop) {
            if (stack.back().kind == Ek::kCall)
                fatal(std::string(what) + " outside of a loop in this subroutine");
            pop(1, what);
        }
        if (stack.empty())
            fatal(std::string(what) + " outside of a loop");
    }
    const Entry* last_push() const
    {
        for (auto it = stack.rbegin(); it != stack.rend(); ++it) {
            if (it->kind == Ek::kPush || it->kind == Ek::kPushWqm)
                return &*it;
            return nullptr;
        }
        return nullptr;
    }
    // ELSE: invert active and branch-inactive lanes active at the last PUSH and passing the test
    bool else_op(const std::vector<uint8_t>& test, const char* what)
    {
        const Entry* e = last_push();
        if (!e)
            fatal(std::string(what) + " without a preceding PUSH on the stack");
        for (uint32_t i = 0; i < l.n; ++i) {
            if (e->st[i] != kActive || !test[i])
                continue;
            if (st[i] == kActive)
                st[i] = kBranch;
            else if (st[i] == kBranch)
                st[i] = kActive;
        }
        return std::any_of(st.begin(), st.end(), [](uint8_t x) { return x == kActive; });
    }
    // Test for ELSE uses the condition on lanes regardless of their current state
    std::vector<uint8_t> cond_all(uint32_t cond, uint32_t cf_const, bool vpm)
    {
        std::vector<uint8_t> r(l.n, 0);
        bool b = (s.bool_const >> (cf_const & 31)) & 1;
        bool pass = cond == 0 || (cond == 2 && b) || (cond == 3 && !b);
        for (uint32_t i = 0; i < l.n; ++i)
            r[i] = pass && (!vpm || valid[i]);
        return r;
    }

    void execute()
    {
        for (;;) {
            if (++steps > s.max_cf)
                fatal("CF instruction limit " + std::to_string(s.max_cf) + " reached (endless loop?)");
            uint64_t a = base + uint64_t(pc) * 8;
            where = std::string(fetch ? "FS " : "") + "CF[" + std::to_string(pc) + "]";
            uint32_t w0 = ins32(a), w1 = ins32(a + 4);
            uint32_t next = pc + 1;
            bool eop = false;
            if (w1 >> 29 & 1) {
                alu_clause(w0, w1);
            } else {
                uint32_t inst = bf(w1, 23, 7);
                eop = bf(w1, 21, 1);
                if (inst >= 32)
                    export_inst(w0, w1, inst);
                else
                    cf_inst(w0, w1, inst, next);
            }
            if (eop) {
                where = "end of program";
                finish();
                return;
            }
            pc = next;
        }
    }

    void finish()
    {
        if (fetch)
            err("END_OF_PROGRAM inside the fetch shader");
        if (!stack.empty())
            err("END_OF_PROGRAM with " + std::to_string(stack.size()) + " stack entries left");
        if (s.pixel) {
            // UNVERIFIED: pixel shader must end with a pixel EXPORT_DONE (mesa sfn emits a dummy export otherwise)
            if (!done[0])
                err("pixel shader ended without EXPORT_DONE of type PIXEL");
        } else if (!s.es && !s.gs) {
            if (!done[1])
                err("vertex shader ended without EXPORT_DONE of type POS");
            if (exported[2] && !done[2])
                err("vertex shader exported PARAM without EXPORT_DONE");
        }
    }

    // CF_WORD0/1 instructions
    void cf_inst(uint32_t w0, uint32_t w1, uint32_t inst, uint32_t& next)
    {
        uint32_t addr = w0, pop_count = bf(w1, 0, 3), cf_const = bf(w1, 3, 5), cond = bf(w1, 8, 2);
        uint32_t count = bf(w1, 10, 3) + (r7() ? bf(w1, 19, 1) << 3 : 0) + 1;
        uint32_t call_count = bf(w1, 13, 6);
        bool vpm = bf(w1, 22, 1), wqm = bf(w1, 30, 1);
        if (vpm && wqm)
            err("WHOLE_QUAD_MODE and VALID_PIXEL_MODE both set");
        auto require_active = [&](const char* name) {
            if (cond != 0)
                err(std::string(name) + " requires COND=CF_COND_ACTIVE");
        };
        switch (inst) {
        case 0: // NOP
            break;
        case 1: // TEX
        case 2: // VTX
        case 3: // VTX_TC
            require_active(inst == 1 ? "TEX" : "VTX");
            fetch_clause(addr, count, inst == 1, cond_test(0, 0, wqm, vpm));
            break;
        case 4: // LOOP_START
        case 6: // LOOP_START_DX10
        case 7: // LOOP_START_NO_AL
            loop_start(inst, addr, pop_count, cf_const, cond, wqm, vpm, next);
            break;
        case 5: // LOOP_END
            loop_end(addr, cond, cf_const, wqm, vpm, next);
            break;
        case 8: // LOOP_CONTINUE
        case 9: {   // LOOP_BREAK
            if (!loop.on)
                fatal(inst == 8 ? "LOOP_CONTINUE outside of a loop" : "LOOP_BREAK outside of a loop");
            auto t = cond_test(cond, cf_const, wqm, vpm);
            for (uint32_t i = 0; i < l.n; ++i)
                if (t[i])
                    st[i] = inst == 8 ? kContinue : kBreak;
            if (!std::any_of(st.begin(), st.end(), [](uint8_t x) { return x == kActive; })) {
                pop_to_loop(inst == 8 ? "LOOP_CONTINUE" : "LOOP_BREAK");
                next = addr;
            }
            break;
        }
        case 10: {  // JUMP
            auto t = cond_test(cond, cf_const, wqm, vpm);
            if (!any(t)) {
                pop(pop_count, "JUMP");
                next = addr;
            }
            break;
        }
        case 11:    // PUSH
        case 16: {  // POP_PUSH
            if (inst == 16)
                pop(pop_count, "POP_PUSH");
            auto t = cond_test(cond, cf_const, wqm, vpm);
            if (!any(t)) {
                if (inst == 11)
                    pop(pop_count, "PUSH");
                next = addr;
                break;
            }
            push(wqm ? Ek::kPushWqm : Ek::kPush);
            for (uint32_t i = 0; i < l.n; ++i)
                st[i] = t[i] ? kActive : (st[i] == kActive ? kBranch : st[i]);
            break;
        }
        case 12:    // PUSH_ELSE
        case 17:    // POP_PUSH_ELSE
            fatal(inst == 12 ? "PUSH_ELSE is not modeled" : "POP_PUSH_ELSE is not modeled");
        case 13: {  // ELSE
            // POP_COUNT applies only when the jump is taken (mesa sfn_assembler.cpp emit_else pairs it with POP)
            auto t = cond_all(cond, cf_const, vpm);
            if (!else_op(t, "ELSE")) {
                pop(pop_count, "ELSE");
                next = addr;
            }
            break;
        }
        case 14:    // POP
        case 15: {  // POP_JUMP
            pop(pop_count, inst == 14 ? "POP" : "POP_JUMP");
            auto t = cond_test(cond, cf_const, wqm, vpm);
            if (inst == 14) {
                for (uint32_t i = 0; i < l.n; ++i)
                    if (st[i] == kActive && !t[i])
                        st[i] = kBranch;
            } else if (!any(t)) {
                next = addr;
            }
            break;
        }
        case 18:    // CALL
        case 19: {  // CALL_FS
            if (inst == 19 && s.pixel)
                fatal("CALL_FS in a pixel shader");
            if (inst == 19 && fetch)
                fatal("CALL_FS inside the fetch shader");
            if (pop_count)
                err("CALL with POP_COUNT " + std::to_string(pop_count) + " (must be zero)");
            auto t = inst == 19 ? cond_test(0, 0, wqm, vpm) : cond_test(cond, cf_const, wqm, vpm);
            if (!any(t) || call_depth + call_count > 32)
                break;
            push(Ek::kCall);
            Entry& e = stack.back();
            e.ret_base = base;
            e.ret_pc = next;
            e.call_depth = call_depth;
            e.fetch = fetch;
            call_depth += call_count;
            if (inst == 19) {
                fetch = true;
                base = s.fetch_start;
            }
            next = addr;
            break;
        }
        case 20: {  // RETURN
            if (stack.empty() || stack.back().kind != Ek::kCall) {
                for (const Entry& e : stack)
                    if (e.kind == Ek::kCall)
                        fatal("RETURN with open PUSH or loop entries in the subroutine");
                fatal("RETURN outside of a subroutine");
            }
            Entry e = std::move(stack.back());
            stack.pop_back();
            base = e.ret_base;
            next = e.ret_pc;
            call_depth = e.call_depth;
            fetch = e.fetch;
            for (uint32_t i = 0; i < l.n; ++i)
                st[i] = e.st[i];
            break;
        }
        case 21: case 22: case 23: { // EMIT_VERTEX, EMIT_CUT_VERTEX, CUT_VERTEX (R700 ISA; the R600 ISA's text says 18-20)
            if (!s.gs) {
                err("EMIT_VERTEX/CUT_VERTEX outside of a geometry shader");
                break;
            }
            auto t = cond_test(cond, cf_const, wqm, vpm);
            for (uint32_t i = 0; i < l.n; ++i)
                if (t[i] && valid[i] && s.emit)
                    s.emit(i, inst != 23, inst != 21);
            break;
        }
        case 24: {  // KILL
            if (!s.pixel)
                fatal("CF KILL outside of a pixel shader");
            require_active("KILL");
            auto t = cond_test(0, 0, wqm, vpm);
            for (uint32_t i = 0; i < l.n; ++i)
                if (t[i])
                    valid[i] = 0;
            if (!any(valid))
                next = addr;
            break;
        }
        case 26:    // WAIT_ACK (R700)
            if (!r7())
                fatal("CF_INST 26 (WAIT_ACK) does not exist on R600");
            break;
        default:
            fatal("reserved CF_INST " + std::to_string(inst));
        }
    }

    void loop_start(uint32_t inst, uint32_t addr, uint32_t pop_count, uint32_t cf_const, uint32_t cond, bool wqm,
        bool vpm, uint32_t& next)
    {
        uint32_t count = 0, init = 0;
        int32_t inc = 0;
        if (inst != 6) {
            if (!s.loop_const)
                fatal("LOOP_START needs Stage.loop_const");
            uint32_t c = s.loop_const[cf_const];
            count = bf(c, 0, 12);
            init = bf(c, 12, 12);
            inc = int8_t(bf(c, 24, 8));
        }
        auto t = cond_test(cond, cf_const, wqm, vpm);
        if (inst != 6 && count == 0)
            std::fill(t.begin(), t.end(), 0);
        if (!any(t)) {
            pop(pop_count, "LOOP_START");
            next = addr;
            return;
        }
        push(Ek::kLoop);
        for (uint32_t i = 0; i < l.n; ++i)
            st[i] = t[i] ? kActive : (st[i] == kActive ? kBreak : st[i]);
        Loop n;
        n.on = true;
        // UNVERIFIED: DX10 loops ignore SQ_LOOP_CONST (mesa never writes it on R600/R700, r600_pipe.h:999 unused)
        n.dx10 = inst == 6;
        n.no_al = inst == 7;
        n.count = count;
        n.inc = inc;
        n.al = n.no_al ? loop.al : int32_t(init);
        loop = n;
    }

    void loop_end(uint32_t addr, uint32_t cond, uint32_t cf_const, bool wqm, bool vpm, uint32_t& next)
    {
        if (!loop.on || stack.empty() || stack.back().kind != Ek::kLoop) {
            if (!loop.on)
                fatal("LOOP_END outside of a loop");
            fatal("LOOP_END with open PUSH entries inside the loop");
        }
        for (uint32_t i = 0; i < l.n; ++i)
            if (st[i] == kContinue)
                st[i] = kActive;
        auto t = cond_test(cond, cf_const, wqm, vpm);
        bool more = any(t);
        if (!loop.dx10) {
            --loop.count;
            if (!loop.count)
                more = false;
        }
        if (++loop.iterations > s.max_cf)
            fatal("loop iteration limit reached");
        if (more) {
            for (uint32_t i = 0; i < l.n; ++i)
                if (st[i] == kActive && !t[i])
                    st[i] = kBreak;
            if (!loop.no_al)
                loop.al += loop.inc;
            next = addr;
            return;
        }
        Entry e = std::move(stack.back());
        stack.pop_back();
        st = e.st;
        loop = e.loop;
    }

    // Exports (CF_ALLOC_EXPORT_WORD0/1_SWIZ)
    void export_inst(uint32_t w0, uint32_t w1, uint32_t inst)
    {
        uint32_t mem_export = r7() ? 58 : 41;
        if (inst >= 32 && inst <= 35)
            return mem_stream(w0, w1, inst - 32);
        if (inst == 38)
            return mem_ring(w0, w1);
        if (inst != 39 && inst != 40) {
            if ((inst >= 32 && inst <= 38) || inst == mem_export)
                fatal("memory export CF_INST " + std::to_string(inst) + " is not modeled");
            fatal("reserved CF_INST " + std::to_string(inst));
        }
        uint32_t array_base = bf(w0, 0, 13), type = bf(w0, 13, 2), gpr = bf(w0, 15, 7);
        bool rel = bf(w0, 22, 1);
        uint32_t burst = bf(w1, 17, 4) + 1;
        bool vpm = bf(w1, 22, 1), wqm = bf(w1, 30, 1);
        uint32_t sel[4] = {bf(w1, 0, 3), bf(w1, 3, 3), bf(w1, 6, 3), bf(w1, 9, 3)};
        if (type == 3)
            fatal("export TYPE 3 is reserved");
        if (s.es || s.gs)
            err("EXPORT in an ES or GS: their outputs go to the rings");
        if (s.pixel != (type == 0))
            err(std::string("export type ") + (type == 0 ? "PIXEL" : type == 1 ? "POS" : "PARAM") + " in a " +
                (s.pixel ? "pixel" : "vertex") + " shader");
        if (done[type])
            err("export after EXPORT_DONE of the same type");
        for (uint32_t i = 0; i < 4; ++i)
            if (sel[i] == 6)
                err("export SEL 6 is reserved");
        for (uint32_t b = 0; b < burst; ++b) {
            uint32_t idx = array_base + b;
            bool ok = type == 0 ? (idx < 8 || (idx >= 16 && idx < 24) || idx == 61) :
                  type == 1 ? (idx >= 60 && idx < 64) : idx < 32;
            if (!ok)
                err("export ARRAY_BASE " + std::to_string(idx) + " out of range for this type");
        }
        exported[type] = true;
        if (inst == 40)
            done[type] = true;
        auto t = cond_test(0, 0, wqm, vpm);
        if (rel && !loop.on)
            err("export RW_REL outside of a loop");
        for (uint32_t i = 0; i < l.n; ++i) {
            if (!t[i] || !valid[i])
                continue;
            for (uint32_t b = 0; b < burst; ++b) {
                uint32_t r = gpr + b + (rel ? uint32_t(loop.al) : 0);
                const uint32_t* v = gpr_read(i, r, "export");
                uint32_t out[4], mask = 0;
                for (uint32_t c = 0; c < 4; ++c) {
                    out[c] = sel[c] < 4 ? (v ? v[sel[c]] : 0) : sel[c] == 5 ? kOne : 0;
                    if (sel[c] != 7)
                        mask |= 1u << c;
                }
                if (s.exp)
                    s.exp(type, array_base + b, i, out, mask);
            }
        }
    }

    // MEM_STREAM0-3 (R600 ISA 3.4.2, CF_ALLOC_EXPORT_DWORD0/1_BUF): stream buffers only from vertex shaders, ELEM_SIZE
    // 0 ("intended for stream-out"), nothing written past ARRAY_BASE + ARRAY_SIZE dwords for EXPORT_WRITE (TYPE 0)
    // and ARRAY_BASE + INDEX_GPR.x + c for EXPORT_WRITE_IND (TYPE 1, ARRAY_SIZE 0xfff defers to buffer bounds)
    void mem_stream(uint32_t w0, uint32_t w1, uint32_t buffer)
    {
        const uint32_t array_base = bf(w0, 0, 13), type = bf(w0, 13, 2), gpr = bf(w0, 15, 7), index_gpr = bf(w0, 23, 7);
        const uint32_t elem = bf(w0, 30, 2);
        const bool rel = bf(w0, 22, 1);
        const uint32_t array_size = bf(w1, 0, 12), mask = bf(w1, 12, 4), burst = bf(w1, 17, 4) + 1;
        const bool vpm = bf(w1, 22, 1), wqm = bf(w1, 30, 1);
        if (s.pixel)
            return err("MEM_STREAM in a pixel shader: stream buffers are available only to VS programs");
        if (type > 1)
            return err("MEM_STREAM TYPE " + std::to_string(type) + ": only EXPORT_WRITE and EXPORT_WRITE_IND are modeled");
        if (elem != 0)
            return err("MEM_STREAM ELEM_SIZE " + std::to_string(elem) + ": stream out takes doublewords (ELEM_SIZE 0)");
        if (burst != 1 || rel)
            return err("MEM_STREAM bursts and RW_REL are not modeled");
        auto t = cond_test(0, 0, wqm, vpm);
        for (uint32_t i = 0; i < l.n; ++i) {
            if (!t[i] || !valid[i])
                continue;
            uint32_t base = array_base;
            if (type == 1) {
                const uint32_t* x = gpr_read(i, index_gpr, "MEM_STREAM index");
                const uint32_t idx = x ? x[0] : 0;
                if (array_size != 0xfffu && idx > array_size)
                    continue;
                base += idx;
            }
            const uint32_t* v = gpr_read(i, gpr, "MEM_STREAM");
            for (uint32_t c = 0; c < 4; ++c)
                if ((mask >> c & 1) && (type == 1 || c < array_size) && s.stream)
                    s.stream(buffer, base + c, i, v ? v[c] : 0);
        }
    }

    // MEM_RING (R600 ISA 3.4.2, CF_ALLOC_EXPORT_WORD0/1_BUF) of an ES or GS. UNVERIFIED addressing: dword ARRAY_BASE +
    // index * (ELEM_SIZE + 1), the index INDEX_GPR.x for EXPORT_WRITE_IND (Mesa sfn_shader_gs.cpp:205, 263); the
    // ISA's text gives no unit for ARRAY_BASE of ring writes
    void mem_ring(uint32_t w0, uint32_t w1)
    {
        const uint32_t array_base = bf(w0, 0, 13), type = bf(w0, 13, 2), gpr = bf(w0, 15, 7), index_gpr = bf(w0, 23, 7);
        const uint32_t elem = bf(w0, 30, 2), array_size = bf(w1, 0, 12), mask = bf(w1, 12, 4), burst = bf(w1, 17, 4) + 1;
        const bool rel = bf(w0, 22, 1), vpm = bf(w1, 22, 1), wqm = bf(w1, 30, 1);
        if (!s.es && !s.gs)
            return err("MEM_RING outside of an ES or GS");
        if (type > 1)
            return err("MEM_RING TYPE " + std::to_string(type) + ": only EXPORT_WRITE and EXPORT_WRITE_IND are modeled");
        if (burst != 1 || rel)
            return err("MEM_RING bursts and RW_REL are not modeled");
        auto t = cond_test(0, 0, wqm, vpm);
        for (uint32_t i = 0; i < l.n; ++i) {
            if (!t[i] || !valid[i])
                continue;
            uint32_t idx = 0;
            if (type == 1) {
                const uint32_t* x = gpr_read(i, index_gpr, "MEM_RING index");
                idx = x ? x[0] : 0;
                if (idx > array_size)
                    continue; // UNVERIFIED: nothing written past ARRAY_SIZE elements
            }
            const uint32_t* v = gpr_read(i, gpr, "MEM_RING");
            uint32_t out[4] = {};
            for (uint32_t c = 0; c < 4; ++c)
                out[c] = v ? v[c] : 0;
            if (s.ring)
                s.ring(array_base + idx * (elem + 1), i, out, mask);
        }
    }

    // GPR access from fetch and export (clause temporaries are invalid outside ALU clauses)
    const uint32_t* gpr_read(uint32_t lane, uint32_t r, const char* what)
    {
        if (r >= 128 || r >= s.gprs) {
            if (r < 128 && r >= 128 - s.clause_temps)
                err(std::string(what) + " reads clause temporary R" + std::to_string(r));
            else
                err(std::string(what) + " reads R" + std::to_string(r) + " beyond NUM_GPRS " + std::to_string(s.gprs));
            return nullptr;
        }
        return l.reg(lane, r);
    }
    uint32_t* gpr_write(uint32_t lane, uint32_t r, const char* what)
    {
        if (r >= 128 || r >= s.gprs) {
            err(std::string(what) + " writes R" + std::to_string(r) + " beyond NUM_GPRS " + std::to_string(s.gprs));
            return nullptr;
        }
        return l.reg(lane, r);
    }

    // ---------------------------------------------------------------- ALU clauses
    struct Kc {
        uint32_t bank = 0, mode = 0, addr = 0;
    };
    Kc kc[2];
    uint32_t literal[4] = {};
    uint32_t nliteral = 0;
    bool clause_kill = false;
    struct Wr {
        uint32_t gpr, chan;
        bool gpr_index;
    };
    std::vector<Wr> prev_writes, cur_writes;

    void alu_clause(uint32_t w0, uint32_t w1)
    {
        uint32_t addr = bf(w0, 0, 22);
        kc[0] = {bf(w0, 22, 4), bf(w0, 30, 2), bf(w1, 2, 8)};
        kc[1] = {bf(w0, 26, 4), bf(w1, 0, 2), bf(w1, 10, 8)};
        uint32_t count = bf(w1, 18, 7) + 1, inst = bf(w1, 26, 4);
        bool wqm = bf(w1, 30, 1);
        if (r7() && bf(w1, 25, 1))
            fatal("ALT_CONST is not modeled");
        if (inst == 12 || inst < 8)
            fatal("reserved CF_ALU instruction " + std::to_string(inst));
        if ((inst == 13 || inst == 14) && !loop.on)
            fatal(inst == 13 ? "ALU_CONTINUE outside of a loop" : "ALU_BREAK outside of a loop");
        std::string cf_where = where;
        auto exec = cond_test(0, 0, wqm, false);
        if (inst == 9 || inst == 15)
            push(Ek::kPush);
        alu_st = st;
        std::fill(temp_ok.begin(), temp_ok.end(), 0);
        std::fill(std::begin(pv_ok), std::end(pv_ok), false);
        std::fill(pred.begin(), pred.end(), 0);
        ar_ok = false;
        clause_kill = false;
        prev_writes.clear();
        uint32_t slot = addr, end = addr + count, group = 0;
        while (slot < end) {
            where = cf_where + " ALU " + hex((base + uint64_t(slot) * 8)) + " group " + std::to_string(group);
            slot = alu_group(slot, end, exec, inst);
            ++group;
        }
        where = cf_where;
        st = alu_st;
        if (inst == 10)
            pop(1, "ALU_POP_AFTER");
        else if (inst == 11)
            pop(2, "ALU_POP2_AFTER");
        else if (inst == 15)
            else_op(std::vector<uint8_t>(l.n, 1), "ALU_ELSE_AFTER");
    }

    static uint32_t vec_cycle(uint32_t bs, uint32_t src)
    {
        static const uint8_t t[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 2, 0}, {1, 0, 2}, {2, 0, 1}, {2, 1, 0}};
        return t[bs][src];
    }
    static uint32_t scl_cycle(uint32_t bs, uint32_t src)
    {
        static const uint8_t t[4][3] = {{2, 1, 0}, {1, 2, 2}, {2, 1, 2}, {2, 2, 1}};
        return t[bs][src];
    }
    static bool is_const(uint32_t sel) { return (sel >= 128 && sel < 192) || (sel >= 244 && sel <= 253) || sel >= 256; }
    static bool is_cfile(uint32_t sel) { return (sel >= 128 && sel < 192) || sel >= 256; }

    // Read port and constant port rules of ISA 4.7.7/4.7.8; returns an error string or empty
    std::string check_ports(const std::vector<Ins>& g)
    {
        int gpr_res[3][4];
        for (auto& c : gpr_res)
            for (int& v : c)
                v = -1;
        std::vector<std::pair<uint32_t, uint32_t>> cports;
        const size_t ncports = r7() ? 2 : 4;
        auto reserve_gpr = [&](const Ins& in, uint32_t i, uint32_t cycle) -> std::string {
            const Src& x = in.src[i];
            int& r = gpr_res[cycle][x.chan];
            if (r == -1) {
                r = int(x.sel);
                return {};
            }
            if (r == int(x.sel))
                return {};
            return std::string(in.info.name) + " src" + std::to_string(i) + " R" + std::to_string(x.sel) + "." +
                "xyzw"[x.chan] + " needs read port cycle " + std::to_string(cycle) + " of element " + "xyzw"[x.chan] +
                " already used by R" + std::to_string(r) + " (BANK_SWIZZLE " + std::to_string(in.bs) + ")";
        };
        auto reserve_c = [&](const Ins& in, uint32_t i) -> std::string {
            const Src& x = in.src[i];
            uint32_t key = x.sel >= 256 ? x.sel : (x.sel < 160 ? kc[0].bank << 16 : kc[1].bank << 16) | x.sel;
            std::pair<uint32_t, uint32_t> p{key, r7() ? x.chan / 2 : x.chan};
            if (std::find(cports.begin(), cports.end(), p) != cports.end())
                return {};
            if (cports.size() < ncports) {
                cports.push_back(p);
                return {};
            }
            return std::string(in.info.name) + " src" + std::to_string(i) + " constant " + std::to_string(x.sel) +
                "." + "xyzw"[x.chan] + " exceeds the " + std::to_string(ncports) + " constant read ports" +
                (r7() ? " (pairs xy/zw)" : "");
        };
        for (const Ins& in : g) {
            if (in.slot == 4)
                continue;
            if (in.bs > 5)
                return std::string(in.info.name) + " vector BANK_SWIZZLE " + std::to_string(in.bs) + " is invalid";
            for (uint32_t i = 0; i < in.info.nsrc; ++i) {
                const Src& x = in.src[i];
                std::string e;
                if (x.sel < 128) {
                    if (i == 1 && x.sel == in.src[0].sel && x.chan == in.src[0].chan)
                        continue;
                    e = reserve_gpr(in, i, vec_cycle(in.bs, i));
                } else if (is_cfile(x.sel)) {
                    e = reserve_c(in, i);
                }
                if (!e.empty())
                    return e;
            }
        }
        for (const Ins& in : g) {
            if (in.slot != 4)
                continue;
            if (in.bs > 3)
                return std::string(in.info.name) + " trans BANK_SWIZZLE " + std::to_string(in.bs) + " is invalid";
            uint32_t consts = 0;
            for (uint32_t i = 0; i < in.info.nsrc; ++i) {
                const Src& x = in.src[i];
                if (is_const(x.sel)) {
                    if (consts >= 2)
                        return std::string(in.info.name) + " in the trans slot references more than two constants";
                    ++consts;
                }
                if (is_cfile(x.sel)) {
                    std::string e = reserve_c(in, i);
                    if (!e.empty())
                        return e;
                }
            }
            for (uint32_t i = 0; i < in.info.nsrc; ++i) {
                const Src& x = in.src[i];
                uint32_t cycle = scl_cycle(in.bs, i);
                if ((x.sel < 128 || ((x.sel == 254 || x.sel == 255) && consts)) && cycle < consts)
                    return std::string(in.info.name) + " trans src" + std::to_string(i) + " read in cycle " +
                        std::to_string(cycle) + " collides with " + std::to_string(consts) +
                        " constant load(s) (BANK_SWIZZLE " + std::to_string(in.bs) + ")";
                if (x.sel < 128) {
                    std::string e = reserve_gpr(in, i, cycle);
                    if (!e.empty())
                        return e;
                }
            }
        }
        return {};
    }

    uint32_t alu_group(uint32_t slot, uint32_t end, const std::vector<uint8_t>& exec, uint32_t cf_inst)
    {
        std::vector<Ins> g;
        for (;;) {
            if (slot >= end)
                fatal("ALU clause ends inside an instruction group (missing LAST)");
            if (g.size() == 5)
                fatal("instruction group with more than 5 instructions");
            uint64_t a = base + uint64_t(slot) * 8;
            uint32_t w0 = ins32(a), w1 = ins32(a + 4);
            ++slot;
            Ins in;
            in.op3 = bf(w1, 15, 3) != 0;
            in.op = in.op3 ? bf(w1, 13, 5) : r7() ? bf(w1, 7, 11) : bf(w1, 8, 10);
            in.info = op_info(in.op3, in.op, s.family);
            if (!in.info.name)
                fatal(std::string("invalid ") + (in.op3 ? "OP3" : "OP2") + " ALU_INST " + std::to_string(in.op));
            if (in.info.flags & kNoModel)
                fatal(std::string(in.info.name) + " is not modeled");
            in.src[0] = {bf(w0, 0, 9), bf(w0, 10, 2), bool(bf(w0, 9, 1)), bool(bf(w0, 12, 1)), false};
            in.src[1] = {bf(w0, 13, 9), bf(w0, 23, 2), bool(bf(w0, 22, 1)), bool(bf(w0, 25, 1)), false};
            in.index_mode = bf(w0, 26, 3);
            in.pred_sel = bf(w0, 29, 2);
            in.last = bf(w0, 31, 1);
            in.bs = bf(w1, 18, 3);
            in.dst = bf(w1, 21, 7);
            in.dst_rel = bf(w1, 28, 1);
            in.elem = bf(w1, 29, 2);
            in.clamp = bf(w1, 31, 1);
            if (in.op3) {
                in.src[2] = {bf(w1, 0, 9), bf(w1, 10, 2), bool(bf(w1, 9, 1)), bool(bf(w1, 12, 1)), false};
                in.wmask = true;
            } else {
                in.src[0].abs = bf(w1, 0, 1);
                in.src[1].abs = bf(w1, 1, 1);
                in.uem = bf(w1, 2, 1);
                in.up = bf(w1, 3, 1);
                in.wmask = bf(w1, 4, 1);
                in.omod = r7() ? bf(w1, 5, 2) : bf(w1, 6, 2);
                if (!r7() && bf(w1, 5, 1))
                    err(std::string(in.info.name) + " FOG_MERGE is not modeled");
            }
            if (in.pred_sel == 1)
                err(std::string(in.info.name) + " PRED_SEL 1 is reserved");
            g.push_back(in);
            if (in.last)
                break;
        }
        // Literal constants follow the group: one slot for X/Y, two when Z/W are referenced
        nliteral = 0;
        for (const Ins& in : g)
            for (uint32_t i = 0; i < in.info.nsrc; ++i)
                if (in.src[i].sel == 253)
                    nliteral = std::max(nliteral, in.src[i].chan < 2 ? 2u : 4u);
        if (slot + nliteral / 2 > end)
            fatal("ALU clause ends inside the literal constants of a group");
        for (uint32_t i = 0; i < nliteral; ++i)
            literal[i] = ins32(base + uint64_t(slot) * 8 + i * 4);
        slot += nliteral / 2;

        validate_group(g);
        run_group(g, exec, cf_inst);
        return slot;
    }

    void validate_group(std::vector<Ins>& g)
    {
        bool used[5] = {};
        uint32_t preds = 0, kills = 0, movas = 0, ar_elems = 0, ar_mask = 0;
        bool reduce = false, uses_index = false;
        for (size_t k = 0; k < g.size(); ++k) {
            Ins& in = g[k];
            uint32_t f = in.info.flags;
            bool last = k + 1 == g.size();
            if (f & kTrans)
                in.slot = 4;
            else if (f & kVector)
                in.slot = in.elem;
            else if (used[in.elem] || (!s.alu_prefer_vector && last))
                in.slot = 4;
            else
                in.slot = in.elem;
            if (used[in.slot]) {
                if (f & kVector)
                    err(std::string(in.info.name) + " is vector-only but slot " + "xyzw"[in.elem] + " is taken");
                else
                    err(std::string(in.info.name) + " cannot be placed: slot " + "xyzwt"[in.slot] + " already used");
            }
            if (in.slot == 4 && !last)
                err(std::string(in.info.name) + " is assigned to the trans slot but is not the last instruction");
            used[in.slot] = true;
            if (f & kPred) {
                ++preds;
            } else if (in.uem || in.up) {
                err(std::string(in.info.name) + " sets UPDATE_PRED/UPDATE_EXECUTE_MASK without being PRED_SET*");
            }
            if (f & kKill) {
                ++kills;
                if (!s.pixel)
                    err(std::string(in.info.name) + " outside of a pixel shader");
            }
            if (f & kMova)
                ++movas;
            if (f & kReduce)
                reduce = true;
            auto note_index = [&](bool rel) {
                if (!rel)
                    return;
                uses_index = true;
                if (in.index_mode < 4)
                    ar_mask |= 1u << in.index_mode;
                else if (in.index_mode > 4)
                    err("INDEX_MODE " + std::to_string(in.index_mode) + " is not modeled");
            };
            for (uint32_t i = 0; i < in.info.nsrc; ++i) {
                const Src& x = in.src[i];
                note_index(x.rel);
                if ((x.sel >= 192 && x.sel < 244))
                    err(std::string(in.info.name) + " src" + std::to_string(i) + " select " + std::to_string(x.sel) +
                        " is reserved");
                if (x.sel >= 128 && x.sel < 192 && s.dx9_consts)
                    err(std::string(in.info.name) + " uses kcache constant " + std::to_string(x.sel) +
                        " with SQ_CONFIG.DX9_CONSTS set");
                if (x.sel >= 256 && !s.dx9_consts)
                    err(std::string(in.info.name) + " uses constant file " + std::to_string(x.sel - 256) +
                        " with SQ_CONFIG.DX9_CONSTS clear");
                if (x.rel && x.sel >= 128 && x.sel < 256)
                    err(std::string(in.info.name) + " relative addressing of select " + std::to_string(x.sel) +
                        " is not modeled");
                if ((x.sel == 254 && !pv_ok[x.chan]) || (x.sel == 255 && !pv_ok[4]))
                    err(std::string(in.info.name) + " reads " + (x.sel == 254 ? std::string("PV.") + "xyzw"[x.chan] : "PS") +
                        " not written by the previous group");
            }
            note_index(in.dst_rel);
        }
        for (uint32_t b = ar_mask; b; b &= b - 1)
            ++ar_elems;
        if (preds > 1)
            err("more than one PRED_SET* in an instruction group");
        if (kills > 1)
            err("two KILL instructions co-issued");
        if (kills && preds)
            err("KILL and PRED_SET* co-issued");
        if (movas && uses_index)
            err("MOVA* in an instruction group that uses relative addressing");
        if (r7() && movas > 1)
            err("more than one MOVA* in an instruction group");
        if (ar_elems > 1)
            err("instruction group uses more than one AR element");
        if (ar_mask && !ar_ok)
            err("AR relative addressing before a MOVA* in this clause");
        if (reduce) {
            const Ins* v[4] = {};
            for (const Ins& in : g)
                if (in.slot < 4)
                    v[in.slot] = &in;
            for (int i = 0; i < 4; ++i) {
                if (!v[i] || v[i]->op3 || v[i]->op != v[0]->op || !(v[i]->info.flags & kReduce)) {
                    err("reduction instruction needs the same opcode in all four vector slots");
                    break;
                }
                if (v[i]->omod != v[0]->omod || v[i]->clamp != v[0]->clamp)
                    err("reduction instruction with differing OMOD/CLAMP across slots");
            }
        }
        std::string e = check_ports(g);
        if (!e.empty())
            err("read port violation: " + e);
    }

    int32_t index(const Ins& in, uint32_t lane) const
    {
        if (in.index_mode == 4)
            return loop.al;
        if (in.index_mode < 4)
            return ar[size_t{lane} * 4 + in.index_mode];
        return 0;
    }

    uint32_t temp_base() const { return 128 - s.clause_temps; }

    uint32_t read_src(const Ins& in, uint32_t i, uint32_t lane)
    {
        const Src& x = in.src[i];
        uint32_t v = 0;
        if (x.sel < 128) {
            uint32_t r = x.sel;
            if (x.rel) {
                int64_t e = int64_t(r) + index(in, lane);
                r = (e < 0 || e >= int64_t(s.gprs)) ? 0 : uint32_t(e);
            } else if (r >= s.gprs) {
                if (r >= temp_base()) {
                    if (!temp_ok[r * 4 + x.chan])
                        err(std::string(in.info.name) + " reads clause temporary R" + std::to_string(r) + "." +
                            "xyzw"[x.chan] + " not written in this clause");
                } else {
                    err(std::string(in.info.name) + " reads R" + std::to_string(r) + " beyond NUM_GPRS " +
                        std::to_string(s.gprs));
                }
            }
            v = l.reg(lane, r)[x.chan];
        } else if (x.sel < 192) {
            v = kcache(in, x);
        } else if (x.sel >= 256) {
            if (!s.cfile)
                fatal("constant file read without Stage.cfile");
            int64_t c = x.sel - 256 + (x.rel ? index(in, lane) : 0);
            v = (c < 0 || c > 255) ? 0x7fffffff : s.cfile[c * 4 + x.chan];
        } else {
            switch (x.sel) {
            case 244: v = 0; break;
            case 245: v = 0x3ff00000; break;
            case 246: v = 0; break;
            case 247: v = 0x3fe00000; break;
            case 248: v = 0; break;
            case 249: v = kOne; break;
            case 250: v = 1; break;
            case 251: v = 0xffffffff; break;
            case 252: v = 0x3f000000; break;
            case 253: v = literal[x.chan]; break;
            case 254: v = pv[size_t{lane} * 5 + x.chan]; break;
            case 255: v = pv[size_t{lane} * 5 + 4]; break;
            }
        }
        if (x.abs)
            v &= 0x7fffffff;
        if (x.neg)
            v ^= 0x80000000;
        return v;
    }

    uint32_t kcache(const Ins& in, const Src& x)
    {
        const Kc& k = kc[x.sel >= 160];
        uint32_t idx = (x.sel - 128) & 31;
        if (k.mode == 0 || (k.mode == 1 && idx >= 16)) {
            err(std::string(in.info.name) + " reads kcache constant " + std::to_string(x.sel) + " from an unlocked line");
            return 0;
        }
        if (!s.cbuf || !s.cbuf_size)
            fatal("kcache read without Stage.cbuf/cbuf_size");
        uint64_t line = k.addr + idx / 16 + (k.mode == 3 ? uint32_t(loop.al) / 16 : 0);
        uint64_t c = line * 16 + idx % 16;
        if (c >= uint64_t(s.cbuf_size[k.bank]) * 16) {
            err(std::string(in.info.name) + " reads constant " + std::to_string(c) + " beyond the size of buffer " +
                std::to_string(k.bank));
            return 0;
        }
        const uint8_t* p = mem(s.cbuf[k.bank] + c * 16 + x.chan * 4, 4, "constant buffer", Mem::kConstant);
        return p ? abi::rd_le32(p) : 0;
    }

    // Without OMOD and CLAMP results pass bit-exact (MOV, MAX, CND* of integer data)
    uint32_t out_mod(const Ins& in, uint32_t v) const
    {
        static const float m[4] = {1.0f, 2.0f, 4.0f, 0.5f};
        if (!in.omod && !in.clamp)
            return v;
        float f = ftz(uf(v));
        if (in.omod)
            f *= m[in.omod];
        if (in.clamp) {
            if (std::isnan(f))
                f = 0.0f;
            f = std::clamp(f, 0.0f, 1.0f);
        }
        return fu(ftz(f));
    }

    static float fmul(float a, float b) { return (a == 0.0f || b == 0.0f) ? 0.0f : a * b; }

    // Per-lane result of a non-reduction op
    struct Res {
        uint32_t v = 0;
        bool pred_valid = false, pred = false, kill = false, mova = false;
        int32_t ar = 0;
    };

    Res exec_op(const Ins& in, const uint32_t u[3])
    {
        Res r;
        float a = ftz(uf(u[0])), b = ftz(uf(u[1])), c = ftz(uf(u[2]));
        int32_t ia = int32_t(u[0]), ib = int32_t(u[1]);
        auto F = [&](double x) { r.v = fu(ftz(float(x))); };
        auto B = [&](bool x) { r.v = x ? kOne : 0; };
        auto D = [&](bool x) { r.v = x ? 0xffffffffu : 0; };
        auto pset = [&](bool exec) {
            r.pred_valid = true;
            r.pred = exec;
            r.v = exec ? 0 : kOne;
        };
        auto kill = [&](bool k) {
            r.kill = k;
            r.v = k ? kOne : 0;
        };
        auto ppush = [&](bool cmp, bool zero, uint32_t inc) {
            r.pred_valid = true;
            r.pred = cmp && zero;
            r.v = r.pred ? 0 : inc;
        };
        auto mova = [&](double f) {
            if (std::isnan(f) || f < -256.0 || f > 255.0)
                f = -256.0;
            r.mova = true;
            r.ar = int32_t(f);
        };
        if (in.op3) {
            switch (in.op) {
            case 12: case 13: case 14: case 15:
                if (b == -kMaxFloat || (std::isinf(b) && b < 0) || std::isnan(b) || c <= 0.0f || std::isnan(c))
                    F(-kMaxFloat);
                else
                    F(fmul(a, b));
                break;
            case 16: case 17: case 18: case 19: F(double(fmul(a, b)) + c); break;
            case 20: case 21: case 22: case 23: F(std::fma(a, b, c)); break;
            case 24: r.v = a == 0.0f ? u[1] : u[2]; break;
            case 25: r.v = a > 0.0f ? u[1] : u[2]; break;
            case 26: r.v = a >= 0.0f ? u[1] : u[2]; break;
            case 28: r.v = ia == 0 ? u[1] : u[2]; break;
            case 29: r.v = ia > 0 ? u[1] : u[2]; break;
            case 30: r.v = ia >= 0 ? u[1] : u[2]; break;
            }
            // MUL_LIT_* and MULADD_* variants scale by 1, 2, 4 or 0.5
            if (in.op >= 12 && in.op <= 23) {
                static const float m[4] = {1.0f, 2.0f, 4.0f, 0.5f};
                r.v = fu(ftz(uf(r.v)) * m[in.op & 3]);
            }
            return r;
        }
        switch (in.op) {
        case 0: F(a + b); break;
        case 1: F(fmul(a, b)); break;
        case 2: F(a * b); break;
        case 3: r.v = a >= b ? u[0] : u[1]; break;
        case 4: r.v = a < b ? u[0] : u[1]; break;
        case 5: F(std::fmax(a, b)); break;
        case 6: F(std::fmin(a, b)); break;
        case 8: B(a == b); break;
        case 9: B(a > b); break;
        case 10: B(a >= b); break;
        case 11: B(a != b); break;
        case 12: D(a == b); break;
        case 13: D(a > b); break;
        case 14: D(a >= b); break;
        case 15: D(a != b); break;
        case 16: F(a - std::floor(a)); break;
        case 17: F(std::trunc(a)); break;
        case 18: F(std::ceil(a)); break;
        case 19: F(std::nearbyint(a)); break;
        case 20: F(std::floor(a)); break;
        case 21: mova(std::floor(double(a) + 0.5)); break;
        case 22: mova(std::floor(a)); break;
        case 24: mova(ia < -256 || ia > 255 ? -256 : ia); break;
        case 25: r.v = u[0]; break;
        case 26: break;
        case 30: pset(u[0] > u[1]); break;
        case 31: pset(u[0] >= u[1]); break;
        case 32: pset(a == b); break;
        case 33: pset(a > b); break;
        case 34: pset(a >= b); break;
        case 35: pset(a != b); break;
        case 36:
            r.pred_valid = true;
            r.pred = a == 1.0f;
            r.v = a == 1.0f ? 0 : a == 0.0f ? kOne : u[0];
            break;
        case 37:
            r.pred_valid = true;
            r.pred = a <= b;
            r.v = a <= b ? 0 : fu(a - b);
            break;
        case 38: r.pred_valid = true; r.pred = false; r.v = fu(kMaxFloat); break;
        case 39:
            r.pred_valid = true;
            r.pred = a == 0.0f;
            r.v = a == 0.0f ? 0 : u[0];
            break;
        case 40: ppush(b == 0.0f, a == 0.0f, fu(a + 1.0f)); break;
        case 41: ppush(b > 0.0f, a == 0.0f, fu(a + 1.0f)); break;
        case 42: ppush(b >= 0.0f, a == 0.0f, fu(a + 1.0f)); break;
        case 43: ppush(b != 0.0f, a == 0.0f, fu(a + 1.0f)); break;
        case 44: kill(a == b); break;
        case 45: kill(a > b); break;
        case 46: kill(a >= b); break;
        case 47: kill(a != b); break;
        case 48: r.v = u[0] & u[1]; break;
        case 49: r.v = u[0] | u[1]; break;
        case 50: r.v = u[0] ^ u[1]; break;
        case 51: r.v = ~u[0]; break;
        case 52: r.v = u[0] + u[1]; break;
        case 53: r.v = u[0] - u[1]; break;
        case 54: r.v = uint32_t(std::max(ia, ib)); break;
        case 55: r.v = uint32_t(std::min(ia, ib)); break;
        case 56: r.v = std::max(u[0], u[1]); break;
        case 57: r.v = std::min(u[0], u[1]); break;
        case 58: D(ia == ib); break;
        case 59: D(ia > ib); break;
        case 60: D(ia >= ib); break;
        case 61: D(ia != ib); break;
        case 62: D(u[0] > u[1]); break;
        case 63: D(u[0] >= u[1]); break;
        case 64: kill(u[0] > u[1]); break;
        case 65: kill(u[0] >= u[1]); break;
        case 66: pset(ia == ib); break;
        case 67: pset(ia > ib); break;
        case 68: pset(ia >= ib); break;
        case 69: pset(ia != ib); break;
        case 70: kill(ia == ib); break;
        case 71: kill(ia > ib); break;
        case 72: kill(ia >= ib); break;
        case 73: kill(ia != ib); break;
        case 74: ppush(ib == 0, ia == 0, u[0] + 1); break;
        case 75: ppush(ib > 0, ia == 0, u[0] + 1); break;
        case 76: ppush(ib >= 0, ia == 0, u[0] + 1); break;
        case 77: ppush(ib != 0, ia == 0, u[0] + 1); break;
        case 78: ppush(ib < 0, ia == 0, u[0] + 1); break;
        case 79: ppush(ib <= 0, ia == 0, u[0] + 1); break;
        case 97: F(a == 0.0f ? 1.0 : std::exp2(double(a))); break;
        case 98: case 99: {
            double x = a == 1.0f ? 0.0 : std::log2(double(a));
            if (in.op == 98 && std::isinf(x) && x < 0)
                x = -kMaxFloat;
            F(x);
            break;
        }
        case 100: case 101: case 102: case 103: case 104: case 105: {
            bool sq = in.op >= 103;
            double x = a == 1.0f ? 1.0 : sq ? 1.0 / std::sqrt(double(a)) : 1.0 / double(a);
            float f = float(x);
            if (std::isinf(f) && (in.op == 100 || in.op == 103))
                f = std::copysign(kMaxFloat, f);
            else if (std::isinf(f) && (in.op == 101 || in.op == 104))
                f = std::copysign(0.0f, f);
            r.v = fu(f);
            break;
        }
        case 106: F(a == 1.0f ? 1.0 : std::sqrt(double(a))); break;
        case 107: {
            double t = std::trunc(double(a));
            r.v = (std::isnan(t) || std::fabs(t) >= 9.2e18) ? 0 : uint32_t(uint64_t(int64_t(t)));
            break;
        }
        case 108: F(double(ia)); break;
        case 109: F(double(u[0])); break;
        case 110: F(std::sin(double(a))); break;
        case 111: F(std::cos(double(a))); break;
        case 112: {
            uint32_t sh = u[1];
            if (r7())
                sh &= 31;
            r.v = sh > 31 ? (ia < 0 ? 0xffffffffu : 0) : uint32_t(ia >> sh);
            break;
        }
        case 113: r.v = u[1] > 31 ? 0 : u[0] >> u[1]; break;
        case 114: r.v = u[1] > 31 ? 0 : u[0] << u[1]; break;
        case 115: r.v = uint32_t(int64_t(ia) * ib); break;
        case 116: r.v = uint32_t(uint64_t(int64_t(ia) * ib) >> 32); break;
        case 117: r.v = u[0] * u[1]; break;
        case 118: r.v = uint32_t((uint64_t(u[0]) * u[1]) >> 32); break;
        case 120: r.v = u[0] ? uint32_t(std::min<uint64_t>(0xffffffffull, (1ull << 32) / u[0])) : 0xffffffffu; break;
        case 121: {
            double t = std::trunc(double(a));
            r.v = (std::isnan(t) || t < 0) ? 0 : t >= 4294967296.0 ? uint32_t(uint64_t(t)) : uint32_t(t);
            break;
        }
        }
        return r;
    }

    void run_group(const std::vector<Ins>& g, const std::vector<uint8_t>& exec, uint32_t cf_inst)
    {
        next_pv = pv;
        next_pred = pred;
        cur_writes.clear();
        // Slot order: vector writes first, so a trans write to the same element wins
        std::vector<const Ins*> order;
        for (const Ins& in : g)
            order.push_back(&in);
        std::stable_sort(order.begin(), order.end(), [](const Ins* a, const Ins* b) { return a->slot < b->slot; });
        const Ins* red[4] = {};
        for (const Ins* in : order)
            if (in->info.flags & kReduce)
                red[in->slot] = in;
        bool full_reduce = red[0] && red[1] && red[2] && red[3];
        struct Pending {
            uint32_t lane, reg, chan, v;
        };
        std::vector<Pending> writes;
        bool cube_warned = false, first = true;
        for (uint32_t lane = 0; lane < l.n; ++lane) {
            if (!exec[lane])
                continue;
            uint32_t src[5][3] = {};
            bool on[5] = {};
            for (const Ins* in : order) {
                on[in->slot] = in->pred_sel == 0 || (in->pred_sel == 2 && !pred[lane]) || (in->pred_sel == 3 && pred[lane]);
                for (uint32_t i = 0; i < in->info.nsrc; ++i)
                    src[in->slot][i] = read_src(*in, i, lane);
            }
            if (first)
                check_aliasing(order, lane);
            uint32_t redv[4] = {};
            if (full_reduce) {
                uint32_t op = red[0]->op;
                if (op == 80 || op == 81) {
                    double sum = 0;
                    for (int k = 0; k < 4; ++k) {
                        float x = ftz(uf(src[k][0])), y = ftz(uf(src[k][1]));
                        sum += op == 80 ? fmul(x, y) : x * y;
                    }
                    redv[0] = redv[1] = redv[2] = redv[3] = fu(float(sum));
                } else if (op == 83) {
                    float m = ftz(uf(src[0][0]));
                    for (int k = 1; k < 4; ++k)
                        m = std::max(m, ftz(uf(src[k][0])));
                    redv[0] = redv[1] = redv[2] = redv[3] = fu(m);
                } else {
                    if (!cube_warned && (src[1][0] != src[0][0] || src[2][1] != src[0][0] || src[3][1] != src[0][0] ||
                                 src[1][1] != src[2][0] || src[0][1] != src[3][0])) {
                        cube_warned = true;
                        err("CUBE operands are not Rn.zzxy / Rn.yxzz of one vector");
                    }
                    cube(ftz(uf(src[2][0])), ftz(uf(src[3][0])), ftz(uf(src[0][0])), redv);
                }
            }
            for (const Ins* in : order) {
                if (!on[in->slot] || (!in->op3 && in->op == 26))
                    continue;
                Res r;
                if (in->info.flags & kReduce)
                    r.v = redv[in->slot];
                else
                    r = exec_op(*in, src[in->slot]);
                // OMOD and CLAMP do not apply to the CUBE face id
                bool face = (in->info.flags & kReduce) && in->op == 82 && in->slot == 3;
                if ((in->info.flags & kFloat) && !face)
                    r.v = out_mod(*in, r.v);
                if (r.mova)
                    ar[size_t{lane} * 4 + in->slot] = r.ar;
                else
                    next_pv[size_t{lane} * 5 + in->slot] = r.v;
                if (r.pred_valid) {
                    if (in->up)
                        next_pred[lane] = r.pred;
                    if (in->uem) {
                        uint8_t fail = cf_inst == 13 ? kContinue : cf_inst == 14 ? kBreak : kBranch;
                        alu_st[lane] = r.pred ? kActive : fail;
                    }
                }
                if (r.kill)
                    valid[lane] = 0;
                if (!in->wmask || r.mova)
                    continue;
                int64_t d = int64_t(in->dst) + (in->dst_rel ? index(*in, lane) : 0);
                bool temp = d >= int64_t(temp_base()) && d < 128 && d >= int64_t(s.gprs);
                if (d >= 0 && (d < int64_t(s.gprs) || temp)) {
                    if (temp && in->dst_rel)
                        err("relative write to clause temporary R" + std::to_string(d));
                    writes.push_back({lane, uint32_t(d), in->elem, r.v});
                    if (first)
                        cur_writes.push_back({uint32_t(d), in->elem, in->dst_rel && in->index_mode < 4});
                } else if (!in->dst_rel) {
                    err(std::string(in->info.name) + " writes R" + std::to_string(d) + " beyond NUM_GPRS " +
                        std::to_string(s.gprs));
                }
            }
            first = false;
        }
        for (const Pending& w : writes) {
            l.reg(w.lane, w.reg)[w.chan] = w.v;
            if (w.reg >= temp_base() && w.reg >= s.gprs)
                temp_ok[w.reg * 4 + w.chan] = 1;
        }
        // PV/PS validity is static: unused slots and NOPs invalidate, MOVA leaves them undefined
        bool ok[5] = {};
        for (const Ins& in : g) {
            ok[in.slot] = !(in.info.flags & kMova) && !(!in.op3 && in.op == 26);
            if (in.info.flags & kMova)
                ar_ok = true;
        }
        std::copy(std::begin(ok), std::end(ok), std::begin(pv_ok));
        pv.swap(next_pv);
        pred.swap(next_pred);
        prev_writes.swap(cur_writes);
    }

    // ISA 4.11: writes and reads of the adjacent group that mix GPR_INDEX with other addressing must not alias
    void check_aliasing(const std::vector<const Ins*>& order, uint32_t lane)
    {
        for (const Ins* in : order)
            for (uint32_t i = 0; i < in->info.nsrc; ++i) {
                const Src& x = in->src[i];
                if (x.sel >= 128)
                    continue;
                bool gi = x.rel && in->index_mode < 4;
                int64_t r = int64_t(x.sel) + (x.rel ? index(*in, lane) : 0);
                for (const Wr& w : prev_writes)
                    if (w.gpr_index != gi && int64_t(w.gpr) == r && w.chan == x.chan)
                        err(std::string(in->info.name) + " reads R" + std::to_string(r) + "." + "xyzw"[x.chan] +
                            " written by the previous group with different GPR_INDEX addressing");
            }
    }

    // CUBE per ISA: X = T (tc), Y = S (sc), Z = 2 * major axis, W = face id
    // UNVERIFIED: face/sc/tc table from mesa src/compiler/nir/nir_opcodes.py:1518 cube_amd
    static void cube(float x, float y, float z, uint32_t out[4])
    {
        float ax = std::fabs(x), ay = std::fabs(y), az = std::fabs(z), sc, tc, ma, face;
        if (az >= ax && az >= ay) {
            ma = z;
            sc = z < 0 ? -x : x;
            tc = -y;
            face = z < 0 ? 5 : 4;
        } else if (ay >= ax) {
            ma = y;
            sc = x;
            tc = y < 0 ? -z : z;
            face = y < 0 ? 3 : 2;
        } else {
            ma = x;
            sc = x < 0 ? z : -z;
            tc = -y;
            face = x < 0 ? 1 : 0;
        }
        out[0] = fu(tc);
        out[1] = fu(sc);
        out[2] = fu(2.0f * ma);
        out[3] = fu(face);
    }

    // ---------------------------------------------------------------- texture and vertex fetch clauses
    void fetch_clause(uint32_t addr, uint32_t count, bool tex, const std::vector<uint8_t>& exec)
    {
        if (count > (r7() ? 16u : 8u))
            err("fetch clause COUNT " + std::to_string(count) + " exceeds the maximum");
        if (addr & 1)
            err("fetch clause ADDR " + std::to_string(addr) + " is not 16-byte aligned");
        std::string cf_where = where;
        for (uint32_t k = 0; k < count; ++k) {
            uint64_t a = base + uint64_t(addr) * 8 + k * 16;
            where = cf_where + (tex ? " TEX " : " VTX ") + hex(a);
            uint32_t w[4] = {ins32(a), ins32(a + 4), ins32(a + 8), ins32(a + 12)};
            uint32_t op = bf(w[0], 0, 5);
            if (op <= 2) {
                if (op == 1)
                    fatal("VTX_SEMANTIC is not modeled");
                if (op == 2)
                    fatal("MEM read is not modeled");
                vtx_fetch(w, exec);
            } else if (!tex) {
                fatal("texture instruction " + std::to_string(op) + " in a vertex fetch clause");
            } else {
                tex_inst(w, op, exec);
            }
        }
        where = cf_where;
    }

    // Vertex fetch (VTX_WORD0/1_GPR/2)
    void vtx_fetch(const uint32_t w[4], const std::vector<uint8_t>& exec)
    {
        uint32_t fetch_type = bf(w[0], 5, 2), buf = bf(w[0], 8, 8), src_gpr = bf(w[0], 16, 7);
        bool src_rel = bf(w[0], 23, 1);
        uint32_t src_sel = bf(w[0], 24, 2);
        uint32_t dst_gpr = bf(w[1], 0, 7);
        bool dst_rel = bf(w[1], 7, 1);
        uint32_t dsel[4] = {bf(w[1], 9, 3), bf(w[1], 12, 3), bf(w[1], 15, 3), bf(w[1], 18, 3)};
        bool ucf = bf(w[1], 21, 1);
        uint32_t format = bf(w[1], 22, 6), offset = bf(w[2], 0, 16), endian = bf(w[2], 16, 2);
        Conv cv;
        cv.num = bf(w[1], 28, 2);
        cv.comp[0] = cv.comp[1] = cv.comp[2] = cv.comp[3] = bf(w[1], 30, 1);
        cv.srf = bf(w[1], 31, 1);
        if (r7() && bf(w[2], 20, 1))
            fatal("VTX ALT_CONST is not modeled");
        if (fetch_type == 3)
            err("VTX FETCH_TYPE 3 is reserved");
        const uint32_t* table = fetch && s.fetch_res ? s.fetch_res : s.res;
        uint32_t n = fetch && s.fetch_res ? s.nfetch_res : s.nres;
        if (!table || buf >= n)
            fatal("VTX BUFFER_ID " + std::to_string(buf) + " beyond the resource table");
        const uint32_t* rs = table + buf * 7;
        if (bf(rs[6], 30, 2) != 3)
            err("VTX BUFFER_ID " + std::to_string(buf) + " is not a valid buffer resource");
        uint64_t rbase = rs[0] | uint64_t(bf(rs[2], 0, 8)) << 32;
        uint64_t size = uint64_t(rs[1]) + 1;
        uint32_t stride = bf(rs[2], 8, 11);
        bool clamp_nan = bf(rs[2], 19, 1);
        if (ucf) {
            format = bf(rs[2], 20, 6);
            cv.num = bf(rs[2], 26, 2);
            cv.comp[0] = cv.comp[1] = cv.comp[2] = cv.comp[3] = bf(rs[2], 28, 1);
            cv.srf = bf(rs[2], 29, 1);
            // UNVERIFIED: USE_CONST_FIELDS also selects the resource ENDIAN_SWAP
            endian = bf(rs[2], 30, 2);
        }
        Fmt f = fmt_info(format);
        if (!f.bytes || f.bc)
            fatal("VTX DATA_FORMAT " + std::to_string(format) + " is not supported");
        uint32_t add = fetch_type == 0 ? s.base_vtx : fetch_type == 1 ? s.start_inst : 0;
        std::string why;
        for (uint32_t i = 0; i < l.n; ++i) {
            if (!exec[i])
                continue;
            helper_fetch = s.pixel && !valid[i];
            uint32_t sr = src_gpr + (src_rel ? uint32_t(loop.al) : 0);
            const uint32_t* sv = gpr_read(i, sr, "VTX source");
            uint32_t index = (sv ? sv[src_sel] : 0) + add;
            uint64_t off = uint64_t(index) * stride + offset;
            uint32_t out[4];
            if (off + f.bytes > size) {
                if (s.size_faults && !ucf) // buffer textures: the application's index, out of range reads zeros
                    err("VTX fetch at " + std::to_string(off) + " + " + std::to_string(f.bytes) +
                        " bytes crosses the resource SIZE " + std::to_string(size));
                uint32_t cl = clamp_nan ? 0xffc00000u : 0;
                out[0] = out[1] = out[2] = 0;
                out[3] = one_for(cv);
                for (uint32_t c = 0; c < f.nch; ++c)
                    out[c] = cl;
            } else {
                const uint8_t* p = mem(rbase + off, f.bytes, "vertex buffer", Mem::kVertex);
                std::vector<uint8_t> tmp(f.bytes, 0);
                if (p)
                    std::memcpy(tmp.data(), p, f.bytes);
                byte_swap(tmp.data(), f.bytes, endian);
                if (!convert(f, tmp.data(), cv, out, why))
                    fatal("VTX: " + why);
            }
            uint32_t dr = dst_gpr + (dst_rel ? uint32_t(loop.al) : 0);
            uint32_t* d = gpr_write(i, dr, "VTX");
            if (!d)
                continue;
            for (uint32_t c = 0; c < 4; ++c) {
                if (dsel[c] == 7)
                    continue;
                d[c] = dsel[c] < 4 ? out[dsel[c]] : dsel[c] == 5 ? one_for(cv) : 0;
            }
        }
    }

    TexRes tex_res(uint32_t id)
    {
        if (!s.res || id >= s.nres)
            fatal("RESOURCE_ID " + std::to_string(id) + " beyond the resource table");
        const uint32_t* r = s.res + id * 7;
        TexRes t{};
        t.dim = bf(r[0], 0, 3);
        t.tile_mode = bf(r[0], 3, 4);
        t.tile_type = bf(r[0], 7, 1);
        // UNVERIFIED: PITCH is (pitch / 8) - 1 in texels (linux r600_cs.c:1513, mesa r600_state.c:785)
        t.pitch = (bf(r[0], 8, 11) + 1) * 8;
        t.width = bf(r[0], 19, 13) + 1;
        t.height = bf(r[1], 0, 13) + 1;
        t.depth = bf(r[1], 13, 13) + 1;
        t.format = bf(r[1], 26, 6);
        // UNVERIFIED: BASE_ADDRESS and MIP_ADDRESS in 256-byte units (linux r600_cs.c:1507)
        t.base = uint64_t(r[2]) << 8;
        t.mip = uint64_t(r[3]) << 8;
        for (int c = 0; c < 4; ++c)
            t.conv.comp[c] = bf(r[4], 2 * c, 2);
        t.conv.num = bf(r[4], 8, 2);
        t.conv.srf = bf(r[4], 10, 1);
        t.conv.degamma = bf(r[4], 11, 1);
        t.endian = bf(r[4], 12, 2);
        for (int c = 0; c < 4; ++c)
            t.sel[c] = bf(r[4], 16 + 3 * c, 3);
        t.base_level = bf(r[4], 28, 4);
        t.last_level = bf(r[5], 0, 4);
        t.base_array = bf(r[5], 4, 13);
        t.last_array = bf(r[5], 17, 13);
        t.type = bf(r[6], 30, 2);
        if (t.type != 2)
            err("RESOURCE_ID " + std::to_string(id) + " is not a valid texture resource");
        return t;
    }

    Sampler sampler(uint32_t id)
    {
        if (!s.samp || id >= s.nsamp)
            fatal("SAMPLER_ID " + std::to_string(id) + " beyond the sampler table");
        const uint32_t* r = s.samp + id * 3;
        Sampler m{};
        for (int c = 0; c < 3; ++c)
            m.clamp[c] = bf(r[0], 3 * c, 3);
        m.mag = bf(r[0], 9, 3);
        m.min = bf(r[0], 12, 3);
        m.zf = bf(r[0], 15, 2);
        m.mip = bf(r[0], 17, 2);
        m.border_type = bf(r[0], 22, 2);
        m.compare = bf(r[0], 26, 3);
        // UNVERIFIED: MIN/MAX_LOD unsigned 4.6 and LOD_BIAS signed 6.6 fixed point (mesa r600_state.c:640-642)
        m.min_lod = float(bf(r[1], 0, 10)) / 64.0f;
        m.max_lod = float(bf(r[1], 10, 10)) / 64.0f;
        m.bias = float(int32_t(r[1]) >> 20) / 64.0f;
        if (m.mag == 2 || m.min == 2)
            fatal("bicubic filtering is not modeled");
        if (bf(r[0], 29, 2))
            fatal("CHROMA_KEY is not modeled");
        if (bf(r[2], 26, 1))
            fatal("FETCH_4 is not modeled");
        if (m.mip == 3)
            err("MIP_FILTER 3 is reserved");
        return m;
    }

    // Level geometry: level 0 at BASE_ADDRESS, level 1 at MIP_ADDRESS, further levels packed after it
    // UNVERIFIED: mip dimensions rounded to powers of two and packed per linux r600_cs.c:1411 r600_texture_size
    struct Level {
        Surf surf;
        uint32_t w, h, d;   // logical size in texels
    };

    Level level(const TexRes& t, const Fmt& f, uint32_t lv)
    {
        uint32_t bw = f.bc ? 4 : 1;
        uint32_t mode = t.tile_mode;
        uint32_t pitch_align = 1, height_align = 1;
        auto aligns = [&] {
            if (mode == kLinearAligned) {
                pitch_align = std::max(64u, s.tiling.group / f.bytes);
            } else if (mode == k1DTiledThin1) {
                pitch_align = std::max(8u, s.tiling.group / (8 * f.bytes));
                height_align = 8;
            } else if (mode == k2DTiledThin1) {
                Surf m;
                m.bpe = f.bytes, m.t = s.tiling;
                macro_tile(m, pitch_align, height_align);
            }
        };
        aligns();
        bool cube = t.dim == 3, arr = t.dim == 4 || t.dim == 5;
        // UNVERIFIED: 6 faces per cube (mesa radeon surface layout; linux r600_cs.c:1533 sizes RV770 cubes with 8)
        uint32_t layers = cube ? 6 * t.depth : 0;
        auto minify = [](uint32_t v, uint32_t i) {
            uint32_t x = std::max(1u, v >> i);
            return i ? std::bit_ceil(x) : x;
        };
        // UNVERIFIED: a 2D level below one macro tile and all after it are 1D tiled (libdrm radeon_surface.c:179)
        auto dims = [&](uint32_t i, uint32_t& nbx, uint32_t& nby, uint32_t& nd) {
            nbx = (minify(t.width, i) + bw - 1) / bw;
            nby = (minify(t.height, i) + bw - 1) / bw;
            if (i && mode == k2DTiledThin1 && (nbx < pitch_align || nby < height_align))
                mode = k1DTiledThin1, aligns();
            nbx = (nbx + pitch_align - 1) / pitch_align * pitch_align;
            if (i == 0)
                nbx = std::max(nbx, t.pitch / bw);
            nby = (nby + height_align - 1) / height_align * height_align;
            nd = cube ? layers : arr ? t.depth : minify(t.depth, i);
        };
        uint32_t nbx, nby, nd;
        uint64_t addr = lv == 0 ? t.base : t.mip;
        for (uint32_t i = 1; i < lv; ++i) {
            dims(i, nbx, nby, nd);
            addr += uint64_t(nbx) * nby * f.bytes * nd;
        }
        dims(lv, nbx, nby, nd);
        if (lv == 0)
            nbx = t.pitch / bw;
        Level r;
        r.surf = {addr, mode, t.tile_type, nbx, nby, f.bytes, nd, s.tiling};
        r.w = std::max(1u, t.width >> lv);
        r.h = std::max(1u, t.height >> lv);
        r.d = (cube || arr) ? t.depth : std::max(1u, t.depth >> lv);
        return r;
    }

    // DIM 2D_MSAA, 2D_ARRAY_MSAA by TEX_INST_LD: XY the texel, Z the layer, W the sample (R600 ISA; Mesa sfn
    // lower_txf_ms_direct). UNVERIFIED: LAST_LEVEL holds log2 samples (Mesa r600_state.c:803); elements of all samples
    // of a pixel, 2D tiled, sample k at k * bytes (libdrm radeon_surface.c:337, as the CB and DB lay them out); beyond
    // the surface or samples 0. Colour must be expanded first: the texture unit does not read FMASK
    template <class SrcOf, class Write>
    void ms_load(const TexRes& t, const Fmt& f, uint32_t op, const std::vector<uint8_t>& exec, SrcOf src_of, Write write)
    {
        if (op != 3)
            fatal("DIM 2D_MSAA by an instruction other than LD is not modeled");
        if (f.bc || t.tile_mode != k2DTiledThin1 || t.base_level || !t.last_level || t.last_level > 3 || (t.dim == 6 && t.depth != 1))
            fatal("DIM 2D_MSAA: compressed, not 2D tiled, BASE_LEVEL, LAST_LEVEL or depth not modeled");
        if (!t.tile_type && s.ms_compressed && s.ms_compressed(t.base))
            err("multisampled colour read by LD without SPECIAL_EXPAND_SAMPLES since it was drawn (R6xx registers CB_COLOR_CONTROL)");
        const uint32_t ns = 1u << t.last_level;
        Fmt fm = f;
        fm.bytes = f.bytes * ns;
        TexRes t0 = t;
        t0.last_level = 0, t0.dim = t.dim == 6 ? 1 : 5;
        const Level lv = level(t0, fm, 0);
        std::string why;
        if (!surf_check(lv.surf, why))
            err("DIM 2D_MSAA: " + why);
        const Mem::Kind kind = lv.surf.tile_type ? Mem::kTextureNonDisp : Mem::kTextureDisp;
        for (uint32_t i = 0; i < l.n; ++i) {
            if (!exec[i])
                continue;
            helper_fetch = s.pixel && !valid[i];
            float c[4];
            src_of(i, c);
            int32_t raw[4];
            for (int k = 0; k < 4; ++k)
                raw[k] = int32_t(fu(c[k]));
            uint32_t v[4] = {0, 0, 0, one_for(t.conv)}, result[4] = {};
            const uint32_t z = t.dim == 7 ? uint32_t(raw[2]) : 0;
            if (raw[0] >= 0 && raw[1] >= 0 && raw[3] >= 0 && uint32_t(raw[0]) < lv.w && uint32_t(raw[1]) < lv.h && uint32_t(raw[3]) < ns &&
                z < t.depth) {
                const uint64_t a = surf_offset(lv.surf, uint32_t(raw[0]), uint32_t(raw[1]), z) + uint64_t(raw[3]) * f.bytes;
                if (const uint8_t* p = mem(a, f.bytes, "texture", kind)) {
                    std::vector<uint8_t> tmp(p, p + f.bytes);
                    byte_swap(tmp.data(), f.bytes, t.endian);
                    if (!convert(f, tmp.data(), t.conv, v, why))
                        fatal("texture: " + why);
                }
                for (int k = 0; k < 4; ++k)
                    result[k] = t.sel[k] < 4 ? v[t.sel[k]] : t.sel[k] == 5 ? one_for(t.conv) : 0;
            }
            write(i, result);
        }
    }

    // Fetch one texel after format conversion and resource DST_SEL; false = border
    void texel(const TexRes& t, const Fmt& f, const Level& lv, uint32_t x, uint32_t y, uint32_t z, float out[4],
        uint32_t raw[4])
    {
        uint32_t v[4] = {0, 0, 0, one_for(t.conv)};
        const Mem::Kind kind = lv.surf.array_mode < k1DTiledThin1 ? Mem::kTexture :
                lv.surf.tile_type ? Mem::kTextureNonDisp : Mem::kTextureDisp;
        // UNVERIFIED: no document addresses texels beyond PITCH; the surface is PITCH wide (R6xx_3D_Registers SQ_TEX_RESOURCE)
        if (!helper_fetch && (f.bc ? x / 4 : x) >= lv.surf.pitch)
            fatal("texture: texel " + std::to_string(x) + " beyond the PITCH of " + std::to_string(lv.surf.pitch * (f.bc ? 4 : 1)));
        if (f.bc) {
            uint64_t a = surf_offset(lv.surf, x / 4, y / 4, z);
            const uint8_t* p = mem(a, f.bytes, "texture", kind);
            float c[4] = {0, 0, 0, 1};
            if (p) {
                std::vector<uint8_t> tmp(p, p + f.bytes);
                byte_swap(tmp.data(), f.bytes, t.endian);
                bc_texel(f.bc, tmp.data(), x % 4, y % 4, c, t.conv.comp[0] == 1);
                // UNVERIFIED: FORCE_DEGAMMA after the decompression (as D3D10 orders it)
                for (int i = 0; i < 3 && t.conv.degamma && f.bc <= 3; ++i)
                    c[i] = srgb_to_linear(c[i]);
            }
            for (int i = 0; i < 4; ++i)
                v[i] = fu(c[i]);
        } else {
            uint64_t a = surf_offset(lv.surf, x, y, z);
            const uint8_t* p = mem(a, f.bytes, "texture", kind);
            if (p) {
                std::vector<uint8_t> tmp(p, p + f.bytes);
                byte_swap(tmp.data(), f.bytes, t.endian);
                std::string why;
                if (!convert(f, tmp.data(), t.conv, v, why))
                    fatal("texture: " + why);
            }
        }
        for (int c = 0; c < 4; ++c) {
            uint32_t sel = t.sel[c];
            raw[c] = sel < 4 ? v[sel] : sel == 5 ? one_for(t.conv) : 0;
            out[c] = uf(raw[c]);
        }
    }

    void border(const Sampler& m, uint32_t id, float out[4]) const
    {
        static const float k[3][4] = {{0, 0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1, 1}};
        for (int c = 0; c < 4; ++c)
            out[c] = m.border_type < 3 ? k[m.border_type][c] : (s.border ? uf(s.border[id * 4 + c]) : 0.0f);
    }

    // Texel index with wrap mode; returns false when the border colour is used
    static bool wrap(int64_t i, uint32_t n, uint32_t mode, uint32_t& out)
    {
        int64_t N = n;
        switch (mode) {
        case 0:
            out = uint32_t(((i % N) + N) % N);
            return true;
        case 1: {
            int64_t m = ((i % (2 * N)) + 2 * N) % (2 * N);
            out = uint32_t(m < N ? m : 2 * N - 1 - m);
            return true;
        }
        case 2: case 3:
            out = uint32_t(std::clamp<int64_t>(i, 0, N - 1));
            return true;
        default:
            if (i < 0 || i >= N)
                return false;
            out = uint32_t(i);
            return true;
        }
    }

    // Coordinate preprocessing of mirror-once and half-border modes in texel space
    static double wrap_coord(double c, uint32_t n, uint32_t mode)
    {
        if (mode == 3 || mode == 5 || mode == 7)
            c = std::fabs(c);
        if (mode == 4 || mode == 5)
            c = std::clamp(c, 0.0, double(n));
        return c;
    }

    // Filter weights are quantized to 1/256 (assumption: no documented precision)
    static double q8(double w) { return std::floor(w * 256.0 + 0.5) / 256.0; }

    struct Sample {
        uint32_t samp_id = 0;
        bool compare = false;
        float ref = 0;
    };

    // Sample one mip level; coordinates in texel space of this level
    void sample_level(const TexRes& t, const Fmt& f, const Sampler& m, const Level& lv, bool linear, int dims,
        const double c[3], const Sample& sm, double out[4], bool& int_raw, uint32_t raw_out[4])
    {
        uint32_t n[3] = {lv.w, lv.h, lv.d};
        int64_t i0[3] = {}, cnt[3] = {1, 1, 1};
        double frac[3] = {};
        for (int k = 0; k < 3; ++k) {
            if (k >= dims) {
                i0[k] = int64_t(c[k]);
                continue;
            }
            double x = wrap_coord(c[k], n[k], m.clamp[k]);
            bool lin = linear && (k < 2 || m.zf == 2);
            if (lin) {
                double xs = x - 0.5;
                i0[k] = int64_t(std::floor(xs));
                frac[k] = q8(xs - std::floor(xs));
                cnt[k] = 2;
            } else {
                i0[k] = int64_t(std::floor(x));
                if ((m.clamp[k] == 4 || m.clamp[k] == 5) && i0[k] >= int64_t(n[k]))
                    i0[k] = n[k] - 1;
            }
        }
        for (int c2 = 0; c2 < 4; ++c2)
            out[c2] = 0;
        double best = -1;
        for (int64_t dz = 0; dz < cnt[2]; ++dz)
            for (int64_t dy = 0; dy < cnt[1]; ++dy)
                for (int64_t dx = 0; dx < cnt[0]; ++dx) {
                    double wgt = (cnt[0] == 2 ? (dx ? frac[0] : 1 - frac[0]) : 1) *
                             (cnt[1] == 2 ? (dy ? frac[1] : 1 - frac[1]) : 1) *
                             (cnt[2] == 2 ? (dz ? frac[2] : 1 - frac[2]) : 1);
                    int64_t idx[3] = {i0[0] + dx, i0[1] + dy, i0[2] + dz};
                    uint32_t u[3] = {};
                    bool inside = true;
                    for (int k = 0; k < 3; ++k) {
                        if (k >= dims) {
                            u[k] = k < 2 ? 0 : uint32_t(std::clamp<int64_t>(idx[k], 0, int64_t(lv.surf.slices) - 1));
                            continue;
                        }
                        inside &= wrap(idx[k], n[k], m.clamp[k], u[k]);
                    }
                    float tx[4];
                    uint32_t raw[4] = {};
                    if (inside)
                        texel(t, f, lv, u[0], u[1], u[2], tx, raw);
                    else
                        border(m, sm.samp_id, tx);
                    if (sm.compare) {
                        // UNVERIFIED: compares the X channel after the resource DST_SEL
                        float z = tx[0];
                        bool pass = false;
                        switch (m.compare) {
                        case 0: pass = false; break;
                        case 1: pass = sm.ref < z; break;
                        case 2: pass = sm.ref == z; break;
                        case 3: pass = sm.ref <= z; break;
                        case 4: pass = sm.ref > z; break;
                        case 5: pass = sm.ref != z; break;
                        case 6: pass = sm.ref >= z; break;
                        default: pass = true; break;
                        }
                        tx[0] = tx[1] = tx[2] = tx[3] = pass ? 1.0f : 0.0f;
                    }
                    for (int c2 = 0; c2 < 4; ++c2)
                        out[c2] += wgt * tx[c2];
                    if (wgt > best) {
                        best = wgt;
                        std::copy(raw, raw + 4, raw_out);
                        int_raw = inside && t.conv.num == 1 && !f.flt && !sm.compare;
                    }
                }
    }

    // Texture instructions (TEX_WORD0/1/2)
    void tex_inst(const uint32_t w[4], uint32_t op, const std::vector<uint8_t>& exec)
    {
        uint32_t res_id = bf(w[0], 8, 8), src_gpr = bf(w[0], 16, 7);
        bool src_rel = bf(w[0], 23, 1);
        uint32_t dst_gpr = bf(w[1], 0, 7);
        bool dst_rel = bf(w[1], 7, 1);
        uint32_t dsel[4] = {bf(w[1], 9, 3), bf(w[1], 12, 3), bf(w[1], 15, 3), bf(w[1], 18, 3)};
        float ibias = float(int32_t(w[1] << 4) >> 25) / 16.0f;
        bool norm[4] = {bool(bf(w[1], 28, 1)), bool(bf(w[1], 29, 1)), bool(bf(w[1], 30, 1)), bool(bf(w[1], 31, 1))};
        float off[3] = {float(int32_t(w[2] << 27) >> 27) / 2.0f, float(int32_t(w[2] << 22) >> 27) / 2.0f,
            float(int32_t(w[2] << 17) >> 27) / 2.0f};
        uint32_t samp_id = bf(w[2], 15, 5);
        uint32_t ssel[4] = {bf(w[2], 20, 3), bf(w[2], 23, 3), bf(w[2], 26, 3), bf(w[2], 29, 3)};
        if (r7() && bf(w[0], 24, 1))
            fatal("TEX ALT_CONST is not modeled");
        auto src_of = [&](uint32_t lane, float c[4]) {
            uint32_t r = src_gpr + (src_rel ? uint32_t(loop.al) : 0);
            const uint32_t* v = gpr_read(lane, r, "TEX source");
            for (int k = 0; k < 4; ++k) {
                uint32_t sl = ssel[k];
                c[k] = sl < 4 ? (v ? uf(v[sl]) : 0.0f) : sl == 5 ? 1.0f : 0.0f;
            }
        };
        auto write = [&](uint32_t lane, const uint32_t v[4]) {
            uint32_t r = dst_gpr + (dst_rel ? uint32_t(loop.al) : 0);
            uint32_t* d = gpr_write(lane, r, "TEX");
            if (!d)
                return;
            uint32_t tmp[4];
            for (int k = 0; k < 4; ++k)
                tmp[k] = dsel[k] < 4 ? v[dsel[k]] : dsel[k] == 5 ? kOne : 0;
            for (int k = 0; k < 4; ++k)
                if (dsel[k] != 7)
                    d[k] = tmp[k];
        };
        for (int k = 0; k < 4; ++k)
            if (ssel[k] == 6 || ssel[k] == 7)
                err("TEX SRC_SEL " + std::to_string(ssel[k]) + " is reserved");
        switch (op) {
        case 7: case 8: {   // GET_GRADIENTS_H/V
            if (!s.pixel)
                fatal("GET_GRADIENTS outside of a pixel shader");
            std::vector<float> c(size_t{l.n} * 4);
            for (uint32_t i = 0; i < l.n; ++i)
                src_of(i, &c[size_t{i} * 4]);
            for (uint32_t i = 0; i < l.n; ++i) {
                if (!exec[i])
                    continue;
                uint32_t q = i & ~3u, nb = op == 7 ? q + 1 : q + 2;
                uint32_t v[4];
                for (int k = 0; k < 4; ++k)
                    v[k] = fu(c[size_t{nb} * 4 + k] - c[size_t{q} * 4 + k]);
                write(i, v);
            }
            return;
        }
        case 11: case 12:   // SET_GRADIENTS_H/V
            for (uint32_t i = 0; i < l.n; ++i) {
                if (!exec[i])
                    continue;
                float c[4];
                src_of(i, c);
                for (int k = 0; k < 3; ++k)
                    grad[size_t{i} * 6 + (op == 12 ? 3 : 0) + k] = c[k];
            }
            return;
        case 4: {   // GET_TEXTURE_RESINFO
            TexRes t = tex_res(res_id);
            for (uint32_t i = 0; i < l.n; ++i) {
                if (!exec[i])
                    continue;
                float c[4];
                src_of(i, c);
                uint32_t lod = t.base_level + fu(c[0]);
                // UNVERIFIED: X/Y/Z = level size, W = number of levels
                uint32_t v[4] = {std::max(1u, t.width >> lod), std::max(1u, t.height >> lod),
                    (t.dim == 2) ? std::max(1u, t.depth >> lod) : t.depth, t.last_level - t.base_level + 1};
                write(i, v);
            }
            return;
        }
        case 3: case 16: case 17: case 18: case 19: case 20: case 23: case 24: case 27: case 28:
            break;
        default:
            fatal("texture instruction " + std::to_string(op) + " is not modeled");
        }
        if (s.tex_override) {   // texels from the caller: no resource
            for (uint32_t i = 0; i < l.n; ++i) {
                float ov[4];
                uint32_t result[4];
                if (!exec[i])
                    continue;
                if (!s.tex_override(res_id, samp_id, i, ov))
                    fatal("no texel for RESOURCE_ID " + std::to_string(res_id));
                for (int k = 0; k < 4; ++k)
                    result[k] = fu(ov[k]);
                write(i, result);
            }
            return;
        }
        TexRes t = tex_res(res_id);
        Fmt f = fmt_info(t.format);
        if (!f.bytes || f.nch == 0)
            fatal("texture DATA_FORMAT " + std::to_string(t.format) + " is not supported");
        if (t.dim >= 6) {
            ms_load(t, f, op, exec, src_of, write);
            return;
        }
        if (t.tile_mode != kLinearGeneral && t.tile_mode != kLinearAligned && t.tile_mode != k1DTiledThin1 &&
            t.tile_mode != k2DTiledThin1)
            fatal("texture TILE_MODE " + std::to_string(t.tile_mode) + " is not modeled");
        Level l0 = level(t, f, 0);
        std::string why;
        if (!surf_check(l0.surf, why))
            err("texture level 0: " + why);
        Sampler m = op == 3 ? Sampler{} : sampler(samp_id);
        int dims = t.dim == 0 || t.dim == 4 ? 1 : (t.dim == 2) ? 3 : 2;
        bool cube = t.dim == 3;
        std::vector<float> co(size_t{l.n} * 4);
        for (uint32_t i = 0; i < l.n; ++i)
            src_of(i, &co[size_t{i} * 4]);
        Level base_lv = level(t, f, t.base_level);
        auto texspace = [&](const float* c, double out[3]) {
            double u = c[0], v = c[1], z = c[2];
            if (cube) {
                u -= 1.0;
                v -= 1.0;
            }
            double sz[3] = {double(base_lv.w), double(base_lv.h), double(base_lv.d)};
            double in[3] = {u, v, z};
            for (int k = 0; k < 3; ++k)
                out[k] = (k < dims || (cube && k < 2)) ? (norm[k] ? in[k] * sz[k] : in[k]) + off[k] : in[k];
        };
        for (uint32_t i = 0; i < l.n; ++i) {
            if (!exec[i])
                continue;
            helper_fetch = s.pixel && !valid[i];
            const float* c = &co[size_t{i} * 4];
            uint32_t result[4] = {};
            if (op == 3) {  // LD: integer texel coordinates, level in W
                int32_t raw[4];
                for (int k = 0; k < 4; ++k)
                    raw[k] = int32_t(fu(c[k]));
                uint32_t lvn = t.base_level + uint32_t(raw[3]);
                Level lv = level(t, f, std::min(lvn, 15u));
                int64_t x = int64_t(raw[0]) + int64_t(off[0]);
                int64_t y = dims >= 2 || cube ? int64_t(raw[1]) + int64_t(off[1]) : 0;
                int64_t z = dims == 3 ? int64_t(raw[2]) + int64_t(off[2]) :
                        t.dim == 4 ? int64_t(t.base_array) + raw[1] : t.dim == 5 ? int64_t(t.base_array) + raw[2] :
                        cube ? raw[2] : 0;
                int64_t zl = dims == 3 ? lv.d : lv.surf.slices;
                // UNVERIFIED: out-of-range LD returns 0
                if (lvn > t.last_level || x < 0 || y < 0 || z < 0 || x >= lv.w || y >= lv.h || z >= zl) {
                    write(i, result);
                    continue;
                }
                float tx[4];
                texel(t, f, lv, uint32_t(x), uint32_t(y), uint32_t(z), tx, result);
                write(i, result);
                continue;
            }
            // Level of detail
            double lod = 0;
            bool implicit = op == 16 || op == 18 || op == 24;
            auto rho = [&](const double dx[3], const double dy[3]) {
                double a = 0, b = 0;
                for (int k = 0; k < std::max(dims, cube ? 2 : 0); ++k) {
                    a += dx[k] * dx[k];
                    b += dy[k] * dy[k];
                }
                double r = std::sqrt(std::max(a, b));
                return r > 0 ? std::log2(r) : -1000.0;
            };
            if (implicit && s.pixel) {
                uint32_t q = i & ~3u;
                double p0[3], p1[3], p2[3], dx[3], dy[3];
                texspace(&co[size_t{q} * 4], p0);
                texspace(&co[size_t{q + 1} * 4], p1);
                texspace(&co[size_t{q + 2} * 4], p2);
                for (int k = 0; k < 3; ++k) {
                    dx[k] = p1[k] - p0[k];
                    dy[k] = p2[k] - p0[k];
                }
                lod = rho(dx, dy);
            } else if (op == 17) {
                lod = c[3];
            } else if (op == 20 || op == 28) {
                double dx[3], dy[3], sz[3] = {double(base_lv.w), double(base_lv.h), double(base_lv.d)};
                for (int k = 0; k < 3; ++k) {
                    dx[k] = grad[size_t{i} * 6 + k] * (norm[k] ? sz[k] : 1.0);
                    dy[k] = grad[size_t{i} * 6 + 3 + k] * (norm[k] ? sz[k] : 1.0);
                }
                lod = rho(dx, dy);
            }
            lod += ibias + m.bias;
            // UNVERIFIED: SAMPLE_LB adds src.W to the bias (mesa sfn_instr_tex.cpp TXB lowering)
            if (op == 18)
                lod += c[3];
            if (op == 19 || op == 27)
                lod = 0;
            // UNVERIFIED: MIN_LOD/MAX_LOD clamp before the magnification test, the order of GL 2.1 3.8.8 eq. 3.20
            lod = std::clamp(lod, double(m.min_lod), double(std::max(m.min_lod, m.max_lod)));
            bool mag = lod <= 0;
            bool linear = (mag ? m.mag : m.min) == 1;
            if (cube && linear && s.cube_wrap)
                err("linear cube filtering across faces (TA_CNTL_AUX DISABLE_CUBE_WRAP clear) is not modelled");
            uint32_t lv0 = t.base_level, lv1 = t.base_level;
            double mipw = 0;
            if (m.mip == 1 && !mag) {
                lv0 = t.base_level + uint32_t(std::floor(lod + 0.5));
                lv1 = lv0;
            } else if (m.mip == 2 && !mag) {
                lv0 = t.base_level + uint32_t(std::floor(lod));
                lv1 = lv0 + 1;
                mipw = q8(lod - std::floor(lod));
            }
            lv0 = std::min(lv0, std::max(t.last_level, t.base_level));
            lv1 = std::min(lv1, std::max(t.last_level, t.base_level));
            Sample sm;
            sm.samp_id = samp_id;
            sm.compare = op >= 24;
            sm.ref = c[3];
            if (sm.compare && cube)
                fatal("cube SAMPLE_C is not modeled");
            double acc[4] = {};
            bool int_raw = false;
            uint32_t raw[4] = {};
            for (int pass = 0; pass < (lv1 != lv0 ? 2 : 1); ++pass) {
                uint32_t lvn = pass ? lv1 : lv0;
                double wgt = lv1 != lv0 ? (pass ? mipw : 1 - mipw) : 1;
                Level lv = level(t, f, lvn);
                double tc[3];
                double u = c[0], v = c[1];
                if (cube) {
                    u -= 1.0;
                    v -= 1.0;
                }
                double in[3] = {u, v, c[2]};
                double sz[3] = {double(lv.w), double(lv.h), double(lv.d)};
                double bsz[3] = {double(base_lv.w), double(base_lv.h), double(base_lv.d)};
                for (int k = 0; k < 3; ++k) {
                    bool spatial = k < dims || (cube && k < 2);
                    if (!spatial)
                        tc[k] = 0;
                    else if (norm[k])
                        tc[k] = in[k] * sz[k] + off[k];
                    else
                        tc[k] = (in[k] + off[k]) * sz[k] / bsz[k];
                }
                if (cube) {
                    // UNVERIFIED: face + 8 * cube index (mesa sfn_nir_lower_tex.cpp:268), faces stored 6 per cube
                    int64_t z = std::max<int64_t>(0, int64_t(std::nearbyint(in[2])));
                    tc[2] = double((z >> 3) * 6 + std::min<int64_t>(z & 7, 5));
                } else if (t.dim == 4 || t.dim == 5) {
                    // UNVERIFIED: slice is relative to BASE_ARRAY and clamped to LAST_ARRAY (GL texture view semantics)
                    double sl = std::max(0.0, std::nearbyint(t.dim == 4 ? in[1] : in[2]));
                    tc[2] = std::min(double(t.base_array) + sl, double(t.last_array));
                }
                double o[4];
                uint32_t r2[4] = {};
                bool ir = false;
                sample_level(t, f, m, lv, linear, cube ? 2 : dims, tc, sm, o, ir, r2);
                for (int k = 0; k < 4; ++k)
                    acc[k] += wgt * o[k];
                if (!pass) {
                    int_raw = ir;
                    std::copy(r2, r2 + 4, raw);
                }
            }
            for (int k = 0; k < 4; ++k)
                result[k] = int_raw ? raw[k] : fu(float(acc[k]));
            write(i, result);
        }
    }
};

} // namespace sqi

inline void run(const Stage& s, Lanes& l)
{
    sqi::Machine m(s, l);
    m.run();
}

} // namespace emu::r600
