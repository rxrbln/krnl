// Shader assembler of AMD R600/R700 (TeraScale 1): CF program, VLIW5 ALU groups with legal read ports, TEX and VTX
// clauses
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/vec.h"
#include <stdint.h>


// Microcode formats after the R600 ISA (rev 0.37) chapter 8 and the R700-Family ISA chapter 10; read port rules after
// R600 ISA 4.7.9, unit assignment after 4.4. Instructions come in program order, the assembler packs them into groups.
namespace fb::r600::isa {

enum class Chip : uint8_t { kR600, kR700 };

// ALU source selects (ALU_DWORD0 SRC*_SEL)
constexpr uint16_t kSrc0 = 248, kSrc1 = 249, kSrc1Int = 250, kSrcM1Int = 251, kSrcHalf = 252, kSrcLiteral = 253,
                   kSrcPv = 254, kSrcPs = 255, kCfile = 256;
// Constant `index` of buffer `bank` (Src::value bank << 16 | index): the assembler locks its cache line into one of
// the two kcache sets of the ALU clause and selects it from 128-191 (R600 ISA 4.6.4, 4.7.1)
constexpr uint16_t kKcache = 512;
constexpr uint32_t kGprs = 128, kKcacheBanks = 16, kKcacheConsts = 4096; // KCACHE_ADDR: 256 lines of 16

// OP2 instructions (ALU_DWORD1_OP2 ALU_INST)
enum : uint16_t {
    kAdd = 0, kMul = 1, kMulIeee = 2, kMax = 3, kMin = 4, kSetE = 8, kSetGt = 9, kSetGe = 10, kSetNe = 11,
    kFract = 16, kTrunc = 17, kCeil = 18, kRndne = 19, kFloor = 20, kMova = 21, kMovaFloor = 22, kMovaInt = 24,
    kMov = 25, kNop = 26, kPredSetE = 32, kPredSetGt = 33, kPredSetGe = 34, kPredSetNe = 35, kKillE = 44,
    kKillGt = 45, kKillGe = 46, kKillNe = 47, kAndInt = 48, kOrInt = 49, kXorInt = 50, kNotInt = 51, kAddInt = 52,
    kSubInt = 53, kMaxInt = 54, kMinInt = 55, kMaxUint = 56, kMinUint = 57, kSetEInt = 58, kSetGtInt = 59,
    kSetGeInt = 60, kSetNeInt = 61, kSetGtUint = 62, kSetGeUint = 63, kDot4 = 80, kDot4Ieee = 81, kCube = 82,
    kMax4 = 83, kMovaGprInt = 96, kExpIeee = 97, kLogClamped = 98, kLogIeee = 99, kRecipClamped = 100,
    kRecipFf = 101, kRecipIeee = 102, kRecipSqrtClamped = 103, kRecipSqrtFf = 104, kRecipSqrtIeee = 105,
    kSqrtIeee = 106, kFltToInt = 107, kIntToFlt = 108, kUintToFlt = 109, kSin = 110, kCos = 111, kAshrInt = 112,
    kLshrInt = 113, kLshlInt = 114, kMulloInt = 115, kMulhiInt = 116, kMulloUint = 117, kMulhiUint = 118,
    kRecipInt = 119, kRecipUint = 120, kFltToUint = 121,
    kMaxDx10 = 5, kMinDx10 = 6, kSetEDx10 = 12, kSetGtDx10 = 13, kSetGeDx10 = 14, kSetNeDx10 = 15,
    kPredSetGtUint = 30, kPredSetGeUint = 31, kKillGtUint = 64, kKillGeUint = 65, kPredSetEInt = 66,
    kPredSetGtInt = 67, kPredSetGeInt = 68, kPredSetNeInt = 69, kKillEInt = 70, kKillGtInt = 71, kKillGeInt = 72,
    kKillNeInt = 73,
};
// OP3 instructions (ALU_DWORD1_OP3 ALU_INST)
enum : uint16_t {
    kMulLit = 12, kMulLitM2 = 13, kMulLitM4 = 14, kMulLitD2 = 15, kMulAdd = 16, kMulAddM2 = 17, kMulAddM4 = 18,
    kMulAddD2 = 19, kMulAddIeee = 20, kCndE = 24, kCndGt = 25, kCndGe = 26, kCndEInt = 28, kCndGtInt = 29,
    kCndGeInt = 30,
};
// CF instructions (CF_DWORD1 and CF_ALLOC_EXPORT_DWORD1 CF_INST; CF_ALU_DWORD1 CF_INST)
// EMIT_VERTEX 21, EMIT_CUT_VERTEX 22, CUT_VERTEX 23 as in the R700 ISA and the R600 ISA's opcode table (its pages
// for the three give 18-20, which are CALL, CALL_FS and RETURN)
enum : uint32_t { kCfNop = 0, kCfTex = 1, kCfVtx = 2, kCfVtxTc = 3, kCfCallFs = 19, kCfReturn = 20, kCfExport = 39,
                  kCfExportDone = 40, kCfMemStream0 = 32, kCfMemRing = 38, kCfEmitVertex = 21, kCfCutVertex = 23 };
enum : uint32_t { kCfLoopStart = 4, kCfLoopEnd = 5, kCfLoopStartDx10 = 6, kCfLoopStartNoAl = 7, kCfLoopContinue = 8,
                  kCfLoopBreak = 9, kCfJump = 10, kCfPush = 11, kCfElse = 13, kCfPop = 14, kCfCall = 18 };
constexpr uint32_t kCfAlu = 8, kCfAluPushBefore = 9, kCfAluPopAfter = 10, kCfAluPop2After = 11, kCfAluContinue = 13,
                   kCfAluBreak = 14, kCfAluElseAfter = 15;
// TEX instructions (TEX_DWORD0 TEX_INST)
enum : uint8_t { kTexLd = 3, kTexSample = 16, kTexSampleL = 17, kTexSampleLb = 18, kTexSampleLz = 19,
                 kTexSampleG = 20 };
enum : uint8_t { kTexGetResinfo = 4, kTexGetCompLod = 6, kTexGetGradH = 7, kTexGetGradV = 8, kTexSetGradH = 11,
                 kTexSetGradV = 12, kTexSampleC = 24, kTexSampleCL = 25, kTexSampleCLb = 26, kTexSampleCLz = 27,
                 kTexSampleCG = 28 };
enum class Export : uint8_t { kPixel = 0, kPos = 1, kParam = 2 };

struct Src {
    uint16_t sel = kSrc0;
    uint8_t chan = 0;
    bool neg = false, abs = false;
    uint32_t value = 0; // of a literal
    bool rel = false;   // SRC*_REL: GPR plus AR.X, constant plus the AR element of Alu::index_mode
};
inline Src gpr(uint32_t r, uint32_t c) { return {static_cast<uint16_t>(r), static_cast<uint8_t>(c), false, false, 0}; }
inline Src kconst(uint32_t bank, uint32_t index, uint32_t c) {
    return {kKcache, static_cast<uint8_t>(c), false, false, bank << 16 | index};
}
inline Src lit(uint32_t bits) { return {kSrcLiteral, 0, false, false, bits}; }
inline Src litf(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return lit(u);
}
inline Src zero() { return {}; }
inline Src one() { return {kSrc1, 0, false, false, 0}; }
inline Src half() { return {kSrcHalf, 0, false, false, 0}; }
inline Src neg(Src s) { return s.neg = !s.neg, s; }
inline Src absval(Src s) { return s.abs = true, s.neg = false, s; }

struct Alu {
    uint16_t inst = kNop;
    bool op3 = false;
    uint8_t dst = 0, chan = 0;
    bool write = true, clamp = false;
    uint8_t omod = 0; // OP2: 1 *2, 2 *4, 3 /2
    uint8_t nsrc = 0;
    Src src[3];
    bool dst_rel = false;
    uint8_t index_mode = 0; // INDEX_AR_X..W, 4 the loop index
    uint8_t pred_sel = 0;
    bool update_exec = false, update_pred = false;
    uint8_t rel_span = 1; // GPRs from the base on that relative operands may reach
};

// One texture or vertex fetch (128 bits)
struct Fetch {
    uint8_t inst = kTexSample;
    uint8_t resource = 0, sampler = 0;
    uint8_t src = 0, dst = 0;
    uint8_t src_sel[4] = {0, 1, 2, 3};
    uint8_t dst_sel[4] = {0, 1, 2, 3};
    bool normalized[4] = {true, true, true, true}; // TEX COORD_TYPE
    uint8_t lod_bias = 0;                           // TEX LOD_BIAS field as is
    uint8_t format = 0, num_format = 0;             // VTX DATA_FORMAT, NUM_FORMAT_ALL
    bool signed_comp = false;                       // VTX FORMAT_COMP_ALL
    uint16_t offset = 0;                            // VTX bytes into the element
    uint8_t mega = 16;                              // VTX MEGA_FETCH_COUNT + 1
    uint8_t fetch_type = 0;                         // VTX FETCH_TYPE: 0 vertex, 1 instance, 2 no index offset
    bool srf_mode = false;                          // VTX SRF_MODE_ALL: signed normalized without -1 clamp
    bool const_fields = false;                      // VTX USE_CONST_FIELDS: the format of the buffer resource
    bool whole_quad = false;                        // TEX FETCH_WHOLE_QUAD
    int8_t texel_off[3] = {};                       // TEX OFFSET_X/Y/Z, S3.1 half texels
};

inline bool op_trans_only(const Alu& a) {
    if (a.op3) return a.inst >= kMulLit && a.inst <= kMulLitD2;
    switch (a.inst) {
    case kExpIeee: case kLogClamped: case kLogIeee: case kRecipClamped: case kRecipFf: case kRecipIeee:
    case kRecipSqrtClamped: case kRecipSqrtFf: case kRecipSqrtIeee: case kSqrtIeee: case kFltToInt: case kFltToUint:
    case kIntToFlt: case kUintToFlt: case kSin: case kCos: case kAshrInt: case kLshrInt: case kLshlInt:
    case kMulloInt: case kMulhiInt: case kMulloUint: case kMulhiUint: case kRecipInt: case kRecipUint:
        return true; // R600 ISA table 4.6, a superset of the R700's
    default:
        return false;
    }
}
inline bool op_vector_only(const Alu& a) {
    return !a.op3 && (a.inst == kDot4 || a.inst == kDot4Ieee || a.inst == kCube || a.inst == kMax4 ||
                      a.inst == kMova || a.inst == kMovaFloor || a.inst == kMovaInt || a.inst == kMovaGprInt);
}
inline bool op_kill(const Alu& a) {
    return !a.op3 && ((a.inst >= kKillE && a.inst <= kKillNe) || a.inst == kKillGtUint || a.inst == kKillGeUint ||
                      (a.inst >= kKillEInt && a.inst <= kKillNeInt));
}
inline bool op_pred(const Alu& a) {
    return !a.op3 && ((a.inst >= kPredSetGtUint && a.inst <= 43) || (a.inst >= kPredSetEInt && a.inst <= kPredSetNeInt) ||
                      (a.inst >= 74 && a.inst <= 79));
}
inline bool op_mova(const Alu& a) {
    return !a.op3 && (a.inst == kMova || a.inst == kMovaFloor || a.inst == kMovaInt || a.inst == kMovaGprInt);
}
// Uses AR: relative GPR operands always index with AR.X, constants with the INDEX_MODE element
inline bool uses_ar(const Alu& a) {
    if (a.index_mode >= 4) return false;
    for (uint32_t i = 0; i < a.nsrc; ++i)
        if (a.src[i].rel) return true;
    return a.dst_rel;
}
inline bool is_gpr(uint16_t sel) { return sel < kGprs; }
inline bool is_const(uint16_t sel) { return sel >= 128 && sel != kSrcPv && sel != kSrcPs; }
// Constant file and kcache constants share the constant read ports (kcache lines are locked into the constant
// registers, R600 ISA 3.3.1; Mesa r600_asm.c:484 reserves them the same way); the key of a port reservation
inline bool is_cfile(uint16_t sel) { return sel >= kCfile; }
inline uint32_t cfile_key(const Src& s) { return s.sel == kKcache ? 0x10000u + s.value : s.sel; }

// Read port reservations of one instruction group (R600 ISA 4.7.9)
struct Ports {
    int16_t gpr[3][4];
    uint32_t cf_sel[4] = {};
    uint8_t cf_chan[4] = {}, ncf = 0;
    bool pairs = false; // R700 ISA 4.7.5: two pairs Cn.xy / Cn.zw instead of four elements
    Ports() { __builtin_memset(gpr, 0xff, sizeof(gpr)); }
    bool reserve_gpr(uint16_t sel, uint8_t chan, uint32_t cycle) {
        int16_t& r = gpr[cycle][chan];
        if (r < 0) return r = static_cast<int16_t>(sel), true;
        return r == sel;
    }
    bool reserve_cfile(uint32_t sel, uint8_t chan) {
        if (pairs) chan = static_cast<uint8_t>(chan >> 1);
        for (uint32_t i = 0; i < ncf; ++i)
            if (cf_sel[i] == sel && cf_chan[i] == chan) return true;
        if (ncf == (pairs ? 2 : 4)) return false;
        cf_sel[ncf] = sel, cf_chan[ncf++] = chan;
        return true;
    }
};

// Loading cycle of operand i (R600 ISA table 4.3): BANK_SWIZZLE 0-5 of ALU.[X,Y,Z,W], 0-3 of ALU.Trans
constexpr uint8_t kVecCycle[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 2, 0}, {1, 0, 2}, {2, 0, 1}, {2, 1, 0}};
constexpr uint8_t kSclCycle[4][3] = {{2, 1, 0}, {1, 2, 2}, {2, 1, 2}, {2, 2, 1}};

inline bool check_vector(const Alu& a, uint32_t swz, Ports& p) {
    for (uint32_t i = 0; i < a.nsrc; ++i) {
        const Src& s = a.src[i];
        if (is_gpr(s.sel)) {
            if (i == 1 && s.sel == a.src[0].sel && s.chan == a.src[0].chan) continue;
            if (!p.reserve_gpr(s.sel, s.chan, kVecCycle[swz][i])) return false;
        } else if (is_cfile(s.sel) && !p.reserve_cfile(cfile_key(s), s.chan)) {
            return false;
        }
    }
    return true;
}
inline bool check_scalar(const Alu& a, uint32_t swz, Ports& p) {
    uint32_t consts = 0;
    for (uint32_t i = 0; i < a.nsrc; ++i) {
        const Src& s = a.src[i];
        if (!is_const(s.sel)) continue;
        if (consts++ >= 2) return false;
        if (is_cfile(s.sel) && !p.reserve_cfile(cfile_key(s), s.chan)) return false;
    }
    for (uint32_t i = 0; i < a.nsrc; ++i) {
        const Src& s = a.src[i];
        if (!is_gpr(s.sel)) continue;
        const uint32_t c = kSclCycle[swz][i];
        if (c < consts || !p.reserve_gpr(s.sel, s.chan, c)) return false;
    }
    return true;
}

class Program {
public:
    explicit Program(Chip c) : chip_(c) {}

    void alu(const Alu& a) {
        if (cur_ != kAluClause) close(), cur_ = kAluClause;
        ops_.push(a);
        for (uint32_t i = 0; i < a.nsrc; ++i)
            if (is_gpr(a.src[i].sel)) use(a.src[i].sel + (a.src[i].rel ? a.rel_span - 1u : 0u));
            else if (a.src[i].sel == kSrcPv || a.src[i].sel == kSrcPs) error_ = true; // groups are the assembler's
        use(a.dst + (a.dst_rel ? a.rel_span - 1u : 0u));
        if (op_kill(a)) close(); // R600 ISA 4.8.2: a KILL ends its clause
    }
    void op1(uint16_t inst, uint32_t dst, uint32_t chan, Src a, bool clamp = false) {
        Alu x;
        x.inst = inst, x.dst = static_cast<uint8_t>(dst), x.chan = static_cast<uint8_t>(chan), x.clamp = clamp;
        x.nsrc = 1, x.src[0] = a;
        alu(x);
    }
    void op2(uint16_t inst, uint32_t dst, uint32_t chan, Src a, Src b, bool clamp = false, bool write = true) {
        Alu x;
        x.inst = inst, x.dst = static_cast<uint8_t>(dst), x.chan = static_cast<uint8_t>(chan), x.clamp = clamp;
        x.write = write, x.nsrc = 2, x.src[0] = a, x.src[1] = b;
        alu(x);
    }
    void op3(uint16_t inst, uint32_t dst, uint32_t chan, Src a, Src b, Src c, bool clamp = false) {
        Alu x;
        x.inst = inst, x.op3 = true, x.dst = static_cast<uint8_t>(dst), x.chan = static_cast<uint8_t>(chan);
        x.clamp = clamp, x.nsrc = 3, x.src[0] = a, x.src[1] = b, x.src[2] = c;
        alu(x);
    }
    void mov(uint32_t dst, uint32_t chan, Src a, bool clamp = false) { op1(kMov, dst, chan, a, clamp); }
    // a . b over four channels into dst.chan; the vector units' other results are dropped
    void dot4(uint32_t dst, uint32_t chan, const Src a[4], const Src b[4], bool clamp = false) {
        if (cur_ != kAluClause) close(), cur_ = kAluClause;
        dot_.push(static_cast<uint32_t>(ops_.size()));
        for (uint32_t c = 0; c < 4; ++c) {
            Alu x;
            x.inst = kDot4, x.dst = static_cast<uint8_t>(dst), x.chan = static_cast<uint8_t>(c), x.write = c == chan;
            x.clamp = clamp, x.nsrc = 2, x.src[0] = a[c], x.src[1] = b[c];
            ops_.push(x);
            for (const Src& s : x.src)
                if (is_gpr(s.sel)) use(s.sel);
        }
        use(dst);
    }
    void fetch(const Fetch& f, bool vertex) {
        const uint8_t kind = vertex ? kVtxClause : kTexClause;
        // A fetch does not read the result of an earlier one of its clause
        const bool dep = cur_ == kind && (f.src & 0x7fu) < kGprs && bit(fetch_written_, f.src & 0x7fu, 0);
        if (cur_ != kind || fetches_ == (chip_ == Chip::kR700 ? 16u : 8u) || dep) close(), cur_ = kind;
        if (vertex || (f.inst != kTexSetGradH && f.inst != kTexSetGradV)) set_bit(fetch_written_, f.dst & 0x7fu, 0);
        if (!fetches_) fetch_at_ = static_cast<uint32_t>(store_.size());
        ++fetches_;
        uint32_t w[4] = {};
        if (vertex) {
            w[0] = uint32_t{f.resource} << 8 | (f.src & 0x7fu) << 16 | uint32_t{f.src_sel[0] & 3u} << 24 |
                   uint32_t((f.mega ? f.mega : 1) - 1u) << 26 | uint32_t{f.fetch_type & 3u} << 5;
            w[1] = (f.dst & 0x7fu) | uint32_t{f.dst_sel[0]} << 9 | uint32_t{f.dst_sel[1]} << 12 |
                   uint32_t{f.dst_sel[2]} << 15 | uint32_t{f.dst_sel[3]} << 18 | uint32_t{f.format & 0x3fu} << 22 |
                   uint32_t{f.num_format & 3u} << 28 | uint32_t{f.signed_comp} << 30 | uint32_t{f.srf_mode} << 31 |
                   uint32_t{f.const_fields} << 21;
            w[2] = f.offset | 1u << 19; // MEGA_FETCH: each fetch reads its own bytes
        } else {
            w[0] = f.inst | uint32_t{f.whole_quad} << 7 | uint32_t{f.resource} << 8 | (f.src & 0x7fu) << 16;
            w[1] = (f.dst & 0x7fu) | uint32_t{f.dst_sel[0]} << 9 | uint32_t{f.dst_sel[1]} << 12 |
                   uint32_t{f.dst_sel[2]} << 15 | uint32_t{f.dst_sel[3]} << 18 | uint32_t{f.lod_bias & 0x7fu} << 21;
            for (uint32_t c = 0; c < 4; ++c) w[1] |= uint32_t{f.normalized[c]} << (28 + c);
            w[2] = (f.sampler & 0x1fu) << 15 | uint32_t{f.src_sel[0]} << 20 | uint32_t{f.src_sel[1]} << 23 |
                   uint32_t{f.src_sel[2]} << 26 | uint32_t{f.src_sel[3]} << 29;
            for (uint32_t c = 0; c < 3; ++c) w[2] |= (static_cast<uint32_t>(f.texel_off[c]) & 31u) << (5 * c);
        }
        store_.append(w, 4);
        use(f.src), use(f.dst);
    }
    // Exports rw_gpr .. rw_gpr + burst - 1 to array_base on; sel per channel (reg::Sel)
    void exp(Export type, uint32_t base, uint32_t rw_gpr, uint32_t burst = 1, const uint8_t* sel = nullptr,
             bool done = true) {
        close();
        static constexpr uint8_t kXyzw[4] = {0, 1, 2, 3};
        if (!sel) sel = kXyzw;
        Cf c;
        c.w0 = (base & 0x1fffu) | uint32_t(type) << 13 | (rw_gpr & 0x7fu) << 15;
        c.w1 = uint32_t{sel[0]} | uint32_t{sel[1]} << 3 | uint32_t{sel[2]} << 6 | uint32_t{sel[3]} << 9 |
               ((burst - 1u) & 0xfu) << 17 | (done ? kCfExportDone : kCfExport) << 23 | 1u << 31;
        cf_.push(c);
        for (uint32_t i = 0; i < burst; ++i) use(rw_gpr + i);
    }
    // MEM_STREAM0-3 (R600 ISA 3.4.2): components `mask` of rw_gpr to dwords array_base + c of the vertex in stream
    // buffer `buffer`, EXPORT_WRITE, ELEM_SIZE 0, one GPR; ARRAY_SIZE clamps the burst
    void mem_stream(uint32_t buffer, uint32_t array_base, uint32_t array_size, uint32_t rw_gpr, uint32_t mask) {
        close();
        Cf c;
        c.w0 = (array_base & 0x1fffu) | (rw_gpr & 0x7fu) << 15;
        c.w1 = (array_size & 0xfffu) | (mask & 0xfu) << 12 | (kCfMemStream0 + buffer) << 23 | 1u << 31;
        cf_.push(c);
        use(rw_gpr);
    }
    // MEM_STREAM0-3 EXPORT_WRITE_IND, ELEM_SIZE 0: components `mask` of rw_gpr to dword array_base + index_gpr.x + c
    // of stream buffer `buffer`; ARRAY_SIZE 0xfff defers bounds clamping to VGT_STRMOUT_BUFFER_SIZE
    void mem_stream_ind(uint32_t buffer, uint32_t index_gpr, uint32_t rw_gpr, uint32_t mask, uint32_t array_base = 0) {
        close();
        Cf c;
        c.w0 = (array_base & 0x1fffu) | 1u << 13 | (rw_gpr & 0x7fu) << 15 | (index_gpr & 0x7fu) << 23;
        c.w1 = 0xfffu | (mask & 0xfu) << 12 | (kCfMemStream0 + buffer) << 23 | 1u << 31;
        cf_.push(c);
        use(rw_gpr);
        use(index_gpr);
    }
    // MEM_RING EXPORT_WRITE(_IND), ELEM_SIZE 3: the four components of rw_gpr to dword array_base, plus 4 *
    // index_gpr.x when indexed. UNVERIFIED: the index counts four dwords, array_base one (Mesa sfn_fill_bytecode.cpp:220,
    // sfn_shader_gs.cpp:191); the ISA's first_mem = (ARRAY_BASE + index) * (ELEM_SIZE + 1) would scale both
    void mem_ring(uint32_t array_base, uint32_t rw_gpr, int32_t index_gpr = -1) {
        close();
        Cf c;
        const bool ind = index_gpr >= 0;
        c.w0 = (array_base & 0x1fffu) | (ind ? 1u : 0u) << 13 | (rw_gpr & 0x7fu) << 15 |
               (ind ? static_cast<uint32_t>(index_gpr) & 0x7fu : 0u) << 23 | 3u << 30;
        c.w1 = (ind ? 0xfffu : 0u) | 0xfu << 12 | kCfMemRing << 23 | 1u << 31;
        cf_.push(c);
        use(rw_gpr);
        if (ind) use(static_cast<uint32_t>(index_gpr));
    }
    void call_fs() {
        close();
        cf_.push({0, kCfCallFs << 23 | 1u << 31, -1});
    }
    void ret() {
        close();
        cf_.push({0, kCfReturn << 23 | 1u << 31, -1});
    }
    // MOVA_INT of s into AR.X
    void mova(Src s) {
        Alu x;
        x.inst = kMovaInt, x.write = false, x.nsrc = 1, x.src[0] = s;
        alu(x);
    }
    // Reduction (DOT4, DOT4_IEEE, CUBE, MAX4) over the four vector slots: slot c writes dst.c for c in mask
    void reduce4(uint16_t inst, uint32_t dst, uint32_t mask, const Src a[4], const Src b[4], bool clamp = false) {
        if (cur_ != kAluClause) close(), cur_ = kAluClause;
        dot_.push(static_cast<uint32_t>(ops_.size()));
        for (uint32_t c = 0; c < 4; ++c) {
            Alu x;
            x.inst = inst, x.dst = static_cast<uint8_t>(dst), x.chan = static_cast<uint8_t>(c), x.write = mask >> c & 1;
            x.clamp = clamp, x.nsrc = inst == kMax4 ? 1 : 2, x.src[0] = a[c], x.src[1] = b[c];
            ops_.push(x);
            for (uint32_t i = 0; i < x.nsrc; ++i)
                if (is_gpr(x.src[i].sel)) use(x.src[i].sel);
        }
        use(dst);
    }
    // The PRED_SET* p updates the active mask and predicate at the end of its clause, which pushes the stack before
    // (ALU_PUSH_BEFORE) and ends with it
    void pred_push(Alu p) { pred_clause(p, kCfAluPushBefore); }
    // The PRED_SET* p at the end of a clause of CF_ALU kind (ALU_BREAK, ALU_CONTINUE: lanes it fails leave the loop)
    void pred_clause(Alu p, uint32_t kind) {
        p.update_exec = p.update_pred = true, p.write = false;
        alu(p);
        alu_kind_ = kind;
        close();
    }
    // A CF instruction of CF_DWORD[0,1] (COND active, BARRIER); its index for patch()
    uint32_t cf(uint32_t inst, uint32_t addr = 0, uint32_t pop_count = 0) {
        close();
        cf_.push({addr, (pop_count & 7u) | inst << 23 | 1u << 31, -1});
        return static_cast<uint32_t>(cf_.size() - 1);
    }
    // Index of the next CF instruction: the address a jump to the code from here on takes
    uint32_t here() {
        close();
        return static_cast<uint32_t>(cf_.size());
    }
    void patch(uint32_t at, uint32_t addr) { cf_[at].w0 = addr; }

    // The program: CF instructions, then the clauses (ALU at 8, fetches at 16 bytes). False on an error.
    bool finish(bool end_of_program = true) {
        close();
        if (cf_.empty() || error_) return false;
        if (end_of_program) cf_[cf_.size() - 1].w1 |= 1u << 21;
        words_.clear();
        uint32_t at = (static_cast<uint32_t>(cf_.size()) + 1u) & ~1u; // in qwords
        gpu::Vec<uint32_t> start;
        for (uint32_t k = 0; k < clauses_.size(); ++k) {
            if (clauses_[k].kind != kAluClause) at = (at + 1u) & ~1u;
            start.push(at);
            at += clauses_[k].words / 2;
        }
        words_.resize(size_t{at} * 2);
        if (words_.failed() || start.failed() || store_.failed() || cf_.failed() || clauses_.failed() || ops_.failed())
            return false;
        for (uint32_t i = 0; i < cf_.size(); ++i) {
            Cf c = cf_[i];
            if (c.clause >= 0) c.w0 = (c.w0 & ~0x3fffffu) | start[static_cast<uint32_t>(c.clause)]; // ADDR
            words_[i * 2] = c.w0, words_[i * 2 + 1] = c.w1;
        }
        for (uint32_t k = 0; k < clauses_.size(); ++k)
            __builtin_memcpy(&words_[size_t{start[k]} * 2], store_.data() + clauses_[k].at, size_t{clauses_[k].words} * 4);
        return !error_;
    }
    const uint32_t* data() const { return words_.data(); }
    uint32_t size() const { return static_cast<uint32_t>(words_.size()); } // words
    uint32_t gprs() const { return gprs_; }
    uint32_t groups() const { return groups_; }
    bool error() const { return error_; }

private:
    enum : uint8_t { kNone, kAluClause, kTexClause, kVtxClause };
    struct Kcache {
        uint8_t bank = 0, line = 0, lines = 0; // lines 0 KCACHE_NOP, 1 LOCK_1, 2 LOCK_2
    };
    struct Cf {
        uint32_t w0 = 0, w1 = 0;
        int32_t clause = -1;
    };
    struct Clause {
        uint8_t kind = kNone;
        uint32_t at = 0, words = 0; // in store_
    };
    struct Group {
        int32_t slot[5] = {-1, -1, -1, -1, -1};
        uint8_t swz[5] = {};
        uint32_t lit[4] = {};
        uint32_t nlit = 0;
        bool kill = false, pred = false;
        uint32_t written[kGprs * 4 / 32] = {}; // (gpr, chan) bits
        bool mova = false, ar = false;
        uint32_t rel_written[kGprs * 4 / 32] = {}, abs_written[kGprs * 4 / 32] = {}; // by GPR_INDEX, absolute
        Kcache kc[2]; // the clause's kcache sets with the lines of this group
    };
    Group fresh() const {
        Group g;
        g.kc[0] = kc_[0], g.kc[1] = kc_[1];
        return g;
    }
    // Locks the line of kcache constant s in g's sets: a free set, or the line after a set's one line (LOCK_2)
    static bool lock(Group& g, const Src& s) {
        const uint32_t bank = s.value >> 16, line = (s.value & 0xffffu) / 16;
        for (Kcache& k : g.kc)
            if (k.lines && k.bank == bank && line >= k.line && line < k.line + k.lines) return true;
        for (Kcache& k : g.kc)
            if (k.lines == 1 && k.bank == bank && line == k.line + 1u) return k.lines = 2, true;
        for (Kcache& k : g.kc)
            if (!k.lines) return k.bank = static_cast<uint8_t>(bank), k.line = static_cast<uint8_t>(line), k.lines = 1, true;
        return false;
    }
    static uint32_t kcache_sel(const Group& g, const Src& s) {
        const uint32_t bank = s.value >> 16, index = s.value & 0xffffu;
        for (uint32_t i = 0; i < 2; ++i) {
            const Kcache& k = g.kc[i];
            if (k.lines && k.bank == bank && index / 16 >= k.line && index / 16 < k.line + k.lines)
                return 128 + 32 * i + (index - 16u * k.line);
        }
        return kSrc0;
    }

    void use(uint32_t r) {
        if (r >= kGprs) error_ = true;
        else if (r + 1 > gprs_) gprs_ = r + 1;
    }
    static bool bit(const uint32_t* b, uint32_t r, uint32_t c) { return b[(r * 4 + c) / 32] >> ((r * 4 + c) % 32) & 1u; }
    static void set_bit(uint32_t* b, uint32_t r, uint32_t c) { b[(r * 4 + c) / 32] |= 1u << ((r * 4 + c) % 32); }
    static int literal(Group& g, uint32_t v) {
        for (uint32_t i = 0; i < g.nlit; ++i)
            if (g.lit[i] == v) return static_cast<int>(i);
        if (g.nlit == 4) return -1;
        g.lit[g.nlit] = v;
        return static_cast<int>(g.nlit++);
    }
    // Bank swizzles for all instructions of the group, slot by slot
    bool assign(Group& g) const {
        int32_t last = -1;
        for (int32_t s = 4; s >= 0 && last < 0; --s)
            if (g.slot[s] >= 0) last = s;
        // The last instruction of a group without ALU.Trans may go to either unit (ISA 4.4): legal for both
        const bool both = last >= 0 && last < 4 && !op_vector_only(ops_[static_cast<uint32_t>(g.slot[last])]);
        Ports p;
        p.pairs = chip_ == Chip::kR700;
        return search(g, 0, p, both ? last : -1);
    }
    bool search(Group& g, int32_t s, const Ports& p, int32_t both) const {
        while (s < 5 && g.slot[s] < 0) ++s;
        if (s == 5) return true;
        const Alu& a = ops_[static_cast<uint32_t>(g.slot[s])];
        const uint32_t n = s == 4 || s == both ? 4 : 6;
        for (uint32_t swz = 0; swz < n; ++swz) {
            Ports q = p;
            if (s == 4 ? !check_scalar(a, swz, q) : !check_vector(a, swz, q)) continue;
            if (s == both) {
                Ports t = p;
                if (!check_scalar(a, swz, t)) continue;
            }
            g.swz[s] = static_cast<uint8_t>(swz);
            if (search(g, s + 1, q, both)) return true;
        }
        return false;
    }
    static uint32_t span(uint32_t base, bool rel, uint32_t n) {
        n = rel ? n : 1u;
        return base + n > kGprs ? (base < kGprs ? kGprs - base : 0u) : n;
    }
    bool fits(Group& g, uint32_t index) {
        const Alu& a = ops_[index];
        adj_ = kc_full_ = false;
        for (uint32_t i = 0; i < a.nsrc; ++i) {
            const Src& s = a.src[i];
            if (!is_gpr(s.sel)) continue;
            const uint32_t n = span(s.sel, s.rel, a.rel_span);
            for (uint32_t k = 0; k < n; ++k)
                if (bit(g.written, s.sel + k, s.chan)) return false;
            // ISA 4.11: no read of what the group before wrote with the other kind of addressing
            for (uint32_t k = 0; k < n; ++k)
                if (bit(s.rel ? prev_.abs_written : prev_.rel_written, s.sel + k, s.chan)) return adj_ = true, false;
        }
        const uint32_t dn = span(a.dst, a.dst_rel, a.rel_span);
        if (a.write)
            for (uint32_t k = 0; k < dn; ++k)
                if (bit(g.written, a.dst + k, a.chan)) return false;
        if ((op_kill(a) || op_pred(a)) && (g.kill || g.pred)) return false;
        // ISA 4.6.1: no AR index in a group with a MOVA*; the R700 executes one MOVA* per group
        if (op_mova(a) ? g.ar || (g.mova && chip_ == Chip::kR700) : uses_ar(a) && g.mova) return false;
        int32_t slot;
        if (op_trans_only(a)) slot = 4;
        else if (op_vector_only(a) || g.slot[a.chan] < 0) slot = a.chan;
        else slot = 4;
        if (g.slot[slot] >= 0 || (slot == 4 && op_vector_only(a))) return false;
        Group t = g;
        t.slot[slot] = static_cast<int32_t>(index);
        for (uint32_t i = 0; i < a.nsrc; ++i)
            if (a.src[i].sel == kSrcLiteral && literal(t, a.src[i].value) < 0) return false;
        for (uint32_t i = 0; i < a.nsrc; ++i) // AR does not index kcache constants (R600 ISA table 4.2)
            if (a.src[i].sel == kKcache && (a.src[i].rel || !lock(t, a.src[i]))) return kc_full_ = !a.src[i].rel, false;
        if (!assign(t)) return false;
        if (a.write)
            for (uint32_t k = 0; k < dn; ++k) {
                set_bit(t.written, a.dst + k, a.chan);
                set_bit(a.dst_rel ? t.rel_written : t.abs_written, a.dst + k, a.chan);
            }
        t.kill |= op_kill(a), t.pred |= op_pred(a), t.mova |= op_mova(a), t.ar |= uses_ar(a);
        g = t;
        return true;
    }
    static uint32_t group_slots(const Group& g) {
        uint32_t n = (g.nlit + 1) / 2;
        for (int32_t s = 0; s < 5; ++s) n += g.slot[s] >= 0;
        return n;
    }
    void emit(const Group& g) {
        int32_t last = -1;
        for (int32_t s = 0; s < 5; ++s)
            if (g.slot[s] >= 0) last = s;
        for (int32_t s = 0; s <= last; ++s) {
            if (g.slot[s] < 0) continue;
            const Alu& a = ops_[static_cast<uint32_t>(g.slot[s])];
            chunk_mova_ |= op_mova(a);
            encode(a, g, g.swz[s], s == last);
        }
        for (uint32_t i = 0; i < g.nlit; ++i) store_.push(g.lit[i]);
        if (g.nlit & 1) store_.push(0);
        ++groups_;
    }
    // A group of one NOP, between groups that may not follow each other
    void emit_nop(uint32_t& at) {
        if ((static_cast<uint32_t>(store_.size()) - at) / 2 + 1 > 128) return end_alu(at, kCfAlu), void(prev_ = Group{});
        Alu nop;
        nop.write = false;
        encode(nop, Group{}, 0, true);
        ++groups_;
        prev_ = Group{};
    }
    void encode(const Alu& a, const Group& g, uint32_t swz, bool last) {
        {
            uint32_t sel[3], chan[3];
            for (uint32_t i = 0; i < 3; ++i) {
                const Src& x = a.src[i];
                sel[i] = i < a.nsrc ? x.sel : kSrc0, chan[i] = i < a.nsrc ? x.chan : 0;
                if (i < a.nsrc && x.sel == kKcache) sel[i] = kcache_sel(g, x);
                if (i < a.nsrc && x.sel == kSrcLiteral)
                    for (uint32_t k = 0; k < g.nlit; ++k)
                        if (g.lit[k] == x.value) chan[i] = k;
            }
            const bool rel[3] = {i_rel(a, 0), i_rel(a, 1), i_rel(a, 2)};
            const uint32_t w0 = (sel[0] & 0x1ffu) | uint32_t{rel[0]} << 9 | (chan[0] & 3u) << 10 |
                                uint32_t{a.src[0].neg} << 12 | (sel[1] & 0x1ffu) << 13 | uint32_t{rel[1]} << 22 |
                                (chan[1] & 3u) << 23 | uint32_t{a.src[1].neg} << 25 | uint32_t{a.index_mode & 7u} << 26 |
                                uint32_t{a.pred_sel & 3u} << 29 | uint32_t{last} << 31;
            uint32_t w1 = swz << 18 | uint32_t{a.dst & 0x7fu} << 21 | uint32_t{a.dst_rel} << 28 |
                          uint32_t{a.chan & 3u} << 29 | uint32_t{a.clamp} << 31;
            if (a.op3) {
                w1 |= (sel[2] & 0x1ffu) | uint32_t{rel[2]} << 9 | (chan[2] & 3u) << 10 | uint32_t{a.src[2].neg} << 12 |
                      uint32_t{a.inst & 0x1fu} << 13;
            } else {
                w1 |= uint32_t{a.src[0].abs} | uint32_t{a.src[1].abs} << 1 | uint32_t{a.update_exec} << 2 |
                      uint32_t{a.update_pred} << 3 | uint32_t{a.write} << 4;
                // ALU_INST: bits 17:8 with OMOD 7:6 on the R600 (ISA 8 ALU_DWORD1_OP2), 17:7 with OMOD 6:5 on the R700
                if (chip_ == Chip::kR700) w1 |= uint32_t{a.omod & 3u} << 5 | uint32_t{a.inst & 0x7ffu} << 7;
                else w1 |= uint32_t{a.omod & 3u} << 6 | uint32_t{a.inst & 0x3ffu} << 8;
            }
            store_.push(w0), store_.push(w1);
        }
    }
    static bool i_rel(const Alu& a, uint32_t i) { return i < a.nsrc && a.src[i].rel; }
    void close_alu() {
        uint32_t at = static_cast<uint32_t>(store_.size()), dot = 0;
        kc_[0] = kc_[1] = Kcache{};
        Group g = fresh();
        prev_ = Group{}, last_mova_ = -1, chunk_mova_ = false;
        // A new clause after this one; AR is not valid past the end of a clause (ISA 3.3.1): the last MOVA* again
        auto split = [&](bool unlock, bool mova) {
            end_alu(at, kCfAlu);
            if (unlock) kc_[0] = kc_[1] = Kcache{};
            prev_ = Group{};
            if (!mova) return;
            Group m = fresh();
            if (!fits(m, static_cast<uint32_t>(last_mova_))) error_ = true;
            kc_[0] = m.kc[0], kc_[1] = m.kc[1];
            emit(m);
        };
        auto flush = [&] {
            const uint32_t n = group_slots(g);
            if (!n) return;
            const bool mova = g.ar && last_mova_ >= 0;
            if ((static_cast<uint32_t>(store_.size()) - at) / 2 + n + (mova ? 2u : 0u) > 128) { // COUNT has 7 bits
                kc_[0] = g.kc[0], kc_[1] = g.kc[1]; // both clauses lock the lines of g
                split(false, mova);
                g.kc[0] = kc_[0], g.kc[1] = kc_[1];
            }
            kc_[0] = g.kc[0], kc_[1] = g.kc[1];
            emit(g);
            prev_ = g;
            g = fresh();
        };
        const uint32_t nops = static_cast<uint32_t>(ops_.size());
        for (uint32_t i = 0; i < nops; ++i) {
            if (dot < dot_.size() && dot_[dot] == i) { // the four parts of a reduction share one group
                flush();
                for (uint32_t pass = 0; pass < 3; ++pass) {
                    Group t = fresh();
                    bool ok = true, adj = false, full = false;
                    for (uint32_t k = 0; k < 4 && ok; ++k) ok = fits(t, i + k), adj |= adj_, full |= kc_full_;
                    if (ok) {
                        g = t;
                        break;
                    }
                    if (full && pass < 2) split(true, last_mova_ >= 0), g = fresh();
                    else if (adj && pass < 2) emit_nop(at);
                    else error_ = true;
                }
                i += 3, ++dot;
                continue;
            }
            if (!fits(g, i)) {
                flush();
                bool ok = fits(g, i);
                if (!ok && kc_full_) split(true, last_mova_ >= 0), g = fresh(), ok = fits(g, i); // both kcache sets taken
                if (!ok && adj_) emit_nop(at), ok = fits(g, i);
                if (!ok) error_ = true;
            }
            if (op_mova(ops_[i])) last_mova_ = static_cast<int32_t>(i);
        }
        flush();
        end_alu(at, alu_kind_);
        alu_kind_ = kCfAlu;
        ops_.clear(), dot_.clear();
    }
    void end_alu(uint32_t& at, uint32_t kind) {
        const uint32_t words = static_cast<uint32_t>(store_.size()) - at;
        if (!words) return;
        Cf c;
        c.w1 = (words / 2 - 1u) << 18 | kind << 26 | 1u << 31;
        // USES_WATERFALL with MOVA* on the R600 (ISA 3.3.1); bit 25 is ALT_CONST on the R700
        if (chunk_mova_ && chip_ == Chip::kR600) c.w1 |= 1u << 25;
        // KCACHE_BANK0/1, MODE0 in CF_ALU_DWORD0, MODE1 and ADDR0/1 in DWORD1 (ISA 8 CF_ALU_DWORD0/1)
        c.w0 = uint32_t{kc_[0].bank} << 22 | uint32_t{kc_[1].bank} << 26 | uint32_t{kc_[0].lines} << 30;
        c.w1 |= uint32_t{kc_[1].lines} | uint32_t{kc_[0].line} << 2 | uint32_t{kc_[1].line} << 10;
        chunk_mova_ = false;
        c.clause = static_cast<int32_t>(clauses_.size());
        cf_.push(c);
        clauses_.push({kAluClause, at, words});
        at = static_cast<uint32_t>(store_.size());
    }
    void close() {
        if (cur_ == kAluClause) {
            close_alu();
        } else if (cur_ != kNone && fetches_) {
            const uint32_t n = fetches_ - 1u;
            Cf c;
            c.w1 = (n & 7u) << 10 | (cur_ == kTexClause ? kCfTex : kCfVtx) << 23 | 1u << 31;
            if (chip_ == Chip::kR700) c.w1 |= (n >> 3 & 1u) << 19; // COUNT_3
            c.clause = static_cast<int32_t>(clauses_.size());
            cf_.push(c);
            clauses_.push({cur_, fetch_at_, static_cast<uint32_t>(store_.size()) - fetch_at_});
        }
        cur_ = kNone, fetches_ = 0;
        __builtin_memset(fetch_written_, 0, sizeof(fetch_written_));
    }

    Chip chip_;
    uint8_t cur_ = kNone;
    uint32_t fetches_ = 0, fetch_at_ = 0;
    uint32_t gprs_ = 0, groups_ = 0;
    bool error_ = false;
    gpu::Vec<Alu> ops_;
    gpu::Vec<uint32_t> dot_; // first op of each DOT4
    gpu::Vec<uint32_t> store_; // words of all clauses
    gpu::Vec<Cf> cf_;
    gpu::Vec<Clause> clauses_;
    gpu::Vec<uint32_t> words_;
    uint32_t alu_kind_ = kCfAlu;
    Group prev_;
    bool adj_ = false, chunk_mova_ = false, kc_full_ = false;
    Kcache kc_[2]; // sets the current ALU clause locks
    int32_t last_mova_ = -1;
    uint32_t fetch_written_[kGprs * 4 / 32] = {};
};

} // namespace fb::r600::isa
