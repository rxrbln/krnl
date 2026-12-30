// Intel Gen4 / Gen4.5 / Gen5 (Ironlake) EU ISA encoder & shader IR lowering
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"
#include "core/vec.h"
#include "i965_internal.h"
#include <stddef.h>
#include <stdint.h>

namespace fb::i965 {

// --- Gen4 / Gen4.5 / Gen5 EU Hardware Opcodes ---
enum class EuOp : uint8_t {
    kIllegal = 0,
    kMov     = 1,
    kSel     = 2,
    kNot     = 4,
    kAnd     = 5,
    kOr      = 6,
    kXor     = 7,
    kShr     = 8,
    kShl     = 9,
    kAsr     = 12,
    kCmp     = 16,
    kJmpi    = 32,
    kIf      = 34,
    kElse    = 36,
    kEndif   = 37,
    kDo      = 38,
    kWhile   = 39,
    kBreak   = 40,
    kCont    = 41,
    kSend    = 49,
    kAdd     = 64,
    kMul     = 65,
    kFrc     = 67,
    kRndu    = 68,
    kRndd    = 69,
    kRnde    = 70,
    kRndz    = 71,
    kMac     = 72,
    kDp4     = 84,
    kDph     = 85,
    kDp3     = 86,
    kDp2     = 87,
    kLine    = 89,
    kPln     = 90, // Gen4.5 (G4X) & Gen5 (Ironlake)
    kNop     = 126,
};

// --- Register Files & Hardware Types ---
enum class EuFile : uint8_t {
    kArf = 0,
    kGrf = 1,
    kMrf = 2,
    kImm = 3,
};

enum class EuType : uint8_t {
    kUd = 0,
    kD  = 1,
    kUw = 2,
    kW  = 3,
    kUb = 4, // IMM: UV
    kB  = 5, // IMM: VF
    kV  = 6, // IMM packed 4-bit signed vector
    kF  = 7,
};

// --- Execution Size ---
enum class EuExec : uint8_t {
    k1  = 0,
    k2  = 1,
    k4  = 2,
    k8  = 3,
    k16 = 4,
    k32 = 5,
};

// --- Conditional Modifiers ---
enum class EuCond : uint8_t {
    kNone = 0,
    kZ    = 1,
    kEq   = 1,
    kNz   = 2,
    kNeq  = 2,
    kG    = 3,
    kGe   = 4,
    kL    = 5,
    kLe   = 6,
};

// --- Predication ---
enum class EuPred : uint8_t {
    kNone   = 0,
    kNormal = 1,
    kAny4h  = 6,
    kAll4h  = 7,
    kAny8h  = 8,
    kAll8h  = 9,
};

// --- Regioning Strides & Width ---
constexpr uint8_t kVStride0  = 0;
constexpr uint8_t kVStride1  = 1;
constexpr uint8_t kVStride2  = 2;
constexpr uint8_t kVStride4  = 3;
constexpr uint8_t kVStride8  = 4;
constexpr uint8_t kVStride16 = 5;

constexpr uint8_t kWidth1 = 0;
constexpr uint8_t kWidth2 = 1;
constexpr uint8_t kWidth4 = 2;
constexpr uint8_t kWidth8 = 3;

constexpr uint8_t kHStride0 = 0;
constexpr uint8_t kHStride1 = 1;
constexpr uint8_t kHStride2 = 2;
constexpr uint8_t kHStride4 = 3;

// --- Architecture Register Numbers ---
constexpr uint8_t kArfNull = 0x00u;
constexpr uint8_t kArfAddr = 0x10u;
constexpr uint8_t kArfAcc0 = 0x20u;
constexpr uint8_t kArfFlag = 0x30u;
constexpr uint8_t kArfIp   = 0x80u;

// --- Shared Function IDs (Gen4 / Gen4.5 / Gen5) ---
constexpr uint8_t kSfidNull      = 0u;
constexpr uint8_t kSfidMath      = 1u;
constexpr uint8_t kSfidSampler   = 2u;
constexpr uint8_t kSfidDpRead    = 4u;
constexpr uint8_t kSfidDpWrite   = 5u;
constexpr uint8_t kSfidUrb       = 6u;

// --- Math Function IDs (Gen4 / Gen4.5 / Gen5 SFID_MATH) ---
constexpr uint8_t kMathInv     = 1u;
constexpr uint8_t kMathLog     = 2u;
constexpr uint8_t kMathExp     = 3u;
constexpr uint8_t kMathSqrt    = 4u;
constexpr uint8_t kMathRsq     = 5u;
constexpr uint8_t kMathSin     = 6u;
constexpr uint8_t kMathCos     = 7u;
constexpr uint8_t kMathPow     = 10u;
constexpr uint8_t kMathIntDivQ = 12u;
constexpr uint8_t kMathIntDivR = 13u;

// --- URB Message Constants ---
constexpr uint8_t kUrbOpWriteHword   = 0u;
constexpr uint8_t kUrbOpWriteOword   = 1u;
constexpr uint8_t kUrbOpFfSync       = 1u; // Gen5 FF_SYNC (mlen=1, rlen=1)
constexpr uint8_t kUrbSwzNone        = 0u;
constexpr uint8_t kUrbSwzInterleave  = 1u;
constexpr uint8_t kUrbSwzTranspose   = 2u;

// --- Data Port Render Target Write Constants (Gen4 / Gen4.5 / Gen5) ---
constexpr uint8_t kDpWriteRt         = 4u; // BRW_DATAPORT_WRITE_MESSAGE_RENDER_TARGET_WRITE
constexpr uint8_t kRtMsgSimd8Sub01   = 4u; // BRW_DATAPORT_RENDER_TARGET_WRITE_SIMD8_SINGLE_SOURCE_SUBSPAN01
constexpr uint8_t kRtMsgSimd16Single = 0u;

// --- Sampler Message Constants ---
constexpr uint8_t kSampGen4Sample     = 0u;
constexpr uint8_t kSampGen4SampleLod  = 1u;
constexpr uint8_t kSampGen4Ld         = 3u;
constexpr uint8_t kSampGen4RetFloat32 = 0u;

constexpr uint8_t kSampGen5Sample     = 0u;
constexpr uint8_t kSampGen5SampleBias = 1u;
constexpr uint8_t kSampGen5SampleLod  = 2u;
constexpr uint8_t kSampGen5SampleCmp  = 3u;
constexpr uint8_t kSampGen5Ld         = 7u;
constexpr uint8_t kSampSimd4x2        = 0u;
constexpr uint8_t kSampSimd8          = 1u;
constexpr uint8_t kSampSimd16         = 2u;

// --- 128-bit Native EU Instruction ---
struct EuInst {
    uint32_t dw[4] = {0, 0, 0, 0};

    void set_bits(uint32_t hi, uint32_t lo, uint32_t val) {
        const uint32_t w = hi >> 5;
        const uint32_t shift = lo & 31u;
        const uint32_t bits = hi - lo + 1u;
        const uint32_t mask = (bits >= 32u) ? 0xFFFFFFFFu : ((1u << bits) - 1u);
        dw[w] = (dw[w] & ~(mask << shift)) | ((val & mask) << shift);
    }

    uint32_t get_bits(uint32_t hi, uint32_t lo) const {
        const uint32_t w = hi >> 5;
        const uint32_t shift = lo & 31u;
        const uint32_t bits = hi - lo + 1u;
        const uint32_t mask = (bits >= 32u) ? 0xFFFFFFFFu : ((1u << bits) - 1u);
        return (dw[w] >> shift) & mask;
    }
};
static_assert(sizeof(EuInst) == 16);

// --- EU Register Operand ---
struct EuReg {
    EuFile file = EuFile::kGrf;
    EuType type = EuType::kF;
    uint8_t nr = 0;
    uint8_t subreg = 0; // byte offset in Align1 (0..31), or 16-byte half (0 or 16) in Align16
    uint8_t vstride = kVStride8;
    uint8_t width = kWidth8;
    uint8_t hstride = kHStride1;
    uint8_t swz = 0xE4u; // Align16 XYZW = (0 | 1<<2 | 2<<4 | 3<<6)
    uint8_t writemask = 0xFu;
    bool negate = false;
    bool abs = false;
    uint32_t imm = 0;

    static EuReg grf(uint8_t r, uint8_t sub_bytes = 0, EuType t = EuType::kF) {
        EuReg reg;
        reg.file = EuFile::kGrf;
        reg.type = t;
        reg.nr = r;
        reg.subreg = sub_bytes;
        return reg;
    }
    static EuReg mrf(uint8_t m, uint8_t sub_bytes = 0, EuType t = EuType::kF) {
        EuReg reg;
        reg.file = EuFile::kMrf;
        reg.type = t;
        reg.nr = m;
        reg.subreg = sub_bytes;
        return reg;
    }
    static EuReg arf(uint8_t r, uint8_t sub_bytes = 0, EuType t = EuType::kF) {
        EuReg reg;
        reg.file = EuFile::kArf;
        reg.type = t;
        reg.nr = r;
        reg.subreg = sub_bytes;
        return reg;
    }
    static EuReg null_reg(EuType t = EuType::kF) {
        EuReg r = arf(kArfNull, 0, t);
        r.vstride = kVStride0;
        r.width = kWidth1;
        r.hstride = kHStride0;
        return r;
    }
    static EuReg acc0(EuType t = EuType::kF) { return arf(kArfAcc0, 0, t); }
    static EuReg flag(uint8_t sub = 0) {
        EuReg r = arf(kArfFlag, static_cast<uint8_t>(sub * 2u), EuType::kUw);
        r.vstride = kVStride0;
        r.width = kWidth1;
        r.hstride = kHStride0;
        return r;
    }
    static EuReg ip() {
        EuReg r = arf(kArfIp, 0, EuType::kUd);
        r.vstride = kVStride0;
        r.width = kWidth1;
        r.hstride = kHStride0;
        return r;
    }
    static EuReg imm_u(uint32_t u) {
        EuReg r;
        r.file = EuFile::kImm;
        r.type = EuType::kUd;
        r.imm = u;
        return r;
    }
    static EuReg imm_d(int32_t d) {
        EuReg r;
        r.file = EuFile::kImm;
        r.type = EuType::kD;
        r.imm = static_cast<uint32_t>(d);
        return r;
    }
    static EuReg imm_uw(uint16_t w) {
        EuReg r;
        r.file = EuFile::kImm;
        r.type = EuType::kUw;
        r.imm = static_cast<uint32_t>(w) | (static_cast<uint32_t>(w) << 16);
        return r;
    }
    static EuReg imm_v(uint32_t packed_v) {
        EuReg r;
        r.file = EuFile::kImm;
        r.type = EuType::kV;
        r.imm = packed_v;
        return r;
    }
    static EuReg imm_f(float f) {
        EuReg r;
        r.file = EuFile::kImm;
        r.type = EuType::kF;
        __builtin_memcpy(&r.imm, &f, 4);
        return r;
    }

    EuReg as_vec1() const {
        EuReg r = *this;
        r.vstride = kVStride0;
        r.width = kWidth1;
        r.hstride = kHStride0;
        return r;
    }
    EuReg as_vec2() const {
        EuReg r = *this;
        r.vstride = kVStride2;
        r.width = kWidth2;
        r.hstride = kHStride1;
        return r;
    }
    EuReg as_vec4() const {
        EuReg r = *this;
        r.vstride = kVStride4;
        r.width = kWidth4;
        r.hstride = kHStride1;
        return r;
    }
    EuReg as_vec8() const {
        EuReg r = *this;
        r.vstride = kVStride8;
        r.width = kWidth8;
        r.hstride = kHStride1;
        return r;
    }
    EuReg with_region(uint8_t vs, uint8_t w, uint8_t hs) const {
        EuReg r = *this;
        r.vstride = vs;
        r.width = w;
        r.hstride = hs;
        return r;
    }
    EuReg with_swz(uint8_t s) const {
        EuReg r = *this;
        r.swz = s;
        return r;
    }
    EuReg with_mask(uint8_t m) const {
        EuReg r = *this;
        r.writemask = m & 0xFu;
        return r;
    }
    EuReg with_type(EuType t) const {
        EuReg r = *this;
        r.type = t;
        return r;
    }
    EuReg neg() const {
        EuReg r = *this;
        r.negate = !r.negate;
        return r;
    }
    EuReg do_abs() const {
        EuReg r = *this;
        r.abs = true;
        r.negate = false;
        return r;
    }
    EuReg sub(uint8_t elem_idx) const {
        EuReg r = *this;
        const uint8_t sz = (type == EuType::kUw || type == EuType::kW) ? 2u :
                           (type == EuType::kUb || type == EuType::kB) ? 1u : 4u;
        const uint32_t off = static_cast<uint32_t>(subreg) + static_cast<uint32_t>(elem_idx) * sz;
        r.nr = static_cast<uint8_t>(r.nr + (off >> 5));
        r.subreg = static_cast<uint8_t>(off & 31u);
        return r;
    }
};

// --- Gen4 / Gen4.5 / Gen5 EU Instruction Builder ---
struct EuBuilder {
    I965Gen gen = I965Gen::kGen4;
    gpu::Vec<EuInst> code;
    bool align16 = false;
    bool no_mask = false;
    bool saturate = false;
    EuExec exec = EuExec::k8;
    EuPred pred = EuPred::kNone;
    bool pred_inv = false;
    uint8_t flag_subreg = 0;
    EuCond cond = EuCond::kNone;
    bool failed = false;

    explicit EuBuilder(I965Gen g) : gen(g) {}

    uint32_t size() const { return static_cast<uint32_t>(code.size()); }
    uint32_t jump_scale() const { return (gen == I965Gen::kGen5) ? 2u : 1u; }

    EuInst* emit_raw(EuOp op);
    void encode_dst(EuInst& ins, const EuReg& d) const;
    void encode_src0(EuInst& ins, const EuReg& s) const;
    void encode_src1(EuInst& ins, const EuReg& s) const;
    void encode_send_desc(EuInst& ins, uint8_t sfid, uint8_t base_mrf,
                          uint8_t mlen, uint8_t rlen, uint32_t func_ctrl,
                          bool header_present, bool eot) const;

    // 1-source & 2-source ALU
    void emit_alu1(EuOp op, const EuReg& dst, const EuReg& s0);
    void emit_alu2(EuOp op, const EuReg& dst, const EuReg& s0, const EuReg& s1);

    void mov(const EuReg& dst, const EuReg& s0) { emit_alu1(EuOp::kMov, dst, s0); }
    void add(const EuReg& dst, const EuReg& s0, const EuReg& s1) { emit_alu2(EuOp::kAdd, dst, s0, s1); }
    void mul(const EuReg& dst, const EuReg& s0, const EuReg& s1) { emit_alu2(EuOp::kMul, dst, s0, s1); }
    void mac(const EuReg& dst, const EuReg& s0, const EuReg& s1) { emit_alu2(EuOp::kMac, dst, s0, s1); }
    // Gen4/4.5/5 have no 3-source MAD opcode: lower as MUL tmp, s0, s1; ADD dst, tmp, s2.
    void mad(const EuReg& dst, const EuReg& s0, const EuReg& s1, const EuReg& s2, const EuReg& tmp);
    void dp4(const EuReg& dst, const EuReg& s0, const EuReg& s1) { emit_alu2(EuOp::kDp4, dst, s0, s1); }
    void dph(const EuReg& dst, const EuReg& s0, const EuReg& s1) { emit_alu2(EuOp::kDph, dst, s0, s1); }
    void dp3(const EuReg& dst, const EuReg& s0, const EuReg& s1) { emit_alu2(EuOp::kDp3, dst, s0, s1); }
    void dp2(const EuReg& dst, const EuReg& s0, const EuReg& s1) { emit_alu2(EuOp::kDp2, dst, s0, s1); }
    void sel(const EuReg& dst, const EuReg& s0, const EuReg& s1, EuCond c = EuCond::kNone);
    void cmp(const EuReg& dst, EuCond c, const EuReg& s0, const EuReg& s1);
    void frc(const EuReg& dst, const EuReg& s0)  { emit_alu1(EuOp::kFrc, dst, s0); }
    void rndu(const EuReg& dst, const EuReg& s0) { emit_alu1(EuOp::kRndu, dst, s0); }
    void rndd(const EuReg& dst, const EuReg& s0) { emit_alu1(EuOp::kRndd, dst, s0); }
    void rnde(const EuReg& dst, const EuReg& s0) { emit_alu1(EuOp::kRnde, dst, s0); }
    void rndz(const EuReg& dst, const EuReg& s0) { emit_alu1(EuOp::kRndz, dst, s0); }
    void not_op(const EuReg& dst, const EuReg& s0) { emit_alu1(EuOp::kNot, dst, s0); }
    void and_op(const EuReg& dst, const EuReg& s0, const EuReg& s1) { emit_alu2(EuOp::kAnd, dst, s0, s1); }
    void or_op(const EuReg& dst, const EuReg& s0, const EuReg& s1)  { emit_alu2(EuOp::kOr, dst, s0, s1); }
    void xor_op(const EuReg& dst, const EuReg& s0, const EuReg& s1) { emit_alu2(EuOp::kXor, dst, s0, s1); }
    void shl(const EuReg& dst, const EuReg& s0, const EuReg& s1)    { emit_alu2(EuOp::kShl, dst, s0, s1); }
    void shr(const EuReg& dst, const EuReg& s0, const EuReg& s1)    { emit_alu2(EuOp::kShr, dst, s0, s1); }
    void asr(const EuReg& dst, const EuReg& s0, const EuReg& s1)    { emit_alu2(EuOp::kAsr, dst, s0, s1); }
    void line(const EuReg& dst, const EuReg& coeff, const EuReg& delta) { emit_alu2(EuOp::kLine, dst, coeff, delta); }
    void pln(const EuReg& dst, const EuReg& coeff, const EuReg& delta_xy);
    void nop();

    // Control flow (returns instruction index for patching)
    uint32_t emit_if(EuExec sz);
    uint32_t emit_else(EuExec sz);
    uint32_t emit_endif(EuExec sz, uint32_t pop_count = 1u);
    uint32_t emit_do();
    uint32_t emit_while(EuExec sz, int32_t inst_delta);
    uint32_t emit_break(EuExec sz);
    uint32_t emit_cont(EuExec sz);
    void emit_jmpi(const EuReg& offset);
    void patch_jump(uint32_t idx, int32_t inst_delta);

    // Shared function SEND messages
    void send_math(const EuReg& dst, uint8_t math_fn, uint8_t base_mrf,
                   const EuReg& src0, bool scalar = false, bool low_prec = false);
    void send_urb_write(const EuReg& dst, uint8_t base_mrf, const EuReg& header_src,
                        uint8_t mlen, uint8_t rlen, uint8_t urb_offset, uint8_t swizzle,
                        bool allocate, bool used, bool complete, bool eot);
    void send_ff_sync(const EuReg& dst, uint8_t base_mrf, const EuReg& header_src,
                      bool allocate, uint8_t rlen, bool eot);
    void send_fb_write(uint8_t base_mrf, const EuReg& header_src, uint8_t bti,
                       uint8_t mlen, bool last_rt, bool eot);
    void send_sampler(const EuReg& dst, uint8_t base_mrf, const EuReg& header_src,
                      uint8_t bti, uint8_t sampler_idx, uint8_t msg_type,
                      uint8_t mlen, uint8_t rlen, uint8_t simd_mode = kSampSimd8);
};

// --- VUE Map & Compiled Shader Artifacts ---
constexpr uint32_t kMaxVueSlots   = 18u; // 0:PSIZ, 1:NDC, 2:POS, 3..17: up to 15 varyings
constexpr uint32_t kMaxVsInputs   = 16u;
constexpr uint32_t kMaxFsVaryings = 15u;
constexpr uint32_t kMaxCurbeVec4s = 32u;

struct VueSlot {
    gpu::shader::Sem sem = gpu::shader::Sem::kGeneric;
    uint8_t index = 0;
    gpu::shader::Interp interp = gpu::shader::Interp::kSmooth;
};

struct VueMap {
    uint32_t num_slots = 3u; // Minimum: 0=PSIZ, 1=NDC, 2=POS
    VueSlot slots[kMaxVueSlots]{};

    int find(gpu::shader::Sem sem, uint8_t idx) const {
        for (uint32_t i = 3u; i < num_slots; ++i) {
            if (slots[i].sem == sem && slots[i].index == idx) return static_cast<int>(i);
        }
        return -1;
    }
};

struct CompiledVs {
    gpu::Vec<EuInst> code;
    VueMap vue;
    uint32_t total_grf = 16u;
    uint32_t curbe_vec4s = 0u;
    uint32_t curbe_grfs = 0u;
    uint32_t num_inputs = 0u;
    uint8_t input_locs[kMaxVsInputs]{};
    uint32_t urb_entry_rows = 2u; // 512-bit (64B) rows per VUE
    bool writes_psiz = false;
};

struct CompiledFs {
    gpu::Vec<EuInst> code;
    uint32_t total_grf = 16u;
    uint32_t curbe_vec4s = 0u;
    uint32_t curbe_grfs = 0u;
    uint32_t num_varyings = 0u;
    VueSlot varyings[kMaxFsVaryings]{};
    uint32_t sampler_mask = 0u;
    uint32_t color_outputs = 0u;
    bool color0_all = false;
    bool uses_kill = false;
    bool writes_depth = false;
    bool uses_frag_coord = false;
    bool uses_front_face = false;
    uint32_t setup_urb_read_len = 2u; // in 256-bit (GRF) units
};

enum class SfPrimKind : uint8_t {
    kTri   = 0,
    kLine  = 1,
    kPoint = 2,
};

struct SfKey {
    I965Gen gen = I965Gen::kGen4;
    SfPrimKind prim = SfPrimKind::kTri;
    uint32_t num_vue_slots = 3u; // includes PSIZ(0), NDC(1), POS(2), varyings(3..)
    bool front_ccw = true;
    uint8_t interp_modes[kMaxVueSlots]{}; // static_cast<uint8_t>(gpu::shader::Interp)
};

struct CompiledSf {
    gpu::Vec<EuInst> code;
    uint32_t total_grf = 16u;
    uint32_t urb_read_offset = 1u; // in 256-bit units (skip PSIZ+NDC? No, read from POS slot 2 = offset 1!)
    uint32_t urb_read_len = 1u;    // in 256-bit units per vertex
    uint32_t urb_entry_rows = 2u;  // in 512-bit (64B) rows for SF PUE
};

struct CompiledClip {
    gpu::Vec<EuInst> code;
    uint32_t total_grf = 16u;
    uint32_t urb_read_len = 2u;
};

bool compile_vs(I965Gen gen, const gpu::shader::Module& ir, CompiledVs& out, const char** err = nullptr);
bool compile_fs(I965Gen gen, const gpu::shader::Module& ir, const VueMap* vs_vue, CompiledFs& out, const char** err = nullptr);
bool compile_sf(const SfKey& key, CompiledSf& out);
bool compile_clip(I965Gen gen, uint32_t num_vue_slots, CompiledClip& out);

} // namespace fb::i965
