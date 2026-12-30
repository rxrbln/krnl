// VMware SVGA3D: shader IR as Direct3D 10 shader model 4 token streams (VGPU10)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/vmware-svga/sm4.h"

// Token layouts from VGPU10ShaderTokens.h (VMware's public copy of the D3D10 tokenized program format, "K:" below).
// SM4 registers are typeless 32-bit vec4s like those of the IR, so temps map one to one and no value webs are needed.
namespace fb::svga {
namespace {

namespace S = gpu::shader;
using S::File;
using S::Op;
using S::Sem;
using S::TexTarget;

// K:68-288 opcodes
enum : uint32_t {
    kAdd = 0, kAnd = 1, kBreak = 2, kBreakc = 3, kContinue = 7, kCut = 9, kDerivRtx = 11, kDerivRty = 12, kDiscard = 13, kDiv = 14,
    kDp2 = 15, kDp3 = 16, kDp4 = 17, kElse = 18, kEmit = 19, kEndif = 21, kEndloop = 22, kEq = 24, kExp = 25, kFrc = 26, kFtoi = 27,
    kFtou = 28, kGe = 29, kIadd = 30, kIf = 31, kIeq = 32, kIge = 33, kIlt = 34, kImax = 36, kImin = 37, kImul = 38,
    kIne = 39, kIneg = 40, kIshl = 41, kIshr = 42, kItof = 43, kLd = 45, kLdMs = 46, kLog = 47, kLoop = 48, kLt = 49,
    kMad = 50, kMin = 51, kMax = 52, kMov = 54, kMovc = 55, kMul = 56, kNe = 57, kNot = 59, kOr = 60, kResinfo = 61,
    kRet = 62, kRoundNe = 64, kRoundNi = 65, kRoundPi = 66, kRoundZ = 67, kRsq = 68, kSample = 69, kSampleC = 70,
    kSampleCLz = 71, kSampleL = 72, kSampleD = 73, kSampleB = 74, kSqrt = 75, kSincos = 77, kUdiv = 78, kUlt = 79,
    kUge = 80, kUmax = 83, kUmin = 84, kUshr = 85, kUtof = 86, kXor = 87, kDclResource = 88, kDclConstantBuffer = 89,
    kDclSampler = 90, kDclGsOutputTopology = 92, kDclGsInputPrimitive = 93, kDclMaxOutputVertexCount = 94,
    kDclInput = 95, kDclInputSgv = 96, kDclInputSiv = 97, kDclInputPs = 98, kDclInputPsSgv = 99, kDclInputPsSiv = 100,
    kDclOutput = 101, kDclOutputSgv = 102, kDclOutputSiv = 103, kDclTemps = 104, kDclIndexableTemp = 105, kDclGlobalFlags = 106,
    kDclThreadGroup = 155, kDclUavTyped = 156, kDclUavRaw = 157, kDclTgsmRaw = 159,
    kLdRaw = 165, kStoreRaw = 166,
    kImmAtomicIadd = 180, kImmAtomicAnd = 181, kImmAtomicOr = 182, kImmAtomicXor = 183, kImmAtomicExch = 184,
    kImmAtomicCmpExch = 185, kImmAtomicImax = 186, kImmAtomicImin = 187, kImmAtomicUmax = 188, kImmAtomicUmin = 189,
    kSync = 190,
};
// K:705-760 operand types
enum : uint32_t {
    kOpdTemp = 0, kOpdInput = 1, kOpdOutput = 2, kOpdIndexable = 3, kOpdImm32 = 4, kOpdSampler = 6, kOpdResource = 7,
    kOpdCb = 8, kOpdPrimId = 11, kOpdDepth = 12, kOpdNull = 13, kOpdCoverage = 15,
    kOpdUav = 30, kOpdTgsm = 31, kOpdThreadId = 32, kOpdThreadGroupId = 33, kOpdThreadIdInGroup = 34,
    kOpdThreadIdInGroupFlat = 36,
};
// K:798-822 system value names
enum : uint32_t { kNamePosition = 1, kNameClip = 2, kNameCull = 3, kNameLayer = 4, kNameViewport = 5, kNameVertexId = 6, kNamePrimId = 7, kNameInstanceId = 8,
                  kNameFrontFace = 9, kNameSampleIndex = 10 };
// K:298-307 interpolation, K:310-322 resource dimensions, K:778-790 return types
enum : uint32_t { kInterpConstant = 1, kInterpLinear = 2, kInterpCentroid = 3, kInterpNoPersp = 4, kInterpNoPerspCentroid = 5,
                  kInterpSample = 6, kInterpNoPerspSample = 7 };
enum : uint32_t { kRetUnorm = 1, kRetSint = 3, kRetUint = 4, kRetFloat = 5 };

constexpr uint32_t kSelMask = 0, kSelSwz = 1, kSel1 = 2; // K:663-667
constexpr uint32_t kIdxImm = 0, kIdxImmRel = 3;          // K:770-776

uint32_t f2u(float f) { return __builtin_bit_cast(uint32_t, f); }

// A source as the emitter sees it: an SM4 operand with a swizzle and modifiers
struct Opd {
    uint32_t type = kOpdTemp, reg = 0, reg2 = 0, dim = 1;
    uint8_t swz = S::kSwzId;
    bool neg = false, abs = false;
    bool imm = false, sel1 = false; // sel1: one component, for scalar operands
    uint32_t v[4] = {};
    bool rel = false; // reg2 + r[rel_reg].rel_comp
    uint32_t rel_reg = 0;
    uint8_t rel_comp = 0;
    bool rel0 = false; // 2D: reg + r[rel_reg].rel_comp instead
};
Opd tmp(uint32_t r, uint8_t swz = S::kSwzId) {
    Opd o;
    o.reg = r, o.swz = swz;
    return o;
}
Opd imm4(uint32_t x, uint32_t y, uint32_t z, uint32_t w) {
    Opd o;
    o.imm = true, o.type = kOpdImm32, o.dim = 0;
    o.v[0] = x, o.v[1] = y, o.v[2] = z, o.v[3] = w;
    return o;
}
Opd imm1(uint32_t x) { return imm4(x, x, x, x); }
Opd comp(Opd o, uint8_t c) { // one component, replicated
    if (o.imm) return imm1(o.v[S::swz_comp(o.swz, c)]);
    o.swz = S::swz_rep(S::swz_comp(o.swz, c));
    return o;
}
Opd scal(Opd o, uint8_t c) { // one component for a scalar operand
    o = comp(o, c);
    o.sel1 = true;
    return o;
}

// The source operands of one instruction after the address operands: at most three (mad, movc)
struct Srcs {
    Opd v[3];
    uint32_t n = 0;
    Srcs() = default;
    Srcs(const Opd& a) : v{a}, n(1) {}
    Srcs(const Opd& a, const Opd& b) : v{a, b}, n(2) {}
    Srcs(const Opd& a, const Opd& b, const Opd& c) : v{a, b, c}, n(3) {}
    const Opd* begin() const { return v; }
    const Opd* end() const { return v + n; }
};

struct Dsto {
    uint32_t type = kOpdTemp, reg = 0, reg2 = 0, dim = 1;
    uint8_t mask = S::kMaskAll;
    bool rel = false;
    uint32_t rel_reg = 0;
    uint8_t rel_comp = 0;
};
Dsto dtmp(uint32_t r, uint8_t mask = S::kMaskAll) {
    Dsto d;
    d.reg = r, d.mask = mask;
    return d;
}

uint32_t dimension(TexTarget t) { // K:310-322
    switch (t) {
    case TexTarget::kBuffer: return 1;
    case TexTarget::k1D: case TexTarget::kShadow1D: return 2;
    case TexTarget::k2D: case TexTarget::kShadow2D: case TexTarget::kRect: case TexTarget::kShadowRect: return 3;
    case TexTarget::k2DMS: return 4;
    case TexTarget::k3D: return 5;
    case TexTarget::kCube: case TexTarget::kShadowCube: return 6;
    case TexTarget::k1DArray: case TexTarget::kShadow1DArray: return 7;
    case TexTarget::k2DArray: case TexTarget::kShadow2DArray: return 8;
    case TexTarget::k2DMSArray: return 9;
    default: return 10; // cube arrays
    }
}
uint32_t coords(TexTarget t) {
    switch (t) {
    case TexTarget::k1D: case TexTarget::kShadow1D: case TexTarget::kBuffer: return 1;
    case TexTarget::k3D: case TexTarget::kCube: case TexTarget::kShadowCube: return 3;
    default: return 2;
    }
}
bool arrayed(TexTarget t) {
    return t == TexTarget::k1DArray || t == TexTarget::k2DArray || t == TexTarget::kCubeArray ||
           t == TexTarget::kShadow1DArray || t == TexTarget::kShadow2DArray || t == TexTarget::kShadowCubeArray ||
           t == TexTarget::k2DMSArray;
}
bool shadow(TexTarget t) { return t >= TexTarget::kShadow1D && t <= TexTarget::kShadowCubeArray; }
bool rect(TexTarget t) { return t == TexTarget::kRect || t == TexTarget::kShadowRect; }

struct Emitter {
    const S::Module& m;
    const Sm4Key& key;
    gpu::Vec<uint32_t>& out;
    const char* why = nullptr;
    bool fs = false, gs = false, cs = false;

    gpu::Vec<uint32_t> in_reg, out_reg;   // SM4 register of each IR input and output
    gpu::Vec<uint32_t> in_tmp, out_tmp;   // a temp that stands for it, or ~0
    gpu::Vec<int32_t> arr_of;             // IR temp -> array, -1 none
    uint32_t base = 0, next = 0, high = 0; // temps from base on are the emitter's
    uint32_t pos_out = ~0u, face_reg = ~0u, mask_out = ~0u;
    int32_t color0 = -1, depth_out = -1;
    gpu::Vec<uint32_t> clip_outs;          // IR outputs of clip distances
    gpu::Vec<uint32_t> raw_outs;           // IR outputs copied as written (Sm4Key::so_raw), from register outputs.size()
    uint32_t vregs = 0;                    // input registers in use
    uint32_t stipple_in = ~0u, pos_in = ~0u; // FS: registers of the stipple start and of SV_Position
    uint32_t aa_in = ~0u, aa_tmp = ~0u;      // FS: kSm4AaVar (kSm4AaFlat the next), the coverage in x

    Emitter(const S::Module& mod, const Sm4Key& k, gpu::Vec<uint32_t>& o) : m(mod), key(k), out(o) {}

    bool fail(const char* w) {
        if (!why) why = w;
        return false;
    }
    void put(uint32_t w) {
        if (!out.push(w)) fail("out of memory");
    }
    uint32_t scratch() {
        const uint32_t r = next++;
        if (next > high) high = next;
        return r;
    }

    // Instruction framing: opcode token now, its length when done (K:452-462)
    size_t begin(uint32_t op, uint32_t bits = 0) {
        const size_t at = out.size();
        put(op | bits);
        return at;
    }
    void end(size_t at) {
        if (out.failed() || at >= out.size()) return;
        const size_t n = out.size() - at;
        if (n > 127) return (void)fail("instruction too long");
        out[at] |= static_cast<uint32_t>(n) << 24;
    }

    void index(uint32_t rep, uint32_t v, const Opd* rel) {
        put(v);
        if (rep == kIdxImmRel) operand_rel(rel->rel_reg, rel->rel_comp);
    }
    void operand_rel(uint32_t reg, uint8_t c) { // r[reg].c as a 1-component select
        put(2u | kSel1 << 2 | static_cast<uint32_t>(c) << 4 | kOpdTemp << 12 | 1u << 20);
        put(reg);
    }
    void src(const Opd& o) {
        if (o.imm && o.sel1) return put(1u | kOpdImm32 << 12), put(o.v[S::swz_comp(o.swz, 0)]);
        if (o.imm) {
            put(2u | kOpdImm32 << 12);
            for (uint32_t c = 0; c < 4; ++c) put(o.v[S::swz_comp(o.swz, static_cast<uint8_t>(c))]);
            return;
        }
        const bool ext = o.neg || o.abs;
        const uint32_t rep1 = o.rel ? kIdxImmRel : kIdxImm;
        const uint32_t sel = o.sel1 ? kSel1 << 2 | static_cast<uint32_t>(S::swz_comp(o.swz, 0)) << 4
                                    : kSelSwz << 2 | static_cast<uint32_t>(o.swz) << 4;
        uint32_t t = 2u | sel | o.type << 12 | o.dim << 20 | kIdxImm << 22;
        if (o.dim == 2 && o.rel0) t |= kIdxImmRel << 22;
        else if (o.dim == 2) t |= rep1 << 25;
        else if (o.rel) t |= rep1 << 22;
        put(t | (ext ? 1u << 31 : 0u));
        if (ext) put(1u | (o.abs ? (o.neg ? 3u : 2u) : 1u) << 6); // K:858-873
        if (o.dim == 2 && o.rel0) index(kIdxImmRel, o.reg, &o), put(o.reg2);
        else if (o.dim == 2) put(o.reg), index(rep1, o.reg2, &o);
        else if (o.dim == 1) index(rep1, o.reg, &o);
    }
    void dst(const Dsto& d) {
        if (d.type == kOpdNull) return put(0u | kOpdNull << 12);
        const uint32_t rep1 = d.rel ? kIdxImmRel : kIdxImm;
        const uint32_t ncomp = d.type == kOpdDepth || d.type == kOpdCoverage ? 1u : 2u;
        uint32_t t = ncomp | (ncomp == 2 ? kSelMask << 2 | static_cast<uint32_t>(d.mask) << 4 : 0u) | d.type << 12 | d.dim << 20;
        if (d.dim == 2) t |= rep1 << 25;
        else if (d.rel) t |= rep1 << 22;
        put(t);
        Opd r;
        r.rel_reg = d.rel_reg, r.rel_comp = d.rel_comp;
        if (d.dim == 2) put(d.reg), index(rep1, d.reg2, &r);
        else if (d.dim == 1) index(rep1, d.reg, &r);
    }
    void resource(uint32_t type, uint32_t n, uint8_t swz = S::kSwzId) {
        put((type == kOpdResource || type == kOpdUav || type == kOpdTgsm ? 2u | kSelSwz << 2 | static_cast<uint32_t>(swz) << 4 : 0u) |
            type << 12 | 1u << 20);
        put(n);
    }
    void uav_dst(uint32_t type, uint32_t n, uint8_t mask) {
        put(2u | kSelMask << 2 | static_cast<uint32_t>(mask) << 4 | type << 12 | 1u << 20);
        put(n);
    }
    void uav_decl(uint32_t type, uint32_t n) {
        put(0u | type << 12 | 1u << 20);
        put(n);
    }

    void op(uint32_t code, const Dsto& d, Srcs s, bool sat = false, uint32_t bits = 0) {
        const size_t at = begin(code, bits | (sat ? 1u << 13 : 0u));
        dst(d);
        for (const Opd& o : s) src(o);
        end(at);
    }
    void op2d(uint32_t code, const Dsto& a, const Dsto& b, Srcs s) {
        const size_t at = begin(code);
        dst(a), dst(b);
        for (const Opd& o : s) src(o);
        end(at);
    }
    void ctl(uint32_t code, uint32_t bits = 0) { end(begin(code, bits)); }
    void ctl1(uint32_t code, const Opd& s, bool nz = true) {
        const size_t at = begin(code, nz ? 1u << 18 : 0u);
        src(s);
        end(at);
    }

    // IR operands
    int32_t array_of(uint32_t t) const { return t < arr_of.size() ? arr_of[t] : -1; }
    bool reads_mods(Op o) const {
        const S::OpClass c = S::op_info(o).cls;
        if (c == S::OpClass::kTex) return o != Op::kTxf && o != Op::kTxs;
        return c == S::OpClass::kF || c == S::OpClass::kAny;
    }
    Opd src_of(const S::Src& s, bool mods) {
        Opd o;
        o.swz = s.swizzle;
        o.neg = mods && s.neg, o.abs = mods && s.abs;
        switch (s.file) {
        case File::kTemp: {
            const int32_t a = array_of(s.index);
            if (a < 0 && s.rel == S::kNoRel) return o.reg = s.index, o;
            if (a < 0) return fail("relative index outside an array"), o;
            const S::TempArray& ta = m.arrays[static_cast<uint32_t>(a)];
            o.type = kOpdIndexable, o.dim = 2, o.reg = static_cast<uint32_t>(a), o.reg2 = s.index - ta.first;
            if (s.rel != S::kNoRel) {
                // IR: out of range reads 0; the read is clamped, then selected
                const uint32_t ix = scratch(), v = scratch();
                rel_index(s.rel, s.rel_comp, s.index - ta.first, ta.len, ix);
                Opd raw;
                raw.type = kOpdIndexable, raw.dim = 2, raw.reg = static_cast<uint32_t>(a), raw.reg2 = 0, raw.rel = true,
                raw.rel_reg = ix, raw.rel_comp = 0;
                op(kMov, dtmp(v), {raw});
                op(kMovc, dtmp(v), {tmp(ix, S::swz_rep(1)), tmp(v), imm1(0)});
                Opd r = tmp(v, s.swizzle);
                r.neg = o.neg, r.abs = o.abs;
                return r;
            }
            return o;
        }
        case File::kInput:
            if (s.index >= in_reg.size()) return fail("input index"), o;
            if (in_tmp[s.index] != ~0u) return o.reg = in_tmp[s.index], o;
            o.type = kOpdInput, o.reg = in_reg[s.index];
            if (gs) { // v[vertex][register], the vertex relatively indexed
                o.dim = 2, o.reg = s.buf, o.reg2 = in_reg[s.index];
                if (s.rel != S::kNoRel) o.rel0 = true, o.rel_reg = s.rel, o.rel_comp = s.rel_comp;
                if (s.rel != S::kNoRel && array_of(s.rel) >= 0) fail("array temp as relative index");
            }
            return o;
        case File::kConst: {
            o.type = kOpdCb, o.dim = 2, o.reg = s.buf, o.reg2 = s.index;
            if (s.rel != S::kNoRel) o.rel = true, o.rel_reg = s.rel, o.rel_comp = s.rel_comp;
            if (s.rel != S::kNoRel && array_of(s.rel) >= 0) fail("array temp as relative index");
            return o;
        }
        case File::kImm: {
            if (s.index * 4 + 3 >= m.imm.size()) return fail("immediate index"), o;
            Opd i = imm4(m.imm[s.index * 4], m.imm[s.index * 4 + 1], m.imm[s.index * 4 + 2], m.imm[s.index * 4 + 3]);
            i.swz = s.swizzle;
            // Modifiers of immediates fold into their bits
            for (uint32_t c = 0; c < 4; ++c) {
                uint32_t& v = i.v[c];
                if (o.abs) v &= 0x7fffffffu;
                if (o.neg) v ^= 0x80000000u;
            }
            return i;
        }
        case File::kOutput: return fail("output read"), o;
        default: return fail("operand file"), o;
        }
    }
    // ix.x = clamped index, ix.y = in range
    void rel_index(uint32_t rel, uint8_t c, uint32_t off, uint32_t len, uint32_t ix) {
        if (array_of(rel) >= 0) return (void)fail("array temp as relative index");
        op(kIadd, dtmp(ix, 1), {tmp(rel, S::swz_rep(c)), imm1(off)});
        op(kUlt, dtmp(ix, 2), {tmp(ix, S::swz_rep(0)), imm1(len)});
        op(kUmin, dtmp(ix, 1), {tmp(ix, S::swz_rep(0)), imm1(len - 1)});
    }

    // Destination: where the op writes, and what to do after (relative array stores)
    struct Target {
        Dsto d;
        bool deferred = false; // written to tmp first
        uint32_t tmp = 0, ix = 0;
        Dsto final_;
    };
    Target dst_of(const S::Dst& d) {
        Target t;
        t.d.mask = d.mask;
        switch (d.file) {
        case File::kTemp: {
            const int32_t a = array_of(d.index);
            if (a < 0 && d.rel == S::kNoRel) return t.d.reg = d.index, t;
            if (a < 0) return fail("relative index outside an array"), t;
            const S::TempArray& ta = m.arrays[static_cast<uint32_t>(a)];
            t.d.type = kOpdIndexable, t.d.dim = 2, t.d.reg = static_cast<uint32_t>(a), t.d.reg2 = d.index - ta.first;
            if (d.rel != S::kNoRel) {
                t.deferred = true, t.tmp = scratch(), t.ix = scratch();
                rel_index(d.rel, d.rel_comp, d.index - ta.first, ta.len, t.ix);
                t.final_ = t.d;
                t.final_.reg2 = 0, t.final_.rel = true, t.final_.rel_reg = t.ix, t.final_.rel_comp = 0;
                t.d = dtmp(t.tmp, d.mask);
            }
            return t;
        }
        case File::kOutput:
            if (d.index >= out_reg.size()) return fail("output index"), t;
            if (out_tmp[d.index] != ~0u) return t.d.reg = out_tmp[d.index], t;
            if (static_cast<int32_t>(d.index) == depth_out) return t.d.type = kOpdDepth, t.d.dim = 0, t;
            if (d.index == mask_out) return t.d.type = kOpdCoverage, t.d.dim = 0, t;
            t.d.type = kOpdOutput, t.d.reg = out_reg[d.index];
            return t;
        default: return fail("destination file"), t;
        }
    }
    void finish(const Target& t) {
        if (!t.deferred) return;
        ctl1(kIf, scal(tmp(t.ix), 1));
        op(kMov, t.final_, {tmp(t.tmp)});
        ctl(kEndif);
    }

    bool emit_inst(const S::Inst& in);
    bool emit_tex(const S::Inst& in);
    bool emit_mem(const S::Inst& in);
    void put_position();
    void stipple();
    void coverage();
    void epilogue();
    bool declare();
    bool run(gpu::Vec<Sm4Var>* outputs);
};

uint32_t varying_interp(const S::Io& io, bool flat_color, bool per_sample, bool center) {
    if (io.interp == S::Interp::kFlat || (flat_color && io.sem == Sem::kColor)) return kInterpConstant;
    const bool np = io.interp == S::Interp::kNoPerspective;
    if ((io.sample && !center) || per_sample) return np ? kInterpNoPerspSample : kInterpSample;
    if (io.centroid) return np ? kInterpNoPerspCentroid : kInterpCentroid;
    return np ? kInterpNoPersp : kInterpLinear;
}

bool Emitter::declare() {
    const bool vs = m.stage == S::Stage::kVertex;
    gs = m.stage == S::Stage::kGeometry;
    cs = m.stage == S::Stage::kCompute;
    if (!vs && !gs && !cs && m.stage != S::Stage::kFragment) return fail("only vertex, geometry, fragment and compute shaders");
    if (cs && !key.sm5) return fail("compute shaders need SM5");
    if (cs && !m.outputs.empty()) return fail("compute shader outputs");
    if (cs && !m.images.empty()) return fail("compute images");
    fs = !vs && !gs && !cs;
    if (!in_reg.resize(m.inputs.size()) || !in_tmp.resize(m.inputs.size()) || !out_reg.resize(m.outputs.size()) ||
        !out_tmp.resize(m.outputs.size()) || !arr_of.resize(m.temps))
        return fail("out of memory");
    for (int32_t& a : arr_of) a = -1;
    for (uint32_t a = 0; a < m.arrays.size(); ++a)
        for (uint32_t t = m.arrays[a].first; t < m.arrays[a].first + m.arrays[a].len && t < m.temps; ++t)
            arr_of[t] = static_cast<int32_t>(a);
    for (uint32_t& t : in_tmp) t = ~0u;
    for (uint32_t& t : out_tmp) t = ~0u;
    base = next = high = m.temps;

    // K:452-462 version 4.0, 4.1, or 5.0 (CS), then the length (patched at the end)
    if (cs) put(0u | 5u << 4 | 5u << 16);
    else put((key.sm41 ? 1u : 0u) | 4u << 4 | (vs ? 1u : gs ? 2u : 0u) << 16);
    put(0);
    ctl(kDclGlobalFlags, cs ? (1u << 14) : 0u); // bit 14 = enableRawAndStructuredBuffers
    if (cs) {
        const uint32_t lx = m.local_size[0] ? m.local_size[0] : 1u;
        const uint32_t ly = m.local_size[1] ? m.local_size[1] : 1u;
        const uint32_t lz = m.local_size[2] ? m.local_size[2] : 1u;
        if (lx > 1024 || ly > 1024 || lz > 64 || uint64_t{lx} * ly * lz > 1024) return fail("compute workgroup size");
        const size_t at = begin(kDclThreadGroup);
        put(lx), put(ly), put(lz);
        end(at);
        for (const S::StorageBuf& sb : m.sbufs) {
            if (sb.binding >= kSm5Uavs) return fail("compute UAV unit");
            const size_t ua = begin(kDclUavRaw);
            uav_decl(kOpdUav, sb.binding);
            end(ua);
        }
        if (m.shared_bytes) {
            if (m.shared_bytes > 32768u) return fail("compute shared memory > 32 KiB");
            const size_t tg = begin(kDclTgsmRaw);
            uav_decl(kOpdTgsm, 0);
            put((m.shared_bytes + 3u) & ~3u);
            end(tg);
        }
    }

    for (const S::ConstBuf& c : m.cbufs) {
        if (key.raw_pos && c.binding == kSm4DriverCb && c.vec4s <= kSm4DriverVec4s) continue; // the driver's shaders
        if (c.binding >= kSm4DriverCb || c.vec4s > 4096) return fail("constant buffer slot or size");
        bool dyn = false;
        for (const S::Inst& in : m.code)
            for (const S::Src& s : in.src) dyn |= s.file == File::kConst && s.buf == c.binding && s.rel != S::kNoRel;
        const size_t at = begin(kDclConstantBuffer, dyn ? 1u << 11 : 0u);
        put(2u | kSelSwz << 2 | S::kSwzId << 4 | kOpdCb << 12 | 2u << 20);
        put(c.binding), put(c.vec4s ? c.vec4s : 1);
        end(at);
    }
    {
        const size_t at = begin(kDclConstantBuffer, key.poly_stipple ? 1u << 11 : 0u);
        put(2u | kSelSwz << 2 | S::kSwzId << 4 | kOpdCb << 12 | 2u << 20);
        put(kSm4DriverCb), put(kSm4DriverVec4s);
        end(at);
    }
    for (const S::Sampler& sm : m.samplers) {
        if (sm.unit >= kSm4Units) return fail("sampler unit");
        if (!key.sm41 && (sm.target == TexTarget::kCubeArray || sm.target == TexTarget::kShadowCubeArray))
            return fail("cube arrays need SM4.1");
        const bool faces = (key.cube_faces >> sm.unit & 1) && (sm.target == TexTarget::kCube || sm.target == TexTarget::kCubeArray);
        const uint32_t dim = dimension(faces ? TexTarget::k2DArray : sm.target);
        size_t at = begin(kDclResource, dim << 11);
        resource(kOpdResource, sm.unit);
        const uint32_t rt = sm.ret == S::TexRet::kInt ? kRetSint : sm.ret == S::TexRet::kUint ? kRetUint : kRetFloat;
        put(rt | rt << 4 | rt << 8 | rt << 12);
        end(at);
        if (sm.target == TexTarget::kBuffer || S::is_ms(sm.target)) continue;
        at = begin(kDclSampler, (shadow(sm.target) ? 1u : 0u) << 11);
        resource(kOpdSampler, sm.unit);
        end(at);
    }
    if (fs && key.prim_words) {
        const size_t at = begin(kDclResource, dimension(TexTarget::kBuffer) << 11);
        resource(kOpdResource, kSm4WordsUnit);
        put(kRetUint | kRetUint << 4 | kRetUint << 8 | kRetUint << 12);
        end(at);
    }

    // Inputs
    auto dcl_io = [&](uint32_t code, uint32_t type, uint32_t reg, uint8_t mask, uint32_t bits, uint32_t name, uint32_t verts = 0) {
        const size_t at = begin(code, bits);
        put(2u | kSelMask << 2 | static_cast<uint32_t>(mask) << 4 | type << 12 | (verts ? 2u : 1u) << 20);
        if (verts) put(verts);
        put(reg);
        if (name) put(name);
        end(at);
    };
    uint32_t extra = static_cast<uint32_t>(key.link.size());
    auto linked = [&](Sem s, uint8_t idx) -> uint32_t {
        for (uint32_t r = 0; r < key.link.size(); ++r)
            if (key.link[r].sem == s && key.link[r].index == idx) return r;
        return ~0u;
    };
    if (vs) {
        for (uint32_t i = 0; i < m.inputs.size(); ++i) {
            const S::Io& io = m.inputs[i];
            in_reg[i] = i;
            if (io.sem == Sem::kGeneric) dcl_io(kDclInput, kOpdInput, i, io.mask, 0, 0);
            else if (io.sem == Sem::kVertexId || io.sem == Sem::kInstanceId) {
                dcl_io(kDclInputSgv, kOpdInput, i, 1, 0, io.sem == Sem::kVertexId ? kNameVertexId : kNameInstanceId);
            } else return fail("vertex input");
        }
        vregs = static_cast<uint32_t>(m.inputs.size());
        if (vregs > 16) return fail("more than 16 vertex inputs");
    } else if (gs) {
        // K:93-98 the primitives in and out, the vertex limit (D3D10: 1024 scalars of output)
        static constexpr uint32_t kIn[] = {1, 2, 6, 3, 7};
        const uint32_t topo = m.gs_out == S::GsPrim::kPoints ? 1u : m.gs_out == S::GsPrim::kLines ? 3u : 5u;
        uint32_t scalars = 0;
        for (const S::Io& io : m.outputs) scalars += static_cast<uint32_t>(__builtin_popcount(io.mask));
        if (!m.gs_max_vertices || uint64_t{m.gs_max_vertices} * (scalars ? scalars : 1) > 1024)
            return fail("geometry shader output above 1024 scalars");
        if (m.gs_invocations > 1) return fail("geometry shader instances");
        ctl(kDclGsInputPrimitive, kIn[static_cast<uint32_t>(m.gs_in)] << 11);
        ctl(kDclGsOutputTopology, topo << 11);
        const size_t at = begin(kDclMaxOutputVertexCount);
        put(m.gs_max_vertices);
        end(at);
        const uint32_t nv = S::gs_prim_vertices(m.gs_in);
        for (uint32_t i = 0; i < m.inputs.size(); ++i) {
            const S::Io& io = m.inputs[i];
            if (io.sem == Sem::kPrimitiveId) { // vPrim, read once into a temp
                const size_t a = begin(kDclInput);
                put(0u | kOpdPrimId << 12);
                end(a);
                in_tmp[i] = scratch();
                continue;
            }
            if (S::prim_input(io.sem)) return fail("geometry shader input");
            uint32_t r = linked(io.sem, io.index);
            if (r == ~0u) r = extra++; // not written by the VS: undefined, as in GL
            in_reg[i] = r;
            if (io.sem == Sem::kPosition) dcl_io(kDclInputSiv, kOpdInput, r, 0xf, 0, kNamePosition, nv);
            else dcl_io(kDclInput, kOpdInput, r, 0xf, 0, 0, nv);
        }
        vregs = extra;
        if (vregs > (key.sm41 ? 32u : 16u)) return fail("too many geometry shader inputs");
    } else if (cs) {
        for (uint32_t i = 0; i < m.inputs.size(); ++i) {
            const S::Io& io = m.inputs[i];
            in_tmp[i] = scratch();
            if (io.sem == Sem::kGlobalId || io.sem == Sem::kGroupId || io.sem == Sem::kLocalId) {
                const uint32_t opd = io.sem == Sem::kGlobalId ? kOpdThreadId : io.sem == Sem::kGroupId ? kOpdThreadGroupId : kOpdThreadIdInGroup;
                const size_t at = begin(kDclInput);
                put(2u | kSelMask << 2 | 0x7u << 4 | opd << 12); // 0D system value input .xyz
                end(at);
            } else if (io.sem == Sem::kLocalIndex) {
                const size_t at = begin(kDclInput);
                put(0u | kOpdThreadIdInGroupFlat << 12); // scalar system value input
                end(at);
            } else if (io.sem == Sem::kNumGroups) {
                // Loaded from driver CB kSm4DriverCb[0].xyz in prologue
            } else {
                return fail("compute input");
            }
        }
    } else {
        for (uint32_t i = 0; i < m.inputs.size(); ++i) {
            const S::Io& io = m.inputs[i];
            switch (io.sem) {
            case Sem::kGeneric: case Sem::kColor: case Sem::kTexCoord: case Sem::kFog: case Sem::kPointCoord: {
                uint32_t r = io.sem == Sem::kPointCoord ? linked(kSm4SpriteVar.sem, kSm4SpriteVar.index) : linked(io.sem, io.index);
                if (r == ~0u) r = extra++; // not written by the VS: undefined, as in GL
                in_reg[i] = r;
                const uint32_t interp = io.sem != Sem::kPointCoord ? varying_interp(io, key.flat_color, key.per_sample, key.center)
                                        : key.per_sample                ? kInterpNoPerspSample
                                                                        : kInterpNoPersp;
                dcl_io(kDclInputPs, kOpdInput, r, io.mask, interp << 11, 0);
                const uint32_t back = io.sem == Sem::kColor && key.two_side && !key.all_front ? linked(Sem::kBackColor, io.index) : ~0u;
                if (back != ~0u) {
                    dcl_io(kDclInputPs, kOpdInput, back, io.mask, interp << 11, 0);
                    in_tmp[i] = scratch(); // selected by the face in the prologue
                }
                break;
            }
            case Sem::kFragCoord: {
                const uint32_t r = linked(Sem::kPosition, 0);
                in_reg[i] = pos_in = r != ~0u ? r : extra++;
                dcl_io(kDclInputPsSiv, kOpdInput, in_reg[i], 0xf, (key.per_sample ? kInterpNoPerspSample : kInterpNoPersp) << 11,
                       kNamePosition);
                in_tmp[i] = scratch();
                break;
            }
            case Sem::kFrontFace: case Sem::kPrimitiveId: case Sem::kSampleId:
                if ((io.sem == Sem::kFrontFace && key.all_front) || (io.sem == Sem::kSampleId && key.center)) { // set in the prologue
                    in_tmp[i] = scratch();
                    break;
                }
                if (io.sem == Sem::kSampleId && !key.sm41) return fail("sample index needs SM4.1");
                in_reg[i] = extra++;
                dcl_io(kDclInputPsSgv, kOpdInput, in_reg[i], 1, 0,
                       io.sem == Sem::kFrontFace ? kNameFrontFace : io.sem == Sem::kPrimitiveId ? kNamePrimId : kNameSampleIndex);
                if (io.sem == Sem::kPrimitiveId && key.prim_words) in_tmp[i] = scratch();
                if (io.sem == Sem::kFrontFace) face_reg = in_reg[i];
                break;
            default: return fail("fragment input");
            }
        }
        // Sample shading: SV_SampleIndex runs the FS per sample also without varyings
        bool sid = false;
        for (const S::Io& io : m.inputs) sid |= io.sem == Sem::kSampleId;
        if (key.per_sample && !key.sm41) return fail("sample shading needs SM4.1");
        if (key.per_sample && !sid) dcl_io(kDclInputPsSgv, kOpdInput, extra++, 1, 0, kNameSampleIndex);
        bool need_face = false;
        for (uint32_t i = 0; i < m.inputs.size(); ++i) need_face |= in_tmp[i] != ~0u && m.inputs[i].sem == Sem::kColor;
        if (need_face && face_reg == ~0u) {
            face_reg = extra++;
            dcl_io(kDclInputPsSgv, kOpdInput, face_reg, 1, 0, kNameFrontFace);
        }
        // The stipples read the window position, the line stipple its start from the geometry shader
        if ((key.poly_stipple || key.line_stipple || key.aa) && pos_in == ~0u) {
            const uint32_t r = linked(Sem::kPosition, 0);
            pos_in = r != ~0u ? r : extra++;
            dcl_io(kDclInputPsSiv, kOpdInput, pos_in, 0xf, (key.per_sample ? kInterpNoPerspSample : kInterpNoPersp) << 11,
                   kNamePosition);
        }
        if (key.line_stipple) {
            stipple_in = linked(kSm4StippleVar.sem, kSm4StippleVar.index);
            if (stipple_in == ~0u) return fail("line stipple without its geometry shader");
            dcl_io(kDclInputPs, kOpdInput, stipple_in, 0x7, kInterpConstant << 11, 0);
        }
        if (key.aa) {
            aa_in = linked(kSm4AaVar.sem, kSm4AaVar.index);
            const uint32_t b = linked(kSm4AaFlat.sem, kSm4AaFlat.index);
            if (aa_in == ~0u || b != aa_in + 1) return fail("antialiasing without its geometry shader");
            dcl_io(kDclInputPs, kOpdInput, aa_in, 0xf, kInterpConstant << 11, 0);
            dcl_io(kDclInputPs, kOpdInput, b, 0xf, kInterpConstant << 11, 0);
        }
        vregs = extra;
        if (vregs > 32u) return fail("too many fragment inputs");
    }

    // Outputs
    if (cs) return !why;
    if (!fs) {
        uint32_t clip_n = 0;
        for (uint32_t i = 0; i < m.outputs.size(); ++i) {
            const S::Io& io = m.outputs[i];
            out_reg[i] = i;
            switch (io.sem) {
            case Sem::kPosition:
                pos_out = i, out_tmp[i] = scratch();
                dcl_io(kDclOutputSiv, kOpdOutput, i, 0xf, 0, kNamePosition);
                break;
            case Sem::kClipDist:
                out_tmp[i] = scratch();
                if (!clip_outs.push(i) || clip_n++ >= 2) return fail("clip distances");
                if (key.raw_pos) dcl_io(kDclOutput, kOpdOutput, i, 0xf, 0, 0);
                else dcl_io(kDclOutputSiv, kOpdOutput, i, 0xf, 0, kNameClip);
                break;
            case Sem::kCullDist:
                if (key.so_raw && !key.raw_pos) out_tmp[i] = scratch(); // also copied as written (put_position)
                if (key.raw_pos) dcl_io(kDclOutput, kOpdOutput, i, io.mask, 0, 0);
                else dcl_io(kDclOutputSiv, kOpdOutput, i, io.mask, 0, kNameCull);
                break;
            case Sem::kPointSize: // D3D10 has no point size: the driver's geometry shader takes it
                if (key.raw_pos) dcl_io(kDclOutput, kOpdOutput, i, 1, 0, 0);
                else out_tmp[i] = scratch();
                break;
            case Sem::kLayer: case Sem::kViewport:
                if (!gs) return fail("layer or viewport output outside a geometry shader");
                if (io.sem == Sem::kLayer && key.no_layer) {
                    out_tmp[i] = scratch();
                    break;
                }
                dcl_io(kDclOutputSiv, kOpdOutput, i, 1, 0, io.sem == Sem::kLayer ? kNameLayer : kNameViewport);
                break;
            case Sem::kPrimitiveId:
                if (!gs) return fail("primitive id output outside a geometry shader");
                dcl_io(kDclOutputSgv, kOpdOutput, i, 1, 0, kNamePrimId);
                break;
            case Sem::kGeneric: case Sem::kColor: case Sem::kBackColor: case Sem::kTexCoord: case Sem::kFog:
                dcl_io(kDclOutput, kOpdOutput, i, io.mask, 0, 0);
                break;
            default: return fail("vertex output");
            }
        }
        if (pos_out == ~0u && !gs) return fail("no position");
        for (uint32_t i = 0; key.so_raw && !key.raw_pos && i < m.outputs.size(); ++i) {
            const S::Io& io = m.outputs[i];
            if (io.sem != Sem::kPosition && io.sem != Sem::kClipDist && io.sem != Sem::kCullDist && io.sem != Sem::kPointSize) continue;
            dcl_io(kDclOutput, kOpdOutput, static_cast<uint32_t>(m.outputs.size() + raw_outs.size()),
                   io.sem == Sem::kPosition ? 0xfu : io.mask, 0, 0);
            if (!raw_outs.push(i)) return fail("out of memory");
        }
        if (m.outputs.size() + raw_outs.size() > (key.sm41 || gs ? 32u : 16u)) return fail("too many vertex outputs");
    } else {
        for (uint32_t i = 0; i < m.outputs.size(); ++i) {
            const S::Io& io = m.outputs[i];
            switch (io.sem) {
            case Sem::kColor:
                if (io.index >= 8) return fail("render target index");
                out_reg[i] = io.index;
                if (io.index == 0 && m.color0_all) {
                    color0 = static_cast<int32_t>(i), out_tmp[i] = scratch();
                    for (uint32_t r = 0; r < 8; ++r) dcl_io(kDclOutput, kOpdOutput, r, 0xf, 0, 0);
                } else dcl_io(kDclOutput, kOpdOutput, io.index, 0xf, 0, 0);
                if (key.aa && out_tmp[i] == ~0u) out_tmp[i] = scratch();
                break;
            case Sem::kColor1: out_reg[i] = 1, dcl_io(kDclOutput, kOpdOutput, 1, 0xf, 0, 0); break; // dual source
            case Sem::kDepth: {
                depth_out = static_cast<int32_t>(i);
                const size_t at = begin(kDclOutput);
                put(1u | kOpdDepth << 12);
                end(at);
                break;
            }
            case Sem::kSampleMask: {
                if (!key.sm41) return fail("sample mask needs SM4.1");
                mask_out = i;
                const size_t at = begin(kDclOutput);
                put(1u | kOpdCoverage << 12);
                end(at);
                break;
            }
            default: return fail("fragment output");
            }
        }
    }
    return !why;
}

// Position and clip distances from their temps to the outputs: pipe clip space becomes D3D's, x, y and z scaled and
// moved by multiples of w (y flip, z to [0, w], the driver's viewport), unless a geometry shader follows
void Emitter::put_position() {
    if (pos_out != ~0u) {
        const uint32_t p = out_tmp[pos_out];
        Dsto o;
        o.type = kOpdOutput, o.reg = out_reg[pos_out];
        if (key.raw_pos) o.mask = 0xf, op(kMov, o, {tmp(p)});
        else {
            Opd k;
            k.type = kOpdCb, k.dim = 2, k.reg = kSm4DriverCb, k.reg2 = 0;
            Opd b = k;
            b.reg2 = kSm4RowBias;
            const uint32_t t = scratch();
            op(kMul, dtmp(t, 0x7), {tmp(p, S::swz_rep(3)), b});
            o.mask = 0x7, op(kMad, o, {tmp(p), k, tmp(t)});
            o.mask = 0x8, op(kMov, o, {tmp(p)});
        }
    }
    for (uint32_t k = 0; k < clip_outs.size(); ++k) {
        Dsto oc;
        oc.type = kOpdOutput, oc.reg = out_reg[clip_outs[k]];
        Opd e;
        e.type = kOpdCb, e.dim = 2, e.reg = kSm4DriverCb, e.reg2 = kSm4RowClip + m.outputs[clip_outs[k]].index;
        if (key.raw_pos) op(kMov, oc, {tmp(out_tmp[clip_outs[k]])});
        else op(kAnd, oc, {tmp(out_tmp[clip_outs[k]]), e});
    }
    for (uint32_t k = 0; k < raw_outs.size(); ++k) {
        const S::Io& io = m.outputs[raw_outs[k]];
        if (io.sem == Sem::kCullDist) {
            Dsto c;
            c.type = kOpdOutput, c.reg = out_reg[raw_outs[k]], c.mask = io.mask;
            op(kMov, c, {tmp(out_tmp[raw_outs[k]])});
        }
        Dsto o;
        o.type = kOpdOutput, o.reg = static_cast<uint32_t>(m.outputs.size() + k), o.mask = io.sem == Sem::kPosition ? 0xf : io.mask;
        op(kMov, o, {tmp(out_tmp[raw_outs[k]])});
    }
}

void Emitter::epilogue() {
    if (!fs) {
        if (!gs) put_position();
        next = high;
        return;
    }
    if (key.aa) // GL multiplies the alpha by the coverage (GL 2.1 section 3.12)
        for (uint32_t i = 0; i < m.outputs.size(); ++i) {
            if (m.outputs[i].sem != Sem::kColor) continue;
            op(kMul, dtmp(out_tmp[i], 0x8), {tmp(out_tmp[i]), comp(tmp(aa_tmp), 0)});
            if (static_cast<int32_t>(i) == color0) continue;
            Dsto o;
            o.type = kOpdOutput, o.reg = out_reg[i];
            op(kMov, o, {tmp(out_tmp[i])});
        }
    if (color0 >= 0)
        for (uint32_t r = 0; r < 8; ++r) {
            Dsto o;
            o.type = kOpdOutput, o.reg = r;
            op(kMov, o, {tmp(out_tmp[static_cast<uint32_t>(color0)])});
        }
}

// FS prologue of antialiased lines and points: the coverage of the pixel (line_coverage and point_coverage of the
// software pipe) into aa_tmp.x, fragments without any discarded
void Emitter::coverage() {
    Opd c;
    c.type = kOpdCb, c.dim = 2, c.reg = kSm4DriverCb, c.reg2 = 1;
    Opd pos, a, f;
    pos.type = a.type = f.type = kOpdInput, pos.reg = pos_in, a.reg = aa_in, f.reg = aa_in + 1;
    const uint32_t v = aa_tmp = scratch(), t = scratch(), u = scratch();
    auto neg = [](Opd o) { return o.neg = !o.neg, o; };
    op(kAdd, dtmp(t, 0x3), {pos, neg(a)}); // the pixel centre from the line's start or the point's centre
    if (key.aa & 2) {
        op(kMul, dtmp(t, 0x3), {tmp(t), tmp(t)});
        op(kAdd, dtmp(t, 0x1), {comp(tmp(t), 0), comp(tmp(t), 1)});
        op(kSqrt, dtmp(t, 0x1), {comp(tmp(t), 0)});
        op(kAdd, dtmp(v, 0x1), {comp(f, 0), neg(comp(tmp(t), 0))}, true);
    } else {
        // c along (t.z), d across (t.w); f: length, half width, counter at the start
        op(kMul, dtmp(u, 0x3), {tmp(t), comp(a, 2)});
        op(kMul, dtmp(u, 0xc), {tmp(t, S::swz(0, 0, 1, 0)), comp(a, 3)});
        op(kAdd, dtmp(t, 0x4), {comp(tmp(u), 0), comp(tmp(u), 2)});
        op(kAdd, dtmp(t, 0x8), {comp(tmp(u), 1), neg(comp(tmp(u), 3))});
        // across: min(d + 0.5, h) - max(d - 0.5, -h), at most 1; lo, hi: max(c - 0.5, 0), min(c + 0.5, length)
        op(kAdd, dtmp(u, 0xf), {tmp(t, S::swz(3, 3, 2, 2)), imm4(f2u(0.5f), f2u(-0.5f), f2u(-0.5f), f2u(0.5f))});
        op(kMin, dtmp(u, 0x1), {comp(tmp(u), 0), comp(f, 1)});
        op(kMax, dtmp(u, 0x2), {comp(tmp(u), 1), neg(comp(f, 1))});
        op(kAdd, dtmp(v, 0x1), {comp(tmp(u), 0), neg(comp(tmp(u), 1))});
        op(kMax, dtmp(u, 0x4), {comp(tmp(u), 2), imm1(0)});
        op(kMin, dtmp(u, 0x8), {comp(tmp(u), 3), comp(f, 0)});
        if (!(key.aa & 4)) {
            op(kAdd, dtmp(t, 0x1), {comp(tmp(u), 3), neg(comp(tmp(u), 2))});
        } else {
            // the counter range [s + lo, s + hi] in t.xy, its pattern bits floor(k / factor) from k0 on in t.z; pattern
            // and factor in row 1
            op(kAdd, dtmp(t, 0x3), {tmp(u, S::swz(2, 3, 2, 3)), comp(f, 2)});
            op(kUtof, dtmp(u, 0x1), {comp(c, 1)});
            op(kDiv, dtmp(t, 0x4), {comp(tmp(t), 0), comp(tmp(u), 0)});
            op(kRoundNi, dtmp(t, 0x4), {comp(tmp(t), 2)});
            op(kMov, dtmp(u, 0x2), {imm1(0)});
            // two steps cover a range of at most 1 from the right k0, three where k0 / factor rounds below it
            for (uint32_t s3 = 0; s3 < 3; ++s3) {
                const uint32_t w = scratch();
                op(kMul, dtmp(w, 0x1), {comp(tmp(t), 2), comp(tmp(u), 0)});        // k factor
                op(kAdd, dtmp(w, 0x2), {comp(tmp(t), 2), imm1(f2u(1.0f))});
                op(kMul, dtmp(w, 0x2), {comp(tmp(w), 1), comp(tmp(u), 0)});        // (k + 1) factor
                op(kLt, dtmp(w, 0x4), {comp(tmp(w), 0), comp(tmp(t), 1)});
                op(kMax, dtmp(w, 0x1), {comp(tmp(w), 0), comp(tmp(t), 0)});
                op(kMin, dtmp(w, 0x2), {comp(tmp(w), 1), comp(tmp(t), 1)});
                op(kAdd, dtmp(w, 0x1), {comp(tmp(w), 1), neg(comp(tmp(w), 0))});
                op(kFtoi, dtmp(w, 0x8), {comp(tmp(t), 2)});
                op(kAnd, dtmp(w, 0x8), {comp(tmp(w), 3), imm1(15)});
                op(kUshr, dtmp(w, 0x8), {comp(c, 0), comp(tmp(w), 3)});
                op(kAnd, dtmp(w, 0x8), {comp(tmp(w), 3), imm1(1)});
                op(kIne, dtmp(w, 0x8), {comp(tmp(w), 3), imm1(0)});
                op(kAnd, dtmp(w, 0x4), {comp(tmp(w), 2), comp(tmp(w), 3)});
                op(kAdd, dtmp(w, 0x1), {comp(tmp(u), 1), comp(tmp(w), 0)});
                op(kMovc, dtmp(u, 0x2), {comp(tmp(w), 2), comp(tmp(w), 0), comp(tmp(u), 1)});
                op(kAdd, dtmp(t, 0x4), {comp(tmp(t), 2), imm1(f2u(1.0f))});
            }
            op(kMov, dtmp(t, 0x1), {comp(tmp(u), 1)});
        }
        // across <= 0 or hi <= lo: none (the products of the software pipe, unclamped beyond 1)
        op(kLt, dtmp(u, 0x1), {imm1(0), comp(tmp(v), 0)});
        op(kLt, dtmp(u, 0x2), {comp(tmp(u), 2), comp(tmp(u), 3)});
        op(kAnd, dtmp(u, 0x1), {comp(tmp(u), 0), comp(tmp(u), 1)});
        op(kMul, dtmp(v, 0x1), {comp(tmp(v), 0), comp(tmp(t), 0)});
        op(kAnd, dtmp(v, 0x1), {comp(tmp(v), 0), comp(tmp(u), 0)});
    }
    op(kEq, dtmp(t, 0x1), {comp(tmp(v), 0), imm1(0)});
    ctl1(kDiscard, scal(tmp(t), 0));
}

// FS prologue: discards fragments outside the polygon stipple (GL 2.1 section 3.5.6) or the line stipple (3.4.2),
// whose counter is that of the line's start plus the pixel centres along its major axis
void Emitter::stipple() {
    Opd c;
    c.type = kOpdCb, c.dim = 2, c.reg = kSm4DriverCb, c.reg2 = 0;
    Opd pos;
    pos.type = kOpdInput, pos.reg = pos_in;
    const uint32_t a = scratch(), b = scratch();
    if (key.poly_stipple) {
        // row (y * scale + offset) & 31 of the pattern, bit 31 - (x & 31)
        op(kFtou, dtmp(a, 0x3), {pos});
        Dsto none;
        none.type = kOpdNull;
        op2d(kImul, none, dtmp(a, 0x2), {tmp(a, S::swz_rep(1)), comp(c, 2)});
        op(kIadd, dtmp(a, 0x2), {tmp(a, S::swz_rep(1)), comp(c, 3)});
        op(kAnd, dtmp(a, 0x3), {tmp(a), imm1(31)});
        op(kXor, dtmp(a, 0x1), {tmp(a, S::swz_rep(0)), imm1(31)});
        Opd row = c;
        row.reg2 = kSm4RowStipple, row.rel = true, row.rel_reg = a, row.rel_comp = 1;
        op(kUshr, dtmp(b, 0x1), {comp(row, 0), tmp(a, S::swz_rep(0))});
        op(kAnd, dtmp(b, 0x1), {tmp(b, S::swz_rep(0)), imm1(1)});
        ctl1(kDiscard, scal(tmp(b), 0), false);
    }
    if (key.line_stipple) {
        Opd st;
        st.type = kOpdInput, st.reg = stipple_in;
        Opd lp = c;
        lp.reg2 = 1;
        // x: start, y: y major (bits), z: the counter there; pattern and factor in row 1
        op(kMovc, dtmp(a, 0x1), {comp(st, 1), comp(pos, 1), comp(pos, 0)});
        Opd start = comp(st, 0);
        start.neg = true;
        op(kAdd, dtmp(a, 0x1), {tmp(a, S::swz_rep(0)), start});
        Opd ab = tmp(a, S::swz_rep(0));
        ab.abs = true;
        op(kRoundNi, dtmp(a, 0x1), {ab});
        op(kFtou, dtmp(a, 0x1), {tmp(a, S::swz_rep(0))});
        op(kIadd, dtmp(a, 0x1), {tmp(a, S::swz_rep(0)), comp(st, 2)});
        Dsto none;
        none.type = kOpdNull;
        op2d(kUdiv, dtmp(a, 0x1), none, {tmp(a, S::swz_rep(0)), comp(lp, 1)});
        op(kAnd, dtmp(a, 0x1), {tmp(a, S::swz_rep(0)), imm1(15)});
        op(kUshr, dtmp(b, 0x1), {comp(lp, 0), tmp(a, S::swz_rep(0))});
        op(kAnd, dtmp(b, 0x1), {tmp(b, S::swz_rep(0)), imm1(1)});
        ctl1(kDiscard, scal(tmp(b), 0), false);
    }
}

bool Emitter::emit_tex(const S::Inst& in) {
    const S::Sampler* sm = nullptr;
    for (const S::Sampler& s : m.samplers)
        if (s.unit == in.unit) sm = &s;
    if (!sm || in.unit >= kSm4Units) return fail("texture unit");
    const TexTarget tt = sm->target;
    const bool sh = shadow(tt), mods = reads_mods(in.op);
    const uint32_t nc = coords(tt) + (arrayed(tt) ? 1u : 0u);
    Opd s0 = src_of(in.src[0], mods);
    uint32_t bits = 0;
    bool ext = false;
    uint32_t ctrl = 0;
    if (S::has_tex_offset(in)) {
        ext = true;
        ctrl = 1u | (static_cast<uint32_t>(in.offset[0]) & 0xf) << 9 | (static_cast<uint32_t>(in.offset[1]) & 0xf) << 13 |
               (static_cast<uint32_t>(in.offset[2]) & 0xf) << 17; // K:604-615
    }
    const uint32_t res = scratch();
    auto emit = [&](uint32_t code, Srcs after_addr, const Opd& addr, bool sampler, uint8_t rswz) {
        const size_t at = begin(code, bits | (ext ? 1u << 31 : 0u));
        if (ext) put(ctrl);
        dst(dtmp(res));
        src(addr);
        resource(kOpdResource, in.unit, rswz);
        if (sampler) resource(kOpdSampler, in.unit);
        for (const Opd& o : after_addr) src(o);
        end(at);
    };
    // A float address in a temp: modifiers, projection and rectangle coordinates resolved
    auto address = [&]() -> Opd {
        const bool proj = in.op == Op::kTxp;
        if (!proj && !rect(tt) && !s0.neg && !s0.abs) return s0;
        const uint32_t a = scratch();
        if (proj) op(kDiv, dtmp(a, 0x7), {s0, comp(s0, 3)});
        else op(kMov, dtmp(a), {s0});
        if (rect(tt)) {
            const uint32_t sz = scratch();
            const size_t at = begin(kResinfo); // float sizes of level 0
            dst(dtmp(sz, 0x3));
            src(scal(imm1(0), 0));
            resource(kOpdResource, in.unit);
            end(at);
            op(kDiv, dtmp(a, 0x3), {tmp(a), tmp(sz)});
        }
        return tmp(a);
    };
    // Cube maps without seamless filtering (GL 4.6 section 8.13.1): the image of the face, a layer of a 2D array view
    const bool faces = (key.cube_faces >> in.unit & 1) && (tt == TexTarget::kCube || tt == TexTarget::kCubeArray);
    switch (in.op) {
    case Op::kTex: case Op::kTxp: case Op::kTxb: case Op::kTxl: case Op::kTxd: {
        if (tt == TexTarget::kBuffer || S::is_ms(tt)) return fail("sampling a buffer or multisampled texture");
        const Opd a = address();
        if (faces) {
            if (sh) return fail("shadow cube maps without seamless filtering");
            const uint32_t dv = scratch(), mk = scratch(), sg = scratch(), ax = scratch(), iv = scratch(), c = scratch();
            op(kMov, dtmp(dv), {a});
            Opd ad = tmp(dv);
            ad.abs = true;
            // mk: x major, y major over z; sg: the signs of x, y and z as 1 or -1 (table 8.19, ties as sw_tex.cc)
            op(kGe, dtmp(mk, 0x1), {comp(ad, 0), comp(ad, 1)});
            op(kGe, dtmp(mk, 0x2), {comp(ad, 0), comp(ad, 2)});
            op(kAnd, dtmp(mk, 0x1), {comp(tmp(mk), 0), comp(tmp(mk), 1)});
            op(kGe, dtmp(mk, 0x2), {comp(ad, 1), comp(ad, 2)});
            op(kGe, dtmp(sg, 0x7), {tmp(dv), imm1(0)});
            op(kMovc, dtmp(sg, 0x7), {tmp(sg), imm1(f2u(1.0f)), imm1(f2u(-1.0f))});
            // (sc, tc, ma) of vector v on the face of the direction
            auto axes = [&](uint32_t out, uint32_t v) {
                const uint32_t tx = scratch(), ty = scratch();
                op(kMul, dtmp(tx, 0x7), {tmp(v, S::swz(2, 1, 0, 0)), imm4(f2u(-1.0f), f2u(-1.0f), f2u(1.0f), 0)});
                op(kMul, dtmp(tx, 0x5), {tmp(tx), comp(tmp(sg), 0)});
                op(kMov, dtmp(ty, 0x7), {tmp(v, S::swz(0, 2, 1, 1))});
                op(kMul, dtmp(ty, 0x6), {tmp(ty), comp(tmp(sg), 1)});
                op(kMul, dtmp(out, 0x7), {tmp(v), imm4(f2u(1.0f), f2u(-1.0f), f2u(1.0f), 0)});
                op(kMul, dtmp(out, 0x5), {tmp(out), comp(tmp(sg), 2)});
                op(kMovc, dtmp(out, 0x7), {comp(tmp(mk), 1), tmp(ty), tmp(out)});
                op(kMovc, dtmp(out, 0x7), {comp(tmp(mk), 0), tmp(tx), tmp(out)});
            };
            // s, t = sc, tc * 0.5 / ma + 0.5 (0 for ma 0); iv.y: ma > 0
            auto project = [&](uint32_t out, uint32_t axs, uint32_t inv) {
                op(kDiv, dtmp(inv, 0x1), {imm1(f2u(0.5f)), comp(tmp(axs), 2)});
                op(kLt, dtmp(inv, 0x2), {imm1(0), comp(tmp(axs), 2)});
                op(kAnd, dtmp(inv, 0x1), {comp(tmp(inv), 0), comp(tmp(inv), 1)});
                op(kMad, dtmp(out, 0x3), {tmp(axs), comp(tmp(inv), 0), imm1(f2u(0.5f))});
            };
            axes(ax, dv);
            project(c, ax, iv);
            // the layer: face 0 + (x < 0), 2 + (y < 0) or 4 + (z < 0); 6 per cube of an array, the cube rounded and clamped
            const uint32_t fc = scratch();
            op(kLt, dtmp(fc, 0x7), {tmp(sg), imm1(0)});
            op(kAnd, dtmp(fc, 0x7), {tmp(fc), imm1(f2u(1.0f))});
            op(kAdd, dtmp(fc, 0x7), {tmp(fc), imm4(0, f2u(2.0f), f2u(4.0f), 0)});
            op(kMovc, dtmp(c, 0x4), {comp(tmp(mk), 1), comp(tmp(fc), 1), comp(tmp(fc), 2)});
            op(kMovc, dtmp(c, 0x4), {comp(tmp(mk), 0), comp(tmp(fc), 0), comp(tmp(c), 2)});
            if (tt == TexTarget::kCubeArray) {
                const size_t at = begin(kResinfo); // float sizes of level 0: z = 6 cubes
                dst(dtmp(fc, 0x8));
                src(scal(imm1(0), 0));
                resource(kOpdResource, in.unit, S::swz_rep(2));
                end(at);
                op(kMad, dtmp(fc, 0x8), {comp(tmp(fc), 3), imm1(f2u(1.0f / 6.0f)), imm1(f2u(-1.0f))});
                op(kRoundNe, dtmp(sg, 0x8), {comp(tmp(dv), 3)});
                op(kMax, dtmp(sg, 0x8), {comp(tmp(sg), 3), imm1(0)});
                op(kMin, dtmp(sg, 0x8), {comp(tmp(sg), 3), comp(tmp(fc), 3)});
                op(kMad, dtmp(c, 0x4), {comp(tmp(sg), 3), imm1(f2u(6.0f)), comp(tmp(c), 2)});
            }
            if (in.op == Op::kTxl || ((in.op == Op::kTex || in.op == Op::kTxb) && !fs)) {
                emit(kSampleL, {in.op == Op::kTxl ? scal(src_of(in.src[1], mods), 0) : scal(imm1(0), 0)}, tmp(c), true, S::kSwzId);
                break;
            }
            // Gradients on the face: of the quad by the quotient rule, or of the given ones by differences (sw_tex.cc)
            const uint32_t g[2] = {scratch(), scratch()}, dd = scratch(), da = scratch(), i2 = scratch();
            op(kMul, dtmp(i2, 0x1), {comp(tmp(ax), 2), comp(tmp(ax), 2)});
            op(kDiv, dtmp(i2, 0x1), {imm1(f2u(0.5f)), comp(tmp(i2), 0)});
            op(kAnd, dtmp(i2, 0x1), {comp(tmp(i2), 0), comp(tmp(iv), 1)});
            for (uint32_t k = 0; k < 2; ++k) {
                if (in.op == Op::kTxd) {
                    op(kAdd, dtmp(dd, 0x7), {tmp(dv), src_of(in.src[1 + k], mods)});
                    axes(da, dd);
                    project(g[k], da, dd);
                    Opd cn = tmp(c);
                    cn.neg = true;
                    op(kAdd, dtmp(g[k], 0x3), {tmp(g[k]), cn});
                } else {
                    op(k ? kDerivRty : kDerivRtx, dtmp(dd, 0x7), {tmp(dv)});
                    axes(da, dd);
                    Opd sn = tmp(ax);
                    sn.neg = true;
                    op(kMul, dtmp(g[k], 0x3), {tmp(da), comp(tmp(ax), 2)});
                    op(kMad, dtmp(g[k], 0x3), {sn, comp(tmp(da), 2), tmp(g[k])});
                    op(kMul, dtmp(g[k], 0x3), {tmp(g[k]), comp(tmp(i2), 0)});
                }
                op(kMov, dtmp(g[k], 0x4), {imm1(0)});
            }
            if (in.op == Op::kTxb) { // the shader's bias: gradients times 2^bias
                op(kExp, dtmp(i2, 0x1), {comp(src_of(in.src[1], mods), 0)});
                for (uint32_t k = 0; k < 2; ++k) op(kMul, dtmp(g[k], 0x3), {tmp(g[k]), comp(tmp(i2), 0)});
            }
            emit(kSampleD, {tmp(g[0]), tmp(g[1])}, tmp(c), true, S::kSwzId);
            break;
        }
        if (sh) {
            Opd ref = tt == TexTarget::kShadowCubeArray ? scal(src_of(in.src[1], mods), 1) : scal(a, static_cast<uint8_t>(nc));
            if (in.op == Op::kTxb || in.op == Op::kTxd) return fail("shadow sampling with bias or gradients");
            bool lz = !fs;
            if (in.op == Op::kTxl) {
                const Opd l = comp(src_of(in.src[1], mods), 0);
                if (!l.imm || (l.v[0] & 0x7fffffffu)) return fail("shadow sampling at a level other than 0");
                lz = true;
            }
            emit(lz ? kSampleCLz : kSampleC, {ref}, a, true, S::swz_rep(0));
            op(kMov, dtmp(res, 0xe), {imm4(0, 0, 0, f2u(1.0f))}); // (r, 0, 0, 1) before the texture swizzle
        } else if (in.op == Op::kTex || in.op == Op::kTxp) {
            if (fs) emit(kSample, {}, a, true, S::kSwzId);
            else emit(kSampleL, {scal(imm1(0), 0)}, a, true, S::kSwzId);
        } else if (in.op == Op::kTxb) emit(kSampleB, {scal(src_of(in.src[1], mods), 0)}, a, true, S::kSwzId);
        else if (in.op == Op::kTxl) emit(kSampleL, {scal(src_of(in.src[1], mods), 0)}, a, true, S::kSwzId);
        else emit(kSampleD, {src_of(in.src[1], mods), src_of(in.src[2], mods)}, a, true, S::kSwzId);
        break;
    }
    case Op::kTxf: {
        if (tt == TexTarget::kBuffer) {
            emit(kLd, {}, comp(s0, 0), false, S::kSwzId);
            break;
        }
        const uint32_t a = scratch();
        op(kMov, dtmp(a, static_cast<uint8_t>((1u << nc) - 1)), {s0});
        if (S::is_ms(tt)) {
            if (!key.sm41) return fail("multisampled fetch needs SM4.1");
            op(kMov, dtmp(a, 0x8), {imm1(0)});
            emit(kLdMs, {scal(src_of(in.src[1], false), 0)}, tmp(a), false, S::kSwzId);
        } else {
            op(kMov, dtmp(a, 0x8), {comp(src_of(in.src[1], false), 0)});
            emit(kLd, {}, tmp(a), false, S::kSwzId);
        }
        break;
    }
    case Op::kTxs: {
        if (tt == TexTarget::kBuffer) return fail("size of a texel buffer");
        bits = 2u << 11; // K:393 resinfo_uint
        emit(kResinfo, {}, scal(s0, 0), false, S::kSwzId);
        bits = 0;
        if (faces && tt == TexTarget::kCubeArray) { // layers of the faces' view: 6 per cube
            Dsto none;
            none.type = kOpdNull;
            op2d(kUdiv, dtmp(res, 0x4), none, {comp(tmp(res), 2), imm1(6)});
        }
        break;
    }
    default: return fail("texture operation");
    }
    // The texture's swizzle, then the destination
    Target t = dst_of(in.dst);
    const uint8_t* swz = in.op == Op::kTxs ? nullptr : key.swz[in.unit];
    const uint32_t one = sm->ret == S::TexRet::kFloat ? f2u(1.0f) : 1u;
    uint8_t direct = 0, zero = 0, ones = 0, sel = S::kSwzId;
    for (uint8_t c = 0; c < 4; ++c) {
        if (!(in.dst.mask >> c & 1)) continue;
        const uint8_t s = swz ? swz[c] : c;
        if (s <= 3) direct |= static_cast<uint8_t>(1u << c), sel = static_cast<uint8_t>((sel & ~(3u << 2 * c)) | s << 2 * c);
        else if (s == 4) zero |= static_cast<uint8_t>(1u << c);
        else ones |= static_cast<uint8_t>(1u << c);
    }
    const bool sat = in.dst.sat && in.op != Op::kTxs;
    if (direct) {
        Dsto d = t.d;
        d.mask = direct;
        op(kMov, d, {tmp(res, sel)}, sat);
    }
    if (zero) {
        Dsto d = t.d;
        d.mask = zero;
        op(kMov, d, {imm1(0)});
    }
    if (ones) {
        Dsto d = t.d;
        d.mask = ones;
        op(kMov, d, {imm1(one)});
    }
    finish(t);
    return !why;
}

bool Emitter::emit_inst(const S::Inst& in) {
    const S::OpInfo& info = S::op_info(in.op);
    const bool mods = reads_mods(in.op);
    if (info.cls == S::OpClass::kTex) return emit_tex(in);
    if (info.cls == S::OpClass::kCtl) {
        switch (in.op) {
        case Op::kNop: return true;
        case Op::kIf: ctl1(kIf, scal(src_of(in.src[0], false), 0)); return !why;
        case Op::kElse: ctl(kElse); return true;
        case Op::kEndIf: ctl(kEndif); return true;
        case Op::kLoop: ctl(kLoop); return true;
        case Op::kEndLoop: ctl(kEndloop); return true;
        case Op::kBreak: ctl(kBreak); return true;
        case Op::kCont: ctl(kContinue); return true;
        case Op::kRet: epilogue(); ctl(kRet); return true;
        case Op::kEmit: case Op::kEndPrim:
            if (!gs || in.unit) return fail("vertex stream other than 0");
            if (in.op == Op::kEmit) put_position();
            ctl(in.op == Op::kEmit ? kEmit : kCut);
            return true;
        case Op::kKill: case Op::kDemote: // discard (sm4 asm) flags the pixel and goes on for the derivatives of the others
            if (!fs) return fail("discard outside a fragment shader");
            ctl1(kDiscard, in.src[0].file == File::kNone ? scal(imm1(~0u), 0) : scal(src_of(in.src[0], false), 0));
            return !why;
        case Op::kBarrier:
            if (!cs) return fail("barrier outside a compute shader");
            ctl(kSync, 0xfu << 11);
            return true;
        case Op::kMemBar:
            if (!cs) return fail("membar outside a compute shader");
            ctl(kSync, 0xeu << 11);
            return true;
        default: return fail("control operation");
        }
    }
    if (info.cls == S::OpClass::kMem) return emit_mem(in);
    if (info.cls == S::OpClass::kD) return fail("double operation");
    Opd a = info.srcs > 0 ? src_of(in.src[0], mods) : Opd{};
    Opd b = info.srcs > 1 ? src_of(in.src[1], mods) : Opd{};
    Opd c = info.srcs > 2 ? src_of(in.src[2], mods) : Opd{};
    Target t = dst_of(in.dst);
    const Dsto& d = t.d;
    const bool sat = in.dst.sat && info.cls != S::OpClass::kI && !(in.op >= Op::kSlt && in.op <= Op::kSgt);
    auto plain = [&](Opd o) { // modifiers resolved into a temp, for typeless ops
        if (!o.neg && !o.abs) return o;
        const uint32_t r = scratch();
        op(kMov, dtmp(r), {o});
        return tmp(r);
    };
    switch (in.op) {
    case Op::kMov: op(kMov, d, {a}, sat); break;
    case Op::kSel: {
        const Opd s1 = plain(b), s2 = plain(c), s0 = plain(a);
        if (!sat) op(kMovc, d, {s0, s1, s2});
        else {
            const uint32_t r = scratch();
            op(kMovc, dtmp(r, d.mask), {s0, s1, s2});
            op(kMov, d, {tmp(r)}, true);
        }
        break;
    }
    case Op::kAdd: op(kAdd, d, {a, b}, sat); break;
    case Op::kMul: op(kMul, d, {a, b}, sat); break;
    case Op::kMad: op(kMad, d, {a, b, c}, sat); break;
    case Op::kDiv: op(kDiv, d, {a, b}, sat); break;
    case Op::kDp2: op(kDp2, d, {a, b}, sat); break;
    case Op::kDp3: op(kDp3, d, {a, b}, sat); break;
    case Op::kDp4: op(kDp4, d, {a, b}, sat); break;
    case Op::kMin: op(kMin, d, {a, b}, sat); break;
    case Op::kMax: op(kMax, d, {a, b}, sat); break;
    case Op::kRcp: op(kDiv, d, {imm1(f2u(1.0f)), a}, sat); break;
    case Op::kRsq: op(kRsq, d, {a}, sat); break;
    case Op::kSqrt: op(kSqrt, d, {a}, sat); break;
    case Op::kExp2: op(kExp, d, {a}, sat); break;
    case Op::kLog2: op(kLog, d, {a}, sat); break;
    case Op::kPow: {
        const uint32_t r = scratch();
        op(kLog, dtmp(r, d.mask), {a});
        op(kMul, dtmp(r, d.mask), {tmp(r), b});
        op(kExp, d, {tmp(r)}, sat);
        break;
    }
    case Op::kSin: case Op::kCos: {
        Dsto none;
        none.type = kOpdNull;
        const size_t at = begin(kSincos, sat ? 1u << 13 : 0u);
        dst(in.op == Op::kSin ? d : none), dst(in.op == Op::kCos ? d : none), src(a);
        end(at);
        break;
    }
    case Op::kFloor: op(kRoundNi, d, {a}, sat); break;
    case Op::kCeil: op(kRoundPi, d, {a}, sat); break;
    case Op::kTrunc: op(kRoundZ, d, {a}, sat); break;
    case Op::kRound: op(kRoundNe, d, {a}, sat); break;
    case Op::kFract: op(kFrc, d, {a}, sat); break;
    case Op::kSign: {
        const uint32_t p = scratch(), n = scratch();
        op(kLt, dtmp(p, d.mask), {imm1(0), a});
        op(kLt, dtmp(n, d.mask), {a, imm1(0)});
        op(kAnd, dtmp(p, d.mask), {tmp(p), imm1(f2u(1.0f))});
        op(kAnd, dtmp(n, d.mask), {tmp(n), imm1(f2u(-1.0f))});
        if (!sat) op(kOr, d, {tmp(p), tmp(n)});
        else op(kOr, dtmp(p, d.mask), {tmp(p), tmp(n)}), op(kMov, d, {tmp(p)}, true);
        break;
    }
    case Op::kDdx: case Op::kDdy:
        if (!fs) return fail("derivatives outside a fragment shader");
        op(in.op == Op::kDdx ? kDerivRtx : kDerivRty, d, {a}, sat);
        break;
    case Op::kSlt: op(kLt, d, {a, b}); break;
    case Op::kSge: op(kGe, d, {a, b}); break;
    case Op::kSle: op(kGe, d, {b, a}); break;
    case Op::kSgt: op(kLt, d, {b, a}); break;
    case Op::kSeq: op(kEq, d, {a, b}); break;
    case Op::kSne: op(kNe, d, {a, b}); break;
    case Op::kIAdd: op(kIadd, d, {a, b}); break;
    case Op::kISub: {
        const uint32_t r = scratch();
        op(kIneg, dtmp(r, d.mask), {b});
        op(kIadd, d, {a, tmp(r)});
        break;
    }
    case Op::kIMul: {
        Dsto none;
        none.type = kOpdNull;
        op2d(kImul, none, d, {a, b});
        break;
    }
    case Op::kINeg: op(kIneg, d, {a}); break;
    case Op::kIAbs: {
        const uint32_t r = scratch();
        op(kIneg, dtmp(r, d.mask), {a});
        op(kImax, d, {a, tmp(r)});
        break;
    }
    case Op::kIMin: op(kImin, d, {a, b}); break;
    case Op::kIMax: op(kImax, d, {a, b}); break;
    case Op::kUMin: op(kUmin, d, {a, b}); break;
    case Op::kUMax: op(kUmax, d, {a, b}); break;
    case Op::kUDiv: case Op::kUMod: case Op::kIDiv: case Op::kIMod: {
        // IR: x / 0 and x % 0 are 0; signed ones truncate, the remainder takes the sign of x
        const bool sg = in.op == Op::kIDiv || in.op == Op::kIMod, div = in.op == Op::kUDiv || in.op == Op::kIDiv;
        const uint32_t x = scratch(), y = scratch(), q = scratch(), z = scratch();
        const uint8_t mk = d.mask;
        Opd ux = a, uy = b;
        if (sg) {
            op(kIneg, dtmp(x, mk), {a}), op(kImax, dtmp(x, mk), {a, tmp(x)});
            op(kIneg, dtmp(y, mk), {b}), op(kImax, dtmp(y, mk), {b, tmp(y)});
            ux = tmp(x), uy = tmp(y);
        }
        Dsto none;
        none.type = kOpdNull;
        op2d(kUdiv, div ? dtmp(q, mk) : none, div ? none : dtmp(q, mk), {ux, uy});
        if (sg) {
            if (div) op(kXor, dtmp(z, mk), {a, b});
            op(kIlt, dtmp(z, mk), {div ? tmp(z) : a, imm1(0)});
            op(kIneg, dtmp(x, mk), {tmp(q)});
            op(kMovc, dtmp(q, mk), {tmp(z), tmp(x), tmp(q)});
        }
        op(kIeq, dtmp(z, mk), {b, imm1(0)});
        op(kMovc, d, {tmp(z), imm1(0), tmp(q)});
        break;
    }
    case Op::kShl: op(kIshl, d, {a, b}); break;
    case Op::kIShr: op(kIshr, d, {a, b}); break;
    case Op::kUShr: op(kUshr, d, {a, b}); break;
    case Op::kAnd: op(kAnd, d, {a, b}); break;
    case Op::kOr: op(kOr, d, {a, b}); break;
    case Op::kXor: op(kXor, d, {a, b}); break;
    case Op::kNot: op(kNot, d, {a}); break;
    case Op::kILt: op(kIlt, d, {a, b}); break;
    case Op::kIGe: op(kIge, d, {a, b}); break;
    case Op::kIEq: op(kIeq, d, {a, b}); break;
    case Op::kINe: op(kIne, d, {a, b}); break;
    case Op::kULt: op(kUlt, d, {a, b}); break;
    case Op::kUGe: op(kUge, d, {a, b}); break;
    case Op::kI2F: op(kItof, d, {a}); break;
    case Op::kU2F: op(kUtof, d, {a}); break;
    case Op::kF2I: op(kFtoi, d, {a}); break;
    case Op::kF2U: op(kFtou, d, {a}); break;
    default: return fail("operation SM4 lacks");
    }
    finish(t);
    return !why;
}

bool Emitter::emit_mem(const S::Inst& in) {
    if (!cs) return fail("memory operation outside compute");
    const bool shared = in.op == Op::kLdS || in.op == Op::kStS || in.op == Op::kAtomS;
    if (shared && !m.shared_bytes) return fail("shared memory not declared");
    if (!shared && in.unit >= kSm5Uavs) return fail("UAV unit out of range");
    const uint32_t mtype = shared ? kOpdTgsm : kOpdUav;
    const uint32_t mreg = shared ? 0u : in.unit;
    if (in.op == Op::kLdG || in.op == Op::kLdS) {
        if (!in.dst.mask) return true;
        const Opd addr = scal(src_of(in.src[0], false), 0);
        Target t = dst_of(in.dst);
        const size_t at = begin(kLdRaw);
        dst(t.d);
        src(addr);
        resource(mtype, mreg, S::kSwzId);
        end(at);
        finish(t);
        return !why;
    }
    if (in.op == Op::kStG || in.op == Op::kStS) {
        if (!in.dst.mask) return true;
        const Opd addr = scal(src_of(in.src[0], false), 0);
        const Opd val = src_of(in.src[1], false);
        const size_t at = begin(kStoreRaw);
        uav_dst(mtype, mreg, in.dst.mask);
        src(addr);
        src(val);
        end(at);
        return !why;
    }
    if (in.op == Op::kAtomG || in.op == Op::kAtomS) {
        static constexpr uint32_t kAtomOpc[] = {
            kImmAtomicIadd, kImmAtomicImin, kImmAtomicImax, kImmAtomicUmin, kImmAtomicUmax,
            kImmAtomicAnd,  kImmAtomicOr,   kImmAtomicXor,  kImmAtomicExch, kImmAtomicCmpExch,
        };
        const uint32_t ai = static_cast<uint32_t>(in.atom);
        if (ai >= sizeof kAtomOpc / sizeof kAtomOpc[0]) return fail("atomic op");
        const Opd addr = scal(src_of(in.src[0], false), 0);
        const Opd val = scal(src_of(in.src[1], false), 0);
        Dsto d;
        Target t;
        const bool has_dst = in.dst.file != File::kNone && in.dst.mask != 0;
        if (has_dst) t = dst_of(in.dst), d = t.d;
        else d.type = kOpdNull;
        const size_t at = begin(kAtomOpc[ai]);
        dst(d);
        uav_dst(mtype, mreg, 0x1);
        src(addr);
        if (in.atom == S::AtomOp::kCmpXchg) {
            const Opd cmp = scal(src_of(in.src[2], false), 0);
            src(cmp);
        }
        src(val);
        end(at);
        if (has_dst) finish(t);
        return !why;
    }
    return fail("unsupported memory op");
}

bool Emitter::run(gpu::Vec<Sm4Var>* outputs) {
    if (!declare()) return false;
    const size_t temps_at = out.size();
    {
        const size_t at = begin(kDclTemps);
        put(0); // patched below
        end(at);
    }
    for (uint32_t a = 0; a < m.arrays.size(); ++a) {
        const size_t at = begin(kDclIndexableTemp);
        put(a), put(m.arrays[a].len ? m.arrays[a].len : 1), put(4);
        end(at);
    }
    // Prologue: inputs the IR sees differently than D3D gives them
    Opd dc;
    dc.type = kOpdCb, dc.dim = 2, dc.reg = kSm4DriverCb, dc.reg2 = 0;
    for (uint32_t i = 0; i < m.inputs.size(); ++i) {
        const S::Io& io = m.inputs[i];
        if (cs) {
            if (io.sem == Sem::kNumGroups) {
                op(kMov, dtmp(in_tmp[i], 0x7), {dc});
            } else if (io.sem == Sem::kLocalIndex) {
                const size_t at = begin(kMov);
                dst(dtmp(in_tmp[i], 0x1));
                put(0u | kOpdThreadIdInGroupFlat << 12);
                end(at);
            } else {
                const uint32_t opd = io.sem == Sem::kGlobalId ? kOpdThreadId : io.sem == Sem::kGroupId ? kOpdThreadGroupId : kOpdThreadIdInGroup;
                const size_t at = begin(kMov);
                dst(dtmp(in_tmp[i], 0x7));
                put(2u | kSelSwz << 2 | S::kSwzId << 4 | opd << 12);
                end(at);
            }
            continue;
        }
        Opd v;
        v.type = kOpdInput, v.reg = in_reg[i];
        if (fs && io.sem == Sem::kFrontFace && key.all_front) {
            op(kMov, dtmp(in_tmp[i], 1), {imm1(~0u)});
        } else if (fs && io.sem == Sem::kSampleId && key.center) {
            op(kMov, dtmp(in_tmp[i], 1), {imm1(0u)});
        } else if (fs && io.sem == Sem::kPrimitiveId && key.prim_words) {
            Opd w = dc;
            w.reg2 = 1;
            op(kIadd, dtmp(in_tmp[i], 1), {comp(v, 0), comp(w, 2)});
            const size_t at = begin(kLd);
            dst(dtmp(in_tmp[i], 1));
            src(tmp(in_tmp[i], S::swz_rep(0)));
            resource(kOpdResource, kSm4WordsUnit, S::swz_rep(0));
            end(at);
            op(kUshr, dtmp(in_tmp[i], 1), {tmp(in_tmp[i], S::swz_rep(0)), imm1(3)});
        } else if (gs && io.sem == Sem::kPrimitiveId) {
            const size_t at = begin(kMov); // vPrim: no components, no index (as Mesa's svga declares it)
            dst(dtmp(in_tmp[i], 1));
            put(0u | kOpdPrimId << 12);
            end(at);
        } else if (!fs && io.sem == Sem::kVertexId) {
            in_tmp[i] = scratch();
            op(kIadd, dtmp(in_tmp[i], 1), {comp(v, 0), comp(dc, 3)}); // D3D counts from the draw's first vertex
        } else if (io.sem == Sem::kFragCoord) {
            const uint32_t r = in_tmp[i];
            op(kMov, dtmp(r, 0x5), {v});
            op(kMad, dtmp(r, 0x2), {comp(v, 1), comp(dc, 0), comp(dc, 1)});
            op(kDiv, dtmp(r, 0x8), {imm1(f2u(1.0f)), comp(v, 3)}); // D3D gives w, the IR 1 / w
        } else if (io.sem == Sem::kColor && fs && in_tmp[i] != ~0u) {
            uint32_t back = ~0u;
            for (uint32_t r = 0; r < key.link.size(); ++r)
                if (key.link[r].sem == Sem::kBackColor && key.link[r].index == io.index) back = r;
            Opd bv = v;
            bv.reg = back;
            Opd f;
            f.type = kOpdInput, f.reg = face_reg, f.swz = S::swz_rep(0);
            op(kMovc, dtmp(in_tmp[i]), {f, v, bv});
        }
    }
    if (fs && (key.poly_stipple || key.line_stipple)) stipple();
    if (fs && key.aa) coverage();
    const uint32_t fixed_high = high;
    for (const S::Inst& in : m.code) {
        next = fixed_high;
        if (!emit_inst(in)) return false;
    }
    next = fixed_high;
    epilogue();
    ctl(kRet);
    if (why || out.failed()) return fail("out of memory");
    out[temps_at + 1] = high;
    out[1] = static_cast<uint32_t>(out.size());
    if (outputs && !fs && !cs) {
        outputs->clear();
        for (const S::Io& io : m.outputs)
            if (!outputs->push(Sm4Var{io.sem, io.index})) return fail("out of memory");
        for (uint32_t i : raw_outs)
            if (!outputs->push(Sm4Var{m.outputs[i].sem, m.outputs[i].index})) return fail("out of memory");
    }
    return true;
}

} // namespace

bool Sm4Key::same(const Sm4Key& o) const {
    if (link.size() != o.link.size() || two_side != o.two_side || flat_color != o.flat_color || sm41 != o.sm41 ||
        sm5 != o.sm5 || raw_pos != o.raw_pos || all_front != o.all_front || poly_stipple != o.poly_stipple ||
        line_stipple != o.line_stipple || prim_words != o.prim_words || aa != o.aa || per_sample != o.per_sample ||
        center != o.center || so_raw != o.so_raw || no_layer != o.no_layer || cube_faces != o.cube_faces)
        return false;
    for (size_t i = 0; i < link.size(); ++i)
        if (link[i].sem != o.link[i].sem || link[i].index != o.link[i].index) return false;
    return __builtin_memcmp(swz, o.swz, sizeof swz) == 0;
}

bool Sm4Key::copy(const Sm4Key& o) {
    link.clear();
    if (!link.append(o.link.data(), o.link.size())) return false;
    __builtin_memcpy(swz, o.swz, sizeof swz);
    two_side = o.two_side, flat_color = o.flat_color, sm41 = o.sm41, sm5 = o.sm5;
    raw_pos = o.raw_pos, all_front = o.all_front, poly_stipple = o.poly_stipple, line_stipple = o.line_stipple;
    prim_words = o.prim_words, aa = o.aa, per_sample = o.per_sample, center = o.center, so_raw = o.so_raw;
    no_layer = o.no_layer, cube_faces = o.cube_faces;
    return true;
}

void sm4_key_init(Sm4Key& k) {
    for (auto& u : k.swz)
        for (uint8_t c = 0; c < 4; ++c) u[c] = c;
}

const char* sm4_emit(const gpu::shader::Module& m, const Sm4Key& key, gpu::Vec<uint32_t>& out, gpu::Vec<Sm4Var>* outputs) {
    out.clear();
    Emitter e(m, key, out);
    if (!e.run(outputs)) return e.why ? e.why : "failed";
    return nullptr;
}

} // namespace fb::svga
