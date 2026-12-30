// Shader IR builder, validator, wire format and listing
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/ir.h"

namespace gpu::shader {
namespace {

static_assert(sizeof(kOpInfo) / sizeof(kOpInfo[0]) == static_cast<size_t>(Op::kCount));

// Resource limits for untrusted modules
// Temps and immediates follow what the code can address (wire indices are 32 bits): 8 temp operands and 3
// immediate vec4s per instruction, plus temp arrays of up to kMaxCode temps in all; declared but unused ones
// (ARB TEMP / PARAM) stay valid up to the floors.
constexpr uint64_t kTempsPerInst = 8, kImmVec4sPerInst = 3, kTempFloor = 4096, kImmFloor = 65536;
constexpr uint64_t kMaxTemps = kMaxCode * (kTempsPerInst + 1);
uint64_t temp_limit(uint64_t array_temps, uint64_t code) {
    const uint64_t n = array_temps + kTempsPerInst * code;
    return n > kTempFloor ? n : kTempFloor;
}
uint64_t imm_limit(uint64_t code) { return 4 * kImmVec4sPerInst * code > kImmFloor ? 4 * kImmVec4sPerInst * code : kImmFloor; }
constexpr uint32_t kMaxCbufVec4 = 4096, kMaxCbufs = 16, kMaxUnits = 32, kMaxArrays = 64;
constexpr uint32_t kMaxSbufs = 32, kMaxImages = 32, kMaxShared = 1u << 16, kMaxLocal = 1024;
constexpr uint32_t kMagic = 0x31524947; // "GIR1"

uint32_t f2u(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

bool sem_ok(Stage st, bool out, Sem s) {
    if (st == Stage::kCompute) return !out && s >= Sem::kLocalId && s <= Sem::kLocalIndex;
    if (st == Stage::kVertex && !out) return s == Sem::kGeneric || s == Sem::kVertexId || s == Sem::kInstanceId;
    if (st == Stage::kGeometry && (s == Sem::kPrimitiveId || (!out && s == Sem::kInvocationId))) return true;
    const bool tc = st == Stage::kTessCtrl, te = st == Stage::kTessEval;
    if ((tc || te) && !out && (s == Sem::kPrimitiveId || s == Sem::kPatchVertices)) return true;
    if ((tc && !out && s == Sem::kInvocationId) || (te && !out && s == Sem::kTessCoord)) return true;
    if (tc == out && (tc || te) && patch_io(s)) return true;
    if (tc && out && (s == Sem::kLayer || s == Sem::kViewport)) return false;
    if (out && st != Stage::kFragment && (s == Sem::kLayer || s == Sem::kViewport)) return true;
    if (st != Stage::kFragment)
        return s == Sem::kGeneric || s == Sem::kPosition || s == Sem::kColor || s == Sem::kBackColor ||
               s == Sem::kTexCoord || s == Sem::kFog || s == Sem::kPointSize || s == Sem::kClipDist || s == Sem::kCullDist;
    if (!out)
        return s == Sem::kGeneric || s == Sem::kColor || s == Sem::kTexCoord || s == Sem::kFog || s == Sem::kPrimitiveId ||
               s == Sem::kFragCoord || s == Sem::kFrontFace || s == Sem::kPointCoord || s == Sem::kLayer ||
               s == Sem::kSampleId || s == Sem::kSamplePos || s == Sem::kSampleMask || s == Sem::kViewport ||
               s == Sem::kClipDist || s == Sem::kCullDist || s == Sem::kHelper;
    return s == Sem::kColor || s == Sem::kDepth || s == Sem::kColor1 || s == Sem::kSampleMask;
}

uint32_t io_limit(Stage st, bool out) { return st == (out ? Stage::kTessCtrl : Stage::kTessEval) ? kMaxPatchIo : kMaxIo; }

// Vertices whose inputs a shader can address
uint32_t input_vertices(const Module& m) {
    return m.stage == Stage::kGeometry ? gs_prim_vertices(m.gs_in) : vertex_arrays(m.stage) ? kMaxPatchVertices : 1;
}

bool io_ok(const Module& m, const Vec<Io>& v, bool out) {
    if (v.size() > io_limit(m.stage, out)) return false;
    for (size_t i = 0; i < v.size(); ++i) {
        const Io& a = v[i];
        if (a.sem > Sem::kHelper || a.interp > Interp::kNoPerspective || a.mask > kMaskAll ||
            !sem_ok(m.stage, out, a.sem))
            return false;
        for (size_t j = 0; j < i; ++j)
            if (v[j].sem == a.sem && v[j].index == a.index) return false;
    }
    return true;
}

bool in_array(const Module& m, uint32_t idx) {
    for (const TempArray& a : m.arrays)
        if (idx >= a.first && idx - a.first < a.len) return true;
    return false;
}

bool rel_ok(const Module& m, uint32_t rel, uint8_t comp) { return rel < m.temps && comp < 4; }

bool src_ok(const Module& m, const Src& s) {
    if (s.rel != kNoRel && !rel_ok(m, s.rel, s.rel_comp)) return false;
    switch (s.file) {
    case File::kTemp: return s.index < m.temps && (s.rel == kNoRel || in_array(m, s.index));
    case File::kInput:
        if (s.index >= m.inputs.size()) return false;
        if (!vertex_arrays(m.stage) || prim_input(m.inputs[s.index].sem)) return s.rel == kNoRel && !s.buf;
        return s.buf < input_vertices(m);
    case File::kOutput:
        if (s.index >= m.outputs.size()) return false;
        if (m.stage != Stage::kTessCtrl || patch_io(m.outputs[s.index].sem)) return s.rel == kNoRel && !s.buf;
        return s.buf < m.patch_vertices;
    case File::kImm: return s.rel == kNoRel && s.index < m.imm.size() / 4;
    case File::kConst:
        for (const ConstBuf& c : m.cbufs)
            if (c.binding == s.buf) return s.index < c.vec4s;
        return false;
    default: return false;
    }
}

bool dst_ok(const Module& m, const Dst& d) {
    if (!d.mask || d.mask > kMaskAll) return false;
    if (d.rel != kNoRel && (!rel_ok(m, d.rel, d.rel_comp) || d.file != File::kTemp || !in_array(m, d.index)))
        return false;
    if (d.file == File::kTemp) return d.index < m.temps;
    return d.file == File::kOutput && d.index < m.outputs.size();
}

// Masks, swizzles and modifiers of the ops on doubles, whose operands are otherwise checked
bool double_ok(const Inst& in) {
    if (in.dst.mask > 3 || (in.dst.sat && !double_result(in.op))) return false;
    for (uint8_t i = 0; i < op_info(in.op).srcs; ++i) {
        const Src& s = in.src[i];
        if (double_sources(in.op) ? swz_comp(s.swizzle, 0) > 1 || swz_comp(s.swizzle, 1) > 1 : s.neg || s.abs) return false;
    }
    return true;
}

bool image_ok(const Module& m, const Inst& in) {
    for (const Image& i : m.images)
        if (i.unit == in.unit) return i.target == in.target && (in.op == Op::kLdImg || i.writes);
    return false;
}

bool sbuf_ok(const Module& m, const Inst& in) {
    for (const StorageBuf& b : m.sbufs)
        if (b.binding == in.unit) return in.op == Op::kLdG || b.writes;
    return false;
}

bool image_target(TexTarget t) {
    return t == TexTarget::k1D || t == TexTarget::k2D || t == TexTarget::k3D || t == TexTarget::k1DArray ||
           t == TexTarget::k2DArray || t == TexTarget::kBuffer;
}

bool store_op(Op op) { return op == Op::kStG || op == Op::kStS || op == Op::kStImg; }

bool sampler_ok(const Module& m, const Inst& in) {
    for (const Sampler& s : m.samplers)
        if (s.unit == in.unit) return s.target == in.target;
    return false;
}

// Writer / reader for the wire format
struct Wr {
    Vec<uint8_t>& o;
    void u8(uint8_t v) { o.push(v); }
    void u16(uint16_t v) { o.append(reinterpret_cast<const uint8_t*>(&v), 2); }
    void u32(uint32_t v) { o.append(reinterpret_cast<const uint8_t*>(&v), 4); }
};

struct Rd {
    const uint8_t* p;
    size_t n, pos = 0;
    bool ok = true;
    bool need(size_t k) { return ok = ok && k <= n - pos; }
    uint8_t u8() { return need(1) ? p[pos++] : 0; }
    uint16_t u16() {
        uint16_t v = 0;
        if (need(2)) __builtin_memcpy(&v, p + pos, 2), pos += 2;
        return v;
    }
    uint32_t u32() {
        uint32_t v = 0;
        if (need(4)) __builtin_memcpy(&v, p + pos, 4), pos += 4;
        return v;
    }
};

// The spare half word of each source record carries 4-bit fields of its instruction (src[0]: texel offsets)
void put_src(Wr& w, const Src& s, uint16_t spare = 0) {
    w.u8(static_cast<uint8_t>(s.file)), w.u8(s.swizzle), w.u8(static_cast<uint8_t>(s.neg | s.abs << 1)), w.u8(s.rel_comp);
    w.u16(s.buf), w.u16(spare), w.u32(s.index), w.u32(s.rel);
}

Src get_src(Rd& r, uint16_t* spare = nullptr) {
    Src s;
    s.file = static_cast<File>(r.u8()), s.swizzle = r.u8();
    const uint8_t f = r.u8();
    s.neg = f & 1, s.abs = f & 2, s.rel_comp = r.u8();
    s.buf = r.u16();
    const uint16_t sp = r.u16();
    if (spare) *spare = sp;
    s.index = r.u32(), s.rel = r.u32();
    return s;
}

uint16_t pack_offsets(const int8_t* o) {
    return static_cast<uint16_t>((o[0] & 0xf) | (o[1] & 0xf) << 4 | (o[2] & 0xf) << 8);
}
void unpack_offsets(uint16_t v, int8_t* o) {
    for (int k = 0; k < 3; ++k) o[k] = static_cast<int8_t>(static_cast<int8_t>((v >> (4 * k) & 0xf) << 4) >> 4);
}

// Bounded text output for dump()
struct Out {
    char* p;
    size_t cap, n = 0;
    void c(char ch) {
        if (n + 1 < cap) p[n] = ch;
        ++n;
    }
    void s(const char* t) { while (*t) c(*t++); }
    void u(uint32_t v) {
        char b[10];
        int k = 0;
        do b[k++] = static_cast<char>('0' + v % 10); while (v /= 10);
        while (k) c(b[--k]);
    }
    void i(int32_t v) {
        if (v < 0) c('-');
        u(v < 0 ? 0u - static_cast<uint32_t>(v) : static_cast<uint32_t>(v));
    }
};

void put_reg(Out& o, File f, uint16_t buf, uint32_t idx, uint32_t rel, uint8_t rel_comp) {
    static constexpr const char* kFile[] = {"_", "r", "in", "out", "c", "imm"};
    o.s(kFile[static_cast<uint8_t>(f) < 6 ? static_cast<uint8_t>(f) : 0]);
    if (f == File::kConst || ((f == File::kInput || f == File::kOutput) && (buf || rel != kNoRel))) o.u(buf), o.c(':');
    o.c('[');
    o.u(idx);
    if (rel != kNoRel) o.s("+r"), o.u(rel), o.c('.'), o.c("xyzw"[rel_comp & 3]);
    o.c(']');
}

} // namespace


uint32_t Module::input(Sem sem, uint8_t index, Interp in, uint8_t mask) {
    for (uint32_t i = 0; i < inputs.size(); ++i)
        if (inputs[i].sem == sem && inputs[i].index == index) return inputs[i].mask |= mask, i;
    inputs.push({sem, index, in, false, mask, false});
    return static_cast<uint32_t>(inputs.size() - 1);
}

uint32_t Module::output(Sem sem, uint8_t index, uint8_t mask) {
    for (uint32_t i = 0; i < outputs.size(); ++i)
        if (outputs[i].sem == sem && outputs[i].index == index) return i;
    outputs.push({sem, index, Interp::kSmooth, false, mask, false});
    return static_cast<uint32_t>(outputs.size() - 1);
}

uint32_t Module::imm_u(uint32_t x, uint32_t y, uint32_t z, uint32_t w) {
    for (size_t i = 0; i + 3 < imm.size(); i += 4)
        if (imm[i] == x && imm[i + 1] == y && imm[i + 2] == z && imm[i + 3] == w) return static_cast<uint32_t>(i / 4);
    const uint32_t v[4] = {x, y, z, w};
    imm.append(v, 4);
    return static_cast<uint32_t>(imm.size() / 4 - 1);
}

uint32_t Module::imm_f(float x, float y, float z, float w) { return imm_u(f2u(x), f2u(y), f2u(z), f2u(w)); }

void Module::cbuf(uint16_t binding, uint32_t vec4s) {
    for (ConstBuf& c : cbufs)
        if (c.binding == binding) {
            if (vec4s > c.vec4s) c.vec4s = vec4s;
            return;
        }
    cbufs.push({binding, vec4s});
}

void Module::sampler(uint8_t unit, TexTarget target, TexRet ret) {
    for (Sampler& s : samplers)
        if (s.unit == unit) return;
    samplers.push({unit, target, ret});
}

void Module::sbuf(uint8_t binding, bool writes) {
    for (StorageBuf& b : sbufs)
        if (b.binding == binding) {
            b.writes |= writes;
            return;
        }
    sbufs.push({binding, writes});
}

void Module::image(uint8_t unit, TexTarget target, TexRet ret, bool writes) {
    for (Image& i : images)
        if (i.unit == unit) {
            i.writes |= writes;
            return;
        }
    images.push({unit, target, ret, writes});
}

Inst& Module::emit(Op op, const Dst& d, const Src& a, const Src& b, const Src& c) {
    static Inst sink; // target for writes after allocation failure
    Inst in;
    in.op = op, in.dst = d, in.src[0] = a, in.src[1] = b, in.src[2] = c;
    if (!code.push(in)) return sink = in;
    return code.back();
}

bool Module::failed() const {
    return inputs.failed() || outputs.failed() || cbufs.failed() || samplers.failed() || arrays.failed() ||
           imm.failed() || code.failed() || sbufs.failed() || images.failed();
}

static bool copy_compute(const Module& in, Module& out) {
    for (uint32_t k = 0; k < 3; ++k) out.local_size[k] = in.local_size[k];
    out.shared_bytes = in.shared_bytes;
    return out.sbufs.copy_from(in.sbufs) && out.images.copy_from(in.images);
}

bool per_sample(const Module& m) {
    for (const Io& i : m.inputs)
        if (m.stage == Stage::kFragment && (i.sample || i.sem == Sem::kSampleId || i.sem == Sem::kSamplePos)) return true;
    return false;
}

bool has_tex_offset(const Inst& i) { return i.offset[0] || i.offset[1] || i.offset[2]; }

bool has_gather_lodq(const Module& m) {
    for (const Inst& i : m.code)
        if (i.op == Op::kTg4 || i.op == Op::kLodq) return true;
    return false;
}

static bool float_ret(const Module& m, uint8_t unit) {
    for (const Sampler& sp : m.samplers)
        if (sp.unit == unit) return sp.ret == TexRet::kFloat;
    return true;
}

static bool cube_filtered(const Module& m, const Inst& i) {
    return (i.op == Op::kTex || i.op == Op::kTxb || i.op == Op::kTxl || i.op == Op::kTxd) &&
           (i.target == TexTarget::kCube || i.target == TexTarget::kShadowCube) && float_ret(m, i.unit);
}

bool has_cube_filtering(const Module& m) {
    for (const Inst& i : m.code)
        if (cube_filtered(m, i)) return true;
    return false;
}

namespace {

struct Lower {
    Module& m;
    uint32_t zero_i, kf, kg; // imm (0, 0.5, 1, 1.5), imm (2, -1, 0.5, 0)
    Src cf(uint8_t c) const { return msrc(kf, swz_rep(c)); }
    Src cg(uint8_t c) const { return msrc(kg, swz_rep(c)); }
    uint32_t op1(Op o, uint8_t mask, const Src& a) { const uint32_t t = m.temp(); m.emit(o, rdst(t, mask), a); return t; }
    uint32_t op2(Op o, uint8_t mask, const Src& a, const Src& b) { const uint32_t t = m.temp(); m.emit(o, rdst(t, mask), a, b); return t; }
    uint32_t op3(Op o, uint8_t mask, const Src& a, const Src& b, const Src& c) {
        const uint32_t t = m.temp();
        m.emit(o, rdst(t, mask), a, b, c);
        return t;
    }
    // Float size of level 0 (or the i32 level lod) of the instruction's texture
    uint32_t size(const Inst& i, const Src* lod = nullptr) {
        const uint32_t sz = m.temp();
        Inst& q = m.emit(Op::kTxs, rdst(sz), lod ? *lod : msrc(zero_i));
        q.unit = i.unit, q.target = i.target;
        m.emit(Op::kI2F, rdst(sz), rsrc(sz));
        return sz;
    }
    // Cube direction d: face coordinates (s, t) in .xy of the result, |ma| in .z; axes of s and t in sa / ta,
    // optionally the signed major axis (ma along it) in mv, whether it is X in isx.x and the face (0..5 = +X -X
    // +Y -Y +Z -Z) in face.x
    uint32_t cube_face(const Src& d, uint32_t& sa, uint32_t& ta, uint32_t* mv = nullptr, uint32_t* isx_out = nullptr,
                       uint32_t* face = nullptr) {
        const Src x = swizzled(d, swz_rep(0)), y = swizzled(d, swz_rep(1)), z = swizzled(d, swz_rep(2));
        const uint32_t isx = op2(Op::kAnd, 1, rsrc(op2(Op::kSge, 1, abs(x), abs(y))), rsrc(op2(Op::kSge, 1, abs(x), abs(z))));
        const uint32_t isy = op2(Op::kAnd, 1, rsrc(op1(Op::kNot, 1, rsrc(isx, swz_rep(0)))), rsrc(op2(Op::kSge, 1, abs(y), abs(z))));
        const uint32_t sg = op1(Op::kSign, 7, d); // signs of x, y, z
        const Src bx = rsrc(isx, swz_rep(0)), by = rsrc(isy, swz_rep(0));
        // X faces: sc = -sx z, tc = -y; Y faces: sc = x, tc = sy z; Z faces: sc = sz x, tc = -y
        const uint32_t scx = op2(Op::kMul, 1, neg(rsrc(sg, swz_rep(0))), z), tcy = op2(Op::kMul, 1, rsrc(sg, swz_rep(1)), z);
        const uint32_t scz = op2(Op::kMul, 1, rsrc(sg, swz_rep(2)), x);
        const uint32_t sc = op3(Op::kSel, 1, bx, rsrc(scx, swz_rep(0)), rsrc(op3(Op::kSel, 1, by, x, rsrc(scz, swz_rep(0))), swz_rep(0)));
        const uint32_t tc = op3(Op::kSel, 1, by, rsrc(tcy, swz_rep(0)), neg(y));
        const uint32_t ma = op2(Op::kMax, 1, abs(x), rsrc(op2(Op::kMax, 1, abs(y), abs(z)), swz_rep(0)));
        const uint32_t r = m.temp(), inv = op1(Op::kRcp, 1, rsrc(ma, swz_rep(0)));
        m.emit(Op::kMul, rdst(r, 1), rsrc(sc, swz_rep(0)), rsrc(inv, swz_rep(0)));
        m.emit(Op::kMul, rdst(r, 2), rsrc(tc, swz_rep(0)), rsrc(inv, swz_rep(0)));
        m.emit(Op::kMad, rdst(r, 3), rsrc(r), cf(1), cf(1));
        m.emit(Op::kMov, rdst(r, 4), rsrc(ma, swz_rep(0)));
        // s axis: X (0, 0, -sx), Y (1, 0, 0), Z (sz, 0, 0); t axis: X and Z (0, -1, 0), Y (0, 0, sy)
        sa = m.temp(), ta = m.temp();
        m.emit(Op::kMov, rdst(sa), cf(0));
        m.emit(Op::kSel, rdst(sa, 1), bx, cf(0), rsrc(op3(Op::kSel, 1, by, cf(2), rsrc(sg, swz_rep(2))), swz_rep(0)));
        m.emit(Op::kSel, rdst(sa, 4), bx, neg(rsrc(sg, swz_rep(0))), cf(0));
        m.emit(Op::kMov, rdst(ta), cf(0));
        m.emit(Op::kSel, rdst(ta, 2), by, cf(0), cg(1));
        m.emit(Op::kSel, rdst(ta, 4), by, rsrc(sg, swz_rep(1)), cf(0));
        if (mv) {
            *mv = m.temp();
            m.emit(Op::kMov, rdst(*mv), cf(0));
            m.emit(Op::kSel, rdst(*mv, 1), bx, rsrc(sg, swz_rep(0)), cf(0));
            m.emit(Op::kSel, rdst(*mv, 2), by, rsrc(sg, swz_rep(1)), cf(0));
            m.emit(Op::kSel, rdst(*mv, 4), bx, cf(0), rsrc(op3(Op::kSel, 1, by, cf(0), rsrc(sg, swz_rep(2))), swz_rep(0)));
        }
        if (isx_out) *isx_out = isx;
        if (face) {
            const uint32_t nf = op3(Op::kSel, 7, rsrc(op2(Op::kSlt, 7, rsrc(sg), cf(0))), cf(2), cf(0));
            const uint32_t fy = op2(Op::kAdd, 1, rsrc(nf, swz_rep(1)), cg(0)), fz = op3(Op::kMad, 1, cg(0), cg(0), rsrc(nf, swz_rep(2)));
            *face = op3(Op::kSel, 1, bx, rsrc(nf, swz_rep(0)), rsrc(op3(Op::kSel, 1, by, rsrc(fy, swz_rep(0)), rsrc(fz, swz_rep(0))), swz_rep(0)));
        }
        return r;
    }
    static bool rect(TexTarget t) { return t == TexTarget::kRect || t == TexTarget::kShadowRect; }
    bool cube(TexTarget t) {
        return t == TexTarget::kCube || t == TexTarget::kCubeArray || t == TexTarget::kShadowCube || t == TexTarget::kShadowCubeArray;
    }
    bool shadow(TexTarget t) {
        return t == TexTarget::kShadow1D || t == TexTarget::kShadow2D || t == TexTarget::kShadowCube || t == TexTarget::kShadow2DArray ||
               t == TexTarget::kShadowRect || t == TexTarget::kShadow1DArray || t == TexTarget::kShadowCubeArray;
    }

    const uint8_t* gunit;
    void gather(const Inst& i) {
        const uint32_t c = op1(Op::kMov, kMaskAll, i.src[0]), sz = size(i), res = m.temp();
        uint32_t st = c, sa = 0, ta = 0;
        if (cube(i.target)) st = cube_face(rsrc(c), sa, ta);
        // Footprint origin (i0, j0) = floor(st * size - 0.5); texel centres at (i0 + 0.5) / size and (i0 + 1.5) / size
        const bool r = rect(i.target);
        const uint32_t f = r ? op2(Op::kAdd, 3, rsrc(st), neg(cf(1))) : op3(Op::kMad, 3, rsrc(st), rsrc(sz), neg(cf(1)));
        uint32_t o = op1(Op::kFloor, 3, rsrc(f));
        if (has_tex_offset(i)) {
            const uint32_t k = m.imm_f(static_cast<float>(i.offset[0]), static_cast<float>(i.offset[1]), 0.0f, 0.0f);
            o = op2(Op::kAdd, 3, rsrc(o), msrc(k));
        }
        const uint32_t inv = r ? 0 : op1(Op::kRcp, 3, rsrc(sz));
        uint32_t c0 = op2(Op::kAdd, 3, rsrc(o), cf(1)), c1 = op2(Op::kAdd, 3, rsrc(o), cf(3));
        if (!r) c0 = op2(Op::kMul, 3, rsrc(c0), rsrc(inv)), c1 = op2(Op::kMul, 3, rsrc(c1), rsrc(inv));
        static constexpr uint8_t kDi[4] = {0, 1, 1, 0}, kDj[4] = {1, 1, 0, 0};
        const uint8_t comp = shadow(i.target) ? 0 : static_cast<uint8_t>(m.imm[i.src[1].index * 4 + swz_comp(i.src[1].swizzle, 0)] & 3);
        // shadow cube arrays sample with TXB: zero bias, the reference stays in .y
        const bool scube = i.target == TexTarget::kShadowCubeArray;
        uint32_t br = 0;
        if (scube) br = op1(Op::kMov, kMaskAll, i.src[1]), m.emit(Op::kMov, rdst(br, 1), cf(0));
        for (uint32_t k = 0; k < 4; ++k) {
            const uint32_t cc = op1(Op::kMov, kMaskAll, rsrc(c));
            const uint32_t pt = m.temp();
            m.emit(Op::kMov, rdst(pt, 1), rsrc(kDi[k] ? c1 : c0, swz_rep(0)));
            m.emit(Op::kMov, rdst(pt, 2), rsrc(kDj[k] ? c1 : c0, swz_rep(1)));
            if (cube(i.target)) {
                // direction + (sc' - sc) s axis + (tc' - tc) t axis, sc' - sc = 2 |ma| (s' - s)
                const uint32_t dd = op2(Op::kAdd, 3, rsrc(pt), neg(rsrc(st)));
                const uint32_t dm = op2(Op::kMul, 3, rsrc(dd), rsrc(st, swz_rep(2)));
                m.emit(Op::kMul, rdst(dm, 3), rsrc(dm), cg(0));
                m.emit(Op::kMad, rdst(cc, 7), rsrc(dm, swz_rep(0)), rsrc(sa), rsrc(cc));
                m.emit(Op::kMad, rdst(cc, 7), rsrc(dm, swz_rep(1)), rsrc(ta), rsrc(cc));
            } else {
                m.emit(Op::kMov, rdst(cc, 3), rsrc(pt));
            }
            const uint32_t v = m.temp();
            // the gather sampler has no mipmaps, so the implicit LOD always reads the base level
            Inst& q = scube ? m.emit(Op::kTxb, rdst(v), rsrc(cc), rsrc(br)) : m.emit(Op::kTex, rdst(v), rsrc(cc));
            q.unit = gunit[i.unit], q.target = i.target;
            m.emit(Op::kMov, rdst(res, static_cast<uint8_t>(1u << k)), rsrc(v, swz_rep(comp)));
        }
        m.emit(Op::kMov, i.dst, rsrc(res));
    }

    static Src x(const Src& s) { return swizzled(s, swz_rep(0)); }
    static Src rx(uint32_t t, uint8_t c = 0) { return rsrc(t, swz_rep(c)); }
    // a + (b - a) w
    uint32_t lerp(uint8_t mask, const Src& a, const Src& b, const Src& w) { return op3(Op::kMad, mask, rsrc(op2(Op::kAdd, mask, b, neg(a))), w, a); }

    // LOD of cube direction c (st, sa, ta, mv from cube_face) before sampler bias and clamps, from texel space
    // derivatives of (s, t) on c's face: implicit ones by the quotient rule, ds = (dsc - (sc / ma) dma) / (2 ma),
    // explicit ones as differences s(d + dx) - s(d) (as sw_tex)
    uint32_t cube_lod(const Inst& i, uint32_t c, uint32_t st, uint32_t sa, uint32_t ta, uint32_t mv) {
        uint32_t lam;
        if (i.op == Op::kTxl) {
            lam = op1(Op::kMov, 1, x(i.src[1]));
        } else if (i.op != Op::kTxd && m.stage != Stage::kFragment) {
            lam = op1(Op::kMov, 1, cf(0));
        } else {
            const uint32_t uv = op3(Op::kMad, 3, rsrc(st), cg(0), cg(1)), n0 = size(i);
            const uint32_t k = op2(Op::kMul, 1, rx(n0), rx(op1(Op::kRcp, 1, rx(st, 2))));
            m.emit(Op::kMul, rdst(k, 1), rx(k), cf(1));
            uint32_t r[2];
            for (uint32_t a = 0; a < 2; ++a) {
                const uint32_t dst = m.temp();
                if (i.op == Op::kTxd) {
                    const uint32_t q = op2(Op::kAdd, 7, rsrc(c), i.src[1 + a]), qm = op2(Op::kDp3, 1, rsrc(q), rsrc(mv));
                    const uint32_t qi = op3(Op::kSel, 1, rx(op2(Op::kSgt, 1, rx(qm), cf(0))), rx(op1(Op::kRcp, 1, rx(qm))), cf(0));
                    m.emit(Op::kDp3, rdst(dst, 1), rsrc(q), rsrc(sa));
                    m.emit(Op::kDp3, rdst(dst, 2), rsrc(q), rsrc(ta));
                    m.emit(Op::kMul, rdst(dst, 3), rsrc(dst), rx(qi));
                    m.emit(Op::kAdd, rdst(dst, 3), rsrc(dst), neg(rsrc(uv)));
                    m.emit(Op::kMul, rdst(dst, 3), rsrc(dst), rx(n0));
                    m.emit(Op::kMul, rdst(dst, 3), rsrc(dst), cf(1));
                } else {
                    const Src d = rsrc(op1(a ? Op::kDdy : Op::kDdx, 7, rsrc(c)));
                    const uint32_t dma = op2(Op::kDp3, 1, d, rsrc(mv));
                    m.emit(Op::kDp3, rdst(dst, 1), d, rsrc(sa));
                    m.emit(Op::kDp3, rdst(dst, 2), d, rsrc(ta));
                    m.emit(Op::kMad, rdst(dst, 3), neg(rsrc(uv)), rx(dma), rsrc(dst));
                    m.emit(Op::kMul, rdst(dst, 3), rsrc(dst), rx(k));
                }
                r[a] = op2(Op::kDp2, 1, rsrc(dst), rsrc(dst));
            }
            lam = op1(Op::kLog2, 1, rx(op2(Op::kMax, 1, rx(r[0]), rx(r[1]))));
            m.emit(Op::kMul, rdst(lam, 1), rx(lam), cf(1));
            if (i.op == Op::kTxb) m.emit(Op::kAdd, rdst(lam, 1), rx(lam), x(i.src[1]));
        }
        return lam;
    }

    // Seamless cube filtering when vec4 1 .y of the unit's parameters is set, else the instruction itself: the
    // footprint texels are fetched on unit su (the faces as 2D array layers) where the direction through their
    // centre points, so those past a face edge come from the adjacent face (Vulkan "Cube Map Edge Handling")
    void seamless(const Inst& i, uint16_t binding, uint8_t su) {
        const bool sh = i.target == TexTarget::kShadowCube;
        const uint32_t pu = i.unit * kLodqVec4sPerUnit;
        const Src p0 = csrc(binding, pu), p1 = csrc(binding, pu + 1), p2 = csrc(binding, pu + 2);
        auto pc = [](const Src& p, uint8_t c) { return swizzled(p, swz_rep(c)); };
        const uint32_t res = m.temp(), c = op1(Op::kMov, kMaskAll, i.src[0]);
        m.emit(Op::kIf, {}, pc(p1, 1));
        uint32_t sa, ta, mv, isx;
        const uint32_t st = cube_face(rsrc(c), sa, ta, &mv, &isx);
        const uint32_t lam = cube_lod(i, c, st, sa, ta, mv);
        const uint32_t lm = op2(Op::kMin, 1, rx(op2(Op::kMax, 1, rx(op2(Op::kAdd, 1, rx(lam), pc(p0, 1))), pc(p0, 2))), pc(p0, 3));
        const Src mode = pc(p0, 0), last = pc(p1, 0), magl = pc(p1, 2), minl = pc(p1, 3);
        const uint32_t minify = op2(Op::kSgt, 1, rx(lm), cf(0));
        const uint32_t lin = op3(Op::kSel, 1, rx(minify), minl, magl);
        // Levels as sw_tex sample_lane: nearest ceil(lm + 0.5) - 1, linear floor(lm) and the next with the fraction
        const uint32_t dn = op3(Op::kSel, 1, rx(op2(Op::kSle, 1, rx(lm), cf(1))), cf(0),
                                rsrc(op2(Op::kAdd, 1, rx(op1(Op::kCeil, 1, rx(op2(Op::kAdd, 1, rx(lm), cf(1))))), cg(1)), swz_rep(0)));
        const uint32_t lp = op2(Op::kMax, 1, rx(lm), cf(0)), fl = op1(Op::kFloor, 1, rx(lp));
        const uint32_t fr = op3(Op::kSel, 1, rx(op2(Op::kSge, 1, rx(fl), last)), cf(0), rx(op2(Op::kAdd, 1, rx(lp), neg(rx(fl)))));
        const uint32_t isn = op2(Op::kSeq, 1, mode, cf(2)), isl = op2(Op::kSeq, 1, mode, cg(0));
        const uint32_t l0 = op3(Op::kSel, 1, rx(isn), rx(op2(Op::kMin, 1, rx(dn), last)),
                                rx(op3(Op::kSel, 1, rx(isl), rx(op2(Op::kMin, 1, rx(fl), last)), cf(0))));
        m.emit(Op::kSel, rdst(l0, 1), rx(minify), rx(l0), cf(0));
        const uint32_t frac = op3(Op::kSel, 1, rx(isl), rx(fr), cf(0));
        m.emit(Op::kSel, rdst(frac, 1), rx(minify), rx(frac), cf(0));
        const uint32_t l1 = op2(Op::kMin, 1, rx(op2(Op::kAdd, 1, rx(l0), cf(2))), last);
        uint32_t ref = 0;
        if (sh) {
            // the reference clamps to [0, 1] for fixed point depth formats (vec4 2 .w)
            ref = op1(Op::kMov, 1, rx(c, 3));
            const uint32_t rs = m.temp();
            Dst d = rdst(rs, 1);
            d.sat = true;
            m.emit(Op::kMov, d, rx(c, 3));
            m.emit(Op::kSel, rdst(ref, 1), pc(p2, 3), rx(rs), rx(ref));
        }
        const uint8_t vm = sh ? 1 : kMaskAll;
        // one level: the nearest texel, with linear filtering the other three of the 2x2 footprint
        auto level = [&](uint32_t lsel) {
            const Src lf = rx(lsel);
            const uint32_t li = op1(Op::kF2I, 1, lf);
            const Src lis = rx(li);
            const uint32_t n = op1(Op::kMov, 1, rx(size(i, &lis))), inv = op1(Op::kRcp, 1, rx(n));
            const uint32_t nm1 = op2(Op::kAdd, 1, rx(n), cg(1));
            // footprint origin floor(st n - 0.5) and weights for linear filtering, the texel floor(st n) for nearest
            const uint32_t f = op3(Op::kMad, 3, rsrc(st), rx(n), neg(rx(op2(Op::kMul, 1, rx(lin), cf(1)))));
            const uint32_t o = op1(Op::kFloor, 3, rsrc(f)), w = op2(Op::kMul, 3, rsrc(op2(Op::kAdd, 3, rsrc(f), neg(rsrc(o)))), rx(lin));
            // corner texels: the shorter of the two outside axes as sw_tex's cube_face ties (X before Y before Z)
            const uint32_t shrink = op2(Op::kMul, 1, rx(op2(Op::kAdd, 1, rx(n), cg(1))), rx(op1(Op::kRcp, 1, rx(op2(Op::kAdd, 1, rx(n), cf(2))))));
            auto tap = [&](uint32_t t) {
                // face coordinates 2 (i + 0.5) / n - 1 of the texel centre
                const uint32_t cc = op2(Op::kAdd, 3, rsrc(o), cf(t & 1 ? 3 : 1));
                m.emit(Op::kAdd, rdst(cc, 2), rx(o, 1), cf(t & 2 ? 3 : 1));
                m.emit(Op::kMul, rdst(cc, 3), rsrc(cc), rx(inv));
                m.emit(Op::kMad, rdst(cc, 3), rsrc(cc), cg(0), cg(1));
                const uint32_t out = op2(Op::kSgt, 3, abs(rsrc(cc)), cf(2));
                const uint32_t corner = op2(Op::kAnd, 1, rx(out), rx(out, 1));
                const uint32_t sc = op2(Op::kMul, 3, rsrc(cc), rx(shrink));
                m.emit(Op::kSel, rdst(sc, 1), rx(isx), rx(sc), rx(cc));
                m.emit(Op::kSel, rdst(sc, 2), rx(isx), rx(cc, 1), rx(sc, 1));
                m.emit(Op::kSel, rdst(cc, 3), rx(corner), rsrc(sc), rsrc(cc));
                // the face and texel the direction through the centre selects, fetched from the faces as layers
                const uint32_t dir = op3(Op::kMad, 7, rx(cc), rsrc(sa), rsrc(mv));
                m.emit(Op::kMad, rdst(dir, 7), rx(cc, 1), rsrc(ta), rsrc(dir));
                uint32_t sa2, ta2, fc;
                const uint32_t st2 = cube_face(rsrc(dir), sa2, ta2, nullptr, nullptr, &fc);
                const uint32_t ij = op2(Op::kMul, 3, rsrc(st2), rx(n));
                m.emit(Op::kFloor, rdst(ij, 3), rsrc(ij));
                m.emit(Op::kMax, rdst(ij, 3), rsrc(ij), cf(0));
                m.emit(Op::kMin, rdst(ij, 3), rsrc(ij), rx(nm1));
                m.emit(Op::kMov, rdst(ij, 4), rx(fc));
                m.emit(Op::kF2I, rdst(ij, 7), rsrc(ij));
                const uint32_t r = m.temp();
                Inst& q = m.emit(Op::kTxf, rdst(r), rsrc(ij), lis);
                q.unit = su, q.target = TexTarget::k2DArray;
                if (sh) { // compare result for ref < texel, ref == texel, ref > texel
                    const Src dv = rx(r);
                    const uint32_t gt = op3(Op::kSel, 1, rx(op2(Op::kSeq, 1, rx(ref), dv)), pc(p2, 1), pc(p2, 2));
                    m.emit(Op::kSel, rdst(r, 1), rx(op2(Op::kSlt, 1, rx(ref), dv)), pc(p2, 0), rx(gt));
                }
                return r;
            };
            const uint32_t t0 = tap(0), lv = op1(Op::kMov, vm, rsrc(t0));
            m.emit(Op::kIf, {}, rx(lin));
            const uint32_t t1 = tap(1), r0 = lerp(vm, rsrc(t0), rsrc(t1), rx(w));
            const uint32_t t2 = tap(2), t3 = tap(3), r1 = lerp(vm, rsrc(t2), rsrc(t3), rx(w));
            m.emit(Op::kMov, rdst(lv, vm), rsrc(lerp(vm, rsrc(r0), rsrc(r1), rx(w, 1))));
            m.emit(Op::kEndIf);
            return lv;
        };
        // the second level only with a blend weight
        const uint32_t v = level(l0);
        m.emit(Op::kIf, {}, rx(op2(Op::kSne, 1, rx(frac), cf(0))));
        const uint32_t v1 = level(l1);
        m.emit(Op::kMov, rdst(v, vm), rsrc(lerp(vm, rsrc(v), rsrc(v1), rx(frac))));
        m.emit(Op::kEndIf);
        if (sh) // the compare result (r, 0, 0, 1) through the texture swizzle: r A + B
            m.emit(Op::kMad, rdst(res), rx(v), csrc(binding, pu + 3), csrc(binding, pu + 4));
        else
            m.emit(Op::kMov, rdst(res), rsrc(v));
        m.emit(Op::kElse);
        Inst o = i;
        o.dst = rdst(res);
        o.src[0] = rsrc(c);
        if (i.op == Op::kTxd && !sh) { // quad neighbours at c + d may lie on other faces: the GL lod on c's face
            uint32_t sa2, ta2, mv2;
            const uint32_t st2 = cube_face(rsrc(c), sa2, ta2, &mv2);
            o.op = Op::kTxl, o.src[1] = rx(cube_lod(i, c, st2, sa2, ta2, mv2)), o.src[2] = {};
        }
        m.code.push(o);
        m.emit(Op::kEndIf);
        m.emit(Op::kMov, i.dst, rsrc(res));
    }

    void lodq(const Inst& i, uint16_t binding) {
        const uint32_t c = op1(Op::kMov, kMaskAll, i.src[0]), sz = size(i);
        uint8_t n = 2;
        uint32_t st = c, sa, ta;
        switch (i.target) {
        case TexTarget::k1D: case TexTarget::kBuffer: case TexTarget::k1DArray: case TexTarget::kShadow1D:
        case TexTarget::kShadow1DArray: n = 1; break;
        case TexTarget::k3D: n = 3; break;
        default: break;
        }
        if (cube(i.target)) st = cube_face(rsrc(c), sa, ta), n = 2;
        const uint8_t mk = static_cast<uint8_t>((1u << n) - 1);
        // Derivatives in texels; rectangles are unnormalized already
        uint32_t dx = op1(Op::kDdx, mk, rsrc(st)), dy = op1(Op::kDdy, mk, rsrc(st));
        if (!rect(i.target)) dx = op2(Op::kMul, mk, rsrc(dx), rsrc(sz)), dy = op2(Op::kMul, mk, rsrc(dy), rsrc(sz));
        if (mk != 7) m.emit(Op::kMov, rdst(dx, static_cast<uint8_t>(~mk & 7)), cf(0)), m.emit(Op::kMov, rdst(dy, static_cast<uint8_t>(~mk & 7)), cf(0));
        const uint32_t rx = op2(Op::kDp3, 1, rsrc(dx), rsrc(dx)), ry = op2(Op::kDp3, 1, rsrc(dy), rsrc(dy));
        const uint32_t lam = op1(Op::kLog2, 1, rsrc(op2(Op::kMax, 1, rsrc(rx, swz_rep(0)), rsrc(ry, swz_rep(0))), swz_rep(0)));
        const Src p0 = csrc(binding, i.unit * kLodqVec4sPerUnit), p1 = csrc(binding, i.unit * kLodqVec4sPerUnit + 1);
        const uint32_t lb = op3(Op::kMad, 1, rsrc(lam, swz_rep(0)), cf(1), swizzled(p0, swz_rep(1)));
        const uint32_t lm = op2(Op::kMin, 1, rsrc(op2(Op::kMax, 1, rsrc(lb, swz_rep(0)), swizzled(p0, swz_rep(2))), swz_rep(0)), swizzled(p0, swz_rep(3)));
        // nearest: lm <= 0.5 ? 0 : ceil(lm + 0.5) - 1; linear: max(lm, 0)
        const uint32_t nr = op2(Op::kAdd, 1, rsrc(op1(Op::kCeil, 1, rsrc(op2(Op::kAdd, 1, rsrc(lm, swz_rep(0)), cf(1)), swz_rep(0))), swz_rep(0)), cg(1));
        const uint32_t near = op3(Op::kSel, 1, rsrc(op2(Op::kSle, 1, rsrc(lm, swz_rep(0)), cf(1)), swz_rep(0)), cf(0), rsrc(nr, swz_rep(0)));
        const uint32_t lin = op2(Op::kMax, 1, rsrc(lm, swz_rep(0)), cf(0));
        const Src mode = swizzled(p0, swz_rep(0));
        const uint32_t acc = op3(Op::kSel, 1, rsrc(op2(Op::kSeq, 1, mode, cf(2)), swz_rep(0)), rsrc(near, swz_rep(0)),
                                 rsrc(op3(Op::kSel, 1, rsrc(op2(Op::kSeq, 1, mode, cg(0)), swz_rep(0)), rsrc(lin, swz_rep(0)), cf(0)), swz_rep(0)));
        const uint32_t res = m.temp();
        m.emit(Op::kMov, rdst(res), cf(0));
        m.emit(Op::kMin, rdst(res, 1), rsrc(acc, swz_rep(0)), swizzled(p1, swz_rep(0)));
        m.emit(Op::kMov, rdst(res, 2), rsrc(lb, swz_rep(0)));
        m.emit(Op::kMov, i.dst, rsrc(res));
    }
};

} // namespace

bool lower_gather_lodq(const Module& in, const uint8_t* gather_unit, uint16_t lod_binding, Module& out, const uint8_t* seam_unit) {
    if (!out.copy_header(in)) return false;
    out.code.clear();
    Lower l{out, out.imm_u(0, 0, 0, 0), out.imm_f(0.0f, 0.5f, 1.0f, 1.5f), out.imm_f(2.0f, -1.0f, 0.5f, 0.0f), gather_unit};
    uint32_t units = 0, seam = 0;
    for (const Inst& i : in.code) {
        if (seam_unit && cube_filtered(in, i)) {
            if (!(seam >> seam_unit[i.unit] & 1)) out.sampler(seam_unit[i.unit], TexTarget::k2DArray, TexRet::kFloat);
            seam |= 1u << seam_unit[i.unit];
            l.seamless(i, lod_binding, seam_unit[i.unit]);
            units = i.unit + 1u > units ? i.unit + 1u : units;
            continue;
        }
        if (i.op == Op::kTg4 && gather_unit) {
            const TexRet ret = [&] {
                for (const Sampler& sp : in.samplers)
                    if (sp.unit == i.unit) return sp.ret;
                return TexRet::kFloat;
            }();
            out.sampler(gather_unit[i.unit], i.target, ret);
            l.gather(i);
        }
        else if (i.op == Op::kLodq && lod_binding != kKeepLodq && gather_unit) l.lodq(i, lod_binding), units = i.unit + 1u > units ? i.unit + 1u : units;
        else out.code.push(i);
    }
    if (units) out.cbuf(lod_binding, units * kLodqVec4sPerUnit);
    return !out.failed();
}

uint32_t double_ops(const Module& m) {
    uint32_t set = 0;
    for (const Inst& i : m.code)
        if (is_double(i.op)) set |= double_bit(i.op);
    return set;
}

bool Module::copy_header(const Module& m) {
    stage = m.stage, early_depth = m.early_depth, color0_all = m.color0_all, temps = m.temps;
    gs_in = m.gs_in, gs_out = m.gs_out, gs_max_vertices = m.gs_max_vertices, gs_invocations = m.gs_invocations;
    patch_vertices = m.patch_vertices, domain = m.domain, spacing = m.spacing, ccw = m.ccw, point_mode = m.point_mode;
    return inputs.copy_from(m.inputs) && outputs.copy_from(m.outputs) && cbufs.copy_from(m.cbufs) &&
           samplers.copy_from(m.samplers) && arrays.copy_from(m.arrays) && imm.copy_from(m.imm) && copy_compute(m, *this);
}

const char* lower_gs_invocations(const Module& in, Module& out) {
    const uint32_t n = in.gs_invocations;
    if (in.stage != Stage::kGeometry || n < 2) return "not a geometry shader with several invocations";
    if (uint32_t{in.gs_max_vertices} * n > kMaxGsVertices) return "geometry shader invocations times max_vertices exceed 1024";
    if (!out.copy_header(in)) return "out of memory";
    out.code.clear();
    out.gs_invocations = 1, out.gs_max_vertices = static_cast<uint16_t>(in.gs_max_vertices * n);
    uint32_t inv = kNoRel;
    for (uint32_t i = 0; i < in.inputs.size(); ++i)
        if (in.inputs[i].sem == Sem::kInvocationId) inv = i;
    // RET inside a loop of the body leaves through a flag tested after each loop
    bool nested_ret = false, emit_loop = false;
    uint32_t emits = 0;
    for (uint32_t i = 0, depth = 0; i < in.code.size(); ++i) {
        const Op op = in.code[i].op;
        depth += op == Op::kLoop, depth -= op == Op::kEndLoop;
        nested_ret = nested_ret || (op == Op::kRet && depth);
        emits += op == Op::kEmit, emit_loop = emit_loop || (op == Op::kEmit && depth);
    }
    // gs_max_vertices holds for each run: count where one may emit more
    const bool counted = emit_loop || emits > in.gs_max_vertices;
    const uint32_t cnt = out.temp(), cond = out.temp(), done = nested_ret ? out.temp() : 0, verts = counted ? out.temp() : 0;
    const uint32_t c = out.imm_u(~0u, 1, n, 0), room = counted ? out.imm_u(in.gs_max_vertices, 0, 0, 0) : 0;
    out.emit(Op::kMov, rdst(cnt, 1), msrc(c, swz_rep(0)));
    out.emit(Op::kLoop);
    out.emit(Op::kEndPrim);
    out.emit(Op::kIAdd, rdst(cnt, 1), rsrc(cnt, swz_rep(0)), msrc(c, swz_rep(1)));
    out.emit(Op::kIGe, rdst(cond, 1), rsrc(cnt, swz_rep(0)), msrc(c, swz_rep(2)));
    out.emit(Op::kIf, {}, rsrc(cond, swz_rep(0)));
    out.emit(Op::kBreak);
    out.emit(Op::kEndIf);
    if (nested_ret) out.emit(Op::kMov, rdst(done, 1), msrc(c, swz_rep(3)));
    if (counted) out.emit(Op::kMov, rdst(verts, 1), msrc(c, swz_rep(3)));
    uint32_t depth = 0;
    for (const Inst& i : in.code) {
        if (i.op == Op::kRet) {
            if (depth) out.emit(Op::kMov, rdst(done, 1), msrc(c, swz_rep(0))), out.emit(Op::kBreak);
            else out.emit(Op::kCont);
            continue;
        }
        Inst t = i;
        for (Src& sr : t.src)
            if (sr.file == File::kInput && sr.index == inv && sr.rel == kNoRel) sr.file = File::kTemp, sr.index = cnt, sr.buf = 0;
        if (counted && i.op == Op::kEmit) {
            out.emit(Op::kULt, rdst(cond, 1), rsrc(verts, swz_rep(0)), msrc(room, swz_rep(0)));
            out.emit(Op::kIf, {}, rsrc(cond, swz_rep(0)));
            out.code.push(t);
            out.emit(Op::kIAdd, rdst(verts, 1), rsrc(verts, swz_rep(0)), msrc(c, swz_rep(1)));
            out.emit(Op::kEndIf);
            continue;
        }
        out.code.push(t);
        depth += i.op == Op::kLoop;
        if (i.op != Op::kEndLoop) continue;
        if (nested_ret) {
            out.emit(Op::kIf, {}, rsrc(done, swz_rep(0)));
            out.emit(depth == 1 ? Op::kCont : Op::kBreak);
            out.emit(Op::kEndIf);
        }
        --depth;
    }
    out.emit(Op::kEndLoop);
    return out.failed() ? "out of memory" : nullptr;
}

namespace {

// lower_cs_sets(). Control flow without a barrier is copied for each set. A branch or loop with one is entered by the whole
// thread while any set has a channel in it, and flags tell which have: leaving it or the shader early only clears them.
struct CsSets {
    struct Level {
        const Level* up = nullptr;
        uint32_t on = kNoRel, first = 0; // temp of the flag of set 0, the first set that needs one
        uint32_t run = kNoRel;           // body of a loop: channels that have not left it
        bool masked(uint32_t s) const { return on != kNoRel && s >= first; }
    };

    const Module& in;
    Module& out;
    const uint32_t sets;
    Vec<uint32_t> mid = {}, close = {}; // If -> Else or kNoRel, If -> EndIf, Loop -> EndLoop
    Vec<bool> barrier = {}, ret = {};   // in the block that starts, for ret also the loop that ends here
    Vec<uint32_t> inputs = {};          // of each set

    static Src flag(uint32_t t, uint32_t s) { return rsrc(t + s, swz_rep(0)); }
    Src all() { return msrc(out.imm_u(~0u, ~0u, ~0u, ~0u)); }
    Src none() { return msrc(out.imm_u(0, 0, 0, 0)); }

    const char* run(bool partial);
    bool match();
    Src own(Src v, uint32_t s) const;
    void copy(const Inst& i, uint32_t s);
    void leave(const Level& l, uint32_t s, Op how);
    void leave_unless(Src v);
    Src any(uint32_t flags);
    void part(uint32_t a, uint32_t b, const Level& l);
    void blocks(uint32_t a, uint32_t b, const Level& l);
    void branch(uint32_t i, const Level& l);
    void loop(uint32_t i, const Level& l);
};

bool CsSets::match() {
    const uint32_t n = static_cast<uint32_t>(in.code.size());
    if (!mid.resize(n) || !close.resize(n) || !barrier.resize(n) || !ret.resize(n)) return false;
    Vec<uint32_t> open;
    for (uint32_t i = 0; i < n; ++i) {
        const Op op = in.code[i].op;
        mid[i] = close[i] = kNoRel, barrier[i] = ret[i] = false;
        if (op == Op::kIf || op == Op::kLoop) open.push(i);
        else if (op == Op::kElse) mid[open.back()] = i;
        else if (op == Op::kEndIf || op == Op::kEndLoop) close[open.back()] = i, ret[i] = ret[open.back()], open.pop();
        else if (op == Op::kBarrier) barrier[i] = true;
        for (const uint32_t o : open) barrier[o] = barrier[o] || op == Op::kBarrier, ret[o] = ret[o] || op == Op::kRet;
    }
    return !open.failed();
}

Src CsSets::own(Src v, uint32_t s) const {
    if (v.file == File::kTemp) v.index += s * in.temps;
    if (v.file == File::kInput) v.index = inputs[s * in.inputs.size() + v.index];
    if (v.rel != kNoRel) v.rel += s * in.temps;
    return v;
}

void CsSets::copy(const Inst& i, uint32_t s) {
    Inst t = i;
    for (Src& v : t.src) v = own(v, s);
    if (t.dst.file == File::kTemp) t.dst.index += s * in.temps;
    if (t.dst.rel != kNoRel) t.dst.rel += s * in.temps;
    out.code.push(t);
}

// The running channels of set s leave the shader, the innermost loop with a barrier, or its turn
void CsSets::leave(const Level& l, uint32_t s, Op how) {
    for (const Level* k = &l; k; k = k->up) {
        out.emit(Op::kMov, rdst(k->on + s, 1), none());
        if (k->run == kNoRel) continue;
        if (how != Op::kCont) out.emit(Op::kMov, rdst(k->run + s, 1), none());
        if (how != Op::kRet) return;
    }
}

void CsSets::leave_unless(Src v) { out.emit(Op::kIf, {}, v), out.emit(Op::kElse), out.emit(Op::kBreak), out.emit(Op::kEndIf); }

Src CsSets::any(uint32_t flags) {
    const uint32_t v = out.temp();
    out.emit(Op::kMov, rdst(v, 1), flag(flags, 0));
    for (uint32_t s = 1; s < sets; ++s) out.emit(Op::kOr, rdst(v, 1), flag(v, 0), flag(flags, s));
    out.emit(Op::kVoteAny, rdst(v, 1), flag(v, 0));
    return flag(v, 0);
}

// Instructions a to b - 1, which have no barrier. Channels that leave early go to the end of a loop that runs once.
void CsSets::part(uint32_t a, uint32_t b, const Level& l) {
    bool early = false;
    for (uint32_t i = a, loops = 0; i < b; ++i) {
        const Op op = in.code[i].op;
        loops += op == Op::kLoop, loops -= op == Op::kEndLoop;
        early |= op == Op::kRet || (!loops && (op == Op::kBreak || op == Op::kCont));
    }
    for (uint32_t s = 0; s < sets && a < b; ++s) {
        if (l.masked(s)) out.emit(Op::kIf, {}, flag(l.on, s));
        if (early) out.emit(Op::kLoop);
        for (uint32_t i = a, loops = 0; i < b; ++i) {
            const Op op = in.code[i].op;
            if (op == Op::kRet || (!loops && (op == Op::kBreak || op == Op::kCont))) {
                leave(l, s, op), out.emit(Op::kBreak);
                continue;
            }
            copy(in.code[i], s);
            loops += op == Op::kLoop, loops -= op == Op::kEndLoop;
            if (op == Op::kEndLoop && ret[i]) leave_unless(flag(l.on, s));
        }
        if (early && out.code.back().op != Op::kBreak) out.emit(Op::kBreak);
        if (early) out.emit(Op::kEndLoop);
        if (l.masked(s)) out.emit(Op::kEndIf);
    }
}

void CsSets::blocks(uint32_t a, uint32_t b, const Level& l) {
    for (uint32_t i = a; i < b; ++i) {
        const Op op = in.code[i].op;
        const uint32_t next = op == Op::kIf || op == Op::kLoop ? close[i] : i;
        if (barrier[i]) {
            part(a, i, l), a = next + 1;
            if (op == Op::kIf) branch(i, l);
            else if (op == Op::kLoop) loop(i, l);
            else out.code.push(in.code[i]);
        }
        i = next;
    }
    part(a, b, l);
}

void CsSets::branch(uint32_t i, const Level& l) {
    const uint32_t other = mid[i], end = close[i];
    Level yes{&l, out.temp(sets)}, no{&l, out.temp(sets)};
    for (uint32_t s = 0; s < sets; ++s) {
        const Src c = own(in.code[i].src[0], s);
        out.emit(Op::kSel, rdst(yes.on + s, 1), c, all(), none());
        out.emit(Op::kSel, rdst(no.on + s, 1), c, none(), all());
        if (!l.masked(s)) continue;
        out.emit(Op::kAnd, rdst(yes.on + s, 1), flag(yes.on, s), flag(l.on, s));
        out.emit(Op::kAnd, rdst(no.on + s, 1), flag(no.on, s), flag(l.on, s));
    }
    out.emit(Op::kIf, {}, any(yes.on));
    blocks(i + 1, other != kNoRel ? other : end, yes);
    out.emit(Op::kEndIf);
    if (other == kNoRel) return;
    out.emit(Op::kIf, {}, any(no.on));
    blocks(other + 1, end, no);
    out.emit(Op::kEndIf);
}

void CsSets::loop(uint32_t i, const Level& l) {
    Level body{&l, out.temp(sets)};
    body.run = out.temp(sets);
    for (uint32_t s = 0; s < sets; ++s) out.emit(Op::kMov, rdst(body.run + s, 1), l.masked(s) ? flag(l.on, s) : all());
    out.emit(Op::kLoop);
    leave_unless(any(body.run));
    for (uint32_t s = 0; s < sets; ++s) out.emit(Op::kMov, rdst(body.on + s, 1), flag(body.run, s));
    blocks(i + 1, close[i], body);
    out.emit(Op::kEndLoop);
}

const char* CsSets::run(bool partial) {
    constexpr const char* kNoMemory = "out of memory";
    const uint32_t ni = static_cast<uint32_t>(in.inputs.size());
    if (!out.copy_header(in) || !match() || !inputs.resize(size_t{ni} * sets)) return kNoMemory;
    out.code.clear();
    out.temps = in.temps * sets;
    for (uint32_t s = 0; s < sets; ++s) {
        for (uint32_t k = 0; s && k < in.arrays.size(); ++k) out.array(in.arrays[k].first + s * in.temps, in.arrays[k].len);
        for (uint32_t k = 0; k < ni; ++k) {
            const Io& io = in.inputs[k];
            const bool each = io.sem == Sem::kLocalId || io.sem == Sem::kGlobalId || io.sem == Sem::kLocalIndex;
            inputs[s * ni + k] = each ? out.input(io.sem, static_cast<uint8_t>(s), io.interp, io.mask) : k;
        }
    }
    // A return outside of control flow ends the program
    uint32_t end = 0;
    bool early = false;
    for (uint32_t depth = 0; end < in.code.size() && (depth || in.code[end].op != Op::kRet); ++end) {
        const Op op = in.code[end].op;
        depth += op == Op::kIf || op == Op::kLoop, depth -= op == Op::kEndIf || op == Op::kEndLoop;
        early |= op == Op::kRet;
    }
    Level top;
    if (early || partial) {
        top.on = out.temp(sets), top.first = early ? 0 : sets - 1;
        for (uint32_t s = top.first; s < sets; ++s) out.emit(Op::kMov, rdst(top.on + s, 1), all());
    }
    if (partial) {
        uint32_t c = 0;
        while (c < 2 && in.local_size[c] < 2) ++c;
        const uint32_t size = in.local_size[c], last = sets - 1;
        const uint32_t id = out.input(Sem::kLocalId, static_cast<uint8_t>(last), Interp::kFlat, static_cast<uint8_t>(1u << c));
        out.emit(Op::kULt, rdst(top.on + last, 1), isrc(id, swz_rep(c)), msrc(out.imm_u(size, size, size, size)));
    }
    blocks(0, end, top);
    return out.failed() ? kNoMemory : nullptr;
}

} // namespace

const char* lower_cs_sets(const Module& in, uint32_t sets, bool partial, Module& out) {
    if (in.stage != Stage::kCompute || sets < 2) return "not a compute shader with several sets";
    return CsSets{in, out, sets}.run(partial);
}

const char* passthrough_control(const Module& tes, uint32_t patch_vertices, Module& out) {
    if (tes.stage != Stage::kTessEval || !patch_vertices || patch_vertices > kMaxPatchVertices) return "not an evaluation shader or a bad patch";
    out = Module{};
    out.stage = Stage::kTessCtrl, out.patch_vertices = static_cast<uint8_t>(patch_vertices);
    out.cbuf(0, 2);
    const uint32_t id = out.temp(), self = out.input(Sem::kInvocationId, 0, Interp::kFlat, 1);
    out.emit(Op::kMov, rdst(id, 1), isrc(self, swz_rep(0)));
    for (const Io& i : tes.inputs) {
        if (prim_input(i.sem)) continue;
        Src v = isrc(out.input(i.sem, i.index, Interp::kSmooth, i.mask));
        v.rel = id;
        out.emit(Op::kMov, odst(out.output(i.sem, i.index, i.mask), i.mask), v);
    }
    out.emit(Op::kMov, odst(out.output(Sem::kTessOuter)), csrc(0, 0));
    out.emit(Op::kMov, odst(out.output(Sem::kTessInner, 0, 3), 3), csrc(0, 1));
    return out.failed() ? "out of memory" : nullptr;
}

bool write_own_depth(const Module& in, Module& out) {
    if (!out.copy_header(in)) return false;
    out.code.clear();
    const uint32_t at = out.input(Sem::kFragCoord);
    out.emit(Op::kMov, odst(out.output(Sem::kDepth)), isrc(at, swz_rep(2))); // first, as the shader may return anywhere
    for (const Inst& i : in.code) out.code.push(i);
    return !out.failed();
}

// Coordinates of a sample that wrap: s for 1D, s and t for 2D and rectangles, s, t and r for 3D; those of cube maps do not
static uint8_t wrapped_coords(const Inst& i) {
    switch (i.op) {
    case Op::kTex: case Op::kTxb: case Op::kTxl: case Op::kTxd: case Op::kTxp: case Op::kTg4: break;
    default: return 0;
    }
    return i.target == TexTarget::kBuffer ? 1 : static_cast<uint8_t>((1u << offset_axes(i.target)) - 1);
}

// The coordinates of i in a temp for t, with the projective divide done
static uint32_t divided_coords(const Inst& i, Inst& t, Module& out) {
    const uint32_t c = out.temp();
    if (i.op == Op::kTxp) {
        const uint32_t r = out.temp();
        out.emit(Op::kRcp, rdst(r, 0x1), swizzled(i.src[0], swz_rep(3)));
        out.emit(Op::kMul, rdst(c), i.src[0], rsrc(r, swz_rep(0)));
        t.op = Op::kTex;
    } else {
        out.emit(Op::kMov, rdst(c), i.src[0]);
    }
    return c;
}

bool clamp_tex_coords(const Module& in, const uint8_t* clamp, uint32_t units, Module& out) {
    if (!out.copy_header(in)) return false;
    out.code.clear();
    const uint32_t zero_f = out.imm_f(0.0f, 0.0f, 0.0f, 0.0f), zero_i = out.imm_u(0, 0, 0, 0);
    for (const Inst& i : in.code) {
        Inst t = i;
        const uint8_t mask = i.unit < units ? static_cast<uint8_t>(clamp[i.unit] & wrapped_coords(i)) : 0u;
        if (!mask) {
            out.code.push(t);
            continue;
        }
        const uint32_t c = divided_coords(i, t, out);
        const bool rect = i.target == TexTarget::kRect || i.target == TexTarget::kShadowRect;
        if (rect) {
            const uint32_t sz = out.temp();
            Inst& q = out.emit(Op::kTxs, rdst(sz), msrc(zero_i));
            q.unit = i.unit, q.target = i.target;
            out.emit(Op::kI2F, rdst(sz), rsrc(sz));
            out.emit(Op::kMax, rdst(c, mask), rsrc(c), msrc(zero_f));
            out.emit(Op::kMin, rdst(c, mask), rsrc(c), rsrc(sz));
        } else {
            Dst d = rdst(c, mask);
            d.sat = true;
            out.emit(Op::kMov, d, rsrc(c));
        }
        t.src[0] = rsrc(c);
        out.code.push(t);
    }
    return !out.failed();
}

bool int_tex_borders(const Module& in, const TexBorder* borders, uint32_t units, Module& out) {
    if (!out.copy_header(in)) return false;
    out.code.clear();
    for (const Inst& i : in.code) {
        Inst t = i;
        const uint8_t mask = i.unit < units ? static_cast<uint8_t>(borders[i.unit].wrap & wrapped_coords(i)) : 0u;
        if (!mask) {
            out.code.push(t);
            continue;
        }
        const uint32_t c = divided_coords(i, t, out), o = out.temp(), at = out.temp(), texel = out.temp();
        const bool rect = i.target == TexTarget::kRect;
        out.emit(Op::kMov, rdst(at), rsrc(c));
        if (rect || has_tex_offset(i)) {
            const uint32_t size = out.temp(), off = out.imm_f(i.offset[0], i.offset[1], i.offset[2], 0.0f);
            Inst& q = out.emit(Op::kTxs, rdst(size), msrc(out.imm_u(0, 0, 0, 0)));
            q.unit = i.unit, q.target = i.target;
            out.emit(Op::kI2F, rdst(size), rsrc(size));
            if (!rect) out.emit(Op::kMul, rdst(at, mask), rsrc(c), rsrc(size));
            out.emit(Op::kAdd, rdst(at, mask), rsrc(at), msrc(off));
            out.emit(Op::kSge, rdst(o, mask), rsrc(at), rsrc(size));
        } else {
            out.emit(Op::kSge, rdst(o, mask), rsrc(at), msrc(out.imm_f(1.0f, 1.0f, 1.0f, 1.0f)));
        }
        out.emit(Op::kSlt, rdst(at, mask), rsrc(at), msrc(out.imm_f(0.0f, 0.0f, 0.0f, 0.0f)));
        out.emit(Op::kOr, rdst(o, mask), rsrc(o), rsrc(at));
        const uint8_t first = static_cast<uint8_t>(__builtin_ctz(mask));
        for (uint8_t k = static_cast<uint8_t>(first + 1); k < 3; ++k)
            if (mask >> k & 1) out.emit(Op::kOr, rdst(o, static_cast<uint8_t>(1u << first)), rsrc(o, swz_rep(first)), rsrc(o, swz_rep(k)));
        t.src[0] = rsrc(c), t.dst = rdst(texel);
        out.code.push(t);
        const uint32_t* b = borders[i.unit].color;
        Inst& sel = out.emit(Op::kSel, i.dst, rsrc(o, swz_rep(first)), msrc(out.imm_u(b[0], b[1], b[2], b[3])), rsrc(texel));
        sel.exact = i.exact;
    }
    return !out.failed();
}

namespace {

constexpr uint32_t kNoT = 0xffffffffu;

struct Loop {
    uint32_t start, end, parent;
};

template <class F> void for_temp_reads(const Inst& in, F f) {
    const uint8_t n = op_info(in.op).srcs;
    for (uint8_t i = 0; i < 3 && i < n; ++i) {
        const Src& s = in.src[i];
        if (s.rel != kNoRel) f(s.rel, false);
        if (s.file == File::kTemp) f(s.index, s.rel != kNoRel);
    }
    if (in.dst.rel != kNoRel) f(in.dst.rel, false);
}

// Temps written more than once, or whose write does not enclose all reads (structured regions: if, else, loop)
bool derive_var_class(const Module& m, const Vec<uint32_t>& arr_of, Vec<uint8_t>& var) {
    const uint32_t nt = m.temps, n = static_cast<uint32_t>(m.code.size());
    Vec<uint32_t> reg, rparent, rdepth, wcount, wreg, stack;
    if (!var.resize(nt) || !reg.resize(n) || !wcount.resize(nt) || !wreg.resize(nt)) return false;
    for (uint32_t t = 0; t < nt; ++t) var[t] = 0, wcount[t] = 0, wreg[t] = 0;
    (void)rparent.push(kNoT), (void)rdepth.push(0), (void)stack.push(0);
    auto open = [&] {
        const uint32_t id = static_cast<uint32_t>(rparent.size());
        (void)rparent.push(stack.back()), (void)rdepth.push(static_cast<uint32_t>(stack.size()));
        (void)stack.push(id);
    };
    for (uint32_t i = 0; i < n; ++i) {
        const Op op = m.code[i].op;
        if ((op == Op::kElse || op == Op::kEndIf || op == Op::kEndLoop) && stack.size() > 1) stack.pop();
        reg[i] = stack.back(); // an if / loop reads its operands in the enclosing region
        if (op == Op::kIf || op == Op::kElse || op == Op::kLoop) open();
        const Dst& d = m.code[i].dst;
        if (d.file == File::kTemp && d.rel == kNoRel && d.index < nt && arr_of[d.index] == kNoT)
            ++wcount[d.index], wreg[d.index] = reg[i];
    }
    if (rparent.failed() || rdepth.failed() || stack.failed()) return false;
    for (uint32_t t = 0; t < nt; ++t) var[t] = wcount[t] > 1;
    for (uint32_t i = 0; i < n; ++i)
        for_temp_reads(m.code[i], [&](uint32_t t, bool) {
            if (t >= nt || arr_of[t] != kNoT || var[t] || !wcount[t]) return;
            uint32_t r = reg[i];
            while (r != kNoT && rdepth[r] > rdepth[wreg[t]]) r = rparent[r];
            if (r != wreg[t]) var[t] = 1;
        });
    return true;
}

} // namespace

bool compact_temps(Module& m, const Vec<uint8_t>* var_class, const char** err) {
    auto fail = [&](const char* e) {
        if (err) *err = e;
        return false;
    };
    const uint32_t nt = m.temps;
    if (!nt) return true;
    Vec<uint32_t> arr_of;
    if (!arr_of.resize(nt)) return fail("out of memory");
    for (uint32_t& a : arr_of) a = kNoT;
    for (uint32_t i = 0; i < m.arrays.size(); ++i) {
        const TempArray& a = m.arrays[i];
        if (a.first >= nt || a.len > nt - a.first) return fail("bad temp array");
        for (uint32_t k = 0; k < a.len; ++k) arr_of[a.first + k] = i;
    }

    // Dead code: drop writes to plain temps nobody reads (iterate for chains).
    Vec<uint8_t> read;
    if (!read.resize(nt)) return fail("out of memory");
    for (int pass = 0; pass < 16; ++pass) {
        for (uint8_t& r : read) r = 0;
        for (const Inst& in : m.code)
            for_temp_reads(in, [&](uint32_t t, bool rel) {
                if (t >= nt) return;
                if (rel && arr_of[t] != kNoT) {
                    const TempArray& a = m.arrays[arr_of[t]];
                    for (uint32_t k = 0; k < a.len; ++k) read[a.first + k] = 1;
                } else {
                    read[t] = 1;
                }
            });
        size_t o = 0;
        for (size_t i = 0; i < m.code.size(); ++i) {
            const Inst& in = m.code[i];
            const bool atom = in.op == Op::kAtomG || in.op == Op::kAtomS || in.op == Op::kAtomImg;
            const bool dead = op_info(in.op).cls != OpClass::kCtl && !atom && in.dst.file == File::kTemp && in.dst.rel == kNoRel &&
                              in.dst.index < nt && arr_of[in.dst.index] == kNoT && !read[in.dst.index];
            if (!dead) m.code[o++] = in;
        }
        const bool changed = o != m.code.size();
        m.code.resize(o);
        if (!changed) break;
    }
    Vec<uint8_t> derived;
    if (!var_class) {
        if (!derive_var_class(m, arr_of, derived)) return fail("out of memory");
        var_class = &derived;
    }

    // Loop nesting over code positions.
    const uint32_t n = static_cast<uint32_t>(m.code.size());
    Vec<Loop> loops;
    Vec<uint32_t> lp, stack;
    if (!lp.resize(n + 1)) return fail("out of memory");
    for (uint32_t i = 0; i < n; ++i) {
        const Op op = m.code[i].op;
        if (op == Op::kLoop) {
            loops.push({i, kNoT, stack.empty() ? kNoT : stack.back()});
            stack.push(static_cast<uint32_t>(loops.size() - 1));
        }
        lp[i] = stack.empty() ? kNoT : stack.back();
        if (op == Op::kEndLoop) {
            if (stack.empty()) return fail("unbalanced loop");
            loops[stack.back()].end = i;
            stack.pop();
        }
    }
    if (!stack.empty() || loops.failed() || stack.failed()) return fail("unbalanced loop");

    // Live intervals in instruction order; reads of an instruction precede its write.
    Vec<uint32_t> first, last;
    Vec<uint8_t> first_read, used;
    if (!first.resize(nt) || !last.resize(nt) || !first_read.resize(nt) || !used.resize(nt)) return fail("out of memory");
    for (uint32_t t = 0; t < nt; ++t) first[t] = kNoT, last[t] = 0, first_read[t] = 0, used[t] = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const Inst& in = m.code[i];
        for_temp_reads(in, [&](uint32_t t, bool) {
            if (t >= nt) return;
            used[t] = 1;
            if (arr_of[t] != kNoT) return;
            if (first[t] == kNoT) first[t] = i, first_read[t] = 1;
            last[t] = i;
        });
        if (in.dst.file == File::kTemp && in.dst.index < nt) {
            const uint32_t t = in.dst.index;
            used[t] = 1;
            if (arr_of[t] != kNoT) continue;
            if (first[t] == kNoT) first[t] = i;
            last[t] = i;
        }
    }
    for (uint32_t t = 0; t < nt; ++t) {
        if (first[t] == kNoT) continue;
        uint32_t s = first[t], e = last[t];
        if ((t < var_class->size() && (*var_class)[t]) || first_read[t]) {
            // Possibly live around a back edge: cover every enclosing loop.
            const uint32_t ends[2] = {first[t], last[t]};
            for (uint32_t p : ends)
                for (uint32_t l = lp[p]; l != kNoT; l = loops[l].parent) {
                    if (loops[l].start < s) s = loops[l].start;
                    if (loops[l].end > e) e = loops[l].end;
                }
        } else {
            for (uint32_t l = lp[last[t]]; l != kNoT && loops[l].start > s; l = loops[l].parent)
                if (loops[l].end > e) e = loops[l].end;
        }
        first[t] = s, last[t] = e;
    }

    // Arrays: overlapping ones form one group with contiguous storage; groups nobody accesses go.
    const uint32_t na = static_cast<uint32_t>(m.arrays.size());
    Vec<uint32_t> group, amap, gfirst, gend, gbase;
    if (!group.resize(na) || !amap.resize(na)) return fail("out of memory");
    for (uint32_t i = 0; i < na; ++i) {
        const TempArray a = m.arrays[i];
        uint32_t g = kNoT;
        for (uint32_t k = 0; k < gfirst.size() && g == kNoT; ++k)
            if (a.first < gend[k] && gfirst[k] < a.first + a.len) g = k;
        if (g == kNoT) {
            g = static_cast<uint32_t>(gfirst.size());
            (void)gfirst.push(a.first), (void)gend.push(a.first + a.len);
        } else {
            if (a.first < gfirst[g]) gfirst[g] = a.first;
            if (a.first + a.len > gend[g]) gend[g] = a.first + a.len;
        }
        group[i] = g;
    }
    for (bool merged = true; merged;) { // widened groups may now overlap each other
        merged = false;
        for (uint32_t a = 0; a < gfirst.size() && !merged; ++a)
            for (uint32_t b = a + 1; b < gfirst.size() && !merged; ++b)
                if (gend[a] != 0 && gend[b] != 0 && gfirst[a] < gend[b] && gfirst[b] < gend[a]) {
                    if (gfirst[b] < gfirst[a]) gfirst[a] = gfirst[b];
                    if (gend[b] > gend[a]) gend[a] = gend[b];
                    gend[b] = 0, gfirst[b] = 0, merged = true;
                    for (uint32_t& g : group) g = g == b ? a : g;
                }
    }
    if (gfirst.failed() || gend.failed() || !gbase.resize(gfirst.size())) return fail("out of memory");
    Vec<TempArray> narr;
    uint32_t next = 0;
    for (uint32_t g = 0; g < gfirst.size(); ++g) {
        gbase[g] = kNoT;
        if (!gend[g]) continue;
        bool any = false;
        for (uint32_t t = gfirst[g]; t < gend[g] && !any; ++t) any = used[t] != 0;
        if (!any) continue;
        gbase[g] = next;
        next += gend[g] - gfirst[g];
    }
    for (uint32_t i = 0; i < na; ++i) {
        const uint32_t g = group[i];
        amap[i] = gbase[g] == kNoT ? kNoT : gbase[g] + (m.arrays[i].first - gfirst[g]);
        if (amap[i] != kNoT) (void)narr.push({amap[i], m.arrays[i].len});
    }

    Vec<uint32_t> map, shead, ehead, snext, enext, freel;
    if (!map.resize(nt) || !shead.resize(n + 1) || !ehead.resize(n + 1) || !snext.resize(nt) || !enext.resize(nt))
        return fail("out of memory");
    for (uint32_t& h : shead) h = kNoT;
    for (uint32_t& h : ehead) h = kNoT;
    for (uint32_t t = nt; t-- > 0;) {
        map[t] = kNoT;
        if (first[t] == kNoT) continue;
        snext[t] = shead[first[t]], shead[first[t]] = t;
        enext[t] = ehead[last[t]], ehead[last[t]] = t;
    }
    const uint32_t abase = next;
    uint32_t regs = 0;
    for (uint32_t i = 0; i < n; ++i) {
        for (uint32_t t = shead[i]; t != kNoT; t = snext[t]) {
            if (!freel.empty()) map[t] = freel.back(), freel.pop();
            else map[t] = regs++;
        }
        for (uint32_t t = ehead[i]; t != kNoT; t = enext[t]) (void)freel.push(map[t]);
    }
    if (freel.failed() || narr.failed()) return fail("out of memory");
    auto remap = [&](uint32_t t) -> uint32_t {
        if (t >= nt) return t;
        if (arr_of[t] != kNoT) {
            const uint32_t a = arr_of[t];
            return amap[a] == kNoT ? abase : amap[a] + (t - m.arrays[a].first);
        }
        return map[t] == kNoT ? abase : abase + map[t];
    };
    for (Inst& in : m.code) {
        const uint8_t ns = op_info(in.op).srcs;
        for (uint8_t i = 0; i < 3 && i < ns; ++i) {
            Src& s = in.src[i];
            if (s.rel != kNoRel) s.rel = remap(s.rel);
            if (s.file == File::kTemp) s.index = remap(s.index);
        }
        if (in.dst.rel != kNoRel) in.dst.rel = remap(in.dst.rel);
        if (in.dst.file == File::kTemp) in.dst.index = remap(in.dst.index);
    }
    m.arrays = static_cast<Vec<TempArray>&&>(narr);
    m.temps = abase + regs;
    return true;
}

uint32_t vertex_streams(const Module& m) {
    uint32_t n = 1;
    for (const Inst& i : m.code)
        if (i.op == Op::kEmit && i.unit >= n) n = i.unit + 1u;
    return n;
}

bool validate(const Module& m, const char** err) {
    auto fail = [&](const char* e) {
        if (err) *err = e;
        return false;
    };
    if (m.failed()) return fail("out of memory");
    if (m.stage > Stage::kTessEval) return fail("bad stage");
    const bool cs = m.stage == Stage::kCompute;
    if (cs) {
        if (!m.local_size[0] || !m.local_size[1] || !m.local_size[2] ||
            m.local_size[0] > kMaxLocal || m.local_size[1] > kMaxLocal || m.local_size[2] > kMaxLocal)
            return fail("bad compute declaration");
        const uint64_t threads = uint64_t{m.local_size[0]} * m.local_size[1] * m.local_size[2];
        if (threads > kMaxLocal || m.shared_bytes > kMaxShared || m.shared_bytes % 4 || !m.outputs.empty())
            return fail("bad compute declaration");
    } else if (m.local_size[0] != 1u || m.local_size[1] != 1u || m.local_size[2] != 1u || m.shared_bytes) {
        return fail("bad compute declaration");
    }
    if (m.sbufs.size() > kMaxSbufs || m.images.size() > kMaxImages) return fail("too many storage resources");
    for (size_t i = 0; i < m.sbufs.size(); ++i) {
        if (m.sbufs[i].binding >= kMaxSbufs) return fail("bad storage buffer");
        for (size_t j = 0; j < i; ++j)
            if (m.sbufs[j].binding == m.sbufs[i].binding) return fail("duplicate storage buffer");
    }
    for (size_t i = 0; i < m.images.size(); ++i) {
        const Image& im = m.images[i];
        if (im.unit >= kMaxImages || !image_target(im.target) || im.ret > TexRet::kUint) return fail("bad image");
        for (size_t j = 0; j < i; ++j)
            if (m.images[j].unit == im.unit) return fail("duplicate image unit");
    }
    if (m.gs_in > GsPrim::kTrianglesAdj || (m.gs_out != GsPrim::kPoints && m.gs_out != GsPrim::kLines && m.gs_out != GsPrim::kTriangles) ||
        m.gs_max_vertices > kMaxGsVertices || !m.gs_invocations || m.gs_invocations > kMaxGsInvocations)
        return fail("bad geometry layout");
    if (m.stage == Stage::kTessCtrl ? !m.patch_vertices || m.patch_vertices > kMaxPatchVertices : m.patch_vertices != 0)
        return fail("bad output patch size");
    if (m.domain > Domain::kIsolines || m.spacing > Spacing::kFractionalEven) return fail("bad tessellation modes");
    uint64_t array_temps = 0;
    for (const TempArray& a : m.arrays) array_temps += a.len;
    if (m.code.size() > kMaxCode || array_temps > kMaxCode || m.temps > temp_limit(array_temps, m.code.size()) ||
        m.imm.size() > imm_limit(m.code.size()) || m.imm.size() % 4)
        return fail("size limit");
    if (!io_ok(m, m.inputs, false) || !io_ok(m, m.outputs, true)) return fail("bad io declaration");
    if (m.cbufs.size() > kMaxCbufs) return fail("too many constant buffers");
    for (size_t i = 0; i < m.cbufs.size(); ++i) {
        if (m.cbufs[i].binding >= kMaxCbufs || !m.cbufs[i].vec4s || m.cbufs[i].vec4s > kMaxCbufVec4)
            return fail("bad constant buffer");
        for (size_t j = 0; j < i; ++j)
            if (m.cbufs[j].binding == m.cbufs[i].binding) return fail("duplicate constant buffer");
    }
    if (m.samplers.size() > kMaxUnits) return fail("too many samplers");
    for (size_t i = 0; i < m.samplers.size(); ++i) {
        const Sampler& s = m.samplers[i];
        if (s.unit >= kMaxUnits || s.target > TexTarget::kBuffer || s.ret > TexRet::kUint)
            return fail("bad sampler");
        for (size_t j = 0; j < i; ++j)
            if (m.samplers[j].unit == s.unit) return fail("duplicate sampler unit");
    }
    if (m.arrays.size() > kMaxArrays) return fail("too many temp arrays");
    for (const TempArray& a : m.arrays)
        if (!a.len || a.first >= m.temps || a.len > m.temps - a.first) return fail("bad temp array");

    // Control flow nesting: 1 = if, 2 = if after else, 3 = loop
    Vec<uint8_t> cf;
    uint32_t loops = 0;
    for (const Inst& in : m.code) {
        if (in.op >= Op::kCount) return fail("bad opcode");
        const OpInfo& oi = op_info(in.op);
        const bool opt_src = in.op == Op::kKill && in.src[0].file == File::kNone;
        for (uint8_t i = 0; i < 3; ++i) {
            if (i < oi.srcs && !opt_src) {
                if (!src_ok(m, in.src[i])) return fail("bad source operand");
            } else if (in.src[i].file != File::kNone && !(opt_src && i == 0)) {
                return fail("extra source operand");
            }
        }
        if (oi.cls == OpClass::kCtl) {
            if (in.dst.file != File::kNone) return fail("control op with destination");
        } else if (store_op(in.op)) {
            if (in.dst.file != File::kNone || !in.dst.mask || in.dst.mask > kMaskAll) return fail("bad store mask");
        } else if (!dst_ok(m, in.dst)) {
            return fail("bad destination operand");
        }
        if (oi.cls == OpClass::kTex && !sampler_ok(m, in)) return fail("undeclared sampler or target mismatch");
        if (oi.cls == OpClass::kD && !double_ok(in)) return fail("bad mask, swizzle or modifier of a double op");
        if (oi.cls == OpClass::kMem) {
            const bool g = in.op == Op::kLdG || in.op == Op::kStG || in.op == Op::kAtomG;
            const bool img = in.op == Op::kLdImg || in.op == Op::kStImg || in.op == Op::kAtomImg;
            if (!cs && !g && !img) return fail("compute-only op"); // storage in every stage, as the caps allow
            if ((g && !sbuf_ok(m, in)) || (img && !image_ok(m, in))) return fail("undeclared or read-only resource");
            if (!g && !img && !m.shared_bytes) return fail("shared memory access without shared memory");
            if (in.atom > AtomOp::kCmpXchg) return fail("bad atomic op");
        }
        if (in.op == Op::kBarrier && !cs && m.stage != Stage::kTessCtrl) return fail("barrier outside compute and control shaders");
        if ((in.op == Op::kDdx || in.op == Op::kDdy || in.op == Op::kKill || in.op == Op::kLodq || in.op == Op::kOrder || in.op == Op::kDemote) &&
            m.stage != Stage::kFragment)
            return fail("fragment-only op");
        if (is_interp(in.op)) {
            const Src& s = in.src[0];
            if (m.stage != Stage::kFragment) return fail("fragment-only op");
            if (s.file != File::kInput || s.neg || s.abs) return fail("interpolation of something else than an input");
            const Sem v = m.inputs[s.index].sem;
            if (v != Sem::kGeneric && v != Sem::kColor && v != Sem::kTexCoord && v != Sem::kFog) return fail("interpolation of a built-in input");
        }
        if (in.op == Op::kEmit || in.op == Op::kEndPrim) {
            if (m.stage != Stage::kGeometry) return fail("geometry-only op");
            if (in.unit >= kMaxVertexStreams || (in.unit && m.gs_out != GsPrim::kPoints)) return fail("bad vertex stream");
        }
        const bool scube_arr = oi.cls == OpClass::kTex && in.target == TexTarget::kShadowCubeArray;
        if (in.op == Op::kTg4 && !scube_arr && (in.src[1].file != File::kImm || in.src[1].rel != kNoRel))
            return fail("gather component is not an immediate");
        if (scube_arr && (in.op == Op::kTex || in.op == Op::kTxp || in.op == Op::kTxd || in.op == Op::kTxf))
            return fail("shadow cube array sampled without its reference operand");
        if (oi.cls == OpClass::kTex && is_ms(in.target) && in.op != Op::kTxf && in.op != Op::kTxs)
            return fail("multisampled texture sampled with a filter");
        if (oi.cls == OpClass::kTex && in.target == TexTarget::kBuffer && in.op != Op::kTxf && in.op != Op::kTxs)
            return fail("texel buffer sampled with a filter");
        if (has_tex_offset(in)) {
            const bool op_ok = in.op == Op::kTex || in.op == Op::kTxb || in.op == Op::kTxl || in.op == Op::kTxd || in.op == Op::kTxf ||
                               in.op == Op::kTg4;
            const uint8_t axes = op_ok ? offset_axes(in.target) : 0;
            for (uint8_t k = 0; k < 3; ++k)
                if (in.offset[k] < kMinTexelOffset || in.offset[k] > kMaxTexelOffset || (k >= axes && in.offset[k]))
                    return fail("texel offset out of range or on an op or target without offsets");
        }
        switch (in.op) {
        case Op::kIf: cf.push(1); break;
        case Op::kElse:
            if (cf.empty() || cf.back() != 1) return fail("else without if");
            cf.back() = 2;
            break;
        case Op::kEndIf:
            if (cf.empty() || (cf.back() != 1 && cf.back() != 2)) return fail("endif without if");
            cf.pop();
            break;
        case Op::kLoop: cf.push(3), ++loops; break;
        case Op::kEndLoop:
            if (cf.empty() || cf.back() != 3) return fail("endloop without loop");
            cf.pop(), --loops;
            break;
        case Op::kBreak:
        case Op::kCont:
            if (!loops) return fail("break outside loop");
            break;
        default: break;
        }
    }
    if (cf.failed()) return fail("out of memory");
    if (!cf.empty()) return fail("unterminated control flow");
    return true;
}

bool serialize(const Module& m, Vec<uint8_t>& out) {
    out.clear();
    Wr w{out};
    w.u32(kMagic), w.u32(kWireVersion);
    w.u8(static_cast<uint8_t>(m.stage)), w.u8(m.early_depth), w.u8(m.color0_all);
    w.u8(static_cast<uint8_t>(static_cast<uint8_t>(m.gs_in) | static_cast<uint8_t>(m.gs_out) << 4));
    w.u32(m.temps);
    w.u32(static_cast<uint32_t>(m.inputs.size())), w.u32(static_cast<uint32_t>(m.outputs.size()));
    w.u32(static_cast<uint32_t>(m.cbufs.size())), w.u32(static_cast<uint32_t>(m.samplers.size()));
    w.u32(static_cast<uint32_t>(m.arrays.size())), w.u32(static_cast<uint32_t>(m.imm.size()));
    w.u32(static_cast<uint32_t>(m.code.size()));
    w.u32(static_cast<uint32_t>(m.sbufs.size())), w.u32(static_cast<uint32_t>(m.images.size()));
    w.u32(m.local_size[0]), w.u32(m.local_size[1]), w.u32(m.local_size[2]), w.u32(m.shared_bytes);
    w.u16(m.gs_max_vertices), w.u8(m.gs_invocations), w.u8(m.patch_vertices);
    w.u8(static_cast<uint8_t>(m.domain)), w.u8(static_cast<uint8_t>(m.spacing)), w.u8(m.ccw), w.u8(m.point_mode);
    const Vec<Io>* io[] = {&m.inputs, &m.outputs};
    for (const Vec<Io>* v : io)
        for (const Io& a : *v)
            w.u8(static_cast<uint8_t>(a.sem)), w.u8(a.index), w.u8(static_cast<uint8_t>(a.interp)), w.u8(a.centroid),
                w.u8(a.mask), w.u8(a.sample), w.u16(0);
    for (const ConstBuf& c : m.cbufs) w.u16(c.binding), w.u16(0), w.u32(c.vec4s);
    for (const Sampler& s : m.samplers) w.u8(s.unit), w.u8(static_cast<uint8_t>(s.target)), w.u8(static_cast<uint8_t>(s.ret)), w.u8(0);
    for (const TempArray& a : m.arrays) w.u32(a.first), w.u32(a.len);
    for (const StorageBuf& b : m.sbufs) w.u8(b.binding), w.u8(b.writes), w.u16(0);
    for (const Image& i : m.images) w.u8(i.unit), w.u8(static_cast<uint8_t>(i.target)), w.u8(static_cast<uint8_t>(i.ret)), w.u8(i.writes);
    for (uint32_t v : m.imm) w.u32(v);
    for (const Inst& in : m.code) {
        w.u8(static_cast<uint8_t>(in.op)), w.u8(in.unit), w.u8(static_cast<uint8_t>(in.target)), w.u8(static_cast<uint8_t>(in.atom));
        w.u8(static_cast<uint8_t>(in.dst.file)), w.u8(in.dst.mask), w.u8(static_cast<uint8_t>(in.dst.sat | in.exact << 1)),
            w.u8(in.dst.rel_comp);
        w.u32(in.dst.index), w.u32(in.dst.rel);
        put_src(w, in.src[0], pack_offsets(in.offset));
        put_src(w, in.src[1]), put_src(w, in.src[2]);
    }
    return !out.failed();
}

bool deserialize(const uint8_t* p, size_t n, Module& m, const char** err) {
    Rd r{p, n};
    if (r.u32() != kMagic) {
        if (err) *err = "bad header";
        return false;
    }
    const uint32_t ver = r.u32();
    if (ver != kWireVersion && ver != kWireVersionPrev) {
        if (err) *err = "IR wire version mismatch: client and gpu-srv were built from different shader IR definitions";
        return false;
    }
    m = Module{};
    m.stage = static_cast<Stage>(r.u8()), m.early_depth = r.u8() != 0, m.color0_all = r.u8() != 0;
    const uint8_t gp = r.u8();
    m.gs_in = static_cast<GsPrim>(gp & 15), m.gs_out = static_cast<GsPrim>(gp >> 4);
    m.temps = r.u32();
    const uint32_t ni = r.u32(), no = r.u32(), nc = r.u32(), ns = r.u32(), na = r.u32(), nm = r.u32(), nk = r.u32();
    const uint32_t nb = r.u32(), ng = r.u32();
    for (uint32_t& l : m.local_size) l = r.u32();
    m.shared_bytes = r.u32();
    m.gs_max_vertices = r.u16(), m.gs_invocations = r.u8(), m.patch_vertices = r.u8();
    m.domain = static_cast<Domain>(r.u8()), m.spacing = static_cast<Spacing>(r.u8()), m.ccw = r.u8() != 0, m.point_mode = r.u8() != 0;
    // Reject counts the payload cannot hold before allocating anything
    const uint64_t need = (uint64_t{ni} + no) * 8 + uint64_t{nc} * 8 + uint64_t{ns} * 4 + uint64_t{na} * 8 + uint64_t{nb} * 4 + uint64_t{ng} * 4 +
                          uint64_t{nm} * 4 + uint64_t{nk} * 64;
    if (!r.ok || need != n - r.pos || m.temps > kMaxTemps || ni > io_limit(m.stage, false) || no > io_limit(m.stage, true) || nc > kMaxCbufs ||
        ns > kMaxUnits || na > kMaxArrays || nm > imm_limit(nk) || nk > kMaxCode || nb > kMaxSbufs || ng > kMaxImages) {
        if (err) *err = "bad size";
        return false;
    }
    for (uint32_t k = 0; k < ni + no; ++k) {
        Io a;
        a.sem = static_cast<Sem>(r.u8()), a.index = r.u8(), a.interp = static_cast<Interp>(r.u8());
        a.centroid = r.u8() != 0, a.mask = r.u8(), a.sample = r.u8() != 0, (void)r.u16();
        (k < ni ? m.inputs : m.outputs).push(a);
    }
    for (uint32_t k = 0; k < nc; ++k) {
        ConstBuf c;
        c.binding = r.u16(), (void)r.u16(), c.vec4s = r.u32();
        m.cbufs.push(c);
    }
    for (uint32_t k = 0; k < ns; ++k) {
        Sampler s;
        s.unit = r.u8(), s.target = static_cast<TexTarget>(r.u8()), s.ret = static_cast<TexRet>(r.u8()), (void)r.u8();
        m.samplers.push(s);
    }
    for (uint32_t k = 0; k < na; ++k) {
        TempArray a;
        a.first = r.u32(), a.len = r.u32();
        m.arrays.push(a);
    }
    for (uint32_t k = 0; k < nb; ++k) {
        StorageBuf b;
        b.binding = r.u8(), b.writes = r.u8() != 0, (void)r.u16();
        m.sbufs.push(b);
    }
    for (uint32_t k = 0; k < ng; ++k) {
        Image i;
        i.unit = r.u8(), i.target = static_cast<TexTarget>(r.u8()), i.ret = static_cast<TexRet>(r.u8()), i.writes = r.u8() != 0;
        m.images.push(i);
    }
    m.imm.reserve(nm);
    for (uint32_t k = 0; k < nm; ++k) m.imm.push(r.u32());
    m.code.reserve(nk);
    for (uint32_t k = 0; k < nk; ++k) {
        Inst in;
        in.op = static_cast<Op>(r.u8()), in.unit = r.u8(), in.target = static_cast<TexTarget>(r.u8());
        in.atom = static_cast<AtomOp>(r.u8());
        in.dst.file = static_cast<File>(r.u8()), in.dst.mask = r.u8();
        const uint8_t fl = r.u8();
        in.dst.sat = fl & 1, in.exact = fl & 2;
        in.dst.rel_comp = r.u8(), in.dst.index = r.u32(), in.dst.rel = r.u32();
        uint16_t offs = 0;
        in.src[0] = get_src(r, &offs);
        in.src[1] = get_src(r), in.src[2] = get_src(r);
        unpack_offsets(offs, in.offset);
        m.code.push(in);
    }
    if (!r.ok) {
        if (err) *err = "truncated";
        return false;
    }
    return validate(m, err);
}

size_t dump(const Module& m, char* out, size_t cap) {
    Out o{out, cap};
    constexpr const char* kStage[] = {"VERT", "FRAG", "COMP", "GEOM", "TCS", "TES"};
    o.s(m.stage <= Stage::kTessEval ? kStage[static_cast<uint8_t>(m.stage)] : "?");
    if (m.stage == Stage::kTessCtrl) o.s(" vertices="), o.u(m.patch_vertices);
    if (m.stage == Stage::kTessEval)
        o.s(" domain="), o.u(static_cast<uint8_t>(m.domain)), o.s(" spacing="), o.u(static_cast<uint8_t>(m.spacing)), o.s(m.ccw ? " ccw" : " cw"), o.s(m.point_mode ? " points" : "");
    if (m.stage == Stage::kGeometry)
        o.s(" in="), o.u(static_cast<uint8_t>(m.gs_in)), o.s(" out="), o.u(static_cast<uint8_t>(m.gs_out)), o.s(" max="), o.u(m.gs_max_vertices), o.s(" runs="), o.u(m.gs_invocations);
    o.s(" temps="), o.u(m.temps), o.c('\n');
    for (uint32_t i = 0; i < m.inputs.size(); ++i)
        o.s("DCL in["), o.u(i), o.s("] sem="), o.u(static_cast<uint8_t>(m.inputs[i].sem)), o.c('.'), o.u(m.inputs[i].index), o.c('\n');
    for (uint32_t i = 0; i < m.outputs.size(); ++i)
        o.s("DCL out["), o.u(i), o.s("] sem="), o.u(static_cast<uint8_t>(m.outputs[i].sem)), o.c('.'), o.u(m.outputs[i].index), o.c('\n');
    int depth = 0;
    for (const Inst& in : m.code) {
        if (in.op == Op::kElse || in.op == Op::kEndIf || in.op == Op::kEndLoop) --depth;
        for (int k = 0; k < depth; ++k) o.s("  ");
        o.s(op_info(in.op).name);
        if (in.dst.sat) o.s("_SAT");
        if (in.exact) o.s(" EXACT");
        if (op_info(in.op).cls == OpClass::kTex || op_info(in.op).cls == OpClass::kMem || (in.op == Op::kEmit && in.unit)) o.s(" u"), o.u(in.unit);
        if (has_tex_offset(in)) {
            o.s(" off(");
            for (uint8_t k = 0; k < 3; ++k) o.i(in.offset[k]), o.c(k < 2 ? ',' : ')');
        }
        if (in.op == Op::kAtomG || in.op == Op::kAtomS || in.op == Op::kAtomImg) o.s(" a"), o.u(static_cast<uint8_t>(in.atom));
        if (in.dst.file != File::kNone) {
            o.c(' ');
            put_reg(o, in.dst.file, 0, in.dst.index, in.dst.rel, in.dst.rel_comp);
            if (in.dst.mask != kMaskAll) {
                o.c('.');
                for (uint8_t c = 0; c < 4; ++c)
                    if (in.dst.mask & (1u << c)) o.c("xyzw"[c]);
            }
        }
        for (const Src& s : in.src) {
            if (s.file == File::kNone) continue;
            o.s(", ");
            if (s.neg) o.c('-');
            if (s.abs) o.c('|');
            put_reg(o, s.file, s.buf, s.index, s.rel, s.rel_comp);
            if (s.abs) o.c('|');
            if (s.swizzle != kSwzId) {
                o.c('.');
                for (uint8_t c = 0; c < 4; ++c) o.c("xyzw"[swz_comp(s.swizzle, c)]);
            }
        }
        o.c('\n');
        if (in.op == Op::kIf || in.op == Op::kElse || in.op == Op::kLoop) ++depth;
    }
    if (cap) out[o.n < cap ? o.n : cap - 1] = 0;
    return o.n < cap ? o.n : cap - 1;
}

} // namespace gpu::shader
