// CPU interpreter for the shader IR: pre-decoded operands, SoA lane groups, masked structured control flow
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/interp.h"
#include "core/mem.h"
#include "core/shader/fmath.h"
#include "core/shader/vec.h"

namespace gpu::shader::interp {
namespace {

// kSPatch, kDPatch: outputs of a control shader, idx = output; hi = vertices, 1 for outputs of the patch
enum : uint8_t { kSNone, kSReg, kSUni, kSRegRel, kSUniRel, kSPatch };
enum : uint8_t { kDNone, kDReg, kDRegRel, kDPatch };
constexpr uint8_t kModAbs = 1, kModNeg = 2, kDSat = 4;
constexpr uint32_t kNone = 0xffffffffu;

struct DSrc {
    uint8_t kind = kSNone, mod = 0, rel_comp = 0;
    uint8_t swz[4] = {0, 1, 2, 3};
    uint32_t idx = 0, rel = 0, lo = 0, hi = 0, stride = 1; // rel counts strides
};

struct DDst {
    uint8_t kind = kDNone, mask = 0, sat = 0, rel_comp = 0;
    uint32_t idx = 0, rel = 0, lo = 0, hi = 0;
};

struct DInst {
    Op op = Op::kNop;
    uint8_t unit = 0;
    TexTarget target = TexTarget::k2D;
    TexRet ret = TexRet::kFloat;
    AtomOp atom = AtomOp::kAdd;
    int8_t offset[3] = {};
    uint8_t fm[3] = {};   // components fetched per source (destination slots)
    uint8_t dbl = 0;      // ops on doubles: the doubles written, and kDSat
    uint8_t dmod[3] = {}; // modifiers of their sources, DSrc::mod is 0
    bool direct = false;  // results may go to the destination without a copy
    uint32_t jump = 0;    // If: Else or EndIf; Else: EndIf; EndLoop: Loop
    uint32_t close = 0;   // terminator of the innermost enclosing construct, or code size
    DDst d;
    DSrc s[3];
};

union V {
    Reg r;
    VF vf[4];
    VU vu[4];
    uint32_t u[4][kLanes];
    int32_t i[4][kLanes];
    float f[4][kLanes];
};

// A fetched source: the first group of each component, groups follow every `step` vectors (0: the same in all)
struct Opd {
    const VU* p[4];
    uint32_t step;
};

} // namespace

struct Program {
    Info info{};
    Vec<DInst> code;
    Vec<Io> ins, outs;
    Vec<uint32_t> imm;
    struct Cb {
        uint16_t binding;
        uint32_t base, vec4s;
    };
    Vec<Cb> cbs;
    Vec<uint32_t> pass; // Info::pass: input of each output
    uint32_t uni_vec4s = 0, depth = 0;
};

namespace {

bool float_mods(Op op) {
    const OpClass c = op_info(op).cls;
    if (c == OpClass::kMem) return false;
    if (c == OpClass::kTex) return op != Op::kTxf && op != Op::kTxs;
    return c == OpClass::kF || c == OpClass::kAny;
}

bool float_result(Op op) {
    if (op >= Op::kSlt && op <= Op::kSgt) return false;
    const OpClass c = op_info(op).cls;
    if (c == OpClass::kMem) return false;
    return c == OpClass::kF || c == OpClass::kAny || (c == OpClass::kTex && op != Op::kTxs);
}

bool array_of(const Module& m, uint32_t idx, uint32_t& lo, uint32_t& hi) {
    for (const TempArray& a : m.arrays)
        if (idx >= a.first && idx - a.first < a.len) {
            lo = a.first, hi = a.first + a.len;
            return true;
        }
    return false;
}

const Program::Cb* find_cb(const Program& p, uint16_t binding) {
    for (const Program::Cb& c : p.cbs)
        if (c.binding == binding) return &c;
    return nullptr;
}

bool decode_src(const Module& m, const Program& p, const Src& s, bool mods, DSrc& d) {
    for (uint8_t c = 0; c < 4; ++c) d.swz[c] = swz_comp(s.swizzle, c);
    d.mod = mods ? static_cast<uint8_t>((s.abs ? kModAbs : 0) | (s.neg ? kModNeg : 0)) : 0;
    d.rel_comp = s.rel_comp & 3;
    d.rel = s.rel;
    const uint32_t nin = static_cast<uint32_t>(m.inputs.size()), in_base = m.temps, out_base = in_base + nin * p.info.vertices;
    switch (s.file) {
    case File::kNone: d.kind = kSNone; return true;
    case File::kTemp:
        d.idx = s.index;
        if (s.rel == kNoRel) {
            d.kind = kSReg;
            return true;
        }
        d.kind = kSRegRel;
        return array_of(m, s.index, d.lo, d.hi);
    case File::kInput:
        d.kind = kSReg, d.idx = in_base + s.index;
        if (!vertex_arrays(m.stage)) return s.rel == kNoRel;
        d.idx += s.buf * nin;
        if (s.rel != kNoRel) d.kind = kSRegRel, d.stride = nin, d.lo = in_base, d.hi = out_base;
        return s.buf < p.info.vertices;
    case File::kOutput:
        if (m.stage == Stage::kTessCtrl) {
            d.kind = kSPatch, d.idx = s.index, d.lo = s.buf, d.hi = patch_io(m.outputs[s.index].sem) ? 1 : m.patch_vertices;
            return true;
        }
        d.kind = kSReg, d.idx = out_base + s.index;
        return s.rel == kNoRel;
    case File::kImm: d.kind = kSUni, d.idx = s.index; return s.rel == kNoRel;
    case File::kConst: {
        const Program::Cb* cb = find_cb(p, s.buf);
        if (!cb) return false;
        d.idx = cb->base + s.index;
        d.lo = cb->base, d.hi = cb->base + cb->vec4s;
        d.kind = s.rel == kNoRel ? kSUni : kSUniRel;
        return true;
    }
    }
    return false;
}

bool decode_dst(const Module& m, const Program& p, const Dst& s, bool sat, DDst& d) {
    d.mask = s.mask & kMaskAll;
    d.sat = sat && s.sat;
    d.rel_comp = s.rel_comp & 3;
    d.rel = s.rel;
    switch (s.file) {
    case File::kNone: d.kind = kDNone; return true;
    case File::kTemp:
        d.idx = s.index;
        if (s.rel == kNoRel) {
            d.kind = kDReg;
            return true;
        }
        d.kind = kDRegRel;
        return array_of(m, s.index, d.lo, d.hi);
    case File::kOutput:
        if (m.stage == Stage::kTessCtrl) {
            d.kind = kDPatch, d.idx = s.index, d.hi = patch_io(m.outputs[s.index].sem) ? 1 : m.patch_vertices;
            return s.rel == kNoRel;
        }
        d.kind = kDReg, d.idx = m.temps + static_cast<uint32_t>(m.inputs.size()) * p.info.vertices + s.index;
        return s.rel == kNoRel;
    default: return false;
    }
}

// Jump targets: owner = innermost enclosing If/Loop of each instruction.
bool link_cf(Program& p) {
    const uint32_t n = static_cast<uint32_t>(p.code.size());
    Vec<uint32_t> owner, else_pc, end_pc, match, stack;
    Vec<uint8_t> in_else;
    if (!owner.resize(n) || !else_pc.resize(n) || !end_pc.resize(n) || !in_else.resize(n) || !match.resize(n)) return false;
    for (uint32_t pc = 0; pc < n; ++pc) else_pc[pc] = end_pc[pc] = kNone;
    uint32_t depth = 0;
    for (uint32_t pc = 0; pc < n; ++pc) {
        const Op op = p.code[pc].op;
        const uint32_t top = stack.empty() ? kNone : stack.back();
        if (op == Op::kElse) {
            if (top == kNone || p.code[top].op != Op::kIf || else_pc[top] != kNone) return false;
            else_pc[top] = pc, owner[pc] = top;
            continue;
        }
        if (op == Op::kEndIf || op == Op::kEndLoop) {
            if (top == kNone || p.code[top].op != (op == Op::kEndIf ? Op::kIf : Op::kLoop)) return false;
            end_pc[top] = pc, match[pc] = top;
            stack.pop();
        }
        owner[pc] = stack.empty() ? kNone : stack.back();
        in_else[pc] = owner[pc] != kNone && else_pc[owner[pc]] != kNone;
        if (op == Op::kIf || op == Op::kLoop) {
            if (!stack.push(pc)) return false;
            if (stack.size() > depth) depth = static_cast<uint32_t>(stack.size());
        }
        if ((op == Op::kBreak || op == Op::kCont)) {
            bool in_loop = false;
            for (uint32_t s : stack) in_loop |= p.code[s].op == Op::kLoop;
            if (!in_loop) return false;
        }
    }
    if (!stack.empty()) return false;
    p.depth = depth;
    for (uint32_t pc = 0; pc < n; ++pc) {
        DInst& in = p.code[pc];
        const uint32_t o = owner[pc];
        if (o == kNone) in.close = n;
        else if (p.code[o].op == Op::kLoop || in_else[pc] || else_pc[o] == kNone) in.close = end_pc[o];
        else in.close = else_pc[o];
        if (in.op == Op::kIf) in.jump = else_pc[pc] != kNone ? else_pc[pc] : end_pc[pc];
        else if (in.op == Op::kElse) in.jump = end_pc[o];
        else if (in.op == Op::kLoop) in.jump = end_pc[pc];
        else if (in.op == Op::kEndLoop) in.jump = match[pc];
    }
    return true;
}

// Memory of a control shader's output patch
struct PatchMem {
    uint32_t* words;
    const uint32_t* vertex; // of the lanes
    uint32_t outputs;
};

// tmp: kGroups registers for operands that are not read in place
__attribute__((always_inline)) inline void fetch(const DSrc& s, uint32_t fm, uint32_t ng, const Reg* R, const uint32_t* U, const PatchMem& P,
                                                 V* tmp, Opd& o) {
    switch (s.kind) {
    case kSReg: {
        const auto* r = reinterpret_cast<const VU*>(R + s.idx * kGroups);
        for (uint32_t c = 0; c < 4; ++c) o.p[c] = r + s.swz[c];
        o.step = 4;
        break;
    }
    case kSUni: {
        const uint32_t* q = U + s.idx * 4;
        for (uint32_t c = 0; c < 4; ++c)
            if (fm >> c & 1) tmp->vu[c] = splat(q[s.swz[c]]);
        for (uint32_t c = 0; c < 4; ++c) o.p[c] = tmp->vu + c;
        o.step = 0;
        break;
    }
    case kSRegRel:
    case kSUniRel:
        for (uint32_t g = 0; g < ng; ++g)
            for (uint32_t l = 0; l < kLanes; ++l) {
                const uint32_t i = s.idx + R[s.rel * kGroups + g].v[s.rel_comp][l] * s.stride;
                const bool ok = i - s.lo < s.hi - s.lo;
                for (uint32_t c = 0; c < 4; ++c)
                    if (fm >> c & 1)
                        tmp[g].u[c][l] = !ok ? 0 : s.kind == kSRegRel ? R[i * kGroups + g].v[s.swz[c]][l] : U[i * 4 + s.swz[c]];
            }
        for (uint32_t c = 0; c < 4; ++c) o.p[c] = tmp->vu + c;
        o.step = 4;
        break;
    case kSPatch:
        for (uint32_t g = 0; g < ng; ++g)
            for (uint32_t l = 0; l < kLanes; ++l) {
                const uint32_t v = s.lo + (s.rel == kNoRel ? 0 : R[s.rel * kGroups + g].v[s.rel_comp][l]);
                for (uint32_t c = 0; c < 4; ++c)
                    if (fm >> c & 1) tmp[g].u[c][l] = v < s.hi && P.words ? P.words[(v * P.outputs + s.idx) * 4 + s.swz[c]] : 0;
            }
        for (uint32_t c = 0; c < 4; ++c) o.p[c] = tmp->vu + c;
        o.step = 4;
        break;
    default:
        for (uint32_t c = 0; c < 4; ++c) tmp->vu[c] = splat(0u), o.p[c] = tmp->vu + c;
        o.step = 0;
        return;
    }
    if (s.mod) {
        const VU am = splat((s.mod & kModAbs) ? 0x7fffffffu : ~0u), xm = splat((s.mod & kModNeg) ? 0x80000000u : 0u);
        const uint32_t n = o.step ? ng : 1;
        for (uint32_t c = 0; c < 4; ++c) {
            if (fm >> c & 1)
                for (uint32_t g = 0; g < n; ++g) tmp[g].vu[c] = (o.p[c][g * o.step] & am) ^ xm;
            o.p[c] = tmp->vu + c;
        }
    }
}

// The operand's value in one group, all components
inline void gather(const Opd& o, uint32_t g, V& r) {
    for (uint32_t c = 0; c < 4; ++c) r.vu[c] = o.p[c][g * o.step];
}

inline void store(const DDst& d, V* r, uint32_t exec, uint32_t ng, Reg* R, const PatchMem& P) {
    const uint32_t dm = d.mask;
    if (d.sat)
        for (uint32_t c = 0; c < 4; ++c)
            if (dm >> c & 1)
                for (uint32_t g = 0; g < ng; ++g) r[g].vf[c] = vsat(r[g].vf[c]);
    if (d.kind == kDReg) {
        auto* t = reinterpret_cast<VU*>(R + d.idx * kGroups);
        for (uint32_t g = 0; g < ng; ++g, t += 4) {
            const uint32_t e = exec >> (kLanes * g) & kAllLanes;
            const VI m = vmask(e);
            for (uint32_t c = 0; c < 4; ++c)
                if (dm >> c & 1) t[c] = e == kAllLanes ? r[g].vu[c] : vsel(m, r[g].vu[c], t[c]);
        }
    } else if (d.kind == kDRegRel) {
        for (uint32_t k = 0; k < ng * kLanes; ++k) {
            if (!(exec >> k & 1)) continue;
            const uint32_t g = k / kLanes, l = k % kLanes, i = d.idx + R[d.rel * kGroups + g].v[d.rel_comp][l];
            if (i - d.lo >= d.hi - d.lo) continue;
            for (uint32_t c = 0; c < 4; ++c)
                if (dm >> c & 1) R[i * kGroups + g].v[c][l] = r[g].u[c][l];
        }
    } else if (d.kind == kDPatch && P.words) {
        for (uint32_t k = 0; k < ng * kLanes; ++k) {
            const uint32_t v = d.hi == 1 ? 0 : P.vertex[k];
            if (!(exec >> k & 1) || v >= d.hi) continue;
            for (uint32_t c = 0; c < 4; ++c)
                if (dm >> c & 1) P.words[(v * P.outputs + d.idx) * 4 + c] = r[k / kLanes].u[c][k % kLanes];
        }
    }
}

int32_t f2i(float f) {
    if (fmath::isnan(f)) return 0;
    if (f >= 2147483648.0f) return 0x7fffffff;
    if (f <= -2147483648.0f) return static_cast<int32_t>(0x80000000u);
    return static_cast<int32_t>(f);
}

// Ops on doubles, whose sources and results are fetched and stored as words; r has the groups of the result
__attribute__((noinline)) void doubles(const DInst& in, const Opd& a, const Opd& b, const Opd& c, uint32_t ng, V* r) {
    auto load = [&](const Opd& o, uint32_t s, uint32_t k, uint32_t g, VD4& d) {
        const VU am = splat(in.dmod[s] & kModAbs ? 0x7fffffffu : ~0u), xm = splat(in.dmod[s] & kModNeg ? 0x80000000u : 0u);
        vjoin(o.p[2 * k][g * o.step], (o.p[2 * k + 1][g * o.step] & am) ^ xm, d);
    };
#define EACH(...)                                                                                                      \
    for (uint32_t k = 0; k < 2; ++k)                                                                                   \
        if (in.dbl >> k & 1)                                                                                           \
            for (uint32_t g = 0; g < ng; ++g) { __VA_ARGS__; }
#define RESULT(expr)                                                                                                   \
    VD4 z;                                                                                                             \
    for (uint32_t h = 0; h < 2; ++h) z.v[h] = expr;                                                                    \
    if (in.dbl & kDSat)                                                                                                \
        for (VD& v : z.v) v = vsel(v > splat(0.0), vsel(v < splat(1.0), v, splat(1.0)), VD{});                         \
    vsplit(z, r[g].vu[2 * k], r[g].vu[2 * k + 1])
#define X x.v[h]
#define Y y.v[h]
#define Z w.v[h]
#define D1(name, expr) case Op::k##name: EACH(VD4 x; load(a, 0, k, g, x); RESULT(expr)) break;
#define D2(name, expr) case Op::k##name: EACH(VD4 x; VD4 y; load(a, 0, k, g, x), load(b, 1, k, g, y); RESULT(expr)) break;
#define D3(name, expr) case Op::k##name: EACH(VD4 x; VD4 y; VD4 w; load(a, 0, k, g, x), load(b, 1, k, g, y), load(c, 2, k, g, w); RESULT(expr)) break;
#define S1(name, f) D1(name, (VD{f(X[0]), f(X[1])}))
#define CMP(name, op)                                                                                                  \
    case Op::k##name:                                                                                                  \
        EACH(VD4 x; VD4 y; load(a, 0, k, g, x), load(b, 1, k, g, y);                                                   \
             r[g].vu[k] = __builtin_shufflevector(reinterpret_cast<VU>(x.v[0] op y.v[0]), reinterpret_cast<VU>(x.v[1] op y.v[1]), 0, 2, 4, 6))   \
        break;
// 32-bit sources and results, per lane
#define FROM(name, T) case Op::k##name: EACH(V v; v.vu[0] = a.p[k][g * a.step]; RESULT((VD{static_cast<double>(v.T[0][2 * h]), static_cast<double>(v.T[0][2 * h + 1])}))) break;
#define TO(name, T, f) case Op::k##name: EACH(VD4 x; load(a, 0, k, g, x); for (uint32_t l = 0; l < kLanes; ++l) r[g].T[k][l] = f(x.v[l / 2][l % 2])) break;
    switch (in.op) {
    D2(DAdd, X + Y)
    D2(DMul, X * Y)
    D3(DMad, X * Y + Z)
    D3(DFma, (VD{fmath::fma(X[0], Y[0], Z[0]), fmath::fma(X[1], Y[1], Z[1])}))
    D2(DDiv, X / Y)
    D1(DRcp, splat(1.0) / X)
    S1(DSqrt, fmath::sqrt)
    D1(DRsq, splat(1.0) / (VD{fmath::sqrt(X[0]), fmath::sqrt(X[1])}))
    D2(DMin, vsel((Y < X) | (X != X), Y, X))
    D2(DMax, vsel((Y > X) | (X != X), Y, X))
    S1(DFloor, fmath::floor_d)
    S1(DCeil, fmath::ceil_d)
    S1(DTrunc, fmath::trunc_d)
    S1(DRound, fmath::round_even_d)
    S1(DFract, fmath::fract_d)
    D1(DSign, vsel(X > VD{}, splat(1.0), vsel(X < VD{}, splat(-1.0), VD{})))
    FROM(F2D, f)
    FROM(I2D, i)
    FROM(U2D, u)
    CMP(DLt, <)
    CMP(DGe, >=)
    CMP(DEq, ==)
    CMP(DNe, !=)
    TO(D2F, f, static_cast<float>)
    TO(D2I, i, fmath::d2i)
    TO(D2U, u, fmath::d2u)
    default: break;
    }
#undef EACH
#undef RESULT
#undef X
#undef Y
#undef Z
#undef D1
#undef D2
#undef D3
#undef S1
#undef CMP
#undef FROM
#undef TO
}

// A component of the result can be written before the later ones are computed: no later one reads it
bool can_direct(const DInst& d) {
    const OpClass c = op_info(d.op).cls;
    if (d.d.kind != kDReg || d.d.sat || is_interp(d.op) || (c != OpClass::kF && c != OpClass::kI && c != OpClass::kAny)) return false;
    if (d.op == Op::kDp2 || d.op == Op::kDp3 || d.op == Op::kDp4) return true; // all read before the first write
    for (const DSrc& s : d.s) {
        if (s.kind != kSReg || s.idx != d.d.idx || s.mod) continue;
        for (uint32_t k = 0; k < 4; ++k)
            for (uint32_t w = 0; w < k; ++w)
                if ((d.d.mask >> k & 1) && (d.d.mask >> w & 1) && s.swz[k] == w) return false;
    }
    return true;
}

uint32_t f2u(float f) {
    if (!(f > 0.0f)) return 0;
    if (f >= 4294967296.0f) return 0xffffffffu;
    return static_cast<uint32_t>(f);
}

} // namespace

Program* create(const Module& m) {
    Program* p = gpu::make<Program>();
    if (!p) return nullptr;
    Info& inf = p->info;
    inf.stage = m.stage, inf.temps = m.temps, inf.early_depth = m.early_depth, inf.color0_all = m.color0_all;
    inf.per_sample = per_sample(m);
    inf.inputs = static_cast<uint32_t>(m.inputs.size()), inf.outputs = static_cast<uint32_t>(m.outputs.size());
    for (uint32_t k = 0; k < 3; ++k) inf.local_size[k] = m.local_size[k];
    inf.shared_bytes = m.shared_bytes;
    inf.gs_in = m.gs_in, inf.gs_out = m.gs_out, inf.gs_max_vertices = m.gs_max_vertices, inf.gs_invocations = m.gs_invocations;
    inf.vertices = m.stage == Stage::kGeometry ? gs_prim_vertices(m.gs_in) : vertex_arrays(m.stage) ? kMaxPatchVertices : 1;
    inf.patch_vertices = m.patch_vertices, inf.domain = m.domain, inf.spacing = m.spacing, inf.ccw = m.ccw, inf.point_mode = m.point_mode;
    p->ins.append(m.inputs.data(), m.inputs.size());
    p->outs.append(m.outputs.data(), m.outputs.size());
    p->imm.append(m.imm.data(), m.imm.size());
    uint32_t base = static_cast<uint32_t>(m.imm.size() / 4);
    for (const ConstBuf& c : m.cbufs) {
        p->cbs.push({c.binding, base, c.vec4s});
        base += c.vec4s;
    }
    p->uni_vec4s = base;
    for (const Io& o : m.outputs) inf.writes_depth |= o.sem == Sem::kDepth;
    inf.straight = true;
    bool ok = p->code.resize(m.code.size());
    for (size_t pc = 0; ok && pc < m.code.size(); ++pc) {
        const Inst& in = m.code[pc];
        DInst& d = p->code[pc];
        if (in.op >= Op::kCount) {
            ok = false;
            break;
        }
        const OpInfo& oi = op_info(in.op);
        d.op = in.op, d.unit = in.unit, d.target = in.target, d.atom = in.atom;
        for (int k = 0; k < 3; ++k) d.offset[k] = in.offset[k];
        const bool img = in.op == Op::kLdImg || in.op == Op::kStImg || in.op == Op::kAtomImg;
        if (img) {
            for (const Image& im : m.images)
                if (im.unit == in.unit) d.ret = im.ret;
        } else {
            for (const Sampler& s : m.samplers)
                if (s.unit == in.unit) d.ret = s.ret;
        }
        const bool mods = float_mods(in.op);
        uint8_t fm = in.dst.mask & kMaskAll;
        if (in.op == Op::kDp2) fm = 0x3;
        else if (in.op == Op::kDp3) fm = 0x7;
        else if (in.op == Op::kDp4 || oi.cls == OpClass::kTex) fm = 0xf;
        else if (in.op == Op::kIf || in.op == Op::kKill || in.op == Op::kVoteAny) fm = 0x1;
        for (uint8_t i = 0; i < 3; ++i) {
            ok = ok && decode_src(m, *p, i < oi.srcs ? in.src[i] : Src{}, mods, d.s[i]);
            d.fm[i] = d.s[i].kind == kSNone ? 0 : fm;
            // memory ops: address or coordinates, then the stored data (destination mask) or atomic operands
            if (oi.cls == OpClass::kMem && d.s[i].kind != kSNone)
                d.fm[i] = i == 0 ? (img ? 0xf : 0x1) : (in.op == Op::kStG || in.op == Op::kStS) ? fm : img && in.op == Op::kStImg ? 0xf : 0x1;
        }
        if (oi.cls == OpClass::kD) {
            d.dbl = static_cast<uint8_t>((fm & 3) | (in.dst.sat ? kDSat : 0));
            for (uint8_t i = 0; i < oi.srcs && double_sources(in.op); ++i) {
                const uint8_t sw = double_swizzle(in.src[i].swizzle);
                for (uint8_t c = 0; c < 4; ++c) d.s[i].swz[c] = swz_comp(sw, c);
                d.fm[i] = double_words(fm), d.dmod[i] = static_cast<uint8_t>((in.src[i].abs ? kModAbs : 0) | (in.src[i].neg ? kModNeg : 0));
            }
        }
        if (is_interp(in.op)) d.fm[1] = in.op == Op::kInterpC ? 0 : in.op == Op::kInterpS ? 0x1 : 0x3;
        const bool st_op = in.op == Op::kStG || in.op == Op::kStS || in.op == Op::kStImg;
        if (oi.cls != OpClass::kCtl) ok = ok && decode_dst(m, *p, in.dst, float_result(in.op), d.d) && (st_op || d.d.kind != kDNone);
        if (double_result(in.op)) d.d.mask = double_words(fm);
        d.direct = can_direct(d);
        inf.straight &= oi.cls != OpClass::kCtl && !st_op && in.op != Op::kAtomG && in.op != Op::kAtomS && in.op != Op::kAtomImg;
        inf.barrier |= in.op == Op::kBarrier;
        inf.stores |= in.op == Op::kStG || in.op == Op::kStImg || in.op == Op::kAtomG || in.op == Op::kAtomImg;
        inf.kills |= in.op == Op::kKill;
        inf.derivs |= in.op == Op::kDdx || in.op == Op::kDdy || in.op == Op::kTex || in.op == Op::kTxb || in.op == Op::kTxp ||
                     in.op == Op::kLodq;
    }
    if (m.stage != Stage::kFragment) inf.derivs = false;
    if (m.stage == Stage::kTessCtrl) inf.straight = false; // outputs are stores
    ok = ok && p->pass.resize(inf.outputs);
    for (uint32_t& i : p->pass) i = kNone;
    inf.pass = ok;
    for (const DInst& d : p->code) {
        const DSrc& s = d.s[0];
        const uint32_t i = s.idx - m.temps, o = d.d.idx - m.temps - inf.inputs * inf.vertices;
        inf.pass = inf.pass && d.op == Op::kMov && s.kind == kSReg && !s.mod && i < inf.inputs && d.d.kind == kDReg && !d.d.sat && o < inf.outputs &&
                   d.d.mask == kMaskAll && s.swz[0] == 0 && s.swz[1] == 1 && s.swz[2] == 2 && s.swz[3] == 3;
        if (inf.pass) p->pass[o] = i;
    }
    for (uint32_t i : p->pass) inf.pass = inf.pass && i != kNone;
    if (!ok || !link_cf(*p) || p->code.failed() || p->ins.failed() || p->outs.failed() || p->imm.failed() ||
        p->cbs.failed()) {
        gpu::destroy(p);
        return nullptr;
    }
    return p;
}

void destroy(Program* p) { gpu::destroy(p); }

const Info& info(const Program* p) { return p->info; }
const Io& input(const Program* p, uint32_t i) { return p->ins[i]; }
const Io& output(const Program* p, uint32_t i) { return p->outs[i]; }

uint32_t find_output(const Program* p, Sem sem, uint8_t index) {
    for (uint32_t o = 0; o < p->info.outputs; ++o)
        if (p->outs[o].sem == sem && p->outs[o].index == index) return o;
    return ~0u;
}

uint32_t pass_input(const Program* p, uint32_t output) { return p->pass[output]; }

bool Machine::bind(const Program* p) {
    p_ = p;
    const Info& inf = p->info;
    inputs_ = inf.inputs, in_base_ = inf.temps, out_base_ = inf.temps + inf.inputs * inf.vertices;
    if (!file_.resize(size_t{out_base_ + inf.outputs} * kGroups) || !uni_.resize(size_t{p->uni_vec4s} * 4) ||
        !stack_.resize(p->depth ? p->depth : 1))
        return false;
    for (Reg& r : file_) r = Reg{};
    for (size_t i = 0; i < uni_.size(); ++i) uni_[i] = i < p->imm.size() ? p->imm[i] : 0;
    return true;
}

void Machine::set_cbuf(uint16_t binding, const uint8_t* bytes, uint64_t n) {
    const Program::Cb* cb = find_cb(*p_, binding);
    if (!cb) return;
    uint8_t* dst = reinterpret_cast<uint8_t*>(uni_.data() + size_t{cb->base} * 4);
    const uint64_t cap = uint64_t{cb->vec4s} * 16, k = bytes ? (n < cap ? n : cap) : 0;
    for (uint64_t i = 0; i < k; ++i) dst[i] = bytes[i];
    for (uint64_t i = k; i < cap; ++i) dst[i] = 0;
}

uint32_t Machine::run(uint32_t lanes, bool quad) {
    start(lanes, quad, false);
    resume();
    return s_.lanes & ~s_.killed;
}

void Machine::start(uint32_t lanes, bool quad, bool barriers) {
    s_ = {};
    s_.lanes = s_.exec = lanes & ((1u << kRunLanes) - 1), s_.quad = quad, s_.barriers = barriers;
    s_.ng = 1;
    while (s_.ng < kGroups && s_.exec >> (kLanes * s_.ng)) ++s_.ng;
    s_.done = ~s_.exec;
    for (uint32_t o = 0; o < p_->info.outputs; ++o)
        for (uint32_t g = 0; g < s_.ng; ++g) *out(o, g) = Reg{};
    if (!s_.exec) s_.pc = static_cast<uint32_t>(p_->code.size());
    executed_ = 0;
}

bool Machine::fork(Context& c) const {
    c.s = s_;
    return c.file.copy_from(file_) && c.stack.copy_from(stack_);
}

void Machine::swap(Context& c) {
    const State s = s_;
    s_ = c.s, c.s = s;
    Vec<Reg> f(static_cast<Vec<Reg>&&>(file_));
    file_ = static_cast<Vec<Reg>&&>(c.file);
    c.file = static_cast<Vec<Reg>&&>(f);
    Vec<Frame> k(static_cast<Vec<Frame>&&>(stack_));
    stack_ = static_cast<Vec<Frame>&&>(c.stack);
    c.stack = static_cast<Vec<Frame>&&>(k);
}

bool Machine::resume() {
    const Program& P = *p_;
    Reg* const R = file_.data();
    const uint32_t* const U = uni_.data();
    uint32_t exec = s_.exec, done = s_.done, killed = s_.killed;
    Frame* const st = stack_.data();
    uint32_t sp = s_.sp, loop = s_.loop, n = s_.n, pc = s_.pc;
    const bool quad = s_.quad;
    const PatchMem pm{patch_, patch_vtx_, P.info.outputs};
    const DInst* const code = P.code.data();
    const uint32_t len = static_cast<uint32_t>(P.code.size());
    const uint32_t ng = s_.ng, full = static_cast<uint32_t>((uint64_t{1} << (kLanes * ng)) - 1);
    bool waiting = false;
    V ta[kGroups], tb[kGroups], tc[kGroups], r[kGroups];
    Opd a, b, c;
    VU* out = nullptr;

#define F1 fetch(in.s[0], in.fm[0], ng, R, U, pm, ta, a)
#define F2 F1, fetch(in.s[1], in.fm[1], ng, R, U, pm, tb, b)
#define F3 F2, fetch(in.s[2], in.fm[2], ng, R, U, pm, tc, c)
// Every written component of every group: X, Y, Z are the operands, O the result
#define EACH(...)                                                                                                      \
    for (uint32_t k = 0; k < 4; ++k)                                                                                   \
        if (dm >> k & 1)                                                                                               \
            for (uint32_t g = 0; g < ng; ++g) { VU& O = out[k + 4 * g]; __VA_ARGS__; }
#define X a.p[k][g * a.step]
#define Y b.p[k][g * b.step]
#define Z c.p[k][g * c.step]
#define FV(x) reinterpret_cast<const VF&>(x)
#define IV(x) reinterpret_cast<const VI&>(x)
#define UV(x) reinterpret_cast<VU>(x)
#define VOP1(name, expr) case Op::k##name: F1; EACH(const VU x = X; O = UV(expr)) break;
#define VOP2(name, expr) case Op::k##name: F2; EACH(const VU x = X; const VU y = Y; O = UV(expr)) break;
// Per lane for functions without a vector form
#define LANES(T, expr) V t; for (uint32_t l = 0; l < kLanes; ++l) t.T[0][l] = expr; O = t.vu[0]
#define OP1(name, T, expr) case Op::k##name: F1; EACH(V v; v.vu[0] = X; LANES(T, expr)) break;
#define OP2(name, T, expr) case Op::k##name: F2; EACH(V v; v.vu[0] = X; v.vu[1] = Y; LANES(T, expr)) break;
#define XF v.f[0][l]
#define YF v.f[1][l]
#define XI v.i[0][l]
#define YI v.i[1][l]
#define XU v.u[0][l]
#define YU v.u[1][l]
#define COND(m) for (uint32_t k = 0; k < ng * kLanes; ++k) m |= (reinterpret_cast<const uint32_t*>(&a.p[0][k / kLanes * a.step])[k % kLanes] ? 1u : 0u) << k

    while (pc < len) {
        const DInst& in = code[pc];
        const uint32_t dm = in.d.mask;
        ++n;
        const bool direct = in.direct && exec == full;
        out = direct ? reinterpret_cast<VU*>(R + in.d.idx * kGroups) : r->vu;
        switch (in.op) {
        case Op::kNop: ++pc; continue;
        VOP1(Mov, x)
        case Op::kSel: F3; EACH(const VU x = X; const VU y = Y; const VU z = Z; O = vsel(x != splat(0u), y, z)) break;
        VOP2(Add, FV(x) + FV(y))
        VOP2(Mul, FV(x) * FV(y))
        case Op::kMad: F3; EACH(const VU x = X; const VU y = Y; const VU z = Z; O = UV(FV(x) * FV(y) + FV(z))) break;
        VOP2(Div, FV(x) / FV(y))
        case Op::kDp2:
        case Op::kDp3:
        case Op::kDp4: {
            F2;
            const uint32_t nc = in.op == Op::kDp2 ? 2 : in.op == Op::kDp3 ? 3 : 4;
            for (uint32_t g = 0; g < ng; ++g) {
                VF s = FV(a.p[0][g * a.step]) * FV(b.p[0][g * b.step]);
                for (uint32_t k = 1; k < nc; ++k) s += FV(a.p[k][g * a.step]) * FV(b.p[k][g * b.step]);
                for (uint32_t k = 0; k < 4; ++k)
                    if (dm >> k & 1) out[k + 4 * g] = UV(s);
            }
            break;
        }
        VOP2(Min, vmin(FV(x), FV(y)))
        VOP2(Max, vmax(FV(x), FV(y)))
        VOP1(Rcp, splat(1.0f) / FV(x))
        OP1(Rsq, f, fmath::rsqrt(XF))
        OP1(Sqrt, f, fmath::sqrt(XF))
        OP1(Exp2, f, fmath::exp2(XF))
        OP1(Log2, f, fmath::log2(XF))
        OP2(Pow, f, fmath::pow(XF, YF))
        OP1(Sin, f, fmath::sin(XF))
        OP1(Cos, f, fmath::cos(XF))
        OP1(Floor, f, fmath::floor(XF))
        OP1(Ceil, f, fmath::ceil(XF))
        OP1(Fract, f, fmath::fract(XF))
        OP1(Trunc, f, fmath::trunc(XF))
        OP1(Round, f, fmath::round_even(XF))
        OP1(Sign, f, XF > 0.0f ? 1.0f : XF < 0.0f ? -1.0f : 0.0f)
        case Op::kDdx:
            F1;
            EACH(const VF x = FV(X); const float d0 = quad ? x[1] - x[0] : 0.0f; const float d1 = quad ? x[3] - x[2] : 0.0f;
                 O = UV((VF{d0, d0, d1, d1})))
            break;
        case Op::kDdy:
            F1;
            EACH(const VF x = FV(X); const float d0 = quad ? x[2] - x[0] : 0.0f; const float d1 = quad ? x[3] - x[1] : 0.0f;
                 O = UV((VF{d0, d1, d0, d1})))
            break;
        VOP2(Slt, FV(x) < FV(y))
        VOP2(Sle, FV(x) <= FV(y))
        VOP2(Seq, FV(x) == FV(y))
        VOP2(Sne, FV(x) != FV(y))
        VOP2(Sge, FV(x) >= FV(y))
        VOP2(Sgt, FV(x) > FV(y))
        VOP2(IAdd, x + y)
        VOP2(ISub, x - y)
        VOP2(IMul, x * y)
        VOP1(INeg, splat(0u) - x)
        VOP1(IAbs, vsel(IV(x) < VI{}, splat(0u) - x, x))
        VOP2(IMin, vsel(IV(x) < IV(y), x, y))
        VOP2(IMax, vsel(IV(x) > IV(y), x, y))
        VOP2(UMin, vsel(x < y, x, y))
        VOP2(UMax, vsel(x > y, x, y))
        OP2(IDiv, i, !YI ? 0 : (YI == -1 ? static_cast<int32_t>(0u - XU) : XI / YI))
        OP2(UDiv, u, YU ? XU / YU : 0u)
        OP2(IMod, i, (!YI || YI == -1) ? 0 : XI % YI)
        OP2(UMod, u, YU ? XU % YU : 0u)
        OP2(Shl, u, XU << (YU & 31))
        OP2(IShr, i, XI >> (YU & 31))
        OP2(UShr, u, XU >> (YU & 31))
        VOP2(And, x & y)
        VOP2(Or, x | y)
        VOP2(Xor, x ^ y)
        VOP1(Not, ~x)
        VOP2(ILt, IV(x) < IV(y))
        VOP2(IGe, IV(x) >= IV(y))
        VOP2(IEq, x == y)
        VOP2(INe, x != y)
        VOP2(ULt, x < y)
        VOP2(UGe, x >= y)
        VOP1(I2F, __builtin_convertvector(IV(x), VF))
        OP1(U2F, f, static_cast<float>(XU))
        OP1(F2I, i, f2i(XF))
        OP1(F2U, u, f2u(XF))
        case Op::kInterpC:
        case Op::kInterpS:
        case Op::kInterpO: {
            F2;
            for (group_ = 0; group_ < ng; ++group_) {
                Reg v = R[in.s[0].idx * kGroups + group_];
                V at;
                gather(b, group_, at);
                if (interp_) interp_(interp_user_, in.op, in.s[0].idx - in_base_, in.op == Op::kInterpC ? nullptr : &at.r, &v);
                for (uint32_t k = 0; k < 4; ++k)
                    for (uint32_t l = 0; l < kLanes; ++l) r[group_].u[k][l] = v.v[in.s[0].swz[k]][l];
            }
            break;
        }
        case Op::kTex:
        case Op::kTxb:
        case Op::kTxl:
        case Op::kTxp:
        case Op::kTxd:
        case Op::kTxf:
        case Op::kTxs:
        case Op::kTg4:
        case Op::kLodq: {
            F3;
            for (group_ = 0; group_ < ng; ++group_) {
                const uint32_t e = exec >> (kLanes * group_) & kAllLanes;
                if (!tex_ || !e) {
                    r[group_].r = Reg{};
                    continue;
                }
                V x, y, z;
                gather(a, group_, x), gather(b, group_, y), gather(c, group_, z);
                const TexReq q{in.op, in.unit, in.target, in.ret, e, quad, {&x.r, &y.r, &z.r}, &r[group_].r, in.offset};
                tex_(tex_user_, q);
            }
            break;
        }
        case Op::kIf: {
            F1;
            uint32_t t = 0;
            COND(t);
            st[sp++] = {exec, exec & ~t, 0, 0};
            exec &= t;
            if (!exec) {
                pc = in.jump;
                continue;
            }
            ++pc;
            continue;
        }
        case Op::kElse:
            exec = st[sp - 1].alt;
            if (!exec) {
                pc = in.jump;
                continue;
            }
            ++pc;
            continue;
        case Op::kEndIf:
            exec = st[--sp].saved & ~done;
            if (loop) exec &= ~(st[loop - 1].alt | st[loop - 1].cont);
            if (!exec) {
                pc = in.close;
                continue;
            }
            ++pc;
            continue;
        case Op::kLoop:
            st[sp++] = {exec, 0, 0, loop};
            loop = sp;
            ++pc;
            continue;
        case Op::kEndLoop: {
            Frame& f = st[sp - 1];
            exec = (exec | f.cont) & ~done;
            f.cont = 0;
            if (exec && n <= kBudget) {
                pc = in.jump + 1;
                continue;
            }
            // Over budget: lanes about to iterate are terminated; no instruction runs twice after this
            killed |= exec, done |= exec;
            exec = f.saved & ~done;
            loop = f.loop;
            --sp;
            if (!exec) {
                pc = in.close;
                continue;
            }
            ++pc;
            continue;
        }
        case Op::kBreak:
            st[loop - 1].alt |= exec;
            exec = 0;
            pc = in.close;
            continue;
        case Op::kCont:
            st[loop - 1].cont |= exec;
            exec = 0;
            pc = in.close;
            continue;
        case Op::kKill: {
            uint32_t t = exec;
            if (in.s[0].kind != kSNone) {
                F1;
                t = 0;
                COND(t);
                t &= exec;
            }
            killed |= t, done |= t, exec &= ~t;
            pc = exec ? pc + 1 : in.close;
            continue;
        }
        case Op::kRet:
            done |= exec;
            exec = 0;
            pc = in.close;
            continue;
        case Op::kBarrier:
            ++pc;
            if (s_.barriers) {
                waiting = true;
                goto out;
            }
            continue;
        case Op::kVoteAny: {
            F1;
            uint32_t t = 0;
            COND(t);
            EACH(O = splat(t & exec ? ~0u : 0u))
            break;
        }
        case Op::kEmit:
        case Op::kEndPrim:
            if (emit_) emit_(emit_user_, exec, in.op == Op::kEndPrim, in.unit);
            ++pc;
            continue;
        case Op::kLdG:
        case Op::kLdS:
        case Op::kLdImg:
        case Op::kAtomG:
        case Op::kAtomS:
        case Op::kAtomImg:
        case Op::kStG:
        case Op::kStS:
        case Op::kStImg: {
            F3;
            for (group_ = 0; group_ < ng; ++group_) {
                const uint32_t e = exec >> (kLanes * group_) & kAllLanes;
                r[group_].r = Reg{};
                if (!mem_ || !e) continue;
                V x, y, z;
                gather(a, group_, x), gather(b, group_, y), gather(c, group_, z);
                const MemReq q{in.op, in.unit, in.target, in.ret, in.atom, static_cast<uint8_t>(dm), e, {&x.r, &y.r, &z.r}, &r[group_].r};
                mem_(mem_user_, q);
            }
            if (in.d.kind == kDNone) {
                ++pc;
                continue;
            }
            break;
        }
        default:
            if (!in.dbl) {
                ++pc;
                continue;
            }
            F3;
            doubles(in, a, b, c, ng, r);
        }
        if (!direct) store(in.d, r, exec, ng, R, pm);
        ++pc;
    }
out:
#undef F1
#undef F2
#undef F3
#undef EACH
#undef X
#undef Y
#undef Z
#undef FV
#undef IV
#undef UV
#undef VOP1
#undef VOP2
#undef LANES
#undef OP1
#undef OP2
#undef XF
#undef YF
#undef XI
#undef YI
#undef XU
#undef YU
#undef COND
    s_.exec = exec, s_.done = done, s_.killed = killed, s_.sp = sp, s_.loop = loop, s_.n = n, s_.pc = pc;
    executed_ = n;
    return !waiting;
}

} // namespace gpu::shader::interp
