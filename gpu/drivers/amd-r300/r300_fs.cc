// amd-r300: fragment shaders of the shader IR as programs of the R300 to R500 pixel shader (US)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

// The IR runs in program order into halves of ALU instructions on virtual registers: each component of an IR register
// refers to the component of a virtual register, a constant or an inline value that holds it. Branches are
// if-converted: writes that outlive their branch select between old and new value with the branch's 0 / 1
// predicate. Booleans are 0.0 / 1.0. The halves are grouped into indirection levels and paired, then registers are
// allocated by live range (r3xx US_*_INST, r5xx 8).

#include "drivers/amd-r300/r300_fs.h"

namespace fb::r300::fs {

namespace {

namespace S = gpu::shader;
using S::Op;

constexpr uint32_t kNone = ~0u;
constexpr float kTwoPi = 6.28318530717958647692f;

// A component: of virtual register or constant `index`, or inline (comp 4: 0, 5: 0.5, 6: 1)
enum File : uint8_t { kV, kC, kInl };
struct CRef {
    uint8_t file = kInl, comp = 4;
    uint32_t index = 0;
    bool reg() const { return file != kInl; }
    bool operator==(const CRef&) const = default;
};
constexpr CRef inl(uint8_t c) { return {kInl, c, 0}; }
constexpr CRef vref(uint32_t v, uint8_t c) { return {kV, c, v}; }

// Value types: booleans are 0.0 or 1.0, kAny is a zero of either
enum Ty : uint8_t { kAny, kFloat, kBool };
struct Loc {
    CRef r;
    uint8_t ty = kAny;
};

// Input of a vector operation: the reference of every result component, one modifier
struct Vs {
    CRef c[4];
    uint8_t mod = us::kNop;
};
Vs splat(CRef r, uint8_t mod = us::kNop) {
    Vs v;
    for (CRef& c : v.c) c = r;
    v.mod = mod;
    return v;
}
uint8_t neg_mod(uint8_t m) { return m == us::kNop ? us::kNeg : m == us::kNeg ? us::kNop : m == us::kAbs ? us::kNab : us::kAbs; }
Vs negate(Vs v) { return v.mod = neg_mod(v.mod), v; }
Vs nab(Vs v) { return v.mod = us::kNab, v; } // -|x|

// Halves and texture instructions on virtual registers
struct HArg {
    uint8_t kind = us::kZero; // us::kTemp: virtual register, us::kConst: constant
    uint32_t index = 0;
    uint8_t swz = us::kRgb, mod = us::kNop;
    uint16_t sel = 0;
};
struct HHalf {
    bool on = false;
    us::Op op = us::kMad;
    HArg a, b, c;
    uint32_t dst = kNone;
    uint8_t wmask = 0, omask = 0, target = 0;
    bool clamp = false, out = false, wout = false;
    bool effect() const { return dst != kNone || out || wout; }
    struct Args {
        const HArg* p[3];
        const HArg* const* begin() const { return p; }
        const HArg* const* end() const { return p + 3; }
    };
    Args args() const { return {{&a, &b, &c}}; }
};
struct HInst {
    bool tex = false;
    bool locked = false; // the halves work together (DP4, SOP)
    HHalf h[2];          // RGB, alpha
    uint8_t top = 0, unit = 0;
    bool unscaled = false;
    uint32_t src = kNone, dst = kNone;
};

// Components an argument reads of its register
uint8_t arg_comps(const HArg& a, bool alpha, bool r500) {
    if (a.kind != us::kTemp) return 0;
    if (a.swz == us::kSwzAny) {
        uint8_t m = 0;
        for (int k = 0; k < (alpha ? 1 : 3); ++k)
            if ((a.sel >> (3 * k) & 7) < 4) m |= static_cast<uint8_t>(1u << (a.sel >> (3 * k) & 7));
        return m;
    }
    (void)r500;
    if (alpha) return static_cast<uint8_t>(1u << (a.swz == us::kAaa ? 3 : a.swz == us::kRgb ? 0 : a.swz - 1));
    switch (a.swz) {
    case us::kRgb: case us::kGbr: case us::kBrg: return 7;
    case us::kAaa: return 8;
    default: return static_cast<uint8_t>(1u << (a.swz - 1));
    }
}

struct Compiler {
    const S::Module& m;
    const Key& key;
    Program& out;
    const char* why = nullptr;
    bool ok = true; // allocations
    gpu::Vec<HInst> code;
    uint32_t vregs = 0;
    gpu::Vec<Loc> temp, outl;       // IR temps and outputs, four each
    gpu::Vec<uint32_t> in_vreg;     // of IR inputs, kNone until read
    gpu::Vec<CRef> in_lin;          // noperspective input components times 1 / w, inline until read
    gpu::Vec<uint32_t> input_vreg;  // of out.inputs
    gpu::Vec<uint32_t> last_read;   // IR temp component: last instruction reading it
    gpu::Vec<uint32_t> sect_end;    // IR instruction: end of the innermost branch section holding it
    struct Pred {
        CRef p, cond, parent;
        bool has_parent;
    };
    gpu::Vec<Pred> preds;
    CRef wpos[4], fbuf[2], pt[2];
    bool have_fbuf = false, have_pt = false;
    bool have_wpos = false;

    Compiler(const S::Module& mod, const Key& k, Program& o) : m(mod), key(k), out(o) {}

    bool fail(const char* w) {
        if (!why) why = w;
        return false;
    }
    uint32_t vreg() { return vregs++; }
    void push(const HInst& i) { ok &= code.push(i); }

    // --- constants ---
    uint32_t const_slot(const Const& c) {
        for (uint32_t i = 0; i < out.consts.size(); ++i) {
            const Const& o = out.consts[i];
            if (o.kind == c.kind && o.unit == c.unit && o.buf == c.buf && o.index == c.index && !__builtin_memcmp(o.imm, c.imm, sizeof(c.imm)))
                return i;
        }
        ok &= out.consts.push(c);
        return out.consts.size() - 1u;
    }
    CRef special(ConstKind k, uint8_t unit, uint8_t comp) {
        Const c;
        c.kind = k, c.unit = unit;
        return {kC, comp, const_slot(c)};
    }
    // A float, inline where the hardware has it
    CRef fconst(float v) {
        if (v == 0.0f && !__builtin_signbit(v)) return inl(4);
        if (v == 0.5f) return inl(5);
        if (v == 1.0f) return inl(6);
        Const c;
        c.imm[0] = c.imm[1] = c.imm[2] = c.imm[3] = v;
        return {kC, 0, const_slot(c)};
    }
    Vs fsplat(float v) {
        if (v < 0.0f && (v == -0.5f || v == -1.0f)) return splat(fconst(-v), us::kNeg);
        return splat(fconst(v));
    }

    // --- reading IR operands ---
    Loc input(uint32_t i, uint8_t comp) {
        const S::Io& io = m.inputs[i];
        if (io.sem == S::Sem::kFragCoord && comp < 2 && key.fbuf_xy) return fbuf_input(comp);
        if (io.sem == S::Sem::kFragCoord && comp < 2 && key.pt_xy) return pt_input(comp);
        if (io.sem == S::Sem::kFragCoord) return out.frag_xy |= comp < 2, wpos_input(comp);
        if (io.sem != S::Sem::kColor && io.sem != S::Sem::kTexCoord && io.sem != S::Sem::kGeneric && io.sem != S::Sem::kFog &&
            io.sem != S::Sem::kPointCoord && io.sem != S::Sem::kClipDist)
            return fail("fragment shader input"), Loc{};
        // noperspective colours times w would leave the colour range of the interpolators
        if (io.sample || (io.interp == S::Interp::kNoPerspective && io.sem == S::Sem::kColor)) return fail("interpolation qualifier"), Loc{};
        if (in_vreg[i] == kNone) {
            in_vreg[i] = vreg();
            Input in;
            in.io = static_cast<uint8_t>(i);
            ok &= out.inputs.push(in) && input_vreg.push(in_vreg[i]);
        }
        for (uint32_t k = 0; k < out.inputs.size(); ++k)
            if (out.inputs[k].io == i) out.inputs[k].mask |= static_cast<uint8_t>(1u << comp);
        if (io.interp == S::Interp::kNoPerspective) { // the vertex stage wrote it times w
            CRef& l = in_lin[i * 4u + comp];
            if (!l.reg()) {
                const CRef rw = wpos_input(3).r;
                Vs a;
                a.c[comp] = vref(in_vreg[i], comp);
                l = res(us::kMad, static_cast<uint8_t>(1u << comp), false, a, splat(rw), splat(inl(4))).c[comp];
            }
            return {l, kFloat};
        }
        return {vref(in_vreg[i], comp), kFloat};
    }
    // The RS's pixel position, integer and from the top left (UNVERIFIED, as D3D9 VPOS): centre, origin of gl_FragCoord
    Loc fbuf_input(uint8_t comp) {
        if (!have_fbuf) {
            have_fbuf = true;
            const uint32_t v = vreg();
            Input in;
            in.io = kFbufXy, in.mask = 3;
            ok &= out.inputs.push(in) && input_vreg.push(v);
            Vs xy, scale, off;
            for (uint8_t k = 0; k < 2; ++k)
                xy.c[k] = vref(v, k), scale.c[k] = special(ConstKind::kFbufXy, 0, k), off.c[k] = special(ConstKind::kFbufXy, 0, k + 2u);
            const Vs r = res(us::kMad, 3, false, xy, scale, off);
            fbuf[0] = r.c[0], fbuf[1] = r.c[1];
        }
        return {fbuf[comp], kFloat};
    }
    // gl_FragCoord.xy of a point: the centre plus (S - 0.5, T - 0.5) times the GA's size, at the pixel centre
    Loc pt_input(uint8_t comp) {
        if (!have_pt) {
            have_pt = true;
            auto one = [](CRef c, uint8_t mod = us::kNop) {
                Vs v;
                v.c[0] = c, v.mod = mod;
                return v;
            };
            auto add_input = [&](uint8_t io, uint8_t mask) {
                const uint32_t v = vreg();
                Input in;
                in.io = io, in.mask = mask;
                ok &= out.inputs.push(in) && input_vreg.push(v);
                return v;
            };
            auto floor = [&](CRef x) { return res1(us::kMad, one(res1(us::kFrc, one(x)), us::kNeg), one(inl(6)), one(x)); };
            const uint32_t st = add_input(kPtSt, 3);
            CRef size = special(ConstKind::kPointXy, 0, 0);
            if (key.pt_xy == 2) { // the GA's half size: subpixels rounded to nearest, clamped to GA_POINT_MINMAX
                const uint32_t ps = add_input(kPtSize, 1);
                CRef h = floor(res1(us::kMad, one(vref(ps, 0)), one(fconst(8.0f)), one(inl(5))));
                h = res1(us::kMax, one(h), one(special(ConstKind::kPointXy, 0, 2)));
                h = res1(us::kMin, one(h), one(special(ConstKind::kPointXy, 0, 3)));
                size = res1(us::kMad, one(h), one(fconst(0.125f)), one(inl(4)));
            }
            const CRef sy = res1(us::kMad, one(size), one(special(ConstKind::kPointXy, 0, 1)), one(inl(4)));
            for (uint8_t k = 0; k < 2; ++k) {
                const CRef sz = k ? sy : size, c = wpos_input(k).r;
                const CRef base = res1(us::kMad, one(sz), one(fconst(-0.5f)), one(c)); // centre - size / 2
                const CRef x = res1(us::kMad, one(vref(st, k)), one(sz), one(base));
                pt[k] = res1(us::kMad, one(floor(x)), one(inl(6)), one(inl(5)));
            }
        }
        return {pt[comp], kFloat};
    }
    // Window position of the interpolated clip position: (xyz / w) * scale + offset, 1 / w
    Loc wpos_input(uint8_t comp) {
        if (!have_wpos) {
            have_wpos = true;
            const uint32_t v = vreg();
            Input in;
            in.io = kWpos, in.mask = 15;
            ok &= out.inputs.push(in) && input_vreg.push(v);
            const CRef rw = scalar(us::kRcp, vref(v, 3), us::kNop);
            Vs pos;
            for (uint8_t k = 0; k < 3; ++k) pos.c[k] = vref(v, k);
            Vs scale, off;
            for (uint8_t k = 0; k < 3; ++k) scale.c[k] = special(ConstKind::kWposScale, 0, k), off.c[k] = special(ConstKind::kWposOffset, 0, k);
            const Vs ws = res(us::kMad, 7, false, splat(rw), scale, splat(inl(4)));
            const Vs r = res(us::kMad, 7, false, pos, ws, off);
            for (uint8_t k = 0; k < 3; ++k) wpos[k] = r.c[k];
            wpos[3] = rw;
        }
        return {wpos[comp], kFloat};
    }
    Loc read(const S::Src& s, uint8_t comp) {
        switch (s.file) {
        case S::File::kTemp: return temp[s.index * 4u + comp];
        case S::File::kInput: return input(s.index, comp);
        case S::File::kConst: {
            Const c;
            c.kind = ConstKind::kCbuf, c.buf = s.buf, c.index = s.index;
            return {{kC, comp, const_slot(c)}, kFloat};
        }
        case S::File::kImm: {
            const uint32_t b = m.imm[s.index * 4u + comp];
            if (!b) return {inl(4), kAny};
            if (b == ~0u) return {inl(6), kBool};
            float f;
            __builtin_memcpy(&f, &b, 4);
            if (f == 0.5f) return {inl(5), kFloat};
            if (f == 1.0f) return {inl(6), kFloat};
            Const c;
            for (int k = 0; k < 4; ++k) __builtin_memcpy(&c.imm[k], &m.imm[s.index * 4u + k], 4);
            return {{kC, comp, const_slot(c)}, kFloat};
        }
        default: return fail("operand file"), Loc{};
        }
    }
    // The components in mask, Ty of them in ty (kBool only if all are booleans)
    Vs arg(const S::Src& s, uint8_t mask, uint8_t* ty = nullptr) {
        Vs v;
        uint8_t t = kAny;
        for (uint8_t k = 0; k < 4; ++k) {
            if (!(mask >> k & 1u)) continue;
            const Loc l = read(s, S::swz_comp(s.swizzle, k));
            v.c[k] = l.r;
            if (l.ty == kFloat || (l.ty == kBool && t == kFloat)) t = kFloat;
            else if (l.ty == kBool && t == kAny) t = kBool;
        }
        if (s.abs || s.neg) t = kFloat;
        v.mod = s.abs ? (s.neg ? us::kNab : us::kAbs) : (s.neg ? us::kNeg : us::kNop);
        if (ty) *ty = t;
        return v;
    }

    // --- halves ---
    static int r300_swz(const uint8_t* sel, uint8_t mask) {
        static constexpr uint8_t kPat[7][3] = {{0, 1, 2}, {0, 0, 0}, {1, 1, 1}, {2, 2, 2}, {3, 3, 3}, {1, 2, 0}, {2, 0, 1}};
        for (int p = 0; p < 7; ++p) {
            bool m = true;
            for (int k = 0; k < 3; ++k) m &= !(mask >> k & 1u) || sel[k] == kPat[p][k];
            if (m) return p;
        }
        return -1;
    }
    static uint8_t inl_kind(uint8_t c) { return c == 5 ? us::kHalf : c == 6 ? us::kOne : us::kZero; }
    // The argument of a half reading the references of its result components (alpha: c[3]); false if they are not
    // one input of the hardware
    bool make_arg(const Vs& v, uint8_t mask, bool alpha, HArg& a) const {
        uint8_t file = kInl, sel[3] = {7, 7, 7};
        uint32_t index = 0;
        bool mixed = false;
        for (uint8_t k = alpha ? 3 : 0; k < (alpha ? 4 : 3); ++k) {
            if (!(mask >> k & 1u)) continue;
            const CRef& c = v.c[k];
            if (c.reg()) {
                if (file != kInl && (c.file != file || c.index != index)) return false;
                file = c.file, index = c.index;
            }
            sel[alpha ? 0 : k] = c.comp;
        }
        a = {};
        a.mod = v.mod;
        uint8_t first = 7;
        for (uint8_t k = 0; k < 3; ++k) {
            if (sel[k] == 7) continue;
            if (first == 7) first = sel[k];
            mixed |= sel[k] != first || (file != kInl && sel[k] >= 4);
        }
        if (alpha) {
            if (file == kInl) return a.kind = inl_kind(sel[0]), true;
            a.kind = file == kV ? us::kTemp : us::kConst, a.index = index;
            a.swz = static_cast<uint8_t>(sel[0] == 3 ? uint32_t{us::kAaa} : us::kRrr + sel[0]);
            return true;
        }
        if (!mixed && file == kInl) return a.kind = inl_kind(first), true;
        if (key.r500) {
            a.kind = file == kInl ? us::kZero : file == kV ? us::kTemp : us::kConst, a.index = index, a.swz = us::kSwzAny;
            for (int k = 0; k < 3; ++k) a.sel |= static_cast<uint16_t>((sel[k] == 7 ? 4u : sel[k]) << (3 * k));
            return true;
        }
        if (file == kInl) return false;
        for (int k = 0; k < 3; ++k)
            if (sel[k] != 7 && sel[k] >= 4) return false;
        const int p = r300_swz(sel, mask);
        if (p < 0) return false;
        a.kind = file == kV ? us::kTemp : us::kConst, a.index = index, a.swz = static_cast<uint8_t>(p);
        return true;
    }
    bool half(us::Op op, uint32_t dst, int target, uint8_t mask, bool clamp, const Vs* s, uint32_t n, bool alpha, HHalf& h) const {
        h = {};
        h.on = true, h.op = op, h.clamp = clamp;
        if (target >= 0) h.out = true, h.target = static_cast<uint8_t>(target), h.omask = alpha ? 1 : mask;
        else h.dst = dst, h.wmask = alpha ? 1 : mask;
        HArg* a[3] = {&h.a, &h.b, &h.c};
        for (uint32_t j = 0; j < n; ++j)
            if (!make_arg(s[j], mask, alpha, *a[j])) return false;
        return true;
    }
    // A component-wise operation: the components whose inputs read one register each go together
    static uint32_t inputs_of(us::Op op) { return op == us::kFrc ? 1u : op == us::kMin || op == us::kMax ? 2u : 3u; }
    void vec(us::Op op, uint32_t dst, uint8_t mask, bool clamp, const Vs& a, const Vs& b, const Vs& c, int target = -1) {
        const Vs s[3] = {a, b, c};
        const uint32_t n = inputs_of(op);
        uint8_t left = mask;
        while (left) {
            uint8_t g = 0;
            for (uint8_t k = 0; k < 4; ++k) {
                if (!(left >> k & 1u)) continue;
                bool fits = true;
                for (uint32_t j = 0; j < n && g; ++j) {
                    const CRef& c = s[j].c[k];
                    if (!c.reg()) continue;
                    for (uint8_t o = 0; o < 4; ++o)
                        if ((g >> o & 1u) && s[j].c[o].reg() && (s[j].c[o].file != c.file || s[j].c[o].index != c.index)) fits = false;
                }
                if (fits) g |= static_cast<uint8_t>(1u << k);
            }
            left &= static_cast<uint8_t>(~g);
            if (g & 8u) {
                HInst i;
                half(op, dst, target, 8, clamp, s, n, true, i.h[1]);
                push(i);
            }
            const uint8_t r = g & 7u;
            if (!r) continue;
            HInst i;
            if (half(op, dst, target, r, clamp, s, n, false, i.h[0])) {
                push(i);
                continue;
            }
            for (uint8_t k = 0; k < 3; ++k) {
                if (!(r >> k & 1u)) continue;
                HInst c;
                half(op, dst, target, static_cast<uint8_t>(1u << k), clamp, s, n, false, c.h[0]);
                push(c);
            }
        }
    }
    // The result of a component-wise operation in a new register
    Vs res(us::Op op, uint8_t mask, bool clamp, const Vs& a, const Vs& b = Vs{}, const Vs& c = Vs{}) {
        const uint32_t d = vreg();
        Vs r;
        if (mask && !(mask & (mask - 1u))) { // one component: in x and w by turns, for the RGB and the alpha unit
            const uint8_t k = static_cast<uint8_t>(__builtin_ctz(mask)), j = scalar_alpha ? 3 : 0;
            scalar_alpha = !scalar_alpha;
            Vs s[3] = {a, b, c};
            for (Vs& v : s) v.c[j] = v.c[k];
            vec(op, d, static_cast<uint8_t>(1u << j), clamp, s[0], s[1], s[2]);
            r.c[k] = vref(d, j);
            return r;
        }
        vec(op, d, mask, clamp, a, b, c);
        for (uint8_t k = 0; k < 4; ++k) r.c[k] = vref(d, k);
        return r;
    }
    bool scalar_alpha = false;
    CRef res1(us::Op op, const Vs& a, const Vs& b = Vs{}, const Vs& c = Vs{}) { return res(op, 1, false, a, b, c).c[0]; }
    // ex2, ln2, rcp, rsq, sin, cos of one component, in the alpha unit
    CRef scalar(us::Op op, CRef c, uint8_t mod) {
        HInst i;
        HHalf& h = i.h[1];
        Vs v;
        v.c[3] = c, v.mod = mod;
        h.on = true, h.op = op, h.dst = vreg(), h.wmask = 1;
        make_arg(v, 8, true, h.a);
        push(i);
        return vref(h.dst, 3);
    }
    // R500 MDH / MDV: the top right or bottom left minus the top left pixel of the quad, in the component of the value
    // (A and C are src0 without selects); UNVERIFIED that bottom left is the next row in memory, as the reference's lanes
    CRef derivative(bool y, CRef c, uint8_t mod) {
        if (c.file != kV) return inl(4);
        HInst i;
        const bool alpha = c.comp == 3;
        HHalf& h = i.h[alpha ? 1 : 0];
        Vs v;
        v.c[c.comp] = c, v.mod = mod;
        h.on = true, h.op = y ? us::kMdv : us::kMdh, h.dst = vreg(), h.wmask = alpha ? 1u : static_cast<uint8_t>(1u << c.comp);
        make_arg(v, static_cast<uint8_t>(1u << c.comp), alpha, h.a);
        h.b.kind = us::kOne, h.b.mod = us::kNeg, h.c = h.a;
        push(i);
        return vref(h.dst, c.comp);
    }
    // DP3 or DP4 into component x of a new register
    CRef dot(us::Op op, Vs a, Vs b) {
        Vs* ab[2] = {&a, &b};
        for (Vs* v : ab) {
            HArg t;
            if (make_arg(*v, 7, false, t)) continue;
            Vs raw = *v;
            raw.mod = us::kNop;
            const Vs g = res(us::kMad, 7, false, raw, splat(inl(6)), splat(inl(4)));
            for (int k = 0; k < 3; ++k) v->c[k] = g.c[k];
        }
        HInst i;
        HHalf& r = i.h[0];
        r.on = true, r.op = op, r.dst = vreg(), r.wmask = 1;
        make_arg(a, 7, false, r.a), make_arg(b, 7, false, r.b);
        if (op == us::kDp4) {
            HHalf& al = i.h[1];
            al.on = true, al.op = us::kDp, i.locked = true;
            make_arg(a, 8, true, al.a), make_arg(b, 8, true, al.b);
        }
        push(i);
        return vref(r.dst, 0);
    }
    Vs mov_clamp(const Vs& v, uint8_t mask) { return res(us::kMad, mask, true, v, splat(inl(6)), splat(inl(4))); }
    // A value without modifier
    Vs plain(const Vs& v, uint8_t mask) { return v.mod == us::kNop ? v : res(us::kMad, mask, false, v, splat(inl(6)), splat(inl(4))); }

    // --- writes ---
    bool define(const S::Inst& in, uint32_t at, Vs v, uint8_t ty, bool clamped = false) {
        const S::Dst& d = in.dst;
        const uint8_t mask = d.mask;
        if (d.sat && ty != kBool && !clamped) v = mov_clamp(v, mask);
        else v = plain(v, mask);
        Loc* dst;
        bool output = false;
        if (d.file == S::File::kTemp) dst = &temp[d.index * 4u];
        else if (d.file == S::File::kOutput) dst = &outl[d.index * 4u], output = true;
        else return fail("destination");
        uint8_t merge = 0;
        if (!preds.empty())
            for (uint8_t k = 0; k < 4; ++k)
                if ((mask >> k & 1u) && !(dst[k].r == v.c[k]) && (output || last_read[d.index * 4u + k] > sect_end[at]))
                    merge |= static_cast<uint8_t>(1u << k);
        if (merge) {
            Vs old;
            uint8_t oty = ty;
            for (uint8_t k = 0; k < 4; ++k) {
                old.c[k] = dst[k].r;
                if ((merge >> k & 1u) && dst[k].ty != kAny && dst[k].ty != ty) oty = kFloat;
            }
            const Vs r = res(us::kCnd, merge, false, v, old, splat(preds[preds.size() - 1].p));
            for (uint8_t k = 0; k < 4; ++k)
                if (merge >> k & 1u) v.c[k] = r.c[k];
            ty = oty;
        }
        for (uint8_t k = 0; k < 4; ++k)
            if (mask >> k & 1u) dst[k] = {v.c[k], ty};
        return true;
    }
    bool define_scalar(const S::Inst& in, uint32_t at, CRef r, uint8_t ty) { return define(in, at, splat(r), ty); }

    // --- operations ---
    static uint8_t used_mask(const S::Inst& in) { return in.dst.mask; }
    bool is_bool(const S::Src& s, uint8_t mask) {
        uint8_t t;
        arg(s, mask, &t);
        return t == kBool;
    }
    // 0 / 1 of x != 0
    CRef truth(const S::Src& s) {
        uint8_t t;
        const Vs v = arg(s, 1, &t);
        if (t == kBool || t == kAny) return v.c[0];
        return res1(us::kCmp, splat(inl(4)), splat(inl(6)), nab(splat(v.c[0], v.mod)));
    }
    // Per component f(x) of an operation of one input, each distinct input once
    Vs per_comp(us::Op op, const Vs& a, uint8_t mask) {
        Vs r;
        for (uint8_t k = 0; k < 4; ++k) {
            if (!(mask >> k & 1u)) continue;
            bool done = false;
            for (uint8_t j = 0; j < k && !done; ++j)
                if ((mask >> j & 1u) && a.c[j] == a.c[k]) r.c[k] = r.c[j], done = true;
            if (!done) r.c[k] = scalar(op, a.c[k], a.mod);
        }
        return r;
    }
    // sin(2 pi u) of u in [-0.25, 0.25]: Taylor series to u^9, error below 4e-6
    Vs sin_poly(const Vs& u, uint8_t mask) {
        double f = kTwoPi, c[5];
        for (int i = 0; i < 5; ++i) {
            c[i] = f;
            f = -f * kTwoPi * kTwoPi / ((2 * i + 2) * (2 * i + 3));
        }
        const Vs u2 = res(us::kMad, mask, false, u, u, splat(inl(4)));
        Vs p = res(us::kMad, mask, false, u2, fsplat(static_cast<float>(c[4])), fsplat(static_cast<float>(c[3])));
        for (int i = 2; i >= 0; --i) p = res(us::kMad, mask, false, p, u2, fsplat(static_cast<float>(c[i])));
        return res(us::kMad, mask, false, p, u, splat(inl(4)));
    }
    Vs sincos(const Vs& a, uint8_t mask, bool cosine) {
        // u = fract(x / 2 pi + 1/2 (+ 1/4 for the cosine)) - 1/2 in [-1/2, 1/2)
        const Vs t = res(us::kMad, mask, false, a, fsplat(1.0f / kTwoPi), fsplat(cosine ? 0.75f : 0.5f));
        const Vs f = res(us::kFrc, mask, false, t);
        const Vs u = res(us::kMad, mask, false, f, splat(inl(6)), splat(inl(5), us::kNeg));
        if (key.r500) return per_comp(us::kSin, u, mask);
        // into [-1/4, 1/4]: sin(2 pi u) = sin(2 pi (+-1/2 - u))
        const Vs half = res(us::kCmp, mask, false, splat(inl(5)), splat(inl(5), us::kNeg), u);
        const Vs mirrored = res(us::kMad, mask, false, u, splat(inl(6), us::kNeg), half);
        Vs au = u;
        au.mod = us::kAbs;
        const Vs d = res(us::kMad, mask, false, au, splat(inl(6)), fsplat(-0.25f));
        const Vs v = res(us::kCmp, mask, false, mirrored, u, d);
        return sin_poly(v, mask);
    }
    Vs floor_of(const Vs& a, uint8_t mask) {
        const Vs f = res(us::kFrc, mask, false, a);
        return res(us::kMad, mask, false, f, splat(inl(6), us::kNeg), a);
    }
    Vs ceil_of(const Vs& a, uint8_t mask) {
        const Vs f = res(us::kFrc, mask, false, negate(a));
        return res(us::kMad, mask, false, f, splat(inl(6)), a);
    }
    // a - b, a itself when b is 0
    Vs diff(const Vs& a, const Vs& b, uint8_t mask) {
        bool zero = true;
        for (uint8_t k = 0; k < 4; ++k) zero &= !(mask >> k & 1u) || b.c[k] == inl(4);
        if (zero) return a;
        return res(us::kMad, mask, false, b, splat(inl(6), us::kNeg), a);
    }
    // 1 where the comparison holds of d = a - b: kind 0 d < 0, 1 d >= 0, 2 d == 0, 3 d != 0
    Vs compare(const Vs& d, uint8_t mask, int kind) {
        const Vs one = splat(inl(6)), zero = splat(inl(4));
        switch (kind) {
        case 0: return res(us::kCmp, mask, false, zero, one, d);
        case 1: return res(us::kCmp, mask, false, one, zero, d);
        case 2: return res(us::kCmp, mask, false, one, zero, nab(d));
        default: return res(us::kCmp, mask, false, zero, one, nab(d));
        }
    }

    // Coordinates of a texture instruction in a register in their order
    uint32_t coord_reg(const Vs& c, uint8_t need) {
        uint32_t v = kNone;
        bool same = c.mod == us::kNop;
        for (uint8_t k = 0; k < 4 && same; ++k) {
            if (!(need >> k & 1u)) continue;
            if (c.c[k].file != kV || c.c[k].comp != k || (v != kNone && c.c[k].index != v)) same = false;
            v = c.c[k].index;
        }
        if (same && v != kNone) return v;
        const uint32_t d = vreg();
        vec(us::kMad, d, need, false, c, splat(inl(6)), splat(inl(4)));
        return d;
    }
    uint32_t tex_inst(uint8_t top, uint8_t unit, uint32_t src, bool unscaled) {
        HInst i;
        i.tex = true, i.top = top, i.unit = unit, i.src = src, i.unscaled = unscaled;
        i.dst = top == us::kTexKill ? kNone : vreg();
        push(i);
        return i.dst;
    }
    // Constant `index` of kShadow on unit as a vector
    Vs shadow_const(uint8_t unit, uint32_t index) {
        Const c;
        c.kind = ConstKind::kShadow, c.unit = unit, c.index = index;
        const uint32_t slot = const_slot(c);
        Vs v;
        for (uint8_t k = 0; k < 4; ++k) v.c[k] = {kC, k, slot};
        return v;
    }
    // The depth compare of GL 2.1 3.8.14 on the texel's depth dz and the reference clamped to [0, 1], then the
    // swizzle: compare functions and swizzle in constants, two CMPs on texel - reference
    Vs shadow_compare(uint8_t unit, CRef dz, CRef ref, uint8_t ref_mod, uint8_t mask) {
        auto one = [](CRef c, uint8_t mod = us::kNop) {
            Vs v;
            v.c[0] = c, v.mod = mod;
            return v;
        };
        const CRef r = res(us::kMad, 1, true, one(ref, ref_mod), one(inl(6)), one(inl(4))).c[0];
        const CRef dif = res1(us::kMad, one(r), one(inl(6), us::kNeg), one(dz));
        const Vs t = res(us::kCmp, mask, false, shadow_const(unit, 1), shadow_const(unit, 0), splat(dif, us::kNeg));
        const Vs c = res(us::kCmp, mask, false, t, shadow_const(unit, 2), splat(dif));
        return res(us::kMad, mask, false, splat(dz), shadow_const(unit, 3), c);
    }
    // --- textures the program filters (Key::femu) ---
    // Constant `index` of kind on unit as a vector
    Vs tex_const(ConstKind kind, uint8_t unit, uint32_t index = 0) {
        Const c;
        c.kind = kind, c.unit = unit, c.index = index;
        const uint32_t slot = const_slot(c);
        Vs v;
        for (uint8_t k = 0; k < 4; ++k) v.c[k] = {kC, k, slot};
        return v;
    }
    Vs vconst(float x, float y, float z, float w) {
        Const c;
        c.imm[0] = x, c.imm[1] = y, c.imm[2] = z, c.imm[3] = w;
        const uint32_t slot = const_slot(c);
        Vs v;
        for (uint8_t k = 0; k < 4; ++k) v.c[k] = {kC, k, slot};
        return v;
    }
    static Vs pick(const Vs& v, uint8_t x, uint8_t y, uint8_t z, uint8_t w) {
        Vs r;
        r.c[0] = v.c[x], r.c[1] = v.c[y], r.c[2] = v.c[z], r.c[3] = v.c[w], r.mod = v.mod;
        return r;
    }
    struct Level {
        CRef d = inl(4);   // relative to the first level
        bool first = true; // d is 0: the sizes are constants
    };
    // A cube map face per pixel: the major axis M (signed, of the face), the axes S, T of sc and tc (GL 2.1 table
    // 3.21), 1 / (2 |ma|) and the face coordinates sc / |ma|, tc / |ma| in x, y
    struct Face {
        Vs ma, sa, ta, n;
        CRef half_inv;
    };
    // Ties go to x before y before z as in the software pipe's cube_face(); r without modifier
    Face cube_face(const Vs& r) {
        const Vs one = splat(inl(6)), zero = splat(inl(4));
        Vs ar = r;
        ar.mod = us::kAbs;
        const Vs d = diff(pick(ar, 0, 0, 1, 1), pick(ar, 1, 2, 2, 2), 7); // |x| - |y|, |x| - |z|, |y| - |z|
        const CRef gx = res1(us::kMin, splat(d.c[0]), splat(d.c[1]));
        const CRef wx = res1(us::kCmp, one, zero, splat(gx)), wyz = res1(us::kCmp, one, zero, splat(d.c[2]));
        const CRef wy = res1(us::kMad, splat(wx, us::kNeg), splat(wyz), splat(wyz));
        Vs w = zero;
        w.c[0] = wx, w.c[1] = wy, w.c[2] = res1(us::kMad, splat(res1(us::kMad, splat(wx), one, splat(wy))), splat(inl(6), us::kNeg), one);
        Face f;
        f.ma = res(us::kMad, 7, false, w, res(us::kCmp, 7, false, one, splat(inl(6), us::kNeg), r), zero);
        // S = (wy + wz sz, 0, -wx sx), T = (0, wy - 1, wy sy)
        Vs sy = zero, ty = zero;
        sy.c[0] = wy, ty.c[1] = wy, ty.c[2] = f.ma.c[1];
        f.sa = res(us::kMad, 7, false, pick(f.ma, 2, 1, 0, 3), vconst(1, 0, -1, 0), sy);
        f.ta = res(us::kMad, 7, false, ty, one, vconst(0, -1, 0, 0));
        const CRef inv = scalar(us::kRcp, dot(us::kDp3, r, f.ma), us::kNop);
        f.half_inv = res1(us::kMad, splat(inv), splat(inl(5)), zero);
        Vs dt = zero;
        dt.c[0] = dot(us::kDp3, r, f.sa), dt.c[1] = dot(us::kDp3, r, f.ta);
        f.n = res(us::kMad, 3, false, dt, splat(inv), zero);
        return f;
    }
    // The wraps of the taps' centres c of a cube face (Key::femu kFeWrapShift) in the face, on the taps of axis k in
    // the components of mask k; rz the reciprocal sizes there
    Vs cube_wrap(const Vs& c, const Vs& rz, uint8_t unit, const uint8_t mask[2]) {
        const Vs one = splat(inl(6)), zero = splat(inl(4));
        Vs r = c;
        for (uint8_t k = 0; k < 2; ++k) {
            const uint32_t mode = key.femu[unit] >> (kFeWrapShift + 2 * k) & 3u;
            const uint8_t mk = mask[k];
            const Vs hi = res(us::kMad, mk, false, rz, splat(inl(5), us::kNeg), one); // the last centre, 1 - 1/(2 size)
            Vs v;
            if (mode == kFeRepeat) {
                v = res(us::kFrc, mk, false, c);
            } else if (mode == kFeMirror) { // 1 - 2 |frc(c / 2) - 1/2|
                Vs g = res(us::kMad, mk, false, res(us::kFrc, mk, false, res(us::kMad, mk, false, c, splat(inl(5)), zero)), one, splat(inl(5), us::kNeg));
                g.mod = us::kAbs;
                v = res(us::kMad, mk, false, g, splat(vconst(2, 2, 2, 2).c[0], us::kNeg), one);
            } else {
                Vs a = c;
                if (mode == kFeMirrorEdge) a.mod = us::kAbs;
                const Vs lo = mode == kFeMirrorEdge ? a : res(us::kMax, mk, false, a, res(us::kMad, mk, false, rz, splat(inl(5)), zero));
                v = res(us::kMin, mk, false, lo, hi);
            }
            for (uint8_t j = 0; j < 4; ++j)
                if (mk >> j & 1u) r.c[j] = v.c[j];
        }
        return r;
    }
    // Taps of one level, point sampled at their centres: GL 4.6 8.14.2 (equations 8.11 to 8.13) on coordinates s in
    // texels of the first level (rect) or normalized; with taps outside the border axes the border colour; on cube
    // faces the taps are directions through their centres, which the TX's face selection keeps on the face
    Vs filter_level(const S::Inst& in, const Vs& s, uint8_t n, bool rect, const Level& lv, bool linear, const Face* cube = nullptr) {
        const uint8_t unit = in.unit, fe = static_cast<uint8_t>(key.femu[unit] >> kFeBorderShift & 7u);
        const uint8_t clampax = linear ? static_cast<uint8_t>(key.femu[unit] >> kFeClampShift & 7u) : 0u;
        const uint8_t border = fe | clampax, m = static_cast<uint8_t>((1u << n) - 1u);
        const Vs one = splat(inl(6)), zero = splat(inl(4));
        Vs sz = tex_const(ConstKind::kTexSize, unit), rz = tex_const(ConstKind::kTexSize, unit, 1);
        if (!lv.first && !rect) { // max(floor((size + 1/2) 2^-d), 1), the size of level d at least 2^-13 from a step
            const CRef e = scalar(us::kEx2, lv.d, us::kNeg);
            const Vs h = res(us::kMad, m, false, sz, splat(e), splat(res1(us::kMad, splat(e), splat(inl(5)), zero)));
            sz = res(us::kMax, m, false, floor_of(h, m), one);
            for (uint8_t k = 0; k < n; ++k) rz.c[k] = scalar(us::kRcp, sz.c[k], us::kNop);
        }
        // GL_CLAMP: the coordinate in [0, 1] (rectangles: [0, size]) first
        Vs c = s;
        if (clampax) {
            Vs lo = s, hi = s;
            for (uint8_t k = 0; k < n; ++k)
                if (clampax >> k & 1u) lo.c[k] = inl(4), hi.c[k] = rect ? sz.c[k] : inl(6);
            c = res(us::kMin, m, false, res(us::kMax, m, false, s, lo), hi);
        }
        const Vs u = rect ? c : res(us::kMad, m, false, c, sz, zero);
        const Vs ul = linear ? res(us::kMad, m, false, u, one, splat(inl(5), us::kNeg)) : u;
        const Vs a = res(us::kFrc, m, false, ul);
        const Vs i0 = res(us::kMad, m, false, a, splat(inl(6), us::kNeg), ul);
        // per axis k: components 2k, 2k + 1 of i (i0, i0 + 1), of the tap weights q (1 - a, a), of the centres
        const uint8_t taps = linear ? 2 : 1, ax2 = n > 2 ? 2 : n; // axes 0, 1 in register one, axis 2 in register two
        Vs iv[2], q[2], cc[2];
        for (uint8_t r = 0; r < (n > 2 ? 2 : 1); ++r) {
            const uint8_t k0 = r ? 2 : 0, kn = r ? 1 : ax2, vm = static_cast<uint8_t>((1u << (kn * taps)) - 1u);
            auto spread = [&](const Vs& v) { return taps == 2 ? pick(v, k0, k0, kn > 1 ? 1 : k0, kn > 1 ? 1 : k0) : pick(v, k0, kn > 1 ? 1 : k0, k0, k0); };
            const Vs ofs = taps == 2 ? vconst(0, 1, 0, 1) : zero;
            iv[r] = taps == 2 ? res(us::kMad, vm, false, spread(i0), one, ofs) : spread(i0);
            Vs rv = spread(rz);
            cc[r] = rect ? res(us::kMad, vm, false, iv[r], one, splat(inl(5)))
                         : res(us::kMad, vm, false, iv[r], rv, res(us::kMad, vm, false, rv, splat(inl(5)), zero));
            Vs w = one;
            if (linear) w = res(us::kMad, vm, false, spread(a), vconst(-1, 1, -1, 1), vconst(1, 0, 1, 0));
            Vs inside = one;
            uint8_t bm = 0;
            for (uint8_t k = 0; k < kn; ++k)
                if (border >> (k0 + k) & 1u) bm |= static_cast<uint8_t>((taps == 2 ? 3u : 1u) << (k * taps));
            if (bm) { // 0 <= i <= size - 1
                const Vs g = res(us::kCmp, bm, false, one, zero, iv[r]);
                const Vs lim = res(us::kMad, bm, false, spread(sz), one, splat(inl(6), us::kNeg));
                const Vs in = res(us::kCmp, bm, false, g, zero, diff(lim, iv[r], bm));
                for (uint8_t k = 0; k < 4; ++k)
                    if (bm >> k & 1u) inside.c[k] = in.c[k];
                w = res(us::kMad, vm, false, w, inside, zero);
            }
            q[r] = w;
            if (cube) { // the centres wrapped on the face, then in [-1, 1]
                const uint8_t mk[2] = {static_cast<uint8_t>(taps == 2 ? 3u : 1u), static_cast<uint8_t>(taps == 2 ? 12u : 2u)};
                cc[r] = res(us::kMad, vm, false, cube_wrap(cc[r], rv, unit, mk), splat(vconst(2, 2, 2, 2).c[0]), splat(inl(6), us::kNeg));
            }
        }
        // tap t: bit k selects i0 + 1 on axis k
        const uint32_t ntaps = 1u << (linear ? n : 0);
        Vs acc;
        CRef wsum[3];
        for (uint32_t t = 0; t < ntaps; ++t) {
            Vs co = splat(inl(5));
            CRef wt[3];
            for (uint8_t k = 0; k < n; ++k) {
                const uint8_t r = k > 1 ? 1 : 0, j = static_cast<uint8_t>((r ? 0 : k) * taps + (t >> k & 1u));
                co.c[k] = cc[r].c[j], wt[k] = q[r].c[j];
            }
            if (n == 1) co.c[1] = inl(5);
            if (cube) co = res(us::kMad, 7, false, splat(co.c[0]), cube->sa, res(us::kMad, 7, false, splat(co.c[1]), cube->ta, cube->ma));
            const bool txl = !lv.first || (key.femu[unit] >> kFeMipShift & 3u);
            if (txl) co.c[3] = lv.d;
            const uint8_t need = static_cast<uint8_t>((n == 1 ? 3u : cube ? 7u : m) | (txl ? 8u : 0u));
            const uint32_t d = tex_inst(txl ? uint8_t{5} : uint8_t{us::kTexLd}, unit, coord_reg(co, need), rect);
            Vs tv;
            for (uint8_t k = 0; k < 4; ++k) tv.c[k] = vref(d, k);
            if (!linear && !border) return tv;
            CRef wgt = linear || border ? wt[0] : inl(6);
            for (uint8_t k = 1; k < n; ++k) wgt = res1(us::kMad, splat(wgt), splat(wt[k]), zero);
            acc = t ? res(us::kMad, 15, false, tv, splat(wgt), acc) : res(us::kMad, 15, false, tv, splat(wgt), zero);
        }
        if (!border) return acc;
        // the border colour weighs what the taps outside left: 1 - the product over the axes of their weights' sums
        for (uint8_t k = 0; k < n; ++k) {
            const uint8_t r = k > 1 ? 1 : 0, j = static_cast<uint8_t>((r ? 0 : k) * taps);
            wsum[k] = taps == 2 ? res1(us::kMad, splat(q[r].c[j]), one, splat(q[r].c[j + 1])) : q[r].c[j];
        }
        CRef tot = wsum[0];
        for (uint8_t k = 1; k < n; ++k) tot = res1(us::kMad, splat(tot), splat(wsum[k]), zero);
        const CRef left = res1(us::kMad, splat(tot), splat(inl(6), us::kNeg), splat(inl(6)));
        return res(us::kMad, 15, false, tex_const(ConstKind::kTexBorder, unit), splat(left), acc);
    }
    // A float texture the TX only point samples (r5xx 1.2): LOD, levels and filters of GL 4.6 8.14 in the program,
    // as the software pipe's select_levels(); the scale factor is the exact one of equation 8.7 (sw_tex.cc lod_from)
    // Cube maps filter within the face (GL 2.1 3.8.6, without TEXTURE_CUBE_MAP_SEAMLESS) and take the LOD of its
    // coordinates by the quotient rule (GL 4.6 8.13), the derivatives of the direction from the quad
    bool filtered(const S::Inst& in, uint32_t at, uint8_t n, bool shadow) {
        const uint16_t fe = key.femu[in.unit];
        if (shadow) return fail("depth compare of a float texture");
        const bool rect = in.target == S::TexTarget::kRect, cube = in.target == S::TexTarget::kCube;
        const Vs one = splat(inl(6)), zero = splat(inl(4));
        Vs s = arg(in.src[0], static_cast<uint8_t>(((1u << n) - 1u) | (in.op == Op::kTxp ? 8u : 0u)));
        if (in.op == Op::kTxp) s = res(us::kMad, 7, false, pick(s, 0, 1, 2, 2), splat(scalar(us::kRcp, s.c[3], s.mod)), zero);
        else s = plain(s, static_cast<uint8_t>((1u << n) - 1u));
        Face face;
        const Vs dir = s;
        if (cube) face = cube_face(dir), s = res(us::kMad, 3, false, face.n, splat(inl(5)), splat(inl(5))), n = 2;
        const uint8_t m = static_cast<uint8_t>((1u << n) - 1u);
        const Face* cf = cube ? &face : nullptr;
        const uint32_t mip = fe >> kFeMipShift & 3u;
        const bool mag_lin = fe & kFeMagLin, min_lin = fe & kFeMinLin;
        out.units |= static_cast<uint16_t>(1u << in.unit), out.emulated |= static_cast<uint16_t>(1u << in.unit);
        if (!mip && mag_lin == min_lin) return define(in, at, filter_level(in, s, n, rect, Level{}, mag_lin, cf), kFloat);
        if (in.op == Op::kTxl && !key.r500) return fail("explicit level of detail");
        const Vs lod = tex_const(ConstKind::kTexLod, in.unit);
        CRef lam;
        if (in.op == Op::kTxl) {
            const Vs l = arg(in.src[1], 1);
            lam = plain(l, 1).c[0];
        } else if (cube) { // ds = (dsc - sc dma) / (2 |ma|) of the direction's derivative on the face's axes
            const CRef hs = res1(us::kMad, splat(face.half_inv), splat(tex_const(ConstKind::kTexSize, in.unit).c[0]), zero);
            CRef r2[2];
            for (uint8_t y = 0; y < 2; ++y) {
                Vs dd = zero, ab = zero, nn = face.n;
                for (uint8_t k = 0; k < 3; ++k) dd.c[k] = derivative(y, dir.c[k], dir.mod);
                ab.c[0] = dot(us::kDp3, dd, face.sa), ab.c[1] = dot(us::kDp3, dd, face.ta), nn.mod = us::kNeg;
                Vs g = res(us::kMad, 3, false, res(us::kMad, 3, false, nn, splat(dot(us::kDp3, dd, face.ma)), ab), splat(hs), zero);
                g.c[2] = inl(4);
                r2[y] = dot(us::kDp3, g, g);
            }
            lam = res1(us::kMad, splat(scalar(us::kLn2, res1(us::kMax, splat(r2[0]), splat(r2[1])), us::kNop)), splat(inl(5)), zero);
        } else {
            const Vs sz = tex_const(ConstKind::kTexSize, in.unit);
            const Vs p = rect ? s : res(us::kMad, m, false, s, sz, zero);
            Vs dx = zero, dy = zero;
            for (uint8_t k = 0; k < n; ++k) dx.c[k] = derivative(false, p.c[k], p.mod), dy.c[k] = derivative(true, p.c[k], p.mod);
            const CRef r2 = res1(us::kMax, splat(dot(us::kDp3, dx, dx)), splat(dot(us::kDp3, dy, dy)));
            lam = res1(us::kMad, splat(scalar(us::kLn2, r2, us::kNop)), splat(inl(5)), zero);
        }
        // bias: sampler + shader, clamped to the limit (GL 4.6 equation 8.6); the LOD clamped to [min, max]
        CRef b = lod.c[2];
        if (in.op == Op::kTxb) b = res1(us::kMad, arg(in.src[1], 1), one, splat(lod.c[2]));
        b = res1(us::kMax, splat(res1(us::kMin, splat(b), splat(lod.c[3]))), splat(lod.c[3], us::kNeg));
        const CRef lm = res1(us::kMin, splat(res1(us::kMax, splat(res1(us::kMad, splat(lam), one, splat(b))), splat(lod.c[0]))), splat(lod.c[1]));
        const CRef maxd = tex_const(ConstKind::kTexSize, in.unit).c[3];
        Vs rmin;
        if (mip == 1) { // the nearest level: ceil(lambda + 1/2) - 1 (equation 8.14)
            const CRef c = ceil_of(splat(res1(us::kMad, splat(lm), one, splat(inl(5)))), 1).c[0];
            const CRef d = res1(us::kMin, splat(res1(us::kMax, splat(res1(us::kMad, splat(c), one, splat(inl(6), us::kNeg))), zero)), splat(maxd));
            rmin = filter_level(in, s, n, rect, Level{d, false}, min_lin, cf);
        } else if (mip == 2) { // the two levels around lambda
            const CRef fl = res1(us::kMin, splat(res1(us::kMax, splat(lm), zero)), splat(maxd));
            const CRef fr = res1(us::kFrc, splat(fl));
            const CRef d0 = res1(us::kMad, splat(fr), splat(inl(6), us::kNeg), splat(fl));
            const CRef d1 = res1(us::kMin, splat(res1(us::kMad, splat(d0), one, one)), splat(maxd));
            const Vs r0 = filter_level(in, s, n, rect, Level{d0, false}, min_lin, cf), r1 = filter_level(in, s, n, rect, Level{d1, false}, min_lin, cf);
            rmin = res(us::kMad, 15, false, diff(r1, r0, 15), splat(fr), r0);
        } else {
            rmin = filter_level(in, s, n, rect, Level{}, min_lin, cf);
        }
        if (mag_lin == min_lin) return define(in, at, rmin, kFloat);
        // magnification where the LOD is not above 0
        const Vs rmag = filter_level(in, s, n, rect, Level{}, mag_lin, cf);
        return define(in, at, res(us::kCmp, 15, false, rmag, rmin, splat(lm, us::kNeg)), kFloat);
    }
    bool texture(const S::Inst& in, uint32_t at) {
        if (in.unit >= kUnits) return fail("texture unit");
        if (S::has_tex_offset(in)) return fail("texel offsets");
        uint8_t n;
        bool shadow = false;
        switch (in.target) {
        case S::TexTarget::k1D: n = 1; break;
        case S::TexTarget::k2D: case S::TexTarget::kRect: n = 2; break;
        case S::TexTarget::k3D: case S::TexTarget::kCube: n = 3; break;
        case S::TexTarget::kShadow1D: n = 1, shadow = true; break;
        case S::TexTarget::kShadow2D: case S::TexTarget::kShadowRect: n = 2, shadow = true; break;
        default: return fail("texture target");
        }
        for (const S::Sampler& s : m.samplers)
            if (s.unit == in.unit && s.ret != S::TexRet::kFloat) return fail("integer texture");
        if (key.femu[in.unit]) return filtered(in, at, n, shadow);
        uint8_t top = us::kTexLd;
        Vs c = arg(in.src[0], static_cast<uint8_t>((1u << n) - 1u) | (in.op == Op::kTxp ? 8u : 0u));
        if (n == 1) c.c[1] = inl(5);
        switch (in.op) {
        case Op::kTex: break;
        case Op::kTxp: top = us::kTexProj; break;
        case Op::kTxb:
        case Op::kTxl: {
            if (in.op == Op::kTxl && !key.r500) return fail("explicit level of detail");
            if (c.mod != us::kNop) c = plain(c, static_cast<uint8_t>((1u << n) - 1u));
            const Vs b = arg(in.src[1], 1);
            if (b.mod != us::kNop) return fail("texture bias modifier");
            c.c[3] = b.c[0], top = in.op == Op::kTxb ? uint8_t{us::kTexLodBias} : uint8_t{5};
            break;
        }
        default: return fail("texture operation");
        }
        const bool rect = in.target == S::TexTarget::kRect || in.target == S::TexTarget::kShadowRect;
        if (rect && !key.r500) { // the R300 samples rectangles with normalized coordinates
            Vs scale = splat(inl(6));
            for (uint8_t k = 0; k < 2; ++k) scale.c[k] = special(ConstKind::kRectScale, in.unit, k);
            const Vs s = res(us::kMad, 3, false, c, scale, splat(inl(4)));
            c.c[0] = s.c[0], c.c[1] = s.c[1];
            if (c.mod != us::kNop) c = plain(c, 0xc), c.c[0] = s.c[0], c.c[1] = s.c[1];
        }
        const uint8_t need = static_cast<uint8_t>((n == 1 ? 3u : (1u << n) - 1u) | (top != us::kTexLd ? 8u : 0u));
        // the reference after the coordinates, divided by q of a projection (sw_tex.cc target_info)
        CRef ref;
        uint8_t ref_mod = us::kNop;
        if (shadow) {
            const Vs rv = arg(in.src[0], static_cast<uint8_t>(1u << n) | (in.op == Op::kTxp ? 8u : 0u));
            ref = rv.c[n], ref_mod = rv.mod;
            if (in.op == Op::kTxp) {
                Vs a, q;
                a.c[0] = ref, a.mod = ref_mod, q.c[0] = scalar(us::kRcp, rv.c[3], rv.mod);
                ref = res1(us::kMad, a, q, splat(inl(4))), ref_mod = us::kNop;
            }
        }
        const uint32_t d = tex_inst(top, in.unit, coord_reg(c, need), rect && key.r500);
        out.units |= static_cast<uint16_t>(1u << in.unit);
        if (shadow) return out.shadow |= static_cast<uint16_t>(1u << in.unit), define(in, at, shadow_compare(in.unit, vref(d, 0), ref, ref_mod, in.dst.mask), kFloat);
        Vs r;
        for (uint8_t k = 0; k < 4; ++k) r.c[k] = vref(d, k);
        return define(in, at, r, kFloat);
    }
    // Kills where q is 1
    void kill(CRef q) {
        const Vs v = res(us::kMad, 15, false, splat(q), splat(inl(6), us::kNeg), splat(inl(4)));
        tex_inst(us::kTexKill, 0, v.c[0].index, false);
        out.kills = true;
    }
    CRef pred_and(CRef c) {
        if (preds.empty()) return c;
        return res1(us::kMad, splat(preds[preds.size() - 1].p), splat(c), splat(inl(4)));
    }

    bool inst(uint32_t at) {
        const S::Inst& in = m.code[at];
        const uint8_t mask = in.dst.mask;
        if (in.dst.rel != S::kNoRel) return fail("relative destination");
        for (uint32_t j = 0; j < S::op_info(in.op).srcs; ++j) {
            const S::Src& s = in.src[j];
            if (s.rel != S::kNoRel) return fail("relative addressing");
            if (s.file == S::File::kConst) {
                bool found = false;
                for (const S::ConstBuf& b : m.cbufs) found |= b.binding == s.buf;
                if (!found) return fail("constant buffer");
            }
        }
        const Vs one = splat(inl(6)), zero = splat(inl(4));
        auto A = [&](uint32_t j, uint8_t mk) { return arg(in.src[j], mk); };
        switch (in.op) {
        case Op::kNop: return true;
        case Op::kMov: {
            uint8_t t;
            const Vs a = arg(in.src[0], mask, &t);
            return define(in, at, a, t);
        }
        case Op::kAdd: return define(in, at, res(us::kMad, mask, in.dst.sat, A(0, mask), one, A(1, mask)), kFloat, true);
        case Op::kMul: return define(in, at, res(us::kMad, mask, in.dst.sat, A(0, mask), A(1, mask), zero), kFloat, true);
        case Op::kMad: return define(in, at, res(us::kMad, mask, in.dst.sat, A(0, mask), A(1, mask), A(2, mask)), kFloat, true);
        case Op::kMin: return define(in, at, res(us::kMin, mask, in.dst.sat, A(0, mask), A(1, mask)), kFloat, true);
        case Op::kMax: return define(in, at, res(us::kMax, mask, in.dst.sat, A(0, mask), A(1, mask)), kFloat, true);
        case Op::kFract: return define(in, at, res(us::kFrc, mask, in.dst.sat, A(0, mask)), kFloat, true);
        case Op::kFloor: return define(in, at, floor_of(A(0, mask), mask), kFloat);
        case Op::kCeil: return define(in, at, ceil_of(A(0, mask), mask), kFloat);
        case Op::kTrunc: {
            const Vs a = A(0, mask);
            return define(in, at, res(us::kCmp, mask, false, floor_of(a, mask), ceil_of(a, mask), a), kFloat);
        }
        case Op::kRound: { // floor(x + 1/2), one less at ties to odd results
            const Vs a = A(0, mask);
            const Vs y = res(us::kMad, mask, false, a, one, splat(inl(5)));
            const Vs r = floor_of(y, mask);
            const Vs e = res(us::kMad, mask, false, a, splat(inl(6), us::kNeg), r);
            const Vs tie = compare(res(us::kMad, mask, false, e, one, splat(inl(5), us::kNeg)), mask, 2);
            const Vs h = res(us::kFrc, mask, false, res(us::kMad, mask, false, r, splat(inl(5)), zero));
            const Vs odd = res(us::kMad, mask, false, tie, h, zero); // 1/2 at ties to odd
            return define(in, at, res(us::kMad, mask, false, odd, fsplat(-2.0f), r), kFloat);
        }
        case Op::kSign: {
            const Vs a = A(0, mask);
            const Vs s = res(us::kCmp, mask, false, one, splat(inl(6), us::kNeg), a);
            return define(in, at, res(us::kCmp, mask, false, zero, s, nab(a)), kFloat);
        }
        case Op::kDp2: {
            const Vs a = A(0, 3), b = A(1, 3);
            Vs ay = splat(a.c[1], a.mod), by = splat(b.c[1], b.mod), ax = splat(a.c[0], a.mod), bx = splat(b.c[0], b.mod);
            const CRef t = res1(us::kMad, ay, by, zero);
            return define_scalar(in, at, res1(us::kMad, ax, bx, splat(t)), kFloat);
        }
        case Op::kDp3: return define_scalar(in, at, dot(us::kDp3, A(0, 7), A(1, 7)), kFloat);
        case Op::kDp4: return define_scalar(in, at, dot(us::kDp4, A(0, 15), A(1, 15)), kFloat);
        case Op::kRcp: return define(in, at, per_comp(us::kRcp, A(0, mask), mask), kFloat);
        case Op::kRsq: return define(in, at, per_comp(us::kRsq, A(0, mask), mask), kFloat);
        case Op::kExp2: return define(in, at, per_comp(us::kEx2, A(0, mask), mask), kFloat);
        case Op::kLog2: return define(in, at, per_comp(us::kLn2, A(0, mask), mask), kFloat);
        case Op::kSqrt: return define(in, at, per_comp(us::kRcp, per_comp(us::kRsq, A(0, mask), mask), mask), kFloat);
        case Op::kDiv: return define(in, at, res(us::kMad, mask, in.dst.sat, A(0, mask), per_comp(us::kRcp, A(1, mask), mask), zero), kFloat, true);
        case Op::kPow: {
            const Vs l = per_comp(us::kLn2, A(0, mask), mask);
            return define(in, at, per_comp(us::kEx2, res(us::kMad, mask, false, l, A(1, mask), zero), mask), kFloat);
        }
        case Op::kSin: return define(in, at, sincos(A(0, mask), mask, false), kFloat);
        case Op::kCos: return define(in, at, sincos(A(0, mask), mask, true), kFloat);
        case Op::kSlt: case Op::kSge: case Op::kSeq: case Op::kSne: {
            const int kind = in.op == Op::kSlt ? 0 : in.op == Op::kSge ? 1 : in.op == Op::kSeq ? 2 : 3;
            return define(in, at, compare(diff(A(0, mask), A(1, mask), mask), mask, kind), kBool);
        }
        case Op::kSgt: return define(in, at, compare(diff(A(1, mask), A(0, mask), mask), mask, 0), kBool);
        case Op::kSle: return define(in, at, compare(diff(A(1, mask), A(0, mask), mask), mask, 1), kBool);
        case Op::kSel: {
            uint8_t tx, ty;
            const Vs x = arg(in.src[1], mask, &tx), y = arg(in.src[2], mask, &ty);
            const uint8_t t = (tx == kFloat || ty == kFloat) ? kFloat : (tx == kBool || ty == kBool) ? kBool : kAny;
            if (is_bool(in.src[0], mask)) {
                const Vs c = A(0, mask);
                bool id = true, inv = true; // the condition itself or its complement
                for (uint8_t k = 0; k < 4; ++k) {
                    if (!(mask >> k & 1u)) continue;
                    id &= x.c[k] == inl(6) && y.c[k] == inl(4) && x.mod == us::kNop && y.mod == us::kNop;
                    inv &= x.c[k] == inl(4) && y.c[k] == inl(6) && x.mod == us::kNop && y.mod == us::kNop;
                }
                if (id) return define(in, at, c, t == kBool ? kBool : kFloat);
                if (inv) return define(in, at, res(us::kMad, mask, false, c, splat(inl(6), us::kNeg), one), t == kBool ? kBool : kFloat);
                return define(in, at, res(us::kCnd, mask, in.dst.sat, x, y, c), t, true);
            }
            uint8_t tc;
            const Vs c = arg(in.src[0], mask, &tc);
            if (tc == kAny) return define(in, at, y, ty);
            return define(in, at, res(us::kCmp, mask, in.dst.sat, y, x, nab(c)), t, true);
        }
        case Op::kAnd: case Op::kOr: case Op::kXor: case Op::kIEq: case Op::kINe: {
            uint8_t ta, tb;
            const Vs a = arg(in.src[0], mask, &ta), b = arg(in.src[1], mask, &tb);
            const bool ba = ta == kBool || ta == kAny, bb = tb == kBool || tb == kAny;
            if (ba && bb) {
                switch (in.op) {
                case Op::kAnd: return define(in, at, res(us::kMad, mask, false, a, b, zero), kBool);
                case Op::kOr: return define(in, at, res(us::kMax, mask, false, a, b), kBool);
                case Op::kIEq: return define(in, at, compare(diff(a, b, mask), mask, 2), kBool);
                default: return define(in, at, compare(diff(a, b, mask), mask, 3), kBool);
                }
            }
            if (in.op == Op::kAnd && (ba || bb)) { // a boolean selects the other value or 0
                const Vs& bo = ba ? a : b;
                const Vs& v = ba ? b : a;
                bool one_f = true;
                for (uint8_t k = 0; k < 4; ++k) one_f &= !(mask >> k & 1u) || (v.c[k] == inl(6) && v.mod == us::kNop);
                if (one_f) return define(in, at, bo, kFloat);
                return define(in, at, res(us::kMad, mask, false, bo, v, zero), kFloat);
            }
            return fail("integer operations");
        }
        case Op::kNot: {
            uint8_t t;
            const Vs a = arg(in.src[0], mask, &t);
            if (t != kBool && t != kAny) return fail("integer operations");
            return define(in, at, res(us::kMad, mask, false, a, splat(inl(6), us::kNeg), one), kBool);
        }
        case Op::kTex: case Op::kTxp: case Op::kTxb: case Op::kTxl: return texture(in, at);
        case Op::kKill:
            if (in.src[0].file == S::File::kNone) kill(preds.empty() ? inl(6) : preds[preds.size() - 1].p);
            else kill(pred_and(truth(in.src[0])));
            return true;
        case Op::kIf: {
            const CRef c = truth(in.src[0]);
            Pred p;
            p.cond = c, p.has_parent = !preds.empty();
            if (p.has_parent) p.parent = preds[preds.size() - 1].p;
            p.p = pred_and(c);
            ok &= preds.push(p);
            return true;
        }
        case Op::kElse: {
            Pred& p = preds[preds.size() - 1];
            p.p = p.has_parent ? res1(us::kMad, splat(p.cond), splat(p.parent, us::kNeg), splat(p.parent))
                               : res1(us::kMad, splat(p.cond), splat(inl(6), us::kNeg), one);
            return true;
        }
        case Op::kEndIf: preds.pop(); return true;
        case Op::kRet: return preds.empty() || fail("return in a branch");
        case Op::kLoop: case Op::kEndLoop: case Op::kBreak: case Op::kCont: return fail("loops");
        case Op::kDdx: case Op::kDdy: {
            if (!key.r500) return fail("derivatives");
            const Vs a = arg(in.src[0], mask);
            Vs r;
            for (uint8_t k = 0; k < 4; ++k)
                if (mask >> k & 1u) r.c[k] = derivative(in.op == Op::kDdy, a.c[k], a.mod);
            return define(in, at, r, kFloat);
        }
        default: return fail("shader operation");
        }
    }

    // Branch sections and the last reads of temp components
    bool analyse() {
        const uint32_t n = static_cast<uint32_t>(m.code.size());
        ok &= sect_end.resize(n) && last_read.resize(m.temps * 4u);
        gpu::Vec<uint32_t> ends, opened, else_of, endif_of;
        ok &= else_of.resize(n) && endif_of.resize(n);
        if (!ok) return false;
        for (uint32_t i = 0; i < m.temps * 4u; ++i) last_read[i] = 0;
        for (uint32_t i = 0; i < n; ++i) else_of[i] = endif_of[i] = kNone;
        for (uint32_t i = 0; i < n; ++i) {
            const Op op = m.code[i].op;
            if (op == Op::kIf) ok &= opened.push(i);
            if (opened.size() && op == Op::kElse) else_of[opened[opened.size() - 1]] = i;
            if (opened.size() && op == Op::kEndIf) endif_of[opened[opened.size() - 1]] = i, opened.pop();
        }
        opened.clear();
        for (uint32_t i = 0; i < n; ++i) {
            const S::Inst& in = m.code[i];
            sect_end[i] = ends.size() ? ends[ends.size() - 1] : n;
            if (in.op == Op::kIf) ok &= opened.push(i) && ends.push(else_of[i] != kNone ? else_of[i] : endif_of[i]);
            else if (in.op == Op::kElse && ends.size()) ends[ends.size() - 1] = endif_of[opened[opened.size() - 1]];
            else if (in.op == Op::kEndIf && ends.size()) ends.pop(), opened.pop();
            for (uint32_t j = 0; j < S::op_info(in.op).srcs; ++j) {
                const S::Src& s = in.src[j];
                if (s.file != S::File::kTemp) continue;
                for (uint8_t k = 0; k < 4; ++k) last_read[s.index * 4u + S::swz_comp(s.swizzle, k)] = i;
            }
        }
        return ok;
    }

    // Window z with the polygon offset (GL 4.6 14.6.5): m = max(|dz/dx|, |dz/dy|), o = m factor + r units clamped,
    // z + o within [0, 1]
    CRef offset_z() {
        const CRef z = wpos_input(2).r;
        Vs dx, dy, k[4];
        dx.c[0] = derivative(false, z, us::kNop), dy.c[0] = derivative(true, z, us::kNop);
        for (uint8_t j = 0; j < 4; ++j) k[j].c[0] = special(ConstKind::kOffset, 0, j);
        dx.mod = dy.mod = us::kAbs;
        Vs m;
        m.c[0] = res1(us::kMax, dx, dy);
        Vs o;
        o.c[0] = res1(us::kMad, m, k[0], k[1]);
        o.c[0] = res1(us::kMax, o, k[2]);
        o.c[0] = res1(us::kMin, o, k[3]);
        Vs zz;
        zz.c[0] = z;
        return res(us::kMad, 1, true, zz, splat(inl(6)), o).c[0];
    }
    // W24 depth, clamped to the depth range with depth clamp (GL 4.6 17.3.4)
    void depth_out(CRef z) {
        if (key.depth_clamp) {
            Vs lo, hi;
            lo.c[0] = special(ConstKind::kDepthRange, 0, 0), hi.c[0] = special(ConstKind::kDepthRange, 0, 1);
            Vs a;
            a.c[0] = z;
            a.c[0] = res1(us::kMax, a, lo);
            z = res1(us::kMin, a, hi);
        }
        HInst i;
        Vs d;
        d.c[3] = z;
        i.h[1].on = true, i.h[1].wout = true;
        make_arg(d, 8, true, i.h[1].a), i.h[1].b.kind = us::kOne;
        push(i);
        out.depth = true;
    }

    bool outputs() {
        uint8_t targets = 0;
        bool wrote_depth = false;
        for (const S::Io& io : m.outputs) wrote_depth |= io.sem == S::Sem::kDepth;
        if ((key.depth_clamp || key.offset) && !wrote_depth) depth_out(key.offset ? offset_z() : wpos_input(2).r);
        for (uint32_t o = 0; o < m.outputs.size(); ++o) {
            const S::Io& io = m.outputs[o];
            Vs v;
            for (uint8_t k = 0; k < 4; ++k) v.c[k] = outl[o * 4u + k].r;
            if (io.sem == S::Sem::kDepth) {
                depth_out(v.c[0]);
                continue;
            }
            if (io.sem != S::Sem::kColor) return fail("fragment shader output");
            const uint32_t first = io.index, last = m.color0_all && !io.index ? (key.targets ? key.targets : 1u) : io.index + 1u;
            if (last > 4) return fail("render target");
            for (uint32_t t = first; t < last && t < key.targets; ++t) { // the CB takes no others (US_OUT_FMT unused)
                vec(us::kMad, kNone, 15, false, v, splat(inl(6)), splat(inl(4)), static_cast<int>(t));
                targets |= static_cast<uint8_t>(1u << t);
            }
        }
        // every bound target gets a colour, there is no skipping one (r5xx 10.8.6): undefined ones are zero
        const uint32_t bound = key.targets ? key.targets : 1u;
        for (uint32_t t = 0; t < bound; ++t)
            if (!(targets >> t & 1u)) vec(us::kMad, kNone, 15, false, splat(inl(4)), splat(inl(6)), splat(inl(4)), static_cast<int>(t));
        out.targets = targets;
        return true;
    }

    // --- dead code, levels, pairing, registers ---
    void eliminate() {
        gpu::Vec<uint8_t> live;
        ok &= live.resize(vregs);
        if (!ok) return;
        for (uint32_t i = 0; i < vregs; ++i) live[i] = 0;
        auto use = [&](const HArg& a, bool alpha) {
            if (a.kind == us::kTemp) live[a.index] |= arg_comps(a, alpha, key.r500);
        };
        for (uint32_t n = code.size(); n--;) {
            HInst& i = code[n];
            if (i.tex) {
                if (i.top != us::kTexKill && !live[i.dst]) {
                    i.top = 0;
                    continue;
                }
                live[i.src] |= 15;
                continue;
            }
            bool need[2];
            for (int u = 0; u < 2; ++u) {
                const HHalf& h = i.h[u];
                need[u] = h.on && (h.out || h.wout || (h.dst != kNone && (live[h.dst] & (u ? 8 : h.wmask))));
            }
            const bool both = i.locked && (need[0] || need[1]);
            for (int u = 0; u < 2; ++u) {
                HHalf& h = i.h[u];
                if (!h.on) continue;
                if (!(need[u] || both)) {
                    h.on = false;
                    continue;
                }
                use(h.a, u), use(h.b, u), use(h.c, u);
            }
        }
        gpu::Vec<HInst> kept;
        for (const HInst& i : code)
            if ((i.tex && i.top) || (!i.tex && (i.h[0].on || i.h[1].on))) ok &= kept.push(i);
        code.swap(kept);
    }

    // Writes and reads of an instruction at component granularity
    static void writes(const HInst& i, uint32_t& v0, uint8_t& m0, uint32_t& v1, uint8_t& m1) {
        v0 = v1 = kNone, m0 = m1 = 0;
        if (i.tex) {
            if (i.dst != kNone) v0 = i.dst, m0 = 15;
            return;
        }
        if (i.h[0].on && i.h[0].dst != kNone) v0 = i.h[0].dst, m0 = i.h[0].wmask;
        if (i.h[1].on && i.h[1].dst != kNone) v1 = i.h[1].dst, m1 = 8;
    }
    bool reads_any(const HInst& i, uint32_t v, uint8_t mk) const {
        if (v == kNone || !mk) return false;
        if (i.tex) return i.src == v;
        for (int u = 0; u < 2; ++u) {
            const HHalf& h = i.h[u];
            if (!h.on) continue;
            for (const HArg* a : h.args())
                if (a->kind == us::kTemp && a->index == v && (arg_comps(*a, u, key.r500) & mk)) return true;
        }
        return false;
    }
    bool depends(const HInst& later, const HInst& earlier) const {
        uint32_t v[2];
        uint8_t mk[2];
        writes(earlier, v[0], mk[0], v[1], mk[1]);
        if (reads_any(later, v[0], mk[0]) || reads_any(later, v[1], mk[1])) return true;
        writes(later, v[0], mk[0], v[1], mk[1]);
        return reads_any(earlier, v[0], mk[0]) || reads_any(earlier, v[1], mk[1]);
    }
    // The source slots of a pair: three per table, alpha components from ALPHA_ADDR on the R300
    // The source tables take the registers of both halves: red, green and blue from RGB_ADDR, alpha from ALPHA_ADDR,
    // an input with both in one slot of each (as us::encode places them)
    bool slots_fit(const HInst& i) const {
        constexpr uint64_t kFree = ~uint64_t{0};
        uint64_t part[2][3] = {{kFree, kFree, kFree}, {kFree, kFree, kFree}};
        for (int u = 0; u < 2; ++u) {
            const HHalf& h = i.h[u];
            if (!h.on) continue;
            for (const HArg* a : h.args()) {
                if (a->kind != us::kTemp && a->kind != us::kConst) continue;
                uint8_t m = 0;
                if (a->swz != us::kSwzAny) m = a->swz == us::kAaa ? 2u : 1u;
                else
                    for (uint32_t k = 0; k < (u ? 1u : 3u); ++k) {
                        const uint32_t c = a->sel >> 3 * k & 7u;
                        m |= c < 3 ? 1u : c == 3 ? 2u : 0u;
                    }
                if (!m) continue;
                const uint64_t id = uint64_t{a->kind == us::kConst} << 32 | a->index;
                auto fits = [&](uint32_t s) {
                    for (uint32_t p = 0; p < 2; ++p)
                        if ((m >> p & 1u) && part[p][s] != kFree && part[p][s] != id) return false;
                    return true;
                };
                int at = -1;
                if ((h.op == us::kMdh || h.op == us::kMdv) && a == &h.a) { // src0 (us::place_half)
                    if (!fits(0)) return false;
                    at = 0;
                }
                for (uint32_t s = 0; s < 3 && at < 0; ++s)
                    if (fits(s) && ((m & 1u && part[0][s] == id) || (m & 2u && part[1][s] == id))) at = static_cast<int>(s);
                for (uint32_t s = 0; s < 3 && at < 0; ++s)
                    if (fits(s)) at = static_cast<int>(s);
                if (at < 0) return false;
                for (uint32_t p = 0; p < 2; ++p)
                    if (m >> p & 1u) part[p][at] = id;
            }
        }
        return true;
    }

    // Levels: texture then ALU instructions, ends[n] past those of level n
    gpu::Vec<HInst> tex_list, alu_list;
    gpu::Vec<us::Node> ends;
    uint32_t tex_begin() const { return ends.size() > 1 ? ends[ends.size() - 2].tex_end : 0u; }
    uint32_t alu_begin() const { return ends.size() > 1 ? ends[ends.size() - 2].alu_end : 0u; }
    void close_level() { ends[ends.size() - 1] = {static_cast<uint16_t>(tex_list.size()), static_cast<uint16_t>(alu_list.size())}; }

    // Indirection level of each instruction: a texture instruction one above the producers of its coordinates, ALU
    // instructions in the level of their latest producer; outputs in the last level
    bool schedule() {
        const uint32_t n = code.size();
        gpu::Vec<uint32_t> level, def_at; // per instruction; per virtual register component: its producer
        ok &= level.resize(n) && def_at.resize(vregs * 4u);
        if (!ok) return false;
        for (uint32_t i = 0; i < vregs * 4u; ++i) def_at[i] = kNone;
        uint32_t top = 0;
        auto from = [&](uint32_t v, uint8_t mk, uint32_t& l, bool tex) {
            for (uint8_t k = 0; k < 4; ++k) {
                if (!(mk >> k & 1u) || v == kNone || def_at[v * 4u + k] == kNone) continue;
                const uint32_t p = def_at[v * 4u + k];
                const uint32_t need = level[p] + (tex || code[p].tex ? 1u : 0u) - (code[p].tex && !tex ? 1u : 0u);
                if (need > l) l = need;
            }
        };
        for (uint32_t i = 0; i < n; ++i) {
            const HInst& in = code[i];
            uint32_t l = 0;
            if (in.tex) {
                from(in.src, 15, l, true);
            } else {
                for (int u = 0; u < 2; ++u)
                    if (in.h[u].on)
                        for (const HArg* g : in.h[u].args())
                            if (g->kind == us::kTemp) from(g->index, arg_comps(*g, u, key.r500), l, false);
            }
            level[i] = l;
            if (l > top) top = l;
            uint32_t v0, v1;
            uint8_t m0, m1;
            writes(in, v0, m0, v1, m1);
            for (uint8_t k = 0; k < 4; ++k) {
                if (v0 != kNone && (m0 >> k & 1u)) def_at[v0 * 4u + k] = i;
                if (v1 != kNone && (m1 >> k & 1u)) def_at[v1 * 4u + k] = i;
            }
        }
        for (uint32_t i = 0; i < n; ++i)
            if (!code[i].tex && ((code[i].h[0].on && code[i].h[0].out) || (code[i].h[1].on && (code[i].h[1].out || code[i].h[1].wout)))) level[i] = top;
        if (top + 1u > (key.r500 ? 512u : 4u)) return fail("texture indirections");
        for (uint32_t l = 0; l <= top; ++l) {
            ok &= ends.push(us::Node{0, 0});
            for (uint32_t i = 0; i < n; ++i)
                if (level[i] == l && code[i].tex) ok &= tex_list.push(code[i]);
            for (uint32_t i = 0; i < n; ++i) {
                if (level[i] != l || code[i].tex) continue;
                const HInst& in = code[i];
                // the earliest instruction of the level a single half joins
                const int u = in.h[0].on ? 0 : 1;
                int at = -1;
                if (!in.locked && !(in.h[0].on && in.h[1].on)) {
                    for (uint32_t j = alu_list.size(); j-- > alu_begin();) {
                        const HInst& o = alu_list[j];
                        if (depends(in, o)) break;
                        if (o.locked || o.h[u].on) continue;
                        HInst t = o;
                        t.h[u] = in.h[u];
                        if (slots_fit(t)) at = static_cast<int>(j);
                    }
                }
                if (at >= 0) alu_list[at].h[u] = in.h[u];
                else ok &= alu_list.push(in);
            }
            if (alu_list.size() == alu_begin()) ok &= alu_list.push(HInst{}); // every level has ALU instructions
            close_level();
            if (!ok) return false;
        }
        return true;
    }

    bool allocate() {
        // live ranges in the order of the levels; a level's texture instructions read before any of them writes
        gpu::Vec<int32_t> first, last;
        ok &= first.resize(vregs) && last.resize(vregs);
        if (!ok) return false;
        for (uint32_t i = 0; i < vregs; ++i) first[i] = INT32_MAX, last[i] = -1;
        for (uint32_t v : input_vreg) first[v] = -1;
        int32_t pos = 0;
        auto def = [&](uint32_t v, int32_t p) {
            if (v != kNone && p < first[v]) first[v] = p;
        };
        auto use = [&](uint32_t v, int32_t p) {
            if (v != kNone && p > last[v]) last[v] = p;
        };
        uint32_t t = 0, a = 0;
        for (const us::Node& e : ends) {
            const int32_t t0 = pos, t1 = pos + static_cast<int32_t>(e.tex_end - t) - 1;
            for (; t < e.tex_end; ++t) def(tex_list[t].dst, t0), use(tex_list[t].src, t1), ++pos;
            for (; a < e.alu_end; ++a, ++pos)
                for (int u = 0; u < 2; ++u) {
                    const HHalf& h = alu_list[a].h[u];
                    if (!h.on) continue;
                    for (const HArg* g : h.args())
                        if (g->kind == us::kTemp) use(g->index, pos);
                    def(h.dst, pos);
                }
        }
        for (uint32_t v = 0; v < vregs; ++v)
            if (first[v] != INT32_MAX && last[v] < first[v]) last[v] = first[v];
        // linear scan in the order of the definitions
        gpu::Vec<uint32_t> order;
        for (uint32_t v = 0; v < vregs; ++v)
            if (first[v] != INT32_MAX) ok &= order.push(v);
        if (!ok) return false;
        for (uint32_t i = 1; i < order.size(); ++i)
            for (uint32_t j = i; j && first[order[j - 1]] > first[order[j]]; --j) {
                const uint32_t x = order[j];
                order[j] = order[j - 1], order[j - 1] = x;
            }
        const uint32_t limit = key.r500 ? 128u : 32u;
        gpu::Vec<int32_t> busy; // per register: last position of its range
        ok &= busy.resize(limit) && phys.resize(vregs);
        if (!ok) return false;
        for (uint32_t r = 0; r < limit; ++r) busy[r] = -2;
        uint32_t temps = 0;
        for (uint32_t v : order) {
            // a range may start where another ends: instructions read before they write
            uint32_t r = 0;
            while (r < limit && !(busy[r] < first[v] || (busy[r] == first[v] && first[v] >= 0))) ++r;
            if (r == limit) return fail("temporaries");
            busy[r] = last[v], phys[v] = r;
            if (r + 1u > temps) temps = r + 1u;
        }
        out.prog.temps = temps ? temps : 1u;
        for (uint32_t k = 0; k < out.inputs.size(); ++k) out.inputs[k].temp = static_cast<uint8_t>(phys[input_vreg[k]]);
        return true;
    }
    gpu::Vec<uint32_t> phys;

    us::Arg arg_of(const HArg& a) const {
        us::Arg r;
        r.kind = static_cast<us::Kind>(a.kind), r.swz = a.swz, r.mod = a.mod, r.sel = a.sel;
        r.index = static_cast<uint8_t>(a.kind == us::kTemp ? phys[a.index] : a.index);
        return r;
    }
    us::Half half_of(const HHalf& h) const {
        us::Half r;
        if (!h.on) return r;
        r.op = h.op, r.a = arg_of(h.a), r.b = arg_of(h.b), r.c = arg_of(h.c), r.clamp = h.clamp;
        r.dst = static_cast<uint8_t>(h.dst != kNone ? phys[h.dst] : 0xffu), r.wmask = h.wmask ? h.wmask : 7;
        r.out = h.out, r.omask = h.omask ? h.omask : 7, r.target = h.target, r.wout = h.wout;
        r.compute = !h.effect();
        return r;
    }
    bool build() {
        us::Program& p = out.prog;
        for (const HInst& t : tex_list) {
            us::Tex x;
            x.op = t.top, x.unit = t.unit, x.src = static_cast<uint8_t>(phys[t.src]);
            x.dst = static_cast<uint8_t>(t.dst != kNone ? phys[t.dst] : phys[t.src]);
            x.unscaled = t.unscaled;
            ok &= p.tex.push(x);
        }
        for (const HInst& a : alu_list) {
            us::Alu x;
            x.rgb = half_of(a.h[0]), x.alpha = half_of(a.h[1]);
            ok &= p.alu.push(x);
        }
        for (const us::Node& e : ends) ok &= p.nodes.push(e);
        const uint32_t max_consts = key.r500 ? 256u : 32u;
        if (out.consts.size() > max_consts) return fail("constants");
        ok &= p.consts.resize(out.consts.size() * 4u);
        if (!ok) return false;
        for (uint32_t i = 0; i < p.consts.size(); ++i) p.consts[i] = 0.0f;
        if (key.r500 ? !us::encode_r500(p, out.r500) : !us::encode_r300(p, out.r300)) return fail("program size");
        return true;
    }

    bool run() {
        for (const S::Inst& i : m.code)
            if (i.op == Op::kLoop) return fail("loops");
        if (!analyse()) return false;
        ok &= temp.resize(m.temps * 4u) && outl.resize(m.outputs.size() * 4u) && in_vreg.resize(m.inputs.size()) && in_lin.resize(m.inputs.size() * 4u);
        if (!ok) return false;
        for (uint32_t i = 0; i < m.inputs.size(); ++i) in_vreg[i] = kNone;
        for (CRef& l : in_lin) l = CRef{};
        for (uint32_t at = 0; at < m.code.size(); ++at) {
            if (m.code[at].op == Op::kRet && preds.empty()) break;
            if (!inst(at) || why) return false;
        }
        if (!outputs() || why) return false;
        eliminate();
        return ok && schedule() && allocate() && build();
    }
};

} // namespace

namespace {

// The module with the clip distances and the stipple ahead of its code. Distances: kills where an enabled one is negative
// (GL 4.6 13.7). Stipple (GL 2.1 3.4.2, 3.5.6): the pattern texture on key.stipple_unit read at the stipple coordinate or
// at the window position / 32, the fragment killed where it is below 1/2. coord: the stipple coordinate's input
bool prologue(const S::Module& m, const Key& key, S::Module& o, uint32_t& coord) {
    o.stage = m.stage, o.early_depth = m.early_depth, o.color0_all = m.color0_all, o.temps = m.temps;
    if (!o.inputs.copy_from(m.inputs) || !o.outputs.copy_from(m.outputs) || !o.cbufs.copy_from(m.cbufs) ||
        !o.samplers.copy_from(m.samplers) || !o.arrays.copy_from(m.arrays) || !o.imm.copy_from(m.imm))
        return false;
    coord = ~0u;
    auto inst = [&](S::Op op, S::Dst d, S::Src a, S::Src b = {}) {
        S::Inst in;
        in.op = op, in.dst = d, in.src[0] = a, in.src[1] = b, in.unit = key.stipple_unit;
        (void)o.code.push(in);
    };
    const uint32_t zero = o.imm_f(0.0f, 0.0f, 0.0f, 0.0f);
    for (uint32_t n = 0; n < 2; ++n) {
        if (!(key.clip >> 4 * n & 15u)) continue;
        uint32_t in = ~0u;
        for (uint32_t i = 0; i < o.inputs.size(); ++i)
            if (o.inputs[i].sem == S::Sem::kClipDist && o.inputs[i].index == n) in = i;
        if (in == ~0u) in = o.input(S::Sem::kClipDist, static_cast<uint8_t>(n));
        const uint32_t t = o.temp();
        inst(S::Op::kSlt, S::rdst(t, key.clip >> 4 * n & 15u), S::isrc(in), S::msrc(zero));
        for (uint32_t c = 0; c < 4; ++c)
            if (key.clip >> (4 * n + c) & 1u) inst(S::Op::kKill, S::Dst{}, S::rsrc(t, S::swz(c, c, c, c)));
    }
    if (key.stipple == kStippleNone) {
        for (const S::Inst& in : m.code) (void)o.code.push(in);
        return !o.failed();
    }
    if (key.stipple == kStipplePoly)
        for (uint32_t i = 0; i < o.inputs.size(); ++i)
            if (o.inputs[i].sem == S::Sem::kFragCoord) coord = i;
    if (coord == ~0u) coord = key.stipple == kStipplePoly ? o.input(S::Sem::kFragCoord) : o.input(S::Sem::kTexCoord, 0xfe);
    o.sampler(key.stipple_unit, S::TexTarget::k2D);
    const uint32_t t = o.temp(2), at = o.imm_f(1.0f / 32.0f, 1.0f / 32.0f, 0.0f, 0.0f), half = o.imm_f(0.5f, 0.5f, 0.5f, 0.5f);
    if (key.stipple == kStipplePoly) inst(S::Op::kMul, S::rdst(t, 3), S::isrc(coord), S::msrc(at)), inst(S::Op::kTex, S::rdst(t), S::rsrc(t));
    else { // a 1/256 of a pattern bit up: pixel centres exactly on a bit's start take it, as GL's counter, not the one before
        const uint32_t eps = o.imm_f(1.0f / 4096.0f, 1.0f / 4096.0f, 1.0f / 4096.0f, 1.0f / 4096.0f);
        inst(S::Op::kAdd, S::rdst(t), S::isrc(coord, S::swz(1, 1, 1, 1)), S::msrc(eps)), inst(S::Op::kTex, S::rdst(t), S::rsrc(t));
    }
    inst(S::Op::kSlt, S::rdst(t + 1, 1), S::rsrc(t, S::swz(0, 0, 0, 0)), S::msrc(half));
    inst(S::Op::kKill, S::Dst{}, S::rsrc(t + 1, S::swz(0, 0, 0, 0)));
    for (const S::Inst& in : m.code) (void)o.code.push(in);
    return !o.failed();
}

} // namespace

bool compile(const gpu::shader::Module& m, const Key& key, Program& out, const char** why) {
    out = Program{};
    if (m.stage != S::Stage::kFragment) return *why = "stage", false;
    if (!m.sbufs.empty() || !m.images.empty()) return *why = "storage", false;
    S::Module st;
    uint32_t coord = ~0u;
    const bool pro = key.stipple != kStippleNone || key.clip;
    if (pro && !prologue(m, key, st, coord)) return *why = "out of memory", false;
    Compiler c(pro ? st : m, key, out);
    if (!c.run()) return *why = c.why ? c.why : "out of memory", false;
    out.stipple = key.stipple, out.clip = key.clip, out.depth_clamp = key.depth_clamp, out.offset = key.offset;
    for (Input& in : out.inputs) {
        if (key.stipple == kStippleLine && in.io == coord) in.io = kStipple;
        else if (in.io >= m.inputs.size() && in.io < st.inputs.size() && st.inputs[in.io].sem == S::Sem::kClipDist) in.io = static_cast<uint8_t>(kClip0 + st.inputs[in.io].index);
    }
    return true;
}

} // namespace fb::r300::fs
