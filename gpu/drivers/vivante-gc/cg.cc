// Vivante GC shader compiler: shared shader IR to GC instructions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/vivante-gc/cg.h"
#include "drivers/vivante-gc/isa.h"
#include "drivers/vivante-gc/tex.h"

namespace fb::viv {

namespace sh = gpu::shader;
using isa::Cond;
using isa::Dst;
using isa::Inst;
using isa::Opc;
using isa::Src;
using isa::Type;

ShaderLimits shader_limits(const Ident& id) {
    ShaderLimits l;
    l.halti = id.halti();
    l.temps = id.register_max, l.uniforms = id.num_constants, l.instructions = id.instruction_count;
    l.varyings = id.varyings_count;
    l.sign_floor_ceil = id.has(Feat::kSignFloorCeil), l.sqrt_trig = id.has(Feat::kSqrtTrig);
    l.fast_transcendentals = id.has(Feat::kFastTranscendentals);
    l.one_const_limit = !id.has(Feat::kNoOneConstLimit);
    const TexUnits u = tex_units(id);
    l.fs_units = u.fs, l.vs_units = u.vs, l.vs_sampler_base = u.vs_base;
    l.rts = l.halti >= 2 ? 8 : l.halti >= 0 ? 4 : 1;
    l.movai = id.has(Feat::kSupportMovai);
    return l;
}

namespace {

constexpr uint32_t kOneOverPi = 0x3ea2f983u, kTwoOverPi = 0x3f22f983u, kHalf = 0x3f000000u, kOne = 0x3f800000u;
Src negated(Src s) {
    // an immediate's neg bit is one of its value bits: a float immediate flips its sign bit (bit 19, in amode)
    if (s.group == isa::Group::kImm) s.amode ^= (s.amode >> 1) == static_cast<uint8_t>(isa::ImmKind::kF20) ? 1u : 0u;
    else s.neg = !s.neg;
    return s;
}

constexpr uint32_t kNoTarget = ~0u;

// Target of the coordinates of a shadow target, and the component of its reference (ir.h)
sh::TexTarget base_target(sh::TexTarget t) {
    using TT = sh::TexTarget;
    switch (t) {
    case TT::kShadow1D: return TT::k1D;
    case TT::kShadow2D: return TT::k2D;
    case TT::kShadowCube: return TT::kCube;
    case TT::kShadow2DArray: return TT::k2DArray;
    case TT::kShadow1DArray: return TT::k1DArray;
    case TT::kShadowRect: return TT::kRect;
    case TT::kShadowCubeArray: return TT::kCubeArray;
    default: return t;
    }
}
int32_t ref_comp(sh::TexTarget t) {
    using TT = sh::TexTarget;
    switch (t) {
    case TT::kShadow1D: return 1;
    case TT::kShadow2D: case TT::kShadow1DArray: case TT::kShadowRect: return 2;
    case TT::kShadowCube: case TT::kShadow2DArray: return 3;
    default: return -1;
    }
}

uint8_t comp(uint8_t s, uint32_t c) { return sh::swz_comp(s, static_cast<uint8_t>(c)); }

// Swizzle that reads component c of s in every lane
uint8_t rep_of(uint8_t s, uint32_t c) { return isa::swiz_rep(comp(s, c)); }

Src with_swz(Src s, uint8_t swz) {
    if (s.group != isa::Group::kImm) s.swz = swz;
    return s;
}

bool same_reg(const Src& a, const Src& b) { return a.use && b.use && a.group == b.group && a.reg == b.reg && a.amode == b.amode; }

uint32_t fbits(float f) { return __builtin_bit_cast(uint32_t, f); }

class Cg {
public:
    Cg(const ShaderLimits& l, const sh::Module& m, Shader& s, const CgOptions& o) : _l(l), _m(m), _s(s), _o(o) {}
    const char* run();

private:
    struct Ctl {
        bool loop;
        uint32_t at; // loop: first instruction; if: the branch to patch
    };
    struct Brk {
        uint32_t inst, depth;
    };

    const ShaderLimits& _l;
    const sh::Module& _m;
    Shader& _s;
    const CgOptions& _o;
    gpu::Vec<Inst> _code;
    gpu::Vec<Ctl> _ctl;
    gpu::Vec<Brk> _brk;   // breaks of the loops, depth = loop nesting
    gpu::Vec<uint32_t> _ret; // branches to the end
    gpu::Vec<uint8_t> _back; // two-sided colour: register of the back colour of each colour input
    uint32_t _out_base = 0, _tmp_base = 0, _scr_base = 0, _scr = 0, _scr_max = 0, _loops = 0;
    uint32_t _consts = 0; // scalar constants of the compiler after the module's immediates
    const char* _err = nullptr;
    // Relative addressing: each indexed temp array group and constant buffer has a zero register (vec4) behind it
    // and, with float indices (before HALTI2), one ahead; indices clamp onto them, so reads outside give 0
    gpu::Vec<uint32_t> _treg;              // GC register of each module temp
    gpu::Vec<uint32_t> _gfirst, _gend;     // temp array groups (overlapping arrays merged)
    gpu::Vec<uint32_t> _zeros;             // zero registers, cleared in the prologue
    bool _rel_t = false, _rel_c = false;
    // Address register components: what each holds; uniforms are indexed through a.y to a.w only (UNVERIFIED:
    // SH_NO_INDEX_CONST_ON_A0 of the blob's feature database)
    struct Addr {
        bool valid = false;
        bool cbuf = false;
        uint8_t comp = 0;
        uint32_t rel = 0, region = 0, off = 0, age = 0;
    };
    Addr _a[4];
    uint8_t _a_busy = 0;
    uint32_t _a_clock = 0;
    // A destination written through a scratch register after the instruction: relative, or an array element
    // that a relative source of the same instruction may read
    bool _via = false;
    struct Pend {
        bool use = false;
        sh::Dst d;
        uint32_t reg = 0;
    } _pend;

    bool fail(const char* why) {
        if (!_err) _err = why;
        return false;
    }
    uint32_t scratch() {
        const uint32_t r = _scr_base + _scr++;
        if (_scr > _scr_max) _scr_max = _scr;
        return r;
    }
    Type ftype() const { return _l.ints() ? Type::kU32 : Type::kF32; } // of booleans

    bool layout();
    bool layout_temps();
    int32_t array_of(uint32_t t) const;
    int32_t addr(uint32_t rel, uint8_t rc, bool cbuf, uint32_t region, uint32_t off, uint32_t len);
    bool rel_array(uint32_t index, uint32_t& ai);
    void addr_written(const sh::Dst& d);
    void flush_dst();
    void trunc_to(const Dst& d, Src a, bool sat = false);
    Src opnd(const sh::Src& s, bool float_mods = true);
    Src konst(uint32_t bits);
    bool dst(const sh::Dst& d, Dst& out);
    void emit(Inst in);
    Inst alu(Opc op, Type t, Dst d, Src s0, Src s1, Src s2, Cond c = Cond::kTrue, bool sat = false) {
        Inst in;
        in.op = op, in.type = t, in.dst = d, in.src[0] = s0, in.src[1] = s1, in.src[2] = s2, in.cond = c, in.sat = sat;
        return in;
    }
    void branch(Cond c, Type t, Src s0, uint32_t target) {
        Inst in;
        in.op = Opc::kBranch, in.cond = c, in.type = t, in.src[0] = s0, in.target = target;
        emit(in);
    }
    void scalar(Opc op, const Dst& d, bool sat, Src a, bool two_factor);
    void floor_to(uint32_t reg, Src a, bool ceil);
    uint32_t sign_zero(Src a);
    bool inst(const sh::Inst& in);
    bool inst_body(const sh::Inst& in, sh::OpClass cls);
    bool float_op(const sh::Inst& in, const Dst& d, bool sat);
    bool int_op(const sh::Inst& in, const Dst& d);
    void imul(const Dst& d, Src a, Src b);
    void div_op(sh::Op op, const Dst& d, Src a, Src b);
    bool addr_op(const sh::Inst& in, const Dst& d);
    bool flow(const sh::Inst& in);
    bool tex(const sh::Inst& in);
    bool txs(const sh::Inst& in, sh::TexTarget bt);
    bool load(const sh::Inst& in);
    bool store(const sh::Inst& in);
    bool atomic(const sh::Inst& in);
    Src drv_src(uint8_t kind, uint8_t unit);
    void prologue();
    void epilogue();
    void smooth_point();
    void depth_prologue();
};

bool Cg::layout() {
    const bool fs = _m.stage == sh::Stage::kFragment, cs = _m.stage == sh::Stage::kCompute;
    if (!fs && !cs && _m.stage != sh::Stage::kVertex) return fail("only vertex, fragment and compute shaders");
    if (cs && !_l.ints()) return fail("compute shaders before HALTI2");
    if (cs && _m.shared_bytes > 16384) return fail("shared memory too large");
    if (cs && !_m.outputs.empty()) return fail("compute shader outputs");
    if (!_s.in_reg.resize(_m.inputs.size()) || !_s.out_reg.resize(_m.outputs.size())) return fail("out of memory");
    uint32_t regs = fs ? 1 : cs ? 2 : 0; // CS: t0 = local ID, t1 = workgroup ID
    for (uint32_t i = 0; i < _m.inputs.size(); ++i) {
        const sh::Io& io = _m.inputs[i];
        if (cs) {
            if (io.sem == sh::Sem::kLocalId) {
                _s.in_reg[i] = 0;
                continue;
            }
            if (io.sem == sh::Sem::kGroupId) {
                _s.in_reg[i] = 1;
                continue;
            }
            if (io.sem == sh::Sem::kNumGroups || io.sem == sh::Sem::kGlobalId || io.sem == sh::Sem::kLocalIndex) {
                _s.in_reg[i] = static_cast<uint8_t>(regs++);
                continue;
            }
            return fail("compute input");
        }
        if (fs && io.sem == sh::Sem::kFragCoord) {
            _s.in_reg[i] = 0;
            continue;
        }
        if (fs && io.sem == sh::Sem::kFrontFace) continue;
        // Vertex and instance id come as floats from streams of the indices (draw.cc), converted in the prologue;
        // they are integers, which the cores have from HALTI2 (Mesa etnaviv_screen.c:189)
        if (!fs && (io.sem == sh::Sem::kVertexId || io.sem == sh::Sem::kInstanceId)) {
            if (!_l.ints()) return fail(io.sem == sh::Sem::kVertexId ? "vertex id before HALTI2 (integers)" : "instance id before HALTI2 (integers)");
            _s.in_reg[i] = static_cast<uint8_t>(regs++);
            continue;
        }
        if (io.sem == sh::Sem::kVertexId || io.sem == sh::Sem::kInstanceId || io.sem == sh::Sem::kFrontFace ||
            (!fs && io.sem == sh::Sem::kPointCoord) || io.sem == sh::Sem::kPrimitiveId || io.sem == sh::Sem::kSampleId ||
            io.sem == sh::Sem::kSamplePos || io.sem == sh::Sem::kSampleMask || io.sem == sh::Sem::kHelper)
            return fail("system value input");
        if (io.sample || io.centroid || io.interp == sh::Interp::kNoPerspective) return fail("input interpolation");
        _s.in_reg[i] = !fs && i < 32 && (_o.uniform_inputs >> i & 1u) ? Shader::kNoReg : static_cast<uint8_t>(regs++);
    }
    // The varyings of the back colours follow those of the inputs, then registers of the front face
    if (fs && _o.two_side) {
        if (!_back.resize(_m.inputs.size())) return fail("out of memory");
        for (uint32_t i = 0; i < _m.inputs.size(); ++i)
            if (_m.inputs[i].sem == sh::Sem::kColor) _back[i] = static_cast<uint8_t>(regs++);
    }
    if (fs && _o.depth_clamp) _s.zw_reg = static_cast<uint8_t>(regs++);
    if (fs && _o.point_smooth) _s.smooth_reg = static_cast<uint8_t>(regs++);
    for (uint32_t n = 0; fs && n < 2; ++n) {
        if (!(_o.clip >> 4 * n & 15u)) continue;
        for (uint32_t i = 0; i < _m.inputs.size(); ++i)
            if (_m.inputs[i].sem == sh::Sem::kClipDist && _m.inputs[i].index == n) _s.clip_reg[n] = _s.in_reg[i];
        if (_s.clip_reg[n] == Shader::kNoReg) _s.clip_reg[n] = static_cast<uint8_t>(regs++), _s.clip_extra |= static_cast<uint8_t>(1u << n);
    }
    if (fs && regs - 1 > _l.varyings) return fail("too many varyings");
    for (uint32_t i = 0; fs && i < _m.inputs.size(); ++i)
        if (_m.inputs[i].sem == sh::Sem::kFrontFace) _s.in_reg[i] = static_cast<uint8_t>(regs++);
    _out_base = regs;
    for (uint32_t o = 0; o < _m.outputs.size(); ++o) {
        const sh::Io& io = _m.outputs[o];
        if (fs && !(io.sem == sh::Sem::kColor && io.index < _l.rts) && io.sem != sh::Sem::kDepth) return fail("fragment output");
        if (!fs && io.sem != sh::Sem::kPosition && io.sem != sh::Sem::kGeneric && io.sem != sh::Sem::kColor &&
            io.sem != sh::Sem::kBackColor && io.sem != sh::Sem::kTexCoord && io.sem != sh::Sem::kFog &&
            io.sem != sh::Sem::kPointSize && io.sem != sh::Sem::kClipDist)
            return fail("vertex output");
        _s.out_reg[o] = static_cast<uint8_t>(regs++);
    }
    if (!fs && _o.depth_clamp) _s.zw_reg = static_cast<uint8_t>(regs++);
    _tmp_base = regs;
    if (!layout_temps()) return false;
    if (!_m.images.empty()) return fail("images");
    // Storage buffers are read with LOAD (HALTI2, Mesa's UBO loads), the address a driver uniform
    if (!_m.sbufs.empty() && !_l.ints()) return fail("storage buffers before HALTI2");
    for (const sh::Sampler& s : _m.samplers) {
        using TT = sh::TexTarget;
        const TT b = base_target(s.target);
        if (b != TT::k2D && b != TT::k1D && b != TT::k3D && b != TT::kCube && b != TT::k1DArray && b != TT::k2DArray &&
            b != TT::kRect)
            return fail("texture target");
        if ((b == TT::k3D || b == TT::k1DArray || b == TT::k2DArray) && _l.halti < 0)
            return fail("3D and array textures need HALTI0");
        if (s.ret != sh::TexRet::kFloat) return fail("integer textures");
        if (s.unit >= (fs ? _l.fs_units : _l.vs_units)) return fail("texture unit");
    }
    if (!_s.cbuf_base.resize(_m.cbufs.size())) return fail("out of memory");
    uint32_t u = _rel_c && !_l.ints() && !_m.cbufs.empty() ? 1 : 0;
    for (uint32_t i = 0; i < _m.cbufs.size(); ++i) _s.cbuf_base[i] = u, u += _m.cbufs[i].vec4s + (_rel_c ? 1 : 0);
    _s.in_uniform_base = u;
    for (uint32_t i = 0; i < _m.inputs.size(); ++i) u += _s.in_reg[i] == Shader::kNoReg;
    // Driver uniforms and spare TE units the texture instructions need
    _s.drv_base = u;
    auto need = [&](uint8_t kind, uint8_t unit) {
        for (const Shader::Drv& x : _s.drv)
            if (x.kind == kind && x.unit == unit) return true;
        return _s.drv.push({kind, unit});
    };
    if (fs && ((_o.depth_clamp && !need(Shader::kDrvDepth, 0)) || (_o.depth_offset && !need(Shader::kDrvDepthOffset, 0))))
        return fail("out of memory");
    if (cs) {
        for (const sh::Io& io : _m.inputs) {
            if (io.sem == sh::Sem::kNumGroups && !need(Shader::kDrvNumGroups, 0)) return fail("out of memory");
            if ((io.sem == sh::Sem::kGlobalId || io.sem == sh::Sem::kLocalIndex) && !need(Shader::kDrvLocalSize, 0))
                return fail("out of memory");
        }
    }
    for (const sh::Inst& in : _m.code) {
        if (sh::op_info(in.op).cls != sh::OpClass::kMem) continue;
        const bool shared = cs && (in.op == sh::Op::kLdS || in.op == sh::Op::kStS || in.op == sh::Op::kAtomS);
        if (!shared && in.op != sh::Op::kLdG && in.op != sh::Op::kStG && in.op != sh::Op::kAtomG)
            return fail("memory operation other than on a storage buffer");
        if (!_l.ints()) return fail("storage buffers before HALTI2");
        if (!shared && !need(Shader::kDrvSbufAddr, in.unit)) return fail("out of memory");
    }
    const uint32_t base = fs ? 0 : _l.vs_sampler_base, units = fs ? _l.fs_units : _l.vs_units;
    for (const sh::Inst& in : _m.code) {
        if (sh::op_info(in.op).cls != sh::OpClass::kTex || in.unit >= gpu::pipe::kMaxUnits) continue;
        const uint8_t unit = static_cast<uint8_t>(in.unit);
        const bool rect = base_target(in.target) == sh::TexTarget::kRect || (_o.tex[unit] & kTexUnnormalized);
        if ((in.op == sh::Op::kTxs || in.op == sh::Op::kTxf) && !need(Shader::kDrvTexSize, unit)) return fail("out of memory");
        if (rect && in.op != sh::Op::kTxs && in.op != sh::Op::kTxf && !need(Shader::kDrvTexScale, unit))
            return fail("out of memory");
        const uint32_t fx = _o.tex[unit];
        if ((fx & kTexBorder * 7) && in.op != sh::Op::kTxs && in.op != sh::Op::kTxf &&
            (!need(Shader::kDrvBorder, unit) || ((fx & (kTexLinear | kTexLevels)) && !need(Shader::kDrvTexDims, unit)) ||
             ((fx & kTexLevels) && !need(Shader::kDrvTexLod, unit))))
            return fail("out of memory");
        bool have = in.op != sh::Op::kTxf;
        for (const Shader::Fetch& f : _s.fetch) have |= f.unit == unit;
        if (have) continue;
        // the highest unit of the stage that no sampler of the module takes
        uint32_t spare = units;
        for (uint32_t k = units; k-- > 0 && spare == units;) {
            bool used = false;
            for (const sh::Sampler& smp : _m.samplers) used |= smp.unit == k;
            for (const Shader::Fetch& f : _s.fetch) used |= f.tex_id == base + k;
            if (!used) spare = k;
        }
        if (spare == units) return fail("no spare sampler unit for TXF");
        if (!_s.fetch.push({unit, static_cast<uint8_t>(base + spare)})) return fail("out of memory");
    }
    if (fs && _o.stipple) {
        uint32_t spare = units;
        for (uint32_t k = units; k-- > 0 && spare == units;) {
            bool used = false;
            for (const sh::Sampler& smp : _m.samplers) used |= smp.unit == k;
            for (const Shader::Fetch& f : _s.fetch) used |= f.tex_id == k;
            if (!used) spare = k;
        }
        if (spare == units) return fail("no spare sampler unit for the polygon stipple");
        _s.stipple_unit = static_cast<uint8_t>(spare);
    }
    u += static_cast<uint32_t>(_s.drv.size());
    _s.imm_base = u;
    if (!_s.imm.copy_from(_m.imm)) return fail("out of memory");
    return true;
}

// GC registers of the module temps. Arrays that are indexed get zero registers around their group.
bool Cg::layout_temps() {
    for (const sh::Inst& in : _m.code) {
        const uint8_t ns = sh::op_info(in.op).srcs;
        for (uint8_t i = 0; i < ns && i < 3; ++i) {
            if (in.src[i].rel == sh::kNoRel) continue;
            if (in.src[i].file == sh::File::kTemp) _rel_t = true;
            else if (in.src[i].file == sh::File::kConst) _rel_c = true;
            else return fail("relative addressing of this file");
        }
        _rel_t |= in.dst.rel != sh::kNoRel;
    }
    if (!_treg.resize(_m.temps)) return fail("out of memory");
    // groups of overlapping arrays in the order of their first temp
    for (const sh::TempArray& a : _m.arrays) {
        uint32_t f = a.first, e = a.first + a.len;
        for (uint32_t g = 0; g < _gfirst.size();) {
            if (_gfirst[g] < e && f < _gend[g]) {
                f = _gfirst[g] < f ? _gfirst[g] : f, e = _gend[g] > e ? _gend[g] : e;
                _gfirst[g] = _gfirst.back(), _gend[g] = _gend.back(), _gfirst.pop(), _gend.pop();
                g = 0;
                continue;
            }
            ++g;
        }
        uint32_t at = 0;
        while (at < _gfirst.size() && _gfirst[at] < f) ++at;
        if (!_gfirst.push(0) || !_gend.push(0)) return fail("out of memory");
        for (uint32_t k = static_cast<uint32_t>(_gfirst.size()) - 1; k > at; --k) _gfirst[k] = _gfirst[k - 1], _gend[k] = _gend[k - 1];
        _gfirst[at] = f, _gend[at] = e;
    }
    const bool before = _rel_t && !_l.ints();
    uint32_t r = _tmp_base, g = 0, last = ~0u;
    for (uint32_t t = 0; t < _m.temps; ++t) {
        // the zero register behind the group before serves as the one ahead of this one
        if (before && g < _gfirst.size() && _gfirst[g] == t && last != t) {
            if (!_zeros.push(r++)) return fail("out of memory");
        }
        _treg[t] = r++;
        if (_rel_t && g < _gfirst.size() && _gend[g] == t + 1) {
            if (!_zeros.push(r++)) return fail("out of memory");
            last = t + 1, ++g;
        }
    }
    _scr_base = r;
    return true;
}

// The first array holding temp t, as the IR picks it for a relative index; -1: none
int32_t Cg::array_of(uint32_t t) const {
    for (uint32_t i = 0; i < _m.arrays.size(); ++i)
        if (t >= _m.arrays[i].first && t - _m.arrays[i].first < _m.arrays[i].len) return static_cast<int32_t>(i);
    return -1;
}

// The array of a relative temp access; it has to fill its group, whose zero registers stand for its bounds
bool Cg::rel_array(uint32_t index, uint32_t& ai) {
    const int32_t a = array_of(index);
    if (a < 0) return fail("relative temp outside of an array");
    ai = static_cast<uint32_t>(a);
    const sh::TempArray& ar = _m.arrays[ai];
    for (uint32_t g = 0; g < _gfirst.size(); ++g)
        if (_gfirst[g] <= ar.first && ar.first < _gend[g])
            return (_gfirst[g] == ar.first && _gend[g] == ar.first + ar.len) || fail("relative addressing of overlapping temp arrays");
    return fail("relative temp outside of an array");
}

// Address register component holding element off + r[rel].rc of a region of len vec4s, clamped onto the zero
// registers: integers (HALTI2) to [0, len] unsigned from the region's first register, float indices to
// [0, len + 1] from the zero register ahead (NaN to 0). -1 when no component is free.
int32_t Cg::addr(uint32_t rel, uint8_t rc, bool cbuf, uint32_t region, uint32_t off, uint32_t len) {
    for (uint32_t c = 0; c < 4; ++c) {
        Addr& x = _a[c];
        if (x.valid && x.rel == rel && x.comp == rc && x.cbuf == cbuf && x.region == region && x.off == off) {
            _a_busy |= static_cast<uint8_t>(1u << c), x.age = ++_a_clock;
            return static_cast<int32_t>(c);
        }
    }
    int32_t c = -1;
    for (uint32_t k = cbuf ? 1 : 0; k < 4; ++k) {
        if (_a_busy >> k & 1) continue;
        if (c < 0 || !_a[k].valid || (_a[c].valid && _a[k].age < _a[c].age)) c = static_cast<int32_t>(k);
        if (!_a[k].valid) break;
    }
    if (c < 0) {
        fail("too many relative operands in one instruction");
        return -1;
    }
    const Src idx = isa::temp(_treg[rel], isa::swiz_rep(rc));
    const uint32_t t = scratch();
    const Dst tx = isa::temp_dst(t, 0x1);
    const Src ts = isa::temp(t, isa::swiz_rep(0));
    Inst mv;
    mv.dst.mask = static_cast<uint8_t>(1u << c);
    if (_l.ints()) {
        Src e = idx;
        if (off) emit(alu(Opc::kAdd, Type::kS32, tx, idx, {}, konst(off))), e = ts;
        // negative indices are large unsigned ones: both become len
        emit(alu(Opc::kSelect, Type::kU32, tx, e, konst(len), e, Cond::kGt));
        if (_l.movai) {
            mv.op = Opc::kMovai, mv.type = Type::kU32;
        } else {
            emit(alu(Opc::kI2f, Type::kU32, tx, ts, {}, {}));
            mv.op = Opc::kMovar;
        }
    } else {
        emit(alu(Opc::kAdd, Type::kF32, tx, idx, {}, konst(fbits(static_cast<float>(off + 1)))));
        emit(alu(Opc::kSelect, Type::kF32, tx, konst(0), ts, konst(0), Cond::kLe));
        emit(alu(Opc::kSelect, Type::kF32, tx, ts, konst(fbits(static_cast<float>(len + 1))), ts, Cond::kGt));
        mv.op = Opc::kMovar;
    }
    mv.src[2] = ts;
    emit(mv);
    _a[c] = {true, cbuf, rc, rel, region, off, ++_a_clock};
    _a_busy |= static_cast<uint8_t>(1u << c);
    return c;
}

// A write of the module ends what the address register holds of it
void Cg::addr_written(const sh::Dst& d) {
    if (d.file != sh::File::kTemp) return;
    const int32_t arr = d.rel != sh::kNoRel ? array_of(d.index) : -1;
    for (Addr& x : _a) {
        if (!x.valid) continue;
        if (d.rel == sh::kNoRel ? x.rel == d.index && (d.mask >> x.comp & 1) : array_of(x.rel) == arr) x.valid = false;
    }
}

// The pending destination from its scratch register; out of range relative writes land in the zero registers,
// which are cleared again
void Cg::flush_dst() {
    if (!_pend.use) return;
    _pend.use = false;
    const sh::Dst& d = _pend.d;
    if (d.rel == sh::kNoRel) {
        const uint32_t reg = d.file == sh::File::kTemp ? _treg[d.index] : _out_base + d.index;
        emit(alu(Opc::kMov, ftype(), isa::temp_dst(reg, d.mask), {}, {}, isa::temp(_pend.reg)));
        return;
    }
    uint32_t ai = 0;
    if (!rel_array(d.index, ai)) return;
    const sh::TempArray& ar = _m.arrays[ai];
    const int32_t c = addr(d.rel, d.rel_comp, false, ai, d.index - ar.first, ar.len);
    if (c < 0) return;
    const uint32_t base = _treg[ar.first];
    Dst o = isa::temp_dst(_l.ints() ? base : base - 1, d.mask);
    o.amode = static_cast<uint8_t>(c + 1);
    emit(alu(Opc::kMov, ftype(), o, {}, {}, isa::temp(_pend.reg)));
    if (!_l.ints()) emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(base - 1, d.mask), {}, {}, konst(0)));
    emit(alu(Opc::kMov, ftype(), isa::temp_dst(base + ar.len, d.mask), {}, {}, konst(0)));
}

// Scalar constant of the compiler: an inline immediate where the cores have them, else a uniform
Src Cg::konst(uint32_t bits) {
    if (_l.immediates()) {
        if (!(bits & 0xfff)) return isa::immediate(isa::ImmKind::kF20, bits >> 12);
        if (bits < (1u << 20)) return isa::immediate(isa::ImmKind::kU20, bits);
        if (bits >= 0xfff80000u) return isa::immediate(isa::ImmKind::kS20, bits & 0xfffff);
    }
    const uint32_t first = static_cast<uint32_t>(_m.imm.size());
    for (uint32_t i = first; i < first + _consts; ++i)
        if (_s.imm[i] == bits) return isa::uniform(_s.imm_base + i / 4, isa::swiz_rep(static_cast<uint8_t>(i % 4)));
    const uint32_t i = first + _consts++;
    if (i % 4 == 0 && (!_s.imm.push(0) || !_s.imm.push(0) || !_s.imm.push(0) || !_s.imm.push(0))) fail("out of memory");
    if (i < _s.imm.size()) _s.imm[i] = bits;
    return isa::uniform(_s.imm_base + i / 4, isa::swiz_rep(static_cast<uint8_t>(i % 4)));
}

Src Cg::opnd(const sh::Src& s, bool float_mods) {
    Src r;
    if (s.file == sh::File::kNone) return r;
    switch (s.file) {
    case sh::File::kTemp: {
        if (s.rel == sh::kNoRel) {
            r = isa::temp(_treg[s.index]);
            break;
        }
        uint32_t ai = 0;
        if (!rel_array(s.index, ai)) return r;
        const sh::TempArray& ar = _m.arrays[ai];
        const int32_t c = addr(s.rel, s.rel_comp, false, ai, s.index - ar.first, ar.len);
        if (c < 0) return r;
        r = isa::temp(_treg[ar.first] - (_l.ints() ? 0 : 1));
        r.amode = static_cast<uint8_t>(c + 1);
        break;
    }
    case sh::File::kInput:
        if (s.index < _s.in_reg.size() && _s.in_reg[s.index] == Shader::kNoReg) {
            uint32_t k = 0;
            for (uint32_t i = 0; i < s.index; ++i) k += _s.in_reg[i] == Shader::kNoReg;
            r = isa::uniform(_s.in_uniform_base + k);
        } else {
            r = isa::temp(_s.in_reg[s.index]);
        }
        break;
    case sh::File::kOutput: r = isa::temp(_out_base + s.index); break;
    case sh::File::kConst: {
        uint32_t k = 0;
        while (k < _m.cbufs.size() && _m.cbufs[k].binding != s.buf) ++k;
        if (k == _m.cbufs.size()) {
            fail("constant buffer");
            return r;
        }
        if (s.rel == sh::kNoRel) {
            r = isa::uniform(_s.cbuf_base[k] + s.index);
            break;
        }
        const int32_t c = addr(s.rel, s.rel_comp, true, k, s.index, _m.cbufs[k].vec4s);
        if (c < 0) return r;
        r = isa::uniform(_s.cbuf_base[k] - (_l.ints() ? 0 : 1));
        r.amode = static_cast<uint8_t>(c + 1);
        break;
    }
    case sh::File::kImm: {
        const uint32_t* v = _m.imm.data() + size_t{s.index} * 4;
        const uint32_t x = v[comp(s.swizzle, 0)];
        bool one = true;
        for (uint32_t c = 1; c < 4; ++c) one &= v[comp(s.swizzle, c)] == x;
        if (one && _l.immediates()) {
            uint32_t bits = x;
            if (float_mods && s.abs) bits &= 0x7fffffffu;
            if (float_mods && s.neg) bits ^= 0x80000000u;
            const Src k = konst(bits);
            if (k.group == isa::Group::kImm) return k;
        }
        r = isa::uniform(_s.imm_base + s.index);
        break;
    }
    default: fail("operand file"); return r;
    }
    r.swz = s.swizzle;
    r.neg = float_mods && s.neg, r.abs = float_mods && s.abs;
    return r;
}

bool Cg::dst(const sh::Dst& d, Dst& out) {
    if ((d.rel != sh::kNoRel || _via) && d.file == sh::File::kTemp) {
        _pend = {true, d, scratch()};
        out = isa::temp_dst(_pend.reg, d.mask);
        return true;
    }
    if (d.rel != sh::kNoRel) return fail("relative addressing of this file");
    if (d.file == sh::File::kTemp) out = isa::temp_dst(_treg[d.index], d.mask);
    else if (d.file == sh::File::kOutput) out = isa::temp_dst(_out_base + d.index, d.mask);
    else return fail("destination file");
    return true;
}

// Reads of a second uniform go through a scratch register where the cores read one per instruction
void Cg::emit(Inst in) {
    if (_l.one_const_limit) {
        const Src* first = nullptr;
        for (Src& s : in.src) {
            if (!s.use || (s.group != isa::Group::kUniform && s.group != isa::Group::kUniformHi)) continue;
            if (!first) {
                first = &s;
                continue;
            }
            if (same_reg(*first, s)) continue;
            const uint32_t t = scratch();
            Src u = s;
            u.swz = isa::kSwzId, u.neg = u.abs = false;
            if (!_code.push(alu(Opc::kMov, Type::kF32, isa::temp_dst(t), {}, {}, u))) fail("out of memory");
            s.group = isa::Group::kTemp, s.reg = static_cast<uint16_t>(t), s.amode = 0;
        }
    }
    if (!_code.push(in)) fail("out of memory");
}

// One instruction per distinct source component: the scalar units read .x of the swizzled source. With two_factor the
// result is the product of .x and .y the unit writes (Mesa etnaviv_nir.c:113-135).
void Cg::scalar(Opc op, const Dst& d, bool sat, Src a, bool two_factor) {
    uint32_t groups = 0;
    for (uint32_t sc = 0; sc < 4; ++sc)
        for (uint32_t c = 0; c < 4; ++c)
            if (d.mask >> c & 1 && comp(a.swz, c) == sc) {
                ++groups;
                break;
            }
    const bool via = groups > 1 && a.group == isa::Group::kTemp && a.reg == d.reg;
    const uint32_t target = via ? scratch() : d.reg;
    const uint32_t pair = two_factor ? scratch() : 0;
    for (uint32_t sc = 0; sc < 4; ++sc) {
        uint8_t mask = 0;
        for (uint32_t c = 0; c < 4; ++c)
            if (d.mask >> c & 1 && comp(a.swz, c) == sc) mask |= static_cast<uint8_t>(1u << c);
        if (!mask) continue;
        const Src s = with_swz(a, isa::swiz_rep(static_cast<uint8_t>(sc)));
        if (two_factor) {
            Inst two = alu(op, Type::kF32, isa::temp_dst(pair, 0x3), {}, {}, s);
            two.rounding = 1; // round toward zero as Mesa runs them (etnaviv_compiler_nir_emit.c:182)
            emit(two);
            emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(target, mask), isa::temp(pair, isa::swiz_rep(0)),
                     isa::temp(pair, isa::swiz_rep(1)), {}, Cond::kTrue, sat && !via));
        } else {
            emit(alu(op, Type::kF32, isa::temp_dst(target, mask), {}, {}, s, Cond::kTrue, sat && !via));
        }
    }
    if (via) emit(alu(Opc::kMov, Type::kF32, d, {}, {}, isa::temp(target), Cond::kTrue, sat));
}

// floor or ceil of a into reg (all components)
void Cg::floor_to(uint32_t reg, Src a, bool ceil) {
    if (_l.sign_floor_ceil) {
        emit(alu(ceil ? Opc::kCeil : Opc::kFloor, Type::kF32, isa::temp_dst(reg), {}, {}, a));
        return;
    }
    // floor = a - frc(a), ceil = a + frc(-a)
    const uint32_t f = scratch(), z = ceil ? sign_zero(a) : 0;
    Src n = a;
    if (ceil) n.neg = !n.neg;
    emit(alu(Opc::kFrc, Type::kF32, isa::temp_dst(f), {}, {}, n));
    emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(reg), a, {}, isa::Src{true, isa::Group::kTemp, static_cast<uint16_t>(f),
                                                                         isa::kSwzId, !ceil, false, 0}));
    if (ceil) emit(alu(Opc::kSelect, Type::kF32, isa::temp_dst(reg), isa::temp(reg), isa::temp(reg), isa::temp(z), Cond::kNz));
}

// a · 0 into scratch: zeros with the sign of a, for results where x + -x gave +0 (ceil(-0.5), round(-0.25) are -0)
uint32_t Cg::sign_zero(Src a) {
    const uint32_t z = scratch();
    emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(z), a, konst(0), {}));
    return z;
}

// trunc(a) into d: ceil below 0, floor from 0
void Cg::trunc_to(const Dst& d, Src a, bool sat) {
    const uint32_t fl = scratch(), ce = scratch();
    floor_to(fl, a, false);
    floor_to(ce, a, true);
    emit(alu(Opc::kSelect, Type::kF32, d, a, isa::temp(ce), isa::temp(fl), Cond::kLz, sat));
}

bool Cg::float_op(const sh::Inst& in, const Dst& d, bool sat) {
    const Src a = opnd(in.src[0]), b = opnd(in.src[1]), c = opnd(in.src[2]);
    const Type f = Type::kF32;
    auto vec = [&](Opc op, Src s0, Src s1, Src s2, Cond cd = Cond::kTrue) { emit(alu(op, f, d, s0, s1, s2, cd, sat)); };
    switch (in.op) {
    case sh::Op::kMov: vec(Opc::kMov, {}, {}, a); break;
    case sh::Op::kAdd: vec(Opc::kAdd, a, {}, b); break;
    case sh::Op::kMul: vec(Opc::kMul, a, b, {}); break;
    case sh::Op::kMad: vec(Opc::kMad, a, b, c); break;
    case sh::Op::kDp3: vec(Opc::kDp3, a, b, {}); break;
    case sh::Op::kDp4: vec(Opc::kDp4, a, b, {}); break;
    case sh::Op::kDp2: {
        const uint32_t t = scratch();
        emit(alu(Opc::kMul, f, isa::temp_dst(t, 1), with_swz(a, rep_of(a.swz, 0)), with_swz(b, rep_of(b.swz, 0)), {}));
        vec(Opc::kMad, with_swz(a, rep_of(a.swz, 1)), with_swz(b, rep_of(b.swz, 1)), isa::temp(t, isa::swiz_rep(0)));
        break;
    }
    case sh::Op::kMin: vec(Opc::kSelect, a, b, a, Cond::kGt); break;
    case sh::Op::kMax: vec(Opc::kSelect, a, b, a, Cond::kLt); break;
    case sh::Op::kFract: vec(Opc::kFrc, {}, {}, a); break;
    case sh::Op::kRcp: scalar(Opc::kRcp, d, sat, a, false); break;
    case sh::Op::kRsq: scalar(Opc::kRsq, d, sat, a, false); break;
    case sh::Op::kExp2: scalar(Opc::kExp, d, sat, a, false); break;
    case sh::Op::kLog2: scalar(Opc::kLog, d, sat, a, _l.fast_transcendentals); break;
    case sh::Op::kSqrt:
        if (_l.sqrt_trig) {
            scalar(Opc::kSqrt, d, sat, a, false);
        } else {
            // 1 / rsq: 0 for 0
            const uint32_t t = scratch();
            scalar(Opc::kRsq, isa::temp_dst(t, d.mask), false, a, false);
            scalar(Opc::kRcp, d, sat, isa::temp(t), false);
        }
        break;
    case sh::Op::kSin:
    case sh::Op::kCos: {
        if (!_l.sqrt_trig) return fail("sin and cos");
        // The units take x / pi (fast transcendentals) or x * 2 / pi
        const uint32_t t = scratch();
        emit(alu(Opc::kMul, f, isa::temp_dst(t, d.mask), a, konst(_l.fast_transcendentals ? kOneOverPi : kTwoOverPi), {}));
        scalar(in.op == sh::Op::kSin ? Opc::kSin : Opc::kCos, d, sat, isa::temp(t), _l.fast_transcendentals);
        break;
    }
    case sh::Op::kPow: {
        // exp2(b * log2(a)) per component
        const uint32_t t = scratch();
        scalar(Opc::kLog, isa::temp_dst(t, d.mask), false, a, _l.fast_transcendentals);
        emit(alu(Opc::kMul, f, isa::temp_dst(t, d.mask), isa::temp(t), b, {}));
        scalar(Opc::kExp, d, sat, isa::temp(t), false);
        break;
    }
    case sh::Op::kDiv: {
        const uint32_t t = scratch();
        scalar(Opc::kRcp, isa::temp_dst(t, d.mask), false, b, false);
        vec(Opc::kMul, a, isa::temp(t), {});
        break;
    }
    case sh::Op::kFloor:
    case sh::Op::kCeil: {
        if (_l.sign_floor_ceil) {
            vec(in.op == sh::Op::kFloor ? Opc::kFloor : Opc::kCeil, {}, {}, a);
            break;
        }
        const uint32_t t = scratch();
        floor_to(t, a, in.op == sh::Op::kCeil);
        vec(Opc::kMov, {}, {}, isa::temp(t));
        break;
    }
    case sh::Op::kSign: {
        if (_l.sign_floor_ceil) {
            vec(Opc::kSign, {}, {}, a);
            break;
        }
        const uint32_t p = scratch(), n = scratch();
        emit(alu(Opc::kSet, f, isa::temp_dst(p), a, a, {}, Cond::kGz));
        emit(alu(Opc::kSet, f, isa::temp_dst(n), a, a, {}, Cond::kLz));
        Src neg_n = isa::temp(n);
        neg_n.neg = true;
        vec(Opc::kAdd, isa::temp(p), {}, neg_n);
        break;
    }
    case sh::Op::kTrunc: trunc_to(d, a, sat); break;
    case sh::Op::kRound: {
        // t = floor(a + 0.5), less 1 where a + 0.5 is a whole odd number (half to even)
        const uint32_t h = scratch(), t = scratch(), tie = scratch(), odd = scratch();
        emit(alu(Opc::kAdd, f, isa::temp_dst(h), a, {}, konst(kHalf)));
        floor_to(t, isa::temp(h), false);
        emit(alu(Opc::kFrc, f, isa::temp_dst(tie), {}, {}, isa::temp(h)));
        emit(alu(Opc::kSet, f, isa::temp_dst(tie), isa::temp(tie), isa::temp(tie), {}, Cond::kLez));
        emit(alu(Opc::kMul, f, isa::temp_dst(odd), isa::temp(t), konst(kHalf), {}));
        emit(alu(Opc::kFrc, f, isa::temp_dst(odd), {}, {}, isa::temp(odd)));
        emit(alu(Opc::kSet, f, isa::temp_dst(odd), isa::temp(odd), isa::temp(odd), {}, Cond::kGz));
        emit(alu(Opc::kMul, f, isa::temp_dst(tie), isa::temp(tie), isa::temp(odd), {}));
        Src neg_tie = isa::temp(tie);
        neg_tie.neg = true;
        emit(alu(Opc::kAdd, f, isa::temp_dst(t), isa::temp(t), {}, neg_tie));
        vec(Opc::kSelect, isa::temp(t), isa::temp(t), isa::temp(sign_zero(a)), Cond::kNz);
        break;
    }
    case sh::Op::kDdx: vec(Opc::kDsx, a, {}, a); break;
    case sh::Op::kDdy: vec(Opc::kDsy, a, {}, a); break;
    case sh::Op::kSlt:
    case sh::Op::kSle:
    case sh::Op::kSeq:
    case sh::Op::kSne:
    case sh::Op::kSge:
    case sh::Op::kSgt: {
        constexpr Cond kConds[] = {Cond::kLt, Cond::kLe, Cond::kEq, Cond::kNe, Cond::kGe, Cond::kGt};
        const Cond cd = kConds[static_cast<uint32_t>(in.op) - static_cast<uint32_t>(sh::Op::kSlt)];
        // Booleans are 0 / ~0 with integers (CMP passes src2 = -1), 0.0 / 1.0 below HALTI2
        if (_l.ints()) emit(alu(Opc::kCmp, f, d, a, b, konst(0xffffffffu), cd));
        else emit(alu(Opc::kSet, f, d, a, b, {}, cd));
        break;
    }
    case sh::Op::kSel: {
        // a u32 SELECT negates integers: float modifiers go through a MOV first
        Src v[2] = {b, c};
        for (Src& x : v)
            if (_l.ints() && (x.neg || x.abs)) {
                const uint32_t t = scratch();
                emit(alu(Opc::kMov, f, isa::temp_dst(t), {}, {}, x));
                x = isa::temp(t);
            }
        // SAT works on f32 only: a u32 SELECT saturates with a MOV after it
        emit(alu(Opc::kSelect, ftype(), d, opnd(in.src[0], false), v[0], v[1], Cond::kNz, sat && !_l.ints()));
        if (sat && _l.ints()) emit(alu(Opc::kMov, f, d, {}, {}, isa::temp(d.reg), Cond::kTrue, true));
        break;
    }
    default: return fail("operation");
    }
    return true;
}

// IMULLO0 in the scalar unit: one instruction per distinct pair of source components
void Cg::imul(const Dst& d, Src a, Src b) {
    const bool via = same_reg(a, isa::temp(d.reg)) || same_reg(b, isa::temp(d.reg));
    const uint32_t target = via ? scratch() : d.reg;
    uint8_t done = 0;
    for (uint32_t c = 0; c < 4; ++c) {
        if (!(d.mask >> c & 1) || done >> c & 1) continue;
        uint8_t mask = 0;
        for (uint32_t k = c; k < 4; ++k)
            if (d.mask >> k & 1 && comp(a.swz, k) == comp(a.swz, c) && comp(b.swz, k) == comp(b.swz, c))
                mask |= static_cast<uint8_t>(1u << k);
        done |= mask;
        emit(alu(Opc::kImullo0, Type::kS32, isa::temp_dst(target, mask), with_swz(a, rep_of(a.swz, c)),
                 with_swz(b, rep_of(b.swz, c)), {}));
    }
    if (via) emit(alu(Opc::kMov, Type::kU32, d, {}, {}, isa::temp(target)));
}

// No divider: the reciprocal estimate and corrections Mesa's nir_lower_idiv describes. rl, RCP(d) lowered by about
// 2^-11, keeps every quotient estimate below the true one; four steps leave r < 2d for RCP errors of +2^-12 to -2^-9.
void Cg::div_op(sh::Op op, const Dst& d, Src a, Src b) {
    const bool sgn = op == sh::Op::kIDiv || op == sh::Op::kIMod, mod = op == sh::Op::kIMod || op == sh::Op::kUMod;
    const Type s = Type::kS32, u = Type::kU32;
    const uint8_t m = d.mask;
    const uint32_t r = scratch(), dv = scratch(), rl = scratch(), q = scratch(), e = scratch(), f = scratch();
    auto R = [](uint32_t x) { return isa::temp(x); };
    auto D = [m](uint32_t x) { return isa::temp_dst(x, m); };
    emit(alu(sgn ? Opc::kIabs : Opc::kMov, u, D(r), {}, {}, a));
    emit(alu(sgn ? Opc::kIabs : Opc::kMov, u, D(dv), {}, {}, b));
    emit(alu(Opc::kI2f, u, D(f), R(dv), {}, {}));
    scalar(Opc::kRcp, D(rl), false, R(f), false);
    emit(alu(Opc::kAdd, s, D(rl), R(rl), {}, konst(0u - 4095u)));
    for (uint32_t k = 0; k < 4; ++k) {
        emit(alu(Opc::kI2f, u, D(f), R(r), {}, {}));
        emit(alu(Opc::kMul, Type::kF32, D(f), R(f), R(rl), {}));
        emit(alu(Opc::kF2i, u, D(k ? e : q), R(f), {}, {}));
        if (k) emit(alu(Opc::kAdd, s, D(q), R(q), {}, R(e)));
        imul(D(f), R(k ? e : q), R(dv));
        emit(alu(Opc::kAdd, s, D(r), R(r), {}, negated(R(f))));
    }
    // r >= d: q + 1 and r - d (e is ~0 then)
    emit(alu(Opc::kCmp, u, D(e), R(r), R(dv), konst(0xffffffffu), Cond::kGe));
    emit(alu(Opc::kAdd, s, D(q), R(q), {}, negated(R(e))));
    emit(alu(Opc::kAnd, u, D(e), R(e), {}, R(dv)));
    emit(alu(Opc::kAdd, s, D(r), R(r), {}, negated(R(e))));
    const uint32_t res = mod ? r : q;
    if (sgn) {
        // negative quotients where the signs differ, remainders of negative dividends
        if (!mod) emit(alu(Opc::kXor, u, D(e), a, {}, b));
        emit(alu(Opc::kAdd, s, D(f), konst(0), {}, negated(R(res))));
        emit(alu(Opc::kSelect, s, D(res), mod ? a : R(e), R(f), R(res), Cond::kLz));
    }
    emit(alu(Opc::kSelect, u, d, b, R(res), konst(0), Cond::kNz));
}

bool Cg::int_op(const sh::Inst& in, const Dst& d) {
    if (!_l.ints()) return addr_op(in, d);
    const Src a = opnd(in.src[0], false), b = opnd(in.src[1], false);
    const Type s = Type::kS32, u = Type::kU32;
    auto vec = [&](Opc op, Type t, Src s0, Src s1, Src s2, Cond cd = Cond::kTrue) { emit(alu(op, t, d, s0, s1, s2, cd)); };
    // an integer immediate has no neg bit (it is value bit 17): the negated value instead
    auto ineg = [&](const sh::Src& ir, Src x) {
        if (x.group == isa::Group::kImm) return konst(0u - _m.imm[size_t{ir.index} * 4 + comp(ir.swizzle, 0)]);
        x.neg = !x.neg;
        return x;
    };
    switch (in.op) {
    case sh::Op::kIAdd: vec(Opc::kAdd, s, a, {}, b); break;
    case sh::Op::kISub: vec(Opc::kAdd, s, a, {}, ineg(in.src[1], b)); break;
    case sh::Op::kINeg: vec(Opc::kAdd, s, konst(0), {}, ineg(in.src[0], a)); break;
    case sh::Op::kIAbs: vec(Opc::kIabs, s, {}, {}, a); break;
    case sh::Op::kIMul: imul(d, a, b); break;
    case sh::Op::kIDiv:
    case sh::Op::kUDiv:
    case sh::Op::kIMod:
    case sh::Op::kUMod: div_op(in.op, d, a, b); break;
    case sh::Op::kIMin: vec(Opc::kSelect, s, a, b, a, Cond::kGt); break;
    case sh::Op::kIMax: vec(Opc::kSelect, s, a, b, a, Cond::kLt); break;
    case sh::Op::kUMin: vec(Opc::kSelect, u, a, b, a, Cond::kGt); break;
    case sh::Op::kUMax: vec(Opc::kSelect, u, a, b, a, Cond::kLt); break;
    case sh::Op::kShl:
    case sh::Op::kIShr:
    case sh::Op::kUShr: {
        // the IR shifts by the count & 31
        const uint32_t t = scratch();
        emit(alu(Opc::kAnd, s, isa::temp_dst(t, d.mask), b, {}, konst(31)));
        vec(in.op == sh::Op::kShl ? Opc::kLshift : Opc::kRshift, in.op == sh::Op::kUShr ? u : s, a, {}, isa::temp(t));
        break;
    }
    case sh::Op::kAnd: vec(Opc::kAnd, s, a, {}, b); break;
    case sh::Op::kOr: vec(Opc::kOr, s, a, {}, b); break;
    case sh::Op::kXor: vec(Opc::kXor, s, a, {}, b); break;
    case sh::Op::kNot: vec(Opc::kNot, s, {}, {}, a); break;
    case sh::Op::kILt: vec(Opc::kCmp, s, a, b, konst(0xffffffffu), Cond::kLt); break;
    case sh::Op::kIGe: vec(Opc::kCmp, s, a, b, konst(0xffffffffu), Cond::kGe); break;
    case sh::Op::kIEq: vec(Opc::kCmp, s, a, b, konst(0xffffffffu), Cond::kEq); break;
    case sh::Op::kINe: vec(Opc::kCmp, s, a, b, konst(0xffffffffu), Cond::kNe); break;
    case sh::Op::kULt: vec(Opc::kCmp, u, a, b, konst(0xffffffffu), Cond::kLt); break;
    case sh::Op::kUGe: vec(Opc::kCmp, u, a, b, konst(0xffffffffu), Cond::kGe); break;
    case sh::Op::kI2F: vec(Opc::kI2f, s, a, {}, {}); break;
    case sh::Op::kU2F: vec(Opc::kI2f, u, a, {}, {}); break;
    case sh::Op::kF2I: vec(Opc::kF2i, s, a, {}, {}); break;
    case sh::Op::kF2U: vec(Opc::kF2i, u, a, {}, {}); break;
    default: return fail("integer operation");
    }
    return true;
}

// Before HALTI2 the relative indices are floats of the integer values (check_addresses): F2I truncates, IAdd and
// ISub add the immediate's integers as floats
bool Cg::addr_op(const sh::Inst& in, const Dst& d) {
    if (in.op == sh::Op::kF2I) {
        trunc_to(d, opnd(in.src[0], false));
        return true;
    }
    if (in.op != sh::Op::kIAdd && in.op != sh::Op::kISub) return fail("integer operations need HALTI2");
    const uint32_t k = in.src[0].file == sh::File::kImm ? 0 : 1;
    const sh::Src& im = in.src[k];
    if (im.file != sh::File::kImm || in.src[1 - k].file != sh::File::kTemp) return fail("integer operations need HALTI2");
    const Src x = opnd(in.src[1 - k], false);
    const bool via = x.group == isa::Group::kTemp && x.reg == d.reg;
    const uint32_t t = via ? scratch() : d.reg;
    for (uint32_t c = 0; c < 4; ++c) {
        if (!(d.mask >> c & 1)) continue;
        int32_t v = static_cast<int32_t>(_m.imm[size_t{im.index} * 4 + comp(im.swizzle, c)]);
        if (in.op == sh::Op::kISub) v = k ? -v : v;
        Src xs = x;
        if (in.op == sh::Op::kISub && !k) xs.neg = !xs.neg;
        emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(t, static_cast<uint8_t>(1u << c)), with_swz(xs, rep_of(x.swz, c)), {},
                 konst(fbits(static_cast<float>(v)))));
    }
    if (via) emit(alu(Opc::kMov, Type::kF32, d, {}, {}, isa::temp(t)));
    return true;
}

bool Cg::flow(const sh::Inst& in) {
    const uint32_t pc = static_cast<uint32_t>(_code.size());
    switch (in.op) {
    case sh::Op::kNop: return true;
    case sh::Op::kIf: {
        // skip the block where s0.x is 0
        branch(Cond::kNot, ftype(), with_swz(opnd(in.src[0], false), rep_of(in.src[0].swizzle, 0)), kNoTarget);
        return _ctl.push({false, pc}) || fail("out of memory");
    }
    case sh::Op::kElse: {
        if (_ctl.empty() || _ctl.back().loop) return fail("else");
        branch(Cond::kTrue, Type::kF32, {}, kNoTarget);
        _code[_ctl.back().at].target = pc + 1;
        _ctl.back().at = pc;
        return true;
    }
    case sh::Op::kEndIf:
        if (_ctl.empty() || _ctl.back().loop) return fail("endif");
        _code[_ctl.back().at].target = pc;
        _ctl.pop();
        return true;
    case sh::Op::kLoop: ++_loops; return _ctl.push({true, pc}) || fail("out of memory");
    case sh::Op::kEndLoop: {
        if (_ctl.empty() || !_ctl.back().loop) return fail("endloop");
        branch(Cond::kTrue, Type::kF32, {}, _ctl.back().at);
        for (Brk& b : _brk)
            if (b.depth == _loops && _code[b.inst].target == kNoTarget) _code[b.inst].target = pc + 1;
        for (size_t i = _brk.size(); i-- > 0;)
            if (_brk[i].depth == _loops) _brk[i] = _brk.back(), _brk.pop();
        --_loops;
        _ctl.pop();
        return true;
    }
    case sh::Op::kBreak:
    case sh::Op::kCont: {
        uint32_t start = kNoTarget;
        for (size_t i = _ctl.size(); i-- > 0 && start == kNoTarget;)
            if (_ctl[i].loop) start = _ctl[i].at;
        if (start == kNoTarget) return fail("break outside of a loop");
        const bool brk = in.op == sh::Op::kBreak;
        branch(Cond::kTrue, Type::kF32, {}, brk ? kNoTarget : start);
        return !brk || _brk.push({pc, _loops}) || fail("out of memory");
    }
    case sh::Op::kRet:
        branch(Cond::kTrue, Type::kF32, {}, kNoTarget);
        return _ret.push(pc) || fail("out of memory");
    case sh::Op::kBarrier:
    case sh::Op::kMemBar:
        if (_m.stage != sh::Stage::kCompute) return fail("barrier outside compute");
        emit(alu(Opc::kBarrier, Type::kF32, {}, {}, {}, {}));
        return true;
    case sh::Op::kKill: {
        if (_m.stage != sh::Stage::kFragment) return fail("kill outside of a fragment shader");
        _s.kills = true;
        Inst k;
        k.op = Opc::kTexkill;
        if (in.src[0].file != sh::File::kNone) {
            k.cond = Cond::kNz, k.type = ftype();
            k.src[0] = with_swz(opnd(in.src[0], false), rep_of(in.src[0].swizzle, 0));
        }
        emit(k);
        return true;
    }
    default: return fail("operation");
    }
}

// TEXLD, TEXLDB and TEXLDL; bias and LOD go in .w of the coordinate (Mesa etnaviv_nir_lower_texture.c legalize_src),
// vertex shaders have no derivatives and sample with LOD 0. Shadow samplers: the reference clamped to [0, 1] goes to
// src2 where the TE compares (TEXLDL becomes TEXLDLPCF, Mesa etnaviv_compiler_nir_emit.c), else the shader compares
// it to the texel's x and applies the swizzle (CgOptions::tex).
bool Cg::tex(const sh::Inst& in) {
    if (!in.dst.mask) return true;
    const bool fs = _m.stage == sh::Stage::kFragment;
    bool declared = false;
    for (const sh::Sampler& s : _m.samplers) declared |= s.unit == in.unit && s.target == in.target;
    if (!declared) return fail("texture unit");
    if (sh::has_tex_offset(in)) return fail("texel offsets");
    using TT = sh::TexTarget;
    const TT bt = base_target(in.target);
    if ((in.op == sh::Op::kTxf || in.op == sh::Op::kTxs) && !_l.ints()) return fail("TXF and TXS need integers (HALTI2)");
    if (in.op == sh::Op::kTxs) return txs(in, bt);
    Opc op = Opc::kTexld;
    switch (in.op) {
    case sh::Op::kTex:
    case sh::Op::kTxp: op = fs ? Opc::kTexld : Opc::kTexldl; break;
    case sh::Op::kTxb:
        if (!fs) return fail("texture bias outside of a fragment shader");
        op = Opc::kTexldb;
        break;
    case sh::Op::kTxl:
    case sh::Op::kTxf: op = Opc::kTexldl; break;
    case sh::Op::kTxd: op = Opc::kTexldd; break;
    default: return fail("texture operation");
    }
    if (in.op == sh::Op::kTxf && (bt == TT::kCube || bt == TT::kCubeArray)) return fail("TXF of a cube map");
    Dst d;
    if (!dst(in.dst, d)) return false;
    const Src c = opnd(in.src[0], in.op != sh::Op::kTxf);
    // TE coordinates: 1D textures are 2D ones of one row, array layers go to .z, the bias or LOD to .w; rectangles
    // and unnormalized coordinates scaled to [0, 1]
    const bool one = bt == TT::k1D || bt == TT::k1DArray, lod_w = op != Opc::kTexld && op != Opc::kTexldd;
    const uint8_t spatial = one ? 0x1 : bt == TT::k3D || bt == TT::kCube ? 0x7 : 0x3;
    const int32_t layer = bt == TT::k1DArray ? 1 : bt == TT::k2DArray ? 2 : -1;
    const uint32_t fix = in.unit < gpu::pipe::kMaxUnits ? _o.tex[in.unit] : 0;
    const int32_t ref = ref_comp(in.target);
    const bool hwc = (fix & kTexHwCompare) && ref >= 0, swc = (fix & kTexCompare) && ref >= 0;
    const bool scaled = in.op != sh::Op::kTxf && (bt == TT::kRect || (fix & kTexUnnormalized));
    const Src scale = scaled ? drv_src(Shader::kDrvTexScale, in.unit) : Src{};
    Src coord = c;
    uint32_t rr = 0, rq = 0;
    if (in.op == sh::Op::kTxp) {
        rq = scratch();
        scalar(Opc::kRcp, isa::temp_dst(rq, 0x1), false, with_swz(c, rep_of(c.swz, 3)), false);
    }
    if (hwc || swc) {
        // the reference divided as the coordinates (TXP) and clamped for unorm depth
        rr = scratch();
        const Src rs = with_swz(c, rep_of(c.swz, static_cast<uint32_t>(ref)));
        if (in.op == sh::Op::kTxp && ref < 3)
            emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(rr, 0x1), rs, isa::temp(rq, isa::swiz_rep(0)), {}, Cond::kTrue, true));
        else emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(rr, 0x1), {}, {}, rs, Cond::kTrue, true));
    }
    const uint32_t naxes = one ? 1 : bt == TT::k3D ? 3 : bt == TT::kCube ? 0 : 2;
    const uint32_t wraps = in.op == sh::Op::kTxf ? 0 : (fix & kTexWraps) & ((kTexBorder | kTexGlClamp | kTexMirror) * ((1u << naxes) - 1));
    // GL_CLAMP clamps the coordinate, mirror-clamp folds it at 0; implicit LODs from the unfolded derivatives
    uint8_t clampm = 0, mirrorm = 0;
    for (uint32_t k = 0; k < naxes; ++k) {
        if (wraps & (kTexGlClamp << k)) clampm |= static_cast<uint8_t>(1u << k);
        if (wraps & (kTexMirror << k)) mirrorm |= static_cast<uint8_t>(1u << k);
    }
    // kTexLevels: the shader's LOD, TEXLDL at the levels it picks
    const bool levels = (fix & kTexLevels) && (wraps & kTexBorder * 7) && in.op != sh::Op::kTxf;
    if (levels) op = Opc::kTexldl;
    if (mirrorm && op == Opc::kTexldb) return fail("mirror-clamp with a LOD bias");
    const bool mdd = mirrorm && op == Opc::kTexld;
    const bool gpcf = hwc && (op == Opc::kTexldd || mdd);
    if (in.op == sh::Op::kTxp || in.op == sh::Op::kTxf || one || lod_w || layer >= 0 || scaled || gpcf || wraps) {
        const uint32_t t = scratch();
        if (in.op == sh::Op::kTxf) {
            // TXL at the texel centres of the level (Mesa etnaviv_nir_lower_texture.c lower_txf)
            const uint32_t z = scratch();
            const Src lod = opnd(in.src[1], false);
            const Src lx = with_swz(lod, rep_of(lod.swz, 0));
            emit(alu(Opc::kRshift, Type::kU32, isa::temp_dst(z, spatial), drv_src(Shader::kDrvTexSize, in.unit), {}, lx));
            emit(alu(Opc::kSelect, Type::kS32, isa::temp_dst(z, spatial), isa::temp(z), konst(1), isa::temp(z), Cond::kLt));
            emit(alu(Opc::kI2f, Type::kS32, isa::temp_dst(z, spatial), isa::temp(z), {}, {}));
            scalar(Opc::kRcp, isa::temp_dst(z, spatial), false, isa::temp(z), false);
            emit(alu(Opc::kI2f, Type::kS32, isa::temp_dst(t, spatial), c, {}, {}));
            emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(t, spatial), isa::temp(t), {}, konst(kHalf)));
            emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(t, spatial), isa::temp(t), isa::temp(z), {}));
            if (layer >= 0) emit(alu(Opc::kI2f, Type::kS32, isa::temp_dst(t, 0x4), with_swz(c, rep_of(c.swz, static_cast<uint32_t>(layer))), {}, {}));
            emit(alu(Opc::kI2f, Type::kS32, isa::temp_dst(t, 0x8), lx, {}, {}));
        } else {
            if (in.op == sh::Op::kTxp) emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(t, spatial), c, isa::temp(rq, isa::swiz_rep(0)), {}));
            else emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(t, spatial), {}, {}, c));
            if (scaled) emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(t, spatial), isa::temp(t), scale, {}));
            if (layer >= 0) emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(t, 0x4), {}, {}, with_swz(c, rep_of(c.swz, static_cast<uint32_t>(layer)))));
            if (lod_w) {
                const Src w = in.op == sh::Op::kTxb || in.op == sh::Op::kTxl ? opnd(in.src[1]) : konst(0);
                emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(t, 0x8), {}, {}, with_swz(w, rep_of(w.swz, 0))));
            }
            // TEXLDGPCF: the reference in .w (Mesa etnaviv_nir_lower_texture.c legalize_txd_comparator)
            if (gpcf) emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(t, 0x8), {}, {}, isa::temp(rr, isa::swiz_rep(0))));
        }
        if (one) emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(t, 0x2), {}, {}, konst(kHalf)));
        coord = isa::temp(t);
    }
    // GL 4.6 section 8.14: lv.x lambda, lv.y 1.0 where it minifies (lambda > 0, c = 0 as in the TE and sw_pipe), lv.z
    // the level (mipmap linear: the lower one, lv.w the upper one and lf.x its weight)
    const uint32_t lv = levels ? scratch() : 0, lf = levels && (fix & kTexMipLinear) ? scratch() : 0;
    if (levels) {
        const Src n = drv_src(Shader::kDrvTexDims, in.unit), lp = drv_src(Shader::kDrvTexLod, in.unit);
        auto at = [](uint32_t reg, uint8_t c) { return isa::temp(reg, isa::swiz_rep(c)); };
        const Dst lx = isa::temp_dst(lv, 0x1);
        if (in.op == sh::Op::kTxl || (!fs && in.op != sh::Op::kTxd)) {
            const Src l = in.op == sh::Op::kTxl ? opnd(in.src[1]) : konst(0);
            emit(alu(Opc::kMov, Type::kF32, lx, {}, {}, with_swz(l, rep_of(l.swz, 0))));
        } else {
            const uint32_t r2 = scratch();
            for (uint32_t k = 0; k < 2; ++k) {
                const uint32_t dd = scratch();
                if (in.op == sh::Op::kTxd) {
                    const Src dv = opnd(in.src[1 + k]);
                    if (scaled) emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(dd, spatial), dv, scale, {}));
                    else emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(dd, spatial), {}, {}, dv));
                } else {
                    emit(alu(k ? Opc::kDsy : Opc::kDsx, Type::kF32, isa::temp_dst(dd, spatial), coord, {}, coord));
                }
                emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(dd, spatial), isa::temp(dd), n, {}));
                if (spatial != 0x7) emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(dd, 0x7 & ~spatial), {}, {}, konst(0)));
                emit(alu(Opc::kDp3, Type::kF32, isa::temp_dst(r2, static_cast<uint8_t>(1u << k)), isa::temp(dd), isa::temp(dd), {}));
            }
            emit(alu(Opc::kSelect, Type::kF32, isa::temp_dst(r2, 0x1), at(r2, 0), at(r2, 1), at(r2, 0), Cond::kLt));
            scalar(Opc::kLog, lx, false, at(r2, 0), _l.fast_transcendentals);
            emit(alu(Opc::kMul, Type::kF32, lx, at(lv, 0), konst(kHalf), {}));
            if (in.op == sh::Op::kTxb) {
                const Src b = opnd(in.src[1]);
                emit(alu(Opc::kAdd, Type::kF32, lx, at(lv, 0), {}, with_swz(b, rep_of(b.swz, 0))));
            }
        }
        emit(alu(Opc::kAdd, Type::kF32, lx, at(lv, 0), {}, with_swz(lp, rep_of(lp.swz, 0))));
        emit(alu(Opc::kSelect, Type::kF32, lx, at(lv, 0), with_swz(lp, rep_of(lp.swz, 1)), at(lv, 0), Cond::kLt));
        emit(alu(Opc::kSelect, Type::kF32, lx, at(lv, 0), with_swz(lp, rep_of(lp.swz, 2)), at(lv, 0), Cond::kGt));
        emit(alu(Opc::kSet, Type::kF32, isa::temp_dst(lv, 0x2), at(lv, 0), konst(0), {}, Cond::kGt));
        // lambda where it minifies, else 0 (the base level); q the last level
        const uint32_t m = scratch();
        const Src q = with_swz(n, rep_of(n.swz, 3));
        emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(m, 0x1), at(lv, 0), at(lv, 1), {}));
        if (lf) {
            floor_to(m, at(m, 0), false);
            emit(alu(Opc::kFrc, Type::kF32, isa::temp_dst(lf, 0x1), {}, {}, at(lv, 0)));
            emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(lf, 0x1), at(lf, 0), at(lv, 1), {}));
            emit(alu(Opc::kSelect, Type::kF32, isa::temp_dst(lv, 0x4), at(m, 0), q, at(m, 0), Cond::kGt));
            emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(m, 0x1), at(lv, 2), {}, konst(kOne)));
            emit(alu(Opc::kSelect, Type::kF32, isa::temp_dst(lv, 0x8), at(m, 0), q, at(m, 0), Cond::kGt));
        } else {
            // ceil(lambda + 1/2) - 1, at least 0
            emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(m, 0x1), at(m, 0), {}, konst(kHalf)));
            floor_to(m, at(m, 0), true);
            emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(m, 0x1), at(m, 0), {}, konst(0xbf800000u)));
            emit(alu(Opc::kSelect, Type::kF32, isa::temp_dst(m, 0x1), at(m, 0), konst(0), at(m, 0), Cond::kLt));
            emit(alu(Opc::kSelect, Type::kF32, isa::temp_dst(lv, 0x4), at(m, 0), q, at(m, 0), Cond::kGt));
        }
    }
    Inst ti;
    uint32_t dp[2] = {0, 0};
    if (mdd)
        for (uint32_t k = 0; k < 2; ++k) {
            dp[k] = scratch();
            emit(alu(k ? Opc::kDsy : Opc::kDsx, Type::kF32, isa::temp_dst(dp[k]), coord, {}, coord));
        }
    if (clampm) emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(coord.reg, clampm), {}, {}, coord, Cond::kTrue, true));
    if (mirrorm) {
        Src a = coord;
        a.abs = true;
        emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(coord.reg, mirrorm), {}, {}, a));
    }
    if (mdd) {
        for (uint32_t k = 0; k < 2; ++k) {
            emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(dp[k]), coord, {}, isa::temp(dp[k])));
            ti.src[1 + k] = isa::temp(dp[k]);
        }
        op = Opc::kTexldd;
    }
    if (op == Opc::kTexldd && in.op == sh::Op::kTxd) {
        // Positions one pixel over instead of derivatives (Mesa etnaviv_nir_lower_texture.c legalize_txd_derivatives)
        for (uint32_t k = 0; k < 2; ++k) {
            const uint32_t p = scratch();
            const Src dv = opnd(in.src[1 + k]);
            emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(p), {}, {}, coord));
            if (scaled) emit(alu(Opc::kMad, Type::kF32, isa::temp_dst(p, spatial), dv, scale, coord));
            else emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(p, spatial), coord, {}, dv));
            ti.src[1 + k] = isa::temp(p);
        }
    }
    // Border colour: the weight of the filter inside the level per axis, their product mixes in the colour
    uint8_t borderm = 0;
    for (uint32_t k = 0; k < naxes; ++k)
        if (wraps & (kTexBorder << k)) borderm |= static_cast<uint8_t>(1u << k);
    // into wt.x for a level of n texels per axis, linear or nearest
    auto weight = [&](uint32_t wt, Src n, bool linear) {
        const uint32_t q = scratch();
        if (linear) {
            // min(t + 1/2, n + 1/2 - t) of the texel coordinate t = coord * n, in [0, 1]
            emit(alu(Opc::kMad, Type::kF32, isa::temp_dst(wt, borderm), coord, n, konst(kHalf)));
            emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(q, borderm), n, {}, negated(isa::temp(wt))));
            emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(q, borderm), isa::temp(q), {}, konst(kOne)));
            emit(alu(Opc::kSelect, Type::kF32, isa::temp_dst(wt, borderm), isa::temp(wt), isa::temp(q), isa::temp(wt), Cond::kGt));
            emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(wt, borderm), {}, {}, isa::temp(wt), Cond::kTrue, true));
        } else {
            // 0 <= coord < 1; GL_CLAMP's nearest texel is inside
            emit(alu(Opc::kSet, Type::kF32, isa::temp_dst(wt, borderm), coord, konst(0), {}, Cond::kGe));
            emit(alu(Opc::kSet, Type::kF32, isa::temp_dst(q, borderm), coord, konst(kOne), {}, Cond::kLt));
            emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(wt, borderm), isa::temp(wt), isa::temp(q), {}));
            if (clampm & borderm) emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(wt, clampm & borderm), {}, {}, konst(kOne)));
        }
        const uint32_t lo = static_cast<uint32_t>(__builtin_ctz(borderm));
        if (lo) emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(wt, 0x1), {}, {}, isa::temp(wt, isa::swiz_rep(lo))));
        for (uint32_t k = lo + 1; k < 3; ++k)
            if (borderm >> k & 1)
                emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(wt, 0x1), isa::temp(wt, isa::swiz_rep(0)),
                         isa::temp(wt, isa::swiz_rep(k)), {}));
    };
    // kTexLevels: level l has max(floor(n / 2^l), 1) texels per axis, the filter of lv.y
    auto level_weight = [&](uint32_t wt, uint8_t l) {
        const uint32_t nl = scratch();
        const Src n = drv_src(Shader::kDrvTexDims, in.unit);
        scalar(Opc::kExp, isa::temp_dst(nl, 0x1), false, negated(isa::temp(lv, isa::swiz_rep(l))), false);
        emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(nl, 0x7), n, isa::temp(nl, isa::swiz_rep(0)), {}));
        floor_to(nl, isa::temp(nl), false);
        emit(alu(Opc::kSelect, Type::kF32, isa::temp_dst(nl, 0x7), isa::temp(nl), konst(kOne), isa::temp(nl), Cond::kLt));
        const bool lmin = fix & kTexMinLinear, lmag = fix & kTexLinear;
        weight(wt, isa::temp(nl), lmag);
        if (lmin == lmag) return;
        // the minification filter's weight where lv.y is 1.0
        const uint32_t wm = scratch();
        weight(wm, isa::temp(nl), lmin);
        emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(wm, 0x1), isa::temp(wm, isa::swiz_rep(0)), {}, negated(isa::temp(wt, isa::swiz_rep(0)))));
        emit(alu(Opc::kMad, Type::kF32, isa::temp_dst(wt, 0x1), isa::temp(wm, isa::swiz_rep(0)), isa::temp(lv, isa::swiz_rep(1)),
                 isa::temp(wt, isa::swiz_rep(0))));
    };
    uint32_t wt = 0, wt2 = 0;
    if (borderm) {
        wt = scratch();
        if (levels) {
            level_weight(wt, 2);
            if (lf) wt2 = scratch(), level_weight(wt2, 3);
        } else {
            weight(wt, fix & kTexLinear ? drv_src(Shader::kDrvTexDims, in.unit) : Src{}, fix & kTexLinear);
        }
    }
    const bool fixup = fix & kTexSwizzle;
    const uint32_t s = fixup ? scratch() : 0;
    ti.op = hwc && op == Opc::kTexldl ? Opc::kTexldlpcf : gpcf ? Opc::kTexldgpcf : op;
    ti.type = Type::kF32, ti.src[0] = coord;
    ti.dst = fixup ? isa::temp_dst(s) : d;
    // TEXLDLPCF's form has src1 (Mesa etnaviv.xml): the LOD there as well as in .w (UNVERIFIED which one it reads)
    if (hwc && !gpcf) ti.src[2] = isa::temp(rr, isa::swiz_rep(0));
    if (ti.op == Opc::kTexldlpcf) ti.src[1] = with_swz(coord, isa::swiz_rep(3));
    ti.tex_id = static_cast<uint8_t>(in.unit + (fs ? 0 : _l.vs_sampler_base));
    if (in.op == sh::Op::kTxf)
        for (const Shader::Fetch& f : _s.fetch)
            if (f.unit == in.unit) ti.tex_id = f.tex_id;
    // kTexLevels: TEXLDL at level l, 1/16 over it where it minifies, so that the TE takes the minification filter
    auto at_level = [&](uint8_t l) {
        emit(alu(Opc::kMad, Type::kF32, isa::temp_dst(coord.reg, 0x8), isa::temp(lv, isa::swiz_rep(1)), konst(0x3d800000u),
                 isa::temp(lv, isa::swiz_rep(l))));
    };
    if (levels) at_level(2);
    emit(ti);
    if (!fixup) {
        if (in.dst.sat) emit(alu(Opc::kMov, Type::kF32, d, {}, {}, isa::temp(d.reg), Cond::kTrue, true));
        return true;
    }
    // compare(ref, texel): SET gives 1.0 or 0.0 (PipeCompare order)
    static constexpr Cond kCmp[] = {Cond::kTrue, Cond::kLt, Cond::kEq, Cond::kLe, Cond::kGt, Cond::kNe, Cond::kGe, Cond::kTrue};
    const uint32_t f = fix >> 16 & 7u;
    auto compare = [&](Dst x, Src v) {
        if (f == 0 || f == 7) emit(alu(Opc::kMov, Type::kF32, x, {}, {}, konst(f ? kOne : 0)));
        else emit(alu(Opc::kSet, Type::kF32, x, isa::temp(rr, isa::swiz_rep(0)), v, {}, kCmp[f]));
    };
    if (swc) compare(isa::temp_dst(s, 0x1), isa::temp(s, isa::swiz_rep(0)));
    // The components from the texel in one swizzled MOV, the constants 0 and 1 after
    uint8_t from = 0, zero = 0, one1 = 0, swz = 0;
    for (uint32_t k = 0; k < 4; ++k) {
        const uint32_t sel = fix >> (3 * k) & 7u;
        if (!(d.mask >> k & 1)) continue;
        if (sel < 4) from |= static_cast<uint8_t>(1u << k), swz |= static_cast<uint8_t>(sel << (2 * k));
        else if (sel == 4) zero |= static_cast<uint8_t>(1u << k);
        else one1 |= static_cast<uint8_t>(1u << k);
    }
    // with a border colour the swizzled texel goes to x, mixed into d after
    const uint32_t x = wt ? scratch() : 0, x2 = wt2 ? scratch() : 0;
    auto parts = [&](Dst to) {
        auto part = [&](uint8_t mask, Src v) {
            Dst y = to;
            y.mask = mask;
            if (mask) emit(alu(Opc::kMov, Type::kF32, y, {}, {}, v, Cond::kTrue, in.dst.sat && !wt));
        };
        part(from, isa::temp(s, swz)), part(zero, konst(0)), part(one1, konst(kOne));
    };
    parts(wt ? isa::temp_dst(x, d.mask) : d);
    if (!wt) return true;
    if (wt2) {
        // the upper level's texel
        at_level(3);
        emit(ti);
        if (swc) compare(isa::temp_dst(s, 0x1), isa::temp(s, isa::swiz_rep(0)));
        parts(isa::temp_dst(x2, d.mask));
    }
    // The colour swizzled by the driver; comparing samplers compare it where the texel's depth went
    Src bc = drv_src(Shader::kDrvBorder, in.unit);
    if ((hwc || swc) && from) {
        const uint32_t b = scratch();
        emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(b), {}, {}, bc));
        compare(isa::temp_dst(b, from), bc);
        bc = isa::temp(b);
    }
    // d = x * w + border * (1 - w); two levels: d = d1 + f * (d2 - d1)
    auto mix = [&](Dst to, uint32_t xv, uint32_t w, bool sat) {
        const uint32_t r = scratch();
        emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(r, 0x1), konst(kOne), {}, negated(isa::temp(w, isa::swiz_rep(0)))));
        emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(r, d.mask), bc, isa::temp(r, isa::swiz_rep(0)), {}));
        emit(alu(Opc::kMad, Type::kF32, to, isa::temp(xv), isa::temp(w, isa::swiz_rep(0)), isa::temp(r), Cond::kTrue, sat));
    };
    if (!wt2) return mix(d, x, wt, in.dst.sat), true;
    mix(isa::temp_dst(x, d.mask), x, wt, false), mix(isa::temp_dst(x2, d.mask), x2, wt2, false);
    emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(x2, d.mask), isa::temp(x2), {}, negated(isa::temp(x))));
    emit(alu(Opc::kMad, Type::kF32, d, isa::temp(x2), isa::temp(lf, isa::swiz_rep(0)), isa::temp(x), Cond::kTrue, in.dst.sat));
    return true;
}

// TXS from the base level's size: the minifying components shifted by the LOD, at least 1 (Mesa lower_txs)
bool Cg::txs(const sh::Inst& in, sh::TexTarget bt) {
    using TT = sh::TexTarget;
    Dst d;
    if (!dst(in.dst, d)) return false;
    const uint8_t minify = bt == TT::k1D || bt == TT::k1DArray ? 0x1 : bt == TT::k3D ? 0x7 : 0x3;
    const Src sz = drv_src(Shader::kDrvTexSize, in.unit), lod = opnd(in.src[0], false);
    const uint32_t t = scratch();
    emit(alu(Opc::kMov, Type::kU32, isa::temp_dst(t), {}, {}, sz));
    emit(alu(Opc::kRshift, Type::kU32, isa::temp_dst(t, minify), sz, {}, with_swz(lod, rep_of(lod.swz, 0))));
    emit(alu(Opc::kSelect, Type::kS32, isa::temp_dst(t, minify), isa::temp(t), konst(1), isa::temp(t), Cond::kLt));
    emit(alu(Opc::kMov, Type::kU32, d, {}, {}, isa::temp(t)));
    return true;
}

// LdG / LdS: LOAD of dwords x up to the highest one the mask takes, from the buffer's address (or local memory 0)
// plus s0.x, into the destination where its mask has no holes from x, else through a scratch register
bool Cg::load(const sh::Inst& in) {
    if (!in.dst.mask) return true;
    Dst d;
    if (!dst(in.dst, d)) return false;
    uint8_t m = 0;
    for (uint32_t c = 0; c < 4; ++c)
        if (in.dst.mask >> c & 1) m = static_cast<uint8_t>((2u << c) - 1);
    const bool direct = m == in.dst.mask, local = in.op == sh::Op::kLdS;
    const uint32_t t = direct ? d.reg : scratch();
    const Src base = local ? konst(0) : with_swz(drv_src(Shader::kDrvSbufAddr, in.unit), isa::swiz_rep(0));
    Src a = opnd(in.src[0], false);
    a = with_swz(a, rep_of(a.swz, 0));
    Inst ld = alu(Opc::kLoad, Type::kU32, isa::temp_dst(t, m), a, base, {});
    ld.local = local;
    emit(ld);
    if (!direct) emit(alu(Opc::kMov, Type::kU32, d, {}, {}, isa::temp(t)));
    return !_err;
}

// StG / StS: STORE of the components in the mask, dword c at the buffer's address (or local memory 0) plus s0.x plus 4c
bool Cg::store(const sh::Inst& in) {
    if (!in.dst.mask) return true;
    const bool local = in.op == sh::Op::kStS;
    Src a = opnd(in.src[0], false);
    const Src base = local ? konst(0) : with_swz(drv_src(Shader::kDrvSbufAddr, in.unit), isa::swiz_rep(0));
    Inst st = alu(Opc::kStore, Type::kU32, {}, base, with_swz(a, rep_of(a.swz, 0)), opnd(in.src[1], false));
    st.dst.mask = in.dst.mask, st.denorm = true, st.local = local, st.skphp = _m.stage == sh::Stage::kFragment;
    emit(st);
    return !_err;
}

// AtomG / AtomS: the old dword to one component, any as in the blob's code (src0 the base, src1 the offset, src2.x the
// operand); compare-exchange takes the comparand in src2.x and the new value in src2.y (UNVERIFIED)
bool Cg::atomic(const sh::Inst& in) {
    static constexpr Opc kOpc[] = {Opc::kAtomicAdd, Opc::kAtomicMin, Opc::kAtomicMax, Opc::kAtomicMin, Opc::kAtomicMax,
                                   Opc::kAtomicAnd, Opc::kAtomicOr,  Opc::kAtomicXor, Opc::kAtomicXchg, Opc::kAtomicCmpXchg};
    const uint32_t k = static_cast<uint32_t>(in.atom);
    if (k >= sizeof kOpc / sizeof kOpc[0]) return fail("atomic operation");
    const bool sgn = in.atom == sh::AtomOp::kIMin || in.atom == sh::AtomOp::kIMax;
    const bool local = in.op == sh::Op::kAtomS;
    Dst d;
    if (in.dst.file != sh::File::kNone && in.dst.mask && !dst(in.dst, d)) return false;
    const uint8_t m = in.dst.file != sh::File::kNone ? in.dst.mask : 0;
    const bool direct = m && !(m & (m - 1));
    const uint32_t t = direct ? d.reg : scratch();
    Src a = opnd(in.src[0], false), v = opnd(in.src[1], false);
    v = with_swz(v, rep_of(v.swz, 0));
    if (in.atom == sh::AtomOp::kCmpXchg) {
        const uint32_t p = scratch();
        const Src c = opnd(in.src[2], false);
        emit(alu(Opc::kMov, Type::kU32, isa::temp_dst(p, 0x1), {}, {}, with_swz(c, rep_of(c.swz, 0))));
        emit(alu(Opc::kMov, Type::kU32, isa::temp_dst(p, 0x2), {}, {}, v));
        v = isa::temp(p, isa::swiz(0, 1, 1, 1));
    }
    const Src base = local ? konst(0) : with_swz(drv_src(Shader::kDrvSbufAddr, in.unit), isa::swiz_rep(0));
    Inst at = alu(kOpc[k], sgn ? Type::kS32 : Type::kU32, isa::temp_dst(t, direct ? m : 0x1),
                  base, with_swz(a, rep_of(a.swz, 0)), v);
    at.local = local, at.skphp = _m.stage == sh::Stage::kFragment;
    emit(at);
    if (!direct && m) emit(alu(Opc::kMov, Type::kU32, d, {}, {}, isa::temp(t, isa::swiz_rep(0))));
    return !_err;
}

Src Cg::drv_src(uint8_t kind, uint8_t unit) {
    for (uint32_t i = 0; i < _s.drv.size(); ++i)
        if (_s.drv[i].kind == kind && _s.drv[i].unit == unit) return isa::uniform(_s.drv_base + i);
    fail("driver uniform");
    return {};
}

bool Cg::inst(const sh::Inst& in) {
    _scr = 0, _a_busy = 0;
    const sh::OpClass cls = sh::op_info(in.op).cls;
    if (cls == sh::OpClass::kCtl) {
        // the address register differs between the paths that meet at a label
        for (Addr& x : _a) x.valid = false;
        const bool ok = flow(in);
        for (Addr& x : _a) x.valid = false;
        return ok;
    }
    _via = false;
    if (in.dst.file == sh::File::kTemp && in.dst.rel == sh::kNoRel && array_of(in.dst.index) >= 0)
        for (uint32_t i = 0; i < sh::op_info(in.op).srcs && i < 3; ++i) _via |= in.src[i].file == sh::File::kTemp && in.src[i].rel != sh::kNoRel;
    if (!inst_body(in, cls)) return false;
    flush_dst();
    addr_written(in.dst);
    return !_err;
}

bool Cg::inst_body(const sh::Inst& in, sh::OpClass cls) {
    if (cls == sh::OpClass::kTex) return tex(in);
    if (in.op == sh::Op::kLdG || in.op == sh::Op::kLdS) return load(in);
    if (in.op == sh::Op::kStG || in.op == sh::Op::kStS) return store(in);
    if (in.op == sh::Op::kAtomG || in.op == sh::Op::kAtomS) return atomic(in);
    if (cls != sh::OpClass::kF && cls != sh::OpClass::kI && cls != sh::OpClass::kAny) return fail("operation class");
    if (sh::is_interp(in.op) || in.op == sh::Op::kVoteAny) return fail("operation");
    if (!in.dst.mask) return true;
    Dst d;
    if (!dst(in.dst, d)) return false;
    if (cls == sh::OpClass::kI) return int_op(in, d);
    return float_op(in, d, in.dst.sat);
}

const char* Cg::run() {
    if (!layout()) return _err;
    prologue();
    for (const sh::Inst& in : _m.code)
        if (!inst(in)) return _err;
    if (!_ctl.empty()) return "unbalanced control flow";
    uint32_t end = static_cast<uint32_t>(_code.size());
    for (uint32_t r : _ret) _code[r].target = end;
    epilogue();
    end = static_cast<uint32_t>(_code.size());
    bool to_end = _code.empty();
    for (const Inst& in : _code) to_end |= isa::is_cf(in.op) && in.target == end;
    // a branch target past the last instruction gets a NOP to land on
    if (to_end && !_code.push(Inst{})) return "out of memory";
    if (_err) return _err;
    _s.stage = _m.stage;
    if (_m.stage == sh::Stage::kCompute) {
        for (uint32_t i = 0; i < 3; ++i) _s.local_size[i] = _m.local_size[i] ? _m.local_size[i] : 1u;
        _s.shared_bytes = _m.shared_bytes;
    }
    _s.temps = _scr_base + _scr_max;
    _s.uniforms = _s.imm_base + static_cast<uint32_t>((_s.imm.size() + 3) / 4);
    if (_s.temps > _l.temps || _s.temps > 128) return "too many temps";
    if (_s.uniforms > _l.uniforms) return "too many uniforms";
    if (_code.size() > _l.instructions || _code.size() >= (1u << 15)) return "too many instructions";
    if (!_s.code.resize(_code.size() * 4)) return "out of memory";
    for (size_t i = 0; i < _code.size(); ++i) isa::encode(_code[i], _s.code.data() + i * 4);
    return nullptr;
}

// Input fixups: zero registers, vertex and instance id to integers, the front face to a boolean, two-sided colour
void Cg::prologue() {
    for (uint32_t z : _zeros) emit(alu(Opc::kMov, ftype(), isa::temp_dst(z), {}, {}, konst(0)));
    if (_m.stage == sh::Stage::kCompute) {
        for (uint32_t i = 0; i < _m.inputs.size(); ++i) {
            const uint8_t r = _s.in_reg[i];
            if (_m.inputs[i].sem == sh::Sem::kNumGroups) {
                emit(alu(Opc::kMov, Type::kU32, isa::temp_dst(r, 0x7), {}, {}, drv_src(Shader::kDrvNumGroups, 0)));
            } else if (_m.inputs[i].sem == sh::Sem::kGlobalId) {
                const Src lsz = drv_src(Shader::kDrvLocalSize, 0);
                imul(isa::temp_dst(r, 0x7), isa::temp(1), lsz);
                emit(alu(Opc::kAdd, Type::kU32, isa::temp_dst(r, 0x7), isa::temp(r), {}, isa::temp(0)));
            } else if (_m.inputs[i].sem == sh::Sem::kLocalIndex) {
                const Src lsz = drv_src(Shader::kDrvLocalSize, 0);
                const uint32_t t = scratch();
                // t.x = local.z * (lx * ly), r.x = local.y * lx + local.x + t.x
                imul(isa::temp_dst(t, 0x1), isa::temp(0, isa::swiz_rep(2)), with_swz(lsz, isa::swiz_rep(3)));
                imul(isa::temp_dst(r, 0x1), isa::temp(0, isa::swiz_rep(1)), with_swz(lsz, isa::swiz_rep(0)));
                emit(alu(Opc::kAdd, Type::kU32, isa::temp_dst(r, 0x1), isa::temp(r, isa::swiz_rep(0)), {},
                         isa::temp(0, isa::swiz_rep(0))));
                emit(alu(Opc::kAdd, Type::kU32, isa::temp_dst(r, 0x1), isa::temp(r, isa::swiz_rep(0)), {},
                         isa::temp(t, isa::swiz_rep(0))));
            }
        }
        return;
    }
    for (uint32_t i = 0; i < _m.inputs.size(); ++i)
        if (_m.stage == sh::Stage::kVertex && (_m.inputs[i].sem == sh::Sem::kVertexId || _m.inputs[i].sem == sh::Sem::kInstanceId))
            emit(alu(Opc::kF2i, Type::kS32, isa::temp_dst(_s.in_reg[i], 0x1), isa::temp(_s.in_reg[i]), {}, {}));
    if (_m.stage != sh::Stage::kFragment) return;
    // Internal register 0 holds 1.0 on clockwise faces, 0.0 on the others
    Src face{true, isa::Group::kInternal, 0, isa::swiz_rep(0)};
    const Cond front = _o.front_ccw ? Cond::kEq : Cond::kNe;
    for (uint32_t i = 0; i < _m.inputs.size(); ++i) {
        if (_o.pcoord_flip && _m.inputs[i].sem == sh::Sem::kPointCoord) {
            const Src pc = isa::temp(_s.in_reg[i], isa::swiz_rep(1));
            emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(_s.in_reg[i], 0x2), konst(kOne), {}, negated(pc)));
        }
        if (_m.inputs[i].sem != sh::Sem::kFrontFace) continue;
        const Dst d = isa::temp_dst(_s.in_reg[i], 0xf);
        if (_o.face_front) emit(alu(Opc::kMov, Type::kF32, d, {}, {}, konst(_l.ints() ? 0xffffffffu : kOne)));
        else if (_l.ints()) emit(alu(Opc::kCmp, Type::kF32, d, face, konst(0), konst(0xffffffffu), front));
        else emit(alu(Opc::kSet, Type::kF32, d, face, konst(0), {}, front));
    }
    if (_o.depth_clamp) depth_prologue();
    for (uint32_t c = 0; c < 8; ++c) {
        if (!(_o.clip >> c & 1u)) continue;
        Inst k;
        k.op = Opc::kTexkill, k.cond = Cond::kLz, k.type = Type::kF32;
        k.src[0] = isa::temp(_s.clip_reg[c / 4], isa::swiz_rep(static_cast<uint8_t>(c % 4)));
        emit(k);
        _s.kills = true;
    }
    if (_o.stipple) {
        const uint32_t t = scratch();
        emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(t, 0x3), isa::temp(0), konst(0x3d000000u), {}));
        Inst ti;
        ti.op = Opc::kTexld, ti.type = Type::kF32, ti.dst = isa::temp_dst(t), ti.src[0] = isa::temp(t), ti.tex_id = _s.stipple_unit;
        emit(ti);
        Inst k;
        k.op = Opc::kTexkill, k.cond = Cond::kLez, k.type = Type::kF32, k.src[0] = isa::temp(t, isa::swiz_rep(0));
        emit(k);
        _s.kills = true;
    }
    for (uint32_t i = 0; i < _back.size(); ++i)
        if (_m.inputs[i].sem == sh::Sem::kColor) {
            const Src c = isa::temp(_s.in_reg[i]), b = isa::temp(_back[i]);
            const Dst d = isa::temp_dst(_s.in_reg[i], 0xf);
            emit(alu(Opc::kSelect, Type::kF32, d, face, _o.front_ccw ? b : c, _o.front_ccw ? c : b, Cond::kNz));
        }
}

// Output fixups at the end of the code, where returns land
void Cg::epilogue() {
    if (_o.point_smooth && _m.stage == sh::Stage::kFragment) smooth_point();
    // Depth clamp: the VS passes clip z and w, z = 0 is never clipped
    for (uint32_t o = 0; _o.depth_clamp && _m.stage == sh::Stage::kVertex && o < _m.outputs.size(); ++o)
        if (_m.outputs[o].sem == sh::Sem::kPosition) {
            const Src out = isa::temp(_out_base + o);
            emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(_s.zw_reg, 0x3), {}, {}, with_swz(out, isa::swiz(2, 3, 3, 3))));
            emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(_out_base + o, 0x4), {}, {}, konst(0)));
        }
    // The PE takes the depth from t0.z after the shader (Mesa etnaviv_compiler_nir_ra.c REG_FRAG_DEPTH)
    if (_m.stage == sh::Stage::kFragment) {
        Src z = _o.depth_clamp ? isa::temp(_s.zw_reg, isa::swiz_rep(0)) : Src{};
        for (uint32_t o = 0; o < _m.outputs.size(); ++o)
            if (_m.outputs[o].sem == sh::Sem::kDepth) z = isa::temp(_out_base + o, isa::swiz_rep(0));
        if (z.use) {
            const Dst t0z = isa::temp_dst(0, 0x4);
            if (_o.depth_clamp) {
                const Src r = drv_src(Shader::kDrvDepth, 0);
                emit(alu(Opc::kSelect, Type::kF32, t0z, z, with_swz(r, isa::swiz_rep(2)), z, Cond::kLt));
                emit(alu(Opc::kSelect, Type::kF32, t0z, isa::temp(0, isa::swiz_rep(2)), with_swz(r, isa::swiz_rep(3)),
                         isa::temp(0, isa::swiz_rep(2)), Cond::kGt));
            } else {
                emit(alu(Opc::kMov, Type::kF32, t0z, {}, {}, z));
            }
        }
    }
    for (uint32_t o = 0; o < _m.outputs.size(); ++o) {
        const sh::Io& io = _m.outputs[o];
        const Src out = isa::temp(_out_base + o);
        if (_o.clip_halfz && _m.stage == sh::Stage::kVertex && io.sem == sh::Sem::kPosition) {
            const Dst z{true, static_cast<uint8_t>(_out_base + o), 4, 0};
            emit(alu(Opc::kAdd, Type::kF32, z, out, Src{}, with_swz(out, isa::swiz_rep(3))));
            emit(alu(Opc::kMul, Type::kF32, z, out, konst(kHalf), Src{}));
        }
        if (_o.psize_max > 0.0f && _m.stage == sh::Stage::kVertex && io.sem == sh::Sem::kPointSize) {
            const Dst x{true, static_cast<uint8_t>(_out_base + o), 1, 0};
            const Src lo = konst(0x3f800000u), hi = konst(__builtin_bit_cast(uint32_t, _o.psize_max));
            emit(alu(Opc::kSelect, Type::kF32, x, out, lo, out, Cond::kLt));
            emit(alu(Opc::kSelect, Type::kF32, x, out, hi, out, Cond::kGt));
        }
        if (_o.psize_add != 0.0f && _m.stage == sh::Stage::kVertex && io.sem == sh::Sem::kPointSize) {
            const Dst x{true, static_cast<uint8_t>(_out_base + o), 1, 0};
            emit(alu(Opc::kAdd, Type::kF32, x, out, {}, konst(__builtin_bit_cast(uint32_t, _o.psize_add))));
        }
        if (_m.stage == sh::Stage::kFragment && io.sem == sh::Sem::kColor && io.index < 8 && (_o.swap_rb >> io.index & 1u)) {
            const Dst all{true, static_cast<uint8_t>(_out_base + o), 0xf, 0};
            emit(alu(Opc::kMov, Type::kF32, all, Src{}, Src{}, with_swz(out, isa::swiz(2, 1, 0, 3))));
        }
    }
}

// The window depth from clip z and w (perspective-correct, so z / w is exact), plus the polygon offset
// factor * max(|dz/dx|, |dz/dy|) + units; FragCoord.z sees it unclamped
void Cg::depth_prologue() {
    const uint8_t r = _s.zw_reg;
    const Src v = drv_src(Shader::kDrvDepth, 0);
    scalar(Opc::kRcp, isa::temp_dst(r, 0x8), false, isa::temp(r, isa::swiz_rep(1)), false);
    emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(r, 0x1), isa::temp(r), isa::temp(r, isa::swiz_rep(3)), {}));
    emit(alu(Opc::kMad, Type::kF32, isa::temp_dst(r, 0x1), isa::temp(r), with_swz(v, isa::swiz_rep(0)), with_swz(v, isa::swiz_rep(1))));
    if (_o.depth_offset) {
        const Src off = drv_src(Shader::kDrvDepthOffset, 0), z = isa::temp(r, isa::swiz_rep(0));
        emit(alu(Opc::kDsx, Type::kF32, isa::temp_dst(r, 0x4), z, {}, z));
        emit(alu(Opc::kDsy, Type::kF32, isa::temp_dst(r, 0x8), z, {}, z));
        Src a = isa::temp(r);
        a.abs = true;
        emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(r, 0xc), {}, {}, a));
        emit(alu(Opc::kSelect, Type::kF32, isa::temp_dst(r, 0x4), isa::temp(r), isa::temp(r, isa::swiz_rep(3)), isa::temp(r), Cond::kLt));
        emit(alu(Opc::kMad, Type::kF32, isa::temp_dst(r, 0x1), isa::temp(r, isa::swiz_rep(2)), with_swz(off, isa::swiz_rep(0)), z));
        emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(r, 0x1), z, {}, with_swz(off, isa::swiz_rep(1))));
    }
    emit(alu(Opc::kMov, Type::kF32, isa::temp_dst(0, 0x4), {}, {}, isa::temp(r, isa::swiz_rep(0))));
}

// Coverage of a round point of size s from the point coordinate c over the square of size S = s + 2: S = 1 / dx(c.s),
// the distance of the pixel from the centre ((c - 1/2) S) against the radius s / 2 (Mesa nir_lower_point_smooth)
void Cg::smooth_point() {
    const uint32_t t = scratch();
    const Src c = isa::temp(_s.smooth_reg);
    const Src cs = with_swz(c, isa::swiz_rep(0));
    emit(alu(Opc::kDsx, Type::kF32, isa::temp_dst(t, 0x1), cs, {}, cs));
    scalar(Opc::kRcp, isa::temp_dst(t, 0x1), false, isa::temp(t, isa::swiz_rep(0)), false);
    emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(t, 0x6), with_swz(c, isa::swiz(0, 0, 1, 1)), {}, konst(0xbf000000u)));
    emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(t, 0x6), isa::temp(t), isa::temp(t, isa::swiz_rep(0)), {}));
    emit(alu(Opc::kMul, Type::kF32, isa::temp_dst(t, 0x8), isa::temp(t, isa::swiz_rep(1)), isa::temp(t, isa::swiz_rep(1)), {}));
    emit(alu(Opc::kMad, Type::kF32, isa::temp_dst(t, 0x8), isa::temp(t, isa::swiz_rep(2)), isa::temp(t, isa::swiz_rep(2)),
             isa::temp(t, isa::swiz_rep(3))));
    // distance = 1 / rsq(d^2), 0 at the centre
    scalar(Opc::kRsq, isa::temp_dst(t, 0x8), false, isa::temp(t, isa::swiz_rep(3)), false);
    scalar(Opc::kRcp, isa::temp_dst(t, 0x8), false, isa::temp(t, isa::swiz_rep(3)), false);
    emit(alu(Opc::kMad, Type::kF32, isa::temp_dst(t, 0x1), isa::temp(t, isa::swiz_rep(0)), konst(kHalf), konst(0xbf800000u)));
    emit(alu(Opc::kAdd, Type::kF32, isa::temp_dst(t, 0x1), isa::temp(t, isa::swiz_rep(0)), {},
             negated(isa::temp(t, isa::swiz_rep(3))), Cond::kTrue, true));
    Inst k;
    k.op = Opc::kTexkill, k.cond = Cond::kLez, k.type = Type::kF32, k.src[0] = isa::temp(t, isa::swiz_rep(0));
    emit(k);
    _s.kills = true;
    for (uint32_t o = 0; o < _m.outputs.size(); ++o)
        if (_m.outputs[o].sem == sh::Sem::kColor) {
            const Dst w{true, static_cast<uint8_t>(_out_base + o), 8, 0};
            emit(alu(Opc::kMul, Type::kF32, w, isa::temp(_out_base + o), isa::temp(t, isa::swiz_rep(0)), {}));
        }
}

// Below HALTI2 booleans are 0.0 / 1.0: they may only select, branch and kill, and move between temps. Checked on the
// module before its temps are packed.
const char* check_booleans(const sh::Module& m) {
    gpu::Vec<uint8_t> boolean; // components of temps last written by a comparison, 4 per temp
    if (!boolean.resize(size_t{m.temps} * 4)) return "out of memory";
    constexpr const char* kErr = "booleans in arithmetic need HALTI2";
    // Loops are scanned again while their end carries booleans into the start that the last scan did not see
    gpu::Vec<uint32_t> body;
    gpu::Vec<uint8_t> seen; // the booleans at the start of each open loop
    const uint32_t n = static_cast<uint32_t>(boolean.size());
    for (uint32_t pc = 0; pc < m.code.size(); ++pc) {
        const sh::Inst& in = m.code[pc];
        if (in.op == sh::Op::kLoop) {
            if (!body.push(pc + 1) || !seen.resize(seen.size() + n)) return "out of memory";
            for (uint32_t i = 0; i < n; ++i) seen[seen.size() - n + i] = boolean[i];
            continue;
        }
        if (in.op == sh::Op::kEndLoop && !body.empty()) {
            uint8_t* at = &seen[seen.size() - n];
            bool more = false;
            for (uint32_t i = 0; i < n; ++i) {
                more |= boolean[i] && !at[i];
                boolean[i] = at[i] = boolean[i] | at[i];
            }
            if (more) {
                pc = body.back() - 1;
                continue;
            }
            body.pop();
            if (!seen.resize(seen.size() - n)) return "out of memory";
            continue;
        }
        const bool cmp = in.op >= sh::Op::kSlt && in.op <= sh::Op::kSgt;
        const bool cond = in.op == sh::Op::kIf || in.op == sh::Op::kKill;
        const bool dot = in.op >= sh::Op::kDp2 && in.op <= sh::Op::kDp4;
        const uint32_t n = sh::op_info(in.op).srcs;
        for (uint32_t i = 0; i < n; ++i) {
            const sh::Src& s = in.src[i];
            if (s.file != sh::File::kTemp || s.index >= m.temps) continue;
            bool any = false;
            for (uint32_t c = 0; c < (cond ? 1u : 4u); ++c)
                if (cond || dot || in.dst.mask >> c & 1) any |= boolean[size_t{s.index} * 4 + comp(s.swizzle, c)] != 0;
            if (!any) continue;
            const bool ok = (i == 0 && (in.op == sh::Op::kSel || cond)) ||
                            (in.op == sh::Op::kMov && !s.neg && !s.abs && !in.dst.sat);
            if (!ok) return kErr;
        }
        if (in.dst.file == sh::File::kOutput && cmp) return kErr;
        if (in.dst.file != sh::File::kTemp || in.dst.index >= m.temps) continue;
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(in.dst.mask >> c & 1)) continue;
            bool b = cmp;
            if (in.op == sh::Op::kMov && in.src[0].file == sh::File::kTemp && in.src[0].index < m.temps)
                b = boolean[size_t{in.src[0].index} * 4 + comp(in.src[0].swizzle, c)] != 0;
            boolean[size_t{in.dst.index} * 4 + c] = b;
        }
    }
    return nullptr;
}

// Before HALTI2 relative indices are integers only as floats: the components of temps used as an index, and those
// connected to them by MOV, IAdd and ISub, may only come from F2I, MOV of such a component, and IAdd or ISub of one and
// an immediate, and serve only as an index or those operands. Checked on the module before its temps are packed.
const char* check_addresses(const sh::Module& m) {
    constexpr const char* kErr = "integers other than relative indices from floats need HALTI2";
    gpu::Vec<uint8_t> a;
    if (!a.resize(size_t{m.temps} * 4)) return "out of memory";
    auto plain = [&](const sh::Src& s) { return s.file == sh::File::kTemp && s.rel == sh::kNoRel && s.index < m.temps; };
    auto pdst = [&](const sh::Dst& d) { return d.file == sh::File::kTemp && d.rel == sh::kNoRel && d.index < m.temps; };
    auto linked = [](sh::Op op) { return op == sh::Op::kMov || op == sh::Op::kIAdd || op == sh::Op::kISub; };
    for (const sh::Inst& in : m.code) {
        for (uint32_t i = 0; i < sh::op_info(in.op).srcs && i < 3; ++i)
            if (in.src[i].rel != sh::kNoRel && in.src[i].rel < m.temps) a[size_t{in.src[i].rel} * 4 + (in.src[i].rel_comp & 3)] = 1;
        if (in.dst.rel != sh::kNoRel && in.dst.rel < m.temps) a[size_t{in.dst.rel} * 4 + (in.dst.rel_comp & 3)] = 1;
        if (in.op == sh::Op::kF2I && pdst(in.dst))
            for (uint32_t c = 0; c < 4; ++c)
                if (in.dst.mask >> c & 1) a[size_t{in.dst.index} * 4 + c] = 1;
    }
    for (bool more = true; more;) {
        more = false;
        for (const sh::Inst& in : m.code) {
            if (!linked(in.op) || !pdst(in.dst)) continue;
            for (uint32_t c = 0; c < 4; ++c) {
                if (!(in.dst.mask >> c & 1)) continue;
                uint8_t& dc = a[size_t{in.dst.index} * 4 + c];
                for (uint32_t i = 0; i < sh::op_info(in.op).srcs; ++i) {
                    if (!plain(in.src[i])) continue;
                    uint8_t& sc = a[size_t{in.src[i].index} * 4 + comp(in.src[i].swizzle, c)];
                    if (dc != sc) dc = sc = 1, more = true;
                }
            }
        }
    }
    for (const sh::Inst& in : m.code) {
        const uint32_t n = sh::op_info(in.op).srcs;
        bool to_addr = false, from_addr = false;
        if (pdst(in.dst))
            for (uint32_t c = 0; c < 4; ++c) to_addr |= (in.dst.mask >> c & 1) && a[size_t{in.dst.index} * 4 + c];
        // the components read: those of the mask, all of dot products, texture and memory operands, x of conditions
        const sh::OpClass cls = sh::op_info(in.op).cls;
        const bool all = (in.op >= sh::Op::kDp2 && in.op <= sh::Op::kDp4) || cls == sh::OpClass::kTex || cls == sh::OpClass::kMem;
        const uint8_t rm = all ? 0xf : in.dst.file != sh::File::kNone ? in.dst.mask : 0x1;
        for (uint32_t i = 0; i < n && i < 3; ++i) {
            const sh::Src& s = in.src[i];
            if (!plain(s)) continue;
            for (uint32_t c = 0; c < 4; ++c) from_addr |= (rm >> c & 1) && a[size_t{s.index} * 4 + comp(s.swizzle, c)] != 0;
        }
        if (in.dst.file == sh::File::kTemp && in.dst.index < m.temps && in.dst.rel == sh::kNoRel) {
            for (const sh::TempArray& ar : m.arrays)
                if (to_addr && in.dst.index >= ar.first && in.dst.index - ar.first < ar.len) return kErr;
        }
        if (!to_addr && !from_addr) continue;
        // writes of index components and their reads
        bool ok = false;
        if (in.op == sh::Op::kF2I) ok = to_addr && !from_addr;
        else if (in.op == sh::Op::kMov) ok = to_addr && plain(in.src[0]) && !in.src[0].neg && !in.src[0].abs && !in.dst.sat;
        else if (in.op == sh::Op::kIAdd || in.op == sh::Op::kISub) {
            const bool i0 = in.src[0].file == sh::File::kImm, i1 = in.src[1].file == sh::File::kImm;
            ok = to_addr && (i0 != i1) && plain(in.src[i0 ? 1 : 0]);
        }
        if (!ok || !pdst(in.dst)) return kErr;
    }
    return nullptr;
}

} // namespace

const char* cg_compile(const ShaderLimits& lim, const sh::Module& m, Shader& out, const CgOptions& opt) {
    if (!lim.ints()) {
        if (const char* err = check_booleans(m)) return err;
        if (const char* err = check_addresses(m)) return err;
    }
    // Temps packed by live range first: the cores have 64 or fewer per thread
    sh::Module packed;
    if (!packed.copy_header(m) || !packed.code.copy_from(m.code)) return "out of memory";
    const char* err = nullptr;
    if (!sh::compact_temps(packed, nullptr, &err)) return err ? err : "temps";
    Cg cg(lim, packed, out, opt);
    return cg.run();
}

} // namespace fb::viv
