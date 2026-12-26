// Host test of the VideoCore IV shader compiler: IR modules compiled, run in the QPU simulator and compared with the
// IR interpreter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/compiler.h"
#include "core/shader/interp.h"
#include "qpu_sim.h"

#include <cstdlib>
#include <map>

#ifdef VC4_MESA_CHECK
extern "C" void vc4_qpu_validate(uint64_t* insts, uint32_t num_inst); // aborts with a message
#endif

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

using namespace fb::vc4;
namespace sh = gpu::shader;
namespace ip = gpu::shader::interp;
using abi::PipeFmt;
using vc4sim::f;
using vc4sim::kLanes;
using vc4sim::L16;
using vc4sim::u;

namespace {

int failures = 0, checks = 0, test_fails = 0;
std::string cur_test;
bool verbose = false;

#define EXPECT(c, ...)                                                                                                 \
    do {                                                                                                               \
        ++checks;                                                                                                      \
        if (!(c)) {                                                                                                    \
            ++failures;                                                                                                \
            if (++test_fails <= 3) {                                                                                   \
                std::printf("FAIL %s:%d [%s]: %s: ", __FILE__, __LINE__, cur_test.c_str(), #c);                        \
                std::printf(__VA_ARGS__);                                                                              \
                std::printf("\n");                                                                                     \
            }                                                                                                          \
        }                                                                                                              \
    } while (0)

void mesa_validate([[maybe_unused]] const Program& p) {
#ifdef VC4_MESA_CHECK
    std::vector<uint64_t> w(p.code.data(), p.code.data() + p.code.size());
    vc4_qpu_validate(w.data(), uint32_t(w.size()));
#endif
}

void dump(const Program& p) {
    for (size_t i = 0; i < p.code.size(); ++i) {
        char b[240];
        qpu::disasm(p.code[i], b, sizeof(b));
        std::printf("  %3zu: %016llx  %s\n", i, (unsigned long long)p.code[i], b);
    }
}

struct Env {
    std::map<uint32_t, std::vector<uint32_t>> cbuf;
    float vp[4] = {100.0f, -60.0f, 0.5f, 0.5f}; // half width and height in pixels, z scale and offset
    float fy_scale = 1.0f, fy_off = 0.0f;
    float blend[4] = {0.25f, 0.5f, 0.75f, 0.6f};
    uint32_t stencil[3] = {0x11223344u, 0x55667788u, 0x99aabbccu};
    uint32_t tex_w = 16, tex_h = 8;
    float lod_bias = 0.75f, level = 2.0f, lod_low = 0.5f, lod_high = 3.25f;
};

uint32_t byte(float v) { return v >= 1.0f ? 255u : v > 0.0f ? uint32_t(v * 255.0f + 0.5f) : 0u; }
constexpr uint32_t kCbufAt = 0x40000000u, kStippleBuf = 31;

uint32_t resolve(const Uniform& un, const Env& e, uint8_t red_byte) {
    using K = UniformKind;
    switch (un.kind) {
    case K::kConstant: return un.value;
    case K::kStreamAddr: return vc4sim::kStreamBase;
    case K::kCbufWord: {
        auto it = e.cbuf.find(un.a);
        return it == e.cbuf.end() || un.b / 4 >= it->second.size() ? 0 : it->second[un.b / 4];
    }
    case K::kCbufAddr: return (kCbufAt | un.a << 20) + un.b;
    case K::kTexP0: return 0xc0000000u | un.a;
    case K::kTexP1: return 0xc1000000u | un.a;
    case K::kTexP2: return 0xc2000000u | un.a << 1 | un.value;
    case K::kTexBorder: return 0xc3000000u | un.a;
    case K::kTexScaleX: return u(1.0f / float(e.tex_w));
    case K::kTexScaleY: return u(1.0f / float(e.tex_h));
    case K::kTexLodBias: return u(e.lod_bias);
    case K::kTexLevel: return u(e.level);
    case K::kTexSizeX: return u(float(e.tex_w));
    case K::kTexSizeY: return u(float(e.tex_h));
    case K::kTexLodLow: return u(e.lod_low);
    case K::kTexLodHigh: return u(e.lod_high);
    case K::kViewportXScale: return u(e.vp[0] * 16.0f);
    case K::kViewportYScale: return u(e.vp[1] * 16.0f);
    case K::kViewportZScale: return u(e.vp[2]);
    case K::kViewportZOffset: return u(e.vp[3]);
    case K::kFragCoordYScale: return u(e.fy_scale);
    case K::kFragCoordYOffset: return u(e.fy_off);
    case K::kBlendColor: return byte(e.blend[0]) << 8 * red_byte | byte(e.blend[1]) << 8 | byte(e.blend[2]) << 8 * (2 - red_byte) | byte(e.blend[3]) << 24;
    case K::kBlendAlpha: return byte(e.blend[3]) * 0x01010101u;
    case K::kStencil: return e.stencil[un.a];
    case K::kStippleAddr: return kCbufAt | kStippleBuf << 20;
    }
    return 0xdeadbeef;
}

// Texture model of both sides: a word made of what the lookup carries
struct TexIn {
    uint32_t unit = 0;
    int mode = 0; // 0 implicit, 1 bias, 2 level
    bool cube = false, border = false;
    float c[3] = {}, lod = 0;
};
uint32_t frac8(float v) { return uint32_t(int32_t(std::floor(v * 64.0f + 0.5f))) & 255; }
uint32_t texel(const TexIn& t) {
    return frac8(t.c[0] + 0.25f * float(t.unit)) | frac8(t.c[1] + 0.5f * t.c[2]) << 8 | (frac8(t.lod) ^ uint32_t(t.mode * 64)) << 16 |
           (frac8(0.7f * t.c[0] - 0.3f * t.c[1]) ^ uint32_t(t.cube * 16 + t.border * 32)) << 24;
}
bool is_cube(sh::TexTarget t) { return t == sh::TexTarget::kCube || t == sh::TexTarget::kShadowCube; }
int dims(sh::TexTarget t) { return is_cube(t) ? 3 : t == sh::TexTarget::k1D || t == sh::TexTarget::kShadow1D ? 1 : 2; }

struct TexCtx {
    const Env* e;
    const FsKey* key;
};
bool compare(uint8_t func, float r, float d) {
    using C = abi::PipeCompare;
    switch (static_cast<C>(func)) {
    case C::kNever: return false;
    case C::kLess: return r < d;
    case C::kEqual: return r == d;
    case C::kLessEqual: return r <= d;
    case C::kGreater: return r > d;
    case C::kNotEqual: return r != d;
    case C::kGreaterEqual: return r >= d;
    default: return true;
    }
}

void ir_tex(void* user, const ip::TexReq& q) {
    const TexCtx& x = *static_cast<const TexCtx*>(user);
    const TexKey& k = x.key->tex[q.unit];
    const bool shadow = q.target >= sh::TexTarget::kShadow1D && q.target <= sh::TexTarget::kShadowRect;
    TexIn in[ip::kLanes];
    for (uint32_t l = 0; l < ip::kLanes; ++l) {
        TexIn t;
        t.unit = q.unit, t.cube = is_cube(q.target), t.border = k.border;
        t.mode = q.op == sh::Op::kTxl || k.lod != TexKey::kHardware ? 2 : q.op == sh::Op::kTxb || k.lod_bias ? 1 : 0;
        const float qd = q.op == sh::Op::kTxp ? f(q.src[0]->v[3][l]) : 1.0f;
        const int n = dims(q.target);
        for (int c = 0; c < n; ++c) t.c[c] = f(q.src[0]->v[c][l]) / qd;
        if (n == 1) t.c[1] = 0.5f;
        if (q.target == sh::TexTarget::kRect || q.target == sh::TexTarget::kShadowRect) t.c[0] /= float(x.e->tex_w), t.c[1] /= float(x.e->tex_h);
        if (k.mirror_s) t.c[0] = std::fabs(t.c[0]);
        if (k.mirror_t) t.c[1] = std::fabs(t.c[1]);
        if (k.clamp_s) t.c[0] = std::fmin(std::fmax(t.c[0], 0.0f), 1.0f);
        if (k.clamp_t) t.c[1] = std::fmin(std::fmax(t.c[1], 0.0f), 1.0f);
        if (t.cube) {
            const float m = std::fmax(std::fmax(std::fabs(t.c[0]), std::fabs(t.c[1])), std::fabs(t.c[2]));
            for (float& c : t.c) c /= m;
        }
        if (q.op == sh::Op::kTxb || q.op == sh::Op::kTxl) t.lod = f(q.src[1]->v[0][l]);
        if (k.lod_bias) t.lod += x.e->lod_bias;
        if (k.lod == TexKey::kFixed) t.lod = x.e->level;
        in[l] = t;
    }
    for (uint32_t l = 0; l < ip::kLanes; ++l) {
        TexIn t = in[l];
        const float qd = q.op == sh::Op::kTxp ? f(q.src[0]->v[3][l]) : 1.0f;
        if (k.lod == TexKey::kShader) {
            float lod = t.lod + x.e->level;
            if (q.op != sh::Op::kTxl) {
                float rho = 0;
                for (uint32_t step = 1; step <= 2; ++step) {
                    float sum = 0;
                    for (int c = 0; c < (t.cube ? 3 : 2); ++c) {
                        const float d = (in[l | step].c[c] - in[l & ~step].c[c]) * float(c == 1 ? x.e->tex_h : x.e->tex_w) * (t.cube ? 0.5f : 1.0f);
                        sum += d * d;
                    }
                    rho = std::fmax(rho, sum);
                }
                lod = t.lod + 0.5f * std::log2(rho);
            }
            t.lod = std::fmin(std::fmax(lod, x.e->lod_low), x.e->lod_high);
        }
        const uint32_t w = texel(t);
        float v[6] = {0, 0, 0, 0, 0, 1};
        if (k.depth) {
            float d = float(w >> 8) / 16777215.0f;
            if (shadow) {
                const int rc = is_cube(q.target) ? 3 : 2;
                const float r = std::fmin(std::fmax(f(q.src[0]->v[rc][l]) / (rc == 3 ? 1.0f : qd), 0.0f), 1.0f);
                d = compare(k.compare, r, d) ? 1.0f : 0.0f;
            }
            v[0] = d, v[3] = 1.0f;
        } else {
            for (int c = 0; c < 4; ++c) v[c] = float(w >> 8 * c & 255) / 255.0f;
            for (int c = 0; c < 3 && k.srgb; ++c) v[c] = v[c] <= 0.04045f ? v[c] / 12.92f : std::pow((v[c] + 0.055f) / 1.055f, 2.4f);
        }
        for (int c = 0; c < 4; ++c) q.dst->v[c][l] = u(v[k.swizzle[c]]);
    }
}

L16 sim_tmu(const Env& e, const vc4sim::Lookup& r, std::string& bad) {
    namespace wr = qpu::wr;
    L16 out{};
    if (r.direct) {
        const L16& a = *r.reg(wr::kTmu0S);
        for (int l = 0; l < kLanes; ++l) {
            auto it = e.cbuf.find((a[l] - kCbufAt) >> 20);
            const uint32_t i = (a[l] & 0xfffff) / 4;
            if (it == e.cbuf.end() || i >= it->second.size() || (a[l] & 3)) bad = "lookup outside of its buffer";
            else out[l] = it->second[i];
        }
        return out;
    }
    const L16 *s = r.reg(wr::kTmu0S), *t = r.reg(wr::kTmu0T), *rr = r.reg(wr::kTmu0R), *b = r.reg(wr::kTmu0B);
    if (!s || !t || r.config.size() != r.coord.size() || r.config[0] >> 24 != 0xc0 || r.config[1] >> 24 != 0xc1) {
        bad = "bad lookup setup";
        return out;
    }
    const uint32_t unit = r.config[0] & 0xff;
    const bool p2 = r.config.size() > 2 && r.config[2] >> 24 == 0xc2;
    if (r.config.size() > 2 && !p2 && r.config[2]) bad = "bad third configuration word";
    if (r.config.size() > 3 && r.config[3]) bad = "bad fourth configuration word";
    for (int l = 0; l < kLanes; ++l) {
        TexIn x;
        x.unit = unit, x.c[0] = f((*s)[l]), x.c[1] = f((*t)[l]);
        if (rr && (*rr)[l] == (0xc3000000u | unit)) x.border = true;
        else if (rr) x.cube = true, x.c[2] = f((*rr)[l]);
        if (b) x.lod = f((*b)[l]), x.mode = p2 && (r.config[2] & 1) ? 2 : 1;
        if (x.cube && !p2) bad = "cube map without its face stride";
        out[l] = texel(x);
    }
    return out;
}

bool close(uint32_t got, uint32_t want, bool is_float, float tol) {
    if (got == want || (is_float && !((got | want) << 1))) return true;
    if (!is_float) return false;
    const float g = f(got), w = f(want);
    if (std::isnan(g) && std::isnan(w)) return true;
    if (std::isinf(w)) return true; // a division by zero is undefined, the Newton steps give a NaN
    return std::fabs(g - w) <= tol * std::fmax(std::fabs(w), 1.0f);
}

// Four 2x2 quads side by side, lane x + 2 y within its quad
int lane_x(int l) { return (l >> 2) * 2 + (l & 1); }
int lane_y(int l) { return l >> 1 & 1; }
float lane_val(int l, int k) { return 0.25f * float(l) - 1.5f + 0.375f * float(k) - 0.0625f * float((l * 7 + k * 3) % 5); }

struct FsOpts {
    int tol = 1;            // of the bytes
    uint32_t ms = 0xffff;   // covered lanes
    uint32_t back = 0;      // back facing lanes
    uint32_t zfail = 0;     // lanes the depth test drops
    bool expect_fail = false;
    int threaded = -1;      // expectation, if any
    float scale = 1.0f;     // of the expected colour, for ddy
};

// Reference of the blend stage in floats, on bytes
float blend_factor(abi::PipeBlendFactor x, int c, const float* s, const float* d, const float* k) {
    using B = abi::PipeBlendFactor;
    switch (x) {
    case B::kZero: return 0;
    case B::kOne: return 1;
    case B::kSrcColor: return s[c];
    case B::kOneMinusSrcColor: return 1 - s[c];
    case B::kDstColor: return d[c];
    case B::kOneMinusDstColor: return 1 - d[c];
    case B::kSrcAlpha: return s[3];
    case B::kOneMinusSrcAlpha: return 1 - s[3];
    case B::kDstAlpha: return d[3];
    case B::kOneMinusDstAlpha: return 1 - d[3];
    case B::kConstColor: return k[c];
    case B::kOneMinusConstColor: return 1 - k[c];
    case B::kConstAlpha: return k[3];
    case B::kOneMinusConstAlpha: return 1 - k[3];
    case B::kSrcAlphaSaturate: return c == 3 ? 1.0f : std::fmin(s[3], 1 - d[3]);
    default: return 0;
    }
}
uint32_t logic_op(abi::PipeLogicOp op, uint32_t s, uint32_t d) {
    // GL order: bit 3 - (2 s + d) of the code, as in the table of GL 2.1 section 4.1.10
    static const uint32_t kTruth[16] = {0x0, 0x8, 0x4, 0xc, 0x2, 0xa, 0x6, 0xe, 0x1, 0x9, 0x5, 0xd, 0x3, 0xb, 0x7, 0xf}; // s d: 11 10 01 00
    const uint32_t t = kTruth[uint32_t(op)];
    return (t & 8 ? s & d : 0) | (t & 4 ? s & ~d : 0) | (t & 2 ? ~s & d : 0) | (t & 1 ? ~s & ~d : 0);
}
uint32_t frame_word(const FsKey& key, const Env& e, const float* c, uint32_t dst) {
    const gpu::pipe::Blend& b = key.blend;
    const int at[4] = {key.red_byte, 1, 2 - key.red_byte, 3};
    float s[4], d[4], k[4];
    for (int i = 0; i < 4; ++i) {
        s[i] = float(byte(c[i])) / 255.0f, d[i] = float(dst >> 8 * at[i] & 255) / 255.0f, k[i] = float(byte(e.blend[i])) / 255.0f;
    }
    if (!key.dst_alpha) d[3] = 1.0f;
    uint32_t r = 0;
    for (int i = 0; i < 4; ++i) {
        const uint32_t db = dst >> 8 * at[i] & 255;
        uint32_t v = byte(s[i]);
        if (b.logic) {
            v = logic_op(b.logic_op, v, key.dst_alpha || i < 3 ? db : 255) & 255;
        } else if (b.enable) {
            const float sv = s[i] * blend_factor(i < 3 ? b.src_rgb : b.src_a, i, s, d, k), dv = d[i] * blend_factor(i < 3 ? b.dst_rgb : b.dst_a, i, s, d, k);
            using E = abi::PipeBlendEq;
            switch (i < 3 ? b.eq_rgb : b.eq_a) {
            case E::kAdd: v = byte(sv + dv); break;
            case E::kSubtract: v = byte(sv - dv); break;
            case E::kReverseSubtract: v = byte(dv - sv); break;
            case E::kMin: v = byte(std::fmin(s[i], d[i])); break;
            case E::kMax: v = byte(std::fmax(s[i], d[i])); break;
            }
        }
        if (!(b.color_mask >> i & 1)) v = db;
        r |= v << 8 * at[i];
    }
    return r;
}
uint32_t dest_word(int l) { return 0x10305070u * uint32_t(l + 1) ^ 0x00c0ff40u * uint32_t(l & 3); }

void run_fs(const char* name, const sh::Module& m, const FsKey& key, const Env& env, const FsOpts& opt = {}) {
    cur_test = name, test_fails = 0;
    Program p;
    const char* why = nullptr;
    const bool ok = compile_fs(m, key, p, &why);
    if (opt.expect_fail) {
        EXPECT(!ok, "compile was expected to fail");
        if (!ok && verbose) std::printf("  %s: fails as expected: %s\n", name, why);
        return;
    }
    EXPECT(ok, "compile failed: %s", why ? why : "?");
    if (!ok) return dump(p);
    mesa_validate(p);
    if (opt.threaded >= 0) EXPECT(p.threaded == (opt.threaded != 0), "threaded %d", p.threaded);
    vc4sim::Sim s;
    s.fs = true, s.threaded = p.threaded;
    s.code.assign(p.code.data(), p.code.data() + p.code.size());
    for (const Uniform& un : p.uniforms) s.uniforms.push_back(resolve(un, env, key.red_byte));
    std::string bad;
    s.tmu = [&](const vc4sim::Lookup& r) { return sim_tmu(env, r, bad); };
    L16 w, zi;
    for (int l = 0; l < kLanes; ++l) {
        w[l] = u(0.75f + 0.03125f * float(l));
        zi[l] = 0x123456u + 0x080000u * uint32_t(l);
        s.ms[l] = opt.ms >> l & 1 ? 0xf : 0;
        s.rev[l] = opt.back >> l & 1;
        s.x[l] = uint32_t(lane_x(l) + 32), s.y[l] = uint32_t(lane_y(l) + 6);
        s.dest[l] = dest_word(l), s.zpass[l] = !(opt.zfail >> l & 1);
    }
    s.ra[15] = w, s.rb[15] = zi;

    ip::Program* prog = ip::create(m);
    EXPECT(prog, "interp create");
    if (!prog) return;
    ip::Machine mach;
    mach.bind(prog);
    for (auto& [b, words] : env.cbuf) mach.set_cbuf(b, reinterpret_cast<const uint8_t*>(words.data()), words.size() * 4);
    TexCtx tc{&env, &key};
    mach.set_tex(ir_tex, &tc);
    auto set_in = [&](uint32_t i, uint32_t c, int l, uint32_t v) { mach.in(i, 0, uint32_t(l) / 4)->v[c][l % 4] = v; };
    // partial value and C of varying k; the shader gets partial * W + C
    int k = 0;
    auto add = [&](bool flat) {
        L16 a, b, v;
        for (int l = 0; l < kLanes; ++l) {
            // C is constant across a quad, and so is a flat value
            a[l] = u(lane_val(l, k + 3) * 0.5f + 0.25f), b[l] = u(lane_val(l & 12, k) + 0.125f * float(k));
            v[l] = flat ? b[l] : u(f(a[l]) * f(w[l]) + f(b[l]));
        }
        s.varyings.push_back({a, b});
        ++k;
        return v;
    };
    L16 pc[2] = {};
    if (key.is_points) pc[0] = add(false), pc[1] = add(false);
    else if (key.is_lines) add(false);
    std::vector<L16> slots;
    for (const VaryingSlot& v : p.fs_inputs) slots.push_back(add(v.flat));
    for (uint32_t i = 0; i < m.inputs.size(); ++i) {
        const sh::Io& io = m.inputs[i];
        for (int l = 0; l < kLanes; ++l) {
            switch (io.sem) {
            case sh::Sem::kFragCoord:
                set_in(i, 0, l, u(float(s.x[l]) + 0.5f));
                set_in(i, 1, l, u((float(s.y[l]) + 0.5f) * env.fy_scale + env.fy_off));
                set_in(i, 2, l, u(float(zi[l]) / 16777215.0f));
                set_in(i, 3, l, u(1.0f / f(w[l])));
                break;
            case sh::Sem::kFrontFace: set_in(i, 0, l, s.rev[l] ? 0 : ~0u); break;
            case sh::Sem::kPointCoord:
                set_in(i, 0, l, pc[0][l]);
                set_in(i, 1, l, u(key.point_coord_upper_left ? 1.0f - f(pc[1][l]) : f(pc[1][l])));
                break;
            default:
                for (uint32_t c = 0; c < 4; ++c) {
                    const bool back = key.two_side && io.sem == sh::Sem::kColor && s.rev[l];
                    for (size_t j = 0; j < p.fs_inputs.size(); ++j) {
                        const VaryingSlot& v = p.fs_inputs[j];
                        if (v.index == io.index && v.comp == c && v.sem == (back ? sh::Sem::kBackColor : io.sem)) set_in(i, c, l, slots[j][l]);
                    }
                }
            }
        }
    }
    const bool sim_ok = s.run();
    EXPECT(sim_ok, "sim: %s (after %llu instructions)", s.error.c_str(), (unsigned long long)s.executed);
    EXPECT(bad.empty(), "%s", bad.c_str());
    uint32_t done = mach.run(0xffff, true);
    for (size_t j = 0; j < p.fs_inputs.size(); ++j) {
        const VaryingSlot& v = p.fs_inputs[j];
        if (v.sem != sh::Sem::kClipDist) continue;
        EXPECT(key.clip_mask >> (v.index * 4 + v.comp) & 1, "clip distance %d.%d of no plane", v.index, v.comp);
        for (int l = 0; l < kLanes; ++l)
            if (f(slots[j][l]) < 0) done &= ~(1u << l);
    }
    if (key.poly_stipple)
        for (int l = 0; l < kLanes; ++l) {
            const int y = int(std::floor((float(s.y[l]) + 0.5f) * env.fy_scale + env.fy_off));
            if (!(env.cbuf.at(kStippleBuf)[size_t(y & 31)] << (s.x[l] & 31) & 0x80000000u)) done &= ~(1u << l);
        }
    if (sim_ok) {
        EXPECT(s.unlocked && s.color_written, "tile buffer: unlocked %d colour %d", s.unlocked, s.color_written);
        EXPECT(s.z_written == key.zs, "Z written %d", s.z_written);
        EXPECT(s.stencil.size() == size_t(key.stencil) + (key.stencil && key.stencil_masks), "%zu stencil setups", s.stencil.size());
        for (size_t i = 0; i < s.stencil.size(); ++i) EXPECT(s.stencil[i] == env.stencil[i == key.stencil ? 2 : i], "stencil setup %zu", i);
        uint32_t co = ~0u, dout = ~0u;
        for (uint32_t i = 0; i < m.outputs.size(); ++i) {
            if (m.outputs[i].sem == sh::Sem::kColor && m.outputs[i].index == 0) co = i;
            if (m.outputs[i].sem == sh::Sem::kDepth) dout = i;
        }
        for (int l = 0; l < kLanes; ++l) {
            const bool alive = (done & opt.ms) >> l & 1, shown = alive && !(key.zs && opt.zfail >> l & 1);
            auto out = [&](uint32_t o, uint32_t c) { return mach.out(o, uint32_t(l) / 4)->v[c][l % 4]; };
            if (key.zs) {
                EXPECT((s.z_mask[l] != 0) == alive, "lane %d Z mask %u, alive %d", l, s.z_mask[l], alive);
                uint32_t want = zi[l];
                if (dout != ~0u) want = uint32_t(std::fmin(std::fmax(f(out(dout, 0)), 0.0f), 1.0f) * 16777215.0f);
                if (alive) EXPECT(std::abs(int32_t(s.z_value[l] - want)) <= (dout == ~0u ? 0 : 2), "lane %d Z %06x want %06x", l, s.z_value[l], want);
            }
            if (!key.color) continue;
            EXPECT((s.color_mask[l] != 0) == shown, "lane %d colour mask %u, shown %d", l, s.color_mask[l], shown);
            if (!shown || co == ~0u) continue;
            float c[4];
            for (uint32_t i = 0; i < 4; ++i) c[i] = f(out(co, i)) * opt.scale;
            const uint32_t want = frame_word(key, env, c, s.dest[l]);
            for (int b = 0; b < (key.dst_alpha ? 4 : 3); ++b) {
                const int g = int(s.color[l] >> 8 * b & 255), x = int(want >> 8 * b & 255);
                EXPECT(std::abs(g - x) <= opt.tol, "lane %d byte %d: %d want %d (word %08x want %08x)", l, b, g, x, s.color[l], want);
            }
        }
    }
    if (test_fails || verbose) dump(p);
    if (verbose) std::printf("  %s: %zu instructions, %zu uniforms, %d threads\n", name, p.code.size(), p.uniforms.size(), 1 + p.threaded);
    ip::destroy(prog);
}

struct VsOpts {
    float tol = 2e-6f;
    bool is_float = true;
    bool expect_fail = false;
    uint32_t valid = 0xffff;  // lanes with a vertex, the others hold garbage
    uint32_t garbage = 0x7fc00000u;
    uint64_t limit = 1u << 26;
    std::function<uint32_t(uint32_t loc, uint32_t word, int lane)> attr; // memory words of the attributes
    int cs_words = -1;        // attribute words the coordinate shader may read
};

// Reference of the vertex fetch: component c of the format from the words in memory
uint32_t fetch(PipeFmt fmt, const uint32_t* w, int c) {
    using F = PipeFmt;
    auto by = [&](int i) { return w[i / 4] >> 8 * (i & 3) & 255; };
    auto hw = [&](int i) { return w[i / 2] >> 16 * (i & 1) & 0xffff; };
    const uint32_t one = c == 3 ? u(1.0f) : 0;
    switch (fmt) {
    case F::kNone: case F::kR32G32B32A32Float: return w[c];
    case F::kR32G32B32Float: return c < 3 ? w[c] : one;
    case F::kR32G32Float: return c < 2 ? w[c] : one;
    case F::kR32Float: return c < 1 ? w[c] : one;
    case F::kR32G32Sint: return c < 2 ? w[c] : c == 3;
    case F::kR16G16Float: return c < 2 ? u(vc4sim::from_half(uint16_t(hw(c)))) : one;
    case F::kR16G16B16A16Float: return u(vc4sim::from_half(uint16_t(hw(c))));
    case F::kR8G8B8A8Unorm: return u(float(by(c)) / 255.0f);
    case F::kB8G8R8A8Unorm: return u(float(by(c == 3 || c == 1 ? c : 2 - c)) / 255.0f);
    case F::kR8G8B8A8Snorm: return u(std::fmax(float(int8_t(by(c))) / 127.0f, -1.0f));
    case F::kR8G8B8A8Uscaled: return u(float(by(c)));
    case F::kR8G8B8A8Uint: return by(c);
    case F::kR8G8B8A8Sint: return uint32_t(int32_t(int8_t(by(c))));
    case F::kR16G16Unorm: return c < 2 ? u(float(hw(c)) / 65535.0f) : one;
    case F::kR16G16B16A16Unorm: return u(float(hw(c)) / 65535.0f);
    case F::kR16G16Snorm: return c < 2 ? u(std::fmax(float(int16_t(hw(c))) / 32767.0f, -1.0f)) : one;
    case F::kR16G16B16A16Sscaled: return u(float(int16_t(hw(c))));
    case F::kR16G16B16A16Sint: return uint32_t(int32_t(int16_t(hw(c))));
    case F::kR10G10B10A2Unorm: return u(c == 3 ? float(w[0] >> 30) / 3.0f : float(w[0] >> 10 * c & 1023) / 1023.0f);
    default: std::abort();
    }
}

void run_vs(const char* name, const sh::Module& m, const VsKey& key, const Env& env, const VsOpts& opt = {}) {
    cur_test = name, test_fails = 0;
    for (int coord = 0; coord < 2; ++coord) {
        Program p;
        const char* why = nullptr;
        const bool ok = compile_vs(m, key, coord, p, &why);
        if (opt.expect_fail) {
            EXPECT(!ok, "compile was expected to fail");
            continue;
        }
        EXPECT(ok, "compile (%s) failed: %s", coord ? "coord" : "vertex", why ? why : "?");
        if (!ok) {
            dump(p);
            continue;
        }
        mesa_validate(p);
        vc4sim::Sim s;
        s.limit = opt.limit;
        s.code.assign(p.code.data(), p.code.data() + p.code.size());
        for (const Uniform& un : p.uniforms) s.uniforms.push_back(resolve(un, env, 0));
        std::string bad;
        s.tmu = [&](const vc4sim::Lookup& r) { return sim_tmu(env, r, bad); };
        auto word = [&](uint32_t loc, uint32_t n, int l) {
            if (!(opt.valid >> l & 1)) return opt.garbage;
            return opt.attr ? opt.attr(loc, n, l) : u(lane_val(l, int(loc * 4 + n)) * 2.0f);
        };
        uint32_t words = 0;
        for (uint32_t a = 0; a < kMaxAttribs; ++a)
            for (uint32_t n = 0; n < p.attr_words[a]; ++n, ++words) {
                L16 v;
                for (int l = 0; l < kLanes; ++l) v[l] = word(a, n, l);
                s.vpm_in.push_back(v);
            }
        EXPECT(words, "no attribute");
        if (coord && opt.cs_words >= 0) EXPECT(words == uint32_t(opt.cs_words), "%u attribute words", words);
        ip::Program* prog = ip::create(m);
        EXPECT(prog, "interp create");
        if (!prog) continue;
        ip::Machine mach;
        mach.bind(prog);
        for (auto& [b, w] : env.cbuf) mach.set_cbuf(b, reinterpret_cast<const uint8_t*>(w.data()), w.size() * 4);
        for (uint32_t i = 0; i < m.inputs.size(); ++i)
            for (int l = 0; l < kLanes; ++l) {
                uint32_t w[4];
                for (uint32_t n = 0; n < 4; ++n) w[n] = word(m.inputs[i].index, n, l);
                for (int c = 0; c < 4; ++c) mach.in(i, 0, uint32_t(l) / 4)->v[c][l % 4] = fetch(key.attr[m.inputs[i].index], w, c);
            }
        const bool sim_ok = s.run();
        EXPECT(sim_ok, "sim (%s): %s", coord ? "coord" : "vertex", s.error.c_str());
        EXPECT(bad.empty(), "%s", bad.c_str());
        mach.run(opt.valid, false);
        uint32_t pos = ~0u, psz = ~0u;
        for (uint32_t i = 0; i < m.outputs.size(); ++i) {
            if (m.outputs[i].sem == sh::Sem::kPosition) pos = i;
            if (m.outputs[i].sem == sh::Sem::kPointSize) psz = i;
        }
        auto out = [&](uint32_t o, uint32_t c, int l) { return mach.out(o, uint32_t(l) / 4)->v[c][l % 4]; };
        uint32_t row = 0;
        for (int l = 0; l < kLanes && sim_ok; ++l) {
            if (!(opt.valid >> l & 1)) continue;
            row = 0;
            auto got = [&] { return row < s.vpm_out.size() ? s.vpm_out[row++][l] : 0xfeedfaceu; };
            const float x = f(out(pos, 0, l)), y = f(out(pos, 1, l)), z = f(out(pos, 2, l)), rcp = 1.0f / f(out(pos, 3, l));
            for (uint32_t c = 0; coord && c < 4; ++c) {
                const uint32_t g = got(), want = c == 2 && key.clip_half_z ? u(2.0f * z - f(out(pos, 3, l))) : out(pos, c, l);
                EXPECT(close(g, want, true, 2e-6f), "clip %u lane %d: %g want %g", c, l, f(g), f(want));
            }
            const uint32_t xy = got();
            const float sx = x * env.vp[0] * 16.0f * rcp, sy = y * env.vp[1] * 16.0f * rcp;
            if (std::fabs(sx) < 32000.0f && std::fabs(sy) < 32000.0f)
                EXPECT(std::fabs(float(int16_t(xy)) - sx) <= 0.51f && std::fabs(float(int16_t(xy >> 16)) - sy) <= 0.51f,
                       "screen lane %d: %d %d want %g %g", l, int16_t(xy), int16_t(xy >> 16), sx, sy);
            const uint32_t zs = got(), iw = got();
            EXPECT(close(zs, u(z * env.vp[2] * rcp + env.vp[3]), true, 4e-6f), "zs lane %d: %g", l, f(zs));
            EXPECT(close(iw, u(rcp), true, 1e-6f), "1/w lane %d: %g want %g", l, f(iw), rcp);
            if (key.point_size) {
                const uint32_t g = got(), want = psz == ~0u ? u(1.0f) : out(psz, 0, l);
                EXPECT(close(g, coord ? u(std::fmax(f(want), 0.125f)) : want, true, 2e-6f), "point size lane %d: %g", l, f(g));
            }
            for (uint32_t i = 0; !coord && i < key.num_varyings; ++i) {
                const VaryingSlot& v = key.varyings[i];
                uint32_t want = 0;
                for (uint32_t o = 0; o < m.outputs.size(); ++o)
                    if (m.outputs[o].sem == v.sem && m.outputs[o].index == v.index) want = out(o, v.comp, l);
                const uint32_t g = got();
                EXPECT(close(g, want, opt.is_float, opt.tol), "varying %u lane %d: %08x (%g) want %08x (%g)", i, l, g, f(g), want, f(want));
            }
        }
        if (sim_ok) EXPECT(row == s.vpm_out.size() && row == p.vpm_out, "%zu rows written, %u claimed, %u checked", s.vpm_out.size(), p.vpm_out, row);
        if (test_fails || verbose) dump(p);
        if (verbose) std::printf("  %s %s: %zu instructions, %zu uniforms\n", name, coord ? "coord" : "vertex", p.code.size(), p.uniforms.size());
        ip::destroy(prog);
    }
}

using sh::Op;
sh::Src R(uint32_t r, uint8_t s = sh::kSwzId) { return sh::rsrc(r, s); }
sh::Src I(uint32_t i, uint8_t s = sh::kSwzId) { return sh::isrc(i, s); }
sh::Src C(uint32_t r, uint8_t c) { return sh::rsrc(r, sh::swz_rep(c)); }
sh::Dst D(uint32_t r, uint8_t m = sh::kMaskAll) { return sh::rdst(r, m); }
sh::Dst O(uint32_t o, uint8_t m = sh::kMaskAll) { return sh::odst(o, m); }

// Vertex shader whose generic outputs show 32-bit results as they are
struct Vs {
    sh::Module m;
    std::vector<VaryingSlot> slots;
    VsKey key;
    uint32_t pos;
    Vs() {
        m.stage = sh::Stage::kVertex;
        pos = m.output(sh::Sem::kPosition, 0);
        m.emit(Op::kMov, O(pos), sh::msrc(m.imm_f(0.5f, -0.25f, 0.75f, 2.0f)));
    }
    uint32_t out(uint8_t index) {
        for (uint8_t c = 0; c < 4; ++c) slots.push_back({sh::Sem::kGeneric, index, c, false});
        return m.output(sh::Sem::kGeneric, index);
    }
    void run(const char* name, const Env& e = {}, const VsOpts& o = {}) {
        key.varyings = slots.data(), key.num_varyings = uint32_t(slots.size());
        run_vs(name, m, key, e, o);
    }
};
FsKey color_key() {
    FsKey k;
    k.color = true;
    return k;
}

// ---- operations, compared bit by bit or within a tolerance through the vertex shader

void t_float_ops() {
    struct Case { const char* name; Op op; int srcs; float tol; };
    const Case cs[] = {
        {"mov", Op::kMov, 1, 0}, {"add", Op::kAdd, 2, 0}, {"mul", Op::kMul, 2, 0}, {"mad", Op::kMad, 3, 1e-6f}, {"min", Op::kMin, 2, 0},
        {"max", Op::kMax, 2, 0}, {"dp2", Op::kDp2, 2, 1e-6f}, {"dp3", Op::kDp3, 2, 1e-6f}, {"dp4", Op::kDp4, 2, 1e-6f}, {"rcp", Op::kRcp, 1, 1e-6f},
        {"rsq", Op::kRsq, 1, 2e-6f}, {"sqrt", Op::kSqrt, 1, 2e-6f}, {"exp2", Op::kExp2, 1, 1e-6f}, {"log2", Op::kLog2, 1, 1e-6f},
        {"pow", Op::kPow, 2, 1e-5f}, {"sin", Op::kSin, 1, 6e-6f}, {"cos", Op::kCos, 1, 6e-6f}, {"floor", Op::kFloor, 1, 0},
        {"ceil", Op::kCeil, 1, 0}, {"fract", Op::kFract, 1, 1e-6f}, {"trunc", Op::kTrunc, 1, 0}, {"round", Op::kRound, 1, 0},
        {"sign", Op::kSign, 1, 0}, {"div", Op::kDiv, 2, 2e-6f}, {"slt", Op::kSlt, 2, 0}, {"sge", Op::kSge, 2, 0}, {"seq", Op::kSeq, 2, 0},
        {"sne", Op::kSne, 2, 0}, {"sle", Op::kSle, 2, 0}, {"sgt", Op::kSgt, 2, 0}, {"sel", Op::kSel, 3, 0},
    };
    for (const Case& c : cs) {
        Vs v;
        const uint32_t a = v.m.input(sh::Sem::kGeneric, 0), b = v.m.input(sh::Sem::kGeneric, 1), o = v.out(0), o2 = v.out(1);
        const uint32_t t = v.m.temp(2);
        const bool positive = c.op == Op::kLog2 || c.op == Op::kRsq || c.op == Op::kSqrt || c.op == Op::kPow;
        v.m.emit(Op::kMul, D(t), positive ? sh::abs(I(a)) : I(a), sh::msrc(v.m.imm_f(3.0f, positive ? 2.5f : -2.5f, 7.0f, 0.5f)));
        const bool eq = c.op == Op::kSeq || c.op == Op::kSne;
        v.m.emit(eq ? Op::kMul : Op::kMov, D(t + 1), I(b), eq ? sh::msrc(v.m.imm_f(0, 1, 0, 1)) : sh::Src{});
        if (eq) v.m.emit(Op::kMov, D(t, 0x3), R(t + 1, sh::swz(1, 0, 0, 0)));
        const sh::Src s1 = c.srcs > 1 ? R(t + 1, sh::swz(1, 0, 3, 2)) : sh::Src{}, s2 = c.srcs > 2 ? I(a, sh::swz(3, 2, 1, 0)) : sh::Src{};
        v.m.emit(c.op, O(o), R(t), s1, s2);
        // operands from the uniform stream and immediates
        v.m.cbuf(0, 2);
        const sh::Src c0 = sh::csrc(0, 1), im = sh::msrc(v.m.imm_f(1.0f, 0.5f, 3.0f, 0.75f));
        v.m.emit(c.op, O(o2), c0, c.srcs > 1 ? im : sh::Src{}, c.srcs > 2 ? sh::csrc(0, 0) : sh::Src{});
        Env e;
        for (float x : {1.0f, 2.0f, 3.0f, 4.0f, 1.5f, 0.5f, 2.25f, 9.0f}) e.cbuf[0].push_back(u(x));
        VsOpts op;
        op.tol = c.tol;
        v.run((std::string("op ") + c.name).c_str(), e, op);
    }
    // source modifiers and saturate
    Vs v;
    const uint32_t a = v.m.input(sh::Sem::kGeneric, 0), o = v.out(0), t = v.m.temp();
    v.m.emit(Op::kAdd, D(t), sh::neg(I(a)), sh::abs(I(a, sh::swz(1, 2, 3, 0))));
    v.m.emit(Op::kMul, D(t, 0x3), sh::neg(R(t)), sh::neg(sh::abs(I(a))));
    v.m.emit(Op::kAdd, O(o), R(t), sh::neg(I(a, sh::swz(3, 3, 1, 1)))).dst.sat = true;
    v.run("modifiers and saturate");
}

const uint32_t kEdges[] = {0, 1, 2, 3, 7, 0x7fffffffu, 0x80000000u, 0x80000001u, 0xfffffffeu, 0xffffffffu, 0x00ffffffu,
                           0x01000000u, 0x01000001u, 1000000007u, 65535, 65536};
struct Rnd {
    uint32_t s = 12345;
    uint32_t next() {
        s = s * 1103515245u + 12345u;
        const uint32_t x = s >> 8;
        s = s * 1103515245u + 12345u;
        return x << 16 ^ s >> 8;
    }
};

void t_int_ops() {
    const Op ops[] = {Op::kIAdd, Op::kISub, Op::kIMul, Op::kINeg, Op::kIAbs, Op::kIMin, Op::kIMax, Op::kUMin, Op::kUMax, Op::kShl, Op::kIShr, Op::kUShr,
                      Op::kAnd, Op::kOr, Op::kXor, Op::kNot, Op::kILt, Op::kIGe, Op::kIEq, Op::kINe, Op::kULt, Op::kUGe, Op::kI2F, Op::kU2F,
                      Op::kUDiv, Op::kUMod, Op::kIDiv, Op::kIMod};
    Rnd rnd;
    for (Op op : ops)
        for (int batch = 0; batch < 10; ++batch) {
            Vs v;
            const uint32_t a = v.m.input(sh::Sem::kGeneric, 0), o = v.out(0), o2 = v.out(1);
            v.m.emit(op, O(o), I(a), sh::op_info(op).srcs > 1 ? I(a, sh::swz(1, 2, 3, 0)) : sh::Src{});
            v.m.emit(op, O(o2), I(a), sh::op_info(op).srcs > 1 ? sh::msrc(v.m.imm_u(3, 0xfffffff0u, 70000, 31)) : sh::Src{});
            std::vector<uint32_t> x(64);
            for (uint32_t i = 0; i < 64; ++i) x[i] = batch < 4 ? kEdges[(i * 5 + i / 16 * 3 + uint32_t(batch) * 7) % 16] : rnd.next() >> rnd.next() % 32;
            VsOpts opt;
            opt.is_float = op == Op::kU2F, opt.tol = 1.2e-7f; // the conversion rounds twice
            opt.attr = [&](uint32_t, uint32_t w, int l) { return x[w * 16 + uint32_t(l)]; };
            v.run((std::string("int ") + sh::op_info(op).name).c_str(), {}, opt);
        }
    // float to integer, saturating
    const float fs[] = {0, 1.5f, -1.5f, 1e9f, -1e9f, 2147483520.0f, 2147483648.0f, -2147483648.0f, -3e9f, 3e9f, 4294967040.0f, 4294967296.0f, 1e20f, -1e20f, 0.99f, 123456.7f};
    for (Op op : {Op::kF2I, Op::kF2U}) {
        Vs v;
        const uint32_t a = v.m.input(sh::Sem::kGeneric, 0), o = v.out(0);
        v.m.emit(op, O(o), I(a));
        VsOpts opt;
        opt.is_float = false;
        opt.attr = [&](uint32_t, uint32_t w, int l) { return u(fs[(uint32_t(l) + w * 3) % 16]); };
        v.run((std::string("convert ") + sh::op_info(op).name).c_str(), {}, opt);
    }
}

void t_attributes() {
    const PipeFmt fmts[] = {PipeFmt::kNone, PipeFmt::kR32G32B32A32Float, PipeFmt::kR32G32B32Float, PipeFmt::kR32G32Float, PipeFmt::kR32Float, PipeFmt::kR32G32Sint,
                            PipeFmt::kR16G16Float, PipeFmt::kR16G16B16A16Float, PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kR8G8B8A8Snorm,
                            PipeFmt::kR8G8B8A8Uscaled, PipeFmt::kR8G8B8A8Uint, PipeFmt::kR8G8B8A8Sint, PipeFmt::kR16G16Unorm, PipeFmt::kR16G16B16A16Unorm,
                            PipeFmt::kR16G16Snorm, PipeFmt::kR16G16B16A16Sscaled, PipeFmt::kR16G16B16A16Sint, PipeFmt::kR10G10B10A2Unorm};
    for (PipeFmt fmt : fmts) {
        Vs v;
        const uint32_t p = v.m.input(sh::Sem::kGeneric, 0), a = v.m.input(sh::Sem::kGeneric, 3), o = v.out(0), o1 = v.out(1);
        v.m.emit(Op::kMov, O(o), I(a));
        v.m.emit(Op::kMov, O(o1), I(p));
        v.key.attr[3] = fmt;
        VsOpts opt;
        opt.tol = 1e-6f;
        opt.cs_words = 1; // nothing is used
        opt.attr = [&](uint32_t loc, uint32_t w, int l) {
            if (loc == 0 || uint32_t(fmt) == 0 || fmt == PipeFmt::kR32G32B32A32Float) return u(lane_val(l, int(w)));
            uint32_t x = (uint32_t(l) * 0x1f3d5b79u + w * 0x73a1c5e3u) ^ (l == 3 ? 0xffffffffu : 0);
            if (l == 5) x = 0x80808080u;
            if (l == 6) x = 0x80008000u;
            if (fmt == PipeFmt::kR16G16Float || fmt == PipeFmt::kR16G16B16A16Float) x &= 0xbbffbbffu; // finite and normal
            return x;
        };
        v.run(("attribute format " + std::to_string(uint32_t(fmt))).c_str(), {}, opt);
    }
    // more words than one VPM setup covers, and none
    Vs v;
    uint32_t in[8], sum = v.m.temp();
    for (uint8_t i = 0; i < 8; ++i) in[i] = v.m.input(sh::Sem::kGeneric, i);
    v.m.emit(Op::kMov, D(sum), I(in[0]));
    for (int i = 1; i < 8; ++i) v.m.emit(Op::kMad, D(sum), R(sum), sh::msrc(v.m.imm_f(0.5f, 0.5f, 0.5f, 0.5f)), I(in[i]));
    v.m.emit(Op::kMov, O(v.out(0)), R(sum));
    v.m.emit(Op::kAdd, O(v.pos, 0x3), I(in[6]), I(in[2]));
    VsOpts opt;
    opt.cs_words = 8;
    v.run("eight attributes", {}, opt);
    Vs none;
    none.m.emit(Op::kMov, O(none.out(0)), sh::msrc(none.m.imm_f(1, 2, 3, 4)));
    none.run("no attribute");
    Vs bad;
    bad.m.emit(Op::kMov, O(bad.out(0)), I(bad.m.input(sh::Sem::kGeneric, 0)));
    bad.key.attr[0] = PipeFmt::kR9G9B9E5Float;
    VsOpts bo;
    bo.expect_fail = true;
    bad.run("vertex format without a conversion", {}, bo);
}

void t_vertex() {
    Vs v;
    sh::Module& m = v.m;
    m.cbuf(0, 4);
    const uint32_t p = m.input(sh::Sem::kGeneric, 0), c = m.input(sh::Sem::kGeneric, 2, sh::Interp::kSmooth, 0x7);
    const uint32_t oc = v.out(0), ps = m.output(sh::Sem::kPointSize, 0, 0x1), t = m.temp();
    m.emit(Op::kMul, D(t), sh::csrc(0, 0), I(p, sh::swz_rep(0)));
    m.emit(Op::kMad, D(t), sh::csrc(0, 1), I(p, sh::swz_rep(1)), R(t));
    m.emit(Op::kMad, D(t), sh::csrc(0, 2), I(p, sh::swz_rep(2)), R(t));
    m.emit(Op::kAdd, D(t), sh::csrc(0, 3), R(t));
    m.emit(Op::kMov, D(t, 0x8), sh::msrc(m.imm_f(0, 0, 0, 2.5f)));
    m.emit(Op::kMov, O(v.pos), R(t));
    m.emit(Op::kMul, O(oc), I(c, sh::swz(2, 1, 0, 0)), I(p));
    m.emit(Op::kMul, O(ps, 0x1), I(p, sh::swz_rep(3)), sh::msrc(m.imm_f(0.5f, 1, 1, 1)));
    v.slots.push_back({sh::Sem::kGeneric, 5, 0, false}); // not written: 0
    Env e;
    for (uint32_t i = 0; i < 16; ++i) e.cbuf[0].push_back(u(i % 5 == 0 ? 1.0f : 0.125f * float(i)));
    v.run("transform", e);
    v.key.point_size = true, v.key.attr[2] = PipeFmt::kR32G32Float;
    v.run("transform with point size", e);
    v.key.clip_half_z = true;
    v.run("transform with a depth range from 0", e);
}

void t_vertex_loops() {
    // an endless loop for elements without a vertex, whose attribute adds 0
    Vs v;
    sh::Module& m = v.m;
    const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = v.out(0), t = m.temp(), c = m.temp();
    m.emit(Op::kMov, D(t), sh::msrc(m.imm_f(0, 0, 0, 0)));
    m.emit(Op::kLoop);
    m.emit(Op::kSge, D(c, 1), C(t, 0), sh::msrc(m.imm_f(6, 6, 6, 6)));
    m.emit(Op::kIf, {}, C(c, 0));
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    m.emit(Op::kAdd, D(t, 1), R(t), I(a));
    m.emit(Op::kAdd, D(t, 2), R(t), sh::msrc(m.imm_f(1, 1, 1, 1)));
    m.emit(Op::kEndLoop);
    m.emit(Op::kMov, O(o), R(t));
    VsOpts opt;
    opt.attr = [](uint32_t, uint32_t, int l) { return u(0.5f + 0.25f * float(l)); };
    v.run("loop over all vertices", {}, opt);
    opt.valid = 0x07ff, opt.garbage = 0;
    v.run("loop with elements without a vertex", {}, opt);
    // the same in a fragment shader, where the uncovered columns add 0
    sh::Module n;
    n.stage = sh::Stage::kFragment;
    const uint32_t fc = n.input(sh::Sem::kFragCoord, 0), g = n.input(sh::Sem::kGeneric, 0), fo = n.output(sh::Sem::kColor, 0), ft = n.temp(), fcn = n.temp();
    n.emit(Op::kMov, D(ft), sh::msrc(n.imm_f(0, 0, 0, 0)));
    n.emit(Op::kSne, D(fcn, 2), I(fc, sh::swz_rep(0)), sh::msrc(n.imm_f(33.5f, 33.5f, 33.5f, 33.5f)));
    n.emit(Op::kLoop);
    n.emit(Op::kSge, D(fcn, 1), C(ft, 0), sh::msrc(n.imm_f(3, 3, 3, 3)));
    n.emit(Op::kIf, {}, C(fcn, 0));
    n.emit(Op::kBreak);
    n.emit(Op::kEndIf);
    n.emit(Op::kSel, D(fcn, 4), C(fcn, 1), sh::msrc(n.imm_f(1, 1, 1, 1)), sh::msrc(n.imm_f(0, 0, 0, 0)));
    n.emit(Op::kAdd, D(ft, 1), R(ft), C(fcn, 2));
    n.emit(Op::kEndLoop);
    n.emit(Op::kMad, O(fo), C(ft, 0), sh::msrc(n.imm_f(0.2f, 0.1f, 0.3f, 0.25f)), I(g));
    FsOpts fopt;
    fopt.ms = 0xfff5;
    run_fs("loop with uncovered pixels", n, color_key(), {}, fopt);
}

void t_relative() {
    Vs v;
    sh::Module& m = v.m;
    m.cbuf(0, 4), m.cbuf(3, 8);
    const uint32_t a = m.input(sh::Sem::kGeneric, 0), ix = m.temp(), o = v.out(0), o1 = v.out(1), o2 = v.out(2);
    m.emit(Op::kMul, D(ix, 1), I(a), sh::msrc(m.imm_f(6, 6, 6, 6)));
    m.emit(Op::kF2I, D(ix, 1), R(ix));
    sh::Src rel = sh::csrc(3, 1);
    rel.rel = ix, rel.rel_comp = 0;
    m.emit(Op::kMov, O(o), rel);
    m.emit(Op::kDp4, O(o1), rel, I(a));
    m.emit(Op::kMad, O(o2, 0x6), sh::swizzled(rel, sh::swz(3, 2, 0, 0)), rel, sh::csrc(0, 1));
    // arrays of temps
    const uint32_t arr = m.temp(4), t = m.temp(), o3 = v.out(3);
    m.array(arr, 4);
    for (uint32_t i = 0; i < 4; ++i) m.emit(Op::kMul, D(arr + i), I(a), sh::msrc(m.imm_f(float(i), 1.0f + float(i), -1, 2)));
    m.emit(Op::kMul, D(ix, 1), sh::abs(I(a)), sh::msrc(m.imm_f(3, 3, 3, 3)));
    m.emit(Op::kF2I, D(ix, 1), R(ix));
    sh::Dst d = D(arr, 0x2);
    d.rel = ix, d.rel_comp = 0;
    m.emit(Op::kMov, d, sh::msrc(m.imm_f(9, 9, 9, 9)));
    m.emit(Op::kIf, {}, C(ix, 0));
    d.mask = 0x4;
    m.emit(Op::kMov, d, sh::msrc(m.imm_f(5, 5, 5, 5)));
    m.emit(Op::kEndIf);
    sh::Src s = R(arr + 1);
    s.rel = ix, s.rel_comp = 0;
    m.emit(Op::kMov, D(t), s);
    m.emit(Op::kAdd, O(o3), R(t), R(arr + 2));
    Env e;
    for (uint32_t i = 0; i < 16; ++i) e.cbuf[0].push_back(u(0.5f + float(i)));
    for (uint32_t i = 0; i < 32; ++i) e.cbuf[3].push_back(u(-3.0f + 0.25f * float(i)));
    v.run("relative constants and temps", e);
}

// ---- control flow, in both stages

void flow_body(sh::Module& m, uint32_t a, uint32_t o) {
    const uint32_t t = m.temp(), c = m.temp(), n = m.temp(), i = m.temp(), j = m.temp();
    m.emit(Op::kMov, D(t), sh::msrc(m.imm_f(0.1f, 0.2f, 0.3f, 0.4f)));
    m.emit(Op::kSlt, D(c), I(a), sh::msrc(m.imm_f(0, 0, 0.5f, 0)));
    m.emit(Op::kIf, {}, C(c, 0));
    m.emit(Op::kAdd, D(t, 0x1), R(t), I(a));
    m.emit(Op::kIf, {}, C(c, 1));
    m.emit(Op::kMul, D(t, 0x2), R(t), I(a, sh::swz_rep(1)));
    m.emit(Op::kElse);
    m.emit(Op::kMov, D(t, 0x4), sh::neg(I(a, sh::swz_rep(2))));
    m.emit(Op::kEndIf);
    m.emit(Op::kElse);
    m.emit(Op::kMov, D(t, 0x8), I(a, sh::swz_rep(3)));
    m.emit(Op::kEndIf);
    // lane dependent trip count with break and continue, and a nested loop
    m.emit(Op::kMul, D(n, 0x1), sh::abs(I(a)), sh::msrc(m.imm_f(4, 4, 4, 4)));
    m.emit(Op::kF2I, D(n, 0x1), R(n));
    m.emit(Op::kMov, D(i, 0x1), sh::msrc(m.imm_u(0, 0, 0, 0)));
    m.emit(Op::kLoop);
    m.emit(Op::kIGe, D(c, 0x1), C(i, 0), C(n, 0));
    m.emit(Op::kIf, {}, C(c, 0));
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    m.emit(Op::kIAdd, D(i, 0x1), C(i, 0), sh::msrc(m.imm_u(1, 1, 1, 1)));
    m.emit(Op::kAnd, D(c, 0x2), C(i, 0), sh::msrc(m.imm_u(1, 1, 1, 1)));
    m.emit(Op::kIf, {}, C(c, 1));
    m.emit(Op::kCont);
    m.emit(Op::kEndIf);
    m.emit(Op::kMov, D(j, 0x1), sh::msrc(m.imm_u(0, 0, 0, 0)));
    m.emit(Op::kLoop);
    m.emit(Op::kIGe, D(c, 0x4), C(j, 0), C(i, 0));
    m.emit(Op::kIf, {}, C(c, 2));
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    m.emit(Op::kAdd, D(t, 0x8), R(t), sh::msrc(m.imm_f(0.0625f, 0.0625f, 0.0625f, 0.0625f)));
    m.emit(Op::kSgt, D(c, 0x8), R(t), sh::msrc(m.imm_f(0.9f, 0.9f, 0.9f, 0.9f)));
    m.emit(Op::kIf, {}, C(c, 3));
    m.emit(Op::kMov, O(o), sh::msrc(m.imm_f(0.7f, 0.7f, 0.7f, 0.7f)));
    m.emit(Op::kRet);
    m.emit(Op::kEndIf);
    m.emit(Op::kIAdd, D(j, 0x1), C(j, 0), sh::msrc(m.imm_u(1, 1, 1, 1)));
    m.emit(Op::kEndLoop);
    m.emit(Op::kEndLoop);
    m.emit(Op::kMov, O(o), R(t));
}
void t_if_else() {
    Vs v;
    sh::Module& m = v.m;
    const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = v.out(0), t = m.temp(), c = m.temp();
    m.emit(Op::kSlt, D(c), I(a), sh::msrc(m.imm_f(0, 2.5f, 0, 0)));
    m.emit(Op::kMov, D(t), I(a));
    m.emit(Op::kIf, {}, C(c, 0));
    m.emit(Op::kMov, D(t, 1), sh::msrc(m.imm_f(3, 3, 3, 3)));
    m.emit(Op::kElse);
    m.emit(Op::kMov, D(t, 1), sh::msrc(m.imm_f(4, 4, 4, 4)));
    m.emit(Op::kIf, {}, C(c, 1));
    m.emit(Op::kMov, D(t, 2), sh::msrc(m.imm_f(5, 5, 5, 5)));
    m.emit(Op::kElse);
    m.emit(Op::kMov, D(t, 4), sh::msrc(m.imm_f(6, 6, 6, 6)));
    m.emit(Op::kEndIf);
    m.emit(Op::kAdd, D(t, 2), R(t), R(t));
    m.emit(Op::kEndIf);
    m.emit(Op::kAdd, D(t, 0xc), R(t), sh::msrc(m.imm_f(7, 7, 7, 7)));
    m.emit(Op::kMov, O(o), R(t));
    v.run("if and else");
}
void t_flow() {
    t_if_else();
    Vs v;
    flow_body(v.m, v.m.input(sh::Sem::kGeneric, 0), v.out(0));
    v.run("vertex control flow");
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    flow_body(m, m.input(sh::Sem::kGeneric, 0), m.output(sh::Sem::kColor, 0));
    run_fs("fragment control flow", m, color_key(), {});
    FsOpts o;
    o.ms = 0x3fbd;
    run_fs("fragment control flow, partly covered", m, color_key(), {}, o);
}

// ---- fragment shaders, results as bytes

void t_varyings() {
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    const uint32_t a = m.input(sh::Sem::kGeneric, 0), b = m.input(sh::Sem::kGeneric, 1, sh::Interp::kFlat, 0x3), c = m.input(sh::Sem::kColor, 0);
    const uint32_t o = m.output(sh::Sem::kColor, 0), t = m.temp();
    m.emit(Op::kMul, D(t), I(a), I(b, sh::swz(0, 1, 1, 0)));
    m.emit(Op::kMad, O(o), I(c), sh::msrc(m.imm_f(0.5f, 0.25f, 0.5f, 0.75f)), R(t));
    run_fs("varyings", m, color_key(), {});
    FsKey k = color_key();
    k.red_byte = 2, k.two_side = true;
    FsOpts op;
    op.back = 0x5a5a;
    run_fs("two sided bgra", m, k, {}, op);
    k.flat_colors = true, k.is_lines = true;
    run_fs("flat colours on lines", m, k, {}, op);
    sh::Module d;
    d.stage = sh::Stage::kFragment;
    const uint32_t in = d.input(sh::Sem::kGeneric, 0);
    d.input(sh::Sem::kGeneric, 1); // interpolated, not used
    d.emit(Op::kMov, O(d.output(sh::Sem::kColor, 0)), I(in));
    run_fs("unused varying", d, color_key(), {});
    FsKey none;
    run_fs("no colour target", d, none, {});
    none.zs = true;
    run_fs("depth only", d, none, {});
}

void t_builtins() {
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    const uint32_t fc = m.input(sh::Sem::kFragCoord, 0), ff = m.input(sh::Sem::kFrontFace, 0, sh::Interp::kSmooth, 0x1);
    const uint32_t pc = m.input(sh::Sem::kPointCoord, 0, sh::Interp::kSmooth, 0x3), v = m.input(sh::Sem::kGeneric, 0);
    const uint32_t o = m.output(sh::Sem::kColor, 0), z = m.output(sh::Sem::kDepth, 0, 0x1), t = m.temp();
    m.emit(Op::kMul, D(t), I(fc), sh::msrc(m.imm_f(1.0f / 64, 1.0f / 64, 1, 0.5f)));
    m.emit(Op::kMad, D(t, 0x3), I(pc), sh::msrc(m.imm_f(0.25f, 0.25f, 0, 0)), R(t));
    m.emit(Op::kSel, D(t, 0x4), I(ff, sh::swz_rep(0)), R(t), sh::msrc(m.imm_f(0, 0, 0.125f, 0)));
    m.emit(Op::kMov, O(o), R(t));
    m.emit(Op::kMad, O(z, 0x1), I(fc, sh::swz_rep(2)), sh::msrc(m.imm_f(0.5f, 0, 0, 0)), I(v));
    FsKey k = color_key();
    k.is_points = k.point_coord_upper_left = k.zs = true;
    Env e;
    e.fy_scale = -1.0f, e.fy_off = 40.0f;
    FsOpts op;
    op.back = 0x0ff0;
    run_fs("fragcoord face pointcoord depth", m, k, e, op);
    k.point_coord_upper_left = false;
    run_fs("point coordinates from below", m, k, {}, op);
    for (Op dop : {Op::kDdx, Op::kDdy}) {
        sh::Module d;
        d.stage = sh::Stage::kFragment;
        const uint32_t a = d.input(sh::Sem::kGeneric, 0), oc = d.output(sh::Sem::kColor, 0), r = d.temp();
        d.emit(dop, D(r), I(a));
        d.emit(Op::kMad, O(oc), sh::abs(R(r)), sh::msrc(d.imm_f(0.5f, 0.5f, 0.5f, 0.5f)), sh::msrc(d.imm_f(0.1f, 0.1f, 0.1f, 0.1f)));
        run_fs(dop == Op::kDdx ? "ddx" : "ddy", d, color_key(), {});
        sh::Module n;
        n.stage = sh::Stage::kFragment;
        const uint32_t a2 = n.input(sh::Sem::kGeneric, 0), oc2 = n.output(sh::Sem::kColor, 0);
        n.emit(dop, O(oc2), I(a2));
        Env fe;
        fe.fy_scale = -1.0f;
        FsOpts fo;
        fo.scale = dop == Op::kDdy ? -1.0f : 1.0f; // the interpreter derives along the rows
        run_fs("derivative in a flipped window", n, color_key(), fe, fo);
    }
}

void t_discard() {
    for (int inside = 0; inside < 3; ++inside) {
        sh::Module m;
        m.stage = sh::Stage::kFragment;
        const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = m.output(sh::Sem::kColor, 0), c = m.temp(), n = m.temp();
        m.emit(Op::kSlt, D(c), I(a), sh::msrc(m.imm_f(0, 0.25f, 0.5f, 0)));
        if (inside == 0) {
            m.emit(Op::kKill, {}, C(c, 0));
        } else if (inside == 1) {
            m.emit(Op::kIf, {}, C(c, 1));
            m.emit(Op::kKill, {}, C(c, 0));
            m.emit(Op::kElse);
            m.emit(Op::kIf, {}, C(c, 2));
            m.emit(Op::kKill);
            m.emit(Op::kEndIf);
            m.emit(Op::kEndIf);
        } else { // the only way out of the loop for some lanes
            m.emit(Op::kMov, D(n), sh::msrc(m.imm_f(0, 0, 0, 0)));
            m.emit(Op::kLoop);
            m.emit(Op::kKill, {}, C(c, 0));
            m.emit(Op::kAdd, D(n, 1), R(n), sh::msrc(m.imm_f(1, 1, 1, 1)));
            m.emit(Op::kSge, D(c, 2), C(n, 0), sh::msrc(m.imm_f(3, 3, 3, 3)));
            m.emit(Op::kIf, {}, C(c, 1));
            m.emit(Op::kBreak);
            m.emit(Op::kEndIf);
            m.emit(Op::kEndLoop);
        }
        m.emit(Op::kMov, O(o), I(a));
        FsKey k = color_key();
        FsOpts op;
        op.ms = 0xfff7;
        run_fs(("discard " + std::to_string(inside)).c_str(), m, k, {}, op);
        k.zs = true, k.stencil = 2, k.stencil_masks = true;
        op.zfail = 0x0c30;
        run_fs(("discard with depth and stencil " + std::to_string(inside)).c_str(), m, k, {}, op);
    }
}

void t_stipple() {
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = m.output(sh::Sem::kColor, 0);
    m.emit(Op::kMov, O(o), I(a));
    FsKey k = color_key();
    k.poly_stipple = true;
    Env e;
    for (uint32_t i = 0; i < 32; ++i) e.cbuf[kStippleBuf].push_back(0x9e3779b9u * (i + 1));
    run_fs("polygon stipple", m, k, e);
    e.fy_scale = -1.0f, e.fy_off = 45.0f;
    run_fs("polygon stipple from below", m, k, e);
}

void t_clip() {
    for (const uint8_t mask : {0x01, 0x24, 0xff}) {
        sh::Module m;
        m.stage = sh::Stage::kFragment;
        const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = m.output(sh::Sem::kColor, 0);
        m.emit(Op::kMov, O(o), I(a));
        FsKey k = color_key();
        k.clip_mask = mask;
        run_fs(("clip planes " + std::to_string(mask)).c_str(), m, k, {});
        k.zs = true;
        run_fs(("clip planes with depth " + std::to_string(mask)).c_str(), m, k, {});
    }
}

void t_tex() {
    using T = sh::TexTarget;
    struct Case { const char* name; Op op; T target; };
    const Case cs[] = {{"tex 2d", Op::kTex, T::k2D}, {"txb 2d", Op::kTxb, T::k2D}, {"txl 2d", Op::kTxl, T::k2D}, {"txp 2d", Op::kTxp, T::k2D},
                       {"tex 1d", Op::kTex, T::k1D}, {"tex cube", Op::kTex, T::kCube}, {"txl cube", Op::kTxl, T::kCube}, {"txb cube", Op::kTxb, T::kCube},
                       {"tex rect", Op::kTex, T::kRect}, {"shadow 2d", Op::kTex, T::kShadow2D}, {"shadow 2d proj", Op::kTxp, T::kShadow2D},
                       {"shadow 1d", Op::kTex, T::kShadow1D}, {"shadow rect", Op::kTex, T::kShadowRect}, {"shadow cube", Op::kTex, T::kShadowCube}};
    for (const Case& c : cs)
        for (int var = 0; var < 8; ++var) {
            sh::Module m;
            m.stage = sh::Stage::kFragment;
            m.sampler(2, c.target);
            const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = m.output(sh::Sem::kColor, 0), t = m.temp(), crd = m.temp();
            m.emit(Op::kMov, D(crd), I(a));
            if (c.target == T::kRect || c.target == T::kShadowRect) m.emit(Op::kMul, D(crd, 3), I(a), sh::msrc(m.imm_f(16, 8, 1, 1)));
            if (c.op == Op::kTxp) m.emit(Op::kAdd, D(crd, 0x8), sh::abs(I(a)), sh::msrc(m.imm_f(1, 1, 1, 1)));
            sh::Inst& in = m.emit(c.op, D(t), R(crd), c.op == Op::kTxb || c.op == Op::kTxl ? I(a, sh::swz_rep(3)) : sh::Src{});
            in.unit = 2, in.target = c.target;
            m.emit(Op::kMov, O(o), R(t));
            FsKey k = color_key();
            TexKey& tk = k.tex[2];
            tk.depth = c.target >= T::kShadow1D;
            const bool cube = is_cube(c.target);
            if (var == 1) tk.swizzle[0] = 2, tk.swizzle[2] = 0, tk.swizzle[3] = 5, tk.lod_bias = true;
            if (var == 2) tk.border = tk.clamp_s = !cube, tk.swizzle[1] = 4;
            if (var == 3) tk.border = tk.clamp_t = !cube, tk.lod_bias = true;
            if (var == 4) tk.lod = TexKey::kFixed, tk.lod_bias = true, tk.mirror_s = !cube;
            if (var == 5) tk.srgb = true, tk.mirror_t = !cube, tk.swizzle[0] = 2, tk.swizzle[2] = 0;
            if (var == 6 || var == 7) tk.lod = TexKey::kShader, tk.lod_bias = var == 7;
            const uint8_t funcs[] = {1, 3, 4, 6, 1, 3, 4, 6};
            if (tk.depth) tk.compare = funcs[var];
            FsOpts op;
            op.threaded = 1, op.tol = 2;
            run_fs((std::string(c.name) + " variant " + std::to_string(var)).c_str(), m, k, {}, op);
        }
    for (uint8_t func = 0; func < 8; ++func) {
        sh::Module m;
        m.stage = sh::Stage::kFragment;
        m.sampler(0, T::kShadow2D);
        const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = m.output(sh::Sem::kColor, 0);
        m.emit(Op::kTex, O(o), I(a)).target = T::kShadow2D;
        FsKey k = color_key();
        k.tex[0].depth = true, k.tex[0].compare = func;
        run_fs(("compare " + std::to_string(func)).c_str(), m, k, {});
    }
    // dependent lookups, lookups in control flow, relative constants
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    m.sampler(0, T::k2D), m.sampler(1, T::k2D);
    const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = m.output(sh::Sem::kColor, 0), t = m.temp(), w = m.temp();
    m.emit(Op::kTex, D(t), I(a));
    m.emit(Op::kTex, D(w), R(t, sh::swz(2, 1, 0, 0))).unit = 1;
    m.emit(Op::kMad, O(o), R(w), R(t), sh::msrc(m.imm_f(0.1f, 0.2f, 0.3f, 0.4f)));
    FsOpts op;
    op.threaded = 1, op.tol = 2;
    run_fs("dependent lookups", m, color_key(), {}, op);
    sh::Module n;
    n.stage = sh::Stage::kFragment;
    n.sampler(1, T::k2D), n.cbuf(2, 6);
    const uint32_t na = n.input(sh::Sem::kGeneric, 0), no = n.output(sh::Sem::kColor, 0), nt = n.temp(), nc = n.temp();
    n.emit(Op::kMov, D(nt), I(na));
    n.emit(Op::kSlt, D(nc), I(na), sh::msrc(n.imm_f(0.3f, 0, 0, 0)));
    n.emit(Op::kIf, {}, C(nc, 0));
    n.emit(Op::kTex, D(nt, 0x7), I(na)).unit = 1;
    n.emit(Op::kEndIf);
    n.emit(Op::kMov, O(no), R(nt));
    op.threaded = 0;
    run_fs("lookup in control flow", n, color_key(), {}, op);
    sh::Module r;
    r.stage = sh::Stage::kFragment;
    r.cbuf(2, 6);
    const uint32_t ra = r.input(sh::Sem::kGeneric, 0), ro = r.output(sh::Sem::kColor, 0), ix = r.temp();
    r.emit(Op::kMul, D(ix, 1), I(ra), sh::msrc(r.imm_f(3, 3, 3, 3)));
    r.emit(Op::kF2I, D(ix, 1), R(ix));
    sh::Src rel = sh::csrc(2, 1);
    rel.rel = ix;
    r.emit(Op::kMov, O(ro), rel);
    Env e;
    for (uint32_t i = 0; i < 24; ++i) e.cbuf[2].push_back(u(float(i) / 24.0f));
    op.threaded = 1;
    run_fs("relative constants in a fragment shader", r, color_key(), e, op);
}

void t_blend() {
    using B = abi::PipeBlendFactor;
    using E = abi::PipeBlendEq;
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = m.output(sh::Sem::kColor, 0);
    m.emit(Op::kMad, O(o), I(a), sh::msrc(m.imm_f(0.25f, 0.3f, 0.2f, 0.25f)), sh::msrc(m.imm_f(0.4f, 0.5f, 0.6f, 0.5f)));
    FsOpts op;
    op.tol = 2;
    for (uint32_t s = 0; s <= uint32_t(B::kSrcAlphaSaturate); ++s)
        for (uint32_t d = 0; d <= uint32_t(B::kSrcAlphaSaturate); ++d) {
            FsKey k = color_key();
            k.blend.enable = true;
            k.blend.src_rgb = B(s), k.blend.dst_rgb = B(d), k.blend.src_a = B((s * 7 + d) % 15), k.blend.dst_a = B((d * 4 + s) % 15);
            if (s & 1) k.blend.src_a = B(s), k.blend.dst_a = B(d);
            k.blend.eq_rgb = E((s + d) % 5), k.blend.eq_a = E((s + 2 * d) % 5);
            k.red_byte = (s ^ d) & 2, k.dst_alpha = (s + d) % 4 != 0;
            k.blend.color_mask = d % 3 ? 0xf : uint8_t(s | 1);
            run_fs(("blend " + std::to_string(s) + " " + std::to_string(d)).c_str(), m, k, {}, op);
        }
    for (B sa : {B::kOne, B::kSrcAlphaSaturate, B::kSrcAlpha}) {
        FsKey k = color_key();
        k.dst_alpha = k.blend.enable = true;
        k.blend.src_rgb = B::kSrcAlphaSaturate, k.blend.src_a = sa, k.blend.dst_rgb = k.blend.dst_a = B::kZero;
        k.blend.eq_rgb = k.blend.eq_a = E::kAdd;
        run_fs("blend saturate", m, k, {}, op);
    }
    for (uint32_t l = 0; l < 16; ++l) {
        FsKey k = color_key();
        k.blend.logic = true, k.blend.logic_op = abi::PipeLogicOp(l), k.red_byte = l & 2;
        if (l & 1) k.blend.color_mask = 0x5;
        FsOpts exact;
        exact.tol = 1;
        // one step of the source flips many bits: the source is made of exact bytes
        sh::Module x;
        x.stage = sh::Stage::kFragment;
        x.emit(Op::kMov, O(x.output(sh::Sem::kColor, 0)), sh::msrc(x.imm_f(204.0f / 255, 170.0f / 255, 15.0f / 255, 240.0f / 255)));
        exact.tol = 0;
        run_fs(("logic op " + std::to_string(l)).c_str(), x, k, {}, exact);
    }
    for (uint8_t mask = 0; mask < 16; ++mask) {
        FsKey k = color_key();
        k.blend.color_mask = mask, k.dst_alpha = mask & 1;
        run_fs(("colour mask " + std::to_string(mask)).c_str(), m, k, {});
    }
}

void t_pressure() {
    // more live values than half of the registers hold
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    m.sampler(0, sh::TexTarget::k2D);
    const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = m.output(sh::Sem::kColor, 0), n = 11, t = m.temp(n), acc = m.temp();
    for (uint32_t i = 0; i < n; ++i)
        m.emit(Op::kMul, D(t + i), I(a, sh::swz(i % 4, (i + 1) % 4, (i + 2) % 4, (i + 3) % 4)), sh::msrc(m.imm_f(float(i) * 0.1f, 0.3f, -0.1f, 0.25f)));
    m.emit(Op::kTex, D(acc), I(a));
    for (uint32_t i = 0; i < n; ++i) m.emit(Op::kMad, D(acc), R(acc), R(t + i, sh::swz(3, 2, 1, 0)), R(t + (i * 5) % n));
    m.emit(Op::kMov, O(o), R(acc));
    FsOpts op;
    op.threaded = 0, op.tol = 2;
    run_fs("register pressure", m, color_key(), {}, op);
}

void t_unsupported() {
    FsOpts op;
    op.expect_fail = true;
    for (Op x : {Op::kTxd, Op::kTxf, Op::kLodq}) {
        sh::Module m;
        m.stage = sh::Stage::kFragment;
        m.sampler(0, sh::TexTarget::k2D);
        const uint32_t a = m.input(sh::Sem::kGeneric, 0), o = m.output(sh::Sem::kColor, 0), t = m.temp();
        m.emit(Op::kF2I, D(t), I(a));
        m.emit(x, O(o), x == Op::kTxf ? R(t) : I(a), x == Op::kLodq ? sh::Src{} : x == Op::kTxf ? R(t) : I(a), x == Op::kTxd ? I(a) : sh::Src{});
        run_fs(sh::op_info(x).name, m, color_key(), {}, op);
    }
    Vs v;
    v.m.sampler(0, sh::TexTarget::k2D);
    v.m.emit(Op::kTxl, O(v.out(0)), I(v.m.input(sh::Sem::kGeneric, 0)), I(0));
    VsOpts vo;
    vo.expect_fail = true;
    v.run("vertex texture", {}, vo);
}

} // namespace

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i)
        if (std::string(argv[i]) == "-v") verbose = true;
    t_float_ops();
    t_int_ops();
    t_attributes();
    t_vertex();
    t_vertex_loops();
    t_relative();
    t_flow();
    t_varyings();
    t_builtins();
    t_discard();
    t_clip();
    t_stipple();
    t_tex();
    t_blend();
    t_pressure();
    t_unsupported();
    std::printf("%s: %d checks, %d failures\n", failures ? "FAIL" : "PASS", checks, failures);
    return failures ? 1 : 0;
}
