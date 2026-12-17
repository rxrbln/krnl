// Host test of PipeLevel::kFixed: the server with a mock card whose draw hook rasterizes in software
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mock_kernel.h"
#include "soft_card.h"
#include "core/shader/fmath.h"
#include <cmath>
#include <cstdarg>

namespace P = gpu::pipe;
namespace G = gpu::shader::glsl;
using abi::GpuCmdOp;
using abi::kPipeNone;
using abi::PipeFmt;
using abi::PipePrim;
using soft::build;
using soft::fragment_glsl;
using soft::mat;
using soft::num;
using soft::Prog;
using soft::vec;

static uint64_t g_seed = 1;
static uint32_t rnd(uint32_t n) {
    g_seed = g_seed * 6364136223846793005ull + 1442695040888963407ull;
    return n ? static_cast<uint32_t>(g_seed >> 33) % n : 0;
}
static bool one_in(uint32_t n) { return !rnd(n); }
static float frnd(float a, float b) { return a + (b - a) * static_cast<float>(rnd(1u << 20)) / float{1u << 20}; }

static int g_pass, g_fail;
static bool check(bool ok, const char* fmt, ...) {
    if (ok) return ++g_pass, true;
    if (++g_fail <= 40) {
        va_list ap;
        va_start(ap, fmt);
        printf("FAIL "), vprintf(fmt, ap), printf("\n");
        va_end(ap);
    }
    return false;
}

// --- the card ---

constexpr size_t kVram = 48u << 20;
static std::vector<uint32_t> g_vram(kVram / 4);
static fb::FbDev g_card;
static bool g_record, g_raster = true, g_line_batches = false; // draws under test make no points
static std::vector<float> g_verts; // batches of recorded draws
static uint32_t g_stride, g_batches, g_max_batch;

static bool card_batch(const P::State& st, const fb::tnl::Batch& b) {
    ++g_batches, g_max_batch = std::max(g_max_batch, b.verts);
    const uint32_t used = fb::tnl::tex_units(st);
    check(b.verts && b.verts % 3 == 0 && b.stride == 6 + 4 * b.units && b.units == (used ? 32u - __builtin_clz(used) : 0u), "batch shape %u %u %u", b.verts, b.stride, b.units);
    for (uint32_t i = 0; i < b.verts; ++i) {
        const fb::tnl::Vertex& v = b.vertex(i);
        const P::Surface& to = st.color[0];
        const float g = (b.fill ? fb::tnl::kGuard : g_line_batches ? fb::tnl::kLineReach : fb::tnl::kPointReach) + 0.01f;
        if (!(v.x >= -g && v.y >= -g && v.x <= static_cast<float>(to.width) + g && v.y <= static_cast<float>(to.height) + g))
            return check(false, "vertex %g %g outside of the range of its kind", v.x, v.y);
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !(v.z >= 0 && v.z <= 1) || !(v.rhw > 0)) return check(false, "vertex %g %g %g %g", v.x, v.y, v.z, v.rhw);
        for (uint32_t u = 0; u < b.units; ++u)
            for (int k = 0; k < 4; ++k)
                if (!std::isfinite(b.tex(i, u)[k])) return check(false, "coordinate %g", b.tex(i, u)[k]);
    }
    if (g_record) g_stride = b.stride, g_verts.insert(g_verts.end(), b.data, b.data + size_t{b.verts} * b.stride);
    return g_raster;
}

// The vertex processing of GL 2.1, sections 2.11 to 2.14
static std::string vertex_glsl(const P::Fixed& f, const P::Raster& rs, uint32_t units) {
    std::string s = "#version 130\nin vec4 a_pos; in vec3 a_nrm; in vec4 a_col; in vec3 a_sec; in float a_fog; in vec4 a_tc0; in vec4 a_tc1;\n"
                    "void main() {\n mat4 mv = " + mat(f.modelview) + ";\n vec4 e = mv * a_pos;\n gl_Position = " + mat(f.projection) + " * e;\n";
    for (uint32_t i = 0; i < 8; ++i) s += " gl_ClipDistance[" + std::to_string(i) + "] = " +
                                          (rs.clip_mask >> i & 1 ? "dot(e, " + vec(f.clip[i], 4) + ")" : "1.0") + ";\n";
    s += " mat3 im = transpose(inverse3(mat3(mv)));\n vec3 n = im * a_nrm;\n";
    if (f.light_flags & abi::kPipeLtRescaleNormal) s += " n /= length(vec3(im[0].z, im[1].z, im[2].z));\n";
    if (f.light_flags & abi::kPipeLtNormalize) s += " n = normalize(n);\n";
    if (!(f.light_flags & abi::kPipeLtEnable)) {
        s += " gl_FrontColor = gl_BackColor = clamp(a_col, 0.0, 1.0);\n gl_FrontSecondaryColor = gl_BackSecondaryColor = vec4(clamp(a_sec, 0.0, 1.0), 0.0);\n";
    } else {
        s += " vec3 p = e.xyz / e.w;\n";
        for (int face = 0; face < 2; ++face) {
            const abi::PipeMaterial& m = f.mat[face];
            const uint32_t tr = f.track >> (4 * face);
            auto pick = [&](uint32_t bit, const float* v) { return tr & bit ? std::string("a_col") : vec(v, 4); };
            s += std::string(" { vec3 N = ") + (face ? "-n" : "n") + ";\n vec4 ma = " + pick(1, m.ambient) + ", md = " + pick(2, m.diffuse) +
                 ", ms = " + pick(4, m.specular) + ", me = " + pick(8, m.emission) + ";\n vec3 c = me.rgb + ma.rgb * " + vec(f.ambient, 3) +
                 ", sp = vec3(0.0);\n";
            for (uint32_t i = 0; i < 8; ++i) {
                if (!(f.lights >> i & 1)) continue;
                const abi::PipeLight& l = f.light[i];
                s += " { float k = 1.0;\n";
                if (l.position[3] != 0) {
                    s += " vec3 L = " + vec(l.position, 3) + " / " + num(l.position[3]) + " - p; float d = length(L); L /= d;\n";
                    s += " k = 1.0 / (" + num(l.attenuation[0]) + " + " + num(l.attenuation[1]) + " * d + " + num(l.attenuation[2]) + " * d * d);\n";
                } else {
                    s += " vec3 L = normalize(" + vec(l.position, 3) + ");\n";
                }
                if (l.spot_cos != -1)
                    s += " float sd = dot(-L, normalize(" + vec(l.spot_dir, 3) + ")); k *= sd >= " + num(l.spot_cos) + " ? " +
                         (l.spot_exponent != 0 ? "pow(max(sd, 0.0), " + num(l.spot_exponent) + ")" : "1.0") + " : 0.0;\n";
                s += f.light_flags & abi::kPipeLtLocalViewer ? " vec3 H = normalize(L + normalize(-p));\n" : " vec3 H = normalize(L + vec3(0.0, 0.0, 1.0));\n";
                s += " float nl = max(dot(N, L), 0.0), nh = max(dot(N, H), 0.0);\n c += k * (ma.rgb * " + vec(l.ambient, 3) + " + nl * md.rgb * " +
                     vec(l.diffuse, 3) + ");\n if (nl > 0.0) sp += k * " + (m.shininess > 0 ? "pow(nh, " + num(m.shininess) + ")" : "(nh > 0.0 ? 1.0 : 0.0)") +
                     " * ms.rgb * " + vec(l.specular, 3) + "; }\n";
            }
            const bool sep = f.light_flags & abi::kPipeLtSepSpecular;
            const std::string side = face ? "gl_Back" : "gl_Front";
            s += " " + side + "Color = clamp(vec4(c" + (sep ? "" : " + sp") + ", md.a), 0.0, 1.0);\n " + side + "SecondaryColor = vec4(" +
                 (sep ? "clamp(sp, 0.0, 1.0)" : "vec3(0.0)") + ", 0.0); }\n";
        }
    }
    for (uint32_t u = 0; u < 2; ++u) {
        if (!(units >> u & 1)) continue;
        const P::FixedUnit& t = f.unit[u];
        s += " { vec4 t = a_tc" + std::to_string(u) + "; vec3 r = reflect(normalize(e.xyz), n);\n float m = 2.0 * sqrt(r.x * r.x + r.y * r.y + (r.z + 1.0) * (r.z + 1.0));\n";
        for (int c = 0; c < 4; ++c) {
            const std::string k(1, "xyzw"[c]);
            std::string v;
            switch (t.gen[c]) {
            case abi::PipeTexGen::kObjectLinear: v = "dot(a_pos, " + vec(t.plane[c], 4) + ")"; break;
            case abi::PipeTexGen::kEyeLinear: v = "dot(e, " + vec(t.plane[c], 4) + ")"; break;
            case abi::PipeTexGen::kSphere: v = "r." + k + " / m + 0.5"; break;
            case abi::PipeTexGen::kReflection: v = "r." + k; break;
            case abi::PipeTexGen::kNormal: v = "n." + k; break;
            default: continue;
            }
            s += " t." + k + " = " + v + ";\n";
        }
        s += " gl_TexCoord[" + std::to_string(u) + "] = " + mat(t.matrix) + " * t; }\n";
    }
    if (f.fog != abi::PipeFog::kOff) {
        s += std::string(" float z = abs(") + (f.frag_flags & abi::kPipeFragFogCoord ? "a_fog" : "e.z") + ");\n gl_FogFragCoord = clamp(";
        s += f.fog == abi::PipeFog::kLinear ? "(" + num(f.fog_end) + " - z) / (" + num(f.fog_end) + " - " + num(f.fog_start) + ")"
             : f.fog == abi::PipeFog::kExp ? "exp(-" + num(f.fog_density) + " * z)"
                                           : "exp(-(" + num(f.fog_density) + " * z) * (" + num(f.fog_density) + " * z))";
        s += ", 0.0, 1.0);\n";
    }
    s += " float pd = length(e.xyz);\n gl_PointSize = max(floor(0.5 + clamp(" + num(rs.point_size) + " * inversesqrt(" + num(f.point_atten[0]) + " + pd * (" +
         num(f.point_atten[1]) + " + pd * " + num(f.point_atten[2]) + ")), " + num(f.point_min) + ", " + num(f.point_max) + ")), 1.0);\n";
    const size_t at = s.find("void main");
    s.insert(at, "mat3 inverse3(mat3 m) { vec3 a = cross(m[1], m[2]), b = cross(m[2], m[0]), c = cross(m[0], m[1]);\n"
                 " return transpose(mat3(a, b, c)) / dot(m[0], a); }\n");
    return s + "}\n";
}

fb::FbDev* fb::probe_fb(abi::IoRing&) {
    g_card.name = "mock", g_card.pixels = g_vram.data(), g_card.hw_present = true;
    g_card.width = 320, g_card.height = 200, g_card.pitch = 1280, g_card.bpp = 32;
    g_card.fb_bytes = 1280 * 200, g_card.vram_bytes = kVram;
    soft::g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), soft::g_mem_size = kVram, soft::g_batch_hook = card_batch;
    soft::card_hooks(g_card);
    return &g_card;
}

// --- clients ---

struct Client {
    uint32_t pid, shm;
    abi::DrmResp resp{};
    std::vector<uint32_t> cs;
    size_t last = ~size_t{0};
    mock::Request req;

    Client(uint32_t p) : pid(p), shm(100 + p) { mock::g_kernel.shm[shm].resize(8u << 20); }
    uint8_t* mem() { return mock::g_kernel.shm[shm].data(); }

    int32_t call(abi::DrmReq r) {
        memcpy(mem(), &r, sizeof(r));
        mock::g_kernel.post(req, pid, abi::OpCode::kWrite, shm, sizeof(r));
        return mock::g_kernel.wait(req);
    }
    void begin_submit() { // answered later
        end_cmd();
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit), r.cs_bytes = static_cast<uint32_t>(cs.size() * 4);
        r.cs_shm_id = shm, r.cs_shm_off = 4096;
        memcpy(mem(), &r, sizeof(r)), memcpy(mem() + 4096, cs.data(), cs.size() * 4);
        cs.clear();
        mock::g_kernel.post(req, pid, abi::OpCode::kWrite, shm, sizeof(r));
    }
    int32_t end_submit() {
        const int32_t r = mock::g_kernel.wait(req);
        return r < 0 ? r : 0;
    }
    int32_t submit() { return begin_submit(), end_submit(); }
    abi::DrmResp read_resp() {
        mock::g_kernel.post(req, pid, abi::OpCode::kRead, shm, sizeof(abi::DrmResp));
        mock::g_kernel.wait(req);
        memcpy(&resp, mem(), sizeof(resp));
        return resp;
    }
    uint32_t create(uint32_t flags, uint32_t w, uint32_t h = 0, PipeFmt fmt = PipeFmt::kNone, uint32_t levels = 1) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = flags, r.width = w, r.height = h;
        r.fmt = static_cast<uint32_t>(fmt), r.levels = levels, r.depth = 1, r.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
        return call(r) < 0 ? 0 : read_resp().handle;
    }
    void close(uint32_t h) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemClose), r.handle = h;
        check(call(r) >= 0, "gem close");
    }
    abi::PipeCaps caps(uint32_t flags) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kPipeCaps), r.flags = flags, r.cs_shm_id = shm, r.cs_shm_off = 4096;
        check(call(r) >= 0, "caps");
        abi::PipeCaps c;
        memcpy(&c, mem() + 4096, sizeof(c));
        return c;
    }

    struct Cmd {
        std::vector<uint32_t>& w;
        Cmd& u(uint32_t v) { return w.push_back(v), *this; }
        Cmd& f(float v) { return u(gpu::fmath::bits(v)); }
        Cmd& f(const float* v, int n) {
            for (int i = 0; i < n; ++i) f(v[i]);
            return *this;
        }
        template <class T> Cmd& raw(const T& v) {
            const size_t n = w.size();
            w.resize(n + sizeof(T) / 4), memcpy(&w[n], &v, sizeof(T));
            return *this;
        }
    };
    Cmd cmd(GpuCmdOp op) {
        end_cmd(), last = cs.size();
        cs.push_back(static_cast<uint32_t>(op));
        return {cs};
    }
    void end_cmd() { // the length of the last command
        if (last < cs.size()) cs[last] |= static_cast<uint32_t>(cs.size() - last) << 16;
        last = ~size_t{0};
    }
    void write_buffer(uint32_t h, const void* data, size_t n) {
        std::vector<uint32_t> w((n + 3) / 4);
        memcpy(w.data(), data, n);
        for (size_t o = 0; o < w.size(); o += 8192) {
            const size_t k = std::min<size_t>(8192, w.size() - o);
            Cmd c = cmd(GpuCmdOp::kBufWrite);
            c.u(h).u(static_cast<uint32_t>(o * 4)).u(static_cast<uint32_t>(std::min(k * 4, n - o * 4)));
            for (size_t i = 0; i < k; ++i) c.u(w[o + i]);
        }
    }
    const uint8_t* peek(uint32_t h, gpusrv::BoView& v) { // the server is idle
        if (!gpusrv::bo_view(&g_card, h, {mock::g_kernel.files[pid]}, v)) abort();
        return v.cpu;
    }
};

static Client g_fix(10), g_ref(11);
constexpr uint32_t kW = 128, kH = 96;

// State commands of the fixed-function part
static void emit_fixed(Client& c, const P::Fixed& f) {
    c.cmd(GpuCmdOp::kPipeSetMatrix).u(0).raw(f.modelview), c.cmd(GpuCmdOp::kPipeSetMatrix).u(1).raw(f.projection);
    for (uint32_t i = 0; i < 8; ++i) c.cmd(GpuCmdOp::kPipeSetClipPlane).u(i).f(f.clip[i], 4);
    c.cmd(GpuCmdOp::kPipeSetLighting).u(f.light_flags).u(f.track).f(f.ambient, 4).raw(f.mat[0]).raw(f.mat[1]);
    for (uint32_t i = 0; i < 8; ++i) c.cmd(GpuCmdOp::kPipeSetLight).u(i).u(f.lights >> i & 1).raw(f.light[i]);
    for (uint32_t u = 0; u < 2; ++u) {
        const P::FixedUnit& t = f.unit[u];
        c.cmd(GpuCmdOp::kPipeSetMatrix).u(2 + u).raw(t.matrix);
        c.cmd(GpuCmdOp::kPipeSetTexEnv).u(u).u(t.flags).raw(t.env);
        c.cmd(GpuCmdOp::kPipeSetTexGen).u(u).u(static_cast<uint32_t>(t.gen[0]) | static_cast<uint32_t>(t.gen[1]) << 8 | static_cast<uint32_t>(t.gen[2]) << 16 |
                                             static_cast<uint32_t>(t.gen[3]) << 24).f(t.plane[0], 16);
    }
    c.cmd(GpuCmdOp::kPipeSetFragment).u(f.frag_flags).u(static_cast<uint32_t>(f.fog)).f(f.fog_color, 3).f(f.fog_density).f(f.fog_start).f(f.fog_end)
        .u(static_cast<uint32_t>(f.alpha_func)).f(f.alpha_ref);
    c.cmd(GpuCmdOp::kPipeSetPoint).f(f.point_min).f(f.point_max).f(f.point_atten, 3);
}

// --- random state ---

static P::Mat4 mul(const P::Mat4& a, const P::Mat4& b) {
    P::Mat4 r;
    for (int c = 0; c < 4; ++c)
        for (int i = 0; i < 4; ++i) {
            double s = 0;
            for (int k = 0; k < 4; ++k) s += double{a.m[k * 4 + i]} * b.m[c * 4 + k];
            r.m[c * 4 + i] = static_cast<float>(s);
        }
    return r;
}
static P::Mat4 translate(float x, float y, float z) {
    P::Mat4 m;
    m.m[12] = x, m.m[13] = y, m.m[14] = z;
    return m;
}
static P::Mat4 scale(float x, float y, float z) {
    P::Mat4 m;
    m.m[0] = x, m.m[5] = y, m.m[10] = z;
    return m;
}
static P::Mat4 rotate(int axis, float a) {
    P::Mat4 m;
    const int i = (axis + 1) % 3, j = (axis + 2) % 3;
    m.m[i * 5] = m.m[j * 5] = std::cos(a), m.m[i * 4 + j] = std::sin(a), m.m[j * 4 + i] = -std::sin(a);
    return m;
}
static P::Mat4 frustum(float r, float t, float n, float f) {
    P::Mat4 m;
    m.m[0] = n / r, m.m[5] = n / t, m.m[10] = -(f + n) / (f - n), m.m[11] = -1, m.m[14] = -2 * f * n / (f - n), m.m[15] = 0;
    return m;
}
static void rand4(float* v, float a, float b, int n = 4) {
    for (int i = 0; i < n; ++i) v[i] = frnd(a, b);
}

static void random_lighting(P::Fixed& f) {
    f.light_flags = abi::kPipeLtEnable | (rnd(2) ? abi::kPipeLtLocalViewer : 0) | (rnd(2) ? abi::kPipeLtSepSpecular : 0) |
                    (rnd(2) ? abi::kPipeLtNormalize : 0) | (one_in(3) ? abi::kPipeLtRescaleNormal : 0);
    f.track = rnd(2) ? rnd(256) : 0;
    rand4(f.ambient, 0, 0.4f);
    for (abi::PipeMaterial& m : f.mat) {
        rand4(m.ambient, 0, 1), rand4(m.diffuse, 0, 1), rand4(m.specular, 0, 1), rand4(m.emission, 0, 0.2f);
        m.shininess = one_in(6) ? 0.0f : frnd(0, 60);
    }
    f.lights = 1u << rnd(8) | (rnd(2) ? 1u << rnd(8) : 0) | (one_in(4) ? rnd(256) : 0);
    for (abi::PipeLight& l : f.light) {
        rand4(l.ambient, 0, 0.3f), rand4(l.diffuse, 0, 1), rand4(l.specular, 0, 1);
        rand4(l.position, -6, 6, 3), l.position[3] = rnd(2) ? 0.0f : one_in(3) ? 2.0f : 1.0f;
        rand4(l.spot_dir, -1, 1, 3), l.spot_dir[2] -= 0.5f;
        l.spot_cos = one_in(3) ? frnd(0, 0.9f) : -1.0f, l.spot_exponent = rnd(2) ? frnd(0, 20) : 0.0f;
        l.attenuation[0] = frnd(0.3f, 1), l.attenuation[1] = rnd(2) ? frnd(0, 0.2f) : 0, l.attenuation[2] = rnd(2) ? frnd(0, 0.05f) : 0;
    }
}

static void random_texturing(P::Fixed& f, uint32_t units) {
    for (uint32_t u = 0; u < 2; ++u) {
        P::FixedUnit& t = f.unit[u];
        t.flags = units >> u & 1 ? abi::kPipeEnvEnable : 0;
        for (int c = 0; c < 4; ++c) {
            static const abi::PipeTexGen kGen[] = {abi::PipeTexGen::kOff, abi::PipeTexGen::kOff, abi::PipeTexGen::kEyeLinear, abi::PipeTexGen::kObjectLinear,
                                                   abi::PipeTexGen::kSphere, abi::PipeTexGen::kReflection, abi::PipeTexGen::kNormal};
            t.gen[c] = c == 3 || rnd(2) ? abi::PipeTexGen::kOff : kGen[rnd(c == 2 ? 4 : 7)];
            rand4(t.plane[c], -1, 1);
        }
        t.matrix = {};
        if (rnd(2)) t.matrix = mul(translate(frnd(-1, 1), frnd(-1, 1), 0), mul(rotate(2, frnd(0, 6)), scale(frnd(0.5f, 2), frnd(0.5f, 2), 1)));
        if (one_in(4)) t.matrix.m[3] = frnd(0, 0.2f), t.matrix.m[7] = frnd(0, 0.2f); // q varies
        abi::PipeTexEnv& e = t.env;
        auto src = [&](bool) { return units == 3 && one_in(5) ? 8 + rnd(2) : rnd(4); };
        e.op_rgb = rnd(8), e.op_a = rnd(6), e.shift_rgb = one_in(3) ? rnd(3) : 0, e.shift_a = one_in(3) ? rnd(3) : 0;
        for (int i = 0; i < 3; ++i) e.src_rgb[i] = src(false), e.src_a[i] = src(true), e.operand_rgb[i] = rnd(4), e.operand_a[i] = 2 + rnd(2);
        rand4(e.constant, 0, 1);
    }
}

static void random_fragment(P::Fixed& f) {
    f.frag_flags = (one_in(3) ? abi::kPipeFragFogCoord : 0) | (one_in(3) ? abi::kPipeFragColorSum : 0);
    f.fog = rnd(2) ? static_cast<abi::PipeFog>(1 + rnd(3)) : abi::PipeFog::kOff;
    rand4(f.fog_color, 0, 1, 3);
    f.fog_density = frnd(0.02f, 0.3f), f.fog_start = frnd(0, 3), f.fog_end = frnd(5, 12);
    f.alpha_func = one_in(4) ? static_cast<abi::PipeCompare>(rnd(8)) : abi::PipeCompare::kAlways, f.alpha_ref = frnd(0.2f, 0.8f);
}

struct Vtx {
    float pos[4], nrm[3], col[4], sec[3], fog, tc[2][4];
};
static_assert(sizeof(Vtx) == 92);

// --- 1: vertices against the GL 2.1 formulas in double precision ---

struct RefVertex {
    double x, y, z, rhw, col[4], sec[3], fog, tc[2][4];
    bool sure; // not at a discontinuity
};
static double dot(const double* a, const double* b, int n) {
    double s = 0;
    for (int i = 0; i < n; ++i) s += a[i] * b[i];
    return s;
}
static void unit(double* v) {
    const double l = std::sqrt(dot(v, v, 3));
    if (l > 0) for (int i = 0; i < 3; ++i) v[i] /= l;
}
static void apply(const P::Mat4& m, const double* v, double* o) {
    for (int r = 0; r < 4; ++r) o[r] = m.m[r] * v[0] + m.m[4 + r] * v[1] + m.m[8 + r] * v[2] + m.m[12 + r] * v[3];
}
static RefVertex reference(const P::Fixed& f, const Vtx& v, const P::Viewport& vp, uint32_t units, bool back, const float (*vm)[4]) {
    RefVertex r{};
    r.sure = true;
    double pos[4], eye[4], clip[4];
    for (int i = 0; i < 4; ++i) pos[i] = v.pos[i];
    apply(f.modelview, pos, eye), apply(f.projection, eye, clip);
    r.x = vp.x + (clip[0] / clip[3] + 1) * vp.w / 2, r.y = vp.y + (clip[1] / clip[3] + 1) * vp.h / 2;
    r.z = vp.znear + (clip[2] / clip[3] + 1) / 2 * (vp.zfar - vp.znear), r.rhw = 1 / clip[3];
    // solve M^T n = normal
    double a[3][4];
    for (int i = 0; i < 3; ++i) {
        for (int k = 0; k < 3; ++k) a[i][k] = f.modelview.m[i * 4 + k];
        a[i][3] = v.nrm[i];
    }
    auto solve = [](double m[3][4], double* o) {
        for (int c = 0; c < 3; ++c) {
            int p = c;
            for (int i = c + 1; i < 3; ++i)
                if (std::fabs(m[i][c]) > std::fabs(m[p][c])) p = i;
            std::swap(m[c], m[p]);
            for (int i = 0; i < 3; ++i) {
                if (i == c) continue;
                const double k = m[i][c] / m[c][c];
                for (int j = c; j < 4; ++j) m[i][j] -= k * m[c][j];
            }
        }
        for (int i = 0; i < 3; ++i) o[i] = m[i][3] / m[i][i];
    };
    double n[3];
    solve(a, n);
    if (f.light_flags & abi::kPipeLtRescaleNormal) { // third row of the inverse: M^T x = e3
        double b[3][4], x[3];
        for (int i = 0; i < 3; ++i) {
            for (int k = 0; k < 3; ++k) b[i][k] = f.modelview.m[k * 4 + i];
            b[i][3] = i == 2;
        }
        // the row m3 of M^-1 satisfies m3 M = e3
        double t[3][4];
        for (int i = 0; i < 3; ++i) {
            for (int k = 0; k < 3; ++k) t[i][k] = f.modelview.m[i * 4 + k];
            t[i][3] = i == 2;
        }
        solve(t, x);
        (void)b;
        const double k = 1 / std::sqrt(dot(x, x, 3));
        for (double& c : n) c *= k;
    }
    if (f.light_flags & abi::kPipeLtNormalize) unit(n);

    auto sat = [](double x) { return x < 0 ? 0 : x > 1 ? 1 : x; };
    if (!(f.light_flags & abi::kPipeLtEnable)) {
        for (int i = 0; i < 4; ++i) r.col[i] = sat(v.col[i]);
        if (P::color_sum(f)) for (int i = 0; i < 3; ++i) r.sec[i] = sat(v.sec[i]);
    } else {
        const abi::PipeMaterial& m = f.mat[back];
        auto pick = [&](uint32_t k, const float* own) {
            k += back ? 4 : 0;
            return f.track / abi::kPipeMatVertex >> k & 1 ? vm[k] : f.track >> k & 1 ? v.col : own;
        };
        const float *ma = pick(0, m.ambient), *md = pick(1, m.diffuse), *ms = pick(2, m.specular), *me = pick(3, m.emission);
        const float shine = f.track / abi::kPipeMatVertex >> 8 & 1 ? vm[8][back] : m.shininess;
        double spec[3] = {};
        for (int c = 0; c < 3; ++c) r.col[c] = me[c] + double{ma[c]} * f.ambient[c];
        for (int i = 0; i < 8; ++i) {
            if (!(f.lights >> i & 1)) continue;
            const abi::PipeLight& l = f.light[i];
            double L[3], d = 0, att = 1, spot = 1, H[3], V[3] = {0, 0, 1}, S[3];
            for (int c = 0; c < 3; ++c) L[c] = l.position[3] != 0 ? double{l.position[c]} / l.position[3] - eye[c] / eye[3] : double{l.position[c]}, S[c] = l.spot_dir[c];
            d = std::sqrt(dot(L, L, 3)), unit(L), unit(S);
            if (l.position[3] != 0) att = 1 / (l.attenuation[0] + l.attenuation[1] * d + l.attenuation[2] * d * d);
            if (l.spot_cos != -1) {
                const double sd = -dot(L, S, 3);
                if (std::fabs(sd - l.spot_cos) < 1e-4) r.sure = false;
                spot = sd < l.spot_cos ? 0 : l.spot_exponent != 0 ? std::pow(std::max(sd, 0.0), l.spot_exponent) : 1;
            }
            if (f.light_flags & abi::kPipeLtLocalViewer) {
                for (int c = 0; c < 3; ++c) V[c] = -eye[c] / eye[3];
                unit(V);
            }
            for (int c = 0; c < 3; ++c) H[c] = L[c] + V[c];
            unit(H);
            const double face = back ? -1 : 1, nl = std::max(face * dot(n, L, 3), 0.0), nh = std::max(face * dot(n, H, 3), 0.0);
            if (std::fabs(dot(n, L, 3)) < 1e-4) r.sure = false;
            if (shine == 0 && std::fabs(dot(n, H, 3)) < 1e-4) r.sure = false;
            const double pf = nl > 0 && nh > 0 ? shine > 0 ? std::pow(nh, shine) : 1 : 0;
            for (int c = 0; c < 3; ++c) {
                r.col[c] += att * spot * (double{ma[c]} * l.ambient[c] + nl * md[c] * l.diffuse[c]);
                spec[c] += att * spot * pf * ms[c] * l.specular[c];
            }
        }
        for (int c = 0; c < 3; ++c) f.light_flags & abi::kPipeLtSepSpecular ? r.sec[c] = sat(spec[c]) : r.col[c] += spec[c];
        r.col[3] = md[3];
        for (double& c : r.col) c = sat(c);
    }
    double e3[3] = {eye[0], eye[1], eye[2]};
    unit(e3);
    const double ne = 2 * dot(n, e3, 3), R[3] = {e3[0] - ne * n[0], e3[1] - ne * n[1], e3[2] - ne * n[2]};
    const double sm = 2 * std::sqrt(R[0] * R[0] + R[1] * R[1] + (R[2] + 1) * (R[2] + 1));
    for (uint32_t u = 0; u < 2; ++u) {
        if (!(units >> u & 1)) continue;
        double t[4];
        for (int c = 0; c < 4; ++c) {
            double pl[4];
            for (int i = 0; i < 4; ++i) pl[i] = f.unit[u].plane[c][i];
            switch (f.unit[u].gen[c]) {
            case abi::PipeTexGen::kObjectLinear: t[c] = dot(pos, pl, 4); break;
            case abi::PipeTexGen::kEyeLinear: t[c] = dot(eye, pl, 4); break;
            case abi::PipeTexGen::kSphere: t[c] = R[c] / sm + 0.5; break;
            case abi::PipeTexGen::kReflection: t[c] = R[c]; break;
            case abi::PipeTexGen::kNormal: t[c] = n[c]; break;
            default: t[c] = v.tc[u][c]; break;
            }
        }
        apply(f.unit[u].matrix, t, r.tc[u]);
    }
    const double z = std::fabs(f.frag_flags & abi::kPipeFragFogCoord ? double{v.fog} : eye[2]), dz = f.fog_density * z;
    r.fog = f.fog == abi::PipeFog::kOff ? 1 : sat(f.fog == abi::PipeFog::kLinear ? (f.fog_end - z) / (double{f.fog_end} - f.fog_start)
                                                  : std::exp(f.fog == abi::PipeFog::kExp ? -dz : -dz * dz));
    return r;
}

struct Objects {
    uint32_t color, zs, tex[2], vb, ib, edge;
    uint32_t size_vb = 1u << 20, size_ib = 1u << 19;
};

static Objects make_objects(Client& c, const std::vector<uint32_t> (&img)[2]) {
    Objects o;
    o.color = c.create(abi::kGemFlagTexture, kW, kH, PipeFmt::kB8G8R8A8Unorm);
    o.zs = c.create(abi::kGemFlagTexture, kW, kH, PipeFmt::kZ24UnormS8Uint);
    o.vb = c.create(abi::kGemFlagBuffer, o.size_vb), o.ib = c.create(abi::kGemFlagBuffer, o.size_ib), o.edge = c.create(abi::kGemFlagBuffer, 65536);
    for (int u = 0; u < 2; ++u) {
        o.tex[u] = c.create(abi::kGemFlagTexture, 64, 64, PipeFmt::kB8G8R8A8Unorm);
        Client::Cmd w = c.cmd(GpuCmdOp::kTexWrite);
        w.u(o.tex[u]).u(0).u(0).u(0).u(0).u(64).u(64);
        for (uint32_t t : img[u]) w.u(t);
    }
    check(o.color && o.zs && o.vb && o.ib && o.edge && o.tex[0] && o.tex[1], "objects of client %u: %u %u %u %u %u %u %u", c.pid, o.color, o.zs, o.vb, o.ib, o.edge,
          o.tex[0], o.tex[1]);
    check(!c.submit(), "uploads of client %u", c.pid);
    return o;
}

static void emit_common(Client& c, const Objects& o) {
    c.cmd(GpuCmdOp::kPipeSetTargets).u(1).u(o.zs).u(0).u(0).u(o.color).u(0).u(0);
    c.cmd(GpuCmdOp::kPipeSetVertexBuffer).u(0).u(o.vb).u(0).u(sizeof(Vtx)).u(0);
}
// mats: material slots with values behind the vertices, from slot 1
static void emit_attribs(Client& c, uint32_t units, uint32_t mats = 0) {
    const uint32_t f4 = static_cast<uint32_t>(PipeFmt::kR32G32B32A32Float), f3 = static_cast<uint32_t>(PipeFmt::kR32G32B32Float), f1 = static_cast<uint32_t>(PipeFmt::kR32Float);
    Client::Cmd a = c.cmd(GpuCmdOp::kPipeSetVertexAttribs);
    a.u(5 + static_cast<uint32_t>(__builtin_popcount(units) + __builtin_popcount(mats))).u(0).u(0).u(f4).u(0).u(2).u(0).u(f3).u(16).u(3).u(0).u(f4).u(28).u(4).u(0).u(f3).u(44).u(5).u(0).u(f1).u(56);
    for (uint32_t u = 0; u < 2; ++u)
        if (units >> u & 1) a.u(8 + u).u(0).u(f4).u(60 + 16 * u);
    for (uint32_t i = 0; i < abi::kPipeMatSlots; ++i)
        if (mats >> i & 1) a.u(abi::kFixedMaterial[i]).u(1).u(f4).u(16 * i);
}

static void test_vertices(const Objects& o, uint32_t rounds) {
    double worst_pos = 0, worst_tc = 0, worst_z = 0;
    int worst_col = 0, sure = 0, total = 0;
    g_raster = false, g_record = true;
    for (uint32_t round = 0; round < rounds; ++round) {
        P::Fixed f;
        const uint32_t units = rnd(4);
        f.modelview = mul(translate(frnd(-1, 1), frnd(-1, 1), frnd(-8, -5)), mul(rotate(rnd(3), frnd(0, 6)), mul(rotate(rnd(3), frnd(0, 6)),
                          one_in(3) ? scale(frnd(0.5f, 2), frnd(0.5f, 2), one_in(4) ? -1.0f : frnd(0.5f, 2)) : scale(1.5f, 1.5f, 1.5f))));
        f.projection = frustum(1, 1, 1.2f, 30);
        if (rnd(4)) random_lighting(f);
        random_texturing(f, units), random_fragment(f);
        P::Viewport vp{frnd(0, 10), frnd(0, 10), frnd(50, 110), frnd(50, 80), 0, 1};
        if (one_in(4)) vp.y += vp.h, vp.h = -vp.h;
        if (one_in(4)) vp.znear = 0.2f, vp.zfar = 0.7f;
        std::vector<Vtx> v(33);
        for (Vtx& x : v) {
            rand4(x.pos, -1, 1, 3), x.pos[3] = one_in(4) ? 2.0f : 1.0f;
            rand4(x.nrm, -1, 1, 3), rand4(x.col, -0.1f, 1.1f), rand4(x.sec, 0, 1, 3), x.fog = frnd(-6, 12);
            for (auto& t : x.tc) rand4(t, -2, 2, 3), t[3] = one_in(3) ? frnd(0.5f, 2) : 1.0f;
        }
        struct Mats {
            float m[abi::kPipeMatSlots][4];
        };
        std::vector<Mats> vm(33);
        for (Mats& x : vm) {
            for (auto& m : x.m) rand4(m, 0, 1);
            x.m[8][0] = frnd(1, 60), x.m[8][1] = frnd(1, 60);
        }
        const uint32_t mats = f.light_flags & abi::kPipeLtEnable && rnd(2) ? rnd(1u << abi::kPipeMatSlots) : 0;
        f.track |= mats * abi::kPipeMatVertex;
        const bool two = rnd(2);
        Client& c = g_fix;
        c.write_buffer(o.vb, v.data(), v.size() * sizeof(Vtx));
        c.write_buffer(o.ib, vm.data(), vm.size() * sizeof(Mats));
        emit_common(c, o), emit_attribs(c, units, mats), emit_fixed(c, f);
        c.cmd(GpuCmdOp::kPipeSetVertexBuffer).u(1).u(o.ib).u(0).u(sizeof(Mats)).u(0);
        c.cmd(GpuCmdOp::kPipeSetViewport).f(vp.x).f(vp.y).f(vp.w).f(vp.h).f(vp.znear).f(vp.zfar);
        c.cmd(GpuCmdOp::kPipeSetRaster).u(abi::kPipeRsFrontCcw | (two ? abi::kPipeRsTwoSide : 0)).u(0).u(0).u(0).f(0).f(0).f(0).f(1).f(1).u(0);
        for (uint32_t u = 0; u < 2; ++u)
            c.cmd(GpuCmdOp::kPipeSetTexture).u(1).u(u).u(units >> u & 1 ? o.tex[u] : kPipeNone).u(static_cast<uint32_t>(abi::PipeTexTarget::k2D)).u(0x03020100).u(0).u(0);
        c.cmd(GpuCmdOp::kPipeDraw).u(static_cast<uint32_t>(PipePrim::kTriangles)).u(0).u(33).u(1).u(0);
        g_verts.clear();
        if (!check(!c.submit(), "vertex round %u", round)) continue;
        const uint32_t nu = units ? 32 - __builtin_clz(units) : 0;
        if (!check(g_verts.size() == 33 * (6 + 4 * nu), "vertex round %u: %zu floats", round, g_verts.size())) continue;
        for (uint32_t i = 0; i < 33; ++i) {
            const float* p = &g_verts[i * g_stride];
            const auto& w = *reinterpret_cast<const fb::tnl::Vertex*>(p);
            const uint32_t t = i / 3 * 3;
            RefVertex q[3];
            for (uint32_t k = 0; two && k < 3; ++k) q[k] = reference(f, v[t + k], vp, units, false, vm[t + k].m);
            const bool back = two && (q[1].x - q[0].x) * (q[2].y - q[0].y) > (q[2].x - q[0].x) * (q[1].y - q[0].y);
            const RefVertex r = reference(f, v[i], vp, units, back, vm[i].m);
            ++total, sure += r.sure;
            const double dp = std::max(std::fabs(w.x - r.x), std::fabs(w.y - r.y)), dz = std::fabs(w.z - r.z);
            worst_pos = std::max(worst_pos, dp), worst_z = std::max(worst_z, dz);
            check(dp < 1e-3 && dz < 1e-6 && std::fabs(w.rhw / r.rhw - 1) < 1e-5, "round %u vertex %u: %g %g %g %g, not %g %g %g %g", round, i, w.x, w.y, w.z, w.rhw, r.x, r.y, r.z, r.rhw);
            for (uint32_t u = 0; u < 2; ++u)
                for (int k = 0; units >> u & 1 && k < 4; ++k) {
                    const double e = std::fabs(p[6 + 4 * u + k] - r.tc[u][k]) / std::max(1.0, std::fabs(r.tc[u][k]));
                    worst_tc = std::max(worst_tc, e);
                    check(e < 2e-5, "round %u vertex %u unit %u coordinate %d: %g, not %g", round, i, u, k, p[6 + 4 * u + k], r.tc[u][k]);
                }
            if (!r.sure) continue;
            int worst = std::abs(static_cast<int>(w.spec >> 24) - static_cast<int>(std::lround(r.fog * 255)));
            for (int k = 0; k < 4; ++k) worst = std::max(worst, std::abs(static_cast<int>(w.argb >> (k == 3 ? 24 : 16 - 8 * k) & 255) - static_cast<int>(std::lround(r.col[k] * 255))));
            for (int k = 0; k < 3; ++k) worst = std::max(worst, std::abs(static_cast<int>(w.spec >> (16 - 8 * k) & 255) - static_cast<int>(std::lround(r.sec[k] * 255))));
            worst_col = std::max(worst_col, worst);
            check(worst <= 1, "round %u vertex %u: colour off by %d (%08x %08x)", round, i, worst, w.argb, w.spec);
        }
    }
    g_raster = true, g_record = false;
    printf("vertices: %d in %u states, %d with colours compared; largest error: position %.2g pixel, depth %.2g, coordinates %.2g, colour %d/255\n",
           total, rounds, sure, worst_pos, worst_z, worst_tc, worst_col);
}

// --- 2: images against the software pipe running shaders of the same state ---

struct Scene {
    P::Fixed ff;
    P::Raster rs;
    P::Viewport vp{0, 0, kW, kH, 0, 1};
    uint32_t units = 0;
    std::vector<Vtx> v;
    std::vector<uint32_t> idx;
    uint32_t index_bytes = 0; // 0: no indices
    bool restart = false, edges = false, depth = false;
    std::vector<uint8_t> edge;
    PipePrim prim = PipePrim::kTriangles;
};

static void emit_scene(Client& c, const Objects& o, const Scene& s, bool fixed, const Prog* prog) {
    c.write_buffer(o.vb, s.v.data(), s.v.size() * sizeof(Vtx));
    if (s.index_bytes) {
        std::vector<uint8_t> b(s.idx.size() * s.index_bytes);
        for (size_t i = 0; i < s.idx.size(); ++i) memcpy(&b[i * s.index_bytes], &s.idx[i], s.index_bytes);
        c.write_buffer(o.ib, b.data(), b.size());
        c.cmd(GpuCmdOp::kPipeSetIndexBuffer).u(o.ib).u(0).u(s.index_bytes).u(s.restart).u(0xffffffff);
    }
    if (s.edges) c.write_buffer(o.edge, s.edge.data(), s.edge.size());
    c.cmd(GpuCmdOp::kPipeSetEdgeFlags).u(s.edges ? o.edge : kPipeNone).u(0).u(1);
    emit_common(c, o), emit_attribs(c, s.units);
    c.cmd(GpuCmdOp::kPipeSetViewport).f(s.vp.x).f(s.vp.y).f(s.vp.w).f(s.vp.h).f(s.vp.znear).f(s.vp.zfar);
    c.cmd(GpuCmdOp::kPipeSetScissor).u(0).u(0).u(0).u(0).u(0);
    c.cmd(GpuCmdOp::kPipeSetRaster).u(s.rs.flags | (fixed ? 0 : abi::kPipeRsProgPointSize)).u(static_cast<uint32_t>(s.rs.cull)).u(static_cast<uint32_t>(s.rs.poly_front))
        .u(static_cast<uint32_t>(s.rs.poly_back)).f(s.rs.offset_factor).f(s.rs.offset_units).f(0).f(s.rs.point_size).f(s.rs.line_width).u(s.rs.clip_mask);
    {
        Client::Cmd st = c.cmd(GpuCmdOp::kPipeSetStipple);
        st.u(s.rs.line_factor).u(s.rs.line_pattern);
        for (int i = 0; i < 32; ++i) st.u(0xffffffff);
    }
    Client::Cmd(c.cmd(GpuCmdOp::kPipeSetDepthStencil)).u(s.depth ? abi::kPipeDsDepthTest | abi::kPipeDsDepthWrite : 0).u(static_cast<uint32_t>(abi::PipeCompare::kLessEqual))
        .u(7).u(0).u(0).u(0).u(0).u(255).u(255).u(7).u(0).u(0).u(0).u(0).u(255).u(255);
    for (uint32_t u = 0; u < 2; ++u) {
        const int at = fixed ? static_cast<int>(u) : prog->unit[u];
        if (at < 0) continue;
        c.cmd(GpuCmdOp::kPipeSetTexture).u(1).u(static_cast<uint32_t>(at)).u(s.units >> u & 1 ? o.tex[u] : kPipeNone)
            .u(static_cast<uint32_t>(abi::PipeTexTarget::k2D)).u(0x03020100).u(0).u(0);
        c.cmd(GpuCmdOp::kPipeSetSampler).u(1).u(static_cast<uint32_t>(at)).u(0).u(0).u(0).u(1).u(1).u(0).f(0).f(-1000).f(1000).u(1).u(kPipeNone).f(0).f(0).f(0).f(0);
    }
    if (fixed) {
        emit_fixed(c, s.ff);
    } else {
        for (uint32_t i = 0; i < 2; ++i) {
            Client::Cmd m = c.cmd(GpuCmdOp::kPipeShaderCreate);
            m.u(1 + i).u(static_cast<uint32_t>(prog->wire[i].size()));
            for (size_t k = 0; k < prog->wire[i].size(); k += 4) {
                uint32_t w = 0;
                memcpy(&w, &prog->wire[i][k], std::min<size_t>(4, prog->wire[i].size() - k));
                m.u(w);
            }
        }
        c.cmd(GpuCmdOp::kPipeBindShaders).u(1).u(2);
        for (uint32_t i = 0; i < 2; ++i)
            if (!prog->p.defaults[i].empty()) {
                Client::Cmd k = c.cmd(GpuCmdOp::kPipeSetConstants);
                k.u(i).u(0).u(static_cast<uint32_t>(prog->p.defaults[i].size() * 4));
                for (uint32_t w : prog->p.defaults[i]) k.u(w);
            }
    }
    c.cmd(GpuCmdOp::kPipeClear).u(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil).f(0.1f).f(0.2f).f(0.3f).f(1).f(1).u(0);
    if (s.index_bytes) c.cmd(GpuCmdOp::kPipeDrawIndexed).u(static_cast<uint32_t>(s.prim)).u(0).u(static_cast<uint32_t>(s.idx.size())).u(0).u(1).u(0);
    else c.cmd(GpuCmdOp::kPipeDraw).u(static_cast<uint32_t>(s.prim)).u(0).u(static_cast<uint32_t>(s.v.size())).u(1).u(0);
    if (!fixed) c.cmd(GpuCmdOp::kPipeBindShaders).u(0).u(0), c.cmd(GpuCmdOp::kPipeShaderDestroy).u(1), c.cmd(GpuCmdOp::kPipeShaderDestroy).u(2);
}

enum class Kind { kFill, kClip, kStyle, kLine, kPoint, kLight, kTexture, kFragment, kCount };
static const char* const kKindName[] = {"filled primitives", "clipping", "culling and polygon modes", "lines", "points", "lighting", "textures", "fog, colour sum, alpha"};

static void plain_env(P::Fixed& f) {
    for (P::FixedUnit& u : f.unit)
        for (uint32_t& o : u.env.operand_a) o = static_cast<uint32_t>(abi::PipeEnvOperand::kAlpha);
}

static Scene random_scene(Kind k) {
    Scene s;
    P::Fixed& f = s.ff;
    plain_env(f);
    const bool poly = k != Kind::kLine && k != Kind::kPoint;
    s.prim = k == Kind::kPoint ? PipePrim::kPoints : poly ? static_cast<PipePrim>(4 + rnd(6)) : static_cast<PipePrim>(1 + rnd(3));
    f.modelview = mul(translate(0, 0, frnd(-5, -3)), mul(rotate(rnd(3), frnd(0, 6)), rotate(rnd(3), frnd(0, 6))));
    f.projection = frustum(0.5f, 0.4f, 0.7f, 20);
    if (k == Kind::kClip) f.modelview = mul(translate(0, 0, frnd(-2, 0)), mul(rotate(rnd(3), frnd(0, 6)), scale(2, 2, 2)));
    s.rs.flags = (rnd(2) ? abi::kPipeRsFrontCcw : 0) | (one_in(3) ? abi::kPipeRsFlatShade : 0);
    auto whole = [](uint32_t a, uint32_t b) { return static_cast<float>(a + rnd(b - a)) + 0.25f; }; // edges off the pixel centres
    if (one_in(3)) s.vp = {whole(0, 20), whole(0, 20), whole(60, 100), whole(40, 70), 0, 1};
    if ((k == Kind::kFill || k == Kind::kClip || k == Kind::kStyle) && one_in(4)) // far larger than the target
        s.vp = {-whole(0, 9000), -whole(0, 9000), whole(3000, 12000), whole(3000, 12000), 0, 1};
    if (rnd(2)) s.vp.y += s.vp.h, s.vp.h = -s.vp.h;
    s.depth = rnd(2);
    const uint32_t n = s.prim == PipePrim::kPolygon ? 4 + rnd(4) : 12;
    for (uint32_t i = 0; i < n; ++i) {
        Vtx x{};
        rand4(x.pos, -1.5f, 1.5f, 3), x.pos[3] = 1;
        rand4(x.nrm, -1, 1, 3), rand4(x.col, 0, 1), rand4(x.sec, 0, 1, 3), x.fog = frnd(0, 10);
        for (auto& t : x.tc) rand4(t, -1, 1, 3), t[3] = 1;
        s.v.push_back(x);
    }
    if (s.prim >= PipePrim::kQuads) { // planar and convex, without the depth test as they overlap
        s.depth = false;
        for (uint32_t i = 0; i < n; ++i) {
            Vtx& x = s.v[i];
            x.pos[2] = 0.2f;
            if (s.prim == PipePrim::kPolygon) x.pos[0] = 1.4f * std::cos(6.28318f * i / n), x.pos[1] = 1.2f * std::sin(6.28318f * i / n);
            else if (s.prim == PipePrim::kQuads) x.pos[0] = -1.4f + 1.0f * (i / 4) + (i % 4 == 1 || i % 4 == 2 ? 0.8f : 0), x.pos[1] = i % 4 >= 2 ? 1.2f : -1.1f;
            else x.pos[0] = -1.4f + 0.5f * (i / 2), x.pos[1] = i & 1 ? -1.2f : 1.1f;
        }
    }
    if (rnd(2)) {
        s.index_bytes = 1u << rnd(3), s.restart = rnd(2);
        for (uint32_t i = 0; i < n + rnd(8); ++i) s.idx.push_back(s.prim >= PipePrim::kQuads ? i % n : s.restart && one_in(6) ? 0xffffffff : rnd(n));
    }
    if (k == Kind::kClip)
        for (uint32_t i = 0; i < 8; ++i)
            if (one_in(3)) rand4(f.clip[i], -1, 1, 3), f.clip[i][3] = frnd(0, 2), s.rs.clip_mask |= 1u << i;
    if (k == Kind::kStyle) {
        s.rs.cull = static_cast<abi::PipeCull>(rnd(4) ? rnd(3) : 3);
        s.rs.poly_front = static_cast<abi::PipePolyMode>(rnd(3)), s.rs.poly_back = static_cast<abi::PipePolyMode>(rnd(3));
        s.rs.flags |= rnd(8) << 1, s.rs.offset_factor = frnd(-2, 2), s.rs.offset_units = frnd(-4, 4);
        s.rs.line_width = static_cast<float>(1 + rnd(3)), s.rs.point_size = static_cast<float>(1 + rnd(6));
        s.edges = rnd(2);
        for (uint32_t i = 0; i < n; ++i) s.edge.push_back(static_cast<uint8_t>(rnd(2)));
        s.edge.resize((n + 3) & ~3u);
    }
    if (k == Kind::kLine) {
        s.rs.line_width = rnd(2) ? 1.0f : frnd(0.5f, 7);
        // The software pipe counts the rounded length of a segment, not its pixels, and from outside the view where GL
        // clips first; the mock card interpolates colours with perspective in every dash: single flat lines inside
        // with ends away from pixel centres, where the different moves of the ends decide about the first pixel
        if (rnd(2)) {
            s.prim = PipePrim::kLines, f.modelview = f.projection = {}, s.vp = {0, 0, kW, kH, 0, 1}, s.rs.flags |= abi::kPipeRsFlatShade;
            for (Vtx& x : s.v) {
                x.pos[0] = (static_cast<float>(rnd(kW - 1)) + 0.5f + frnd(0.1f, 0.9f)) / kW * 2 - 1, x.pos[2] *= 0.5f;
                x.pos[1] = (static_cast<float>(rnd(kH - 1)) + 0.5f + frnd(0.1f, 0.9f)) / kH * 2 - 1;
            }
            s.rs.flags |= abi::kPipeRsLineStipple, s.rs.line_factor = static_cast<uint16_t>(1 + rnd(5)), s.rs.line_pattern = static_cast<uint16_t>(rnd(65536));
        }
    }
    // Coincident surfaces and edges leave the depth test to rounding: only for filled triangles that occur once
    s.depth = s.depth && !s.index_bytes && k != Kind::kStyle;
    if (k == Kind::kPoint) {
        s.rs.point_size = frnd(0.5f, 12);
        if (rnd(2)) f.point_atten[0] = frnd(0, 1), f.point_atten[1] = frnd(0, 0.3f), f.point_atten[2] = frnd(0, 0.1f), f.point_min = 1, f.point_max = frnd(4, 12);
        f.point_max = std::min(f.point_max, 64.0f);
    }
    if (k == Kind::kLight) random_lighting(f), s.rs.flags |= rnd(2) ? abi::kPipeRsTwoSide : 0;
    if (k == Kind::kTexture || k == Kind::kFragment) {
        s.units = k == Kind::kTexture ? 1 + rnd(3) : rnd(2);
        random_texturing(f, s.units);
    }
    if (k == Kind::kFragment) random_fragment(f);
    return s;
}

struct Diff {
    uint32_t off = 0, cover = 0; // pixels that differ, pixels drawn by either
    uint32_t moved = 0;          // differing ones with the colour of a pixel beside them in the other image
    int worst = 0;
};
static int distance(uint32_t x, uint32_t y) {
    int w = 0;
    for (int c = 0; c < 32; c += 8) w = std::max(w, std::abs(static_cast<int>(x >> c & 255) - static_cast<int>(y >> c & 255)));
    return w;
}
static Diff compare(const uint8_t* a, const uint8_t* b, int tolerance) {
    const uint32_t bg = 0xff1a334d;
    Diff d;
    auto beside = [&](const uint8_t* p, uint32_t i, uint32_t v) {
        const uint32_t x = i % kW, y = i / kW;
        uint32_t n[4] = {bg, bg, bg, bg};
        if (x) memcpy(&n[0], p + i * 4 - 4, 4);
        if (x + 1 < kW) memcpy(&n[1], p + i * 4 + 4, 4);
        if (y) memcpy(&n[2], p + (i - kW) * 4, 4);
        if (y + 1 < kH) memcpy(&n[3], p + (i + kW) * 4, 4);
        return v == bg || std::any_of(n, n + 4, [&](uint32_t o) { return o != bg && distance(o, v) <= 2 * tolerance; });
    };
    for (uint32_t i = 0; i < kW * kH; ++i) {
        uint32_t x, y;
        memcpy(&x, a + i * 4, 4), memcpy(&y, b + i * 4, 4);
        if (x != bg || y != bg) ++d.cover;
        const int w = distance(x, y);
        d.worst = std::max(d.worst, w), d.off += w > tolerance;
        d.moved += w > tolerance && beside(b, i, x) && beside(a, i, y);
    }
    return d;
}
static void dump(const char* name, const uint8_t* p) {
    FILE* f = fopen(name, "wb");
    if (!f) return;
    fprintf(f, "P6\n%u %u\n255\n", kW, kH);
    for (uint32_t i = 0; i < kW * kH; ++i) fputc(p[i * 4 + 2], f), fputc(p[i * 4 + 1], f), fputc(p[i * 4], f);
    fclose(f);
}

static void test_images(const Objects& fo, const Objects& ro, uint32_t rounds, const char* out) {
    for (int k = 0; k < static_cast<int>(Kind::kCount); ++k) {
        uint64_t off = 0, cover = 0, empty = 0;
        uint32_t bad = 0;
        double worst = 0;
        for (uint32_t r = 0; r < rounds; ++r) {
            const uint64_t seed = g_seed;
            const Scene s = random_scene(static_cast<Kind>(k));
            const auto prog = build(vertex_glsl(s.ff, s.rs, s.units), fragment_glsl(s.ff, s.units));
            emit_scene(g_fix, fo, s, true, nullptr), emit_scene(g_ref, ro, s, false, prog.get());
            const int32_t a = g_fix.submit(), b = g_ref.submit();
            if (!check(!a && !b, "%s %u: status %d, reference %d", kKindName[k], r, a, b)) continue;
            gpusrv::BoView fv, rv;
            const uint8_t *fp = g_fix.peek(fo.color, fv), *rp = g_ref.peek(ro.color, rv);
            const Diff d = compare(fp, rp, 8);
            off += d.off, cover += d.cover, empty += !d.cover;
            const double share = d.cover ? static_cast<double>(d.off) / d.cover : 0;
            worst = std::max(worst, share);
            // Ends of lines are moved by 1/16 pixel, by 1/256 in the software pipe: one end in eight gains or loses a
            // pixel over the width, and the steps of a line move together. A row or column of a point hangs on rounding its
            // position to 1/256.
            const auto kind = static_cast<Kind>(k);
            const bool lines = kind == Kind::kLine || kind == Kind::kStyle;
            const uint32_t edge = (lines ? 8 * static_cast<uint32_t>(s.rs.line_width + 1) : 0) + (kind == Kind::kPoint || kind == Kind::kStyle ? 24 : 0);
            // vertex alpha has 8 bits: the outline of an alpha test moves
            const bool alpha = s.ff.alpha_func != abi::PipeCompare::kAlways;
            const uint32_t steps = kind == Kind::kLine ? std::min(d.moved, d.cover / 8) : 0;
            const bool ok = d.off <= 6 + d.cover / (alpha ? 20 : 50) + edge + steps;
            bad += !ok;
            if (!check(ok, "%s %u (seed %llu, primitive %u): %u of %u pixels differ, by up to %d", kKindName[k], r, static_cast<unsigned long long>(seed),
                       static_cast<uint32_t>(s.prim), d.off, d.cover, d.worst) && out && bad <= 3) {
                const std::string n = std::string(out) + "/" + std::to_string(k) + "_" + std::to_string(r);
                dump((n + "_fixed.ppm").c_str(), fp), dump((n + "_ref.ppm").c_str(), rp);
                printf("  flags %x, index bytes %u, restart %d, depth %d, units %u, width %g, pattern %04x times %u, alpha function %u\n", s.rs.flags, s.index_bytes,
                       s.restart, s.depth, s.units, s.rs.line_width, s.rs.line_pattern, s.rs.line_factor, static_cast<uint32_t>(s.ff.alpha_func));
                printf("%s%s", vertex_glsl(s.ff, s.rs, s.units).c_str(), fragment_glsl(s.ff, s.units).c_str());
            }
        }
        printf("images, %s: %u scenes (%llu empty), %llu of %llu drawn pixels differ by more than 8/255, %u scenes over the limit\n", kKindName[k], rounds,
               static_cast<unsigned long long>(empty), static_cast<unsigned long long>(off), static_cast<unsigned long long>(cover), bad);
    }
}

// The pattern runs on over the pixels of a strip, whatever the fractions of its vertices are
static void test_stipple(const Objects& o, uint32_t rounds) {
    for (uint32_t r = 0; r < rounds; ++r) {
        Scene s;
        plain_env(s.ff);
        s.prim = PipePrim::kLineStrip, s.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsLineStipple;
        s.rs.line_factor = static_cast<uint16_t>(1 + rnd(4)), s.rs.line_pattern = static_cast<uint16_t>(1 + rnd(65535));
        const bool up = rnd(2), back = rnd(2);
        const uint32_t size = up ? kH : kW;
        float x = frnd(1, 8), first = x;
        for (int i = 0; i < 6; ++i, x += frnd(0.1f, 16)) {
            // the rasterizer's rounding to 1/256 decides about a centre that close to the moved vertex
            while (std::fabs(x - 0.0625f - std::floor(x - 0.0625f) - 0.5f) < 0.005f || std::fabs(x + 0.0625f - std::floor(x + 0.0625f) - 0.5f) < 0.005f) x += 0.01f;
            Vtx v{};
            const float at = back ? static_cast<float>(size) - x : x, win[2] = {up ? 20.3f : at, up ? at : 20.3f};
            v.pos[0] = win[0] / kW * 2 - 1, v.pos[1] = win[1] / kH * 2 - 1, v.pos[3] = 1;
            for (float& c : v.col) c = 1;
            s.v.push_back(v), first = i ? first : at;
        }
        emit_scene(g_fix, o, s, true, nullptr);
        if (!check(!g_fix.submit(), "stipple %u", r)) continue;
        gpusrv::BoView bv;
        const auto* p = reinterpret_cast<const uint32_t*>(g_fix.peek(o.color, bv));
        const float last = up ? (s.v.back().pos[1] + 1) / 2 * kH : (s.v.back().pos[0] + 1) / 2 * kW;
        const float lo = std::min(first, last), hi = std::max(first, last);
        bool ok = true;
        uint32_t n = 0;
        for (uint32_t i = 0; i < size; ++i) {
            const uint32_t k = back ? size - 1 - i : i;
            const float c = static_cast<float>(k) + 0.5f;
            if (std::fabs(c - lo) < 0.08f || std::fabs(c - hi) < 0.08f) { // an end on a centre
                ok = true, n = ~0u;
                break;
            }
            const bool in = c > lo && c < hi, set = p[up ? k * kW + 20 : 20 * kW + k] == 0xffffffff;
            ok &= set == (in && (s.rs.line_pattern >> (n / s.rs.line_factor & 15) & 1));
            n += in;
        }
        if (n != ~0u) check(ok, "stipple %u: pattern %04x times %u breaks", r, s.rs.line_pattern, s.rs.line_factor);
    }
    printf("stipple: the pattern of %u strips runs on across their vertices\n", rounds);
}

// Depth offsets against GL 2.1 section 3.5.5
static void test_offset(const Objects& o, uint32_t rounds) {
    double worst = 0;
    g_raster = false, g_record = true;
    for (uint32_t r = 0; r < rounds; ++r) {
        Scene s;
        plain_env(s.ff);
        s.rs.flags = abi::kPipeRsFrontCcw | abi::kPipeRsOffsetFill, s.rs.offset_factor = frnd(-3, 3), s.rs.offset_units = frnd(-500, 500);
        double w[3][3];
        for (auto& p : w) {
            Vtx v{};
            rand4(v.pos, -0.5f, 0.5f, 3), v.pos[3] = 1;
            s.v.push_back(v);
            p[0] = (v.pos[0] + 1.0) * kW / 2, p[1] = (v.pos[1] + 1.0) * kH / 2, p[2] = (v.pos[2] + 1.0) / 2;
        }
        const double ax = w[1][0] - w[0][0], ay = w[1][1] - w[0][1], az = w[1][2] - w[0][2], bx = w[2][0] - w[0][0], by = w[2][1] - w[0][1], bz = w[2][2] - w[0][2];
        const double det = ax * by - bx * ay;
        if (std::fabs(det) < 50) continue;
        const double m = std::max(std::fabs((az * by - bz * ay) / det), std::fabs((bz * ax - az * bx) / det));
        const double off = m * s.rs.offset_factor + 2.0 / (1 << 24) * s.rs.offset_units;
        g_verts.clear(), emit_scene(g_fix, o, s, true, nullptr);
        if (!check(!g_fix.submit() && g_verts.size() == 18, "offset %u", r)) continue;
        for (int i = 0; i < 3; ++i) {
            const double z = std::min(std::max(w[i][2] + off, 0.0), 1.0), e = std::fabs(g_verts[static_cast<size_t>(i) * 6 + 2] - z);
            worst = std::max(worst, e), check(e < 1e-6, "offset %u: depth %g, not %g", r, g_verts[static_cast<size_t>(i) * 6 + 2], z);
        }
    }
    g_raster = true, g_record = false;
    printf("offset: %u triangles, largest error of depth %.2g\n", rounds, worst);
}

// Coordinates stay in the range tnl.h documents for any size of points and lines and any viewport
static void test_range(const Objects& o, uint32_t rounds) {
    float far_fill = 0, far_line = 0, far_point = 0;
    g_raster = false, g_record = true;
    for (uint32_t r = 0; r < rounds; ++r) {
        Scene s;
        plain_env(s.ff);
        static const float kSizes[] = {0.0f, 1e-30f, 1.0f, 64.0f, 2048.0f, 5000.0f, 1e30f, 3e38f};
        auto size = [] { return kSizes[rnd(8)]; };
        s.ff.point_min = size(), s.ff.point_max = size();
        for (float& a : s.ff.point_atten) a = size();
        s.rs.point_size = size(), s.rs.line_width = size();
        s.rs.flags = (rnd(2) ? abi::kPipeRsPointSprite : 0) | (rnd(2) ? abi::kPipeRsFrontCcw : 0);
        static const float kPlaces[] = {0, 0, 0, 50, -50, 5000, -5000, 1e30f};
        static const float kExtents[] = {kW, kH, 0, 1e-30f, -96, 8192, -40000, 1e30f};
        s.vp = {kPlaces[rnd(8)], kPlaces[rnd(8)], kExtents[rnd(8)], kExtents[rnd(8)], 0, 1};
        const uint32_t kind = rnd(3); // filled, lines, points
        s.rs.poly_front = s.rs.poly_back = static_cast<abi::PipePolyMode>(rnd(2) ? kind : 0);
        s.prim = kind && s.rs.poly_front == abi::PipePolyMode::kFill ? kind == 1 ? PipePrim::kLines : PipePrim::kPoints : PipePrim::kTriangles;
        for (uint32_t i = 0; i < 36; ++i) {
            Vtx v{};
            rand4(v.pos, -1.5f, 1.5f), v.pos[3] = one_in(8) ? 0.0f : std::fabs(v.pos[3]);
            if (one_in(8)) v.pos[rnd(3)] *= 1e30f;
            s.v.push_back(v);
        }
        g_verts.clear(), g_line_batches = kind == 1;
        emit_scene(g_fix, o, s, true, nullptr);
        check(!g_fix.submit(), "range %u", r);
        float& worst = kind == 0 ? far_fill : kind == 1 ? far_line : far_point;
        for (size_t i = 0; i + 5 < g_verts.size(); i += g_stride)
            worst = std::max({worst, -g_verts[i], -g_verts[i + 1], g_verts[i] - static_cast<float>(kW), g_verts[i + 1] - static_cast<float>(kH)});
    }
    g_raster = true, g_record = g_line_batches = false;
    check(far_point > 2040 && far_point <= 2049 && far_line > 1050 && far_line <= 1057, "points reach %g pixels, lines %g", far_point, far_line);
    printf("range: filled polygons, lines and points reach %g, %g and %g pixels beyond the target\n", far_fill, far_line, far_point);
}

// --- 3: draws in parts ---

static void test_slices(const Objects& o, uint32_t rounds) {
    uint64_t parts = 0;
    for (uint32_t r = 0; r < rounds; ++r) {
        const Scene s = random_scene(static_cast<Kind>(rnd(static_cast<uint32_t>(Kind::kCount))));
        P::State st;
        st.ff = &s.ff, st.rs = s.rs, st.vp = s.vp, st.nattrib = 7;
        st.vb[0] = {{reinterpret_cast<uintptr_t>(s.v.data()), s.v.size() * sizeof(Vtx)}, sizeof(Vtx), 0};
        static const uint32_t kLoc[][2] = {{0, 0}, {2, 16}, {3, 28}, {4, 44}, {5, 56}, {8, 60}, {9, 76}};
        for (uint32_t i = 0; i < 7; ++i)
            st.attrib[i] = {static_cast<uint8_t>(kLoc[i][0]), 0, kLoc[i][0] == 5 ? PipeFmt::kR32Float : kLoc[i][0] == 2 || kLoc[i][0] == 4 ? PipeFmt::kR32G32B32Float : PipeFmt::kR32G32B32A32Float, kLoc[i][1]};
        for (uint32_t u = 0; u < 2; ++u)
            if (s.units >> u & 1) st.tex[1][u].tex.fmt = PipeFmt::kB8G8R8A8Unorm;
        std::vector<uint8_t> ib(s.idx.size() * s.index_bytes);
        for (size_t i = 0; i < s.idx.size(); ++i) memcpy(&ib[i * s.index_bytes], &s.idx[i], s.index_bytes);
        st.ib.mem = {reinterpret_cast<uintptr_t>(ib.data()), ib.size()}, st.ib.index_bytes = s.index_bytes, st.ib.restart = s.restart;
        if (s.edges) st.edge.mem = {reinterpret_cast<uintptr_t>(s.edge.data()), s.edge.size()}, st.edge.stride = 1, st.edge.on = true;
        P::Draw d;
        d.prim = s.prim, d.indexed = s.index_bytes, d.first = 0, d.count = static_cast<uint32_t>(s.index_bytes ? s.idx.size() : s.v.size()), d.instances = 1 + rnd(3);
        g_raster = false, g_record = true;
        std::vector<float> whole;
        for (int pass = 0; pass < 2; ++pass) {
            fb::tnl::Cursor at;
            g_verts.clear();
            fb::tnl::Result res = fb::tnl::Result::kMore;
            for (uint32_t n = 0; res == fb::tnl::Result::kMore && n < 1000; ++n) {
                uint32_t budget = pass ? rnd(6) : ~0u;
                res = fb::tnl::draw(&g_card, st, d, at, budget), parts += static_cast<uint32_t>(pass);
            }
            check(res == fb::tnl::Result::kDone, "slices %u: result %d", r, static_cast<int>(res));
            if (!pass) whole = g_verts;
        }
        check(whole.size() == g_verts.size() && (whole.empty() || !memcmp(whole.data(), g_verts.data(), whole.size() * 4)), "slices %u: other triangles", r);
        g_raster = true, g_record = false;
    }
    printf("slices: %u draws in %llu parts give the same triangles\n", rounds, static_cast<unsigned long long>(parts));

    // Through the server: a long draw lets another client in, requests of one client keep their order
    Scene s;
    plain_env(s.ff);
    s.ff.modelview = translate(0, 0, -3), s.ff.projection = frustum(0.5f, 0.4f, 0.7f, 20), s.prim = PipePrim::kTriangles, s.index_bytes = 4;
    for (int i = 0; i < 64; ++i) {
        Vtx x{};
        rand4(x.pos, -1, 1, 3), x.pos[3] = 1, rand4(x.col, 0, 1);
        s.v.push_back(x);
    }
    for (int i = 0; i < 100002; ++i) s.idx.push_back(rnd(64));
    g_raster = false, g_batches = g_max_batch = 0;
    emit_scene(g_fix, o, s, true, nullptr);
    g_fix.cmd(GpuCmdOp::kFillRect).u(0).u(0).u(0).u(1).u(1).u(0x123456); // after the draw
    mock::g_kernel.order.clear(), mock::g_kernel.polls = 0;
    g_fix.begin_submit();
    while ([] { std::lock_guard<std::mutex> l(mock::g_kernel.m); return !mock::g_kernel.polls && !g_fix.req.done; }()) std::this_thread::yield();
    g_ref.cmd(GpuCmdOp::kNop);
    check(!g_ref.submit(), "second client");
    const bool first = [] { std::lock_guard<std::mutex> l(mock::g_kernel.m); return mock::g_kernel.order.size() == 1 && mock::g_kernel.order[0] == g_ref.pid; }();
    memset(g_fix.mem(), 0xff, 8192); // the server must not read the stream again
    check(!g_fix.end_submit(), "long draw");
    check(first, "the second client waited for the whole draw");
    check(mock::g_kernel.polls >= 100002 / 4096 - 1, "%u turns", mock::g_kernel.polls);
    check((g_vram[0] & 0xffffff) == 0x123456, "command after the draw");
    check(g_fix.read_resp().fence_seq != 0 && !g_fix.resp.status, "response of the long draw");
    printf("fairness: a draw of 100002 indices took %u turns and %u batches of up to %u vertices, the other client was answered meanwhile\n",
           mock::g_kernel.polls, g_batches, g_max_batch);

    // Two clients of the card share it, and one that exits in the middle of a draw leaves nothing behind
    Client other(12);
    other.caps(abi::kPipeCapsFixed);
    emit_scene(g_fix, o, s, true, nullptr);
    g_fix.begin_submit();
    mock::Request bye;
    mock::g_kernel.post(bye, 12, abi::OpCode::kClose, 0, 0);
    mock::g_kernel.wait(bye);
    check(!g_fix.end_submit(), "draw while another client leaves");
    Client gone(13);
    gone.caps(abi::kPipeCapsFixed);
    std::vector<uint32_t> img[2] = {std::vector<uint32_t>(4096), std::vector<uint32_t>(4096)};
    const Objects go = make_objects(gone, img);
    emit_scene(gone, go, s, true, nullptr);
    gone.begin_submit();
    mock::g_kernel.post(bye, 13, abi::OpCode::kClose, 0, 0);
    mock::g_kernel.wait(bye);
    g_fix.cmd(GpuCmdOp::kNop);
    check(!g_fix.submit(), "after a client left during its draw");
    {
        std::lock_guard<std::mutex> l(mock::g_kernel.m);
        mock::g_kernel.open.clear(); // the kernel ends the requests of a dead client
    }
    g_raster = true;
}

// --- 4: validation ---

static void test_validation(const Objects& o, uint32_t rounds) {
    Client& c = g_fix;
    const float inf = INFINITY, nan = NAN;
    auto refused = [&](const char* what) { check(c.submit() == abi::kErrInval, "accepted: %s", what); };
    P::Fixed f;
    P::Mat4 m;
    c.cmd(GpuCmdOp::kPipeSetMatrix).u(10).raw(m), refused("matrix of unit 8");
    c.cmd(GpuCmdOp::kPipeSetMatrix).u(0).f(m.m, 15), refused("short matrix");
    m.m[7] = nan, c.cmd(GpuCmdOp::kPipeSetMatrix).u(0).raw(m), refused("NaN in a matrix");
    m.m[7] = inf, c.cmd(GpuCmdOp::kPipeSetMatrix).u(0).raw(m), refused("infinity in a matrix");
    c.cmd(GpuCmdOp::kPipeSetClipPlane).u(8).f(f.clip[0], 4), refused("clip plane 8");
    c.cmd(GpuCmdOp::kPipeSetClipPlane).u(0).f(f.clip[0], 3), refused("short clip plane");
    auto lighting = [&] { c.cmd(GpuCmdOp::kPipeSetLighting).u(f.light_flags).u(f.track).f(f.ambient, 4).raw(f.mat[0]).raw(f.mat[1]); };
    f.light_flags = 32, lighting(), refused("unknown lighting flag"), f.light_flags = 0;
    f.track = abi::kPipeMatVertex << abi::kPipeMatSlots, lighting(), refused("unknown material member"), f.track = 0;
    f.mat[1].shininess = 129, lighting(), refused("shininess 129"), f.mat[1].shininess = 0;
    f.mat[0].emission[3] = nan, lighting(), refused("NaN in a material"), f.mat[0].emission[3] = 0;
    auto light = [&](uint32_t i, uint32_t on) { c.cmd(GpuCmdOp::kPipeSetLight).u(i).u(on).raw(f.light[0]); };
    light(8, 1), refused("light 8"), light(0, 2), refused("light enable 2");
    f.light[0].spot_cos = 1.5f, light(0, 1), refused("cosine 1.5"), f.light[0].spot_cos = -1;
    f.light[0].attenuation[1] = -1, light(0, 1), refused("negative attenuation"), f.light[0].attenuation[1] = 0;
    abi::PipeTexEnv e{};
    for (uint32_t i = 0; i < 3; ++i) e.operand_a[i] = 2;
    auto env = [&](uint32_t unit, uint32_t flags) { c.cmd(GpuCmdOp::kPipeSetTexEnv).u(unit).u(flags).raw(e); };
    env(2, 1), refused("unit 2 of 2"), env(0, 4), refused("unknown unit flag");
    e.op_rgb = 8, env(0, 1), refused("combiner 8"), e.op_rgb = 0, e.op_a = 6, env(0, 1), refused("dot product in alpha"), e.op_a = 0;
    e.src_rgb[1] = 4, env(0, 1), refused("source 4"), e.src_rgb[1] = 16, env(0, 1), refused("source 16"), e.src_rgb[1] = 0;
    e.operand_a[2] = 0, env(0, 1), refused("colour operand in alpha"), e.operand_a[2] = 2, e.shift_rgb = 3, env(0, 1), refused("shift 3"), e.shift_rgb = 0;
    auto gen = [&](uint32_t unit, uint32_t modes) { c.cmd(GpuCmdOp::kPipeSetTexGen).u(unit).u(modes).f(f.unit[0].plane[0], 16); };
    gen(2, 0), refused("coordinates of unit 2"), gen(0, 6), refused("generation 6"), gen(0, 3u << 16), refused("sphere map for r"), gen(0, 4u << 24), refused("reflection for q");
    auto frag = [&](uint32_t flags, uint32_t fog, float density, uint32_t func, float ref) {
        c.cmd(GpuCmdOp::kPipeSetFragment).u(flags).u(fog).f(0).f(0).f(0).f(density).f(0).f(1).u(func).f(ref);
    };
    frag(4, 0, 1, 7, 0), refused("unknown fragment flag"), frag(0, 4, 1, 7, 0), refused("fog 4"), frag(0, 1, -1, 7, 0), refused("negative density");
    frag(0, 0, 1, 8, 0), refused("alpha function 8"), frag(0, 0, 1, 7, nan), refused("NaN reference");
    c.cmd(GpuCmdOp::kPipeSetPoint).f(-1).f(1).f(1).f(0).f(0), refused("negative point size");
    c.cmd(GpuCmdOp::kPipeSetPoint).f(0).f(1).f(1).f(inf).f(0), refused("infinite attenuation");
    c.cmd(GpuCmdOp::kPipeDispatch).u(1).u(1).u(1), check(c.submit() < 0, "accepted a dispatch");
    c.cmd(GpuCmdOp::kPipeBindShaders).u(0).u(0), check(c.submit() < 0, "accepted shaders");
    c.cmd(GpuCmdOp::kPipeQueryBegin).u(1).u(0).u(0), check(c.submit() < 0, "accepted a sample query");
    c.cmd(GpuCmdOp::kPipeQueryBegin).u(1).u(1).u(0), check(!c.submit(), "refused a timer query");
    c.cmd(GpuCmdOp::kPipeQueryEnd).u(1), c.cmd(GpuCmdOp::kPipeQueryDestroy).u(1), check(!c.submit(), "refused the end of a query");
    m = {}, g_ref.cmd(GpuCmdOp::kPipeSetMatrix).u(0).raw(m), check(g_ref.submit() == abi::kErrNotImpl, "fixed-function state on the software pipe");
    check(!c.create(abi::kGemFlagTexture, 64, 64, PipeFmt::kR32G32B32A32Float), "created a texture the card cannot sample");

    // Any words: no state may break a later draw
    uint32_t accepted = 0;
    for (uint32_t r = 0; r < rounds; ++r) {
        const uint32_t op = 0x0225 + rnd(8), words = 1 + rnd(45);
        std::vector<uint32_t> w = {op | words << 16};
        for (uint32_t i = 1; i < words; ++i) {
            const uint32_t k = rnd(10);
            w.push_back(i < 3 && k < 8 ? rnd(i == 1 ? 9 : 4) : k < 6 ? gpu::fmath::bits(frnd(-3, 3)) : k < 8 ? rnd(8) : k == 8 ? gpu::fmath::bits(frnd(-1, 1) * 1e30f) : rnd(0x7fffffff) * 2);
        }
        c.cs.insert(c.cs.end(), w.begin(), w.end());
        accepted += !c.submit();
        if (r % 8) continue;
        g_raster = false;
        emit_attribs(c, 3);
        for (uint32_t u = 0; u < 2; ++u) c.cmd(GpuCmdOp::kPipeSetTexture).u(1).u(u).u(o.tex[u]).u(static_cast<uint32_t>(abi::PipeTexTarget::k2D)).u(0x03020100).u(0).u(0);
        c.cmd(GpuCmdOp::kPipeSetRaster).u(rnd(1u << 16)).u(rnd(4)).u(rnd(3)).u(rnd(3)).f(1).f(1).f(0).f(frnd(0, 8)).f(frnd(0, 8)).u(rnd(256));
        c.cmd(GpuCmdOp::kPipeDraw).u(rnd(10)).u(rnd(100)).u(1 + rnd(40)).u(1).u(0);
        check(!c.submit(), "draw after random state %u", r);
        c.cmd(GpuCmdOp::kPipeDraw).u(rnd(10)).u(0xfffffff0).u(40).u(1).u(0); // past the buffer
        check(!c.submit(), "draw past the buffer %u", r);
        g_raster = true;
    }
    printf("validation: %u of %u random commands accepted, draws after them keep their invariants\n", accepted, rounds);
}

// --- 5: copies ---

static void test_copies(const Objects& o) {
    Client& c = g_fix;
    const uint32_t a = c.create(abi::kGemFlagTexture, 64, 48, PipeFmt::kB8G8R8A8Unorm), b = c.create(abi::kGemFlagTexture, 64, 48, PipeFmt::kB5G6R5Unorm);
    const uint32_t buf = c.create(abi::kGemFlagBuffer, 64 * 48 * 4);
    std::vector<uint32_t> px(64 * 48);
    for (uint32_t& p : px) p = rnd(0x7fffffff) | 0xff000000;
    {
        Client::Cmd w = c.cmd(GpuCmdOp::kTexWrite);
        w.u(a).u(0).u(0).u(0).u(0).u(64).u(48);
        for (uint32_t p : px) w.u(p);
    }
    c.cmd(GpuCmdOp::kPipeCopyTexBuffer).u(abi::kPipeCopyToBuffer).u(a).u(0).u(0).u(0).u(0).u(64).u(48).u(1).u(buf).u(0).u(256).u(0);
    check(!c.submit(), "texture to buffer");
    gpusrv::BoView v;
    check(!memcmp(c.peek(buf, v), px.data(), px.size() * 4), "texture read back");
    check(!v.in_vram, "buffers of a fixed-function client are in system memory");
    // mirrored in y with a clip: the driver does rows
    auto region = [&](uint32_t dst, uint32_t src, int dx0, int dy0, int dx1, int dy1, int sx0, int sy0, int sx1, int sy1, uint32_t filter) {
        Client::Cmd r = c.cmd(GpuCmdOp::kPipeBlitRegion);
        r.u(dst).u(0).u(0).u(src).u(0).u(0);
        for (int i : {dx0, dy0, dx1, dy1, sx0, sy0, sx1, sy1}) r.u(static_cast<uint32_t>(i));
        r.u(0).u(0).u(64).u(48).u(abi::kPipeBlitColor).u(filter);
    };
    const uint32_t a2 = c.create(abi::kGemFlagTexture, 64, 48, PipeFmt::kB8G8R8A8Unorm);
    region(a2, a, 0, 48, 64, 0, 0, 0, 64, 48, 0);
    check(!c.submit(), "mirrored blit");
    bool ok = true;
    const auto* q = reinterpret_cast<const uint32_t*>(c.peek(a2, v));
    for (uint32_t y = 0; y < 48; ++y) ok &= !memcmp(q + y * 64, &px[(47 - y) * 64], 256);
    check(ok, "mirrored rows");
    region(a2, a, 64, 0, 0, 48, 0, 0, 64, 48, 0); // x mirrored: the CPU path
    check(!c.submit(), "blit mirrored in x");
    ok = true, q = reinterpret_cast<const uint32_t*>(c.peek(a2, v));
    for (uint32_t i = 0; i < 64 * 48; ++i) ok &= q[i] == px[i / 64 * 64 + 63 - i % 64];
    check(ok, "columns mirrored");
    region(b, a, 0, 0, 64, 48, 0, 0, 64, 48, 0); // conversion
    check(!c.submit(), "converting blit");
    const auto* h = reinterpret_cast<const uint16_t*>(c.peek(b, v));
    int worst = 0;
    for (uint32_t i = 0; i < 64 * 48; ++i)
        worst = std::max({worst, std::abs(static_cast<int>(h[i] >> 11) * 255 / 31 - static_cast<int>(px[i] >> 16 & 255)), std::abs(static_cast<int>(h[i] >> 5 & 63) * 255 / 63 - static_cast<int>(px[i] >> 8 & 255)),
                          std::abs(static_cast<int>(h[i] & 31) * 255 / 31 - static_cast<int>(px[i] & 255))});
    check(worst <= 5, "conversion to 565 off by %d", worst);
    region(a2, a, 10, 10, 10 + 32, 10 + 24, 0, 0, 64, 48, 1); // halved, linear: the mean of 2x2 texels
    region(a2, a, 200, 200, 264, 248, 0, 0, 64, 48, 0);       // outside
    check(!c.submit(), "scaling blit");
    q = reinterpret_cast<const uint32_t*>(c.peek(a2, v));
    worst = 0;
    for (uint32_t y = 0; y < 24; ++y)
        for (uint32_t x = 0; x < 32; ++x)
            for (int s = 0; s < 24; s += 8) {
                int mean = 0;
                for (int k = 0; k < 4; ++k) mean += static_cast<int>(px[(y * 2 + k / 2) * 64 + x * 2 + (k & 1)] >> s & 255);
                worst = std::max(worst, std::abs(static_cast<int>(q[(y + 10) * 64 + x + 10] >> s & 255) - mean / 4));
            }
    check(worst <= 2, "scaled blit off by %d", worst);
    for (uint32_t h2 : {a, b, a2, buf}) c.close(h2);
    (void)o;
    printf("copies: uploads, read back, mirrored, converting and scaling blits\n");
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 200;
    if (argc > 2) g_seed = strtoull(argv[2], nullptr, 0);
    const char* out = argc > 3 ? argv[3] : nullptr;
    std::thread(server_main, 0).detach();
    const abi::PipeCaps rc = g_ref.caps(0), fc = g_fix.caps(abi::kPipeCapsFixed);
    check(rc.level == static_cast<uint32_t>(abi::PipeLevel::kSm4), "level %u without the request", rc.level);
    check(fc.level == static_cast<uint32_t>(abi::PipeLevel::kFixed) && fc.size == sizeof(fc) && fc.max_fs_units == 2, "level %u on request", fc.level);
    std::vector<uint32_t> img[2];
    for (int u = 0; u < 2; ++u)
        for (int i = 0; i < 64 * 64; ++i) { // smooth, so that a small error of a coordinate is a small error of colour
            const float x = static_cast<float>(i % 64) * 0.0981748f, y = static_cast<float>(i / 64) * 0.0981748f;
            auto w = [](float v) { return static_cast<uint32_t>(127.5f + 100.0f * v); };
            img[u].push_back(w(std::sin(x + static_cast<float>(u))) << 24 | w(std::cos(y)) << 16 | w(std::sin(x + y)) << 8 | w(std::cos(x - y)));
        }
    const Objects fo = make_objects(g_fix, img), ro = make_objects(g_ref, img);
    if (!g_fail) {
        test_vertices(fo, rounds * 2);
        test_images(fo, ro, rounds, out);
        test_stipple(fo, rounds), test_offset(fo, rounds), test_range(fo, std::max(rounds * 20, 4000u));
        test_slices(fo, rounds);
        test_copies(fo);
        test_validation(fo, rounds * 40);
    }
    if (out) printf("%s", mock::g_kernel.log.c_str());
    printf("FIXED TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0);
}
