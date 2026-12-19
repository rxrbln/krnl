// Host test of the Matrox driver's fixed-function hooks: the registers and vertices it sends to an emulated card give
// the picture the software pipe draws from the same state and triangles
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/matrox-mga/driver.cc"
#include "drivers/matrox-mga/mga_display.cc"
#include "drivers/matrox-mga/mga_2d.cc"
#include "drivers/matrox-mga/mga_3d.cc"
namespace fb { using namespace mga; }
#include "drivers/matrox-mga/test/emu.h"
#include <set>

// The probe, which is not part of this test, refers to these
extern "C" {
char __user_image_end[16];
}
using namespace soft;
namespace i2c {
void udelay(uint32_t) {}
} // namespace i2c

static emu::Card g_emu;
static std::string g_where;

namespace fb::mga {
uint8_t r8(uintptr_t, uintptr_t) { return 0; }
void w8(uintptr_t, uintptr_t, uint8_t) {}
uint32_t r32(uintptr_t, uintptr_t off) { return g_emu.read(static_cast<uint32_t>(off)); }
void w32(uintptr_t, uintptr_t off, uint32_t v) { g_emu.write(static_cast<uint32_t>(off), v); }
} // namespace fb::mga

namespace {

using abi::PipeCompare;
using abi::PipeEnvOp;
using abi::PipeEnvOperand;
using abi::PipeEnvSrc;
using fb::g_mga;

enum CardKind { kG400, kG200, kTrapDma, kTrapMmio, kStorm };
const char* const kName[] = {"G400", "G200", "G200 trapezoids, DMA", "G200 trapezoids, MMIO", "Storm trapezoids"};

std::set<std::string> g_notes;
void on_missing(const fb::FbDev*, const char* mode) { g_notes.insert(mode); }

constexpr uint32_t kDmaBytes = 65536, kW = 320, kH = 200, kColorAt = 1 << 20, kDepthAt = 2 << 20, kTexAt = 4 << 20;
alignas(4096) uint8_t g_dma[kDmaBytes];

void open_card(CardKind k) {
    g_emu.run();
    g_emu = emu::Card{};
    g_emu.chip = k == kG400 ? emu::Card::kG400 : k == kStorm ? emu::Card::kStorm : emu::Card::kG200;
    g_emu.tw_add = k == kG400 ? 11 : k == kG200 ? 28 : 4;
    g_emu.vram.assign(16u << 20, 0), std::fill(g_vram.begin(), g_vram.end(), 0);
    g_emu.dma = g_dma, g_emu.dma_pa = 0x01000000, g_emu.dma_bytes = kDmaBytes;
    g_emu.reg[0x1c1c / 4] = ~0u;
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    fb::MgaDev& m = g_mga;
    m = fb::MgaDev{};
    m.mmio = 0x1000, m.chipset = k == kG400 ? fb::MgaChipset::kG400 : k == kStorm ? fb::MgaChipset::kStorm1064 : fb::MgaChipset::kG200;
    m.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), m.base.vram_bytes = g_emu.vram.size();
    m.base.width = kW, m.base.height = kH, m.base.pitch = kW * 4, m.cur_pitch_px = kW;
    m.base.mode_missing = on_missing;
    m.dma_va = reinterpret_cast<uintptr_t>(g_dma), m.dma_pa = g_emu.dma_pa, m.dma_enabled = k != kTrapMmio;
    // the smallest layout, to see the buffers start again
    m.prim_bytes = 16384, m.warp_ucode_off = 16384, m.vtx_off = 24576, m.vtx_bytes = 40960;
    if (m.dma_enabled) fb::mga_dma_begin(&m);
    check(m.sync_reg == (k == kG400), "%s: DWGSYNC", kName[k]);
    if (k == kG400 || k == kG200) { // microcode of real sizes whose first byte is its number
        std::vector<uint8_t> fw;
        for (uint32_t i = 0; i < (k == kG400 ? 16u : 8u); ++i) {
            const uint32_t n = k == kG400 ? 824 + 32 * i : 1504;
            const uint8_t head[6] = {0, 0, 0, 0, static_cast<uint8_t>(n >> 8), static_cast<uint8_t>(n)};
            fw.insert(fw.end(), head, head + 6), fw.insert(fw.end(), n, static_cast<uint8_t>(i));
            while (fw.size() % 4) fw.push_back(0);
        }
        if (k == kG400 || k == kG200) m.warp_enabled = fb::mga_install_warp(&m, fw.data(), fw.size());
        check(m.warp_enabled && m.warp_pipe_pa[4] && (k == kG200 || m.warp_pipe_pa[5]), "%s: microcode placed", kName[k]);
    }
    fb::mga_init_pipe(m.base);
    fb::mga_init_2d(&m);
}

// The firmware files, where the machine has them
void test_firmware() {
    for (const CardKind k : {kG400, kG200}) {
        FILE* f = fopen(k == kG400 ? "/lib/firmware/matrox/g400_warp.fw" : "/lib/firmware/matrox/g200_warp.fw", "rb");
        if (!f) {
            printf("firmware of %s: not on this machine, skipped\n", kName[k]);
            continue;
        }
        std::vector<uint8_t> fw(65536);
        fw.resize(fread(fw.data(), 1, fw.size(), f)), fclose(f);
        open_card(k);
        fb::MgaDev& m = g_mga;
        for (uint32_t& pa : m.warp_pipe_pa) pa = 0;
        bool ok = fb::mga_install_warp(&m, fw.data(), fw.size());
        for (int i = 0; i < 6; ++i) ok &= (m.warp_pipe_pa[i] != 0) == (k == kG400 || !(i & 1)) && !(m.warp_pipe_pa[i] & 255);
        check(ok, "microcode pipes of %s", kName[k]);
    }
}

// Submissions of a single register each: the buffer has to start again before it reaches the microcode
void test_small_submissions() {
    for (const CardKind k : {kG400, kG200}) {
        open_card(k);
        fb::MgaDev& m = g_mga;
        const std::vector<uint8_t> before(g_dma + m.warp_ucode_off, g_dma + m.vtx_off);
        uint32_t most = 0;
        for (uint32_t i = 0; i < 2000; ++i) {
            fb::mga_emit(&m, fb::kMgaFCol, i);
            fb::mga_dma_kick(&m);
            most = std::max(most, m.prim_tail);
        }
        check(most <= m.prim_bytes, "%s: registers up to %u of %u bytes", kName[k], most, m.prim_bytes);
        check(std::equal(before.begin(), before.end(), g_dma + m.warp_ucode_off), "%s: microcode overwritten", kName[k]);
    }
}

// --- texture environments against the GL formulas ---

double env_gl(const abi::PipeTexEnv& e, int k, const emu::Color* src) { // src: texture, constant, primary, previous
    auto arg = [&](int i) {
        const uint32_t s = k == 3 ? e.src_a[i] : e.src_rgb[i], o = k == 3 ? e.operand_a[i] : e.operand_rgb[i];
        const double v = src[s >= 8 ? 0 : s].c[k == 3 || o >= 2 ? 3 : k];
        return o & 1 ? 1 - v : v;
    };
    const double a = arg(0), b = arg(1), c = arg(2);
    double r = 0;
    switch (static_cast<PipeEnvOp>(k == 3 ? e.op_a : e.op_rgb)) {
    case PipeEnvOp::kReplace: r = a; break;
    case PipeEnvOp::kModulate: r = a * b; break;
    case PipeEnvOp::kAdd: r = a + b; break;
    case PipeEnvOp::kAddSigned: r = a + b - 0.5; break;
    case PipeEnvOp::kInterpolate: r = a * c + b * (1 - c); break;
    case PipeEnvOp::kSubtract: r = a - b; break;
    default: break;
    }
    return emu::sat(r * (1 << (k == 3 ? e.shift_a : e.shift_rgb)));
}

emu::Color random_color() {
    emu::Color c;
    for (double& v : c.c) v = rnd(256) / 255.0;
    return c;
}

P::State* new_state(P::Fixed& f) {
    auto* s = new P::State;
    s->ff = &f;
    return s;
}

struct Coverage {
    uint32_t all = 0, exact = 0;
};
// Every mode with every source and operand on the first unit, and after a random first stage on the second
void test_env(uint32_t rounds) {
    P::Fixed f;
    std::unique_ptr<P::State> st(new_state(f));
    fb::FbDev dev;
    dev.mode_missing = on_missing;
    Coverage cov[2][2][6];
    double worst = 0;
    auto run = [&](uint32_t units, bool rgb, int stage) {
        const abi::PipeTexEnv& e = f.unit[stage].env;
        g_notes.clear();
        const fb::mga::Combine c = fb::mga::combine_g400(&dev, *st, units, true);
        Coverage& v = cov[stage][rgb ? 0 : 1][rgb ? e.op_rgb : e.op_a];
        ++v.all;
        if (!g_notes.empty()) return;
        ++v.exact;
        for (uint32_t i = 0; i < rounds; ++i) {
            const emu::Color t[2] = {random_color(), random_color()}, d = random_color();
            const emu::Color fc = emu::unpack(c.fcol);
            emu::Color want = d;
            for (int s = 0; s < 2; ++s) {
                if (!(units >> s & 1)) continue;
                const emu::Color src[4] = {t[s], emu::unpack(fb::mga::pack_constant(f.unit[s].env.constant)), d, want};
                emu::Color r;
                for (int k = 0; k < 4; ++k) r.c[k] = env_gl(f.unit[s].env, k, src);
                want = r;
            }
            const emu::Color h0 = t[c.unit[0]], h1 = t[c.unit[1]];
            emu::Color got = emu::combine(c.td[0], h0, d, fc, h0, d);
            if (c.stages == 2) got = emu::combine(c.td[1], h1, d, fc, h0, got);
            double err = 0;
            for (int k = 0; k < 4; ++k) err = std::max(err, std::fabs(got.c[k] - want.c[k]));
            worst = std::max(worst, err);
            // GL_BLEND with a gray constant rounds it to 8 bits
            if (err > 1e-6 + (1 << std::max(e.shift_rgb, e.shift_a)) / 255.0) {
                check(false, "G400 stage %d: rgb op %u src %u %u %u operand %u %u %u shift %u, alpha op %u src %u %u operand %u %u shift %u: td %08x %08x fcol %08x, error %g",
                      stage, e.op_rgb, e.src_rgb[0], e.src_rgb[1], e.src_rgb[2], e.operand_rgb[0], e.operand_rgb[1], e.operand_rgb[2], e.shift_rgb, e.op_a,
                      e.src_a[0], e.src_a[1], e.operand_a[0], e.operand_a[1], e.shift_a, c.td[0], c.td[1], c.fcol, err);
                return;
            }
        }
        ++g_pass;
    };
    auto plain = [](abi::PipeTexEnv& e) { // GL_MODULATE
        e = {};
        e.op_rgb = e.op_a = static_cast<uint32_t>(PipeEnvOp::kModulate);
        e.src_rgb[1] = e.src_a[1] = static_cast<uint32_t>(PipeEnvSrc::kPrevious);
        for (uint32_t& o : e.operand_a) o = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
    };
    for (int stage = 0; stage < 2; ++stage) {
        const uint32_t units = stage ? 3 : 1;
        abi::PipeTexEnv& e = f.unit[stage].env;
        for (uint32_t op = 0; op < 6; ++op) {
            const uint32_t n = op == 0 ? 1 : op == static_cast<uint32_t>(PipeEnvOp::kInterpolate) ? 3 : 2;
            for (uint32_t shift = 0; shift < 3; ++shift)
                for (uint32_t i = 0; i < 1u << 4 * n; ++i) { // 2 bits of source and of operand for each argument
                    plain(f.unit[0].env), plain(e), rand4(e.constant, 0, 1);
                    if (one_in(2)) e.constant[1] = e.constant[2] = e.constant[0];
                    e.op_rgb = op, e.shift_rgb = shift;
                    for (uint32_t k = 0; k < 3; ++k) e.src_rgb[k] = k < n ? i >> 4 * k & 3 : 0, e.operand_rgb[k] = k < n ? i >> (4 * k + 2) & 3 : 0;
                    run(units, true, stage);
                }
            for (uint32_t shift = 0; shift < 3; ++shift)
                for (uint32_t i = 0; i < 1u << 3 * n; ++i) {
                    plain(f.unit[0].env), plain(e), rand4(e.constant, 0, 1);
                    e.op_a = op, e.shift_a = shift;
                    for (uint32_t k = 0; k < 3; ++k) e.src_a[k] = k < n ? i >> 3 * k & 3 : 0, e.operand_a[k] = 2 + (k < n ? i >> (3 * k + 2) & 1 : 0);
                    run(units, false, stage);
                }
        }
    }
    static const char* const kOp[] = {"replace", "modulate", "add", "add signed", "interpolate", "subtract"};
    printf("G400 environments the combiners have, unit 0 rgb, alpha, unit 1 rgb, alpha of all:\n");
    for (int op = 0; op < 6; ++op) {
        printf("  %-12s", kOp[op]);
        for (const auto& s : cov)
            for (const auto& c : s) printf(" %5u/%-5u", c[op].exact, c[op].all);
        printf("\n");
    }
    printf("  largest error %.3g\n", worst);
}

// --- pictures ---

enum Classic { kModulateEnv, kReplaceEnv, kDecal, kBlendEnv, kAddEnv, kCombine, kClassics };
// A colour in steps of 1/255, which the colour registers hold
void rand_reg(float* o) {
    for (int i = 0; i < 4; ++i) o[i] = static_cast<float>(rnd(256)) / 255;
}
// What libGL makes of glTexEnv for an RGBA texture (GL 2.1 table 3.22)
void classic_env(abi::PipeTexEnv& e, Classic c) {
    constexpr auto S = [](PipeEnvSrc s) { return static_cast<uint32_t>(s); };
    e = {};
    for (uint32_t& o : e.operand_a) o = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
    e.op_rgb = e.op_a = static_cast<uint32_t>(PipeEnvOp::kModulate);
    e.src_rgb[1] = e.src_a[1] = S(PipeEnvSrc::kPrevious);
    switch (c) {
    case kReplaceEnv: e.op_rgb = e.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace); break;
    case kDecal:
        e.op_rgb = static_cast<uint32_t>(PipeEnvOp::kInterpolate), e.operand_rgb[2] = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
        e.op_a = static_cast<uint32_t>(PipeEnvOp::kReplace), e.src_a[0] = S(PipeEnvSrc::kPrevious);
        break;
    case kBlendEnv: e.op_rgb = static_cast<uint32_t>(PipeEnvOp::kInterpolate), e.src_rgb[0] = S(PipeEnvSrc::kConstant); break;
    case kAddEnv: e.op_rgb = static_cast<uint32_t>(PipeEnvOp::kAdd); break;
    case kCombine:
        e.op_rgb = rnd(6), e.op_a = rnd(4), e.shift_rgb = one_in(3), e.shift_a = one_in(3);
        for (int i = 0; i < 3; ++i) e.src_rgb[i] = rnd(4), e.src_a[i] = rnd(4), e.operand_rgb[i] = rnd(4), e.operand_a[i] = 2 + rnd(2);
        break;
    default: break;
    }
    rand_reg(e.constant);
    if (c == kBlendEnv) e.constant[1] = e.constant[2] = e.constant[0];
}

P::Texture make_texture(uint32_t w, uint32_t h, PipeFmt fmt, uint32_t levels, uint32_t at, bool smooth) {
    P::Texture t;
    t.fmt = fmt, t.width = w, t.height = h, t.levels = levels, t.driver_layout = true;
    const uint64_t size = std::max(fb::mga_pipe_tex_size(&g_mga.base, t), P::linear_size(fmt, t.target, w, h, 1, levels, 1));
    t.mem = {at, size};
    check(fb::mga_pipe_tex_size(&g_mga.base, t) != 0, "texture %ux%u", w, h);
    const uint32_t n = P::fmt_info(fmt).bytes;
    for (uint32_t l = 0; l < levels; ++l) {
        const uint32_t lw = std::max(w >> l, 1u), lh = std::max(h >> l, 1u);
        std::vector<uint8_t> px(size_t{lw} * lh * n);
        for (uint32_t y = 0; y < lh; ++y)
            for (uint32_t x = 0; x < lw; ++x) {
                auto wave = [&](uint32_t v, uint32_t m) { return static_cast<uint32_t>(127.5 + 127.5 * std::sin(6.2831853 * v / m)); };
                const uint32_t r = smooth ? wave(x, lw) : rnd(256), g = smooth ? wave(y, lh) : rnd(256), b = smooth ? 128 : rnd(256), a = !smooth ? rnd(256) : fmt == PipeFmt::kB5G5R5A1Unorm ? 255 : 255 - wave(x + y, lw) / 2;
                const uint32_t v = n == 4 ? a << 24 | r << 16 | g << 8 | b : fmt == PipeFmt::kB5G6R5Unorm ? (r >> 3) << 11 | (g >> 2) << 5 | b >> 3
                                   : fmt == PipeFmt::kB4G4R4A4Unorm ? (a >> 4) << 12 | (r >> 4) << 8 | (g >> 4) << 4 | b >> 4
                                                                    : (a >> 7) << 15 | (r >> 3) << 10 | (g >> 3) << 5 | b >> 3;
                memcpy(&px[(size_t{y} * lw + x) * n], &v, n);
            }
        // in pieces, as glTexSubImage2D does
        const uint32_t cut = lh > 1 ? 1 + rnd(lh - 1) : lh;
        if (g_mga.dma_enabled && rnd(2)) g_mga.vtx_tail |= 32; // as after an odd number of triangles
        bool ok = fb::mga_pipe_tex_write(&g_mga.base, t, l, 0, 0, 0, lw, cut, px.data());
        if (cut < lh) ok &= fb::mga_pipe_tex_write(&g_mga.base, t, l, 0, 0, cut, lw, lh - cut, &px[size_t{cut} * lw * n]);
        std::vector<uint8_t> back(px.size());
        ok &= fb::mga_pipe_tex_read(&g_mga.base, t, l, 0, 0, 0, lw, lh, back.data());
        card_tex_write(nullptr, t, l, 0, 0, 0, lw, lh, px.data());
        if (n == 4 && !(lw & 31) && lw * lh > 256 && g_mga.dma_enabled && !fb::mga_is_storm(&g_mga)) { // glReadPixels and glGetTexImage
            const uint32_t x = rnd(lw - 16), y = rnd(lh / 2), rw = lw - x, rh = lh - y;
            std::vector<uint32_t> got(rw * rh);
            bool same = rw * rh <= 256 || fb::mga_hw_read_rect(&g_mga.base, t.mem.vram, fb::level_offset(t, l), lw * 4, x, y, rw, rh, got.data());
            for (uint32_t r = 0; same && rw * rh > 256 && r < rh; ++r) same = !memcmp(&got[r * rw], &px[((y + r) * lw + x) * 4], rw * 4);
            check(same, "rectangle %u,%u %ux%u of level %u", x, y, rw, rh, l);
        }
        check(ok && back == px, "texture %ux%u format %u level %u read back", w, h, static_cast<uint32_t>(fmt), l);
    }
    return t;
}

P::Surface surface(PipeFmt fmt, uint32_t at) {
    P::Surface s;
    s.fmt = fmt, s.width = s.tex_width = kW, s.height = s.tex_height = kH, s.pitch = kW * P::fmt_info(fmt).bytes;
    s.mem = {at, uint64_t{s.pitch} * kH};
    return s;
}

struct Triangles {
    std::vector<float> data;
    fb::tnl::Batch b;
};
float grid(float lo, float hi) { return std::floor(frnd(lo, hi) * 16) / 16 + 1.0f / 32; } // off the pixel centres
void random_triangles(Triangles& t, uint32_t n, uint32_t units, bool whole, bool extreme, bool sum, bool flat_color) {
    t.b = {}, t.b.units = units ? 32 - static_cast<uint32_t>(__builtin_clz(units)) : 0, t.b.stride = 6 + 4 * t.b.units, t.b.verts = n * 3;
    t.data.assign(size_t{t.b.verts} * t.b.stride, 0);
    for (uint32_t i = 0; i < n; ++i) {
        const bool persp = t.b.units && rnd(2);
        const float cx = frnd(0, kW), cy = frnd(0, kH), size = whole ? 150 : n > 100 ? frnd(3, 30) : one_in(8) ? 900 : frnd(5, 120);
        uint32_t flat[2] = {rnd(~0u), rnd(~0u)};
        const float zc = frnd(0.1f, 0.9f), q = whole || one_in(2) ? 1.0f : frnd(0.5f, 2);
        for (uint32_t k = 0; k < 3; ++k) {
            fb::tnl::Vertex v;
            v.x = whole ? std::floor(frnd(cx - size, cx + size)) : grid(cx - size, cx + size);
            v.y = whole ? std::floor(frnd(cy - size, cy + size)) : grid(cy - size, cy + size);
            v.z = whole ? zc : std::clamp(zc + frnd(-0.1f, 0.1f), 0.0f, 1.0f), v.rhw = persp ? frnd(0.3f, 1.5f) : 1.0f;
            // the card has colours linear on the screen, the software pipe with perspective
            const bool one = persp || whole || flat_color;
            v.argb = one ? flat[0] : rnd(~0u) ^ rnd(~0u) << 9, v.spec = one ? flat[1] : rnd(~0u) ^ rnd(~0u) << 9;
            if (!sum) v.spec &= 0xff000000u;
            if (extreme) v.argb = (flat[0] & 1 ? 255u << 24 : 0) | (flat[0] & 2 ? 255u << 16 : 0) | (flat[0] & 4 ? 255u << 8 : 0) | (flat[0] & 8 ? 255u : 0);
            float* o = &t.data[size_t{i * 3 + k} * t.b.stride];
            memcpy(o, &v, sizeof(v));
            for (uint32_t u = 0; u < t.b.units; ++u) {
                const float at = u ? 0.9f : 0.6f, so = static_cast<float>(static_cast<int>(flat[0] >> 8 & 15)) - 8;
                const float c[4] = {((v.x - cx) / 64 * at + so) * q, ((v.y - cy) / 64 * at - so) * q, 0, q};
                memcpy(o + 6 + 4 * u, c, 16);
            }
        }
    }
    t.b.data = t.data.data();
}

uint32_t pixel(const uint8_t* base, const P::Surface& s, uint32_t x, uint32_t y) {
    const uint32_t n = P::fmt_info(s.fmt).bytes;
    uint32_t v = 0;
    memcpy(&v, base + s.mem.vram + y * s.pitch + size_t{x} * n, n);
    return v;
}
uint32_t card_pixel(const P::Surface& s, uint32_t x, uint32_t y) { // depth and stencil where the software has them
    const uint32_t v = pixel(g_emu.vram.data(), s, x, y);
    return s.fmt == PipeFmt::kZ24UnormS8Uint ? v >> 8 | v << 24 : v;
}
uint32_t distance(PipeFmt f, uint32_t a, uint32_t b) { // largest difference of a component in 255ths
    uint32_t d = 0;
    auto part = [&](int shift, int bits) {
        const int m = (1 << bits) - 1, x = static_cast<int>(a >> shift & m), y = static_cast<int>(b >> shift & m);
        d = std::max(d, static_cast<uint32_t>(std::abs(x - y) * 255 / m));
    };
    if (f == PipeFmt::kB5G6R5Unorm) part(11, 5), part(5, 6), part(0, 5);
    else if (f == PipeFmt::kZ16Unorm) return static_cast<uint32_t>(std::abs(static_cast<int>(a & 0xffff) - static_cast<int>(b & 0xffff)));
    else if (f == PipeFmt::kZ24UnormS8Uint) return a >> 24 != b >> 24 ? 1u << 24 : static_cast<uint32_t>(std::abs(static_cast<int>(a & 0xffffff) - static_cast<int>(b & 0xffffff)));
    else part(24, 8), part(16, 8), part(8, 8), part(0, 8);
    return d;
}

const uint8_t* ref_bytes() { return reinterpret_cast<const uint8_t*>(g_vram.data()); }

bool clear_both(P::State& st, const P::Clear& c) {
    const bool ok = g_mga.base.pipe_clear(&g_mga.base, st, c);
    card_clear(nullptr, st, c);
    return ok;
}

// The hooks of the 2D commands in between, which have to work from any state
uint64_t desktop() {
    fb::FbDev* d = &g_mga.base;
    uint32_t image[32 * 32];
    for (uint32_t i = 0; i < 1024; ++i) image[i] = 0xff000000u | i * 0x3779b1u;
    constexpr uint32_t kAt = 12 << 20;
    const uint8_t bits[16] = {0x18, 0x24, 0x42, 0x81, 0xff, 0x81, 0x81, 0, 0xfe, 0x81, 0xfe, 0x81, 0x81, 0xfe, 0, 0};
    bool ok = fb::mga_hw_fill_rect(d, kAt, kW, 0, 0, kW, kH, 0x102030);
    ok &= fb::mga_hw_upload_tex(d, kAt, kW, kH, 64, 8, 32, 32, image);
    ok &= fb::mga_hw_blit_mono1bpp(d, kAt, kW, 8, 120, 8, 16, 0xffffff, 0x3050a0, bits, sizeof(bits));
    ok &= fb::mga_hw_blit_2d(d, kAt, kAt, kW, 8, 100, 0, 0, 100, 90);
    fb::mga_wait_idle(d);
    uint64_t h = ok ? 1469598103934665603ull : 0;
    for (uint32_t i = 0; i < kW * kH * 4; ++i) h = (h ^ g_emu.vram[kAt + i]) * 1099511628211ull;
    return h;
}

// A copy in one surface, overlapping or not, or to another one, also upside down: every byte of the card's memory
void test_blit(const P::Surface& from) {
    P::Surface to = from;
    if (rnd(2)) to.mem.vram = 8 << 20;
    const uint32_t n = P::fmt_info(from.fmt).bytes, w = 1 + rnd(200), h = 1 + rnd(120);
    const P::Rect sr{rnd(kW - w), rnd(kH - h), w, h};
    P::Rect dr{rnd(kW - w), rnd(kH - h), w, h};
    if (rnd(2)) dr.x = std::min(sr.x + rnd(8), kW - w), dr.y = std::min(sr.y + rnd(3), kH - h);
    for (uint32_t i = 0; i < kW * kH * n; ++i) g_emu.vram[from.mem.vram + i] = static_cast<uint8_t>(rnd(256));
    std::vector<uint8_t> want = g_emu.vram;
    const bool flip = to.mem.vram != from.mem.vram && rnd(2);
    for (uint32_t y = 0; y < h; ++y)
        memcpy(&want[to.mem.vram + (dr.y + (flip ? h - 1 - y : y)) * to.pitch + dr.x * n], &g_emu.vram[from.mem.vram + (sr.y + y) * from.pitch + sr.x * n], w * n);
    const bool ok = fb::mga_pipe_blit(&g_mga.base, to, dr, from, sr, abi::PipeFilter::kNearest, false, flip);
    fb::mga_wait_idle(&g_mga.base);
    check(ok && want == g_emu.vram, "%s: blit of %ux%u from %u,%u to %u,%u", g_where.c_str(), w, h, sr.x, sr.y, dr.x, dr.y);
}

// The hooks of the 2D commands: every byte of the card's memory after each
void test_2d(CardKind kind, uint32_t rounds) {
    open_card(kind);
    fb::FbDev* d = &g_mga.base;
    std::vector<uint8_t> want = g_emu.vram;
    for (uint32_t round = 0; round < rounds; ++round) {
        const uint32_t op = rnd(4), pitch = 32 * (2 + rnd(9)), at = 32 * (1 + rnd(100000)), from = one_in(2) ? at : 32 * (1 + rnd(100000));
        const uint32_t w = op == 2 ? 8 * (1 + rnd(pitch / 8 - 1)) : 4 + rnd(pitch - 4), h = 4 + rnd(150), c = rnd(0x1000000), c2 = rnd(0x1000000);
        const uint32_t x = rnd(pitch - w + 1), y = rnd(50), sx = rnd(pitch - w + 1), sy = rnd(50);
        auto row = [&](std::vector<uint8_t>& v, uint32_t base, uint32_t l) { return &v[base + l * pitch * 4]; };
        std::vector<uint32_t> px(w * h);
        for (uint32_t& p : px) p = op == 0 ? c : static_cast<uint32_t>(rnd(1 << 24)) << 8 | rnd(256);
        bool ok = false;
        if (op == 0) {
            ok = fb::mga_hw_fill_rect(d, at, pitch, x, y, w, h, c);
        } else if (op == 1) {
            for (uint32_t l = 0; l < h; ++l) memcpy(&px[l * w], row(want, from, sy + l) + sx * 4, w * 4);
            if (at != from && at < from + (sy + h) * pitch * 4 && from < at + (y + h) * pitch * 4) continue; // the hook takes whole surfaces
            ok = fb::mga_hw_blit_2d(d, at, from, pitch, x, y, sx, sy, w, h);
        } else if (op == 2) {
            std::vector<uint8_t> bits(w / 8 * h);
            for (uint32_t i = 0; i < w * h; ++i) {
                if (!(i & 7)) bits[i / 8] = static_cast<uint8_t>(rnd(256));
                px[i] = bits[i / 8] >> (7 - (i & 7)) & 1 ? c : c2;
            }
            if (x + w > kW || y + h > kH) continue; // the hook draws inside the screen
            ok = fb::mga_hw_blit_mono1bpp(d, at, pitch, x, y, w, h, c, c2, bits.data(), bits.size());
        } else {
            ok = fb::mga_hw_upload_tex(d, at, pitch, y + h, x, y, w, h, px.data());
        }
        for (uint32_t l = 0; l < h; ++l)
            for (uint32_t i = 0; i < w; ++i) memcpy(row(want, at, y + l) + (x + i) * 4, &px[l * w + i], 4);
        fb::mga_wait_idle(d);
        check(ok && want == g_emu.vram, "%s: 2D hook %u, %ux%u at %u,%u of %x, pitch %u", kName[kind], op, w, h, x, y, at, pitch);
        want = g_emu.vram;
    }
}

// The software pipe has every level; the G200 has five addresses and the G400 no level after one of up to 32 bytes
void limit_levels(P::TexBinding& b, bool g400) {
    const P::Texture& t = b.tex;
    uint32_t last = t.base_level;
    auto bytes = [&](uint32_t l) { return std::max(t.width >> l, 1u) * std::max(t.height >> l, 1u) * P::fmt_info(t.fmt).bytes; };
    while (last < std::min(t.max_level, t.levels - 1) && (g400 ? bytes(last) > 32 : last < t.base_level + 4)) ++last;
    b.tex.max_level = last;
}

struct Totals {
    uint64_t scenes = 0, drawn = 0, differ = 0, skipped = 0, edge = 0;
};

void test_pictures(CardKind kind, uint32_t rounds) {
    open_card(kind);
    const bool trap = kind >= kTrapDma, g400 = kind == kG400;
    const uint64_t desk = desktop();
    const P::Texture tex[4] = {make_texture(64, 64, PipeFmt::kB8G8R8A8Unorm, trap ? 1 : 7, kTexAt, true),
                               make_texture(128, 32, PipeFmt::kB5G6R5Unorm, trap ? 1 : 8, kTexAt + 0x40000, true),
                               make_texture(32, 64, PipeFmt::kB4G4R4A4Unorm, trap ? 1 : 7, kTexAt + 0x80000, true),
                               make_texture(16, 16, PipeFmt::kB5G5R5A1Unorm, trap ? 1 : 5, kTexAt + 0xc0000, trap)};
    abi::PipeCaps caps{};
    g_mga.base.pipe_caps(&g_mga.base, caps);
    Totals t;
    auto f = std::make_unique<P::Fixed>();
    for (uint32_t round = 0; round < rounds; ++round) {
        g_where = std::string(kName[kind]) + ", scene " + std::to_string(round);
        std::unique_ptr<P::State> st(new_state(*f));
        *f = {};
        const bool c565 = one_in(3);
        const PipeFmt zf = g400 && rnd(2) ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm;
        st->ncolor = 1, st->color[0] = surface(c565 ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm, kColorAt), st->zs = surface(zf, kDepthAt);

        // clears, with the masks they honour
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
        rand4(c.color, 0, 1), c.depth = frnd(0.4f, 1), c.stencil = static_cast<uint8_t>(rnd(256));
        bool ok = clear_both(*st, c);
        if (one_in(3)) {
            c.mask &= ~abi::kPipeClearNoMasks, c.color[0] = frnd(0, 1), c.depth = frnd(0.4f, 1), c.stencil = static_cast<uint8_t>(rnd(256));
            st->scissor_en = true, st->scissor = {rnd(kW - 20), rnd(kH - 20), 20 + rnd(200), 20 + rnd(150)};
            st->blend[0].color_mask = static_cast<uint8_t>(rnd(16)), st->ds.depth_write = rnd(2), st->ds.front.writemask = static_cast<uint8_t>(rnd(256));
            ok &= clear_both(*st, c);
            st->blend[0].color_mask = 15, st->ds.front.writemask = 255, st->scissor_en = false;
        }

        const uint32_t units = one_in(4) ? 0 : g400 ? 1 + rnd(3) : 1;
        double scale = 1;
        for (uint32_t tries = 0;; ++tries) { // environments this chip has; the others are in test_env
            scale = 1;
            for (uint32_t u = 0; u < 2; ++u) {
                if (!(units >> u & 1)) continue;
                f->unit[u].flags = abi::kPipeEnvEnable;
                classic_env(f->unit[u].env, tries > 200 ? kModulateEnv : static_cast<Classic>(rnd(kClassics)));
                scale *= (1 << std::max(f->unit[u].env.shift_rgb, f->unit[u].env.shift_a));
                P::TexBinding& b = st->tex[1][u];
                b.tex = tex[rnd(4)];
                b.samp = {};
                for (abi::PipeWrap& w : b.samp.wrap) w = trap || rnd(2) ? abi::PipeWrap::kRepeat : abi::PipeWrap::kClampToEdge;
                b.samp.min = trap || rnd(4) ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
                b.samp.mag = trap || rnd(4) ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
                b.samp.mip = trap ? abi::PipeMipFilter::kNone : static_cast<abi::PipeMipFilter>(rnd(3));
                if (!trap && one_in(6)) b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kClamp, b.samp.min = b.samp.mag, rand_reg(b.samp.border);
                if (one_in(5) && b.tex.levels > 3) b.tex.base_level = 1, b.tex.max_level = 2;
                if (!trap && b.samp.wrap[0] != abi::PipeWrap::kClamp && one_in(4)) // always the filter for magnification
                    b.samp.max_lod = 0, b.samp.min = b.samp.mag == abi::PipeFilter::kLinear ? abi::PipeFilter::kNearest : abi::PipeFilter::kLinear;
            }
            g_notes.clear();
            const fb::mga::Combine m = g400 ? fb::mga::combine_g400(&g_mga.base, *st, units, true) : fb::mga::combine_g200(&g_mga.base, *st, units);
            if (g_notes.empty() && !(trap && m.double_color)) break;
        }
        if (!trap && rnd(2)) f->fog = abi::PipeFog::kLinear, rand4(f->fog_color, 0, 1, 3);
        if (rnd(2)) f->frag_flags = abi::kPipeFragColorSum;
        if (trap && units) f->frag_flags = 0;
        // trapezoids have whole pixel corners: with a texture the outline the alpha test leaves moves as well
        if (one_in(3) && !(trap && units)) f->alpha_func = static_cast<PipeCompare>(rnd(8));
        const uint32_t ref = f->alpha_func == PipeCompare::kEqual || f->alpha_func == PipeCompare::kNotEqual ? rnd(2) * 255 : rnd(256);
        f->alpha_ref = static_cast<float>(ref) / 255;

        P::Blend& b = st->blend[0];
        const bool logic = !units && one_in(4) && f->fog == abi::PipeFog::kOff;
        if (logic) b.logic = true, b.logic_op = static_cast<abi::PipeLogicOp>(rnd(16)), b.enable = false;
        else if (rnd(2)) {
            auto pick = [](uint32_t mask) {
                uint32_t i;
                do i = rnd(15);
                while (!(mask >> i & 1));
                return static_cast<abi::PipeBlendFactor>(i);
            };
            b.enable = true, b.src_rgb = b.src_a = pick(caps.blend_src), b.dst_rgb = b.dst_a = pick(caps.blend_dst);
            if (c565) // no destination alpha
                for (abi::PipeBlendFactor* p : {&b.src_rgb, &b.dst_rgb})
                    if (*p == abi::PipeBlendFactor::kSrcAlphaSaturate) *p = abi::PipeBlendFactor::kOne;
            if (b.src_rgb == abi::PipeBlendFactor::kSrcAlphaSaturate && b.dst_rgb == abi::PipeBlendFactor::kZero) b.dst_rgb = abi::PipeBlendFactor::kOne;
            b.src_a = b.src_rgb, b.dst_a = b.dst_rgb;
        }
        if (one_in(4)) b.color_mask = static_cast<uint8_t>(rnd(16));
        st->ds.depth_test = rnd(4), st->ds.depth_write = rnd(3), st->ds.depth_func = rnd(2) ? PipeCompare::kLessEqual : static_cast<PipeCompare>(rnd(8));
        if (zf == PipeFmt::kZ24UnormS8Uint && rnd(2) && st->ds.depth_func != PipeCompare::kNever) {
            P::Stencil& s = st->ds.front;
            st->ds.stencil = true, s.func = static_cast<PipeCompare>(rnd(8)), s.fail = static_cast<abi::PipeStencilOp>(rnd(8));
            s.zfail = static_cast<abi::PipeStencilOp>(rnd(8)), s.zpass = static_cast<abi::PipeStencilOp>(rnd(8));
            s.ref = static_cast<uint8_t>(rnd(256)), s.mask = static_cast<uint8_t>(rnd(256)), s.writemask = static_cast<uint8_t>(rnd(256));
            st->ds.back = s;
        }
        if (one_in(3)) st->scissor_en = true, st->scissor = {rnd(kW), rnd(kH), 1 + rnd(kW), 1 + rnd(kH)};

        auto width = [](const Triangles& t) { // twice the area over the longest side
            const fb::tnl::Vertex &a = t.b.vertex(0), &b = t.b.vertex(1), &c = t.b.vertex(2);
            const float side = std::max({std::hypot(b.x - a.x, b.y - a.y), std::hypot(c.x - a.x, c.y - a.y), std::hypot(c.x - b.x, c.y - b.y)});
            return std::fabs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / std::max(side, 1.0f);
        };
        Triangles tri;
        // without a texture stage the vertices get the sum, which is the same only for flat colours
        const bool sum = f->frag_flags & abi::kPipeFragColorSum;
        random_triangles(tri, trap ? 1 : one_in(6) ? 512 : 1 + rnd(12), units, trap, logic && c565, sum, sum && !units);
        while (trap && width(tri) < 20) random_triangles(tri, 1, units, trap, logic && c565, sum, true); // else all outline
        g_notes.clear();
        const bool twice = st->ds.depth_func == PipeCompare::kEqual;
        if (twice) st->ds.depth_func = PipeCompare::kAlways;
        ok &= g_mga.base.draw_tris(&g_mga.base, *st, tri.b);
        if (twice) st->ds.depth_func = PipeCompare::kEqual;
        if (twice) ok &= g_mga.base.draw_tris(&g_mga.base, *st, tri.b); // equal depth: the same triangles again
        check(ok, "%s: draw: %s", g_where.c_str(), g_mga.base.pipe_reason ? g_mga.base.pipe_reason : "");
        for (const std::string& n : g_notes) check(false, "%s: %s reported missing", g_where.c_str(), n.c_str());
        // the card compares alpha in 8 bits: thresholds between two steps make the software do the same
        if (f->alpha_func != PipeCompare::kAlways && f->alpha_func != PipeCompare::kNever) {
            if (f->alpha_func == PipeCompare::kEqual) f->alpha_func = ref ? PipeCompare::kGreaterEqual : PipeCompare::kLessEqual;
            if (f->alpha_func == PipeCompare::kNotEqual) f->alpha_func = ref ? PipeCompare::kLess : PipeCompare::kGreater;
            const bool below = f->alpha_func == PipeCompare::kLess || f->alpha_func == PipeCompare::kGreaterEqual;
            f->alpha_ref = (static_cast<float>(ref) + (below ? -0.5f : 0.5f)) / 255;
        }
        for (uint32_t u = 0; u < 2; ++u)
            if (units >> u & 1) limit_levels(st->tex[1][u], g400);
        if (twice) st->ds.depth_func = PipeCompare::kAlways;
        card_draw(nullptr, *st, tri.b);
        if (twice) st->ds.depth_func = PipeCompare::kEqual, card_draw(nullptr, *st, tri.b);

        fb::mga_wait_idle(&g_mga.base);

        // Coverage of the software pipe: a second drawing of the same triangles into an empty buffer
        uint64_t differ = 0, drawn = 0;
        uint32_t worst = 0, wx = 0, wy = 0;
        const uint32_t tol = static_cast<uint32_t>((c565 ? 18 : 3) * (logic ? 1 : scale) + (units ? 2 : 0) + (trap ? units ? 32 : 6 : 0)) * (b.enable && tri.b.verts > 40 ? 3 : b.enable ? 2 : 1);
        std::vector<uint8_t> bad(kW * kH);
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < kW; ++x) {
                const P::Surface &col = st->color[0], &z = st->zs;
                const uint32_t a = pixel(g_emu.vram.data(), col, x, y), r = pixel(ref_bytes(), col, x, y);
                const uint32_t za = card_pixel(z, x, y), zr = pixel(ref_bytes(), z, x, y);
                drawn += r != pixel(ref_bytes(), col, 0, 0) || zr != pixel(ref_bytes(), z, 0, 0);
                const uint32_t d = distance(col.fmt, a, r);
                const bool zbad = distance(z.fmt, za, zr) > (zf == PipeFmt::kZ16Unorm ? 2u : 8u);
                if (d > tol || zbad) bad[y * kW + x] = 1, ++differ, worst = std::max(worst, d), wx = x, wy = y;
            }
        if (trap) { // whole pixel edges: differences have to touch the outline of the triangle
            auto inside = [&](int x, int y) {
                const auto &p = tri.b.vertex(0), &q = tri.b.vertex(1), &s = tri.b.vertex(2);
                auto e = [&](const fb::tnl::Vertex& a, const fb::tnl::Vertex& c) { return (c.x - a.x) * (y + 0.5f - a.y) - (c.y - a.y) * (x + 0.5f - a.x); };
                const float a = e(p, q), d = e(q, s), g = e(s, p);
                return (a >= 0 && d >= 0 && g >= 0) || (a <= 0 && d <= 0 && g <= 0);
            };
            uint64_t left = 0;
            for (int y = 0; y < static_cast<int>(kH); ++y)
                for (int x = 0; x < static_cast<int>(kW); ++x) {
                    if (!bad[static_cast<size_t>(y) * kW + static_cast<size_t>(x)]) continue;
                    const bool in = inside(x, y);
                    bool edge = false;
                    for (int i = 0; i < 25; ++i) edge |= inside(x + i % 5 - 2, y + i / 5 - 2) != in;
                    edge ? ++t.edge : ++left;
                    if (!edge) wx = static_cast<uint32_t>(x), wy = static_cast<uint32_t>(y);
                }
            differ = left;
        }
        ++t.scenes, t.drawn += drawn, t.differ += differ;
        if (!check(differ <= 12 + drawn / 200, "%s: %lu of %lu pixels differ, by up to %u (%u, %u), tolerance %u", g_where.c_str(), static_cast<unsigned long>(differ),
                   static_cast<unsigned long>(drawn), worst, wx, wy, tol) && g_fail < 12) {
            const P::Surface& col = st->color[0];
            printf("  card %08x software %08x, depth %08x %08x; format %u units %u fog %u sum %u alpha %u blend %d %u %u logic %d %u mask %x depth %d %d %u stencil %d tris %u\n",
                   pixel(g_emu.vram.data(), col, wx, wy), pixel(ref_bytes(), col, wx, wy), card_pixel(st->zs, wx, wy), pixel(ref_bytes(), st->zs, wx, wy),
                   static_cast<uint32_t>(col.fmt), units, static_cast<uint32_t>(f->fog), f->frag_flags, static_cast<uint32_t>(f->alpha_func), b.enable,
                   static_cast<uint32_t>(b.src_rgb), static_cast<uint32_t>(b.dst_rgb), b.logic, static_cast<uint32_t>(b.logic_op), b.color_mask, st->ds.depth_test,
                   st->ds.depth_write, static_cast<uint32_t>(st->ds.depth_func), st->ds.stencil, tri.b.verts / 3);
            for (uint32_t u = 0; u < 2; ++u)
                if (units >> u & 1) {
                    const P::TexBinding& q = st->tex[1][u];
                    printf("  unit %u: %ux%u format %u min %u mag %u mip %u wrap %u %u base %u\n", u, q.tex.width, q.tex.height, static_cast<uint32_t>(q.tex.fmt),
                           static_cast<uint32_t>(q.samp.min), static_cast<uint32_t>(q.samp.mag), static_cast<uint32_t>(q.samp.mip), static_cast<uint32_t>(q.samp.wrap[0]),
                           static_cast<uint32_t>(q.samp.wrap[1]), q.tex.base_level);
                }
            if (units) printf("%s", fragment_glsl(*f, units).c_str());
            for (uint32_t i = 0; trap && i < 3; ++i) printf("  vertex %g %g %g %g %08x\n", tri.b.vertex(i).x, tri.b.vertex(i).y, tri.b.vertex(i).z, tri.b.vertex(i).rhw, tri.b.vertex(i).argb);
        }
        if (one_in(3)) test_blit(st->color[0]);
        if (one_in(5)) check(desktop() == desk, "%s: the 2D hooks draw something else", g_where.c_str());
    }
    printf("%-22s %lu scenes, %lu pixels drawn, %lu differ%s; %lu triangles, %lu DMA buffers, %lu pipe switches, %lu fills, %lu blits, %lu uploads\n", kName[kind],
           static_cast<unsigned long>(t.scenes), static_cast<unsigned long>(t.drawn), static_cast<unsigned long>(t.differ),
           trap ? (" and " + std::to_string(t.edge) + " on outlines").c_str() : "", static_cast<unsigned long>(g_emu.triangles), static_cast<unsigned long>(g_emu.kicks),
           static_cast<unsigned long>(g_emu.switches), static_cast<unsigned long>(g_emu.fills), static_cast<unsigned long>(g_emu.blits), static_cast<unsigned long>(g_emu.loads));
}

// Every pattern the card has, from the bottom or the top, and what becomes of others
void test_pattern() {
    open_card(kG400);
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = surface(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    constexpr uint16_t kTile[16] = {0xffff, 0xa5a5, 0x5a5a, 0xa0a0, 0x5050, 0x0a0a, 0x0505, 0x8020, 0x0401, 0x1040, 0x0208, 0x0802, 0x4010, 0x0104, 0x2080, 0x0000};
    Triangles tri;
    random_triangles(tri, 1, 0, true, false, false, true);
    const float kAt[3][2] = {{-1, -1}, {3 * kW, -1}, {-1, 3 * kH}};
    for (uint32_t i = 0; i < 3; ++i) memcpy(&tri.data[i * 6], kAt[i], 8), reinterpret_cast<fb::tnl::Vertex*>(&tri.data[i * 6])->argb = 0xffffffff;
    for (uint32_t n = 0; n < 64; ++n) {
        const bool up = n & 16, own = n & 32;
        st->rs.flags = abi::kPipeRsPolyStipple | (up ? abi::kPipeRsFragCoordLowerLeft : 0u);
        for (uint32_t y = 0; y < 32; ++y) st->rs.poly_stipple[y] = 0;
        for (uint32_t y = 0; y < 32; ++y) // the tile in rows of the window
            for (uint32_t x = 0; x < 32; ++x)
                if (kTile[n & 15] >> ((y & 3) * 4 + (x & 3)) & 1) st->rs.poly_stipple[y] |= 0x80000000u >> x;
        if (own) st->rs.poly_stipple[5] ^= 0x00100000;
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
        g_mga.base.pipe_clear(&g_mga.base, *st, c);
        g_notes.clear();
        g_mga.base.draw_tris(&g_mga.base, *st, tri.b), fb::mga_wait_idle(&g_mga.base);
        const bool noted = g_notes.count("polygon stipple pattern");
        bool same = true;
        uint32_t lit = 0;
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < kW; ++x) {
                const bool on = pixel(g_emu.vram.data(), st->color[0], x, y) == 0xffffffff;
                const uint32_t row = up ? kH - 1 - y : y;
                same &= on == (st->rs.poly_stipple[row & 31] >> (31 - (x & 31)) & 1), lit += on;
            }
        const uint32_t want = static_cast<uint32_t>(__builtin_popcount(kTile[n & 15])) * kW * kH / 16;
        // turned upside down, a pattern may be none of the card's: then one of the same coverage
        check(own ? noted && std::abs(static_cast<int>(lit) - static_cast<int>(want)) <= static_cast<int>(kW * kH / 16) : same || (up && noted && lit == want),
              "polygon stipple %u: noted %d same %d lit %u of %u", n, noted, same, lit, want);
        if (n < 16) check(same && !noted, "polygon stipple %u is one of the card", n);
    }
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    test_firmware();
    test_small_submissions();
    test_env(20);
    test_pattern();
    for (const CardKind k : {kG400, kG200, kTrapDma, kTrapMmio, kStorm}) test_2d(k, rounds), test_pictures(k, rounds);
    g_emu.run();
    printf("MGA TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0); // the shader cache of card_draw stays
}
