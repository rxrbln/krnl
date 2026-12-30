// Host test of the Verite driver: the command lists it sends to a model of the card and its GL microcode give the
// picture the software pipe draws from the same state and triangles; microcode load, mode setting, PLL, DDC and the
// byte order of the memory aperture against the registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
#include "drivers/rendition-verite/driver.cc"
#include "drivers/rendition-verite/verite_display.cc"
#include "drivers/rendition-verite/verite_2d.cc"
#include "drivers/rendition-verite/verite_3d.cc"
namespace fb { using namespace verite; }
#include "drivers/rendition-verite/test/emu.h"
#include "drivers/common/test/ddc_eeprom.h"
#include "drivers/common/test/fixed_driver.h"
#include <fstream>

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Verite g_emu;
static emu::DdcSlave g_ddc; // the monitor on the DDC lines

namespace {
constexpr uintptr_t kRegs = 0x40000 + fb::kRegBase, kFifoOut = 0x40000 + fb::kFifoSwapB3B0;
constexpr uint16_t kIoPort = 0xec00;
constexpr uint32_t kDmaPa = 0x00400000; // bus address of the test's DMA memory
std::vector<uint8_t> g_dma;
uint8_t* g_dma_va = nullptr;
std::vector<uint32_t>* g_dump = nullptr; // the words of every list
uint64_t g_io_ops = 0;
} // namespace

namespace fb::verite {
uint32_t mmio_read(uintptr_t base, uint32_t off, uint32_t n) {
    if (base == kFifoOut) return g_emu.pop_out();
    if (base != kRegs) return check(false, "read of %lx", static_cast<unsigned long>(base + off)), 0u;
    return g_emu.read(off, n);
}
void mmio_write(uintptr_t base, uint32_t off, uint32_t v, uint32_t n) {
    if (base != kRegs) return (void)check(false, "store of %x to %lx (CPU FIFO stores lock the card up)", v, static_cast<unsigned long>(base + off));
    g_emu.write(off, v, n);
}
uint32_t port_read(uint16_t base, uint32_t off, uint32_t n) {
    if (base != kIoPort) return check(false, "port read %x+%x", base, off), 0u;
    ++g_io_ops;
    return g_emu.read(off, n);
}
void port_write(uint16_t base, uint32_t off, uint32_t v, uint32_t n) {
    if (base != kIoPort) return (void)check(false, "port write %x+%x", base, off);
    ++g_io_ops;
    g_emu.write(off, v, n);
}
uint8_t r8(uintptr_t base, uint32_t off) { return static_cast<uint8_t>(mmio_read(base, off, 1)); }
uint16_t r16(uintptr_t base, uint32_t off) { return static_cast<uint16_t>(mmio_read(base, off, 2)); }
uint32_t r32(uintptr_t base, uint32_t off) { return mmio_read(base, off, 4); }
void w8(uintptr_t base, uint32_t off, uint8_t v) { mmio_write(base, off, v, 1); }
void w16(uintptr_t base, uint32_t off, uint16_t v) { mmio_write(base, off, v, 2); }
void w32(uintptr_t base, uint32_t off, uint32_t v) { mmio_write(base, off, v, 4); }
uint8_t io_r8(uint16_t base, uint32_t off) { return static_cast<uint8_t>(port_read(base, off, 1)); }
uint16_t io_r16(uint16_t base, uint32_t off) { return static_cast<uint16_t>(port_read(base, off, 2)); }
uint32_t io_r32(uint16_t base, uint32_t off) { return port_read(base, off, 4); }
void io_w8(uint16_t base, uint32_t off, uint8_t v) { port_write(base, off, v, 1); }
void io_w16(uint16_t base, uint32_t off, uint16_t v) { port_write(base, off, v, 2); }
void io_w32(uint16_t base, uint32_t off, uint32_t v) { port_write(base, off, v, 4); }
} // namespace fb::verite

namespace {

using fb::g_verite;

constexpr uint32_t kLocal = 16u << 20;

std::vector<uint8_t> read_file(const char* path) {
    std::ifstream f(path, std::ios::binary);
    return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

// A module image without code, for runs without v2000gl.uc: the model checks the load, not the instructions
std::vector<uint8_t> synthetic_module() {
    std::vector<uint8_t> e(52 + 32 + 256);
    auto be = [&](uint32_t at, uint32_t v, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) e[at + i] = static_cast<uint8_t>(v >> 8 * (n - 1 - i));
    };
    be(0, 0x7f454c46u, 4), e[4] = 1, e[5] = 2, e[6] = 1;
    be(16, 2, 2), be(18, 0x5a5a, 2), be(20, 1, 4), be(24, 0x8000, 4), be(28, 52, 4), be(40, 52, 2), be(42, 32, 2), be(44, 1, 2);
    be(52, 1, 4), be(56, 84, 4), be(60, 0x8000, 4), be(64, 0x8000, 4), be(68, 256, 4), be(72, 512, 4), be(76, 5, 4);
    for (uint32_t i = 0; i < 256; ++i) e[84 + i] = static_cast<uint8_t>(i * 37 + 11);
    return e;
}
std::vector<uint8_t> g_module;
bool g_real_module = false;

uint32_t aperture_of(PipeFmt f) { return fb::aperture_for(P::fmt_info(f).bytes); }

void open_card(uint32_t aperture = 0) {
    g_emu = emu::Verite{};
    g_emu.vram.assign(kLocal - fb::kUcReserve, 0);
    g_emu.error = [](const std::string& s) { check(false, "card: %s (%s)", s.c_str(), g_where.c_str()); };
    g_emu.host = [](uint32_t pa, uint32_t n) -> uint8_t* {
        if (pa < kDmaPa || uint64_t{pa} - kDmaPa + n > 2 * fb::kDmaPairBlock + 2 * fb::kDmaBufBytes) return nullptr;
        if (g_dump && n > 8) // the words of a list, not its pairs
            for (uint32_t i = 0; i < n; i += 4) g_dump->push_back(emu::le32(g_dma_va + (pa - kDmaPa) + i));
        return g_dma_va + (pa - kDmaPa);
    };
    g_emu.ddc_out = [](uint32_t v) { g_ddc.update(v & 0x40u, !(v & 0x20u)); };
    g_emu.ddc_in = [] { return (g_ddc.scl ? 0x40u : 0u) | (g_ddc.line_sda() ? 0x80u : 0u); };
    if (const char* e = getenv("VERITE_DBG")) { // scene,x,y
        static std::string scene;
        static int dx, dy;
        char buf[64];
        if (sscanf(e, "%63[^,],%d,%d", buf, &dx, &dy) == 3) scene = std::string("scene ") + buf;
        g_emu.dbg = [](int x, int y) { return x == dx && y == dy && g_where.size() >= scene.size() && g_where.compare(g_where.size() - scene.size(), scene.size(), scene) == 0; };
    }
    g_emu.image = g_module;
    g_dma.assign(2 * fb::kDmaPairBlock + 2 * fb::kDmaBufBytes + fb::kDmaPairBlock, 0);
    g_dma_va = g_dma.data() + (-reinterpret_cast<uintptr_t>(g_dma.data()) & (fb::kDmaPairBlock - 1));
    fb::VeriteDev& d = g_verite;
    d = fb::VeriteDev{};
    d.regs = kRegs, d.fifo_out = kFifoOut, d.device = fb::kDevV2x00, d.has_3d = true;
    d.mem = reinterpret_cast<volatile uint32_t*>(g_emu.low.data()), d.vram = kLocal;
    d.dma_va = reinterpret_cast<uintptr_t>(g_dma_va), d.dma_pa = kDmaPa;
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), d.base.vram_bytes = kLocal - fb::kUcReserve;
    d.base.width = kW, d.base.height = kH, d.base.pitch = kW * 4, d.base.bpp = 32, d.base.mode_missing = on_missing;
    d.base.depths = fb::kDepth8 | fb::kDepth15 | fb::kDepth16 | fb::kDepth32;
    d.base.hw_flush = fb::verite_flush, d.base.hw_wait_idle = fb::verite_wait_idle;
    fb::set_aperture(&d, aperture);
    fb::w32(d.regs, fb::kCrtcCtl, 0x1000 | 0x40); // video on, DDC clock released
    check(fb::ucode_install(&d, g_module.data(), g_module.size()) && d.uc_running, "microcode start");
    fb::g_fw = g_module.data(), fb::g_fw_len = g_module.size();
    fb::init_2d(d.base), fb::init_pipe(d.base);
    g_rig.name = "Verite V2x00", g_rig.dev = &d.base, g_rig.vram = &g_emu.vram, g_rig.units = 1;
    g_rig.lod_clamps = g_rig.lod_bias = g_rig.stipple4 = g_rig.persp_mip = false;
    g_rig.classics = 1u << kModulateEnv | 1u << kReplaceEnv | 1u << kDecal;
    g_rig.depth_for = [](PipeFmt) { return PipeFmt::kZ16Unorm; };
    // The CPU sees linear surfaces in the engine's order at the pixel size of the aperture mode: the screen's
    g_rig.color_target = [](PipeFmt f) { fb::set_aperture(&g_verite, aperture_of(f)); };
    // What the card draws without notes: one level and filter per texture, alpha above a threshold, no specular sum
    // with a texture, GL_CLAMP of nearest texels. One scene in four leaves the alpha test and sum to software.
    g_rig.scene = [](P::State& st, P::Fixed& f) {
        P::Sampler& s = st.tex[1][0].samp;
        s.mip = abi::PipeMipFilter::kNone, s.min = s.mag;
        for (abi::PipeWrap& w : s.wrap)
            if (w == abi::PipeWrap::kClamp && s.mag == abi::PipeFilter::kLinear) w = abi::PipeWrap::kClampToEdge;
        if (one_in(4)) return;
        if (f.alpha_func != PipeCompare::kAlways && f.alpha_func != PipeCompare::kNever && f.alpha_func != PipeCompare::kGreater &&
            f.alpha_func != PipeCompare::kGreaterEqual)
            f.alpha_func = PipeCompare::kGreater;
        if (fb::tnl::tex_units(st)) f.frag_flags &= ~abi::kPipeFragColorSum;
    };
    g_rig.caps = {}, d.base.pipe_caps(dev(), g_rig.caps);
    g_rig.open = [] { open_card(); };
    g_rig.finish = [] {
        fb::verite_wait_idle(dev());
        check(g_emu.fifo.empty() && !g_emu.halted && !g_verite.dead, "%s: microcode waits for %u words", g_where.c_str(), static_cast<uint32_t>(g_emu.fifo.size()));
    };
    g_rig.counts = [] {
        char s[200];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        snprintf(s, sizeof(s), "%lu triangles, %lu blits, %lu lists, %lu words, %lu state writes, %lu left out", n(g_emu.triangles), n(g_emu.blits),
                 n(g_emu.lists), n(g_emu.words), n(g_emu.states), n(g_verite.state_skips));
        return std::string(s);
    };
}

// The microcode loads and starts only as the monitor of the X driver leaves it; broken images are refused
void test_firmware() {
    g_where = "firmware";
    open_card();
    check(g_emu.running && !g_emu.halted, "%s module started", g_real_module ? "v2000gl.uc" : "synthetic");
    std::vector<uint8_t> bad = g_module;
    bad[5] = 1; // little-endian
    check(!fb::ucode_install(&g_verite, bad.data(), bad.size()) && !g_verite.uc_running, "little-endian image refused");
    bad = g_module, bad[24] = 0, bad[25] = 0, bad[26] = 0x10, bad[27] = 0; // entry inside the context block
    check(!fb::ucode_install(&g_verite, bad.data(), bad.size()), "entry below the module refused");
    check(fb::ucode_install(&g_verite, g_module.data(), g_module.size()) && g_emu.running, "started again");
}

// The PLL settings for every clock are within 1 % and inside the VCO and reference ranges
void test_pll() {
    uint32_t bad = 0, worst = 0;
    for (uint32_t khz = 25000; khz <= fb::kMaxClock; khz += 250) {
        uint32_t v, got;
        if (!fb::pll_value(khz, v, got)) {
            if (++bad < 5) printf("  no PLL settings for %u kHz\n", khz);
            continue;
        }
        const uint32_t n = v >> 13 & 63, p = v >> 9 & 15, m = v & 511;
        const double ref = 14318.18 / n, vco = ref * m, out = vco / p;
        worst = std::max(worst, static_cast<uint32_t>(std::fabs(out - khz) * 10000 / khz));
        bad += ref < 1000 || ref > 3000 || vco < 125000 || vco > 250000;
    }
    check(!bad && worst <= 100, "PLL: %u clocks without settings, largest error %u/10000", bad, worst);
}

std::vector<uint8_t> edid_1024x768() {
    std::vector<uint8_t> e(128);
    const uint8_t head[] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x38, 0xa3, 0x01, 0x00, 0, 0, 0, 0, 1, 20, 1, 3, 0x0e, 30, 23, 0x78, 0x0a};
    memcpy(e.data(), head, sizeof(head));
    const uint8_t dtd[18] = {0x64, 0x19, 0x00, 0x40, 0x41, 0x00, 0x26, 0x30, 0x18, 0x88, 0x36, 0x00, 0x2c, 0x01, 0x11, 0x00, 0x00, 0x18};
    memcpy(&e[54], dtd, sizeof(dtd));
    for (int i = 72; i < 126; i += 18) e[i + 3] = 0x10; // empty descriptors
    uint8_t sum = 0;
    for (int i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + e[i]);
    e[127] = static_cast<uint8_t>(-sum);
    return e;
}

// The EDID through the DDC lines, the mode from it at each depth: CRT registers, DAC, palette, aperture, scanout
void test_display() {
    open_card();
    g_where = "display";
    g_ddc = emu::DdcSlave{}, g_ddc.edid = edid_1024x768();
    check(fb::verite_display_init(&g_verite), "display init");
    fb::FbDev& b = g_verite.base;
    check(b.edid_len == 128 && !memcmp(b.edid_data, g_ddc.edid.data(), 128), "EDID through DDC: %u bytes", static_cast<uint32_t>(b.edid_len));
    check(b.width == 1024 && b.height == 768 && b.bpp == 32, "preferred mode %ux%u %u bpp", b.width, b.height, b.bpp);
    for (const uint32_t depth : {8u, 15u, 16u, 32u}) {
        check(fb::verite_hw_set_mode(&b, 1024, 768, depth), "mode at depth %u", depth);
        const uint32_t cpp = fb::depth_bpp(depth) / 8;
        const uint32_t horz = g_emu.reg32(fb::kCrtcHorz), vert = g_emu.reg32(fb::kCrtcVert), ctl = g_emu.reg32(fb::kCrtcCtl);
        check(b.depth() == depth && b.bpp == cpp * 8 && b.pitch == 1024 * cpp && b.fb_bytes == 1024u * 768 * cpp, "depth %u: screen format", depth);
        check(horz == (127u | 19u << 9 | 16u << 16 | 2u << 21) && vert == (767u | 28u << 11 | 5u << 17 | 2u << 20), "depth %u: timing %x %x", depth, horz, vert);
        check((ctl & 15u) == fb::scrn_fmt(depth) && (ctl & 0x1c00u) == 0x1c00u && !(ctl & 0x300u), "depth %u: CRTCCtl %x", depth, ctl);
        check(g_emu.endian == fb::aperture_for(cpp) && g_emu.reg32(fb::kFrameBaseA) == fb::kUcReserve && g_emu.reg[fb::kCrtcTest] == fb::kVideoLatency,
              "depth %u: aperture %u, frame base", depth, g_emu.endian);
        check(g_emu.dac[fb::kDacCr1 - 0xb0] == (depth == 8 ? 0x40 : depth == 32 ? 0x10 : depth == 16 ? 0x38 : 0x30) && g_emu.dac[fb::kDacPixMask - 0xb0] == 0xff,
              "depth %u: DAC", depth);
        uint32_t pll, khz;
        check(fb::pll_value(65000, pll, khz) && g_emu.reg32(fb::kPclkPll) == pll, "depth %u: pixel PLL", depth);
        if (depth == 8) {
            uint32_t pal_bad = 0;
            for (uint32_t i = 0; i < 256; ++i) pal_bad += g_emu.palette[i] != fb::rgb332_palette(i);
            check(!pal_bad, "%u palette entries", pal_bad);
        }
        // the 2D hooks take the screen's pixel size; the CPU sees host values
        const uint32_t px = depth == 8 ? 0x5a : depth == 32 ? 0x123456 : 0x7bcd;
        check(b.hw_fill_rect(&b, 4096, 1024, 3, 2, 5, 4, px), "depth %u: fill", depth);
        fb::verite_wait_idle(&b);
        uint32_t wrong = 0;
        for (uint32_t y = 0; y < 8; ++y)
            for (uint32_t x = 0; x < 12; ++x) {
                uint32_t v = 0;
                memcpy(&v, &g_emu.vram[4096 + (y * 1024 + x) * cpp], cpp);
                wrong += v != (x >= 3 && x < 8 && y >= 2 && y < 6 ? px : 0u);
            }
        check(!wrong, "depth %u: %u pixels of a fill", depth, wrong);
        std::fill(g_emu.vram.begin(), g_emu.vram.begin() + (1 << 20), 0);
    }
    check(!fb::verite_hw_set_mode(&b, 1024, 768, 24) && b.depth() == 32, "no packed 24 bit pixels");
    check(fb::verite_hw_set_scanout(&b, 0x300000, false) && g_emu.reg32(fb::kFrameBaseA) == 0x300000 + fb::kUcReserve, "scanout address");
    check(g_emu.running && !g_emu.halted, "microcode runs after the mode changes");
}

// Fills and copies of 1, 2 and 4 byte pixels on linear surfaces in every aperture mode: the CPU sees what it would
// have written itself; copies the engine cannot keep in order are refused and change nothing
void test_aperture(uint32_t rounds) {
    for (const uint32_t mode : {0u, 1u, 3u}) {
        open_card(mode);
        g_where = "aperture mode " + std::to_string(mode);
        std::vector<uint8_t>& m = g_emu.vram;
        for (uint32_t i = 0; i < (2u << 20); ++i) m[i] = static_cast<uint8_t>(rnd(256));
        std::vector<uint8_t> want = m;
        uint32_t refused = 0;
        for (uint32_t r = 0; r < rounds; ++r) {
            const uint32_t cpp = 1u << rnd(3), pitch = cpp * (16 + rnd(300)) & ~3u, w = 1 + rnd(pitch / cpp - 1), h = 1 + rnd(20);
            const uint32_t at = 4 * rnd(200000), x = rnd(pitch / cpp - w + 1), y = rnd(30);
            fb::FbDev* b = dev();
            std::string op = "fill";
            if (rnd(2)) {
                uint32_t px = rnd(~0u) & (cpp == 4 ? ~0u : (1u << 8 * cpp) - 1);
                check(b->hw_fill_area(b, {at, pitch, x, y}, w, h, cpp, px), "%s: fill of %u byte pixels", g_where.c_str(), cpp);
                for (uint32_t j = 0; j < h; ++j)
                    for (uint32_t i = 0; i < w; ++i) memcpy(&want[at + (y + j) * pitch + (x + i) * cpp], &px, cpp);
            } else {
                const bool same = rnd(2);
                const uint32_t from = same ? at : 4 * rnd(200000), sx = same ? std::min(x + rnd(5), pitch / cpp - w) : rnd(pitch / cpp - w + 1), sy = same ? y + rnd(3) : rnd(30);
                if (!same && from < at + (y + h + 30) * pitch && at < from + (sy + h + 30) * pitch) continue; // the hook copies within one surface
                const bool ok = b->hw_copy_area(b, {at, pitch, x, y}, {from, pitch, sx, sy}, w, h, cpp);
                op = "copy from " + std::to_string(sx) + "," + std::to_string(sy) + " of " + std::to_string(from);
                const bool phase = fb::native(&g_verite, cpp) || (x * cpp & 3u) == (sx * cpp & 3u);
                check(ok == phase, "%s: copy of %u byte pixels from %u to %u: %d", g_where.c_str(), cpp, sx, x, ok);
                if (ok) {
                    std::vector<uint8_t> rows(size_t{w} * cpp * h);
                    for (uint32_t j = 0; j < h; ++j) memcpy(&rows[j * w * cpp], &want[from + (sy + j) * pitch + sx * cpp], w * cpp);
                    for (uint32_t j = 0; j < h; ++j) memcpy(&want[at + (y + j) * pitch + x * cpp], &rows[j * w * cpp], w * cpp);
                } else {
                    ++refused;
                }
            }
            g_rig.finish();
            if (m != want) {
                const size_t i = static_cast<size_t>(std::mismatch(m.begin(), m.end(), want.begin()).first - m.begin());
                printf("  %s: %ux%u at %u,%u of %x, first byte that differs %zx: %02x, not %02x\n", op.c_str(), w, h, x, y, at, i, m[i], want[i]);
            }
            if (!check(m == want, "%s: memory after round %u (%u byte pixels, pitch %u)", g_where.c_str(), r, cpp, pitch)) break;
        }
        check(mode != 0 || rounds < 200 || refused, "%s: copies refused", g_where.c_str());
    }
}

// What the hardware has not is named
void test_notes() {
    open_card();
    const P::Texture tex = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt);
    auto run = [&](const char* name, bool t, auto&& set) { expect_note(name, t ? &tex : nullptr, [] { return g_emu.triangles; }, set); };
    run("blend factor", false, [](P::State& s, P::Fixed&) { s.blend[0].src_rgb = s.blend[0].src_a = abi::PipeBlendFactor::kConstColor; });
    run("blend equation", false, [](P::State& s, P::Fixed&) { s.blend[0].eq_rgb = s.blend[0].eq_a = abi::PipeBlendEq::kSubtract; });
    run("separate alpha blending", false, [](P::State& s, P::Fixed&) { s.blend[0].src_a = abi::PipeBlendFactor::kZero; });
    run("stencil", false, [](P::State& s, P::Fixed&) { s.ds.stencil = true; });
    run("polygon stipple", false, [](P::State& s, P::Fixed&) { s.rs.flags |= abi::kPipeRsPolyStipple; });
    run("alpha test function", false, [](P::State&, P::Fixed& f) { f.alpha_func = PipeCompare::kLess; });
    run("texture environment", true, [](P::State&, P::Fixed& f) { classic_env(f.unit[0].env, kBlendEnv, 1); });
    run("texture wrap", true, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClampToBorder; });
    run("GL_CLAMP with a linear filter", true, [](P::State& s, P::Fixed&) {
        P::Sampler& m = s.tex[1][0].samp;
        m.wrap[1] = abi::PipeWrap::kClamp, m.min = m.mag = abi::PipeFilter::kLinear;
    });
    run("texture level of detail per triangle", true, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.mip = abi::PipeMipFilter::kNearest; });
    run("separate specular colour with a texture", true, [](P::State&, P::Fixed& f) { f.frag_flags |= abi::kPipeFragColorSum; });
    printf("notes: %u states drawn in software\n", g_note_software);
}

// Levels by the texel to pixel ratio of each triangle: a quad that scales a mipmapped texture by 1/4 samples level 2
void test_triangle_levels() {
    open_card();
    g_where = "level per triangle";
    P::TexBinding b;
    b.tex = make_texture(PipeTexTarget::k2D, 64, 64, PipeFmt::kB8G8R8A8Unorm, 7, kTexAt);
    b.samp.mip = abi::PipeMipFilter::kNearest, b.samp.min = b.samp.mag = abi::PipeFilter::kNearest;
    for (uint32_t l = 0; l < 7; ++l) { // every level one colour
        const uint32_t n = 64u >> l;
        std::vector<uint32_t> px(size_t{n} * n, 0xff000000u | (l * 0x242424u + 0x102030u));
        check(dev()->pipe_tex_write(dev(), b.tex, l, 0, 0, 0, n, n, px.data()), "level %u written", l);
    }
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    f->unit[0].flags = abi::kPipeEnvEnable, classic_env(f->unit[0].env, kReplaceEnv, 1);
    st->tex[1][0] = b;
    for (const uint32_t size : {64u, 32u, 16u, 8u}) {
        Triangles tri;
        random_triangles(tri, 2, 1, *st, false, false, false);
        const float q[6][4] = {{0, 0, 0, 0}, {1, 0, 1, 0}, {1, 1, 1, 1}, {0, 0, 0, 0}, {1, 1, 1, 1}, {0, 1, 0, 1}};
        for (uint32_t i = 0; i < 6; ++i) {
            fb::tnl::Vertex& v = *reinterpret_cast<fb::tnl::Vertex*>(&tri.data[i * tri.b.stride]);
            v.x = 10 + q[i][0] * static_cast<float>(size), v.y = 10 + q[i][1] * static_cast<float>(size), v.rhw = 1;
            float* tc = &tri.data[i * tri.b.stride + 6];
            tc[0] = q[i][2], tc[1] = q[i][3], tc[2] = 0, tc[3] = 1;
        }
        g_notes.clear();
        check(dev()->draw_tris(dev(), *st, tri.b), "draw");
        g_rig.finish();
        const uint32_t level = static_cast<uint32_t>(std::log2(64.0 / size)), want = 0xff000000u | (level * 0x242424u + 0x102030u);
        const std::vector<uint32_t> px = pixels(st->color[0], true);
        uint32_t bad = 0;
        for (uint32_t y = 10; y < 10 + size; ++y)
            for (uint32_t x = 10; x < 10 + size; ++x) bad += px[y * kW + x] != want;
        check(!bad && g_notes.count("texture level of detail per triangle"), "%s: %u pixels, %u pixels not of level %u", g_where.c_str(), size, bad, level);
    }
}

// A DMA error resets the engine, the microcode starts again and the next draws work
void test_lockup() {
    open_card();
    g_where = "lockup";
    fb::FbDev* b = dev();
    check(b->hw_fill_rect(b, 0, kW, 0, 0, 8, 8, 0x112233), "fill before");
    fb::verite_flush(b);
    g_emu.reg[fb::kIntr] |= fb::kIntrDmaErr; // the list in flight failed
    g_emu.list = false, g_emu.list_at |= 1u;
    g_emu.stuck = true;
    check(b->hw_fill_rect(b, 0, kW, 0, 0, 8, 8, 0x445566), "fill after the error");
    fb::verite_wait_idle(b);
    check(g_verite.lockups == 1 && !g_verite.dead && g_emu.running, "%u lockups, microcode running again", static_cast<uint32_t>(g_verite.lockups));
    check(b->hw_fill_rect(b, 0, kW, 0, 0, 8, 8, 0x778899), "fill after the reset");
    g_rig.finish();
    uint32_t v;
    memcpy(&v, &g_emu.vram[0], 4);
    check(v == 0x778899, "pixel after the reset: %x", v);
}

// The words of a small scene for the microcode simulator (tools/rendition/vreplay.py), with what the model counted
int dump(const char* path) {
    std::vector<uint32_t> words;
    open_card();
    g_dump = &words;
    g_where = "dump";
    fb::FbDev* b = dev();
    b->hw_fill_rect(b, 0, kW, 4, 4, 40, 30, 0x204060);
    b->hw_blit_2d(b, 0, 0, kW, 60, 4, 4, 4, 40, 30);
    const P::Texture tex = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB5G6R5Unorm, 1, kTexAt);
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt), st->zs = window(PipeFmt::kZ16Unorm, kDepthAt);
    for (uint32_t kind = 0; kind < 4; ++kind) { // flat, depth, texture, texture with depth and fog
        st->ds.depth_test = kind & 1, st->ds.depth_write = true;
        f->unit[0].flags = kind & 2 ? abi::kPipeEnvEnable : 0, f->fog = kind == 3 ? abi::PipeFog::kLinear : abi::PipeFog::kOff;
        if (kind & 2) st->tex[1][0].tex = tex, classic_env(f->unit[0].env, kModulateEnv, 1);
        Triangles tri;
        random_triangles(tri, 3, kind & 2 ? 1 : 0, *st, false, false, false);
        dev()->draw_tris(dev(), *st, tri.b);
    }
    g_rig.finish();
    g_dump = nullptr;
    FILE* o = fopen(path, "w");
    if (!o) return 1;
    for (const uint32_t w : words) fprintf(o, "%08x\n", w);
    fclose(o);
    printf("model: %lu words, %lu triangles, %lu blits\n", static_cast<unsigned long>(words.size()), static_cast<unsigned long>(g_emu.triangles),
           static_cast<unsigned long>(g_emu.blits));
    for (const uint32_t r : {fb::kSrcBase, fb::kSrcMode, fb::kSrcMask, fb::kStride, fb::kDstBase, fb::kDstMode, fb::kDstFmt, fb::kPMask, fb::kScissorX,
                             fb::kScissorY, fb::kZBase, fb::kFogColor, fb::kAlphaThres})
        printf("pe %u %x\n", r, g_emu.pe[r]);
    return g_fail ? 1 : 0;
}

// Rendition Verite V1000 (1163:0001): serial PLL + Bt485A clock doubler, V1000 stride table,
// BAR1 I/O-port and BAR2 MMIO modesetting, 8/16/32 bpp (15 & 24 bpp refused), zero microcode reserve,
// scanout flips, and refusal of V2x00 microcode.
void test_v1000() {
    g_where = "V1000";
    // V1000 serial PLL across 25..135 MHz
    uint32_t bad = 0, worst = 0;
    bool saw_double = false, saw_normal = false;
    for (uint32_t khz = 25000; khz <= fb::kMaxClockV1000; khz += 250) {
        uint32_t val = 0, got = 0;
        bool dbl = false;
        if (!fb::v1000_pll_value(khz, val, got, dbl)) {
            if (++bad < 5) printf("  no V1000 PLL settings for %u kHz\n", khz);
            continue;
        }
        const uint32_t m = ((val >> 10) & 0xffu) + 2u, p = (val >> 8) & 3u, n = (val & 0xffu) + 2u;
        const uint32_t p_eff = dbl ? p - 1u : p;
        const double pcf = 14318.18 / n, vco = pcf * 2.0 * m, out = vco / (1u << p_eff);
        worst = std::max(worst, static_cast<uint32_t>(std::fabs(out - khz) * 10000 / khz));
        bad += pcf < 200 || pcf > 5000 || vco < 25000 || vco > 135000 || (dbl != (got > 110000));
        saw_double |= dbl, saw_normal |= !dbl;
    }
    check(!bad && worst <= 100 && saw_double && saw_normal, "V1000 PLL: %u bad, worst %u/10000, dbl=%d norm=%d",
          bad, worst, saw_double, saw_normal);
    uint32_t dummy_v, dummy_k;
    bool dummy_d;
    check(!fb::v1000_pll_value(136000, dummy_v, dummy_k, dummy_d), "V1000 PLL rejects > 135 MHz");

    // V1000 stride table excludes V2000-only stride0 codes 5..7 (e.g. 800->1024, 1600->2048, 3200->4096)
    check(fb::screen_pitch(640, true) == 640 && fb::screen_pitch(800, true) == 1024 &&
              fb::screen_pitch(1600, true) == 2048 && fb::screen_pitch(3200, true) == 4096 &&
              fb::screen_pitch(800, false) == 800 && fb::screen_pitch(1600, false) == 1600,
          "V1000 vs V2000 stride codes");

    // Test both BAR1 I/O-port mode (typical V1000) and BAR2 MMIO mode
    for (const bool use_io : {true, false}) {
        g_emu = emu::Verite{};
        g_emu.is_v1000 = true;
        g_emu.vram.assign(4u << 20, 0);
        g_emu.error = [](const std::string& s) { check(false, "V1000 card: %s (%s)", s.c_str(), g_where.c_str()); };
        g_io_ops = 0;

        fb::VeriteDev& d = g_verite;
        d = fb::VeriteDev{};
        d.device = fb::kDevV1000, d.has_3d = false, d.uc_reserve = 0;
        d.regs = use_io ? 0 : kRegs;
        d.io_port = use_io ? kIoPort : 0;
        d.mem = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), d.vram = 4u << 20;
        d.base.name = "rendition-v1000";
        d.base.pixels = d.mem, d.base.vram_bytes = d.vram;
        d.base.hw_present = true, d.base.hw_2d_accel = d.base.hw_3d_accel = false;
        d.base.hw_flush = fb::verite_flush, d.base.hw_wait_idle = fb::verite_wait_idle;
        d.base.hw_set_mode = fb::verite_hw_set_mode, d.base.hw_set_scanout = fb::verite_hw_set_scanout;
        d.base.depths = fb::kDepth8 | fb::kDepth16 | fb::kDepth32;

        // V1000 refuses V2x00 microcode
        check(!fb::ucode_install(&d, g_module.data(), g_module.size()) && !d.uc_running, "V1000 refuses v2000gl.uc");
        check(fb::verite_display_init(&d), "V1000 display init (%s)", use_io ? "I/O" : "MMIO");
        check(!use_io || g_io_ops > 0, "V1000 I/O path used port operations");
        check(d.base.edid_len == 0, "V1000 skips V2x00 DDC2");
        check(d.base.width == 1024 && d.base.height == 768 && d.base.bpp == 16 && d.base.pitch == 2048,
              "V1000 4MB initial mode %ux%u %ubpp pitch %u", d.base.width, d.base.height, d.base.bpp, d.base.pitch);

        fb::FbDev& b = d.base;
        // 15 bpp and 24 bpp refused on V1000
        check(!fb::verite_hw_set_mode(&b, 640, 480, 15) && !fb::verite_hw_set_mode(&b, 640, 480, 24), "V1000 refuses 15 and 24 bpp");
        // 8, 16, 32 bpp at 800x600 (exercises V1000 stride rounding: 1024/2048/4096) and 1024x768
        for (const uint32_t depth : {8u, 16u, 32u}) {
            const uint32_t latches_before = g_emu.v1k_pll_latches;
            check(fb::verite_hw_set_mode(&b, 800, 600, depth), "V1000 800x600 depth %u", depth);
            const uint32_t cpp = fb::depth_bpp(depth) / 8;
            check(b.pitch == 1024u * cpp && g_emu.endian == fb::aperture_for(cpp), "V1000 800x600 depth %u: pitch %u endian %u",
                  depth, b.pitch, g_emu.endian);
            check(g_emu.v1k_pll_latches == latches_before + 1, "V1000 serial PLL latched");
            check(g_emu.reg32(fb::kFrameBaseA) == 0, "V1000 FrameBaseA starts at 0 (no ucode reserve)");
            check((g_emu.reg32(fb::kMemCtl) & 0x00ff2000u) == fb::kMemCtlDefaultRefresh, "V1000 MemCtl refresh %x", g_emu.reg32(fb::kMemCtl));
            check((g_emu.reg32(fb::kCrtcCtl) & 0x40u) == 0, "V1000 CRTCCtl omits V2x00 DDC bit");
            check(g_emu.dac[fb::kDacCr3 - 0xb0] == 0, "V1000 clock doubler off at 40 MHz");
            if (depth == 8) {
                uint32_t pal_bad = 0;
                for (uint32_t i = 0; i < 256; ++i) pal_bad += g_emu.palette[i] != fb::rgb332_palette(i);
                check(!pal_bad, "V1000 8bpp palette (%u bad)", pal_bad);
            }
        }
        // 1280x1024@60 (108 MHz -> Bt485A doubler off) at 8 bpp and 16 bpp
        check(fb::verite_hw_set_mode(&b, 1280, 1024, 8), "V1000 1280x1024x8");
        check(b.pitch == 1280 && g_emu.dac[fb::kDacCr3 - 0xb0] == 0, "V1000 1280x1024x8 pitch %u dac3 %x", b.pitch, g_emu.dac[fb::kDacCr3 - 0xb0]);
        check(fb::verite_hw_set_mode(&b, 1280, 1024, 16), "V1000 1280x1024x16");
        check(b.pitch == 2560 && g_emu.dac[fb::kDacCr3 - 0xb0] == 0, "V1000 1280x1024x16 pitch %u dac3 %x", b.pitch, g_emu.dac[fb::kDacCr3 - 0xb0]);
        // Scanout flip on V1000
        check(fb::verite_hw_set_scanout(&b, 0x100000, false) && g_emu.reg32(fb::kFrameBaseA) == 0x100000, "V1000 scanout flip");
        check(!fb::verite_hw_set_scanout(&b, 0x100004, false), "V1000 scanout 8-byte alignment");
    }
}

} // namespace

int main(int argc, char** argv) {
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    if (const char* uc = getenv("VERITE_UC")) g_module = read_file(uc), g_real_module = !g_module.empty();
    if (!g_real_module) g_module = synthetic_module();
    printf("microcode: %s\n", g_real_module ? getenv("VERITE_UC") : "synthetic module (VERITE_UC not set)");
    if (argc > 2 && !strcmp(argv[1], "--dump")) return dump(argv[2]);
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    test_firmware(), test_pll(), test_display(), test_v1000(), test_aperture(rounds), test_notes(), test_triangle_levels(), test_lockup();
    open_card();
    test_upload(), test_levels(), test_2d(rounds), test_render_to_texture(rounds), test_pictures(rounds), test_max_lod();
    printf("VERITE TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0);
}
