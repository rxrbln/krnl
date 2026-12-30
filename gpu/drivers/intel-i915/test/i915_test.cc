// Host test of the Intel Gen3 driver's fixed-function hooks: the commands and pixel shaders it sends to an emulated GPU
// give the picture the software pipe draws from the same state and triangles
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define GPU_TEST_REAL_I915
#define main fixed_main
#include "gpu-srv/test/fixed_test.cc"
#undef main
namespace usr {
static uint64_t test_time;
static uint64_t test_clock_us(abi::IoRing&) { return test_time; }
}
#define clock_us test_clock_us
#include "drivers/intel-i915/driver.cc"
#undef clock_us
#include "drivers/intel-i915/i915_display.cc"
#include "drivers/intel-i915/i915_2d.cc"
#include "drivers/intel-i915/i915_3d.cc"
namespace fb { using namespace i915; }
#include "drivers/intel-i915/test/emu.h"
#include "drivers/common/test/fixed_driver.h"

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;
enum class ProbeFault { None, Pixel, Guard, Fence };
static ProbeFault fault = ProbeFault::None;

namespace fb::i915 {
uint32_t r32(uintptr_t, uintptr_t off) { return g_emu.read(static_cast<uint32_t>(off)); }
void w32(uintptr_t, uintptr_t off, uint32_t v) {
    if (fault != ProbeFault::None && off == kRegPrb0Tail && g_i915.fence_seq == 2) {
        if (fault == ProbeFault::Fence) return;
        g_emu.vram[g_i915.hws_addr - 4096 + (fault == ProbeFault::Guard ? 3072 : 0)] ^= 1;
    }
    g_emu.write(static_cast<uint32_t>(off), v);
}
} // namespace fb::i915

namespace {

using fb::g_i915;
constexpr uint32_t kVramBytes = 16u << 20;
alignas(4096) uint8_t g_dma[fb::kDmaTotalBytes];

bool fragment(const P::State& st, uint32_t units, const emu::Color& primary, const emu::Color* tex, emu::Color& out) {
    fb::i915::Commands c;
    fb::i915::fragment_constants(st, units, c);
    const uint32_t at = c.n;
    fb::i915::fragment_program(st, units, 0, c);
    emu::Card card;
    bool ok = true;
    card.error = [&ok](const std::string& s) { ok = false, printf("%s\n", s.c_str()); };
    card.execute(c.dw, at), card.execute(c.dw + at, c.n - at);
    emu::Color t[11] = {};
    t[fb::i915::kTDiffuse] = primary;
    out = card.shader.run(t, card.constants, card.constants_set, [tex](uint32_t unit, uint32_t, bool, const auto*) { return tex[unit]; });
    return ok && card.shader.declared_s == units;
}

enum Chip { kI915, kI945, kG33, kChips };
void open_gpu(Chip chip) {
    const bool i945 = chip != kI915; // layouts of textures
    g_emu = emu::Card{};
    g_emu.i945 = i945;
    g_emu.vram.assign(kVramBytes, 0), std::fill(g_vram.begin(), g_vram.end(), 0), std::fill(std::begin(g_dma), std::end(g_dma), 0);
    g_emu.status_in_gtt = chip == kG33, g_emu.system = g_dma, g_emu.system_pa = 0x01000000, g_emu.system_size = sizeof(g_dma);
    g_emu.error = [](const std::string& s) { check(false, "GPU: %s (%s)", s.c_str(), g_where.c_str()); };
    fb::I915Dev& d = g_i915;
    d = fb::I915Dev{};
    d.mmio = 0x1000, d.gen = chip == kI915 ? fb::I915Gen::kI915 : chip == kI945 ? fb::I915Gen::kI945 : fb::I915Gen::kG33;
    d.ring_gtt_off = kVramBytes - fb::kRingBytes, d.ring_va = reinterpret_cast<uintptr_t>(g_emu.vram.data()) + d.ring_gtt_off;
    d.dma_va = reinterpret_cast<uintptr_t>(g_dma), d.dma_pa = g_emu.system_pa;
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data()), d.base.vram_bytes = d.ring_gtt_off - fb::kHwsBytes;
    fb::i915_place_status_page(&d, reinterpret_cast<uintptr_t>(g_emu.vram.data()), static_cast<uint32_t>(d.base.vram_bytes));
    d.base.width = kW, d.base.height = kH, d.base.pitch = kW * 4, d.base.mode_missing = on_missing;
    // of the probe, which is not part of this test
    d.base.hw_fill_rect = fb::i915_hw_fill_rect, d.base.hw_blit_2d = fb::i915_hw_blit_2d, d.base.hw_blit_mono1bpp = fb::i915_hw_blit_mono1bpp;
    fb::i915_init_pipe(d.base);
    check(fb::i915_ring_init(&d), "ring");
    g_rig.name = chip == kI915 ? "i915" : chip == kI945 ? "i945" : "G33", g_rig.dev = &d.base, g_rig.vram = &g_emu.vram, g_rig.units = fb::i915::kUnits;
    g_rig.cube_levels = g_rig.any_level = true, g_rig.cube_border = false, g_rig.level_note = i945 ? "" : fb::i915::kNoteSmallBlocks;
    g_rig.caps = {}, d.base.pipe_caps(dev(), g_rig.caps);
    g_rig.open = [chip] { open_gpu(chip); }, g_rig.fragment = fragment;
    g_rig.finish = [] {
        fb::i915_wait_idle(dev());
        check(g_emu.clean() && !g_i915.ring_reset_count, "%s: caches not written back", g_where.c_str());
    };
    g_rig.counts = [] {
        char s[120];
        auto n = [](uint64_t v) { return static_cast<unsigned long>(v); };
        snprintf(s, sizeof(s), "%lu triangles, %lu commands, %lu ring writes, %lu fills, %lu copies", n(g_emu.triangles), n(g_emu.packets), n(g_emu.kicks), n(g_emu.fills), n(g_emu.blits));
        return std::string(s);
    };
}

void test_fragment_limits() {
    namespace sh = gpu::shader;
    using namespace fb::i915;
    sh::arb::Program fp;
    constexpr char code[] = "!!ARBfp1.0\nTEMP r; TEX r, fragment.texcoord[0], texture[0], 2D; "
                            "MUL result.color, r, program.env[0]; END";
    const float env[1][4] = {{1, 1, 1, 1}};
    if (!sh::arb::compile(sh::Stage::kFragment, code, sizeof(code) - 1, {}, fp)) {
        check(false, "parse probe program");
        return;
    }
    auto& m = fp.m;
    auto accepts = [&](uint32_t units, uint32_t count) {
        Commands c;
        return lower_fragment(c, units, m, env, count);
    };
    check(accepts(1, 1), "one sampler and constant");
    check(!accepts(0, 1) && !accepts(1, 0) && !accepts(1, kConsts + 1), "unbound inputs and constants");
    auto& i = m.code[0];
    const auto saved = i;
    i.unit = 32;
    check(!accepts(1, 1), "invalid sampler index");
    i = saved, i.dst.index = 12;
    check(!accepts(1, 1), "invalid temporary");
    i = saved, i.src[0] = sh::rsrc(0);
    check(!accepts(1, 1), "unwritten texture coordinates");
    i = saved, i.src[0].rel = 0;
    check(!accepts(1, 1), "relative address");
    i = saved, i.op = sh::Op::kTxb;
    check(!accepts(1, 1), "unsupported instruction");
    i = saved, m.code.back().dst.mask = 7;
    check(!accepts(1, 1), "partial colour");
}

void test_pineview_accel() {
    using namespace fb::i915;
    abi::PciDevInfo pci{};
    auto& d = g_i915;
    d = I915Dev{};
    uint32_t ptes[6] = {0x100001, 0x101001, 0x102001, 0x103001, 0x103001, 0x103001};
    auto& bar = pci.bar[3];
    bar.size = bar.map_size = sizeof(ptes);
    bar.va = reinterpret_cast<uintptr_t>(ptes);
    check(!pineview_pages(&d, pci, kVramBytes), "no BAR3 mapping");
    bar.flags = abi::kPciBarMapped;
    check(pineview_pages(&d, pci, kVramBytes) == 3, "exclude shared scratch");
    bar.map_size = 8;
    check(pineview_pages(&d, pci, kVramBytes) == 1, "short GTT mapping");
    bar.map_size = bar.size;
    check(pineview_pages(&d, pci, 8192) == 1, "short aperture");
    for (uint32_t bad : {0u, 0x100001u, 0x102011u, ~0u}) {
        ptes[2] = bad;
        check(pineview_pages(&d, pci, kVramBytes) == 1, "stop at invalid or nonlinear PTE");
    }

    auto& fb = d.base;
    auto reset = [&] {
        g_emu = emu::Card{};
        g_emu.vram.assign(kVramBytes, 0xab);
        g_emu.status_in_gtt = true;
        g_emu.i945 = true;
        g_emu.error = [](const std::string& s) { check(false, "Pineview: %s", s.c_str()); };
        d = I915Dev{};
        d.gen = I915Gen::kPnv;
        d.lvds_active = true;
        d.gtt_valid_pages = 640;
        fb.pixels = reinterpret_cast<volatile uint32_t*>(g_emu.vram.data());
        fb.fb_bytes = fb.vram_bytes = 4096u * 600u;
    };
    reset();
    d.gtt_valid_pages = 609;
    pineview_accel(&d);
    check(!d.ring_ready && !fb.hw_2d_accel && !g_emu.kicks, "short backing");
    d.gtt_valid_pages = 640;
    g_emu.reg[kRegPrb0Ctl] = kPrb0CtlValid;
    pineview_accel(&d);
    check(!fb.hw_2d_accel && !g_emu.kicks && g_emu.reg[kRegPrb0Ctl], "preserve active ring");
    for (ProbeFault f : {ProbeFault::Pixel, ProbeFault::Guard, ProbeFault::Fence}) {
        fault = f;
        reset();
        pineview_accel(&d);
        check(!fb.hw_3d_accel && !fb.draw_tris && !fb.pipe_caps, "reject failed 3D probe");
        if (f == ProbeFault::Pixel) {
            check(fb.hw_2d_accel && fb.hw_fill_rect && d.ring_ready, "retain 2D after pixel mismatch");
        } else {
            check(!fb.hw_2d_accel && !d.ring_ready && fb.vram_bytes == fb.fb_bytes, "unsafe ring disabled");
        }
    }
    fault = ProbeFault::None;
    reset();
    pineview_accel(&d);
    check(d.ring_ready && fb.hw_2d_accel && fb.hw_fill_rect && fb.hw_blit_2d && fb.hw_wait_idle &&
          fb.hw_set_scanout && fb.hw_3d_accel && fb.draw_tris && fb.pipe_clear && !fb.hw_cursor && !fb.hw_blit_mono1bpp && !d.dma_va, "verified fixed pipe and BLTs");
    check(g_emu.fills == 1 && g_emu.blits == 1 && d.fence_seq == 2 && g_emu.triangles == 4 && fb.vram_bytes == 630u * 4096u &&
          fb.pixels[fb.fb_bytes / 4 - 1] == 0xababababu && fb.pixels[640u * 1024u] == 0xababababu,
          "offscreen test and reserved pages");
    check(!pineview_fill(&fb, 0, 8192, 0, 0, 1, 1, 0) &&
          !pineview_copy(&fb, 0, 0, 16, 0, 0, 0, ~0u, 1, 1) &&
          !pineview_fill(&fb, fb.vram_bytes - 64, 16, 15, 0, 2, 1, 0), "reject unsafe BLTs");
    abi::PipeCaps caps{};
    if (fb.pipe_caps) fb.pipe_caps(&fb, caps);
    check(caps.level == static_cast<uint32_t>(abi::PipeLevel::kSm2) && (caps.features & abi::kPipeFeatHw),
          "advertise programmable Gen3 SM2 hardware");
    P::Surface surface{};
    surface.fmt = PipeFmt::kB8G8R8A8Unorm;
    surface.width = surface.height = 16, surface.pitch = 64, surface.mem.size = 1024;
    uint32_t off, pitch;
    surface.mem.vram = fb.vram_bytes - 64u;
    check(!i915_surface(&d, surface, off, pitch), "reject target over reserved pages");
    check(!fb.hw_fence && !fb.hw_fence_passed && !d.pnv_batch, "asynchronous mode initially off");
    check(!pineview_options(&fb, true, true, true) && !fb.hw_fence, "paced vertices require a successful probe");
    check(pineview_options(&fb, true, true) && fb.hw_fence && fb.hw_fence_passed && d.pnv_batch, "enable asynchronous mode");
    check(pineview_fragment_test(&d, fb.fb_bytes), "dependent ARB pixel shader");
    auto* pixels = fb.pixels;
    pixels[1024] = 0xff123456;
    pixels[1024 + 16] = 0xff654321;
    const fb::Area dst{0, 128, 2, 1}, src{4096, 64, 0, 0};
    check(fb.hw_copy_area && fb.hw_copy_area(&fb, dst, src, 1, 2, 4), "copy between different strides");
    const auto mark = fb.hw_fence(&fb);
    const auto kicks = g_emu.kicks;
    check(mark && fb.hw_fence_passed(&fb, mark) && fb.hw_fence(&fb) == mark && g_emu.kicks == kicks, "coalesced fence");
    check(d.last_engine != 0, "fence submission must not tell scanout to skip its wait");
    i915_wait_idle(&fb);
    check(g_emu.kicks == kicks, "idle uses pending fence");
    check(pixels[34] == 0xff123456 && pixels[66] == 0xff654321, "independent BLT pitches");
    check(!pineview_copy_area(&fb, dst, src, 1, 2, 2) && !pineview_copy_area(&fb, dst, dst, 1, 2, 4) &&
          !pineview_copy_area(&fb, dst, src, 17, 2, 4) &&
          !pineview_copy_area(&fb, dst, {fb.vram_bytes, 64, 0, 0}, 1, 2, 4), "reject unsafe area copies");
#if defined(__x86_64__)
    {
        uint32_t gtt[pnv::extended]{};
        pci.vendor = 0x8086, pci.device = 0xa011, pci.slot = 2;
        auto& a = pci.bar[2];
        a.size = a.map_size = pnv::limit * pnv::page;
        a.va = reinterpret_cast<uintptr_t>(fb.pixels);
        a.flags = abi::kPciBarMapped;
        bar.size = bar.map_size = pnv::limit * 4;
        bar.va = d.gtt_va = reinterpret_cast<uintptr_t>(gtt);
        g_emu.reg[kRegPgetblCtl] = 1;
        constexpr uint32_t bsm = 0x7f800000, start = pnv::first;
        for (uint32_t i = 0; i < start - 1; ++i) gtt[i] = bsm + i * 4096 + 1;
        d.gtt_valid_pages = pineview_pages(&d, pci, a.size);
        check(pnv::space(d, pci, bsm) == 6144 && !pnv::space(d, pci, bsm + 4096), "validate stolen layout");
        --a.map_size;
        check(!pnv::space(d, pci, bsm), "short aperture for expansion");
        ++a.map_size;
        --bar.map_size;
        check(!pnv::space(d, pci, bsm), "short PTE BAR for expansion");
        ++bar.map_size;
        check(!pnv::space(d, pci, bsm, pnv::extended), "extended mapping requires both larger BARs");
        bar.size = bar.map_size = sizeof(gtt);
        a.size = a.map_size = pnv::extended * pnv::page;
        d.gtt_max_entries = pnv::extended;
        check(pnv::space(d, pci, bsm, pnv::extended) == 14336, "extended aperture capacity");
        check(!pnv::space(d, pci, bsm, pnv::extended + 1), "refuse unapproved extent");
        --a.map_size;
        check(!pnv::space(d, pci, bsm, pnv::extended) && pnv::space(d, pci, bsm) == 6144, "fall back to bounded aperture");
        ++a.map_size;
        uint32_t before[] = {~0u, 0, 0x40080000};
        for (unsigned i = 0; i < 3; ++i) gtt[start + i] = before[i];
        uint64_t pa[] = {0x400000, 0x100000, pnv::top};
        check(!pnv::install(d, pa, 3, before) && gtt[start] == ~0u, "reject high DMA before writing");
        pa[2] = 0x202001;
        check(!pnv::install(d, pa, 3, before) && gtt[start] == ~0u, "reject unaligned DMA");
        pa[2] = 0x202000;
        ++gtt[start + 2];
        check(!pnv::install(d, pa, 3, before) && gtt[start] == ~0u, "reject racing PTE update");
        --gtt[start + 2];
        check(pnv::install(d, pa, 3, before) && gtt[start - 2] == 0x7fffe001 && !gtt[start - 1] &&
              gtt[start] == 0x400001 && gtt[start + 1] == 0x100001 && gtt[start + 2] == 0x202001 &&
              !gtt[start + 3], "map only owned pages");
        const auto old = fb.vram_bytes;
        check(!pnv::verify(d, 8) && !fb.vram_heap_start && fb.vram_bytes == old, "reject stale translation");
        for (unsigned i = 0; i < 8; ++i) {
            auto* page = pixels + (start + i) * 1024;
            page[0] = pnv::tag(i);
            page[1] = 0;
            page[2] = 0;
        }
        check(pnv::verify(d, 8) && fb.vram_heap_start == 8u << 20 && fb.vram_bytes == (start + 8) * 4096,
              "verify CPU and BLT before publishing heap");
        surface.mem.vram = old;
        check(!i915_surface(&d, surface, off, pitch) && !pineview_fill(&fb, old, 16, 0, 0, 1, 1, 0) &&
              !pineview_copy(&fb, 0, fb.fb_bytes - 64, 16, 0, 0, 0, 0, 1, 2) &&
              !i915_hw_set_scanout(&fb, old, false), "protect ring and gap");
        check(fb.vram_low_end == old && pineview_fill(&fb, old - 4096, 16, 0, 0, 1, 1, 0), "retain lower heap");
        fb.vram_bytes = old, fb.vram_heap_start = fb.vram_low_end = 0;
        d.gtt_va = 0, d.gtt_valid_pages = 640;
    }
#endif
    {
        const size_t old = fb.vram_bytes;
        pineview_upload_init(&fb);
        check(!d.upload_base && fb.vram_bytes == old, "no staging below expanded GTT");
        fb.vram_heap_start = 8u << 20, fb.vram_low_end = old, fb.vram_bytes = kVramBytes;
        pineview_upload_init(&fb);
        check(d.upload_base == kVramBytes - (256u << 10) && fb.vram_bytes == d.upload_base, "reserve staging slots");
        P::Texture t{};
        t.fmt = PipeFmt::kB8G8R8A8Unorm, t.target = PipeTexTarget::k2D;
        t.width = t.height = 32, t.depth = 1, t.levels = 2;
        t.mem = {fb.vram_heap_start, 8192};
        uint32_t data[16]{}, read[16]{};
        pnv_upload = true;
        const auto before = g_emu.blits;
        for (unsigned i = 0; i < 6; ++i) {
            for (unsigned j = 0; j < 16; ++j) data[j] = i * 256 + j;
            check(i915_pipe_tex_write(&fb, t, 1, 0, 3, 4, 8, 2, data), "stage partial mip");
        }
        check(g_emu.blits == before + 6 && d.upload_next == 2, "rotate staging slots");
        check(i915_pipe_tex_read(&fb, t, 1, 0, 3, 4, 8, 2, read) && !memcmp(data, read, sizeof(data)), "staged data");
        d.upload_fence[d.upload_next] = d.fence_seq + 1;
        check(i915_pipe_tex_write(&fb, t, 1, 0, 3, 4, 8, 2, read) && g_emu.blits == before + 6, "busy staging falls back");
        pnv_upload = false;
        fb.vram_bytes = old, fb.vram_heap_start = fb.vram_low_end = 0;
    }
    d.fence_seq = 0xffffffffu;
    d.fence_at_tail = false;
    const auto wrapped = fb.hw_fence(&fb);
    check(wrapped == 0x100000001ull && fb.hw_fence_passed(&fb, wrapped) && fb.hw_fence_passed(&fb, mark), "HWS wrap");
    check(pineview_options(&fb, false, false) && !fb.hw_fence && !fb.hw_fence_passed && !d.pnv_batch, "disable asynchronous mode");
    check(pineview_options(&fb, true, false), "re-enable fences only");
    g_emu.reg[kRegPrb0Ctl] = 0; // suppress execution of the next fence
    d.fence_at_tail = false;
    const auto pending = fb.hw_fence(&fb);
    check(pending && !fb.hw_fence_passed(&fb, pending), "unretired work");
    d.last_engine = 2;
    check(!i915_hw_set_scanout(&fb, 4096u, true), "reject flip on unfinished rendering");
    check(fb.hw_lost && !fb.hw_fence_passed(&fb, pending), "lost ring must not recycle pending allocations");
    check(!d.ring_ready && !fb.hw_2d_accel && !fb.hw_fill_rect && !fb.hw_blit_2d && !fb.hw_copy_area && !fb.hw_wait_idle &&
          !fb.hw_3d_accel && !fb.draw_tris && !fb.pipe_caps && !fb.pipe_clear, "retire stalled ring");
}

void test_pineview_state() {
    using namespace fb::i915;
    auto d = std::make_unique<I915Dev>();
    uint32_t ring[1024]{};
    d->ring_va = reinterpret_cast<uintptr_t>(ring);
    d->ring_bytes = sizeof(ring);
    d->gen = I915Gen::kPnv;
    const auto options = pnvtime::options;
    pnvtime::options = 2048u;
    Fragment f;
    VertexFormat v;
    P::Rect clip{0, 0, 100, 100};
    auto draw = [&](uint32_t mask, uint32_t addr) {
        Commands c;
        c.close(kTargets);
        immediate_state(v, f, c);
        dynamic_state(f, clip, c);
        for (Group g : {kMaps, kSamplers}) {
            if (mask) {
                const unsigned n = mask == 3 ? 6 : 3;
                c.put((g == kMaps ? k3dCmdMapState : k3dCmdSamplerState) | n);
                c.put(mask);
                for (unsigned u = 0; u < 2; ++u)
                    if (mask & (1u << u)) {
                        c.put(g == kMaps ? addr + u * 4096 : 0), c.put(u * 2), c.put(0);
                    }
            }
            c.close(g);
        }
        c.close(kConstants), c.close(kProgram);
        const uint32_t before = d->ring_tail;
        i915_pipe_state(d.get(), c);
        return ((d->ring_tail - before) & (d->ring_bytes - 1u)) / 4;
    };
    const unsigned full = draw(3, 0);
    check(full == sizeof(kInvariant) / 4 + 1 + 6 + 12 + 16, "full Pineview state");
    check(draw(3, 0) == 0 && draw(0, 0) == 0 && draw(2, 0) == 0, "reuse tables through empty draw and subset");
    check(draw(3, 4096) == 8, "texture change keeps matching samplers");
    clip.x = 1;
    check(draw(3, 4096) == 3, "update only scissor rectangle");
    f.s5 ^= 1u;
    d->ring_tail = sizeof(ring) - 4;
    check(draw(3, 4096) == 2 && abi::le32_to_cpu(ring[1023]) == (k3dCmdLoadStateImm1 | kI1LoadS5) &&
          abi::le32_to_cpu(ring[0]) == f.s5, "single immediate word across ring wrap");
    d->last_engine = 1;
    check(draw(3, 4096) == 1 && abi::le32_to_cpu(ring[1]) == kMiFlush, "preserve BLT transition flush");
    i915_invalidate_cache(d.get());
    check(draw(3, 4096) == full, "replay all state after invalidation");
    pnvtime::options = options;
}

void test_pineview_lvds() {
    using namespace fb::i915;
    static uint32_t regs[0x80000 / 4];
    for (Pipe pipe : {Pipe::kA, Pipe::kB}) {
        for (Pipe plane : {Pipe::kA, Pipe::kB}) {
            std::fill(std::begin(regs), std::end(regs), 0u);
            auto& d = g_i915;
            d = I915Dev{};
            d.gen = I915Gen::kPnv;
            d.mmio = reinterpret_cast<uintptr_t>(regs);
            d.base.hw_set_mode = i915_hw_set_mode;
            const uint32_t lvds = kLvdsPortEn | (pipe == Pipe::kB ? kLvdsPipeBSel : 0u) | 3u;
            const uint32_t route = pipe == Pipe::kB ? kDspPlanePipeBSel : 0u;
            disp_w32(d.mmio, kRegLvds, lvds);
            disp_w32(d.mmio, pipe_src_reg(pipe), (1023u << 16) | 599u);
            check(!i915_adopt_pineview_lvds(&d), "reject inactive pipe");
            disp_w32(d.mmio, pipe_conf_reg(pipe), kPipeConfEnable);
            disp_w32(d.mmio, dpll_reg(pipe), 0xabcdef01u);
            if (plane != pipe) disp_w32(d.mmio, dsp_cntr_reg(plane), kDspPlaneEnable | route);
            d.base.vram_bytes = 4096u * 600u - 1u;
            check(!i915_adopt_pineview_lvds(&d) && !disp_r32(d.mmio, kRegVgaCntrl), "keep VGA on failure");
            d.base.vram_bytes = kVramBytes;
            check(i915_adopt_pineview_lvds(&d), "adopt Pineview LVDS");
            check(d.base.width == 1024 && d.base.height == 600 && d.base.pitch == 4096 &&
                  d.base.fb_bytes == 4096u * 600u && !d.base.hw_set_mode, "fixed panel mode");
            check(disp_r32(d.mmio, kRegLvds) == lvds && disp_r32(d.mmio, dpll_reg(pipe)) == 0xabcdef01u &&
                  disp_r32(d.mmio, kRegVgaCntrl) == kVgaDispDisable, "preserve panel clock and routing");
            check(disp_r32(d.mmio, dsp_size_reg(plane)) == ((599u << 16) | 1023u) &&
                  disp_r32(d.mmio, dsp_cntr_reg(plane)) == (kDspPlaneEnable | kDspPlaneBgrx888 | route),
                  "plane size and routing");
            check(!i915_hw_set_scanout(&d.base, 1u, false) &&
                  !i915_hw_set_scanout(&d.base, 0xffffffc0u, false), "reject unsafe scanout");
            i915_hw_set_scanout(&d.base, 0x300000u, true);
            check(disp_r32(d.mmio, dsp_addr_reg(plane)) == 0x300000u &&
                  !disp_r32(d.mmio, dsp_surf_reg(plane)) &&
                  disp_r32(d.mmio, pipe_stat_reg(pipe)) == kPipeStatVblank, "flip and vblank");
            d.lvds_active = d.ring_ready = true;
            d.base.vram_heap_start = 8u << 20;
            d.base.vram_low_end = 7u << 20;
            d.base.vram_bytes = 32u << 20;
            check(!pineview_padded_flip(&d.base, 0) && !pineview_padded_flip(&d.base, 6u << 20),
                  "reject console and stolen-memory boundary crossings");
            static abi::IoRing mock_ring{};
            d.ring = &mock_ring;
            check(!pineview_padded_flip(&d.base, 3u << 20, true), "first stride change must wait");
            for (unsigned at : {3u << 20, 8u << 20}) {
                check(pineview_padded_flip(&d.base, at) && disp_r32(d.mmio, dsp_stride_reg(plane)) == 4352 &&
                      disp_r32(d.mmio, dsp_addr_reg(plane)) == at, "padded scanout in either heap");
                const auto next = at == (3u << 20) ? (8u << 20) : (3u << 20);
                usr::test_time = 100;
                disp_w32(d.mmio, pipe_stat_reg(pipe), 0x10000);
                check(pineview_padded_flip(&d.base, next, true) &&
                      disp_r32(d.mmio, dsp_addr_reg(plane)) == next &&
                      disp_r32(d.mmio, pipe_stat_reg(pipe)) == (0x10000 | kPipeStatVblank),
                      "queue next surface and preserve interrupt enables");
                // The register mock is plain memory. Model W1C and a later blank.
                disp_w32(d.mmio, pipe_stat_reg(pipe), 0x10000);
                check(pineview_latch_pending(), "hold both surfaces until latch");
                disp_w32(d.mmio, pipe_stat_reg(pipe), 0x10000 | kPipeStatVblank);
                check(!pineview_latch_pending() && pineview_finish_latch(), "retire without clearing a completed blank");
                disp_w32(d.mmio, pipe_stat_reg(pipe), 0x10000);
                usr::test_time += 25000;
                check(!pineview_latch_pending() && !pineview_finish_latch(), "expire a missing blank");
                check(i915_hw_set_scanout(&d.base, 0, true) && disp_r32(d.mmio, dsp_stride_reg(plane)) == 4096,
                      "restore console pitch");
            }
            d.ring = nullptr;
            static uint32_t commands[32769];
            d.ring_va = reinterpret_cast<uintptr_t>(commands);
            for (unsigned bytes : {32768u, 65536u, 131072u}) {
                d.ring_bytes = bytes;
                const auto saved_options = pnvtime::options;
                for (unsigned opt : {0u, 128u, 512u, 640u}) {
                    pnvtime::options = opt;
                    const unsigned kb = opt == 640 ? 64 : opt == 512 ? 48 : opt == 128 ? 32 : 0;
                    check(ring_slack(&d) == (bytes == 131072 ? kb * 1024 : 0), "Pineview render-ahead limit");
                    check(!i915_ring_wait_space(&d, ~0u), "reject overflowing ring request");
                }
                pnvtime::options = saved_options;
                d.ring_tail = bytes - 4;
                commands[bytes / 4] = 0x1234;
                i915_ring_emit(&d, 88);
                i915_ring_emit(&d, 99);
                check(d.ring_tail == 4 && commands[0] == abi::cpu_to_le32(99) &&
                      commands[bytes / 4 - 1] == abi::cpu_to_le32(88) && commands[bytes / 4] == 0x1234,
                      "wrap within reserved ring");
            }
            d.cursor_ready = true;
            i915_hw_cursor_move(&d.base, 12, 34, true);
            check(disp_r32(d.mmio, cur_pos_reg(pipe)) == ((34u << 16) | 12u), "panel cursor");
        }
    }
}

// VGA text scaled to the panel by firmware. Only a valid Pipe B fitter
// configuration may change the source dimensions.
void test_pineview_fitter() {
    using namespace fb::i915;
    static uint32_t regs[0x80000 / 4];
    enum Case { kVga, kCrossedPlane, kNoFitter, kPipeA, kBadTotal, kNoClock, kSmallVram, kTwoPlanes };
    for (Case c : {kVga, kCrossedPlane, kNoFitter, kPipeA, kBadTotal, kNoClock, kSmallVram, kTwoPlanes}) {
        std::fill(std::begin(regs), std::end(regs), 0u);
        auto& d = g_i915;
        d = I915Dev{};
        d.gen = I915Gen::kPnv;
        d.mmio = reinterpret_cast<uintptr_t>(regs);
        d.base.vram_bytes = c == kSmallVram ? 4096u * 600u - 1u : kVramBytes;
        const Pipe pipe = c == kPipeA ? Pipe::kA : Pipe::kB;
        const uint32_t conf = kPipeConfEnable | 0x40u;
        const uint32_t fit = (c == kNoFitter ? 0u : kPfitEnable) | 8u;
        const uint32_t ht = ((c == kBadTotal ? 1000u : 1343u) << 16) | 1023u;
        const uint32_t vt = (634u << 16) | 599u;
        const uint32_t vga = (639u << 16) | 399u;
        disp_w32(d.mmio, kRegLvds, kLvdsPortEn | (pipe == Pipe::kB ? kLvdsPipeBSel : 0u));
        disp_w32(d.mmio, pipe_src_reg(pipe), vga);
        disp_w32(d.mmio, pipe_conf_reg(pipe), conf);
        disp_w32(d.mmio, dpll_reg(pipe), c == kNoClock ? 0u : kDpllVcoEnable);
        disp_w32(d.mmio, htotal_reg(pipe), ht);
        disp_w32(d.mmio, vtotal_reg(pipe), vt);
        disp_w32(d.mmio, kRegPfitCtrl, fit);
        if (c == kCrossedPlane || c == kTwoPlanes)
            disp_w32(d.mmio, kRegDspACntr, kDspPlaneEnable | kDspPlanePipeBSel);
        if (c == kTwoPlanes) disp_w32(d.mmio, kRegDspBCntr, kDspPlaneEnable | kDspPlanePipeBSel);
        const bool native = c == kVga || c == kCrossedPlane;
        check(i915_adopt_pineview_lvds(&d), "adopt scaled panel %d", c);
        check(d.base.width == (native ? 1024u : 640u) && d.base.height == (native ? 600u : 400u) &&
              d.base.pitch == d.base.width * 4u && d.base.fb_bytes == d.base.pitch * d.base.height,
              "panel geometry %d", c);
        check(disp_r32(d.mmio, pipe_src_reg(pipe)) == (native ? (1023u << 16) + 599u : vga) &&
              disp_r32(d.mmio, kRegPfitCtrl) == (native ? 8u : fit), "fitter and source %d", c);
        check(disp_r32(d.mmio, pipe_conf_reg(pipe)) == conf && disp_r32(d.mmio, htotal_reg(pipe)) == ht &&
              disp_r32(d.mmio, vtotal_reg(pipe)) == vt, "preserve firmware timings %d", c);
        check(disp_r32(d.mmio, dsp_stride_reg(c == kCrossedPlane ? Pipe::kA : pipe)) == d.base.pitch,
              "selected plane stride %d", c);
    }
}

// The fence arrives where the chip writes its status page, also after a reset of the ring
void test_status_page() {
    g_where = g_rig.name + ", status page";
    for (int i = 0; i < 3; ++i) {
        const uint32_t resets = g_i915.ring_reset_count;
        fb::i915_wait_idle(dev());
        check(g_i915.ring_reset_count == resets, "%s: fence %d", g_where.c_str(), i);
        if (i == 1) fb::i915_ring_reset(&g_i915);
    }
}

// Draws with the same state send the vertices only, and all of it after a reset of the ring
void test_state_cache() {
    g_rig.open(), g_where = "state cache";
    auto f = std::make_unique<P::Fixed>();
    std::unique_ptr<P::State> st(new_state(*f));
    st->ncolor = 1, st->color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    Triangles tri;
    random_triangles(tri, 1, 0, *st, false, false, false);
    auto sent = [&] {
        const uint64_t before = g_emu.packets;
        check(dev()->draw_tris(dev(), *st, tri.b), "draw");
        return g_emu.packets - before;
    };
    const uint64_t first = sent(), second = sent();
    fb::i915_ring_reset(&g_i915), g_emu.seen = 0;
    const uint64_t third = sent();
    st->blend[0].color_mask = 3;
    const uint64_t fourth = sent();
    check(first > 20 && second <= 2 && third == first && fourth == second + 1, "commands of draws: %lu, %lu, %lu after a reset, %lu with another mask",
          static_cast<unsigned long>(first), static_cast<unsigned long>(second), static_cast<unsigned long>(third), static_cast<unsigned long>(fourth));
    fb::i915_wait_idle(dev());
}

void test_notes() {
    g_rig.open();
    const P::Texture cube = make_texture(PipeTexTarget::kCube, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt), flat = make_texture(PipeTexTarget::k2D, 32, 32, PipeFmt::kB8G8R8A8Unorm, 6, kTexAt + kTexRoom),
                     deep = make_texture(PipeTexTarget::k3D, 16, 16, PipeFmt::kB8G8R8A8Unorm, 5, kTexAt + 2 * kTexRoom, 16);
    auto run = [&](const char* name, const P::Texture* tex, auto&& set) { expect_note(name, tex, [] { return g_emu.triangles; }, set); };
    run("GL_CLAMP with linear filter", &flat, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[0] = abi::PipeWrap::kClamp, s.tex[1][0].samp.min = s.tex[1][0].samp.mag = abi::PipeFilter::kLinear; });
    run("border of 3D textures", &deep, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[2] = abi::PipeWrap::kClampToBorder; });
    run("border of cube maps", &cube, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.wrap[1] = abi::PipeWrap::kClampToBorder; });
    run("filter across cube map edges", &cube, [](P::State& s, P::Fixed&) { s.tex[1][0].samp.cube_faces = false, s.tex[1][0].samp.min = s.tex[1][0].samp.mag = abi::PipeFilter::kLinear; });
    run("magnification filter with a base level", &flat, [](P::State& s, P::Fixed&) { s.tex[1][0].tex.base_level = 1, s.tex[1][0].samp.min = abi::PipeFilter::kNearest, s.tex[1][0].samp.mag = abi::PipeFilter::kLinear; });
    run("polygon stipple of more than 4x4 pixels", nullptr, [](P::State& s, P::Fixed&) { s.rs.flags = abi::kPipeRsPolyStipple, s.rs.poly_stipple[5] = 1; });
}

// End-to-end programmable pipe_draw test: VS + Gen3 FS + multi-texture + constants + blend + kill + SW fallback decline
void test_pipe_draw() {
    namespace sh = gpu::shader;
    g_rig.open();
    g_where = g_rig.name + ", programmable pipe_draw";
    fb::FbDev* b = dev();

    // Verify caps & hooks
    abi::PipeCaps caps{};
    b->pipe_caps(b, caps);
    check(caps.level == static_cast<uint32_t>(abi::PipeLevel::kSm2) && caps.max_fs_units == 8u && caps.max_cbuf_vec4s == 32u,
          "%s: SM2 caps", g_where.c_str());
    check(b->pipe_shader_create && b->pipe_shader_destroy && b->pipe_draw_supported && b->pipe_draw && b->pipe_buf_sys,
          "%s: programmable hooks attached", g_where.c_str());

    // Build pass-through VS (position + uv + color)
    sh::Module vs_ir;
    vs_ir.stage = sh::Stage::kVertex;
    vs_ir.input(sh::Sem::kGeneric, 0);
    vs_ir.input(sh::Sem::kGeneric, 1);
    vs_ir.input(sh::Sem::kGeneric, 2);
    vs_ir.output(sh::Sem::kPosition, 0);
    vs_ir.output(sh::Sem::kTexCoord, 0);
    vs_ir.output(sh::Sem::kColor, 0);
    vs_ir.emit(sh::Op::kMov, sh::odst(0), sh::isrc(0));
    vs_ir.emit(sh::Op::kMov, sh::odst(1), sh::isrc(1));
    vs_ir.emit(sh::Op::kMov, sh::odst(2), sh::isrc(2));

    // Build FS: sample texture[0] & texture[1], multiply by tint constant c0 and add color*c1
    sh::Module fs_ir;
    fs_ir.stage = sh::Stage::kFragment;
    fs_ir.input(sh::Sem::kTexCoord, 0);
    fs_ir.input(sh::Sem::kColor, 0);
    fs_ir.output(sh::Sem::kColor, 0);
    fs_ir.sampler(0, sh::TexTarget::k2D);
    fs_ir.sampler(1, sh::TexTarget::k2D);
    fs_ir.cbuf(0, 1);
    fs_ir.temp(2);
    sh::Inst s0{}, s1{};
    s0.op = sh::Op::kTex; s0.dst = sh::rdst(0); s0.src[0] = sh::isrc(0); s0.unit = 0; s0.target = sh::TexTarget::k2D;
    s1.op = sh::Op::kTex; s1.dst = sh::rdst(1); s1.src[0] = sh::isrc(0); s1.unit = 1; s1.target = sh::TexTarget::k2D;
    fs_ir.code.push(s0);
    fs_ir.code.push(s1);
    fs_ir.emit(sh::Op::kMul, sh::rdst(0), sh::rsrc(0), sh::rsrc(1));
    fs_ir.emit(sh::Op::kMad, sh::odst(0), sh::rsrc(0), sh::csrc(0, 0), sh::isrc(1));

    P::Shader* vs = b->pipe_shader_create(b, vs_ir);
    P::Shader* fs = b->pipe_shader_create(b, fs_ir);
    check(vs != nullptr && fs != nullptr, "%s: create VS and FS", g_where.c_str());

    // Unsupported FS (control flow) cleanly rejected by pipe_shader_create
    sh::Module bad_fs;
    bad_fs.stage = sh::Stage::kFragment;
    bad_fs.input(sh::Sem::kColor, 0);
    bad_fs.output(sh::Sem::kColor, 0);
    bad_fs.emit(sh::Op::kIf, {}, sh::isrc(0));
    bad_fs.emit(sh::Op::kMov, sh::odst(0), sh::isrc(0));
    bad_fs.emit(sh::Op::kEndIf, {});
    check(b->pipe_shader_create(b, bad_fs) == nullptr, "%s: reject unsupported control-flow FS", g_where.c_str());

    // Prepare 2 textures in VRAM (unit 0 = solid (0.5, 1.0, 0.5, 1.0), unit 1 = solid (1.0, 0.5, 0.5, 1.0))
    const P::Texture t0 = make_texture(PipeTexTarget::k2D, 16, 16, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt);
    const P::Texture t1 = make_texture(PipeTexTarget::k2D, 16, 16, PipeFmt::kB8G8R8A8Unorm, 1, kTexAt + kTexRoom);
    std::vector<uint32_t> px0(16 * 16, 0xff80ff80u), px1(16 * 16, 0xffff8080u);
    check(b->pipe_tex_write(b, t0, 0, 0, 0, 0, 16, 16, px0.data()), "%s: upload tex0", g_where.c_str());
    check(b->pipe_tex_write(b, t1, 0, 0, 0, 0, 16, 16, px1.data()), "%s: upload tex1", g_where.c_str());

    // Vertex buffer in system memory (pipe_buf_sys = true): fullscreen quad covering 64x64
    struct Vtx { float pos[4], uv[4], col[4]; };
    static const Vtx quad[6] = {
        {{-1, -1, 0.5f, 1}, {0.5f, 0.5f, 0, 1}, {0.25f, 0.0f, 0.0f, 1.0f}},
        {{ 1, -1, 0.5f, 1}, {0.5f, 0.5f, 0, 1}, {0.25f, 0.0f, 0.0f, 1.0f}},
        {{ 1,  1, 0.5f, 1}, {0.5f, 0.5f, 0, 1}, {0.25f, 0.0f, 0.0f, 1.0f}},
        {{-1, -1, 0.5f, 1}, {0.5f, 0.5f, 0, 1}, {0.25f, 0.0f, 0.0f, 1.0f}},
        {{ 1,  1, 0.5f, 1}, {0.5f, 0.5f, 0, 1}, {0.25f, 0.0f, 0.0f, 1.0f}},
        {{-1,  1, 0.5f, 1}, {0.5f, 0.5f, 0, 1}, {0.25f, 0.0f, 0.0f, 1.0f}},
    };
    const float fs_c0[4] = {0.5f, 0.5f, 1.0f, 1.0f}; // tex0*tex1*c0 + col = (0.25+0.25, 0.25, 0.25, 1.0)

    P::State st{};
    st.ncolor = 1;
    st.color[0] = window(PipeFmt::kB8G8R8A8Unorm, kColorAt);
    st.vp = {0.0f, 0.0f, static_cast<float>(kW), static_cast<float>(kH), 0.0f, 1.0f};
    st.vs = vs;
    st.fs = fs;
    st.nattrib = 3;
    st.vb[0] = {{reinterpret_cast<uintptr_t>(quad), sizeof(quad)}, sizeof(Vtx), 0, 0};
    st.attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0};
    st.attrib[1] = {1, 0, PipeFmt::kR32G32B32A32Float, 16};
    st.attrib[2] = {2, 0, PipeFmt::kR32G32B32A32Float, 32};
    st.cb[1][0] = {reinterpret_cast<const uint8_t*>(fs_c0), {}, sizeof(fs_c0)};
    st.tex[1][0].tex = t0;
    st.tex[1][0].samp.min = st.tex[1][0].samp.mag = abi::PipeFilter::kNearest;
    st.tex[1][1].tex = t1;
    st.tex[1][1].samp.min = st.tex[1][1].samp.mag = abi::PipeFilter::kNearest;

    P::Clear cl{};
    cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
    cl.color[0] = 0, cl.color[1] = 0, cl.color[2] = 0, cl.color[3] = 1;
    check(b->pipe_clear(b, st, cl), "%s: clear", g_where.c_str());

    P::Draw dr{};
    dr.prim = abi::PipePrim::kTriangles, dr.count = 6, dr.instances = 1;
    check(b->pipe_draw_supported(b, st, dr), "%s: draw_supported", g_where.c_str());
    const uint64_t tris_before = g_emu.triangles;
    check(b->pipe_draw(b, st, dr), "%s: pipe_draw", g_where.c_str());
    g_rig.finish();
    check(g_emu.triangles == tris_before + 2u, "%s: emitted 2 triangles (%lu)", g_where.c_str(),
          static_cast<unsigned long>(g_emu.triangles - tris_before));

    // Read center pixel (BGRA8): expected R~0.5 (128), G~0.25 (64), B~0.25 (64)
    uint32_t px = 0;
    std::memcpy(&px, &g_emu.vram[kColorAt + (kH / 2) * st.color[0].pitch + (kW / 2) * 4], 4);
    const int pr = int((px >> 16) & 255u), pg = int((px >> 8) & 255u), pb = int(px & 255u);
    check(std::abs(pr - 128) <= 3 && std::abs(pg - 64) <= 3 && std::abs(pb - 64) <= 3,
          "%s: center pixel BGRA=0x%08x (R=%d G=%d B=%d)", g_where.c_str(), px, pr, pg, pb);

    // Unsupported state (e.g. MRT ncolor=2) cleanly declined by pipe_draw_supported
    st.ncolor = 2;
    check(!b->pipe_draw_supported(b, st, dr), "%s: MRT declined", g_where.c_str());

    b->pipe_shader_destroy(b, vs);
    b->pipe_shader_destroy(b, fs);
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t rounds = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300;
    g_seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    g_mem = reinterpret_cast<uint8_t*>(g_vram.data()), g_mem_size = g_vram.size() * sizeof(g_vram[0]);
    test_pineview_state();
    test_pineview_lvds();
    test_pineview_fitter();
    test_fragment_limits();
    test_pineview_accel();
    open_gpu(kI915), test_env(20);
    for (int chip = 0; chip < kChips; ++chip) {
        open_gpu(static_cast<Chip>(chip));
        test_status_page(), test_state_cache(), test_notes(), test_pipe_draw(), test_upload(), test_levels(), test_2d(rounds), test_render_to_texture(rounds), test_pictures(rounds), test_max_lod();
    }
    printf("I915 TEST %s (%d checks, %d failed)\n", g_fail ? "FAIL" : "PASS", g_pass + g_fail, g_fail);
    fflush(stdout);
    _Exit(g_fail ? 1 : 0); // the shader cache of card_draw stays
}
