// Host test of the Gen6 to Gen7.5 driver when an engine locks up: resets that work, that fail and that work later
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-common/render.h"
#include "drivers/intel-gen6/regs.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
}
namespace i2c { uint32_t counter_khz() { return 0; } }

namespace {

using namespace fb;
using namespace fb::gen6;
using xe::Card;
using xe::g_card;

constexpr uint64_t kGtt = 2ull << 30, kAperture = 64ull << 20;
constexpr uint8_t kOld = 0x11, kNew = 0x5a; // in the rows for the CPU before and after a copy
constexpr uint32_t kRows = 3u << 29 | 0x7fu << 16 | 2; // of the model: rows of the pool to linear ones, then GTT address, bytes

#define CHECK(c) do { if (!(c)) ++g_card.errors, printf("%s:%d: %s\n", __FILE__, __LINE__, #c); } while (0)

// The card: engines that run their ring when the tail moves
struct Model {
    static inline Model* self = nullptr;
    Device d;
    Engine rcs, bcs, vcs;
    uint32_t video_batch = 0, invalidations = 0;
    Render render;
    std::vector<uint8_t> vram;
    bool hung[3] = {};           // by engine; a reset that works ends it
    uint32_t failing = 0;        // resets that do not end
    uint32_t deaf = 0;           // resets after which the engine still runs nothing
    uint32_t resets = 0, told = 0, told_down = 0;

    explicit Model(const Chip& chip) : vram(kAperture + 4096) {
        self = this;
        g_card = Card{};
        g_card.step = 5, g_card.written = [](uint32_t reg, uint32_t v) { self->written(reg, v); };
        d.chip = &chip, d.pte_base = Card::kPteBase, d.gtt_size = kGtt, d.scratch_pte = 0xabc001;
        d.aperture = vram.data(), d.vram_bytes = kAperture, d.power.awake = true, d.fifo_free = ~0u;
        CHECK(d.gtt_heap.init(kAperture, kGtt - kAperture - kPage));
        rcs.name = "rcs", rcs.base = reg::kRcsBase, rcs.reset = reg::kResetRender, rcs.render = true, rcs.hws_pga = reg::kRcsHwsPgaGen7;
        bcs.name = "bcs", bcs.base = reg::kBcsBase, bcs.reset = reg::kResetBlt, bcs.hws_pga = reg::kBcsBase + reg::kHwsPgaGen6;
        d.rcs = &rcs, d.bcs = &bcs;
        CHECK(engine_start(d, rcs) && engine_start(d, bcs));
        CHECK(sysmem_alloc(d, render.arena, 8 << 20));
        render.ok = true, d.r3d = &render, d.tiles_x = true;
        fence_hook(d), power_hook(d), color_hooks(d);
        d.gpu_reset = [](FbDev*, const GpuReset& r) { ++self->told, self->told_down += !r.ok; };
    }
    ~Model() {
        g_card.written = nullptr;
        for (Mem* m : {&rcs.ring, &rcs.hws, &bcs.ring, &bcs.hws, &bcs.empty_batch, &vcs.ring, &vcs.hws, &d.readback, &render.arena})
            if (*m) sysmem_free(d, *m);
        d.gtt_heap.reset();
    }

    static uint32_t& reg_at(uint32_t r) { return g_card.regs[r / 4]; }
    void written(uint32_t r, uint32_t v) {
        if (r == reg::kGdrst && v) {
            ++resets;
            if (failing) return void(--failing);
            for (Engine* e : {&rcs, &bcs, &vcs})
                if (v & e->reset) hung[e == &vcs ? 2 : e == &bcs] = deaf != 0, reg_at(e->base + reg::kRingCtl) = 0;
            deaf -= deaf != 0;
            reg_at(r) = 0;
        }
        for (Engine* e : {&rcs, &bcs, &vcs})
            if (r == e->base + reg::kRingTail && reg_at(e->base + reg::kRingCtl) & reg::kRingValid && !hung[e == &vcs ? 2 : e == &bcs]) run(*e, v);
    }
    void run(Engine& e, uint32_t tail) {
        uint32_t& head = reg_at(e.base + reg::kRingHead);
        const auto dw = [&](uint32_t i) { return reinterpret_cast<const uint32_t*>(e.ring.cpu)[(head + i * 4) % e.ring.size / 4]; };
        const auto status = [&](uint32_t at, uint32_t v) { *reinterpret_cast<uint32_t*>(e.hws.cpu + at % kPage) = v; };
        while (head != tail) {
            const uint32_t h = dw(0);
            const bool mi = h >> 29 == 0;
            const uint32_t n = mi ? (h >> 23 & 0x3f) < 0x10 ? 1 : (h & 0x3f) + 2 : (h & 0xff) + 2;
            if (&e == &vcs) {
                CHECK(mi);
                if (h == reg::kMiBatchBufferStart) video_batch = dw(1);
                if (h >> 23 == 0x26 && h & reg::kFlushInvalidateBsd) ++invalidations;
            }
            if (h == reg::kMiStoreDwordIndex) status(dw(1), dw(2));
            else if (mi && h >> 23 == 0x26 && h & reg::kFlushStoreDw) status(dw(1) & ~7u, dw(2));
            else if (h == reg::kPipeControl4 && dw(1) & reg::kPcWrite) status(dw(2) & ~7u, dw(3));
            else if (h == kRows) rows(dw(1), dw(2));
            else if (h >> 22 == (reg::kXySrcCopyBlt >> 22)) rows(dw(4), (dw(1) & 0xffff) * ((dw(3) >> 16) - (dw(2) >> 16)));
            head = (head + n * 4) % static_cast<uint32_t>(e.ring.size);
        }
    }
    void rows(uint32_t gtt, uint32_t bytes) {
        const Mem& m = d.readback;
        if (gtt >= m.gtt && gtt + bytes <= m.gtt + m.size) memset(m.cpu + (gtt - m.gtt), kNew, bytes);
    }

    void open_draw() {
        if (uint32_t* p = render.od.draws.dw(2)) p[0] = p[1] = reg::kMiNoop;
        render.od.open = true;
    }
    uint64_t work() { return d.bcs->dirty = d.rcs->dirty = true, d.hw_fence(&d); }
    // The end of a fence as a client that polls sees it
    bool passes(uint64_t token) {
        for (int i = 0; i < 200000; ++i, g_card.now += 100)
            if (d.hw_fence_passed(&d, token)) return true;
            else if (d.hw_lost) return d.hw_fence_passed(&d, token);
        return false;
    }
};

ColorSurf surface(uint32_t tiling) {
    ColorSurf s;
    s.fmt = gpu::pipe::PipeFmt::kR8G8B8A8Unorm, s.width = 1024, s.height = 600, s.pitch = 4096, s.tiling = tiling;
    s.bytes = uint64_t{s.pitch} * 608;
    return s;
}

enum class Read { kNone, kOld, kNew };

// Large reads over two bands and small ones; every way that calls itself a success has to show the copy
Read read(Model& m, uint32_t tiling, bool view, uint32_t w, uint32_t h) {
    const ColorSurf s = surface(tiling);
    const gpu::pipe::Rect r{0, 0, w, h};
    std::vector<uint8_t> out(size_t{w} * 4 * h, kOld);
    if (m.d.readback) memset(m.d.readback.cpu, kOld, m.d.readback.size);
    if (view) {
        CpuRows v;
        if (!tiles_read(m.d, s, r, v)) return Read::kNone;
        for (uint32_t y = 0; y < h; ++y) memcpy(&out[size_t{y} * w * 4], v.at + size_t{y} * v.pitch, w * 4);
    } else if (!color_read_hook(&m.d, s, r, out.data(), w * 4)) {
        return Read::kNone;
    }
    for (uint8_t b : out)
        if (b != kNew) return Read::kOld;
    return Read::kNew;
}

void reads(Model& m, Read want) {
    memset(m.vram.data(), want == Read::kNew ? kNew : kOld, m.vram.size()); // for small ones
    for (uint32_t tiling : {kTilesX, kTilesY})
        for (bool view : {false, true}) {
            CHECK(read(m, tiling, view, 1024, 600) == want);
            CHECK(read(m, tiling, view, 64, 8) == want);
        }
    CHECK(read(m, kTilesY, true, 2, 2) == want); // without an engine
}

void video_reset() {
    const Chip chip{0x0a16, 75, 2, "Haswell"};
    Model m(chip);
    auto& d = m.d;
    CHECK(!vcs_submit(d, kPage));
    d.vcs = &m.vcs;
    CHECK(vcs_start(d) && seqno_done(m.vcs) == 1);
    CHECK(Model::reg_at(reg::kVcsHwsPgaGen7) == m.vcs.hws.gtt);
    CHECK(!vcs_submit(d, 0) && !vcs_submit(d, kPage + 4));
    const auto before = m.invalidations;
    for (unsigned i = 1; i <= 400; ++i) {
        CHECK(vcs_submit(d, i * kPage));
        CHECK(m.video_batch == i * kPage && m.invalidations == before + i);
    }
    m.hung[2] = true;
    CHECK(!vcs_submit(d, kPage) && m.resets == 1 && m.told == 1 && !d.hw_lost);
    CHECK(vcs_submit(d, kPage) && m.video_batch == kPage);
    m.hung[2] = true, m.failing = 1;
    CHECK(!vcs_submit(d, kPage) && m.vcs.lost && d.hw_lost);
    CHECK(!vcs_submit(d, kPage));
}

void working_reset(const Chip& chip, bool blt) {
    Model m(chip);
    reads(m, Read::kNew);
    m.hung[blt] = true;
    CHECK(m.passes(m.work()) && m.resets == 1 && m.told == 1 && !m.told_down && !m.d.hw_lost);
    reads(m, Read::kNew);
    m.hung[blt] = true; // during a read: no pixels rather than old ones
    const uint32_t tiling = blt ? kTilesX : kTilesY;
    CHECK(read(m, tiling, false, 1024, 600) == Read::kNone);
    CHECK(m.resets == 2);
    reads(m, Read::kNew);

    // The poll within a read is the one that finds the engine locked up, after others of a client
    Engine& e = blt ? m.bcs : m.rcs;
    m.hung[blt] = true;
    const uint64_t token = m.work();
    for (int i = 0; i < 20 || e.watch.still_us() < intel::kHangUs - intel::kHangLookUs; ++i, g_card.now += 40000) // the first begin a new count
        CHECK(!m.d.hw_fence_passed(&m.d, token));
    g_card.now += 2 * intel::kHangLookUs;
    CHECK(m.resets == 2 && read(m, tiling, false, 1024, 600) == Read::kNone && m.resets == 3);
    reads(m, Read::kNew);
}

void failing_reset(const Chip& chip, bool blt, bool deaf) {
    Model m(chip);
    (deaf ? m.deaf : m.failing) = 3;
    m.hung[blt] = true;
    const uint64_t token = m.work();
    CHECK(!m.passes(token) && m.d.hw_lost && m.resets == 1 && m.told == 1 && m.told_down == 1);
    CHECK(!gpu_idle(m.d));
    reads(m, Read::kNone);
    CpuRows rows;
    const gpu::pipe::Rect all{0, 0, 64, 8};
    CHECK(!m.d.color_cpu_begin(&m.d, surface(kTilesX), all, true, rows));
    CHECK(m.d.color_cpu_begin(&m.d, surface(kTilesX), all, false, rows)); // the CPU may draw on the screen
    CHECK(m.resets == 1);
    m.open_draw(); // nothing of it may run once the server has given its memory back
    const uint32_t tail = m.rcs.tail;

    const uint64_t t0 = g_card.now;
    std::vector<uint64_t> at;
    for (uint32_t last = m.resets; m.d.hw_lost && g_card.now - t0 < 60'000'000; g_card.now += 50000) {
        CHECK(!m.d.hw_rest(&m.d));
        if (m.resets != last) last = m.resets, at.push_back(g_card.now);
    }
    CHECK(!m.render.od.open && (blt || m.rcs.tail <= tail));
    CHECK(!m.d.hw_lost && at.size() == 3 && m.told == 1 && m.d.hw_fence_passed(&m.d, token));
    if (at.size() == 3) CHECK(at[1] - at[0] >= 900'000 && at[2] - at[1] >= 1'900'000);
    reads(m, Read::kNew);
    CHECK(m.passes(m.work()));
    while (!m.d.hw_rest(&m.d)) {}
    printf("%s, %s %s: back after %.2f s\n", chip.name, blt ? "bcs" : "rcs", deaf ? "answers nothing" : "does not reset", double(g_card.now - t0) / 1e6);
}

void second_engine(const Chip& chip) { // locks up while the server waits for the first one
    Model m(chip);
    m.hung[0] = m.hung[1] = true, m.deaf = 1;
    const uint64_t token = m.work();
    CHECK(!m.passes(token) && m.rcs.lost && m.bcs.ok);
    for (int i = 0; i < 200 && m.d.hw_lost; ++i, g_card.now += 50000) CHECK(!m.d.hw_rest(&m.d));
    CHECK(!m.d.hw_lost && m.resets == 3 && m.told == 1 && m.d.hw_fence_passed(&m.d, token));
    reads(m, Read::kNew);
}

void dead(const Chip& chip) { // stays lost, and the server may sleep
    Model m(chip);
    m.failing = ~0u, m.hung[0] = m.hung[1] = true;
    CHECK(!m.passes(m.work()) && m.d.hw_lost);
    bool rests = false;
    for (int i = 0; i < 20000 && !rests; ++i, g_card.now += 50000) rests = m.d.hw_rest(&m.d);
    CHECK(rests && m.resets == 9 && m.told == 1);
    reads(m, Read::kNone);
}

} // namespace

void xe::Sys::dma_free(uint32_t handle) const {
    const auto it = g_card.pages.find(handle);
    munmap(it->second.cpu, it->second.bus.size() * Card::kPage);
    g_card.pages.erase(it);
}

namespace fb::intel {
void Io::log(const char*, uint64_t, const char*, uint64_t) const {}
bool Io::fail(const char*) { return false; }
}

// The parts of the driver that are not under test
namespace fb::gen6 {
bool before_gpu_read(Device&, const gpu::pipe::Mem&, bool) { return true; }
bool before_gpu_write(Device&, const gpu::pipe::Mem&) { return true; }
bool before_cpu_access(Device&, const gpu::pipe::Mem&, bool) { return true; }
void shadows_gpu_wrote(Device&, const gpu::pipe::Mem&) {}
const HwCaps& hw_caps(const Device&) { static const HwCaps c; return c; }
uint32_t fmt_uint_alias(uint32_t) { return 1; }
bool fmt_render(gpu::pipe::PipeFmt) { return true; }
bool staging(Device&, uint64_t) { return false; }
bool rect_clear_color(Device&, const HwSurf&, const gpu::pipe::Rect&, const uint32_t*, uint8_t) { return false; }
bool rect_copies(Device& d, const CopyRect* c, uint32_t, const void*, uint32_t) {
    if (!engine_order(d, *d.rcs) || !ring_begin(*d.rcs, 4)) return false;
    for (uint32_t v : {kRows, static_cast<uint32_t>(c->dst.addr), c->dst.pitch * c->h, 0u}) ring_emit(*d.rcs, v);
    ring_submit(*d.rcs);
    return true;
}
void pipe_control(Engine& e, uint32_t flags, uint32_t gtt, uint32_t value) {
    for (uint32_t v : {reg::kPipeControl4, flags, gtt, value}) ring_emit(e, v);
}
bool rcs_park(Device&) { return true; }
bool irq_sleep(Engine&, uint32_t, uint32_t) { return false; }
void irq_start(Device&, uint32_t) {}
void irq_stop(Device&) {}
void emit_finish(Device&, Batch&) {}
bool render_set(Device&, const char*, size_t, uint32_t) { return false; }
bool color_show_hook(FbDev*, const ColorSurf&, bool) { return false; }
bool show_untiled(Device&) { return false; }
bool crc_read(const Device&, Crc&) { return false; }
bool crc_set(Device&, uint32_t) { return false; }
bool underrun_seen(Device&) { return false; }
void watermarks(Device&, bool) {}
}

int main() {
    uint32_t errors = 0;
    video_reset(), errors += g_card.errors;
    for (const Chip& c : {Chip{0x0116, 60, 2, "Sandy Bridge"}, Chip{0x0a26, 75, 3, "Haswell"}}) {
        for (bool blt : {false, true}) {
            working_reset(c, blt), errors += g_card.errors;
            for (bool deaf : {false, true}) failing_reset(c, blt, deaf), errors += g_card.errors;
        }
        second_engine(c), errors += g_card.errors;
        dead(c), errors += g_card.errors;
    }
    printf("%s, %u errors\n", errors ? "FAIL" : "PASS", errors);
    return errors != 0;
}
