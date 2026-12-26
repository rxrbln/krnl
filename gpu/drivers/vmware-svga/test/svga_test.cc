// Host test of the VMware SVGA II driver against a model of the device: id and depth negotiation, modes, the FIFO with
// wrap-around and a slow host, fences, 2D commands against a reference image, the cursor in both forms; SVGA3D command
// buffers, object tables, MOBs, surfaces and DX render target views
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <random>
#include <sys/mman.h>
#include <unistd.h>

#include "tests/host/caps_file.h"
#include "drivers/vmware-svga/driver.cc"
#include "drivers/vmware-svga/gb.cc"
#include "drivers/vmware-svga/cmdbuf.cc"
#include "drivers/vmware-svga/mem.cc"
#include "drivers/vmware-svga/display.cc"
#include "drivers/vmware-svga/sm4.cc"
#include "drivers/vmware-svga/expand.cc"
#include "drivers/vmware-svga/pipe.cc"
#include "drivers/vmware-svga/query.cc"
#include "drivers/vmware-svga/test/emu.h"
#include "drivers/vmware-svga/test/emu3d.h"
#include "drivers/vmware-svga/test/emu_dx.h"
#include "core/shader/interp.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_tex.h"

namespace {

svgaemu::Device g_dev;
svgaemu::Gb3d g_gb;
std::string g_where;
uint32_t g_checks = 0, g_failed = 0;
constexpr uint16_t kPort = 0x1070;

void check(bool ok, const char* fmt, ...) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "FAIL [%s] ", g_where.c_str());
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);
}

} // namespace

namespace fb::svga {
uint32_t port_in32(uint16_t p) {
    if (p == kPort + kValuePort) return g_dev.reg_read(g_dev.index);
    check(false, "read of port 0x%x", p);
    return 0;
}
void port_out32(uint16_t p, uint32_t v) {
    if (p == kPort + kIndexPort) g_dev.index = v;
    else if (p == kPort + kValuePort) g_dev.reg_write(g_dev.index, v);
    else check(false, "write of port 0x%x", p);
}
void host_yield() {
    g_dev.run();
    g_dev.poll_cursor();
    g_gb.poll();
}
uint64_t host_clock() {
    static uint64_t t = 0;
    return t += 10000; // 10 ms a call
}

// A memfd mapped in order for the CPU and page by page for the device, reversed and between inaccessible pages
struct HostMem {
    int fd;
    uint8_t *cpu, *dev;
    size_t bytes, dev_bytes;
};
std::map<uint32_t, HostMem> g_mem;
uint32_t g_shm = 0;

bool host_mem_alloc(uint32_t bytes, bool contiguous, DevMem& m) {
    bytes = (bytes + 4095u) & ~4095u;
    const uint32_t n = bytes / 4096u;
    const int fd = memfd_create("svga", 0);
    if (!n || fd < 0 || ftruncate(fd, bytes) != 0 || !m.bus.resize(n)) return false;
    HostMem h{fd, static_cast<uint8_t*>(mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0)), nullptr, bytes, 0};
    if (h.cpu == MAP_FAILED) return false;
    if (contiguous) {
        for (uint32_t i = 0; i < n; ++i) m.bus[i] = reinterpret_cast<uintptr_t>(h.cpu) + uint64_t{i} * 4096u;
    } else {
        h.dev_bytes = size_t{2} * n * 4096u;
        h.dev = static_cast<uint8_t*>(mmap(nullptr, h.dev_bytes, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
        for (uint32_t i = 0; i < n; ++i) {
            void* p = mmap(h.dev + size_t{2} * (n - 1 - i) * 4096u, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_FIXED, fd,
                           off_t{i} * 4096);
            m.bus[i] = reinterpret_cast<uintptr_t>(p);
        }
    }
    m.shm = ++g_shm, m.cpu = h.cpu, m.bytes = bytes;
    g_mem[m.shm] = h;
    return true;
}

void host_mem_free(DevMem& m) {
    auto it = g_mem.find(m.shm);
    if (it != g_mem.end()) {
        munmap(it->second.cpu, it->second.bytes);
        if (it->second.dev) munmap(it->second.dev, it->second.dev_bytes);
        close(it->second.fd);
        g_mem.erase(it);
    }
    m.shm = 0, m.bytes = 0, m.cpu = nullptr;
    m.bus.clear();
}
} // namespace fb::svga

namespace {

using svgaemu::Config;
using svgaemu::Device;
namespace S = fb::svga;

struct Case {
    Config cfg;
    uint32_t depths; // FbDev depths the driver should find
};

std::vector<Case> all_cases() {
    std::vector<Case> v;
    Config q; // QEMU -vga vmware: 32 bpp only, rect fill and copy, cursor through registers, no extended FIFO
    q.name = "qemu", q.qemu_surface = true, q.caps = Device::kCapRectFill | Device::kCapRectCopy | Device::kCapCursor | 0x40 | Device::kCapCursorBypass2;
    v.push_back({q, fb::kDepth32});
    Config w; // a Workstation-like host: 8-bit emulation, alpha cursor, extended FIFO with fences, reservations, bypass 3
    w.name = "workstation";
    w.caps = Device::kCapRectCopy | Device::kCapCursor | 0x40 | Device::kCapCursorBypass2 | Device::kCap8Bit |
             Device::kCapAlphaCursor | Device::kCapExtFifo | Device::kCapPitchlock;
    w.fifo_caps = Device::kFifoCapFence | Device::kFifoCapReserve | Device::kFifoCapBypass3 | Device::kFifoCapPitchlock;
    w.mem_regs = 291, w.bpps = {32, 16, 8}, w.pitch_align = 64, w.cmds_per_run = 1, w.fifo = 4096 + 20 * 1024;
    v.push_back({w, fb::kDepth32 | fb::kDepth16 | fb::kDepth8});
    Config o; // an old host: depth 15 at 16 bpp, packed 24, padded pitch, a minimal FIFO read slowly
    o.name = "small-fifo";
    o.caps = Device::kCapRectFill | Device::kCapRectCopy | Device::kCapCursor | Device::kCapCursorBypass2 | Device::kCap8Bit;
    o.bpps = {32, 24, 16, 8}, o.depth16 = 15, o.pitch_align = 16, o.cmds_per_run = 3, o.fifo = 4096 + 12 * 1024;
    o.vram = 8u << 20;
    v.push_back({o, fb::kDepth32 | fb::kDepth24 | fb::kDepth15 | fb::kDepth8});
    return v;
}

fb::FbDev* open(const Config& c) {
    g_dev.init(c);
    g_dev.error = [](const std::string& s) { check(false, "device: %s", s.c_str()); };
    if (c.caps & (1u << 27)) { // SVGA_CAP_GBOBJECTS: the SVGA3D model answers its registers
        g_dev.ext_read = [](uint32_t r, uint32_t& v) { return g_gb.reg_read(r, v); };
        g_dev.ext_write = [](uint32_t r, uint32_t v) { return g_gb.reg_write(r, v); };
        g_gb.legacy = [](const uint32_t* w, uint32_t n) { return g_dev.command(w, n); };
    }
    abi::PciDevInfo p{};
    p.vendor = 0x15ad, p.device = 0x0405;
    p.bar[0].flags = abi::kPciBarIo, p.bar[0].addr = kPort, p.bar[0].size = 16;
    p.bar[1].flags = abi::kPciBarMapped, p.bar[1].va = reinterpret_cast<uintptr_t>(g_dev.vram.data());
    p.bar[1].size = p.bar[1].map_size = g_dev.vram.size();
    p.bar[2].flags = abi::kPciBarMapped, p.bar[2].va = reinterpret_cast<uintptr_t>(g_dev.fifo.data());
    p.bar[2].size = p.bar[2].map_size = g_dev.fifo.size() * 4;
    static abi::IoRing ring;
    return fb::probe_vmware_svga_pci(ring, p);
}

uint32_t pack(const fb::FbDev& b, uint32_t rgb) { return gpu::fmt2d_pack_rgb(b.fmt, rgb); }

// Random fills, copies and CPU writes against a reference of the frame buffer
void test_2d(fb::FbDev* b, std::mt19937& rng, uint32_t ops) {
    const uint32_t bytes = b->bpp / 8, pitch = b->pitch;
    std::vector<uint8_t> ref(g_dev.vram.begin(), g_dev.vram.begin() + size_t{pitch} * b->height);
    auto px = [&](std::vector<uint8_t>& m, uint32_t x, uint32_t y) { return &m[size_t{y} * pitch + size_t{x} * bytes]; };
    auto rect = [&](uint32_t& x, uint32_t& y, uint32_t& w, uint32_t& h) {
        w = 1 + rng() % std::min(b->width, 200u), h = 1 + rng() % std::min(b->height, 120u);
        x = rng() % (b->width - w + 1), y = rng() % (b->height - h + 1);
    };
    uint32_t hw = 0;
    if (pitch % bytes) { // the hooks count the pitch in pixels
        check(!b->hw_fill_rect || !b->hw_fill_rect(b, 0, pitch / bytes, 0, 0, 1, 1, 0), "fill at pitch %u taken", pitch);
        check(!b->hw_blit_2d || !b->hw_blit_2d(b, 0, 0, pitch / bytes, 0, 0, 1, 0, 1, 1), "copy at pitch %u taken", pitch);
        return;
    }
    for (uint32_t n = 0; n < ops; ++n) {
        uint32_t x, y, w, h;
        rect(x, y, w, h);
        const uint32_t kind = rng() % 3, v = rng() & (bytes == 4 ? 0xffffffu : (1u << b->bpp) - 1);
        if (n == ops / 4) g_dev.refresh(); // QEMU's screen takes the mode
        if (kind == 0 && b->hw_fill_rect && b->hw_fill_rect(b, 0, pitch / bytes, x, y, w, h, v)) {
            for (uint32_t j = 0; j < h; ++j)
                for (uint32_t i = 0; i < w; ++i)
                    for (uint32_t k = 0; k < bytes; ++k) px(ref, x + i, y + j)[k] = static_cast<uint8_t>(v >> (8 * k));
            ++hw;
        } else if (const uint32_t sx = rng() % (b->width - w + 1), sy = rng() % (b->height - h + 1);
                   kind == 1 && b->hw_blit_2d && b->hw_blit_2d(b, 0, 0, pitch / bytes, x, y, sx, sy, w, h)) {
            std::vector<uint8_t> t;
            for (uint32_t j = 0; j < h; ++j) t.insert(t.end(), px(ref, sx, sy + j), px(ref, sx, sy + j) + size_t{w} * bytes);
            for (uint32_t j = 0; j < h; ++j) memcpy(px(ref, x, y + j), &t[size_t{j} * w * bytes], size_t{w} * bytes);
            ++hw;
        } else { // the CPU draws after the device is idle, as gpu-srv does
            b->hw_wait_idle(b);
            for (uint32_t j = 0; j < h; ++j)
                for (uint32_t i = 0; i < w; ++i) {
                    const uint8_t c = static_cast<uint8_t>(rng());
                    for (uint32_t k = 0; k < bytes; ++k) px(ref, x + i, y + j)[k] = px(g_dev.vram, x + i, y + j)[k] = c;
                }
        }
    }
    b->hw_wait_idle(b);
    size_t bad = 0;
    for (uint32_t y = 0; y < b->height; ++y) bad += memcmp(px(ref, 0, y), px(g_dev.vram, 0, y), size_t{b->width} * bytes) != 0;
    check(bad == 0, "%zu rows differ after %u ops (%u on the device)", bad, ops, hw);
    check(hw > ops / 4 || (!b->hw_fill_rect && !b->hw_blit_2d), "only %u of %u ops on the device", hw, ops);
    // The hooks leave what the device cannot do to others
    if (b->hw_fill_rect) {
        check(!b->hw_fill_rect(b, 4096, pitch / bytes, 0, 0, 1, 1, 0), "fill offscreen taken");
        check(!b->hw_fill_rect(b, 0, pitch / bytes + 1, 0, 0, 1, 1, 0), "fill of another pitch taken");
        check(!b->hw_fill_rect(b, 0, pitch / bytes, b->width - 1, 0, 2, 1, 0), "fill past the edge taken");
    }
    if (b->hw_blit_2d) check(!b->hw_blit_2d(b, 0, 8192, pitch / bytes, 0, 0, 0, 0, 1, 1), "copy from offscreen taken");
}

void test_cursor(fb::FbDev* b, std::mt19937& rng) {
    if (!b->hw_cursor) return;
    std::vector<uint32_t> img(64 * 64);
    for (uint32_t& p : img) p = (rng() & 1) ? 0xff000000u | (rng() & 0xffffff) : 0;
    const uint32_t defs = g_dev.cur_defs;
    // A command has to fit into the FIFO: the device reads only whole ones
    const bool alpha = g_dev.cfg.caps & Device::kCapAlphaCursor;
    const uint32_t words = alpha ? 6 + 64 * 64 : 8 + 2 * 64 + 64 * 64 * b->bpp / 32;
    if (words * 4 + 4 > g_dev.fifo_max() - g_dev.fifo_min()) {
        check(!b->hw_cursor_set(b, img.data(), 5, 7), "cursor of %u words taken", words);
        return;
    }
    check(b->hw_cursor_set(b, img.data(), 5, 7), "cursor set");
    b->hw_wait_idle(b);
    check(g_dev.cur_defs == defs + 1 && g_dev.cur_w == 64 && g_dev.cur_h == 64 && g_dev.cur_hx == 5 && g_dev.cur_hy == 7,
          "cursor defined %ux%u hot %u,%u", g_dev.cur_w, g_dev.cur_h, g_dev.cur_hx, g_dev.cur_hy);
    uint32_t bad = 0;
    for (uint32_t i = 0; i < 64 * 64 && g_dev.cur_argb.size() == 64 * 64; ++i) {
        const uint32_t want = g_dev.cur_alpha || !img[i] ? img[i] : 0xff000000u | g_dev.expand(pack(*b, img[i] & 0xffffff));
        bad += g_dev.cur_argb[i] != want;
    }
    check(bad == 0, "%u cursor pixels differ (alpha %d)", bad, g_dev.cur_alpha);
    check(b->hw_cursor_move(b, 100, -5, true), "cursor move");
    fb::svga::host_yield();
    check(g_dev.cur_x == 100 && g_dev.cur_y == -5 && g_dev.cur_on == 1, "cursor at %d,%d on %u", g_dev.cur_x, g_dev.cur_y, g_dev.cur_on);
    check(b->hw_cursor_move(b, 3, 4, false), "cursor hide");
    fb::svga::host_yield();
    check(g_dev.cur_x == 3 && g_dev.cur_y == 4 && g_dev.cur_on == 0, "cursor hidden at %d,%d on %u", g_dev.cur_x, g_dev.cur_y, g_dev.cur_on);
}

void test_fence(fb::FbDev* b) {
    const uint64_t t = b->hw_fence(b);
    check(t != 0, "fence token");
    uint32_t polls = 0;
    while (!b->hw_fence_passed(b, t) && polls < 100000) fb::svga::host_yield(), ++polls;
    check(b->hw_fence_passed(b, t), "fence %llu never passed", static_cast<unsigned long long>(t));
    if (g_dev.cfg.fifo_caps & Device::kFifoCapFence) check(g_dev.fences > 0 && g_dev.fifo[6] == static_cast<uint32_t>(t), "fence command");
}

void run_case(const Case& c, uint32_t ops, uint32_t seed) {
    std::mt19937 rng(seed);
    g_where = c.cfg.name;
    fb::FbDev* b = open(c.cfg);
    check(b != nullptr, "probe");
    if (!b) return;
    check(b->depths == c.depths, "depths 0x%x, expected 0x%x", b->depths, c.depths);
    check(g_dev.running() && b->width == 1024 && b->height == 768 && b->depth() == 32, "first mode %ux%u depth %u", b->width,
          b->height, b->depth());
    check(b->pitch == g_dev.pitch() && b->pixels == reinterpret_cast<volatile uint32_t*>(g_dev.vram.data()), "pitch %u", b->pitch);
    b->hw_wait_idle(b);
    check(!g_dev.updates.empty() && g_dev.updates.back().w == 1024 && g_dev.updates.back().h == 768, "update of the first mode");
    check(b->hw_fill_rect == nullptr || (g_dev.cfg.caps & Device::kCapRectFill), "fill hook without the capability");
    for (uint32_t depth : gpu::kDepths)
        if (!(c.depths & fb::depth_bit(depth))) check(!b->hw_set_mode(b, 800, 600, depth), "depth %u the device lacks", depth);
    test_fence(b);
    for (uint32_t depth : gpu::kDepths) {
        if (!(c.depths & fb::depth_bit(depth))) continue;
        g_where = std::string(c.cfg.name) + "/" + std::to_string(depth);
        const uint32_t w = 800 + (rng() % 8) * 3, h = 600;
        check(b->hw_set_mode(b, w, h, depth), "set mode %ux%u", w, h);
        check(b->width == w && b->height == h && b->depth() == depth && g_dev.width == w && g_dev.height == h &&
                  b->pitch == g_dev.pitch(), "mode %ux%u/%u, device %ux%u bpp %u", b->width, b->height, b->depth(), g_dev.width,
              g_dev.height, g_dev.bpp);
        if (depth == 8) {
            uint32_t bad = 0;
            for (uint32_t i = 0; i < 256; ++i) bad += g_dev.expand(i) != fb::rgb332_palette(i);
            check(bad == 0, "%u palette entries differ", bad);
        }
        test_2d(b, rng, ops);
        test_cursor(b, rng);
        b->hw_wait_idle(b);
        g_dev.updates.clear();
        b->hw_flush(b);
        b->hw_wait_idle(b);
        check(g_dev.updates.size() == 1 && g_dev.updates[0].w == w && g_dev.updates[0].h == h, "flush updates the screen");
    }
    check(!b->hw_set_mode(b, c.cfg.max_w + 1, 600, 32), "width past the maximum");
    if (c.cfg.fifo < 64 * 1024) check(g_dev.wraps > 0, "FIFO never wrapped");
    printf("%-12s %u depths, %u words, %u wraps, %u fills, %u copies, %u dropped, %u syncs\n", c.cfg.name,
           __builtin_popcount(c.depths), g_dev.words_read, g_dev.wraps, g_dev.fills, g_dev.copies, g_dev.dropped, g_dev.syncs);
}

constexpr uint32_t kGbCaps = 1u << 24 | 1u << 27 | 1u << 28 | 1u << 31; // command buffers, GB objects, DX, CAP2 (S:419-426)

Config dx_config() {
    Config c;
    c.name = "dx";
    c.caps = Device::kCapRectCopy | Device::kCapCursor | Device::kCapCursorBypass2 | Device::kCapExtFifo | kGbCaps;
    c.fifo_caps = Device::kFifoCapFence | Device::kFifoCapReserve;
    c.mem_regs = 291;
    return c;
}

std::string status_of(fb::FbDev* b) {
    gpu::Vec<char> out;
    b->hw_status(b, out);
    return std::string(out.data(), out.size());
}

void test_3d(uint32_t seed) {
    std::mt19937 rng(seed);
    g_where = "dx";
    svgaemu::Gb3dConfig gc;
    gc.queue_depth = 3;
    g_gb.init(gc);
    g_gb.error = [](const std::string& s) { check(false, "%s", s.c_str()); };
    fb::FbDev* b = open(dx_config());
    check(b != nullptr, "probe");
    if (!b) return;
    S::SvgaDev& d = S::dev(b);
    check(d.gb.dx && d.gb.ready && d.gb.px && status_of(b).find(" dx=1 dx3d=1") != std::string::npos, "DX set up: %s",
          status_of(b).c_str());
    check(S::gb_init(d), "set up");
    check(g_gb.running[0] && g_gb.contexts.size() == 1 && g_gb.contexts.begin()->second.mob != svgaemu::Gb3d::kInvalid &&
              g_gb.contexts.begin()->second.cot_bytes[0] == 4096, "queue, context and view table");
    for (uint32_t t = 0; t < 6; ++t) check(g_gb.ot[t].depth != svgaemu::Gb3d::kInvalid, "object table %u", t);

    // BOs of gpu-srv: offsets past the frame buffer, MOBs of one page, of one table page and of two levels; surfaces of
    // every shape over them, filled by the CPU and taken by the device
    S::Gb& g = d.gb;
    struct Shape { uint32_t fmt, flags, w, h, depth, levels, layers; };
    constexpr uint32_t kRt = S::kSurfBindRenderTarget | S::kSurfBindShaderResource;
    const Shape shapes[] = {{S::kFmtB8G8R8A8Unorm, kRt, 32, 32, 1, 1, 1},     {S::kFmtR8G8B8A8Unorm, kRt, 300, 200, 1, 4, 1},
                            {S::kFmtB8G8R8X8Unorm, kRt, 1024, 600, 1, 1, 1},  {S::kFmtR5G6B5, kRt, 64, 48, 1, 1, 1},
                            {S::kFmtR32Float, kRt, 17, 9, 1, 1, 1},           {S::kFmtR5G6B5, 1 | kRt, 16, 16, 1, 5, 12},
                            {S::kFmtR32Float, kRt, 9, 7, 5, 3, 1},            {136, S::kSurfBindShaderResource, 64, 36, 1, 7, 3}};
    std::vector<S::SysBo*> bo(std::size(shapes));
    std::vector<S::Res*> surf(std::size(shapes));
    uint64_t used = d.base.sys_used; // the upload ring of the pipe
    auto model_img = [&](const S::Res* r) -> std::vector<uint8_t>& { return g_gb.surfaces[r->sid].img; };
    for (size_t i = 0; i < surf.size(); ++i) {
        const Shape& sh = shapes[i];
        const S::ResDesc desc{sh.fmt, sh.flags, sh.w, sh.h, sh.depth, sh.levels, sh.layers};
        const uint32_t bytes = S::res_bytes(desc);
        bo[i] = S::bo_take(d, bytes + static_cast<uint32_t>(rng() % 5000));
        check(bo[i] && bo[i]->off >= d.vram_size && (bo[i]->off & 0xffff) == 0 && S::bo_at(d, bo[i]->off + bytes - 1) == bo[i],
              "BO %zu of %u bytes", i, bytes);
        if (!bo[i]) continue;
        used += bo[i]->bytes;
        surf[i] = S::res_get(d, *bo[i], desc);
        check(surf[i] && S::res_get(d, *bo[i], desc) == surf[i], "surface %ux%ux%u, %u levels, %u layers of format %u", sh.w,
              sh.h, sh.depth, sh.levels, sh.layers, sh.fmt);
        if (!surf[i]) continue;
        std::vector<uint8_t> want(bytes);
        for (uint8_t& v : want) v = static_cast<uint8_t>(rng());
        check(S::bo_cpu_write(d, *bo[i], false), "CPU write");
        memcpy(bo[i]->cpu, want.data(), bytes);
        S::bo_cpu_wrote(*bo[i]);
        check(S::res_use(d, *surf[i]) && S::cb_idle(d) && model_img(surf[i]) == want, "the device takes the pages of %zu", i);
        const uint32_t probe_l = sh.levels - 1, probe_layer = sh.layers - 1;
        const size_t off = S::res_offset(desc, probe_l, probe_layer);
        check(off == g_gb.surfaces[surf[i]->sid].offset(probe_layer, probe_l) &&
                  S::res_pitch(desc, probe_l) == g_gb.surfaces[surf[i]->sid].pitch(probe_l), "layout of level %u, layer %u",
              probe_l, probe_layer);
        check(S::res_use(d, *surf[i]) && g.seq_last == g.seq_done, "a current copy is taken again");
    }
    check(d.base.sys_used == used, "sys_used %llu of %llu", static_cast<unsigned long long>(d.base.sys_used),
          static_cast<unsigned long long>(used));
    for (size_t i = 1; i < bo.size(); ++i) check(!bo[i] || !bo[i - 1] || bo[i]->off != bo[i - 1]->off, "BOs apart");
    check(g_gb.depth_seen[0] && g_gb.depth_seen[1] && g_gb.depth_seen[2], "page tables of depth 0, 1 and 2 (%u %u %u)",
          g_gb.depth_seen[0], g_gb.depth_seen[1], g_gb.depth_seen[2]);
    const uint64_t limit = d.base.sys_limit;
    d.base.sys_limit = d.base.sys_used + 4096;
    check(!S::bo_take(d, 8192) && S::bo_at(d, 0) == nullptr, "sys_limit kept");
    d.base.sys_limit = limit;

    // The device writes, the CPU reads it back; a second surface over the same pages takes them through the pages
    {
        S::Res& r = *surf[1];
        const uint32_t v = S::rt_view_create(d, r);
        const float c[4] = {0.2f, 0.4f, 0.6f, 0.8f};
        std::vector<uint8_t> want(bo[1]->cpu, bo[1]->cpu + r.bytes);
        uint8_t px[4];
        svgaemu::Gb3d::encode(r.desc.fmt, c, px);
        for (uint32_t p = 0; p < r.desc.w * r.desc.h; ++p) memcpy(&want[p * 4], px, 4);
        check(S::rt_view_clear(d, v, c), "clear");
        S::res_wrote(r);
        check(S::bo_cpu_read(d, *bo[1]) && memcmp(bo[1]->cpu, want.data(), want.size()) == 0, "the CPU reads the clear");
        S::rt_view_clear(d, v, c);
        S::res_wrote(r);
        S::ResDesc other = r.desc;
        other.fmt = S::kFmtB8G8R8A8Unorm;
        S::Res* r2 = S::res_get(d, *bo[1], other);
        const uint32_t rb = g_gb.readbacks;
        check(r2 && r2 != &r && S::res_use(d, *r2) && S::cb_idle(d) && g_gb.readbacks == rb + 1 && model_img(r2) == want,
              "a second surface over the pages");
        // Part of the pages written by the CPU after the device wrote them: the rest keeps what the device wrote
        S::rt_view_clear(d, v, c);
        S::res_wrote(r);
        check(S::bo_cpu_write(d, *bo[1], true), "partial write");
        memset(bo[1]->cpu + 64, 0x5a, 32), memset(&want[64], 0x5a, 32);
        S::bo_cpu_wrote(*bo[1]);
        check(S::res_use(d, r) && S::cb_idle(d) && model_img(&r) == want, "partial CPU write over device contents");
        // A queued update reads the pages before the CPU changes them again
        memset(bo[1]->cpu, 0x11, 16);
        S::bo_cpu_wrote(*bo[1]);
        check(S::res_use(d, r), "update queued");
        std::vector<uint8_t> before(bo[1]->cpu, bo[1]->cpu + r.bytes);
        check(S::bo_cpu_write(d, *bo[1], false), "write after the update");
        memset(bo[1]->cpu, 0x22, 16);
        S::bo_cpu_wrote(*bo[1]);
        check(S::cb_idle(d) && model_img(&r) == before, "the update saw the pages before the second write");
        S::rt_view_destroy(d, v);
    }

    // The hooks of gpu-srv over them
    {
        S::mem_hooks(*b);
        uint64_t off = 0, off2 = 0;
        uint8_t* cpu = nullptr;
        uint64_t place = 0;
        check(b->hw_sys_take(b, 3 * 4096 + 5, off, cpu) && cpu && b->hw_sys_cpu(b, off + 100, 8) == cpu + 100 &&
                  !b->hw_sys_cpu(b, off + 4 * 4096, 1) && !b->hw_bo_place(b, fb::BoPlace{}, place),
              "hw_sys_take at 0x%llx", static_cast<unsigned long long>(off));
        bool zero = true;
        for (uint32_t k = 0; cpu && k < 4 * 4096; ++k) zero &= cpu[k] == 0;
        check(zero && b->hw_sys_take(b, 1, off2, cpu) && off2 != off, "zeroed, apart");
        const uint64_t was = d.base.sys_used;
        b->hw_sys_give(b, off), b->hw_sys_give(b, off2);
        check(d.base.sys_used == was - 5 * 4096 && !b->hw_sys_cpu(b, off, 1), "hw_sys_give");
    }

    // Shared pages: mapped as they are, 8 KiB pages split; what clients write reaches the next submission
    {
        S::DevMem pages;
        check(S::host_mem_alloc(4 * 8192, true, pages), "shared pages");
        const uint64_t bus[4] = {pages.bus[0], pages.bus[2], pages.bus[4], pages.bus[6]};
        S::SysBo* sh = S::bo_map(d, bus, 4, 8192, pages.cpu);
        check(sh && sh->shared && sh->cpu == pages.cpu && d.base.sys_used == used, "shared buffer mapped");
        if (sh) {
            const S::ResDesc bd{S::kFmtBuffer, 1u << 20, sh->bytes, 1, 1, 1, 1};
            S::Res* r = S::res_get(d, *sh, bd);
            for (uint32_t k = 0; k < sh->bytes; ++k) pages.cpu[k] = static_cast<uint8_t>(k * 7);
            check(r && S::res_use(d, *r) && S::cb_idle(d) && memcmp(model_img(r).data(), pages.cpu, sh->bytes) == 0, "shared contents");
            pages.cpu[9000] ^= 0xff;
            S::mem_submit_end(d);
            check(S::res_use(d, *r) && S::cb_idle(d) && memcmp(model_img(r).data(), pages.cpu, sh->bytes) == 0, "client write seen");
            S::bo_give(d, sh);
        }
        S::host_mem_free(pages);
    }

    // Display: colour BOs in the layout of the device, shown through screen target 0, then the frame buffer again
    {
        S::display_hooks(*b);
        fb::ColorSurf cs;
        cs.fmt = abi::PipeFmt::kB8G8R8A8Unorm, cs.width = b->width, cs.height = b->height;
        check(b->color_layout(b, cs) && cs.tiling && cs.shows && cs.pitch == cs.width * 4 && cs.bytes >= cs.pitch * cs.height,
              "colour layout");
        uint8_t* cpu = nullptr;
        check(b->hw_sys_take(b, cs.bytes, cs.vram_off, cpu), "colour BO");
        fb::CpuRows rows;
        const gpu::pipe::Rect all{0, 0, cs.width, cs.height};
        check(b->color_cpu_begin(b, cs, all, false, rows) && rows.at == cpu && rows.pitch == cs.pitch, "CPU view");
        for (uint32_t k = 0; k < cs.pitch * cs.height; ++k) rows.at[k] = static_cast<uint8_t>(k * 13 + 1);
        b->color_cpu_end(b, cs, all, true);
        const std::vector<uint8_t> pattern(cpu, cpu + size_t{cs.pitch} * cs.height);
        check(b->color_show(b, cs, true) && S::cb_idle(d) && g_dev.hide && g_gb.screen == pattern, "the screen shows the BO");
        S::Res* r = S::res_get(d, *S::bo_at(d, cs.vram_off), S::color_desc(d, cs.fmt, cs.width, cs.height));
        const uint32_t v = r ? S::rt_view_create(d, *r) : S::kInvalidId;
        const float c[4] = {1, 0.5f, 0, 1};
        check(r && S::res_use(d, *r) && S::rt_view_clear(d, v, c), "draw into the shown BO");
        if (r) S::res_wrote(*r);
        const uint32_t rb = g_gb.readbacks;
        check(b->color_show(b, cs, true) && S::cb_idle(d) && g_gb.readbacks == rb && g_gb.screen[0] == 0 && g_gb.screen[1] == 0x80 &&
                  g_gb.screen[2] == 0xff, "the screen shows what the device drew, without a readback");
        uint8_t px[16];
        check(b->color_read(b, cs, gpu::pipe::Rect{5, 7, 4, 1}, px, 16) && px[0] == 0 && px[1] == 0x80 && px[2] == 0xff &&
                  g_gb.readbacks == rb + 1, "colour read");
        fb::ColorSurf small = cs;
        small.width = 100, small.height = 100;
        check(b->color_layout(b, small) && !b->color_show(b, small, true), "a BO not of the screen's size is not shown");
        S::rt_view_destroy(d, v);
        const size_t updates = g_dev.updates.size();
        check(!b->hw_set_scanout(b, 4096, true) && b->hw_set_scanout(b, 0, true) && !g_dev.hide && g_gb.targets.empty(),
              "back to the frame buffer");
        b->hw_flush(b);
        S::cb_idle(d);
        check(g_dev.updates.size() > updates, "the frame buffer is updated again");
        b->hw_sys_give(b, cs.vram_off);
    }

    // More views than one page of the table holds: it grows twice and keeps the older ones
    std::vector<uint32_t> views, of;
    for (uint32_t i = 0; i < 300; ++i) {
        const uint32_t k = i % 5u;
        const uint32_t v = S::rt_view_create(d, *surf[k]);
        check(v != S::kInvalidId, "view %u", i);
        views.push_back(v), of.push_back(k);
    }
    check(S::cb_idle(d), "views sent");
    auto& rt = g_gb.contexts.begin()->second.rt;
    uint32_t bad = 0;
    for (size_t i = 0; i < views.size(); ++i) bad += !rt.count(views[i]) || rt[views[i]].sid != surf[of[i]]->sid;
    check(rt.size() == views.size() && bad == 0 && g_gb.contexts.begin()->second.cot_bytes[0] == 16384,
          "%zu views, %u wrong, table of %u bytes", rt.size(), bad, g_gb.contexts.begin()->second.cot_bytes[0]);
    for (size_t i : {size_t{0}, size_t{3}, size_t{4}, size_t{151}, size_t{297}}) {
        S::Res& s = *surf[of[i]];
        float c[4] = {static_cast<float>(rng() % 256) / 255.0f, 0.5f, static_cast<float>(rng() % 1000) / 999.0f, 1.0f};
        check(S::res_use(d, s) && S::rt_view_clear(d, views[i], c), "clear of view %u", views[i]);
        S::res_wrote(s);
        check(S::bo_cpu_read(d, *s.bo), "read back");
        uint8_t px[4];
        svgaemu::Gb3d::encode(s.desc.fmt, c, px);
        const uint32_t cpp = S::res_pitch(s.desc, 0) / s.desc.w;
        uint32_t wrong = 0;
        for (size_t p = 0; p < size_t{s.desc.w} * s.desc.h; ++p) wrong += memcmp(s.bo->cpu + p * cpp, px, cpp) != 0;
        check(wrong == 0, "%u pixels wrong after the clear of format %u", wrong, s.desc.fmt);
    }

    // Fences: a token passes once the device has run its buffer, buffers stay in flight meanwhile
    const uint64_t t0 = b->hw_fence(b);
    for (uint32_t i = 0; i < 6; ++i) {
        const float c[4] = {0.25f * static_cast<float>(i % 4), 0, 0, 1};
        S::rt_view_clear(d, views[i], c);
        S::cb_flush(d);
    }
    const uint64_t t1 = b->hw_fence(b);
    check(t1 > t0 && !b->hw_fence_passed(b, t1), "fence %llu passed before the device ran it", static_cast<unsigned long long>(t1));
    b->hw_wait_idle(b);
    check(b->hw_fence_passed(b, t0) && b->hw_fence_passed(b, t1) && g_gb.max_queued > 1 && g_gb.queue_full > 0,
          "fences after idle; %u buffers queued at most, %u full", g_gb.max_queued, g_gb.queue_full);

    // A command the device refuses: it is skipped, the rest of its buffer and the buffers queued after it run
    uint32_t refused = 0;
    g_gb.error = [&](const std::string&) { ++refused; };
    float cc[3][4] = {{1, 0, 0, 1}, {0, 1, 0, 1}, {0, 0, 1, 1}};
    S::rt_view_clear(d, views[0], cc[0]);
    S::rt_view_clear(d, 4000, cc[0]);
    S::rt_view_clear(d, views[1], cc[1]);
    S::cb_flush(d);
    S::rt_view_clear(d, views[2], cc[2]);
    S::cb_flush(d);
    const uint32_t pre = g_gb.preempted;
    check(S::cb_idle(d) && refused == 1 && d.gb.errors == 1 && d.gb.error_cmd == S::kCmdDxClearRenderTargetView &&
              g_gb.preempted > pre, "refused clear: %u refused, %u errors, cmd %u, %u preempted", refused, d.gb.errors,
          d.gb.error_cmd, g_gb.preempted - pre);
    g_gb.error = [](const std::string& s) { check(false, "%s", s.c_str()); };
    for (uint32_t k = 0; k < 3; ++k) {
        S::Res& s = *surf[of[k]];
        uint8_t px[4];
        svgaemu::Gb3d::encode(s.desc.fmt, cc[k], px);
        S::res_wrote(s);
        check(S::bo_cpu_read(d, *s.bo) && memcmp(s.bo->cpu, px, S::res_pitch(s.desc, 0) / s.desc.w) == 0,
              "clear %u around the refused one", k);
    }

    for (uint32_t v : views) S::rt_view_destroy(d, v);
    for (S::SysBo* p : bo) S::bo_give(d, p);
    S::cb_idle(d);
    check(rt.empty() && g_gb.surfaces.size() == 2 && g_gb.live_mobs() == 3, "%zu views, %zu surfaces, %zu MOBs left", rt.size(),
          g_gb.surfaces.size(), g_gb.live_mobs());
    S::gb_fini(d);
    S::cb_fini(d);
    bool tables = false;
    for (auto& t : g_gb.ot) tables |= t.depth != svgaemu::Gb3d::kInvalid;
    check(!tables && g_gb.contexts.empty() && !g_gb.running[0] && fb::svga::g_mem.empty(), "teardown: %zu allocations left",
          fb::svga::g_mem.size());
    check(g_gb.queue_full > 0 && g_gb.cmd_errors == 1 && g_gb.legacy_cmds > 0, "%u full queues, %u refused, %u FIFO commands",
          g_gb.queue_full, g_gb.cmd_errors, g_gb.legacy_cmds);
    printf("%-12s %u buffers, %u commands, %u updates, %u readbacks, %u clears, %u tables set, %u full\n", "dx", g_gb.buffers,
           g_gb.commands, g_gb.updates, g_gb.readbacks, g_gb.clears, g_gb.cotables, g_gb.queue_full);

    // Without the DXCONTEXT devcap nothing is set up
    g_where = "dx-none";
    g_gb.init(gc);
    g_gb.devcaps[95] = 0;
    b = open(dx_config());
    check(b && !S::dev(b).gb.dx && !S::gb_init(S::dev(b)) && S::dev(b).gb.cb && g_gb.contexts.empty() &&
              g_gb.ot[0].depth == svgaemu::Gb3d::kInvalid, "no DX context offered");
}


// --- pipe_draw against the software pipe: random scenes, the model runs what the driver sends with D3D's rules ---

namespace P = gpu::pipe;
namespace SH = gpu::shader;
using abi::PipeFmt;

// Memory of a scene: a BO of the driver and the same bytes in the arena of the reference
struct Buf {
    S::SysBo* bo = nullptr;
    uint64_t ref = 0, bytes = 0;
};
struct Scene {
    fb::FbDev* b;
    S::SvgaDev& d;
    std::vector<uint8_t> arena;
    std::deque<Buf> bufs;
    Buf& take(uint64_t bytes) {
        Buf x;
        x.bytes = bytes;
        x.bo = S::bo_take(d, static_cast<uint32_t>(bytes));
        x.ref = (arena.size() + 4095) & ~uint64_t{4095};
        arena.resize(x.ref + bytes);
        bufs.push_back(x);
        return bufs.back();
    }
    void put(const Buf& x, uint64_t off, const void* p, uint32_t n) {
        check(b->pipe_write(b, x.bo->off + off, p, n), "pipe_write of %u bytes", n);
        memcpy(&arena[x.ref + off], p, n);
    }
    void release() {
        for (Buf& x : bufs) S::bo_give(d, x.bo);
        bufs.clear();
    }
};

float frand(std::mt19937& rng, float lo, float hi) { return lo + (hi - lo) * static_cast<float>(rng() % 100001) / 100000.0f; }

// VS: position (optionally by a matrix of constant buffer 0), colour and texture coordinates passed on, clip and cull
// distances, a point size from the texture coordinates
SH::Module make_vs(uint32_t kind) {
    SH::Module m;
    m.stage = SH::Stage::kVertex;
    const uint32_t ip = m.input(SH::Sem::kGeneric, 0), ic = m.input(SH::Sem::kGeneric, 1), it = m.input(SH::Sem::kGeneric, 2);
    const uint32_t op = m.output(SH::Sem::kPosition), oc = m.output(SH::Sem::kGeneric, 0), ot = m.output(SH::Sem::kGeneric, 3);
    SH::Src pos = SH::isrc(ip);
    if (kind & 16) { // each instance moved: position + w (0.13, -0.07) instance
        const uint32_t ii = m.input(SH::Sem::kInstanceId, 0, SH::Interp::kFlat, 1), f = m.temp(), q = m.temp();
        m.emit(SH::Op::kI2F, SH::rdst(f, 1), SH::isrc(ii, SH::swz(0, 0, 0, 0)));
        m.emit(SH::Op::kMul, SH::rdst(f, 3), SH::rsrc(f, SH::swz(0, 0, 0, 0)), SH::isrc(ip, SH::swz(3, 3, 3, 3)));
        m.emit(SH::Op::kMov, SH::rdst(q), SH::isrc(ip));
        m.emit(SH::Op::kMad, SH::rdst(q, 3), SH::rsrc(f), SH::msrc(m.imm_f(0.13f, -0.07f, 0, 0)), SH::isrc(ip));
        pos = SH::rsrc(q);
    }
    if (kind & 1) {
        m.cbuf(0, 5);
        const uint32_t t = m.temp();
        for (uint32_t r = 0; r < 4; ++r) m.emit(SH::Op::kDp4, SH::rdst(t, static_cast<uint8_t>(1u << r)), pos, SH::csrc(0, r));
        m.emit(SH::Op::kMov, SH::odst(op), SH::rsrc(t));
        m.emit(SH::Op::kMul, SH::odst(oc), SH::isrc(ic), SH::csrc(0, 4));
    } else {
        m.emit(SH::Op::kMov, SH::odst(op), pos);
        m.emit(SH::Op::kMov, SH::odst(oc), SH::isrc(ic));
    }
    m.emit(SH::Op::kMov, SH::odst(ot), SH::isrc(it));
    if (kind & 2) { // a clip distance: x + 0.5 >= 0
        const uint32_t cd = m.output(SH::Sem::kClipDist, 0, 1);
        m.emit(SH::Op::kAdd, SH::odst(cd, 1), SH::isrc(ip, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_f(0.5f, 0, 0, 0)));
    }
    if (kind & 8) { // a cull distance: y + 0.4
        const uint32_t cd = m.output(SH::Sem::kCullDist, 0, 1);
        m.emit(SH::Op::kAdd, SH::odst(cd, 1), SH::isrc(ip, SH::swz(1, 1, 1, 1)), SH::msrc(m.imm_f(0.4f, 0, 0, 0)));
    }
    if (kind & 4) { // point size 0.5 + 6 |s|
        const uint32_t ps = m.output(SH::Sem::kPointSize, 0, 1);
        m.emit(SH::Op::kMad, SH::odst(ps, 1), SH::abs(SH::isrc(it, SH::swz(0, 0, 0, 0))), SH::msrc(m.imm_f(6, 0, 0, 0)),
               SH::msrc(m.imm_f(0.5f, 0, 0, 0)));
    }
    return m;
}

// GS of a GL program: every VS output passed on per vertex, the primitive id as well. mode 0: the primitive, 1: its
// vertices and their centre as points, 2: its outline as a line strip, 3: the primitive and a copy moved by (0.15, -0.1)
// w with the colour reversed. Adjacent vertices count for the centre only. layer: the primitive id as kLayer
SH::Module make_gs(SH::GsPrim in, uint32_t mode, const SH::Module& vs, bool layer) {
    SH::Module m;
    m.stage = SH::Stage::kGeometry, m.gs_in = in;
    const uint32_t nv = SH::gs_prim_vertices(in);
    const bool adj = in == SH::GsPrim::kLinesAdj || in == SH::GsPrim::kTrianglesAdj;
    std::vector<uint32_t> main; // the primitive's own vertices
    for (uint32_t v = 0; v < nv; v += adj ? 2 : 1) main.push_back(in == SH::GsPrim::kLinesAdj ? v + 1 : v);
    if (in == SH::GsPrim::kLinesAdj) main.resize(2);
    const SH::GsPrim cls = in == SH::GsPrim::kPoints ? SH::GsPrim::kPoints
                         : in == SH::GsPrim::kLines || in == SH::GsPrim::kLinesAdj ? SH::GsPrim::kLines : SH::GsPrim::kTriangles;
    m.gs_out = mode == 1 ? SH::GsPrim::kPoints : mode == 2 ? SH::GsPrim::kLines : cls;
    const uint32_t nm = static_cast<uint32_t>(main.size());
    m.gs_max_vertices = static_cast<uint16_t>(mode == 1 ? nm + 1 : mode == 2 ? nm + 1 : mode == 3 ? 2 * nm : nm);
    std::vector<uint32_t> ins, outs;
    for (const SH::Io& o : vs.outputs)
        ins.push_back(m.input(o.sem, o.index, SH::Interp::kSmooth, o.mask)), outs.push_back(m.output(o.sem, o.index, o.mask));
    const uint32_t ipid = m.input(SH::Sem::kPrimitiveId, 0, SH::Interp::kFlat, 1), opid = m.output(SH::Sem::kPrimitiveId, 0, 1);
    const uint32_t olay = layer ? m.output(SH::Sem::kLayer, 0, 1) : 0;
    auto put = [&](uint32_t v, int copy) { // vertex v of the input, the moved copy, or (v ~0u) the centre
        for (size_t k = 0; k < outs.size(); ++k) {
            const SH::Io& o = vs.outputs[k];
            if (v == ~0u) {
                const uint32_t t = m.temp();
                m.emit(SH::Op::kMov, SH::rdst(t), SH::gsrc(0, ins[k]));
                for (uint32_t q = 1; q < nv; ++q) m.emit(SH::Op::kAdd, SH::rdst(t), SH::rsrc(t), SH::gsrc(q, ins[k]));
                const float f = 1.0f / static_cast<float>(nv);
                m.emit(SH::Op::kMul, SH::odst(outs[k], o.mask), SH::rsrc(t), SH::msrc(m.imm_f(f, f, f, f)));
            } else if (copy && o.sem == SH::Sem::kPosition) {
                const uint32_t t = m.temp();
                m.emit(SH::Op::kMov, SH::rdst(t), SH::gsrc(v, ins[k]));
                m.emit(SH::Op::kMad, SH::rdst(t, 3), SH::gsrc(v, ins[k], SH::swz(3, 3, 3, 3)), SH::msrc(m.imm_f(0.15f, -0.1f, 0, 0)),
                       SH::rsrc(t));
                m.emit(SH::Op::kMov, SH::odst(outs[k]), SH::rsrc(t));
            } else if (copy && o.sem == SH::Sem::kGeneric && o.index == 0) {
                m.emit(SH::Op::kAdd, SH::odst(outs[k]), SH::neg(SH::gsrc(v, ins[k])), SH::msrc(m.imm_f(1, 1, 1, 1)));
            } else m.emit(SH::Op::kMov, SH::odst(outs[k], o.mask), SH::gsrc(v, ins[k]));
        }
        const uint32_t t = m.temp();
        m.emit(SH::Op::kIAdd, SH::rdst(t, 1), SH::isrc(ipid, SH::swz_rep(0)), SH::isrc(ipid, SH::swz_rep(0)));
        m.emit(SH::Op::kIAdd, SH::odst(opid, 1), SH::rsrc(t, SH::swz_rep(0)), SH::msrc(m.imm_u(copy ? 1u : 0u, 0, 0, 0)));
        if (layer) m.emit(SH::Op::kMov, SH::odst(olay, 1), SH::isrc(ipid, SH::swz_rep(0)));
        m.emit(SH::Op::kEmit);
    };
    switch (mode) {
    case 1: for (uint32_t v : main) put(v, 0); put(~0u, 0); break;
    case 2: for (uint32_t v : main) put(v, 0); if (nm > 1) put(main[0], 0); else put(~0u, 0); break;
    case 3: for (uint32_t v : main) put(v, 0); m.emit(SH::Op::kEndPrim); for (uint32_t v : main) put(v, 1); break;
    default: for (uint32_t v : main) put(v, 0); break;
    }
    m.emit(SH::Op::kEndPrim);
    m.emit(SH::Op::kRet);
    return m;
}

// FS: the colour (flat or without perspective), modulated by a texture, by FragCoord, by constants, with discard, by
// PointCoord
// Unit 0: a 2D texture by one of the texture ops (top); unit 1 (u1 < 4): a 2D array, cube, 3D or shadow 2D texture
constexpr SH::TexTarget kUnit1[4] = {SH::TexTarget::k2DArray, SH::TexTarget::kCube, SH::TexTarget::k3D, SH::TexTarget::kShadow2D};

// extra bit 0: blue halved on back faces, bit 1: green from the primitive id
// tbuf: a texel of a buffer texture on unit 2 (S::TexRet of tret) by the colour's red, averaged into it
// op1: unit 1 (but shadow) by 0 tex, 1 txb, 2 txl, 3 txd
SH::Module make_fs(uint32_t kind, uint32_t ncolor, uint32_t top = 0, uint32_t u1 = 4, uint32_t extra = 0, uint32_t tbuf = 0,
                   SH::TexRet tret = SH::TexRet::kFloat, uint32_t op1 = 0) {
    SH::Module m;
    m.stage = SH::Stage::kFragment;
    const uint32_t ic = m.input(SH::Sem::kGeneric, 0, kind & 16 ? SH::Interp::kFlat : kind & 64 ? SH::Interp::kNoPerspective : SH::Interp::kSmooth);
    const uint32_t c = m.temp();
    m.emit(SH::Op::kMov, SH::rdst(c), SH::isrc(ic));
    if (kind & 1) {
        const uint32_t it = m.input(SH::Sem::kGeneric, 3), t = m.temp(), q = m.temp();
        m.sampler(0, SH::TexTarget::k2D);
        SH::Inst* i = nullptr;
        using O = SH::Op;
        switch (top) {
        case 1: i = &m.emit(O::kTxb, SH::rdst(t), SH::isrc(it), SH::msrc(m.imm_f(-1.5f, 0, 0, 0))); break;
        case 2: i = &m.emit(O::kTxl, SH::rdst(t), SH::isrc(it), SH::msrc(m.imm_f(1.25f, 0, 0, 0))); break;
        case 3: // projective: (s q, t q, 0, q)
            m.emit(O::kMul, SH::rdst(q), SH::isrc(it, SH::swz(0, 1, 2, 2)), SH::msrc(m.imm_f(1.5f, 1.5f, 0, 0)));
            m.emit(O::kMov, SH::rdst(q, 8), SH::msrc(m.imm_f(0, 0, 0, 1.5f)));
            i = &m.emit(O::kTxp, SH::rdst(t), SH::rsrc(q));
            break;
        case 4: { // explicit derivatives, twice those of the coordinates
            const uint32_t dx = m.temp(), dy = m.temp();
            m.emit(O::kDdx, SH::rdst(dx), SH::isrc(it));
            m.emit(O::kDdy, SH::rdst(dy), SH::isrc(it));
            m.emit(O::kAdd, SH::rdst(dx), SH::rsrc(dx), SH::rsrc(dx));
            i = &m.emit(O::kTxd, SH::rdst(t), SH::isrc(it), SH::rsrc(dx), SH::rsrc(dy));
            break;
        }
        case 5: { // a texel fetch inside the level: min(size * fract(coordinates), size - 1)
            m.emit(O::kMov, SH::rdst(q), SH::msrc(m.imm_u(0, 0, 0, 0)));
            i = &m.emit(O::kTxs, SH::rdst(q), SH::rsrc(q));
            i->unit = 0, i->target = SH::TexTarget::k2D;
            const uint32_t f = m.temp();
            m.emit(O::kFract, SH::rdst(f, 3), SH::isrc(it));
            m.emit(O::kU2F, SH::rdst(t, 3), SH::rsrc(q));
            m.emit(O::kMul, SH::rdst(f, 3), SH::rsrc(f), SH::rsrc(t));
            m.emit(O::kF2U, SH::rdst(f, 3), SH::rsrc(f));
            m.emit(O::kIAdd, SH::rdst(q, 3), SH::rsrc(q), SH::msrc(m.imm_u(~0u, ~0u, 0, 0)));
            m.emit(O::kUMin, SH::rdst(f, 3), SH::rsrc(f), SH::rsrc(q));
            m.emit(O::kMov, SH::rdst(f, 12), SH::msrc(m.imm_u(0, 0, 0, 0)));
            i = &m.emit(O::kTxf, SH::rdst(t), SH::rsrc(f), SH::msrc(m.imm_u(0, 0, 0, 0)));
            break;
        }
        case 6: // texel offsets
            i = &m.emit(O::kTex, SH::rdst(t), SH::isrc(it));
            i->offset[0] = 3, i->offset[1] = -2;
            break;
        default: i = &m.emit(O::kTex, SH::rdst(t), SH::isrc(it)); break;
        }
        i->unit = 0, i->target = SH::TexTarget::k2D;
        m.emit(SH::Op::kMul, SH::rdst(c), SH::rsrc(c), SH::rsrc(t));
        if (u1 < 4) { // unit 1 at coordinates made from the same ones
            const SH::TexTarget tg = kUnit1[u1];
            m.sampler(1, tg);
            const uint32_t k = m.temp(), r = m.temp();
            static const float kScale[4][4] = {{1, 1, 4, 0}, {2, 2, 0, 0}, {1, 1, 0.7f, 0}, {1, 1, 0.8f, 0}};
            static const float kBias[4][4] = {{0, 0, 0, 0}, {-1, -1, 0.45f, 0}, {0, 0, 0.1f, 0}, {0, 0, 0.1f, 0}};
            m.emit(SH::Op::kMad, SH::rdst(k), SH::isrc(it, SH::swz(0, 1, 0, 0)),
                   SH::msrc(m.imm_f(kScale[u1][0], kScale[u1][1], kScale[u1][2], kScale[u1][3])),
                   SH::msrc(m.imm_f(kBias[u1][0], kBias[u1][1], kBias[u1][2], kBias[u1][3])));
            if (u1 == 3) m.emit(SH::Op::kMad, SH::rdst(k, 4), SH::isrc(it, SH::swz(1, 1, 1, 1)), SH::msrc(m.imm_f(0, 0, 0.8f, 0)),
                                SH::msrc(m.imm_f(0, 0, 0.1f, 0)));
            SH::Inst* jp;
            if (u1 == 3 || !op1) jp = &m.emit(SH::Op::kTex, SH::rdst(r), SH::rsrc(k));
            else if (op1 == 1) jp = &m.emit(SH::Op::kTxb, SH::rdst(r), SH::rsrc(k), SH::msrc(m.imm_f(-0.7f, 0, 0, 0)));
            else if (op1 == 2) jp = &m.emit(SH::Op::kTxl, SH::rdst(r), SH::rsrc(k), SH::msrc(m.imm_f(1.3f, 0, 0, 0)));
            else {
                const uint32_t dx = m.temp(), dy = m.temp();
                m.emit(SH::Op::kDdx, SH::rdst(dx), SH::rsrc(k));
                m.emit(SH::Op::kDdy, SH::rdst(dy), SH::rsrc(k));
                m.emit(SH::Op::kAdd, SH::rdst(dy), SH::rsrc(dy), SH::rsrc(dy));
                jp = &m.emit(SH::Op::kTxd, SH::rdst(r), SH::rsrc(k), SH::rsrc(dx), SH::rsrc(dy));
            }
            SH::Inst& j = *jp;
            j.unit = 1, j.target = tg;
            m.emit(SH::Op::kMad, SH::rdst(c), SH::rsrc(c), SH::rsrc(r), SH::rsrc(r, SH::swz(3, 3, 3, 3)));
            m.emit(SH::Op::kMul, SH::rdst(c), SH::rsrc(c), SH::msrc(m.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
        }
    }
    if (tbuf) { // element min(max(red, 0) * n, n - 1); integer texels scaled by 1 / 256
        m.sampler(2, SH::TexTarget::kBuffer, tret);
        const uint32_t i = m.temp(), t = m.temp();
        m.emit(SH::Op::kMax, SH::rdst(i, 1), SH::rsrc(c, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_f(0, 0, 0, 0)));
        m.emit(SH::Op::kMul, SH::rdst(i, 1), SH::rsrc(i, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_f(static_cast<float>(tbuf), 0, 0, 0)));
        m.emit(SH::Op::kF2U, SH::rdst(i, 1), SH::rsrc(i, SH::swz(0, 0, 0, 0)));
        m.emit(SH::Op::kUMin, SH::rdst(i, 1), SH::rsrc(i, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_u(tbuf - 1, 0, 0, 0)));
        SH::Inst& f = m.emit(SH::Op::kTxf, SH::rdst(t), SH::rsrc(i, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_u(0, 0, 0, 0)));
        f.unit = 2, f.target = SH::TexTarget::kBuffer;
        if (tret != SH::TexRet::kFloat) {
            m.emit(tret == SH::TexRet::kUint ? SH::Op::kU2F : SH::Op::kI2F, SH::rdst(t), SH::rsrc(t));
            m.emit(SH::Op::kMul, SH::rdst(t), SH::rsrc(t), SH::msrc(m.imm_f(1 / 256.0f, 1 / 256.0f, 1 / 256.0f, 1 / 256.0f)));
        }
        m.emit(SH::Op::kAdd, SH::rdst(c), SH::rsrc(c), SH::rsrc(t));
        m.emit(SH::Op::kMul, SH::rdst(c), SH::rsrc(c), SH::msrc(m.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
    }
    if (kind & 2) {
        const uint32_t fc = m.input(SH::Sem::kFragCoord, 0, SH::Interp::kNoPerspective), t = m.temp();
        m.emit(SH::Op::kMul, SH::rdst(t, 3), SH::isrc(fc), SH::msrc(m.imm_f(1 / 64.0f, 1 / 32.0f, 0, 0)));
        m.emit(SH::Op::kFract, SH::rdst(c, 3), SH::rsrc(t));
        m.emit(SH::Op::kMov, SH::rdst(c, 4), SH::isrc(fc, SH::swz(2, 2, 2, 2)));
    }
    if (kind & 4) {
        m.cbuf(0, 2);
        m.emit(SH::Op::kMad, SH::rdst(c), SH::rsrc(c), SH::csrc(0, 0), SH::csrc(0, 1));
    }
    if (kind & 32) { // the point sprite coordinates into red and green
        const uint32_t pc = m.input(SH::Sem::kPointCoord, 0, SH::Interp::kNoPerspective, 3);
        m.emit(SH::Op::kMad, SH::rdst(c, 3), SH::isrc(pc), SH::msrc(m.imm_f(0.75f, 0.75f, 0, 0)), SH::rsrc(c, SH::swz(1, 0, 2, 3)));
    }
    if (extra & 1) {
        const uint32_t ff = m.input(SH::Sem::kFrontFace, 0, SH::Interp::kFlat, 1), t = m.temp();
        m.emit(SH::Op::kSel, SH::rdst(t, 4), SH::isrc(ff, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_f(0, 0, 1, 0)), SH::msrc(m.imm_f(0, 0, 0.5f, 0)));
        m.emit(SH::Op::kMul, SH::rdst(c, 4), SH::rsrc(c), SH::rsrc(t));
    }
    if (extra & 2) { // (id mod 7) / 8
        const uint32_t pid = m.input(SH::Sem::kPrimitiveId, 0, SH::Interp::kFlat, 1), t = m.temp();
        m.emit(SH::Op::kUMod, SH::rdst(t, 1), SH::isrc(pid, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_u(7, 0, 0, 0)));
        m.emit(SH::Op::kU2F, SH::rdst(t, 1), SH::rsrc(t, SH::swz(0, 0, 0, 0)));
        m.emit(SH::Op::kMul, SH::rdst(c, 2), SH::rsrc(t, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_f(0, 0.125f, 0, 0)));
    }
    if (kind & 8) { // discard where red is below a quarter
        const uint32_t k = m.temp();
        m.emit(SH::Op::kSlt, SH::rdst(k, 1), SH::rsrc(c, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_f(0.25f, 0, 0, 0)));
        m.emit(SH::Op::kKill, {}, SH::rsrc(k, SH::swz(0, 0, 0, 0)));
    }
    for (uint32_t i = 0; i < ncolor; ++i) {
        const uint32_t o = m.output(SH::Sem::kColor, static_cast<uint8_t>(i));
        m.emit(SH::Op::kMov, SH::odst(o), SH::rsrc(c, i ? SH::swz(2, 1, 0, 3) : SH::kSwzId));
    }
    return m;
}

template <class T> T pick(std::mt19937& rng, std::initializer_list<T> l) { return l.begin()[rng() % l.size()]; }

// The largest difference of a pixel's channels in unorm8 steps: floats relative to their magnitude (blends may grow
// values), 565 in its own steps
uint32_t pixel_steps(PipeFmt fmt, const uint8_t* got, const uint8_t* want) {
    uint32_t dmax = 0;
    if (fmt == PipeFmt::kR32G32B32A32Float) {
        for (int c = 0; c < 4; ++c) {
            float a, b;
            memcpy(&a, got + c * 4, 4), memcpy(&b, want + c * 4, 4);
            const float e = std::fabs(a - b) / std::fmax(1.0f, std::fmax(std::fabs(a), std::fabs(b)));
            const bool same = a == b || (std::isnan(a) && std::isnan(b));
            dmax = std::max(dmax, same ? 0u : !(e < 1.0f) ? 256u : static_cast<uint32_t>(e * 255.0f) + 1);
        }
    } else if (fmt == PipeFmt::kB5G6R5Unorm) {
        uint16_t a, b;
        memcpy(&a, got, 2), memcpy(&b, want, 2);
        dmax = static_cast<uint32_t>(std::max({std::abs((a >> 11) - (b >> 11)), std::abs(((a >> 5) & 63) - ((b >> 5) & 63)), std::abs((a & 31) - (b & 31))}));
    } else {
        for (int c = 0; c < 4; ++c) dmax = std::max(dmax, static_cast<uint32_t>(std::abs(got[c] - want[c])));
    }
    return dmax;
}

// SVGA_DRAW_SCENE=n: the checks after each draw of SVGA_DRAW_DEBUG and SVGA_DRAW_GRID in that scene only, by the
// scene's measure, without taking the driver's picture over
bool draw_debug(const char* var, uint32_t scene) {
    const char* only = getenv("SVGA_DRAW_SCENE");
    return getenv(var) && (!only || strtoul(only, nullptr, 10) == scene);
}

struct DrawStats {
    uint32_t draws = 0, face_passes = 0, left_out = 0, declined = 0, clears = 0, pixels = 0, differ = 0, zdiffer = 0, exact_scenes = 0, scenes = 0, worst = 0;
    uint32_t strips = 0, strips_declined = 0; // stippled line strips and loops
    uint32_t unstamped = 0; // shaders of the last draw without its stamp
    uint32_t ms_counts = 0, ms_scenes = 0, ms_layered = 0, resolves = 0, shaded = 0; // multisampled scenes: sample counts, sample shading
    uint32_t so_scenes = 0, so_draws = 0, so_appends = 0, so_discards = 0, so_full = 0, query_scenes = 0; // stream output, queries
    uint64_t samples = 0, samples_off = 0; // counted by the reference, the driver's difference
    uint32_t tex_buffers = 0;               // scenes with a buffer texture
    uint32_t gs_draws = 0, gs_declined = 0, gs_adj = 0, gs_layer = 0; // draws with a GL program's GS
    uint32_t clip_edges = 0, poly_whole = 0; // unfilled draws filled: clip edges, quads and polygons as one polygon
    uint32_t cube_faces = 0; // scenes with a cube map without seamless filtering
};

// One scene: targets, a texture, vertices and indices, then a few draws with random state on both sides
// Polygons of a draw as vertex numbers (GL 4.6 section 10.1): triangles of lists, strips and fans (the own vertices
// of adjacency ones), quads and quads of strips in order around them, polygons; a restart ends a run
std::vector<std::vector<uint32_t>> draw_polys(const P::Draw& dr, const std::vector<uint8_t>& ib, uint32_t ib_bytes, bool use_restart,
                                              uint32_t restart) {
    using Q = abi::PipePrim;
    std::vector<std::vector<uint32_t>> out;
    std::vector<uint32_t> run;
    auto flush = [&]() {
        const size_t n = run.size();
        switch (dr.prim) {
        case Q::kTriangles: for (size_t i = 0; i + 3 <= n; i += 3) out.push_back({run[i], run[i + 1], run[i + 2]}); break;
        case Q::kTriangleStrip: for (size_t i = 0; i + 3 <= n; ++i) out.push_back({run[i], run[i + 1], run[i + 2]}); break;
        case Q::kTriangleFan: for (size_t i = 1; i + 2 <= n; ++i) out.push_back({run[0], run[i], run[i + 1]}); break;
        case Q::kTrianglesAdj: for (size_t i = 0; i + 6 <= n; i += 6) out.push_back({run[i], run[i + 2], run[i + 4]}); break;
        case Q::kTriangleStripAdj: for (size_t i = 0; i + 6 <= n; i += 2) out.push_back({run[i], run[i + 2], run[i + 4]}); break;
        case Q::kQuads: for (size_t i = 0; i + 4 <= n; i += 4) out.push_back({run[i], run[i + 1], run[i + 2], run[i + 3]}); break;
        case Q::kQuadStrip: for (size_t i = 0; i + 4 <= n; i += 2) out.push_back({run[i], run[i + 1], run[i + 3], run[i + 2]}); break;
        case Q::kPolygon: if (n >= 3) out.push_back(run); break;
        default: break;
        }
        run.clear();
    };
    for (uint32_t i = 0; i < dr.count; ++i) {
        if (!dr.indexed) {
            run.push_back(dr.first + i);
            continue;
        }
        uint32_t v = 0;
        memcpy(&v, &ib[size_t{dr.first + i} * ib_bytes], ib_bytes);
        if (use_restart && v == restart) flush();
        else run.push_back(v + static_cast<uint32_t>(dr.base_vertex));
    }
    flush();
    return out;
}

// Clip position of vertex v of instance inst as make_vs(kind) computes it; vc: its constants
std::array<float, 4> clip_pos(const std::vector<uint8_t>& vb, uint32_t stride, uint32_t nv, uint32_t v, uint32_t kind, const float* vc,
                              uint32_t inst) {
    float p[4] = {};
    if (v < nv) memcpy(p, &vb[size_t{v} * stride], 16);
    if (kind & 16) p[0] += static_cast<float>(inst) * p[3] * 0.13f, p[1] -= static_cast<float>(inst) * p[3] * 0.07f;
    std::array<float, 4> o = {p[0], p[1], p[2], p[3]};
    if (kind & 1)
        for (int r = 0; r < 4; ++r) o[r] = p[0] * vc[4 * r] + p[1] * vc[4 * r + 1] + p[2] * vc[4 * r + 2] + p[3] * vc[4 * r + 3];
    return o;
}

void draw_scene(fb::FbDev* b, std::mt19937& rng, DrawStats& ds) {
    S::SvgaDev& d = S::dev(b);
    Scene sc{b, d, {}, {}};
    const uint32_t W = 8 + rng() % 90, H = 8 + rng() % 70, ncolor = 1 + (rng() % 4 == 0);
    // Multisampled scenes take their choices from a side generator: targets and depth cleared, then resolved
    std::mt19937 mss(ds.scenes * 7919u + 11u);
    uint32_t ns = 1;
    if (ds.ms_counts > 1)
        do ns = 2u << mss() % 3; while (!(ds.ms_counts & ns));
    ds.ms_scenes += ns > 1;
    const uint32_t mslay = ns > 1 && mss() % 4 == 0 ? 1 + mss() % 2 : 0; // targets: a later layer of a 2D array
    ds.ms_layered += mslay > 0;
    struct Target { PipeFmt fmt; Buf* buf; P::Texture tex; uint32_t bpp; };
    std::vector<Target> tg(ncolor);
    P::State st, rs; // the driver's and the reference's
    st.ncolor = rs.ncolor = ncolor;
    for (uint32_t i = 0; i < ncolor; ++i) {
        Target& t = tg[i];
        t.fmt = pick(rng, {PipeFmt::kB8G8R8A8Unorm, PipeFmt::kR8G8B8A8Unorm, PipeFmt::kR32G32B32A32Float, PipeFmt::kB5G6R5Unorm});
        t.bpp = P::fmt_info(t.fmt).bytes;
        t.tex.fmt = t.fmt, t.tex.width = W, t.tex.height = H, t.tex.driver_layout = true, t.tex.samples = ns;
        if (mslay) t.tex.target = abi::PipeTexTarget::k2DArray, t.tex.depth = mslay + 1;
        const uint64_t bytes = b->pipe_tex_size(b, t.tex);
        check(bytes >= uint64_t{W} * H * t.bpp * ns, "target size %llu", static_cast<unsigned long long>(bytes));
        t.buf = &sc.take(bytes);
        t.tex.mem = {t.buf->bo->off, bytes};
        std::vector<uint8_t> init(size_t{W} * H * t.bpp);
        if (t.fmt == PipeFmt::kR32G32B32A32Float)
            for (size_t k = 0; k < init.size(); k += 4) { const float f = frand(rng, 0, 1); memcpy(&init[k], &f, 4); }
        else for (uint8_t& v : init) v = static_cast<uint8_t>(rng());
        if (ns == 1) check(b->pipe_tex_write(b, t.tex, 0, 0, 0, 0, W, H, init.data()), "target written");
        memcpy(&sc.arena[t.buf->ref], init.data(), init.size());
        P::Surface& s = st.color[i];
        s.mem = t.tex.mem, s.width = W, s.height = H, s.fmt = t.fmt, s.tex_width = W, s.tex_height = H, s.samples = ns;
        s.target = t.tex.target, s.depth = t.tex.depth, s.layer = mslay;
        P::Surface& r = rs.color[i];
        r.mem = {t.buf->ref, size_t{W} * H * t.bpp * ns}, r.width = W, r.height = H, r.pitch = W * t.bpp, r.fmt = t.fmt;
        r.samples = ns, r.sample_stride = size_t{W} * H * t.bpp;
    }
    // Depth and stencil
    Buf* zb = nullptr;
    PipeFmt zf = PipeFmt::kNone;
    if (rng() % 3) {
        zf = pick(rng, {PipeFmt::kZ24UnormS8Uint, PipeFmt::kZ32Float, PipeFmt::kZ16Unorm, PipeFmt::kZ32Float});
        const uint32_t zbpp = P::fmt_info(zf).bytes;
        const uint64_t bytes = b->pipe_zs_size(b, zf, W, H, ns);
        check(bytes >= uint64_t{W} * H * zbpp * ns, "depth size %llu", static_cast<unsigned long long>(bytes));
        zb = &sc.take(std::max(bytes, uint64_t{W} * H * zbpp * ns));
        std::vector<uint8_t> init(size_t{W} * H * zbpp);
        for (size_t k = 0; k < init.size(); k += zbpp) {
            const float z = frand(rng, 0.2f, 1.0f);
            if (zf == PipeFmt::kZ32Float) memcpy(&init[k], &z, 4);
            else if (zf == PipeFmt::kZ16Unorm) { const uint16_t v = static_cast<uint16_t>(z * 65535.0f); memcpy(&init[k], &v, 2); }
            else { const uint32_t v = static_cast<uint32_t>(z * 16777215.0f) | (rng() & 255u) << 24; memcpy(&init[k], &v, 4); }
        }
        if (ns == 1) sc.put(*zb, 0, init.data(), static_cast<uint32_t>(init.size()));
        st.zs.mem = {zb->bo->off, bytes}, st.zs.width = W, st.zs.height = H, st.zs.fmt = zf, st.zs.driver_zs = true;
        rs.zs.mem = {zb->ref, init.size() * ns}, rs.zs.width = W, rs.zs.height = H, rs.zs.fmt = zf, rs.zs.pitch = W * zbpp;
        st.zs.samples = rs.zs.samples = ns, rs.zs.sample_stride = init.size();
    }
    if (ns > 1) { // every sample of the targets the same on both
        P::Clear c;
        c.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
        for (int q = 0; q < 4; ++q) c.color[q] = frand(mss, 0, 1), c.color_bits[q] = __builtin_bit_cast(uint32_t, c.color[q]);
        c.depth = frand(mss, 0.2f, 1), c.stencil = static_cast<uint8_t>(mss());
        check(b->pipe_clear(b, st, c), "multisampled targets cleared");
        check(gpu::sw::sw_pipe_clear(sc.arena.data(), sc.arena.size(), rs, c), "reference clear");
    }
    // A texture with mipmaps in the device layout, the reference's in the linear one
    P::Texture tx;
    tx.fmt = pick(rng, {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kR32Float});
    tx.width = 1 + rng() % 40, tx.height = 1 + rng() % 40;
    tx.levels = 1 + rng() % (32 - static_cast<uint32_t>(__builtin_clz(std::max(tx.width, tx.height))));
    tx.driver_layout = true;
    const uint64_t tbytes = b->pipe_tex_size(b, tx);
    Buf& tb = sc.take(tbytes);
    tx.mem = {tb.bo->off, tbytes};
    P::Texture rt = tx;
    rt.driver_layout = false;
    const uint64_t rbytes = P::linear_size(tx.fmt, tx.target, tx.width, tx.height, 1, tx.levels);
    Buf& rtb = sc.take(rbytes); // only the arena part is used
    rt.mem = {rtb.ref, rbytes};
    for (uint32_t l = 0; l < tx.levels; ++l) {
        const uint32_t lw = std::max(tx.width >> l, 1u), lh = std::max(tx.height >> l, 1u);
        std::vector<uint8_t> px(size_t{lw} * lh * P::fmt_info(tx.fmt).bytes);
        if (tx.fmt == PipeFmt::kR32Float)
            for (size_t k = 0; k < px.size(); k += 4) { const float f = frand(rng, 0, 1); memcpy(&px[k], &f, 4); }
        else for (uint8_t& v : px) v = static_cast<uint8_t>(rng());
        check(b->pipe_tex_write(b, tx, l, 0, 0, 0, lw, lh, px.data()), "texture level %u written", l);
        memcpy(&sc.arena[rtb.ref + P::linear_offset(rt, l, 0)], px.data(), px.size());
        if (rng() % 4 == 0) { // read back through the hook
            std::vector<uint8_t> back(px.size());
            check(b->pipe_tex_read(b, tx, l, 0, 0, 0, lw, lh, back.data()) && back == px, "texture level %u read back", l);
        }
    }
    // Unit 1: a 2D array, cube, 3D or shadow 2D texture
    const uint32_t u1 = rng() % 5, top = rng() % 7;
    P::Texture t2, r2;
    if (u1 < 4) {
        using T = abi::PipeTexTarget;
        t2.fmt = u1 == 3 ? pick(rng, {PipeFmt::kZ32Float, PipeFmt::kZ24UnormS8Uint, PipeFmt::kZ16Unorm})
                         : pick(rng, {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kR32Float});
        t2.target = u1 == 0 ? T::k2DArray : u1 == 1 ? T::kCube : u1 == 2 ? T::k3D : T::k2D;
        t2.width = 1 + rng() % 20, t2.height = u1 == 1 ? t2.width : 1 + rng() % 20;
        t2.depth = u1 == 0 ? 1 + rng() % 4 : u1 == 1 ? 6 : u1 == 2 ? 1 + rng() % 12 : 1;
        const uint32_t big = std::max({t2.width, t2.height, u1 == 2 ? t2.depth : 1u});
        t2.levels = 1 + rng() % (32 - static_cast<uint32_t>(__builtin_clz(big)));
        t2.driver_layout = true;
        const uint64_t b2 = b->pipe_tex_size(b, t2);
        check(b2 != 0, "unit 1 texture size");
        Buf& tb2 = sc.take(b2);
        t2.mem = {tb2.bo->off, b2};
        r2 = t2, r2.driver_layout = false;
        const uint64_t rb2 = P::linear_size(t2.fmt, t2.target, t2.width, t2.height, t2.depth, t2.levels);
        Buf& rtb2 = sc.take(rb2);
        r2.mem = {rtb2.ref, rb2};
        const uint32_t bpp2 = P::fmt_info(t2.fmt).bytes;
        for (uint32_t l = 0; l < t2.levels; ++l) {
            const uint32_t lw = std::max(t2.width >> l, 1u), lh = std::max(t2.height >> l, 1u);
            const uint32_t nz = u1 == 2 ? std::max(t2.depth >> l, 1u) : t2.depth;
            for (uint32_t z = 0; z < nz; ++z) {
                std::vector<uint8_t> px(size_t{lw} * lh * bpp2);
                for (size_t k = 0; k < px.size(); k += bpp2) {
                    const float f = frand(rng, 0, 1);
                    if (t2.fmt == PipeFmt::kZ32Float || t2.fmt == PipeFmt::kR32Float) memcpy(&px[k], &f, 4);
                    else if (t2.fmt == PipeFmt::kZ16Unorm) { const uint16_t v = static_cast<uint16_t>(f * 65535); memcpy(&px[k], &v, 2); }
                    else for (uint32_t q = 0; q < bpp2; ++q) px[k + q] = static_cast<uint8_t>(rng());
                }
                check(b->pipe_tex_write(b, t2, l, z, 0, 0, lw, lh, px.data()), "unit 1 level %u layer %u written", l, z);
                memcpy(&sc.arena[rtb2.ref + P::linear_offset(r2, l, z)], px.data(), px.size());
            }
        }
    }
    // Vertices: position, colour (float or unorm bytes), texture coordinates; a second buffer of per-instance colours
    const uint32_t nv = 3 + rng() % 40, stride = 48 + 4 * (rng() % 4);
    std::vector<uint8_t> vb(size_t{nv} * stride);
    const bool bytes_color = rng() % 2;
    const bool grid = rng() % 5 == 0; // vertices on pixel centres of a viewport over the target: ties of the line rules
    for (uint32_t v = 0; v < nv; ++v) {
        float p[4] = {frand(rng, -1.3f, 1.3f), frand(rng, -1.3f, 1.3f), frand(rng, -1.2f, 1.2f), frand(rng, 0.6f, 1.6f)};
        if (grid) { // on a centre, a sub-pixel either side of it, or on a pixel border
            static constexpr float kAt[4] = {0.5f, 0.5f + 1.0f / 256, 0.5f - 1.0f / 256, 0.0f};
            p[0] = 2.0f * (static_cast<float>(rng() % W) + kAt[rng() % 4]) / static_cast<float>(W) - 1.0f;
            p[1] = 2.0f * (static_cast<float>(rng() % H) + kAt[rng() % 4]) / static_cast<float>(H) - 1.0f, p[3] = 1.0f;
        }
        for (int k = 0; k < 3; ++k) p[k] *= p[3];
        const float c[4] = {frand(rng, 0, 1), frand(rng, 0, 1), frand(rng, 0, 1), frand(rng, 0, 1)};
        const float t[2] = {frand(rng, -0.5f, 1.5f), frand(rng, -0.5f, 1.5f)};
        uint8_t* o = &vb[size_t{v} * stride];
        memcpy(o, p, 16), memcpy(o + 32, t, 8);
        if (bytes_color) for (int k = 0; k < 4; ++k) o[16 + k] = static_cast<uint8_t>(c[k] * 255.0f);
        else memcpy(o + 16, c, 16);
    }
    const uint32_t vb_off = (rng() % 4) * 16;
    Buf& vbuf = sc.take(vb.size() + vb_off);
    sc.put(vbuf, vb_off, vb.data(), static_cast<uint32_t>(vb.size()));
    // Indices
    const uint32_t ni = 3 + rng() % 60, ib_bytes = 1u << (rng() % 3);
    std::vector<uint8_t> ib(size_t{ni} * ib_bytes + 8);
    const uint32_t restart = ib_bytes == 1 ? 0xffu : ib_bytes == 2 ? 0xffffu : 0xffffffffu;
    const bool use_restart = rng() % 3 == 0;
    for (uint32_t i = 0; i < ni; ++i) {
        uint32_t v = rng() % nv;
        if (use_restart && rng() % 9 == 0) v = restart;
        memcpy(&ib[size_t{i} * ib_bytes], &v, ib_bytes);
    }
    Buf& ibuf = sc.take(ib.size());
    sc.put(ibuf, 0, ib.data(), static_cast<uint32_t>(ib.size()));
    // Edge flags of up to four bytes per vertex, mostly boundary edges
    std::vector<uint8_t> ef(size_t{nv} * 4);
    for (uint8_t& e : ef) e = rng() % 3 ? static_cast<uint8_t>(1 + rng() % 255) : 0;
    Buf& ebuf = sc.take(ef.size());
    sc.put(ebuf, 0, ef.data(), static_cast<uint32_t>(ef.size()));
    // Constants: a matrix and a colour scale for the VS, scale and bias for the FS; a BO at a random offset
    float vconst[20], fconst[8];
    for (int k = 0; k < 16; ++k) vconst[k] = (k % 5 == 0 ? 1.0f : 0.0f) + frand(rng, -0.3f, 0.3f);
    for (int k = 16; k < 20; ++k) vconst[k] = frand(rng, 0.3f, 1.2f);
    if (rng() % 4 == 0) // w of the matrix through 0 inside the scene
        for (int k = 12; k < 16; ++k) vconst[k] = k == 15 ? 0.5f : frand(rng, -0.9f, 0.9f);
    else if (rng() % 4 == 0) // z of the matrix constant: no depth slope, the polygon offset units alone
        for (int k = 8; k < 12; ++k) vconst[k] = k == 11 ? frand(rng, -0.8f, 0.8f) : 0.0f;
    for (int k = 0; k < 8; ++k) fconst[k] = frand(rng, k < 4 ? 0.5f : -0.2f, k < 4 ? 1.2f : 0.3f);
    const uint32_t cb_off = (rng() % 2) * 256 + (rng() % 2) * 16;
    Buf& cbuf = sc.take(512 + 128);
    sc.put(cbuf, cb_off, vconst, sizeof(vconst));
    sc.put(cbuf, 512, fconst, sizeof(fconst));

    // Shaders
    const uint32_t vk = rng() % 32, fk = rng() % 128, fx = rng() % 4;
    // A buffer texture on unit 2 (GL 3.1) in a quarter of the scenes, at an element offset, from a side generator
    std::mt19937 bs(ds.scenes * 7717u + 9u);
    static constexpr PipeFmt kTexBufFmts[] = {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kR32Float, PipeFmt::kR32G32B32A32Float,
                                              PipeFmt::kR16G16B16A16Float, PipeFmt::kR8Unorm, PipeFmt::kR32G32Float,
                                              PipeFmt::kR8G8B8A8Uint, PipeFmt::kR32Uint, PipeFmt::kR16G16Sint,
                                              PipeFmt::kR32G32B32A32Sint, PipeFmt::kR16G16B16A16Unorm, PipeFmt::kR8G8B8A8Snorm};
    const PipeFmt tbf = kTexBufFmts[bs() % std::size(kTexBufFmts)];
    const uint32_t tbn = bs() % 4 == 0 ? 1 + bs() % 300 : 0;
    const SH::TexRet tret = P::fmt_info(tbf).kind == P::kUint ? SH::TexRet::kUint
                          : P::fmt_info(tbf).kind == P::kSint ? SH::TexRet::kInt : SH::TexRet::kFloat;
    if (tbn) {
        check(b->pipe_fmt_caps(b, tbf) & abi::kFmtCapTexBuffer, "texel buffer format %u", static_cast<uint32_t>(tbf));
        const uint32_t es = P::fmt_info(tbf).bytes, at = es * (bs() % 64);
        Buf& tbb = sc.take(at + uint64_t{tbn} * es);
        std::vector<uint8_t> px(at + size_t{tbn} * es);
        for (uint8_t& v : px) v = static_cast<uint8_t>(bs());
        if (P::fmt_info(tbf).kind == P::kFloat)
            for (size_t k = at; k + 4 <= px.size(); k += 4) { const float f = frand(bs, 0, 1); memcpy(&px[k], &f, 4); }
        if (tbf == PipeFmt::kR16G16B16A16Float)
            for (size_t k = at; k + 2 <= px.size(); k += 2) px[k + 1] = static_cast<uint8_t>(0x30 + bs() % 12); // 2^-3 .. 1
        sc.put(tbb, 0, px.data(), static_cast<uint32_t>(px.size()));
        P::Texture bt;
        bt.fmt = tbf, bt.target = abi::PipeTexTarget::kBuffer, bt.width = tbn, bt.height = bt.depth = bt.levels = 1;
        P::TexBinding sb, rb;
        sb.tex = rb.tex = bt;
        sb.tex.mem = {tbb.bo->off + at, uint64_t{tbn} * es}, rb.tex.mem = {tbb.ref + at, uint64_t{tbn} * es};
        st.tex[P::kStageFs][2] = sb, rs.tex[P::kStageFs][2] = rb;
        ++ds.tex_buffers;
    }
    // Unit 1 by other ops, a cube map there without seamless filtering in half the scenes (side generator)
    std::mt19937 cf(ds.scenes * 3571u + 1u);
    const uint32_t op1 = cf() % 4;
    const bool cube_faces = u1 == 1 && cf() % 2;
    ds.cube_faces += cube_faces;
    SH::Module vs = make_vs(vk), fs = make_fs(fk, ncolor, top, u1, fx, tbn, tret, op1);
    const char* err = nullptr;
    check(SH::validate(vs, &err) && SH::validate(fs, &err), "scene shaders: %s", err ? err : "");
    P::Shader* pvs = b->pipe_shader_create(b, vs);
    P::Shader* pfs = b->pipe_shader_create(b, fs);
    check(pvs && pfs, "shaders compiled (vs %u, fs %u)", vk, fk);
    if (!pvs || !pfs) return sc.release();
    st.vs = pvs, st.fs = pfs, st.vs_ir = rs.vs_ir = &vs, st.fs_ir = rs.fs_ir = &fs;
    auto cb_of = [&](P::State& s, bool ref, uint32_t stage, uint64_t off, uint32_t n, const void* cpu) {
        P::CBuf& c = s.cb[stage][0];
        if (cpu && rng() % 2 == 0) c.cpu = static_cast<const uint8_t*>(cpu), c.bytes = n;
        else c.mem = {(ref ? cbuf.ref : cbuf.bo->off) + off, n}, c.bytes = n;
    };
    const bool inline_cb = rng() % 2;
    cb_of(st, false, 0, cb_off, sizeof(vconst), inline_cb ? vconst : nullptr), cb_of(rs, true, 0, cb_off, sizeof(vconst), nullptr);
    cb_of(st, false, P::kStageFs, 512, sizeof(fconst), nullptr), cb_of(rs, true, P::kStageFs, 512, sizeof(fconst), nullptr);
    // Texture binding
    P::Sampler sm;
    sm.min = rng() % 2 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
    sm.mag = rng() % 2 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
    sm.mip = static_cast<abi::PipeMipFilter>(rng() % 3);
    for (auto& w : sm.wrap) w = static_cast<abi::PipeWrap>(rng() % 2 ? 0 : 1 + rng() % 3);
    if (rng() % 3 == 0) for (float& c : sm.border) c = frand(rng, 0, 1);
    if (rng() % 4 == 0) for (uint8_t& w : tx.swizzle) w = static_cast<uint8_t>(rng() % 6);
    rt.swizzle[0] = tx.swizzle[0], rt.swizzle[1] = tx.swizzle[1], rt.swizzle[2] = tx.swizzle[2], rt.swizzle[3] = tx.swizzle[3];
    st.tex[P::kStageFs][0] = {tx, sm}, rs.tex[P::kStageFs][0] = {rt, sm};
    if (u1 < 4) {
        P::Sampler s2;
        s2.min = rng() % 2 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
        s2.mag = rng() % 2 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
        s2.mip = static_cast<abi::PipeMipFilter>(rng() % 3);
        for (auto& w : s2.wrap) w = static_cast<abi::PipeWrap>(rng() % 3);
        if (u1 == 3) s2.compare = rng() % 8;
        s2.cube_faces = cube_faces;
        if (rng() % 4 == 0) for (uint8_t& w : t2.swizzle) w = static_cast<uint8_t>(rng() % 6);
        memcpy(r2.swizzle, t2.swizzle, 4);
        st.tex[P::kStageFs][1] = {t2, s2}, rs.tex[P::kStageFs][1] = {r2, s2};
    }
    // Vertex input
    for (P::State* s : {&st, &rs}) {
        const bool ref = s == &rs;
        s->vb[0].mem = {(ref ? vbuf.ref : vbuf.bo->off) + vb_off, vb.size()}, s->vb[0].stride = stride;
        s->nattrib = 3;
        s->attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0};
        s->attrib[1] = {1, 0, bytes_color ? PipeFmt::kR8G8B8A8Unorm : PipeFmt::kR32G32B32A32Float, 16};
        s->attrib[2] = {2, 0, PipeFmt::kR32G32Float, 32};
        s->ib.mem = {ref ? ibuf.ref : ibuf.bo->off, ib.size()}, s->ib.index_bytes = ib_bytes;
    }
    if (rng() % 4 == 0) // an unbound attribute: its current value
        for (P::State* s : {&st, &rs}) {
            s->nattrib = 2;
            for (int k = 0; k < 4; ++k) s->attrib_value[2][k] = __builtin_bit_cast(uint32_t, k == 0 ? 0.25f : 0.75f);
        }

    // Stream output of the VS (GL's transform feedback, interleaved into one buffer or one output per buffer) and
    // queries of samples and primitives over the scene, from a side generator
    std::mt19937 xs(ds.scenes * 6007u + 5u);
    const bool xfb = xs() % 3 == 0, queries = xs() % 3 == 0;
    std::vector<P::StreamDecl> sodecl;
    struct SoBuf { Buf* buf; uint32_t off, size, stride; };
    std::vector<SoBuf> sob;
    uint32_t so_verts = 0; // the reference's vertices so far, where an append goes on
    bool so_last = false;  // the last draw recorded
    if (xfb) {
        struct Out { SH::Sem sem; uint8_t index, mask; };
        std::vector<Out> outs = {{SH::Sem::kPosition, 0, 15}, {SH::Sem::kGeneric, 0, 15}, {SH::Sem::kGeneric, 3, 15}};
        if (vk & 2) outs.push_back({SH::Sem::kClipDist, 0, 1});
        if (vk & 8) outs.push_back({SH::Sem::kCullDist, 0, 1});
        if (vk & 4) outs.push_back({SH::Sem::kPointSize, 0, 1});
        const bool separate = xs() % 2;
        const uint32_t n = separate ? 1 + xs() % 4 : 1 + xs() % 6;
        uint32_t at[4] = {};
        for (uint32_t i = 0; i < n; ++i) {
            const Out& o = outs[xs() % outs.size()];
            P::StreamDecl c{};
            c.sem = o.sem, c.index = o.index, c.buffer = static_cast<uint8_t>(separate ? i : 0);
            c.first = static_cast<uint8_t>(o.mask == 15 ? xs() % 4 : 0);
            c.count = static_cast<uint8_t>(o.mask == 15 ? 1 + xs() % (4 - c.first) : 1);
            c.offset = static_cast<uint16_t>(at[c.buffer]), at[c.buffer] += 4u * c.count;
            sodecl.push_back(c);
        }
        for (uint32_t k = 0; k < (separate ? n : 1); ++k) {
            SoBuf x;
            x.stride = at[k] + 4 * (xs() % 3);
            x.size = static_cast<uint32_t>(xs() % (3 * ni + 4)) * x.stride + 4 * (1 + xs() % 4); // GL binds no empty range
            x.off = 4 * (xs() % 8);
            x.buf = &sc.take(x.off + x.size + 64);
            std::vector<uint8_t> init(x.off + x.size + 64);
            for (uint8_t& v : init) v = static_cast<uint8_t>(xs());
            sc.put(*x.buf, 0, init.data(), static_cast<uint32_t>(init.size()));
            sob.push_back(x);
        }
        ++ds.so_scenes;
    }
    // Queries of the scene: samples, primitives generated and written; clears between the draws count for none
    P::Query* qs[3] = {};
    uint64_t want_q[3] = {};
    static constexpr abi::PipeQueryType kQt[3] = {abi::PipeQueryType::kSamplesPassed, abi::PipeQueryType::kPrimsGenerated,
                                                  abi::PipeQueryType::kPrimsWritten};
    for (uint32_t q = 0; q < 3 && queries; ++q) {
        qs[q] = b->pipe_query_create ? b->pipe_query_create(b, kQt[q], 0) : nullptr;
        check(qs[q] && b->pipe_query_begin(b, qs[q]), "query %u begun", q);
    }
    ds.query_scenes += queries;

    std::deque<SH::Module> gs_mods; // the draws' GS
    std::vector<P::Shader*> gs_sh;
    const bool want_append = xfb && !ds.so_appends; // until the pass has one with primitives, which short passes miss
    const uint32_t draws = std::max(1 + static_cast<uint32_t>(rng() % 4), want_append ? 3u : 1u);
    bool offset_slope = false; // polygon offset factor of unfilled triangles (the GS's m, see below)
    double offset_r = 0;       // float depth: units of unfilled triangles times a step of r (the GS's r, see below)
    double offset_m = 0;       // the largest polygon offset factor of unfilled triangles
    // Depth pixels of the driver apart from the reference, the first of them in *first
    auto zdiffer = [&](uint32_t* first) {
        const uint32_t zbpp = P::fmt_info(zf).bytes;
        // Depth of the reference as a double (float, or unorm steps) and its steepest step to a neighbour: a vertex a
        // sub-pixel elsewhere (the driver's GS goes through D3D's clip space and back) moves it by a part of that
        auto zref = [&](uint32_t q) {
            uint32_t v = 0;
            memcpy(&v, &sc.arena[zb->ref + q * zbpp], zbpp);
            return zf == PipeFmt::kZ32Float ? static_cast<double>(__builtin_bit_cast(float, v))
                                            : static_cast<double>(zf == PipeFmt::kZ24UnormS8Uint ? v & 0xffffff : v);
        };
        // the steeper step along the axis of the flatter neighbours: along a thin line, not across to the background.
        // The GS's m of clipped triangles is the plane's, the reference's that of the snapped clipped polygon: any step
        auto slope = [&](uint32_t q) {
            const uint32_t x = q % W, y = q / W;
            double mx = 0, my = 0;
            if (x > 0) mx = std::max(mx, std::fabs(zref(q) - zref(q - 1)));
            if (x + 1 < W) mx = std::max(mx, std::fabs(zref(q) - zref(q + 1)));
            if (y > 0) my = std::max(my, std::fabs(zref(q) - zref(q - W)));
            if (y + 1 < H) my = std::max(my, std::fabs(zref(q) - zref(q + W)));
            // the GS's m of triangles the view volume cuts is that of the snapped triangle, not of the snapped clipped
            // polygon: a few percent of the slope times the factor
            return offset_slope ? std::max(mx, my) * (1 + offset_m * 4) : std::min(mx, my);
        };
        uint32_t differ = 0;
        for (uint32_t p = 0; p < W * H; ++p) {
            uint32_t a = 0, b2 = 0;
            memcpy(&a, zb->bo->cpu + p * zbpp, zbpp), memcpy(&b2, &sc.arena[zb->ref + p * zbpp], zbpp);
            if (a == b2) continue;
            if (zf == PipeFmt::kZ32Float) {
                float fa, fb;
                memcpy(&fa, &a, 4), memcpy(&fb, &b2, 4);
                // the GS's r of float depth comes from the vertices, the reference's from the clipped polygon
                differ += std::fabs(fa - fb) > 4e-6 + slope(p) / 64 + offset_r;
            } else if (zf == PipeFmt::kZ24UnormS8Uint) { // z through another equivalent order of operations: a few steps
                differ += (a >> 24) != (b2 >> 24) || std::abs(static_cast<int>(a & 0xffffff) - static_cast<int>(b2 & 0xffffff)) > 8 + slope(p) / 64;
            } else differ += std::abs(static_cast<int>(a) - static_cast<int>(b2)) > 1 + slope(p) / 64;
            if (first && differ && *first == ~0u) *first = p;
        }
        return differ;
    };
    for (uint32_t k = 0; k < draws; ++k) {
        // State of this draw
        P::State& s = st;
        s.vp = {frand(rng, -4, 8), frand(rng, -4, 8), frand(rng, W * 0.5f, W * 1.2f), frand(rng, H * 0.5f, H * 1.2f), 0, 1};
        if (grid) s.vp.x = s.vp.y = 0, s.vp.w = static_cast<float>(W), s.vp.h = static_cast<float>(H);
        if (rng() % 2) s.vp.y += s.vp.h, s.vp.h = -s.vp.h;
        if (rng() % 3 == 0) s.vp.znear = frand(rng, 0, 0.4f), s.vp.zfar = frand(rng, 0.6f, 1);
        s.scissor_en = rng() % 3 == 0;
        s.scissor = {static_cast<uint32_t>(rng() % W), static_cast<uint32_t>(rng() % H), static_cast<uint32_t>(1 + rng() % W), static_cast<uint32_t>(1 + rng() % H)};
        s.rs = P::Raster{};
        s.rs.flags = (rng() % 2 ? abi::kPipeRsFrontCcw : 0u) | (rng() % 2 ? abi::kPipeRsFlatFirst : 0u) |
                     (rng() % 2 ? abi::kPipeRsClipHalfZ : 0u) | (rng() % 4 == 0 ? abi::kPipeRsDepthClamp : 0u);
        s.rs.cull = static_cast<abi::PipeCull>(rng() % 7 / 2); // both faces now and then
        auto unfilled = [&]() { return rng() % 3 ? abi::PipePolyMode::kLine : abi::PipePolyMode::kPoint; };
        if (rng() % 5 == 0) s.rs.poly_front = s.rs.poly_back = unfilled();
        else if (rng() % 5 == 0) (rng() % 2 ? s.rs.poly_front : s.rs.poly_back) = unfilled();
        if (rng() % 2 && s.rs.poly_front != s.rs.poly_back && rng() % 2) // line on one face, points on the other
            (s.rs.poly_front == abi::PipePolyMode::kFill ? s.rs.poly_front : s.rs.poly_back) = unfilled();
        const uint32_t estride = rng() % 3 == 0 ? pick(rng, {0u, 1u, 4u}) : ~0u;
        s.edge = {}, rs.edge = {};
        if (estride != ~0u) {
            s.edge.on = rs.edge.on = true, s.edge.stride = rs.edge.stride = estride;
            s.edge.mem = {ebuf.bo->off, ef.size()}, rs.edge.mem = {ebuf.ref, ef.size()};
        }
        const bool unfill = s.rs.poly_front != abi::PipePolyMode::kFill || s.rs.poly_back != abi::PipePolyMode::kFill;
        if (rng() % (unfill ? 2 : 4) == 0) { // polygon offset: integer units, D3D's depth bias has no others
            s.rs.flags |= (rng() % 2 ? abi::kPipeRsOffsetFill : 0u) | (rng() % 2 ? abi::kPipeRsOffsetLine : 0u) |
                          (rng() % 2 ? abi::kPipeRsOffsetPoint : 0u);
            s.rs.offset_factor = rng() % 3 ? frand(rng, -2.0f, 4.0f) : 0.0f;
            s.rs.offset_units = static_cast<float>(static_cast<int>(rng() % 13) - 4);
            offset_slope |= unfill && s.rs.offset_factor != 0.0f;
            if (unfill) offset_r = std::max(offset_r, std::fabs(static_cast<double>(s.rs.offset_units)) * 0x1p-23);
            if (unfill) offset_m = std::max(offset_m, std::fabs(static_cast<double>(s.rs.offset_factor)));
            if (rng() % 2) s.rs.offset_units *= 256.0f;
            s.rs.offset_clamp = rng() % 2 ? 0.0f : frand(rng, -0.01f, 0.01f);
        }
        if (vk & 2) s.rs.clip_mask = rng() % 2;
        // Wide and sprite points, wide and stippled lines, polygon stipple
        if (rng() % 2) s.rs.point_size = frand(rng, 0.5f, 12.0f);
        if (rng() % 2) s.rs.flags |= abi::kPipeRsProgPointSize;
        if (rng() % 2) s.rs.flags |= abi::kPipeRsPointSpriteLowerLeft;
        // sprite rules where the FS reads kPointCoord (undefined without them), else GL 2.1 points on the pixel grid
        if (rng() % 2 || (fk & 32)) s.rs.flags |= abi::kPipeRsPointSprite;
        if (rng() % 2) s.rs.flags |= abi::kPipeRsWindowLowerLeft;
        if (rng() % 2) s.rs.line_width = frand(rng, 0.5f, 9.0f);
        if (rng() % 4 == 0) s.rs.flags |= abi::kPipeRsLineSmooth;
        if (rng() % 4 == 0) s.rs.flags |= abi::kPipeRsPointSmooth;
        if (rng() % 3 == 0) {
            s.rs.flags |= abi::kPipeRsLineStipple;
            s.rs.line_factor = static_cast<uint16_t>(1 + rng() % 3), s.rs.line_pattern = static_cast<uint16_t>(rng());
        }
        if (rng() % 4 == 0) {
            s.rs.flags |= abi::kPipeRsPolyStipple | (rng() % 2 ? abi::kPipeRsFragCoordLowerLeft : 0u);
            for (uint32_t& w : s.rs.poly_stipple) w = static_cast<uint32_t>(rng());
        }
        s.ds = P::DepthStencil{};
        if (zb) {
            s.ds.depth_test = rng() % 3 != 0, s.ds.depth_write = rng() % 2, s.ds.depth_func = static_cast<abi::PipeCompare>(rng() % 8);
            // Smooth lines of a draw overlap at shared vertices and crossings by a pixel's fringe, at depths that differ in
            // the last bits in both pipelines: the depth they write would decide the overlap by those bits
            if (s.rs.flags & abi::kPipeRsLineSmooth) s.ds.depth_write = false;
            const uint32_t offs = abi::kPipeRsOffsetFill | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint;
            if ((s.rs.flags & offs) && rng() % 2) // the offset depth itself
                s.ds.depth_test = s.ds.depth_write = true, s.ds.depth_func = abi::PipeCompare::kAlways;
            if (zf == PipeFmt::kZ24UnormS8Uint && rng() % 2) {
                s.ds.stencil = true;
                P::Stencil f;
                f.func = static_cast<abi::PipeCompare>(rng() % 8), f.ref = static_cast<uint8_t>(rng());
                f.mask = static_cast<uint8_t>(rng() % 2 ? 0xff : rng()), f.writemask = static_cast<uint8_t>(rng() % 2 ? 0xff : rng());
                f.fail = static_cast<abi::PipeStencilOp>(rng() % 8), f.zfail = static_cast<abi::PipeStencilOp>(rng() % 8);
                f.zpass = static_cast<abi::PipeStencilOp>(rng() % 8);
                s.ds.front = s.ds.back = f;
                s.ds.back.func = static_cast<abi::PipeCompare>(rng() % 8), s.ds.back.zpass = static_cast<abi::PipeStencilOp>(rng() % 8);
                if (rng() % 2) { // per face reference and masks: the driver's two passes
                    s.ds.back.ref = static_cast<uint8_t>(rng());
                    if (rng() % 2) s.ds.back.mask = static_cast<uint8_t>(rng());
                    if (rng() % 2) s.ds.back.writemask = static_cast<uint8_t>(rng());
                }
            }
        }
        for (uint32_t i = 0; i < 8; ++i) s.blend[i] = P::Blend{};
        for (uint32_t i = 0; i < ncolor; ++i) {
            P::Blend& bl = s.blend[i];
            bl.color_mask = static_cast<uint8_t>(rng() % 3 ? 15 : rng() % 16);
            if (rng() % 2) {
                bl.enable = true;
                bl.src_rgb = static_cast<abi::PipeBlendFactor>(rng() % 15), bl.dst_rgb = static_cast<abi::PipeBlendFactor>(rng() % 14);
                bl.src_a = static_cast<abi::PipeBlendFactor>(rng() % 15), bl.dst_a = static_cast<abi::PipeBlendFactor>(rng() % 14);
                bl.eq_rgb = static_cast<abi::PipeBlendEq>(rng() % 5), bl.eq_a = static_cast<abi::PipeBlendEq>(rng() % 5);
            }
        }
        for (float& c : s.blend_color) c = frand(rng, 0, 1);
        if (P::fmt_info(tg[0].fmt).kind == P::kUnorm && rng() % 6 == 0 && ncolor == 1) // logic ops on unorm targets
            s.blend[0].enable = s.blend[0].logic = true, s.blend[0].logic_op = static_cast<abi::PipeLogicOp>(rng() % 16);
        if (ns > 1) { // multisample rasterization, masks, alpha to coverage and sample shading
            if (mss() % 4) s.rs.flags |= abi::kPipeRsMultisample;
            s.ms.mask = mss() % 3 ? ~0u : static_cast<uint32_t>(mss());
            s.ms.alpha_to_coverage = mss() % 4 == 0;
            s.ms.min_shading = mss() % 3 == 0 ? 1.0f : 0.0f;
        }
        // Copy to the reference: everything but the surfaces and memory
        rs.ms = s.ms, rs.vp = s.vp, rs.scissor_en = s.scissor_en, rs.scissor = s.scissor, rs.rs = s.rs, rs.ds = s.ds;
        memcpy(rs.blend, s.blend, sizeof(s.blend)), memcpy(rs.blend_color, s.blend_color, sizeof(s.blend_color));

        if (rng() % 3 == 0) { // a clear: whole views on the device, masked or scissored ones by a rectangle
            P::Clear c;
            c.mask = (rng() % 4 ? abi::kPipeClearColor : 0u) | (rng() % 2 ? abi::kPipeClearDepth : 0u) |
                     (rng() % 2 ? abi::kPipeClearStencil : 0u) | (rng() % 3 == 0 ? abi::kPipeClearNoMasks : 0u);
            for (int q = 0; q < 4; ++q) c.color[q] = frand(rng, 0, 1), c.color_bits[q] = __builtin_bit_cast(uint32_t, c.color[q]);
            c.depth = frand(rng, 0, 1), c.stencil = static_cast<uint8_t>(rng());
            if (rng() % 2) s.scissor_en = false, rs.scissor_en = false;
            check(b->pipe_clear(b, st, c), "pipe_clear 0x%x (scissor %u)", c.mask, st.scissor_en);
            check(gpu::sw::sw_pipe_clear(sc.arena.data(), sc.arena.size(), rs, c), "reference clear");
            ++ds.clears;
        }
        P::Draw dr;
        static constexpr abi::PipePrim kPrims[] = {abi::PipePrim::kPoints, abi::PipePrim::kLines, abi::PipePrim::kLineLoop,
                                                   abi::PipePrim::kLineStrip, abi::PipePrim::kTriangles,
                                                   abi::PipePrim::kTriangleStrip, abi::PipePrim::kTriangleFan,
                                                   abi::PipePrim::kQuads, abi::PipePrim::kQuadStrip, abi::PipePrim::kPolygon};
        dr.prim = kPrims[rng() % 10];
        if (grid && rng() % 2) { // stippled lines, strips and loops from pixel centres (the latter by a side stream)
            std::mt19937 side(ds.scenes * 977u + k);
            dr.prim = pick(side, {abi::PipePrim::kLines, abi::PipePrim::kLineStrip, abi::PipePrim::kLineLoop});
            for (P::State* q : {&st, &rs}) q->rs.flags |= abi::kPipeRsLineStipple, q->rs.line_pattern = 0x5555;
        }
        dr.indexed = rng() % 2;
        if (dr.indexed) {
            dr.first = rng() % 4, dr.count = std::min(ni - dr.first, 1 + static_cast<uint32_t>(rng() % ni));
            dr.base_vertex = static_cast<int32_t>(rng() % 3) - 0;
            for (P::State* p : {&st, &rs}) p->ib.restart = use_restart, p->ib.restart_index = restart;
            // vertices beyond the buffer read zeros on both: keep them inside
            uint32_t top = 0;
            for (uint32_t i = 0; i < dr.count; ++i) {
                uint32_t v = 0;
                memcpy(&v, &ib[size_t{dr.first + i} * ib_bytes], ib_bytes);
                if (v != restart || !use_restart) top = std::max(top, v);
            }
            if (top + static_cast<uint32_t>(dr.base_vertex) >= nv) dr.base_vertex = 0;
        } else {
            dr.first = rng() % 3, dr.count = std::min(nv - dr.first, 1 + static_cast<uint32_t>(rng() % nv));
        }
        if (rng() % 4 == 0) dr.instances = 1 + rng() % 3;
        uint32_t som = xfb ? xs() % 4 : 0; // 0 off, 1 appended to the last draw's, else from the start
        if (want_append) som = so_last ? 1 : 2;
        const bool so_on = som != 0, append = som == 1 && so_last;
        for (P::State* q : {&st, &rs}) {
            q->so = P::StreamOut{};
            if (!so_on) continue;
            q->so.nbuf = static_cast<uint32_t>(sob.size()), q->so.ndecl = static_cast<uint32_t>(sodecl.size());
            q->so.decl = sodecl.data(), q->so.append = append;
            for (uint32_t i = 0; i < sob.size(); ++i) {
                q->so.buf[i].mem = {(q == &rs ? sob[i].buf->ref : sob[i].buf->bo->off) + sob[i].off, sob[i].size};
                q->so.buf[i].stride = sob[i].stride;
            }
        }
        rs.so.vertices[0] = append ? so_verts : 0;
        // A GL program's GS on a quarter of the draws (side generator): GL's input primitive, some draws as adjacency
        // lists or strips; three in four with the raster state the device draws its output with
        std::mt19937 gr(ds.scenes * 8111u + k * 31u + 7u);
        const SH::Module* gsm = nullptr;
        using Q = abi::PipePrim;
        const bool split = dr.prim == Q::kQuads || dr.prim == Q::kQuadStrip || dr.prim == Q::kPolygon;
        if (gr() % 4 == 0 && !split) {
            const bool tprim = dr.prim >= Q::kTriangles;
            if (gr() % 4 == 0 && dr.prim != Q::kPoints)
                dr.prim = tprim ? (gr() % 2 ? Q::kTrianglesAdj : Q::kTriangleStripAdj) : (gr() % 2 ? Q::kLinesAdj : Q::kLineStripAdj);
            const SH::GsPrim in = dr.prim == Q::kPoints ? SH::GsPrim::kPoints
                                : dr.prim == Q::kLinesAdj || dr.prim == Q::kLineStripAdj ? SH::GsPrim::kLinesAdj
                                : dr.prim == Q::kTrianglesAdj || dr.prim == Q::kTriangleStripAdj ? SH::GsPrim::kTrianglesAdj
                                : tprim ? SH::GsPrim::kTriangles : SH::GsPrim::kLines;
            gs_mods.push_back(make_gs(in, gr() % 4, vs, gr() % 3 == 0));
            gsm = &gs_mods.back();
            const char* gerr = nullptr;
            check(SH::validate(*gsm, &gerr), "scene GS: %s", gerr ? gerr : "");
            P::Shader* pg = b->pipe_shader_create(b, *gsm);
            check(pg != nullptr, "GS compiled (in %u, out %u)", static_cast<uint32_t>(gsm->gs_in), static_cast<uint32_t>(gsm->gs_out));
            gs_sh.push_back(pg);
            st.gs = pg, st.gs_ir = rs.gs_ir = gsm;
            if (gr() % 4) {
                for (P::State* q : {&st, &rs}) {
                    q->rs.point_size = 1.0f, q->rs.line_width = 1.0f, q->rs.poly_front = q->rs.poly_back = abi::PipePolyMode::kFill;
                    q->rs.flags &= ~(abi::kPipeRsProgPointSize | abi::kPipeRsPointSmooth | abi::kPipeRsLineSmooth | abi::kPipeRsLineStipple);
                }
                st.edge = rs.edge = P::EdgeFlags{};
            }
            ds.gs_adj += dr.prim >= Q::kLinesAdj, ds.gs_layer += gsm->outputs.back().sem == SH::Sem::kLayer;
        }
        // Deviations docs/vmware-svga.md documents, drawn filled: unfilled polygons crossing a clip plane (no edges along
        // it), and quads and polygons with an unfilled mode (one polygon to the software pipe, its facing culled whole)
        // the driver's triangles draw otherwise: stippled, with an offset slope, not strictly convex (GL 4.6 14.6.1)
        {
            using M = abi::PipePolyMode;
            const P::Raster& r = st.rs;
            const bool fcull = r.cull == abi::PipeCull::kFront || r.cull == abi::PipeCull::kFrontAndBack;
            const bool bcull = r.cull == abi::PipeCull::kBack || r.cull == abi::PipeCull::kFrontAndBack;
            const bool line = (!fcull && r.poly_front == M::kLine) || (!bcull && r.poly_back == M::kLine);
            const bool point = (!fcull && r.poly_front == M::kPoint) || (!bcull && r.poly_back == M::kPoint);
            const bool tri_out = gsm ? gsm->gs_out == SH::GsPrim::kTriangles : dr.prim >= Q::kTriangles && dr.prim <= Q::kPolygon;
            const bool whole_poly = split && (r.poly_front != M::kFill || r.poly_back != M::kFill);
            if (((line || point) && tri_out) || whole_poly) {
                const auto polys = draw_polys(dr, ib, ib_bytes, use_restart, restart);
                const bool copy = gsm && gsm->gs_max_vertices == 6; // make_gs mode 3: a moved copy of each triangle
                const bool zclip = !(r.flags & abi::kPipeRsDepthClamp), half = r.flags & abi::kPipeRsClipHalfZ;
                const bool ucd = (vk & 2) && (r.clip_mask & 1);
                const bool slope = r.offset_factor != 0.0f && ((line && (r.flags & abi::kPipeRsOffsetLine)) ||
                                                               (point && (r.flags & abi::kPipeRsOffsetPoint)));
                const bool whole = split && (slope || (line && (r.flags & abi::kPipeRsLineStipple)));
                bool cross = false, concave = false;
                for (uint32_t in = 0; in < std::max(dr.instances, 1u) && !cross; ++in)
                    for (const auto& pl : polys)
                        for (int c = 0; c < (copy ? 2 : 1); ++c) {
                            const size_t n = pl.size();
                            std::vector<std::array<float, 4>> q(n);
                            uint32_t any_out = 0, all_out = ~0u;
                            for (size_t i = 0; i < n; ++i) {
                                q[i] = clip_pos(vb, stride, nv, pl[i], vk, vconst, in);
                                if (c) q[i][0] += 0.15f * q[i][3], q[i][1] -= 0.1f * q[i][3];
                                float x0 = 0;
                                if (pl[i] < nv) memcpy(&x0, &vb[size_t{pl[i]} * stride], 4);
                                const float dist[7] = {q[i][3] + q[i][0], q[i][3] - q[i][0], q[i][3] + q[i][1], q[i][3] - q[i][1],
                                                       zclip ? (half ? q[i][2] : q[i][3] + q[i][2]) : 1.0f, zclip ? q[i][3] - q[i][2] : 1.0f,
                                                       ucd ? x0 + 0.5f : 1.0f};
                                uint32_t o = 0;
                                for (int k = 0; k < 7; ++k) o |= (dist[k] < 0.0f) << k;
                                any_out |= o, all_out &= o;
                            }
                            cross |= (line || point) && any_out && !all_out;
                            if (!whole_poly || cross || all_out) continue;
                            // strictly convex: every turn of the window positions the same way, once around
                            double turn = 0;
                            int sign = 0;
                            for (size_t i = 0; i < n; ++i) {
                                const auto& a = q[i];
                                const auto& b2 = q[(i + 1) % n];
                                const auto& c2 = q[(i + 2) % n];
                                const double ax = b2[0] / b2[3] - a[0] / a[3], ay = b2[1] / b2[3] - a[1] / a[3];
                                const double bx = c2[0] / c2[3] - b2[0] / b2[3], by = c2[1] / c2[3] - b2[1] / b2[3];
                                const double cr = ax * by - ay * bx;
                                const int sg = cr > 1e-9 ? 1 : cr < -1e-9 ? -1 : 0;
                                concave |= !sg || (sign && sg != sign);
                                sign = sg ? sg : sign;
                                turn += std::atan2(cr, ax * bx + ay * by);
                            }
                            concave |= std::fabs(std::fabs(turn) - 2 * M_PI) > 1e-3;
                        }
                if (cross || (whole_poly && (whole || concave))) {
                    for (P::State* q : {&st, &rs}) q->rs.poly_front = q->rs.poly_back = M::kFill;
                    ds.clip_edges += cross, ds.poly_whole += !cross;
                }
            }
        }
        if (so_on && xs() % 5 == 0) st.rs.flags |= abi::kPipeRsDiscard, rs.rs.flags |= abi::kPipeRsDiscard, ++ds.so_discards;
        // A segment drawn again the other way is another primitive, which GL's invariance rule leaves free (GL 4.6 appendix
        // A): Equal and NotEqual against the depth the first one wrote would compare its last bits, as would every test
        // but Always and Never against the depth it writes
        const bool lprim = dr.prim == Q::kLines || dr.prim == Q::kLineStrip || dr.prim == Q::kLineLoop ||
                           dr.prim == Q::kLinesAdj || dr.prim == Q::kLineStripAdj;
        const abi::PipeCompare zfn = st.ds.depth_func;
        const bool ztie = zfn == abi::PipeCompare::kEqual || zfn == abi::PipeCompare::kNotEqual ||
                          (st.ds.depth_write && zfn != abi::PipeCompare::kAlways && zfn != abi::PipeCompare::kNever);
        if (lprim && st.ds.depth_test && ztie) {
            std::vector<uint32_t> id;
            for (uint32_t i = 0; i < dr.count; ++i) {
                uint32_t v = dr.first + i;
                if (dr.indexed) v = 0, memcpy(&v, &ib[size_t{dr.first + i} * ib_bytes], ib_bytes);
                id.push_back(dr.indexed && use_restart && v == restart ? ~0u : v);
            }
            if (dr.prim == Q::kLineLoop && !id.empty()) id.push_back(id[0]);
            bool reversed = false;
            for (size_t i = 0; i + 1 < id.size() && !reversed; ++i)
                for (size_t j = i + 1; j + 1 < id.size() && !reversed; ++j)
                    reversed = id[i] != id[i + 1] && id[i] != ~0u && id[i + 1] != ~0u && id[j] == id[i + 1] && id[j + 1] == id[i];
            if (reversed) st.ds.depth_func = rs.ds.depth_func = abi::PipeCompare::kAlways;
        }
        st.count_samples = qs[0] != nullptr, st.count_prims = qs[1] || qs[2];
        const bool ok_sup = b->pipe_draw_supported(b, st, dr);
        const bool sstrip = (dr.prim == abi::PipePrim::kLineStrip || dr.prim == abi::PipePrim::kLineLoop) &&
                            (st.rs.flags & abi::kPipeRsLineStipple);
        const bool msr = ns > 1 && (st.rs.flags & abi::kPipeRsMultisample); // the driver's GS stipples no samples
        auto no_gs = [&]() { st.gs = nullptr, st.gs_ir = rs.gs_ir = nullptr; };
        if (!ok_sup) {
            ++ds.declined, ds.strips_declined += sstrip && !msr && !gsm, ds.gs_declined += gsm != nullptr;
            check(!so_on || ns > 1 || gsm, "stream output declined (prim %u)", static_cast<uint32_t>(dr.prim));
            st.rs.flags &= ~abi::kPipeRsDiscard, rs.rs.flags &= ~abi::kPipeRsDiscard;
            no_gs();
            continue;
        }
        ds.gs_draws += gsm != nullptr;
        ds.strips += sstrip && !gsm;
        dr.supported = true;
        const uint32_t ran = S::px(d).draws;
        check(b->pipe_draw(b, st, dr), "pipe_draw (prim %u, indexed %u)", static_cast<uint32_t>(dr.prim), dr.indexed);
        P::Draw rdr = dr;
        rdr.supported = false;
        // A draw the driver leaves out (no whole primitive) draws nothing in the reference either
        const bool left_out = S::px(d).draws == ran;
        ds.shaded += msr && st.ms.per_sample(ns) && !left_out; // sample shading needs multisample rasterization
        // What the draw bound carries its stamp, so the next definitions keep it
        const S::Px& p = S::px(d);
        for (const S::Variant* v = p.vlru.oldest; v && !left_out; v = v->newer)
            for (uint32_t t = 0; t < 3; ++t) ds.unstamped += v->shid == p.bound_sh[t] && v->used + 1 != p.stamp;
        std::vector<uint8_t> before;
        if (left_out) before = sc.arena;
        std::vector<uint8_t> prev; // target 0 before the draw, for SVGA_DRAW_GRID
        if (draw_debug("SVGA_DRAW_GRID", ds.scenes)) prev.assign(&sc.arena[tg[0].buf->ref], &sc.arena[tg[0].buf->ref] + size_t{W} * H * tg[0].bpp);
        // Stencil or fill mode per face: the reference draws front faces, then back faces as the driver does
        const P::DepthStencil& z = rs.ds;
        const bool tri = gsm ? gsm->gs_out == SH::GsPrim::kTriangles : dr.prim >= abi::PipePrim::kTriangles && dr.prim <= abi::PipePrim::kPolygon;
        const bool faces = tri && rs.rs.cull == abi::PipeCull::kNone &&
                           (rs.rs.poly_front != rs.rs.poly_back ||
                            (z.stencil && (z.front.ref != z.back.ref || z.front.mask != z.back.mask || z.front.writemask != z.back.writemask)));
        // Samples of both passes, primitives and stream output of the first only
        uint64_t samples = 0, samples2 = 0;
        P::PrimCount prims, prims2;
        // lines of the driver's GS: triangles of D3D's top-left rule with the ends a subpixel back
        auto gs_lines = [&](abi::PipePolyMode mode) {
            const SH::Module& vir = reinterpret_cast<const S::Shader*>(st.gs ? st.gs : st.vs)->ir;
            const uint8_t xk = S::expansion(S::px(d), st, S::raster_prim(st, dr.prim), mode, vir, reinterpret_cast<const S::Shader*>(st.fs)->ir);
            return uint32_t{xk == S::kExpandLines || xk == S::kExpandTriLines};
        };
        rs.rs.line_back = gs_lines(rs.rs.poly_front);
        if (faces) {
            rs.rs.cull = abi::PipeCull::kBack;
            check(gpu::sw::sw_pipe_draw(sc.arena.data(), sc.arena.size(), rs, rdr, &samples, &prims), "reference draw of the front faces");
            rs.rs.cull = abi::PipeCull::kFront, rs.rs.line_back = gs_lines(rs.rs.poly_back);
            const uint32_t nso = rs.so.nbuf;
            rs.so.nbuf = 0;
            check(gpu::sw::sw_pipe_draw(sc.arena.data(), sc.arena.size(), rs, rdr, &samples2, &prims2), "reference draw of the back faces");
            rs.rs.cull = abi::PipeCull::kNone, rs.so.nbuf = nso, ++ds.face_passes;
        } else check(gpu::sw::sw_pipe_draw(sc.arena.data(), sc.arena.size(), rs, rdr, &samples, &prims), "reference draw");
        if (so_on) {
            so_verts = (append ? so_verts : 0) + prims.stream[0].vertices, so_last = true;
            ds.so_draws++, ds.so_appends += append && prims.stream[0].generated, ds.so_full += prims.stream[0].written < prims.stream[0].generated;
        }
        want_q[0] += samples + samples2, want_q[1] += prims.stream[0].generated, want_q[2] += prims.stream[0].written;
        st.rs.flags &= ~abi::kPipeRsDiscard, rs.rs.flags &= ~abi::kPipeRsDiscard;
        no_gs();
        if (left_out) check(before == sc.arena, "draw left out (prim %u, count %u)", static_cast<uint32_t>(dr.prim), dr.count);
        ++ds.draws, ds.left_out += left_out;
        if (draw_debug("SVGA_DRAW_DEBUG", ds.scenes)) { // the first draw that differs, with its state
            b->hw_wait_idle(b);
            std::vector<uint8_t> got(size_t{W} * H * tg[0].bpp);
            (void)b->pipe_tex_read(b, tg[0].tex, 0, 0, 0, 0, W, H, got.data());
            const bool keep = getenv("SVGA_DRAW_SCENE") != nullptr; // else the next draws go on from the driver's picture
            uint32_t n = 0, first = ~0u;
            if (keep) {
                for (uint32_t q = 0; q < W * H; ++q)
                    if (pixel_steps(tg[0].fmt, &got[q * tg[0].bpp], &sc.arena[tg[0].buf->ref + q * tg[0].bpp]) > 1)
                        n++, first = std::min(first, q * tg[0].bpp);
            } else {
                for (size_t q = 0; q < got.size(); ++q)
                    if (std::abs(got[q] - sc.arena[tg[0].buf->ref + q]) > 1) n++, first = std::min<uint32_t>(first, static_cast<uint32_t>(q));
            }
            if (zb) {
                const uint32_t zbpp = P::fmt_info(zf).bytes;
                (void)S::bo_cpu_read(d, *zb->bo);
                uint32_t zn = 0, zfirst = ~0u;
                if (keep && ns == 1) zn = zdiffer(&zfirst);
                else
                    for (uint32_t q = 0; q < W * H; ++q)
                        if (memcmp(zb->bo->cpu + q * zbpp, &sc.arena[zb->ref + q * zbpp], zbpp)) zn++, zfirst = std::min(zfirst, q);
                if (zn) {
                    uint32_t a = 0, r = 0;
                    memcpy(&a, zb->bo->cpu + zfirst * zbpp, zbpp), memcpy(&r, &sc.arena[zb->ref + zfirst * zbpp], zbpp);
                    printf("scene %u draw %u: %u depth pixels differ, first (%u,%u) got %08x want %08x fmt %u ztest %u func %u write %u "
                           "stencil %u flags 0x%x prim %u poly %u/%u vp z %g %g cull %u offset %g %g %g\n", ds.scenes, k, zn, zfirst % W, zfirst / W, a, r,
                           static_cast<uint32_t>(zf), s.ds.depth_test, static_cast<uint32_t>(s.ds.depth_func), s.ds.depth_write,
                           s.ds.stencil, s.rs.flags, static_cast<uint32_t>(dr.prim), static_cast<uint32_t>(s.rs.poly_front),
                           static_cast<uint32_t>(s.rs.poly_back), s.vp.znear, s.vp.zfar, static_cast<uint32_t>(s.rs.cull),
                           s.rs.offset_factor, s.rs.offset_units, s.rs.offset_clamp);
                    if (!keep) memcpy(&sc.arena[zb->ref], zb->bo->cpu, size_t{W} * H * zbpp);
                }
            }
            if (n) {
                printf("scene %u draw %u: %u bytes differ, first at pixel (%u,%u) fmt %u ncolor %u vk %u fk %u prim %u idx %u ib %u "
                       "restart %u inst %u count %u first %u bv %d vp %g %g %g %g z %g %g flags 0x%x cull %u poly %u/%u zs %u ztest %u "
                       "func %u stencil %u blend %u logic %u mask %x scissor %u\n", ds.scenes, k, n,
                       first / tg[0].bpp % W, first / tg[0].bpp / W, static_cast<uint32_t>(tg[0].fmt), ncolor, vk, fk,
                       static_cast<uint32_t>(dr.prim), dr.indexed, ib_bytes, use_restart, dr.instances, dr.count, dr.first,
                       dr.base_vertex, s.vp.x, s.vp.y, s.vp.w, s.vp.h, s.vp.znear, s.vp.zfar, s.rs.flags,
                       static_cast<uint32_t>(s.rs.cull), static_cast<uint32_t>(s.rs.poly_front), static_cast<uint32_t>(s.rs.poly_back),
                       static_cast<uint32_t>(zf),
                       s.ds.depth_test, static_cast<uint32_t>(s.ds.depth_func), s.ds.stencil, s.blend[0].enable,
                       s.blend[0].logic, s.blend[0].color_mask, s.scissor_en);
                printf("  point %g line %g factor %u pattern %04x clip %x\n", s.rs.point_size, s.rs.line_width, s.rs.line_factor,
                       s.rs.line_pattern, s.rs.clip_mask);
                printf("  tex fmt %u %ux%u levels %u min %u mag %u mip %u wrap %u %u border %g lod %g..%g\n",
                       static_cast<uint32_t>(tx.fmt), tx.width, tx.height, tx.levels, static_cast<uint32_t>(sm.min),
                       static_cast<uint32_t>(sm.mag), static_cast<uint32_t>(sm.mip), static_cast<uint32_t>(sm.wrap[0]),
                       static_cast<uint32_t>(sm.wrap[1]), sm.border[0], sm.min_lod, sm.max_lod);
                const uint32_t q = first / tg[0].bpp * tg[0].bpp;
                if (!prev.empty()) // . untouched, o drawn the same, X differs, G drawn by the driver only, W by the reference only
                    for (uint32_t yy = 0; yy < H; ++yy) {
                        printf("  ");
                        for (uint32_t xx = 0; xx < W; ++xx) {
                            const size_t o = (size_t{yy} * W + xx) * tg[0].bpp;
                            const bool dg = keep ? pixel_steps(tg[0].fmt, &got[o], &sc.arena[tg[0].buf->ref + o]) > 1
                                                 : memcmp(&got[o], &sc.arena[tg[0].buf->ref + o], tg[0].bpp) != 0;
                            const bool gch = memcmp(&got[o], &prev[o], tg[0].bpp) != 0;
                            const bool wch = memcmp(&sc.arena[tg[0].buf->ref + o], &prev[o], tg[0].bpp) != 0;
                            printf("%c", !dg ? (wch ? 'o' : '.') : gch && !wch ? 'G' : wch && !gch ? 'W' : 'X');
                        }
                        printf("\n");
                    }
                printf("  got");
                for (uint32_t c = 0; c < tg[0].bpp; ++c) printf(" %02x", got[q + c]);
                printf(" want");
                for (uint32_t c = 0; c < tg[0].bpp; ++c) printf(" %02x", sc.arena[tg[0].buf->ref + q + c]);
                printf("\n");
                if (!keep) memcpy(&sc.arena[tg[0].buf->ref], got.data(), got.size());
            }
        }
    }

    // Queries ended: primitives exact, samples within the edge pixels the driver's GS moves (as the colours below)
    for (uint32_t q = 0; q < 3 && queries; ++q) {
        if (!qs[q]) continue;
        uint64_t got = ~0ull;
        check(b->pipe_query_end(b, qs[q]) && b->pipe_query_result(b, qs[q], true, got) == fb::QueryState::kReady,
              "query %u result", q);
        if (q) check(got == want_q[q], "scene %u: query %u gave %llu, want %llu", ds.scenes, q, static_cast<unsigned long long>(got),
                     static_cast<unsigned long long>(want_q[q]));
        else {
            const uint64_t off = got > want_q[0] ? got - want_q[0] : want_q[0] - got;
            ds.samples += want_q[0], ds.samples_off += off;
            check(off <= 16u * ns + want_q[0] / 50, "scene %u: %llu samples passed, want %llu", ds.scenes,
                  static_cast<unsigned long long>(got), static_cast<unsigned long long>(want_q[0]));
        }
        b->pipe_query_destroy(b, qs[q]);
    }
    // Stream output buffers, the bytes around their ranges included
    b->hw_wait_idle(b);
    for (const SoBuf& x : sob) {
        check(S::bo_cpu_read(d, *x.buf->bo), "stream output read");
        const uint8_t* want = &sc.arena[x.buf->ref];
        uint32_t differ = 0, first = ~0u;
        for (uint32_t q = 0; q < x.off + x.size + 64; ++q)
            if (x.buf->bo->cpu[q] != want[q]) ++differ, first = std::min(first, q);
        check(!differ, "scene %u: %u bytes of stream output differ, first at %u (offset %u, stride %u)", ds.scenes, differ, first,
              x.off, x.stride);
    }
    for (P::State* q : {&st, &rs}) q->so = P::StreamOut{};

    // Compare: colour through tex_read, depth through the BO after the device is idle
    b->hw_wait_idle(b);
    bool exact = true;
    uint32_t scene_differ = 0;
    for (uint32_t i = 0; i < ncolor; ++i) {
        const Target& t = tg[i];
        P::Texture rtex = t.tex;
        uint64_t wref = t.buf->ref;
        if (ns > 1) { // a resolve into a texture of random content: whole, or a rectangle elsewhere
            rtex.samples = 1, rtex.target = abi::PipeTexTarget::k2D, rtex.depth = 1;
            const uint64_t rbytes = b->pipe_tex_size(b, rtex);
            Buf& rb = sc.take(std::max(rbytes, uint64_t{W} * H * t.bpp));
            rtex.mem = {rb.bo->off, rbytes}, wref = rb.ref;
            std::vector<uint8_t> init(size_t{W} * H * t.bpp);
            for (uint8_t& v : init) v = static_cast<uint8_t>(mss());
            if (t.fmt == PipeFmt::kR32G32B32A32Float)
                for (size_t k = 0; k < init.size(); k += 4) { const float f = frand(mss, 0, 1); memcpy(&init[k], &f, 4); }
            check(b->pipe_tex_write(b, rtex, 0, 0, 0, 0, W, H, init.data()), "resolve target written");
            memcpy(&sc.arena[wref], init.data(), init.size());
            P::Blit bl;
            const int32_t w = mss() % 2 ? static_cast<int32_t>(W) : 1 + static_cast<int32_t>(mss() % W);
            const int32_t h = mss() % 2 ? static_cast<int32_t>(H) : 1 + static_cast<int32_t>(mss() % H);
            bl.src[0] = static_cast<int32_t>(mss() % (W - w + 1)), bl.src[1] = static_cast<int32_t>(mss() % (H - h + 1));
            bl.dst[0] = static_cast<int32_t>(mss() % (W - w + 1)), bl.dst[1] = static_cast<int32_t>(mss() % (H - h + 1));
            if (w == static_cast<int32_t>(W) && h == static_cast<int32_t>(H) && mss() % 2) bl.src[0] = bl.src[1] = bl.dst[0] = bl.dst[1] = 0;
            bl.src[2] = bl.src[0] + w, bl.src[3] = bl.src[1] + h, bl.dst[2] = bl.dst[0] + w, bl.dst[3] = bl.dst[1] + h;
            bl.clip = {0, 0, W, H};
            P::Surface dsf, rsf;
            dsf.mem = rtex.mem, dsf.width = dsf.tex_width = W, dsf.height = dsf.tex_height = H, dsf.fmt = t.fmt;
            rsf.mem = {wref, init.size()}, rsf.width = W, rsf.height = H, rsf.pitch = W * t.bpp, rsf.fmt = t.fmt;
            check(b->pipe_blit_region(b, dsf, st.color[i], bl), "resolve of %u samples, format %u", ns, static_cast<uint32_t>(t.fmt));
            check(gpu::sw::sw_pipe_blit_region(sc.arena.data(), sc.arena.size(), rsf, rs.color[i], bl), "reference resolve");
            ++ds.resolves;
        }
        std::vector<uint8_t> got(size_t{W} * H * t.bpp);
        check(b->pipe_tex_read(b, rtex, 0, 0, 0, 0, W, H, got.data()), "target read");
        const uint8_t* want = &sc.arena[wref];
        uint32_t differ = 0, worst = 0;
        for (uint32_t p = 0; p < W * H; ++p) {
            const uint32_t dmax = pixel_steps(t.fmt, &got[p * t.bpp], &want[p * t.bpp]);
            if (dmax > 1) ++differ; // one step: rounding of differently ordered arithmetic
            worst = std::max(worst, dmax);
        }
        ds.pixels += W * H, ds.differ += differ, ds.worst = std::max(ds.worst, worst);
        if (differ && getenv("SVGA_DRAW_TRACE")) printf("scene %u target %u: %u pixels differ, worst %u\n", ds.scenes, i, differ, worst);
        exact &= differ == 0, scene_differ += differ;
    }
    if (zb && ns == 1) {
        check(S::bo_cpu_read(d, *zb->bo), "depth read");
        const uint32_t differ = zdiffer(nullptr);
        if (differ && getenv("SVGA_DRAW_TRACE")) {
            uint32_t zmax = 0, sdiff = 0;
            for (uint32_t p = 0; p < W * H && zf == PipeFmt::kZ24UnormS8Uint; ++p) {
                uint32_t a = 0, b2 = 0;
                memcpy(&a, zb->bo->cpu + p * 4, 4), memcpy(&b2, &sc.arena[zb->ref + p * 4], 4);
                zmax = std::max(zmax, static_cast<uint32_t>(std::abs(static_cast<int>(a & 0xffffff) - static_cast<int>(b2 & 0xffffff))));
                sdiff += (a >> 24) != (b2 >> 24);
            }
            printf("scene %u depth: %u pixels differ, fmt %u, z24 worst %u, stencil %u\n", ds.scenes, differ, static_cast<uint32_t>(zf), zmax, sdiff);
        }
        ds.pixels += W * H, ds.differ += differ, ds.zdiffer += differ;
        exact &= differ == 0, scene_differ += differ;
    }
    // Rounding moves a few edge pixels (a wide line's end column in each target); a wrong primitive or stipple more
    check(scene_differ <= 16, "scene %u: %u pixels differ", ds.scenes, scene_differ);
    ++ds.scenes, ds.exact_scenes += exact;
    b->pipe_shader_destroy(b, pvs), b->pipe_shader_destroy(b, pfs);
    for (P::Shader* g : gs_sh)
        if (g) b->pipe_shader_destroy(b, g);
    sc.release();
}


// Blits between textures of the driver's layout against the software blit of linear copies of their images
void test_blits(fb::FbDev* b, std::mt19937& rng, uint32_t count) {
    S::SvgaDev& d = S::dev(b);
    uint32_t copies = 0, drawn = 0, differ = 0, pixels = 0, worst = 0, targets[4] = {};
    struct Tex { P::Texture t; S::SysBo* bo; };
    auto make = [&](PipeFmt f, abi::PipeTexTarget target, uint32_t w, uint32_t h, uint32_t layers, uint32_t levels) {
        Tex x;
        x.t.fmt = f, x.t.target = target, x.t.width = w, x.t.height = h, x.t.depth = layers, x.t.levels = levels;
        x.t.driver_layout = true;
        const uint64_t bytes = b->pipe_tex_size(b, x.t);
        x.bo = S::bo_take(d, static_cast<uint32_t>(bytes));
        x.t.mem = {x.bo->off, bytes};
        return x;
    };
    auto fill = [&](std::vector<uint8_t>& px, PipeFmt f) {
        const uint32_t bpp = P::fmt_info(f).bytes;
        if (f == PipeFmt::kR32Float || f == PipeFmt::kR32G32B32A32Float)
            for (size_t k = 0; k + 4 <= px.size(); k += 4) { const float v = frand(rng, -0.2f, 1.2f); memcpy(&px[k], &v, 4); }
        else if (P::fmt_info(f).kind == P::kFloat) // the narrow float formats packed from finite values
            for (size_t k = 0; k + bpp <= px.size(); k += bpp) {
                P::Clear c;
                for (float& v : c.color) v = frand(rng, -0.2f, 1.2f);
                uint8_t t[16];
                if (f == PipeFmt::kR9G9B9E5Float) { // no target format, no clear
                    const uint32_t v = gpu::sw::pack_rgb9e5(c.color);
                    memcpy(t, &v, 4);
                } else if (!gpu::sw::sw_pack_clear(f, c, t)) check(false, "texel of format %u packed", static_cast<uint32_t>(f));
                memcpy(&px[k], t, bpp);
            }
        else for (uint8_t& v : px) v = static_cast<uint8_t>(rng());
    };
    // GL 3.0 and 3.1 formats (kPipeFeatFmtWide), from a side generator to keep the other blits as they were
    static constexpr PipeFmt kWide[] = {PipeFmt::kR16G16B16A16Unorm, PipeFmt::kR16G16B16A16Snorm, PipeFmt::kR16Unorm,
                                        PipeFmt::kR16G16Unorm, PipeFmt::kR16Snorm, PipeFmt::kR16G16Snorm, PipeFmt::kR8Snorm,
                                        PipeFmt::kR8G8Snorm, PipeFmt::kR8G8B8A8Snorm, PipeFmt::kR16Float, PipeFmt::kR16G16Float,
                                        PipeFmt::kR16G16B16A16Float, PipeFmt::kR11G11B10Float, PipeFmt::kR9G9B9E5Float,
                                        PipeFmt::kR32G32Float, PipeFmt::kR10G10B10A2Unorm, PipeFmt::kR8Unorm, PipeFmt::kR8G8Unorm};
    static constexpr PipeFmt kInts[2][9] = {
        {PipeFmt::kR8Uint, PipeFmt::kR8G8Uint, PipeFmt::kR8G8B8A8Uint, PipeFmt::kR16Uint, PipeFmt::kR16G16Uint,
         PipeFmt::kR16G16B16A16Uint, PipeFmt::kR32Uint, PipeFmt::kR32G32Uint, PipeFmt::kR32G32B32A32Uint},
        {PipeFmt::kR8Sint, PipeFmt::kR8G8Sint, PipeFmt::kR8G8B8A8Sint, PipeFmt::kR16Sint, PipeFmt::kR16G16Sint,
         PipeFmt::kR16G16B16A16Sint, PipeFmt::kR32Sint, PipeFmt::kR32G32Sint, PipeFmt::kR32G32B32A32Sint}};
    uint32_t wide_blits = 0, int_blits = 0, float_blits = 0;
    bool wide_fmts[2][32] = {}; // the formats of kWide and of kInts read and written
    // One unit in the last place of a component of the target near e: norms by their bits, floats by their mantissa
    auto ulp = [](PipeFmt f, uint32_t c, float e) {
        using F = PipeFmt;
        const float a = std::fmax(std::fabs(e), 1.0f / 16384.0f);
        switch (f) {
        case F::kR16G16B16A16Unorm: case F::kR16Unorm: case F::kR16G16Unorm: return 1.0f / 65535.0f;
        case F::kR16G16B16A16Snorm: case F::kR16Snorm: case F::kR16G16Snorm: return 1.0f / 32767.0f;
        case F::kR8Snorm: case F::kR8G8Snorm: case F::kR8G8B8A8Snorm: return 1.0f / 127.0f;
        case F::kR10G10B10A2Unorm: return c < 3 ? 1.0f / 1023.0f : 1.0f / 3.0f;
        case F::kR16Float: case F::kR16G16Float: case F::kR16G16B16A16Float: return std::ldexp(a, -10);
        case F::kR11G11B10Float: return std::ldexp(a, c < 2 ? -6 : -5);
        case F::kR9G9B9E5Float: return std::ldexp(1.0f, -8); // of the shared exponent: the largest component, up to 1.2
        case F::kR32G32Float: case F::kR32Float: case F::kR32G32B32A32Float: return std::ldexp(a, -20);
        case F::kB5G6R5Unorm: return c == 1 ? 1.0f / 63.0f : 1.0f / 31.0f;
        default: return 1.0f / 255.0f;
        }
    };
    for (uint32_t n = 0; n < count; ++n) {
        const bool ints = rng() % 6 == 0;
        PipeFmt sf = ints ? PipeFmt::kR8G8B8A8Uint : pick(rng, {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB8G8R8A8Unorm, PipeFmt::kR32Float,
                                                                   PipeFmt::kR32G32B32A32Float});
        PipeFmt df = ints || rng() % 3 == 0 ? sf : pick(rng, {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kB8G8R8A8Unorm,
                                                                PipeFmt::kR32G32B32A32Float, PipeFmt::kB5G6R5Unorm});
        std::mt19937 wide(n * 977u + count);
        const bool wf = wide() % 2;
        if (wf && ints) { // integer formats of one kind: GL blits no others between them
            uint32_t k = wide() % 2, a = wide() % 9;
            const uint32_t c = wide() % 9;
            if (int_blits < 18) k = int_blits / 9, a = int_blits % 9; // each source format once first
            ++int_blits;
            sf = kInts[k][a], df = kInts[k][c], wide_fmts[1][9 * k + a] = wide_fmts[1][9 * k + c] = true;
        } else if (wf) {
            uint32_t a = wide() % std::size(kWide);
            uint32_t c = wide() % std::size(kWide);
            if (float_blits < std::size(kWide)) a = float_blits;
            ++float_blits;
            if (kWide[c] == PipeFmt::kR9G9B9E5Float) c = 0; // sampled only
            sf = kWide[a], wide_fmts[0][a] = true;
            if (wide() % 3) df = kWide[c], wide_fmts[0][c] = true;
        }
        wide_blits += wf;
        check((b->pipe_fmt_caps(b, sf) & abi::kFmtCapTexture) && (b->pipe_fmt_caps(b, df) & abi::kFmtCapRender),
              "caps of blit formats %u to %u", static_cast<uint32_t>(sf), static_cast<uint32_t>(df));
        uint32_t layers = rng() % 3 == 0 ? 1 + rng() % 3 : 1;
        abi::PipeTexTarget st_ = layers > 1 ? abi::PipeTexTarget::k2DArray : abi::PipeTexTarget::k2D;
        uint32_t w0 = 1 + rng() % 70, h0 = 1 + rng() % 50;
        // Faces of cube maps and slices of 3D textures, from a side generator to keep the others as they were
        std::mt19937 side(n * 131u + count);
        const uint32_t other = side() % 4;
        if (other == 1) st_ = abi::PipeTexTarget::kCube, layers = 6, h0 = w0;
        else if (other == 2) st_ = abi::PipeTexTarget::kCubeArray, layers = 12, h0 = w0;
        else if (other == 3) st_ = abi::PipeTexTarget::k3D, layers = 1 + side() % 5;
        const bool vol = st_ == abi::PipeTexTarget::k3D;
        Tex src = make(sf, st_, w0, h0, layers, w0 > 1 || h0 > 1 ? 1 + rng() % 2 : 1); // a 1x1 image has one level
        Tex dst = make(df, abi::PipeTexTarget::k2D, 1 + rng() % 70, 1 + rng() % 50, 1, 1);
        const uint32_t sl = rng() % src.t.levels;
        auto slices = [&](uint32_t l) { return vol ? std::max(layers >> l, 1u) : layers; };
        const uint32_t slay = rng() % slices(sl);
        const uint32_t sw = std::max(src.t.width >> sl, 1u), sh = std::max(src.t.height >> sl, 1u);
        targets[other] += 1;
        const uint32_t sbpp = P::fmt_info(sf).bytes, dbpp = P::fmt_info(df).bytes;
        std::vector<uint8_t> simg(size_t{sw} * sh * sbpp), dimg(size_t{dst.t.width} * dst.t.height * dbpp);
        for (uint32_t l = 0; l < src.t.levels; ++l)
            for (uint32_t z = 0; z < slices(l); ++z) {
                std::vector<uint8_t> px(size_t{std::max(src.t.width >> l, 1u)} * std::max(src.t.height >> l, 1u) * sbpp);
                fill(px, sf);
                check(b->pipe_tex_write(b, src.t, l, z, 0, 0, std::max(src.t.width >> l, 1u), std::max(src.t.height >> l, 1u), px.data()),
                      "blit source written");
                if (l == sl && z == slay) simg = px;
            }
        fill(dimg, df);
        check(b->pipe_tex_write(b, dst.t, 0, 0, 0, 0, dst.t.width, dst.t.height, dimg.data()), "blit target written");
        P::Rect sr, dr;
        const bool unscaled = rng() % 3 == 0;
        sr.w = 1 + rng() % sw, sr.h = 1 + rng() % sh;
        dr.w = unscaled ? std::min(sr.w, dst.t.width) : 1 + static_cast<uint32_t>(rng() % dst.t.width);
        dr.h = unscaled ? std::min(sr.h, dst.t.height) : 1 + static_cast<uint32_t>(rng() % dst.t.height);
        if (unscaled) sr.w = dr.w, sr.h = dr.h;
        sr.x = rng() % (sw - sr.w + 1), sr.y = rng() % (sh - sr.h + 1);
        dr.x = rng() % (dst.t.width - dr.w + 1), dr.y = rng() % (dst.t.height - dr.h + 1);
        const bool mx = rng() % 4 == 0, my = rng() % 4 == 0;
        const abi::PipeFilter filter = rng() % 2 ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
        P::Surface ds, ss;
        ds.mem = dst.t.mem, ds.width = dst.t.width, ds.height = dst.t.height, ds.fmt = df, ds.tex_width = dst.t.width;
        ds.tex_height = dst.t.height;
        ss.mem = src.t.mem, ss.width = sw, ss.height = sh, ss.fmt = sf, ss.tex_width = src.t.width, ss.tex_height = src.t.height;
        ss.depth = layers, ss.levels = src.t.levels, ss.level = sl, ss.layer = slay, ss.target = st_;
        const bool copy = sf == df && dr.w == sr.w && dr.h == sr.h && !mx && !my;
        check(b->pipe_blit(b, ds, dr, ss, sr, filter, mx, my), "blit %ux%u to %ux%u, formats %u to %u", sr.w, sr.h, dr.w, dr.h,
              static_cast<uint32_t>(sf), static_cast<uint32_t>(df));
        copies += copy, drawn += !copy;
        check(src.bo->res.size() == 1, "%zu surfaces over a blit source of target %u", src.bo->res.size(), static_cast<uint32_t>(st_));
        // The reference: glBlitFramebuffer on linear copies, a mirrored axis as a reversed pair. Nearest texels are
        // floor(s0 + q) or floor(s1 - q) of q = (2 p + 1) size / (2 dsize), exact in integers, as an unscaled blit
        const bool scaled = sr.w != dr.w || sr.h != dr.h;
        const bool nearest = !scaled || filter == abi::PipeFilter::kNearest || P::fmt_is_integer(sf);
        if (nearest) {
            auto texel = [](uint32_t p, uint32_t s0, uint32_t size, uint32_t dsize, bool mirror) {
                const uint64_t num = (2ull * p + 1) * size, den = 2ull * dsize;
                return mirror ? s0 + size - static_cast<uint32_t>((num + den - 1) / den) : s0 + static_cast<uint32_t>(num / den);
            };
            std::vector<uint8_t> near(size_t{dr.w} * dr.h * sbpp);
            for (uint32_t y = 0; y < dr.h; ++y)
                for (uint32_t x = 0; x < dr.w; ++x)
                    memcpy(&near[(size_t{y} * dr.w + x) * sbpp],
                           &simg[(size_t{texel(y, sr.y, sr.h, dr.h, my)} * sw + texel(x, sr.x, sr.w, dr.w, mx)) * sbpp], sbpp);
            simg = std::move(near);
        }
        std::vector<uint8_t> arena(simg.size() + dimg.size() + 512);
        const uint64_t so = 0, dof = (simg.size() + 255) & ~size_t{255};
        memcpy(&arena[so], simg.data(), simg.size()), memcpy(&arena[dof], dimg.data(), dimg.size());
        P::Surface rd, rs;
        rd.mem = {dof, dimg.size()}, rd.width = ds.width, rd.height = ds.height, rd.pitch = ds.width * dbpp, rd.fmt = df;
        rs.mem = {so, simg.size()}, rs.width = nearest ? dr.w : sw, rs.height = nearest ? dr.h : sh;
        rs.pitch = rs.width * sbpp, rs.fmt = sf;
        P::Blit bl;
        const int32_t sx0 = nearest ? 0 : static_cast<int32_t>(sr.x), sy0 = nearest ? 0 : static_cast<int32_t>(sr.y);
        const int32_t sx1 = sx0 + static_cast<int32_t>(dr.w), sy1 = sy0 + static_cast<int32_t>(dr.h);
        const int32_t lx1 = sx0 + static_cast<int32_t>(sr.w), ly1 = sy0 + static_cast<int32_t>(sr.h);
        bl.dst[0] = static_cast<int32_t>(dr.x), bl.dst[1] = static_cast<int32_t>(dr.y);
        bl.dst[2] = static_cast<int32_t>(dr.x + dr.w), bl.dst[3] = static_cast<int32_t>(dr.y + dr.h);
        if (nearest) bl.src[0] = sx0, bl.src[1] = sy0, bl.src[2] = sx1, bl.src[3] = sy1;
        else bl.src[0] = mx ? lx1 : sx0, bl.src[2] = mx ? sx0 : lx1, bl.src[1] = my ? ly1 : sy0, bl.src[3] = my ? sy0 : ly1;
        bl.clip = {0, 0, ds.width, ds.height}, bl.filter = filter;
        check(gpu::sw::sw_pipe_blit_region(arena.data(), arena.size(), rd, rs, bl), "reference blit");
        std::vector<uint8_t> got(dimg.size());
        b->hw_wait_idle(b);
        check(b->pipe_tex_read(b, dst.t, 0, 0, 0, 0, dst.t.width, dst.t.height, got.data()), "blit target read");
        uint32_t bad = 0;
        for (uint32_t p = 0; p < ds.width * ds.height; ++p) {
            uint32_t dm = 0;
            const uint8_t* g = &got[size_t{p} * dbpp];
            const uint8_t* w = &arena[dof + size_t{p} * dbpp];
            if (P::fmt_is_integer(df)) dm = memcmp(g, w, dbpp) ? 2 : 0;
            else if (wf) { // one unit of the target's last place
                float a[4], e[4];
                gpu::sw::texel_unpack(df, g, a), gpu::sw::texel_unpack(df, w, e);
                for (uint32_t c = 0; c < P::fmt_info(df).comps; ++c)
                    if (a[c] != e[c]) { // filtered: the weights of the reference's fixed-point steps besides
                        const float u = std::fmax(ulp(df, c, e[c]), nearest ? 0.0f : std::fmax(std::fabs(e[c]), 1.0f) / 255.0f);
                        dm = std::max(dm, static_cast<uint32_t>(std::fabs(a[c] - e[c]) / u + 0.5f));
                    }
            } else if (df == PipeFmt::kR32G32B32A32Float || df == PipeFmt::kR32Float)
                for (uint32_t c = 0; c < dbpp / 4; ++c) {
                    float a, e;
                    memcpy(&a, g + 4 * c, 4), memcpy(&e, w + 4 * c, 4);
                    dm = std::max(dm, a == e ? 0u : static_cast<uint32_t>(std::fabs(a - e) * 255.0f) + 1);
                }
            else if (df == PipeFmt::kB5G6R5Unorm) {
                uint16_t a, e;
                memcpy(&a, g, 2), memcpy(&e, w, 2);
                dm = static_cast<uint32_t>(std::max({std::abs((a >> 11) - (e >> 11)), std::abs(((a >> 5) & 63) - ((e >> 5) & 63)),
                                                      std::abs((a & 31) - (e & 31))}));
            } else for (uint32_t c = 0; c < dbpp; ++c) dm = std::max(dm, static_cast<uint32_t>(std::abs(g[c] - w[c])));
            if (dm > 1 && !bad && getenv("SVGA_DRAW_DEBUG")) {
                printf("  pixel (%u,%u) got", p % ds.width, p / ds.width);
                for (uint32_t c = 0; c < dbpp; ++c) printf(" %02x", g[c]);
                printf(" want");
                for (uint32_t c = 0; c < dbpp; ++c) printf(" %02x", w[c]);
                printf("\n");
            }
            bad += dm > 1, worst = std::max(worst, dm);
        }
        if (bad && getenv("SVGA_DRAW_DEBUG"))
            printf("blit %u: %u pixels differ: %ux%u+%u+%u of %ux%u level %u layer %u to %ux%u+%u+%u of %ux%u, fmt %u to %u, filter %u "
                   "mirror %u %u\n", n, bad, sr.w, sr.h, sr.x, sr.y, sw, sh, sl, slay, dr.w, dr.h, dr.x, dr.y, ds.width, ds.height,
                   static_cast<uint32_t>(sf), static_cast<uint32_t>(df), static_cast<uint32_t>(filter), mx, my);
        differ += bad, pixels += ds.width * ds.height;
        S::bo_give(d, src.bo), S::bo_give(d, dst.bo);
    }
    check(!differ, "blits: %u of %u pixels differ", differ, pixels);
    uint32_t fmts = 0;
    for (const auto& k : wide_fmts) for (bool f : k) fmts += f;
    check(int_blits < 18 || float_blits < std::size(kWide) || fmts == std::size(kWide) + 18, "%u of %zu GL 3.0 formats blitted",
          fmts, std::size(kWide) + 18);
    printf("%-12s %u blits of %u GL 3.0 formats\n", "dx-formats", wide_blits, fmts);
    printf("%-12s %u copies, %u drawn (from %u cube, %u cube array, %u 3D textures), %u of %u pixels differ, worst %u\n",
           "dx-blit", copies, drawn, targets[1], targets[2], targets[3], differ, pixels, worst);
}

// An integer target with blending asked for: GL blends no integer targets (GL 4.6 section 17.3.6), the FS's colour stays
void test_int_blend(fb::FbDev* b) {
    S::SvgaDev& d = S::dev(b);
    constexpr uint32_t W = 8, H = 4;
    P::Texture t;
    t.fmt = PipeFmt::kR8G8B8A8Uint, t.width = W, t.height = H, t.driver_layout = true;
    const uint64_t bytes = b->pipe_tex_size(b, t);
    S::SysBo* tbo = S::bo_take(d, static_cast<uint32_t>(bytes));
    S::SysBo* vbo = S::bo_take(d, 4096);
    t.mem = {tbo->off, bytes};
    std::vector<uint8_t> px(size_t{W} * H * 4, 7);
    check(b->pipe_tex_write(b, t, 0, 0, 0, 0, W, H, px.data()), "integer target written");
    const float v[12] = {-1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1}; // a triangle over the target
    check(b->pipe_write(b, vbo->off, v, sizeof(v)), "vertices written");
    SH::Module vs, fs;
    vs.stage = SH::Stage::kVertex, fs.stage = SH::Stage::kFragment;
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kPosition)), SH::isrc(vs.input(SH::Sem::kGeneric, 0)));
    fs.emit(SH::Op::kMov, SH::odst(fs.output(SH::Sem::kColor, 0)), SH::msrc(fs.imm_u(9, 40, 200, 3)));
    P::State st;
    st.vs = b->pipe_shader_create(b, vs), st.fs = b->pipe_shader_create(b, fs), st.vs_ir = &vs, st.fs_ir = &fs;
    st.ncolor = 1;
    P::Surface& c = st.color[0];
    c.mem = t.mem, c.width = W, c.height = H, c.fmt = t.fmt, c.tex_width = W, c.tex_height = H;
    st.vb[0].mem = {vbo->off, sizeof(v)}, st.vb[0].stride = 16;
    st.nattrib = 1, st.attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0};
    st.vp = {0, 0, static_cast<float>(W), static_cast<float>(H), 0, 1};
    st.blend[0].enable = true, st.blend[0].dst_rgb = st.blend[0].dst_a = abi::PipeBlendFactor::kOne;
    P::Draw dr;
    dr.prim = abi::PipePrim::kTriangles, dr.count = 3;
    check(st.vs && st.fs && b->pipe_draw(b, st, dr), "draw to an integer target");
    b->hw_wait_idle(b);
    check(b->pipe_tex_read(b, t, 0, 0, 0, 0, W, H, px.data()), "integer target read");
    uint32_t bad = 0;
    for (uint32_t p = 0; p < W * H; ++p) bad += px[4 * p] != 9 || px[4 * p + 1] != 40 || px[4 * p + 2] != 200 || px[4 * p + 3] != 3;
    check(!bad, "%u pixels of an integer target blended", bad);
    b->pipe_shader_destroy(b, st.vs), b->pipe_shader_destroy(b, st.fs);
    S::bo_give(d, tbo), S::bo_give(d, vbo);
}

// A layered target (a 2D array of three layers): cleared whole, cleared through a colour mask by rectangles on each
// layer, drawn by a GS that sends each triangle to the layer of its primitive id, then without a GS (layer 0)
void test_gs_layers(fb::FbDev* b) {
    S::SvgaDev& d = S::dev(b);
    constexpr uint32_t W = 16, H = 8, L = 3, kBpp = 4;
    P::Texture t;
    t.fmt = PipeFmt::kR8G8B8A8Unorm, t.target = abi::PipeTexTarget::k2DArray, t.width = W, t.height = H, t.depth = L;
    t.driver_layout = true;
    const uint64_t bytes = b->pipe_tex_size(b, t);
    S::SysBo* tbo = S::bo_take(d, static_cast<uint32_t>(bytes));
    S::SysBo* vbo = S::bo_take(d, 4096);
    t.mem = {tbo->off, bytes};
    const size_t layer_bytes = size_t{W} * H * kBpp;
    std::vector<uint8_t> ref(layer_bytes * L + 64);
    std::mt19937 rng(77);
    for (uint32_t l = 0; l < L; ++l) {
        for (size_t q = 0; q < layer_bytes; ++q) ref[l * layer_bytes + q] = static_cast<uint8_t>(rng());
        check(b->pipe_tex_write(b, t, 0, l, 0, 0, W, H, &ref[l * layer_bytes]), "layer %u written", l);
    }
    // Three triangles over the target, one colour each
    const float v[] = {-1, -1, 0, 1, 1, 0, 0, 1,   1, -1, 0, 1, 1, 0, 0, 1,   -1, 1, 0, 1, 1, 0, 0, 1,
                       -1, -1, 0, 1, 0, 1, 0, 1,   1, 1, 0, 1, 0, 1, 0, 1,    1, -1, 0, 1, 0, 1, 0, 1,
                       -0.5f, -1, 0, 1, 0, 0, 1, 1, 1, 0.5f, 0, 1, 0, 0, 1, 1, -1, 1, 0, 1, 0, 0, 1, 1};
    check(b->pipe_write(b, vbo->off, v, sizeof(v)), "vertices written");
    SH::Module vs, fs;
    vs.stage = SH::Stage::kVertex, fs.stage = SH::Stage::kFragment;
    const uint32_t ip = vs.input(SH::Sem::kGeneric, 0), ic = vs.input(SH::Sem::kGeneric, 1);
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kPosition)), SH::isrc(ip));
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kGeneric, 0)), SH::isrc(ic));
    fs.emit(SH::Op::kMov, SH::odst(fs.output(SH::Sem::kColor, 0)), SH::isrc(fs.input(SH::Sem::kGeneric, 0)));
    const SH::Module gs = make_gs(SH::GsPrim::kTriangles, 0, vs, true);
    P::State st, rs;
    st.vs = b->pipe_shader_create(b, vs), st.fs = b->pipe_shader_create(b, fs), st.gs = b->pipe_shader_create(b, gs);
    check(st.vs && st.fs && st.gs, "shaders of the layered draws");
    st.vs_ir = rs.vs_ir = &vs, st.fs_ir = rs.fs_ir = &fs, st.gs_ir = rs.gs_ir = &gs;
    st.ncolor = rs.ncolor = 1;
    P::Surface& c = st.color[0];
    c.mem = t.mem, c.width = W, c.height = H, c.fmt = t.fmt, c.target = t.target, c.tex_width = W, c.tex_height = H;
    c.depth = L, c.layers = L;
    P::Surface& rc = rs.color[0];
    rc.mem = {0, layer_bytes * L}, rc.width = W, rc.height = H, rc.pitch = W * kBpp, rc.fmt = t.fmt, rc.layers = L;
    rc.layer_stride = layer_bytes;
    for (P::State* s : {&st, &rs}) {
        s->nattrib = 2, s->attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0}, s->attrib[1] = {1, 0, PipeFmt::kR32G32B32A32Float, 16};
        s->vb[0].stride = 32, s->vp = {0, 0, static_cast<float>(W), static_cast<float>(H), 0, 1};
    }
    st.vb[0].mem = {vbo->off, sizeof(v)};
    const size_t vat = ref.size();
    ref.insert(ref.end(), reinterpret_cast<const uint8_t*>(v), reinterpret_cast<const uint8_t*>(v) + sizeof(v));
    rs.vb[0].mem = {vat, sizeof(v)};
    auto ref_clear = [&](const P::Clear& cl) { // the software pipe clears one layer of a view
        P::State one = rs;
        one.color[0].layers = 1;
        for (uint32_t l = 0; l < L; ++l) {
            one.color[0].mem.vram = l * layer_bytes;
            check(gpu::sw::sw_pipe_clear(ref.data(), ref.size(), one, cl), "reference clear of layer %u", l);
        }
    };
    P::Clear cl;
    cl.mask = abi::kPipeClearColor;
    for (int k = 0; k < 4; ++k) cl.color[k] = 0.25f * static_cast<float>(k);
    check(b->pipe_clear(b, st, cl), "layered clear");
    ref_clear(cl);
    st.blend[0].color_mask = rs.blend[0].color_mask = 0x5; // by rectangles
    for (int k = 0; k < 4; ++k) cl.color[k] = 1.0f - 0.2f * static_cast<float>(k);
    check(b->pipe_clear(b, st, cl), "layered clear through a colour mask");
    ref_clear(cl);
    st.blend[0].color_mask = rs.blend[0].color_mask = 0xf;
    P::Draw dr;
    dr.prim = abi::PipePrim::kTriangles, dr.count = 9;
    check(b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr), "layered draw by a GS");
    check(gpu::sw::sw_pipe_draw(ref.data(), ref.size(), rs, dr, nullptr, nullptr), "reference of the layered draw");
    b->pipe_shader_destroy(b, st.gs);
    st.gs = nullptr, st.gs_ir = rs.gs_ir = nullptr;
    dr.first = 6, dr.count = 3;
    check(b->pipe_draw(b, st, dr), "draw to a layered target without a GS");
    check(gpu::sw::sw_pipe_draw(ref.data(), ref.size(), rs, dr, nullptr, nullptr), "reference of the draw to layer 0");
    b->hw_wait_idle(b);
    std::vector<uint8_t> got(layer_bytes);
    for (uint32_t l = 0; l < L; ++l) {
        check(b->pipe_tex_read(b, t, 0, l, 0, 0, W, H, got.data()), "layer %u read", l);
        uint32_t bad = 0;
        for (size_t q = 0; q < layer_bytes; ++q) bad += got[q] != ref[l * layer_bytes + q];
        check(!bad, "layer %u: %u bytes of the layered target differ", l, bad);
    }
    b->pipe_shader_destroy(b, st.vs), b->pipe_shader_destroy(b, st.fs);
    S::bo_give(d, tbo), S::bo_give(d, vbo);
}

// Wide lines of the driver's GS with steep depth and values along them, corners off the sub-pixel grid: the GS takes
// each corner's t, depth and values where the rasteriser snaps it, as the reference does (GL 4.6 equation 14.5)
void test_line_corners(fb::FbDev* b) {
    S::SvgaDev& d = S::dev(b);
    constexpr uint32_t W = 24, H = 40, kBpp = 16;
    P::Texture t;
    t.fmt = PipeFmt::kR32G32B32A32Float, t.width = W, t.height = H, t.driver_layout = true;
    const uint64_t cbytes = b->pipe_tex_size(b, t), zbytes = b->pipe_zs_size(b, PipeFmt::kZ32Float, W, H, 1);
    S::SysBo* tbo = S::bo_take(d, static_cast<uint32_t>(cbytes));
    S::SysBo* zbo = S::bo_take(d, static_cast<uint32_t>(zbytes));
    S::SysBo* vbo = S::bo_take(d, 4096);
    t.mem = {tbo->off, cbytes};
    // window ends (x, y, z) and clip w: y major with a slight slope, the second line in perspective
    const float ends[2][2][4] = {{{5.3172f, 3.4113f, 0.05f, 1}, {9.1291f, 35.7347f, 0.975f, 1}},
                                 {{17.6123f, 36.2071f, 0.93f, 1}, {13.4519f, 2.8833f, 0.11f, 3}}};
    std::vector<float> v;
    for (const auto& line : ends)
        for (int e = 0; e < 2; ++e) {
            const float* w = line[e];
            const float x = 2 * w[0] / W - 1, y = 2 * w[1] / H - 1, z = 2 * w[2] - 1;
            v.insert(v.end(), {x * w[3], y * w[3], z * w[3], w[3], static_cast<float>(e), 1.0f - static_cast<float>(e), 0.5f, 1});
        }
    check(b->pipe_write(b, vbo->off, v.data(), v.size() * 4), "vertices written");
    SH::Module vs, fs;
    vs.stage = SH::Stage::kVertex, fs.stage = SH::Stage::kFragment;
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kPosition)), SH::isrc(vs.input(SH::Sem::kGeneric, 0)));
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kGeneric, 0)), SH::isrc(vs.input(SH::Sem::kGeneric, 1)));
    fs.emit(SH::Op::kMov, SH::odst(fs.output(SH::Sem::kColor, 0)), SH::isrc(fs.input(SH::Sem::kGeneric, 0)));
    P::State st, rs;
    st.vs = b->pipe_shader_create(b, vs), st.fs = b->pipe_shader_create(b, fs);
    check(st.vs && st.fs, "shaders of the wide lines");
    st.vs_ir = rs.vs_ir = &vs, st.fs_ir = rs.fs_ir = &fs;
    st.ncolor = rs.ncolor = 1;
    const size_t cb = size_t{W} * H * kBpp, zb = size_t{W} * H * 4;
    std::vector<uint8_t> ref(cb + zb);
    P::Surface& c = st.color[0];
    c.mem = t.mem, c.width = c.tex_width = W, c.height = c.tex_height = H, c.fmt = t.fmt;
    P::Surface& rc = rs.color[0];
    rc.mem = {0, cb}, rc.width = W, rc.height = H, rc.pitch = W * kBpp, rc.fmt = t.fmt;
    st.zs.mem = {zbo->off, zbytes}, st.zs.width = W, st.zs.height = H, st.zs.fmt = PipeFmt::kZ32Float, st.zs.driver_zs = true;
    rs.zs.mem = {cb, zb}, rs.zs.width = W, rs.zs.height = H, rs.zs.fmt = PipeFmt::kZ32Float, rs.zs.pitch = W * 4;
    for (P::State* q : {&st, &rs}) {
        q->nattrib = 2, q->attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0}, q->attrib[1] = {1, 0, PipeFmt::kR32G32B32A32Float, 16};
        q->vb[0].stride = 32, q->vp = {0, 0, static_cast<float>(W), static_cast<float>(H), 0, 1};
        q->ds.depth_test = q->ds.depth_write = true, q->ds.depth_func = abi::PipeCompare::kAlways;
        q->rs.line_width = 2.9f, q->rs.cull = abi::PipeCull::kNone;
    }
    st.vb[0].mem = {vbo->off, v.size() * 4};
    const size_t vat = ref.size();
    ref.insert(ref.end(), reinterpret_cast<const uint8_t*>(v.data()), reinterpret_cast<const uint8_t*>(v.data() + v.size()));
    rs.vb[0].mem = {vat, v.size() * 4};
    P::Clear cl;
    cl.mask = abi::kPipeClearColor | abi::kPipeClearDepth;
    cl.depth = 1;
    check(b->pipe_clear(b, st, cl) && gpu::sw::sw_pipe_clear(ref.data(), ref.size(), rs, cl), "targets of the wide lines cleared");
    P::Draw dr;
    dr.prim = abi::PipePrim::kLines, dr.count = 4;
    check(b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr), "wide lines");
    check(gpu::sw::sw_pipe_draw(ref.data(), ref.size(), rs, dr, nullptr, nullptr), "reference of the wide lines");
    b->hw_wait_idle(b);
    std::vector<float> got(size_t{W} * H * 4);
    check(b->pipe_tex_read(b, t, 0, 0, 0, 0, W, H, got.data()) && S::bo_cpu_read(d, *zbo), "wide lines read");
    // a corner a 1/512 pixel elsewhere moves depth and values by up to 7e-5 here
    uint32_t bad = 0, drawn = 0;
    for (uint32_t q = 0; q < W * H; ++q) {
        float zg, zr, cr[4];
        memcpy(&zg, zbo->cpu + q * 4, 4), memcpy(&zr, &ref[cb + q * 4], 4), memcpy(cr, &ref[q * kBpp], kBpp);
        bool off = std::fabs(zg - zr) > 4e-6f;
        for (int k = 0; k < 4; ++k) off |= std::fabs(got[q * 4 + k] - cr[k]) > 4e-6f;
        bad += off, drawn += zr != 1.0f;
    }
    check(!bad && drawn > 150, "wide lines: %u of %u drawn pixels apart in depth or values", bad, drawn);
    b->pipe_shader_destroy(b, st.vs), b->pipe_shader_destroy(b, st.fs);
    S::bo_give(d, tbo), S::bo_give(d, zbo), S::bo_give(d, vbo);
}

// Points without sprite rules (GL 2.1 section 3.4.1): widths 1.25 to 6 from the VS at random centres, with GL's y along
// and against the rows, and the vertices of triangles in polygon mode point, every byte as the reference's
void test_point_grid(fb::FbDev* b) {
    S::SvgaDev& d = S::dev(b);
    constexpr uint32_t W = 64, H = 32, kBpp = 4, N = 48;
    P::Texture t;
    t.fmt = PipeFmt::kR8G8B8A8Unorm, t.width = W, t.height = H, t.driver_layout = true;
    const uint64_t bytes = b->pipe_tex_size(b, t);
    S::SysBo* tbo = S::bo_take(d, static_cast<uint32_t>(bytes));
    S::SysBo* vbo = S::bo_take(d, N * 32);
    t.mem = {tbo->off, bytes};
    const size_t tb = size_t{W} * H * kBpp;
    static constexpr float kWidths[] = {1.25f, 1.5f, 2.0f, 2.4f, 2.5f, 3.0f, 3.5f, 4.0f, 5.2f, 6.0f};
    std::mt19937 rng(4711);
    std::vector<float> v;
    for (uint32_t i = 0; i < N; ++i) { // centres on pixel edges and centres, or off them by more than a sub-pixel
        float x, y;
        if (i % 3 == 0) x = static_cast<float>(2 + rng() % (2 * W - 8)) * 0.5f, y = static_cast<float>(2 + rng() % (2 * H - 8)) * 0.5f;
        else do x = frand(rng, 2.0f, W - 2.0f), y = frand(rng, 2.0f, H - 2.0f);
            while (std::fabs(x * 2 - std::round(x * 2)) < 0.01f || std::fabs(y * 2 - std::round(y * 2)) < 0.01f);
        v.insert(v.end(), {x / W * 2 - 1, y / H * 2 - 1, 0, 1, kWidths[i % 10], 0, 0, 1});
    }
    check(b->pipe_write(b, vbo->off, v.data(), v.size() * 4), "vertices written");
    SH::Module vs, fs;
    vs.stage = SH::Stage::kVertex, fs.stage = SH::Stage::kFragment;
    const uint32_t ip = vs.input(SH::Sem::kGeneric, 0), is = vs.input(SH::Sem::kGeneric, 1);
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kPosition)), SH::isrc(ip));
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kPointSize, 0, 1)), SH::isrc(is));
    fs.emit(SH::Op::kMov, SH::odst(fs.output(SH::Sem::kColor, 0)), SH::msrc(fs.imm_f(0.2f, 0.9f, 0.4f, 1.0f)));
    P::State st, rs;
    st.vs = b->pipe_shader_create(b, vs), st.fs = b->pipe_shader_create(b, fs);
    check(st.vs && st.fs, "shaders of the points");
    st.vs_ir = rs.vs_ir = &vs, st.fs_ir = rs.fs_ir = &fs;
    st.ncolor = rs.ncolor = 1;
    P::Surface& c = st.color[0];
    c.mem = t.mem, c.width = W, c.height = H, c.fmt = t.fmt, c.tex_width = W, c.tex_height = H;
    P::Surface& rc = rs.color[0];
    rc.mem = {0, tb}, rc.width = W, rc.height = H, rc.pitch = W * kBpp, rc.fmt = t.fmt;
    std::vector<uint8_t> ref(tb), got(tb);
    const size_t vat = ref.size();
    ref.insert(ref.end(), reinterpret_cast<const uint8_t*>(v.data()), reinterpret_cast<const uint8_t*>(v.data() + v.size()));
    for (P::State* s : {&st, &rs}) {
        s->nattrib = 2, s->attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0}, s->attrib[1] = {1, 0, PipeFmt::kR32G32B32A32Float, 16};
        s->vb[0].stride = 32, s->vp = {0, 0, static_cast<float>(W), static_cast<float>(H), 0, 1};
        s->rs.flags = abi::kPipeRsProgPointSize | abi::kPipeRsFrontCcw;
    }
    st.vb[0].mem = {vbo->off, v.size() * 4}, rs.vb[0].mem = {vat, v.size() * 4};
    for (uint32_t pass = 0; pass < 4; ++pass) {
        const bool lower = pass & 1, tris = pass & 2;
        for (P::State* s : {&st, &rs}) {
            s->rs.flags = (s->rs.flags & ~abi::kPipeRsWindowLowerLeft) | (lower ? abi::kPipeRsWindowLowerLeft : 0u);
            s->rs.poly_front = s->rs.poly_back = tris ? abi::PipePolyMode::kPoint : abi::PipePolyMode::kFill;
        }
        P::Clear cl;
        cl.mask = abi::kPipeClearColor;
        check(b->pipe_clear(b, st, cl), "clear of the point target");
        check(gpu::sw::sw_pipe_clear(ref.data(), ref.size(), rs, cl), "reference clear of the point target");
        P::Draw dr;
        dr.prim = tris ? abi::PipePrim::kTriangles : abi::PipePrim::kPoints, dr.count = N;
        check(b->pipe_draw(b, st, dr), "points without sprites (pass %u)", pass);
        check(gpu::sw::sw_pipe_draw(ref.data(), ref.size(), rs, dr, nullptr, nullptr), "reference of the points (pass %u)", pass);
        b->hw_wait_idle(b);
        check(b->pipe_tex_read(b, t, 0, 0, 0, 0, W, H, got.data()), "point target read");
        uint32_t bad = 0;
        for (size_t q = 0; q < tb; ++q) bad += got[q] != ref[q];
        check(!bad, "points without sprites, %s, GL's y %s the rows: %u bytes differ", tris ? "polygon mode point" : "points",
              lower ? "against" : "along", bad);
    }
    b->pipe_shader_destroy(b, st.vs), b->pipe_shader_destroy(b, st.fs);
    S::bo_give(d, tbo), S::bo_give(d, vbo);
}

// Cube maps without seamless filtering: a mipmapped cube map, and a cube array with SM4.1, sampled by tex, txb, txl and
// txd in the FS and tex in the VS over directions through all faces (each a fifth of the target), every byte within 2
// of the reference
void test_cube_faces(fb::FbDev* b) {
    S::SvgaDev& d = S::dev(b);
    constexpr uint32_t kOps = 5, W = 32, kQ = 32, H = kOps * kQ, kSize = 64, kLevels = 7, kBpp = 4;
    const size_t tbytes = size_t{W} * H * kBpp;
    // Direction (and cube) at the corners of each fifth: x, y and z major of both signs, cubes beyond the last
    const float v[] = {-1, -1, 0, 1, -1.2f, -1.0f, 0.8f, -0.4f,  3, -1, 0, 1, 3.8f, -0.4f, -2.6f, 3.2f,
                       -1, 3, 0, 1, -0.4f, 3.8f, -2.0f, 6.2f};
    std::mt19937 rng(91);
    for (const bool arr : {false, true}) {
        if (arr && !S::px(d).sm41) continue;
        P::Texture t;
        t.fmt = PipeFmt::kR8G8B8A8Unorm, t.target = arr ? abi::PipeTexTarget::kCubeArray : abi::PipeTexTarget::kCube;
        t.width = t.height = kSize, t.depth = arr ? 18 : 6, t.levels = kLevels, t.driver_layout = true;
        const uint64_t bytes = b->pipe_tex_size(b, t);
        S::SysBo* xbo = S::bo_take(d, static_cast<uint32_t>(bytes));
        S::SysBo* rbo = S::bo_take(d, static_cast<uint32_t>(tbytes));
        S::SysBo* vbo = S::bo_take(d, 4096);
        check(xbo && rbo && vbo, "buffers of the cube faces test");
        if (!xbo || !rbo || !vbo) return;
        t.mem = {xbo->off, bytes};
        P::Texture r = t;
        r.driver_layout = false;
        const uint64_t rbytes = P::linear_size(t.fmt, t.target, kSize, kSize, t.depth, kLevels);
        std::vector<uint8_t> ref(tbytes + rbytes + sizeof(v));
        r.mem = {tbytes, rbytes};
        for (uint32_t l = 0; l < kLevels; ++l)
            for (uint32_t z = 0; z < t.depth; ++z) {
                const uint32_t lw = std::max(kSize >> l, 1u);
                std::vector<uint8_t> px(size_t{lw} * lw * kBpp);
                for (uint8_t& c : px) c = static_cast<uint8_t>(rng());
                check(b->pipe_tex_write(b, t, l, z, 0, 0, lw, lw, px.data()), "cube level %u layer %u written", l, z);
                memcpy(&ref[tbytes + P::linear_offset(r, l, z)], px.data(), px.size());
            }
        P::Texture ct;
        ct.fmt = PipeFmt::kR8G8B8A8Unorm, ct.width = W, ct.height = H, ct.driver_layout = true, ct.mem = {rbo->off, tbytes};
        std::vector<uint8_t> clear(tbytes, 0);
        check(b->pipe_tex_write(b, ct, 0, 0, 0, 0, W, H, clear.data()), "cube faces target cleared");
        check(b->pipe_write(b, vbo->off, v, sizeof(v)), "vertices written");
        memcpy(&ref[tbytes + rbytes], v, sizeof(v));
        const SH::TexTarget tg = arr ? SH::TexTarget::kCubeArray : SH::TexTarget::kCube;
        SH::Module vs, vt; // vt: the texel at the vertex's direction
        for (SH::Module* m : {&vs, &vt}) {
            m->stage = SH::Stage::kVertex;
            const uint32_t i1 = m->input(SH::Sem::kGeneric, 1), o0 = m->output(SH::Sem::kGeneric, 0);
            m->emit(SH::Op::kMov, SH::odst(m->output(SH::Sem::kPosition)), SH::isrc(m->input(SH::Sem::kGeneric, 0)));
            if (m == &vs) m->emit(SH::Op::kMov, SH::odst(o0), SH::isrc(i1));
            else {
                m->sampler(0, tg);
                SH::Inst& vi = m->emit(SH::Op::kTex, SH::odst(o0), SH::isrc(i1));
                vi.unit = 0, vi.target = tg;
            }
        }
        P::State st, rs;
        P::Sampler sm;
        sm.min = sm.mag = abi::PipeFilter::kLinear, sm.mip = abi::PipeMipFilter::kLinear, sm.cube_faces = true;
        sm.wrap[0] = abi::PipeWrap::kRepeat, sm.wrap[1] = abi::PipeWrap::kMirroredRepeat, sm.wrap[2] = abi::PipeWrap::kClampToEdge;
        st.tex[P::kStageFs][0] = st.tex[0][0] = {t, sm}, rs.tex[P::kStageFs][0] = rs.tex[0][0] = {r, sm};
        st.ncolor = rs.ncolor = 1;
        P::Surface& c = st.color[0];
        c.mem = ct.mem, c.width = W, c.height = H, c.fmt = ct.fmt, c.tex_width = W, c.tex_height = H;
        P::Surface& rc = rs.color[0];
        rc.mem = {0, tbytes}, rc.width = W, rc.height = H, rc.pitch = W * kBpp, rc.fmt = ct.fmt;
        for (P::State* s : {&st, &rs}) {
            s->nattrib = 2, s->attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0}, s->attrib[1] = {1, 0, PipeFmt::kR32G32B32A32Float, 16};
            s->vb[0].stride = 32;
        }
        st.vb[0].mem = {vbo->off, sizeof(v)}, rs.vb[0].mem = {tbytes + rbytes, sizeof(v)};
        for (uint32_t k = 0; k < kOps; ++k) {
            SH::Module fs;
            fs.stage = SH::Stage::kFragment;
            const uint32_t in = fs.input(SH::Sem::kGeneric, 0), o = fs.output(SH::Sem::kColor, 0), dx = fs.temp(), dy = fs.temp();
            SH::Inst* ti = nullptr;
            if (k < 4) fs.sampler(0, tg);
            if (k == 4) fs.emit(SH::Op::kMov, SH::odst(o), SH::isrc(in));
            else if (k == 0) ti = &fs.emit(SH::Op::kTex, SH::odst(o), SH::isrc(in));
            else if (k == 1) ti = &fs.emit(SH::Op::kTxb, SH::odst(o), SH::isrc(in), SH::msrc(fs.imm_f(0.7f, 0, 0, 0)));
            else if (k == 2) ti = &fs.emit(SH::Op::kTxl, SH::odst(o), SH::isrc(in), SH::msrc(fs.imm_f(1.6f, 0, 0, 0)));
            else if (k == 3) {
                fs.emit(SH::Op::kDdx, SH::rdst(dx), SH::isrc(in));
                fs.emit(SH::Op::kDdy, SH::rdst(dy), SH::isrc(in));
                fs.emit(SH::Op::kMul, SH::rdst(dy), SH::rsrc(dy), SH::msrc(fs.imm_f(3, 3, 3, 3)));
                ti = &fs.emit(SH::Op::kTxd, SH::odst(o), SH::isrc(in), SH::rsrc(dx), SH::rsrc(dy));
            }
            if (ti) ti->unit = 0, ti->target = tg;
            SH::Module& v0 = k == 4 ? vt : vs;
            st.vs = b->pipe_shader_create(b, v0), st.vs_ir = rs.vs_ir = &v0;
            st.fs = b->pipe_shader_create(b, fs), st.fs_ir = rs.fs_ir = &fs;
            st.vp = rs.vp = {0, static_cast<float>(k * kQ), static_cast<float>(W), static_cast<float>(kQ), 0, 1};
            P::Draw dr;
            dr.prim = abi::PipePrim::kTriangles, dr.count = 3;
            check(st.vs && st.fs && b->pipe_draw_supported(b, st, dr) && b->pipe_draw(b, st, dr), "cube faces draw %u", k);
            check(gpu::sw::sw_pipe_draw(ref.data(), ref.size(), rs, dr, nullptr, nullptr), "reference of cube faces draw %u", k);
            b->hw_wait_idle(b);
            b->pipe_shader_destroy(b, st.fs), b->pipe_shader_destroy(b, st.vs);
        }
        std::vector<uint8_t> got(tbytes);
        check(b->pipe_tex_read(b, ct, 0, 0, 0, 0, W, H, got.data()), "cube faces target read");
        for (uint32_t k = 0; k < kOps; ++k) {
            uint32_t bad = 0;
            for (size_t q = k * tbytes / kOps; q < (k + 1) * tbytes / kOps; ++q) bad += std::abs(int{got[q]} - int{ref[q]}) > 2;
            check(!bad, "%s faces by op %u: %u bytes apart", arr ? "cube array" : "cube map", k, bad);
        }
        S::bo_give(d, xbo), S::bo_give(d, rbo), S::bo_give(d, vbo);
    }
}

// hw_lines: the device offers line stipple and widths (V:159-161), else the driver's GS draws them. evict: bounds of
// state objects and shaders small enough for the driver to destroy and define them again all the time. msaa: SM4.1,
// CAP2_DX2 and 2x and 4x multisampling (V:326-328), every scene on multisampled targets
void test_draw(uint32_t seed, uint32_t scenes, bool hw_lines, bool evict = false, bool msaa = false) {
    std::mt19937 rng(seed * 7919u + 3 + hw_lines + 2 * evict + 4 * msaa);
    g_where = msaa ? "dx-msaa" : evict ? "dx-evict" : hw_lines ? "dx-draw-hw" : "dx-draw";
    svgaemu::Gb3dConfig gc;
    gc.queue_depth = 3;
    if (msaa) gc.cap2 |= 4u;
    g_gb.init(gc);
    if (msaa) { // and DXFMT_MULTISAMPLE (V:365) on every target format
        g_gb.devcaps[244] = g_gb.devcaps[245] = g_gb.devcaps[246] = 1;
        for (uint32_t i = 100; i < 257; ++i) g_gb.devcaps[i] |= g_gb.devcaps[i] & (4u | 8u) ? 1u << 9 : 0u;
    }
    if (hw_lines) {
        const float w = 6.0f, aw = 4.0f;
        g_gb.devcaps[88] = 1, memcpy(&g_gb.devcaps[89], &w, 4), memcpy(&g_gb.devcaps[90], &aw, 4);
    }
    g_gb.error = [](const std::string& s) { check(false, "%s", s.c_str()); };
    svgaemu::DxModel dx(g_gb);
    g_gb.dx = [&dx](uint32_t id, const uint32_t* w, uint32_t n, svgaemu::Gb3d::Context* c) { return dx.command(id, w, n, c); };
    fb::FbDev* b = open(dx_config());
    check(b && b->pipe_draw && b->pipe_shader_create, "pipe hooks");
    if (!b || !b->pipe_draw) return;
    constexpr uint32_t kObjMax = 3, kVarMax = 1; // a draw keeps what it uses: up to 6 more shaders
    S::Px& px = S::px(S::dev(b));
    if (evict) {
        for (uint32_t t = 0; t < S::kCoCount; ++t)
            if (S::Px::evictable(t)) px.obj_max[t] = kObjMax;
        px.obj_max[S::kCoSampler] = 1; // the second of a draw stays: its first is not destroyed for it
        px.var_max = kVarMax;
    }
    DrawStats ds;
    abi::PipeCaps caps{};
    b->pipe_caps(b, caps);
    check(caps.sample_counts == (msaa ? 7u : 1u), "sample counts 0x%x", caps.sample_counts);
    check(!(caps.features & abi::kPipeFeatTexMs) == !msaa, "multisampled textures in the caps");
    if (msaa) ds.ms_counts = caps.sample_counts;
    check(caps.max_clip_distances == 8, "%u clip distances, D3D10's 8", caps.max_clip_distances);
    // SVGA_CAPS_OUT=file: the caps of the SM4.1 device for gl_glsl_test caps
    if (const char* out = getenv("SVGA_CAPS_OUT"); out && msaa)
        check(write_caps_file(out, caps, [b](abi::PipeFmt f) { return b->pipe_fmt_caps(b, f); }), "caps written to %s", out);
    uint32_t stale = 0; // driver shaders listed without their variant
    for (uint32_t i = 0; i < scenes; ++i) {
        draw_scene(b, rng, ds);
        size_t live = 0;
        for (const S::Variant* v = px.vlru.oldest; v; v = v->newer) live += v->ex != nullptr;
        stale += px.expands.size() > live;
    }
    check(!stale && !ds.unstamped, "%u scenes with driver shaders destroyed but listed, %u shaders of draws not stamped",
          stale, ds.unstamped);
    if (msaa) {
        check((dx.ms_draws && dx.resolves) || scenes < 8, "multisampled draws and resolves");
        // Each draw with sample shading has an FS that runs per sample (two face passes and strips: more draws)
        check(dx.sample_draws >= ds.shaded, "%u of %u draws with sample shading per sample", dx.sample_draws, ds.shaded);
        printf("%-12s %u multisampled scenes (%u on a layer of an array), %u draws on them (%u shaded per sample), %u resolves "
               "(%u copies of the device)\n", "dx-msaa", ds.ms_scenes, ds.ms_layered, dx.ms_draws, dx.sample_draws, ds.resolves,
               dx.resolves);
    }
    check(dx.draws + ds.left_out >= ds.draws, "the model ran %u of %u draws", dx.draws, ds.draws);
    if (evict) {
        bool within = dx.most_shaders <= kVarMax + 6;
        for (uint32_t t = 0; t < S::kCoCount; ++t) within &= !S::Px::evictable(t) || dx.most[t] <= (t == S::kCoSampler ? 2 : kObjMax);
        check(((px.evicted && px.evicted_expands) || scenes < 8) && within, "%u evicted, at most %zu shaders, %zu blend, %zu depth, %zu rasterizer, %zu sampler states, "
              "%zu layouts", px.evicted, dx.most_shaders, dx.most[S::kCoBlendState], dx.most[S::kCoDepthStencil],
              dx.most[S::kCoRasterizerState], dx.most[S::kCoSampler], dx.most[S::kCoElementLayout]);
        // Least recently used first: of A, B and C, used again A, D takes B's place
        auto live = [&](uint32_t tag) {
            for (const S::Obj* o = px.lru[S::kCoBlendState].oldest; o; o = o->newer)
                if (o->w.size() == 26 && o->w[1] == tag) return true;
            return false;
        };
        uint32_t body[25] = {};
        auto get = [&](uint32_t tag) { body[0] = tag, ++px.stamp; return S::obj_get(S::dev(b), S::kCoBlendState, body, 25); };
        px.obj_max[S::kCoBlendState] = 3;
        get(0xa0000001), get(0xa0000002), get(0xa0000003), get(0xa0000001), get(0xa0000004);
        check(live(0xa0000001) && !live(0xa0000002) && live(0xa0000003) && live(0xa0000004), "least recently used state destroyed");
        printf("%-12s %u objects and shaders destroyed for others, at most %zu shaders and %zu samplers defined\n", "dx-evict",
               px.evicted, dx.most_shaders, dx.most[S::kCoSampler]);
    }
    if (!dx.decode_error.empty()) check(false, "decoder: %s", dx.decode_error.c_str());

    // Writes and copies between BOs and within one, in order with the device
    S::SvgaDev& dd = S::dev(b);
    S::SysBo* x = S::bo_take(dd, 3 * 4096 + 100);
    S::SysBo* y = S::bo_take(dd, 2 * 4096);
    std::vector<uint8_t> mx(x->bytes), my(y->bytes);
    for (uint8_t& v : mx) v = static_cast<uint8_t>(rng());
    for (uint8_t& v : my) v = static_cast<uint8_t>(rng());
    check(b->pipe_write(b, x->off, mx.data(), static_cast<uint32_t>(mx.size())) &&
              b->pipe_write(b, y->off, my.data(), static_cast<uint32_t>(my.size())), "writes");
    for (uint32_t k = 0; k < 40; ++k) {
        const bool same = rng() % 3 == 0;
        S::SysBo* to = same ? x : rng() % 2 ? x : y;
        S::SysBo* from = same ? x : to == x ? y : x;
        std::vector<uint8_t>& mt = to == x ? mx : my;
        std::vector<uint8_t>& mf = from == x ? mx : my;
        const uint32_t n = 1 + static_cast<uint32_t>(rng() % std::min(mt.size(), mf.size()) / 2);
        const uint32_t dof = static_cast<uint32_t>(rng() % (mt.size() - n + 1)), sof = static_cast<uint32_t>(rng() % (mf.size() - n + 1));
        check(b->pipe_copy(b, to->off + dof, from->off + sof, n), "copy of %u bytes%s", n, same ? " within one BO" : "");
        memmove(&mt[dof], &mf[sof], n);
        if (rng() % 4 == 0) {
            const uint32_t at = static_cast<uint32_t>(rng() % (mt.size() - 16));
            uint8_t w[16];
            for (uint8_t& v : w) v = static_cast<uint8_t>(rng());
            check(b->pipe_write(b, to->off + at, w, 16), "write after a copy");
            memcpy(&mt[at], w, 16);
        }
    }
    b->hw_wait_idle(b);
    check(S::bo_cpu_read(dd, *x) && S::bo_cpu_read(dd, *y) && memcmp(x->cpu, mx.data(), mx.size()) == 0 &&
              memcmp(y->cpu, my.data(), my.size()) == 0, "BOs after copies and writes");
    S::bo_give(dd, x), S::bo_give(dd, y);
    test_blits(b, rng, scenes);
    test_int_blend(b);
    test_gs_layers(b);
    if (!hw_lines) test_line_corners(b);
    test_point_grid(b);
    test_cube_faces(b);
    // Differences come from rounding where the D3D path computes the same values in another order (y flip, depth range,
    // vertex order of split primitives): edge pixels and depth ties
    const double rate = ds.pixels ? static_cast<double>(ds.differ) / ds.pixels : 0;
    check(rate < 0.0002, "%u of %u pixels differ", ds.differ, ds.pixels);
    check(!ds.strips_declined, "%u of %u stippled strips and loops declined", ds.strips_declined,
          ds.strips + ds.strips_declined);
    check((ds.so_draws && dx.so_appends && dx.query_ends) || scenes < 16, "stream output, appends and queries ran");
    printf("%-12s %u scenes with stream output (%u draws, %u appended, %u discarded, %u full), %u with queries (%u ended on the "
           "device), %llu of %llu samples apart\n", "dx-xfb", ds.so_scenes, ds.so_draws, ds.so_appends, ds.so_discards, ds.so_full,
           ds.query_scenes, dx.query_ends, static_cast<unsigned long long>(ds.samples_off), static_cast<unsigned long long>(ds.samples));
    printf("%-12s %u scenes with a buffer texture\n", "dx-texbuf", ds.tex_buffers);
    printf("%-12s %u unfilled draws filled: %u crossing a clip plane, %u quads or polygons\n", "dx-unfilled",
           ds.clip_edges + ds.poly_whole, ds.clip_edges, ds.poly_whole);
    printf("%-12s %u draws with a GL program's GS (%u on adjacency, %u writing a layer), %u declined\n", "dx-gs", ds.gs_draws,
           ds.gs_adj, ds.gs_layer, ds.gs_declined);
    check(ds.gs_draws || scenes < 16, "geometry shaders drawn");
    printf("%-12s %u scenes with a cube map without seamless filtering\n", "dx-faces", ds.cube_faces);
    check(ds.tex_buffers || scenes < 16, "buffer textures drawn");
    printf("%-12s %u scenes (%u exact), %u draws (%u by the driver's GS, %u in two face passes, %u stippled strips, %u with "
           "stream output), %u declined, %u clears, %u shaders decoded, %u of %u pixels differ (%u depth), worst %u\n",
           g_where.c_str(), ds.scenes, ds.exact_scenes, ds.draws, dx.gs_draws, ds.face_passes, ds.strips, dx.so_draws,
           ds.declined, ds.clears, dx.decoded, ds.differ, ds.pixels, ds.zdiffer, ds.worst);
    S::SvgaDev& d = S::dev(b);
    S::gb_fini(d);
    S::cb_fini(d);
}

// --- SM4 emitter against the decoder of the model: random vertex programs give the same outputs both ways ---

namespace IP = gpu::shader::interp;

struct RoundGen {
    std::mt19937& rng;
    SH::Module m;
    static constexpr uint32_t kF = 6, kI = 6; // float temps 0..5, integer temps 6..11
    uint32_t r(uint32_t n) { return static_cast<uint32_t>(rng() % n); }
    uint8_t swz() { return SH::swz(static_cast<uint8_t>(r(4)), static_cast<uint8_t>(r(4)), static_cast<uint8_t>(r(4)), static_cast<uint8_t>(r(4))); }
    uint8_t mask() { return static_cast<uint8_t>(1 + r(15)); }
    SH::Src fsrc() {
        SH::Src s;
        switch (r(5)) {
        case 0: s = SH::isrc(r(4), swz()); break;
        case 1: s = SH::csrc(0, r(4), swz()); break;
        case 2: s = SH::msrc(m.imm_f(frand(rng, -3, 3), frand(rng, -3, 3), static_cast<float>(r(5)), 0.5f), swz()); break;
        default: s = SH::rsrc(r(kF), swz()); break;
        }
        if (r(4) == 0) s = SH::neg(s);
        if (r(5) == 0) s = SH::abs(s);
        return s;
    }
    SH::Src isrc() {
        switch (r(4)) {
        case 0: return SH::msrc(m.imm_u(rng(), r(40), static_cast<uint32_t>(-static_cast<int32_t>(r(9))), 0x80000000u), swz());
        case 1: return SH::csrc(0, 4 + r(4), swz());
        default: return SH::rsrc(kF + r(kI), swz());
        }
    }
    // Bounded floats: no infinities, so no NaN either
    void clamp(uint32_t t, uint8_t mk) {
        const uint32_t lim = m.imm_f(1e4f, 1e4f, 1e4f, 1e4f);
        m.emit(SH::Op::kMin, SH::rdst(t, mk), SH::rsrc(t), SH::msrc(lim));
        m.emit(SH::Op::kMax, SH::rdst(t, mk), SH::rsrc(t), SH::neg(SH::msrc(lim)));
    }
    void inst() {
        using O = SH::Op;
        static constexpr O kFops[] = {O::kAdd, O::kMul, O::kMad, O::kMin, O::kMax, O::kFloor, O::kCeil, O::kFract, O::kTrunc,
                                      O::kRound, O::kSign, O::kDp2, O::kDp3, O::kDp4, O::kMov, O::kDiv, O::kSqrt, O::kSel};
        static constexpr O kIops[] = {O::kIAdd, O::kISub, O::kIMul, O::kINeg, O::kIAbs, O::kIMin, O::kIMax, O::kUMin, O::kUMax,
                                      O::kIDiv, O::kUDiv, O::kIMod, O::kUMod, O::kShl, O::kIShr, O::kUShr, O::kAnd, O::kOr,
                                      O::kXor, O::kNot, O::kILt, O::kIGe, O::kIEq, O::kINe, O::kULt, O::kUGe, O::kMov, O::kSel};
        static constexpr O kCmp[] = {O::kSlt, O::kSle, O::kSeq, O::kSne, O::kSge, O::kSgt};
        const uint8_t mk = mask();
        switch (r(11)) {
        case 0: case 1: case 2: case 3: { // float
            const O op = kFops[r(std::size(kFops))];
            const uint32_t t = r(kF);
            if (op == O::kDiv) { // by |y| + 1
                const uint32_t k = r(kF);
                m.emit(O::kAdd, SH::rdst(k, mk), SH::abs(fsrc()), SH::msrc(m.imm_f(1, 1, 1, 1)));
                m.emit(O::kDiv, SH::rdst(t, mk), fsrc(), SH::rsrc(k));
            } else if (op == O::kSqrt) m.emit(op, SH::rdst(t, mk), SH::abs(fsrc()));
            else if (op == O::kSel) m.emit(op, SH::rdst(t, mk), SH::rsrc(kF + r(kI), swz()), fsrc(), fsrc());
            else {
                const uint8_t ns = SH::op_info(op).srcs;
                m.emit(op, SH::rdst(t, mk), fsrc(), ns > 1 ? fsrc() : SH::Src{}, ns > 2 ? fsrc() : SH::Src{});
            }
            clamp(t, mk);
            break;
        }
        case 4: case 5: case 6: { // integer
            const O op = kIops[r(std::size(kIops))];
            if (op == O::kSel) m.emit(op, SH::rdst(kF + r(kI), mk), isrc(), isrc(), isrc());
            else m.emit(op, SH::rdst(kF + r(kI), mk), isrc(), SH::op_info(op).srcs > 1 ? isrc() : SH::Src{});
            break;
        }
        case 7: m.emit(kCmp[r(std::size(kCmp))], SH::rdst(kF + r(kI), mk), fsrc(), fsrc()); break;
        case 8: { // conversions
            const O op = r(4) == 0 ? O::kF2I : r(3) == 0 ? O::kF2U : r(2) ? O::kI2F : O::kU2F;
            if (op == O::kF2I || op == O::kF2U) m.emit(op, SH::rdst(kF + r(kI), mk), fsrc());
            else m.emit(op, SH::rdst(r(kF), mk), isrc()), void();
            break;
        }
        case 9: { // a temp array of 4 at an index from an integer temp, at times beyond it: reads 0, writes dropped
            const uint32_t k = kF + r(kI);
            m.emit(O::kAnd, SH::rdst(k, 1), SH::rsrc(k, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_u(7, 7, 7, 7)));
            if (r(2)) {
                SH::Dst d = SH::rdst(kF + kI + (r(2) ? 0 : r(4)), mk);
                d.rel = k, d.rel_comp = 0;
                m.emit(O::kMov, d, fsrc());
            } else {
                SH::Src a = SH::rsrc(kF + kI, swz());
                a.rel = k, a.rel_comp = 0;
                m.emit(O::kMov, SH::rdst(r(kF), mk), a);
            }
            break;
        }
        default: { // a constant read at an index from an integer temp, in the buffer
            const uint32_t k = kF + r(kI), t = r(kF);
            m.emit(O::kAnd, SH::rdst(k, 1), SH::rsrc(k, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_u(3, 3, 3, 3)));
            SH::Src s = SH::csrc(0, 0, swz());
            s.rel = k, s.rel_comp = 0;
            m.emit(O::kMov, SH::rdst(t, mk), s);
            break;
        }
        }
    }
    // printable form of a failing program
    void dump() {
        for (const SH::Inst& i : m.code) {
            printf("  %s.%x d%u:%u", SH::op_info(i.op).name, i.dst.mask, static_cast<uint32_t>(i.dst.file), i.dst.index);
            for (uint32_t k = 0; k < SH::op_info(i.op).srcs; ++k)
                printf(" %s%s%u:%u.%02x%s", i.src[k].neg ? "-" : "", i.src[k].abs ? "|" : "", static_cast<uint32_t>(i.src[k].file),
                       i.src[k].index, i.src[k].swizzle, i.src[k].rel != SH::kNoRel ? "[rel]" : "");
            printf("\n");
        }
    }
    void block(uint32_t depth, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t k = r(12);
            if (depth < 2 && k == 0) { // if / else
                m.emit(SH::Op::kIf, {}, SH::rsrc(kF + r(kI), SH::swz(0, 0, 0, 0)));
                block(depth + 1, 1 + r(4));
                if (r(2)) m.emit(SH::Op::kElse), block(depth + 1, 1 + r(4));
                m.emit(SH::Op::kEndIf);
            } else if (depth < 2 && k == 1) { // a counted loop with a conditional break or continue
                const uint32_t c = m.temp();
                m.emit(SH::Op::kMov, SH::rdst(c, 1), SH::msrc(m.imm_u(0, 0, 0, 0)));
                m.emit(SH::Op::kLoop);
                m.emit(SH::Op::kIAdd, SH::rdst(c, 1), SH::rsrc(c, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_u(1, 1, 1, 1)));
                m.emit(SH::Op::kIGe, SH::rdst(c, 2), SH::rsrc(c, SH::swz(0, 0, 0, 0)), SH::msrc(m.imm_u(1 + r(4), 0, 0, 0)));
                m.emit(SH::Op::kIf, {}, SH::rsrc(c, SH::swz(1, 1, 1, 1)));
                m.emit(SH::Op::kBreak);
                m.emit(SH::Op::kEndIf);
                block(depth + 1, 1 + r(4));
                if (r(3) == 0) {
                    m.emit(SH::Op::kIf, {}, SH::rsrc(kF + r(kI), SH::swz(0, 0, 0, 0)));
                    m.emit(SH::Op::kCont);
                    m.emit(SH::Op::kEndIf);
                    block(depth + 1, 1);
                }
                m.emit(SH::Op::kEndLoop);
            } else inst();
        }
    }
    bool build() {
        m.stage = SH::Stage::kVertex;
        for (uint8_t i = 0; i < 4; ++i) m.input(SH::Sem::kGeneric, i);
        m.cbuf(0, 8);
        m.temp(kF + kI + 4);
        m.array(kF + kI, 4);
        for (uint32_t t = 0; t < 4; ++t) m.emit(SH::Op::kMov, SH::rdst(kF + kI + t), SH::isrc(t, swz()));
        for (uint32_t t = 0; t < kF; ++t) m.emit(SH::Op::kMov, SH::rdst(t), SH::isrc(t % 4));
        for (uint32_t t = 0; t < kI; ++t) m.emit(SH::Op::kF2I, SH::rdst(kF + t), SH::isrc(t % 4, swz()));
        block(0, 6 + r(20));
        const uint32_t pos = m.output(SH::Sem::kPosition);
        m.emit(SH::Op::kMov, SH::odst(pos), SH::rsrc(r(kF)));
        for (uint8_t g = 0; g < 4; ++g) {
            const uint32_t o = m.output(SH::Sem::kGeneric, static_cast<uint8_t>(g * 3 + r(3)));
            m.emit(SH::Op::kMov, SH::odst(o), SH::rsrc(g < 2 ? r(kF) : kF + r(kI)));
        }
        return !m.failed();
    }
};

void test_sm4_round(uint32_t seed, uint32_t count) {
    g_where = "sm4-round";
    std::mt19937 rng(seed * 31u + 17);
    uint32_t ok = 0, emitted = 0, bad = 0;
    for (uint32_t n = 0; n < count; ++n) {
        RoundGen gen{rng, {}};
        const char* err = nullptr;
        if (!gen.build() || !SH::validate(gen.m, &err)) { check(false, "generated module: %s", err ? err : "?"); continue; }
        S::Sm4Key key;
        S::sm4_key_init(key);
        key.sm41 = rng() % 2;
        gpu::Vec<uint32_t> tok;
        if (const char* e = S::sm4_emit(gen.m, key, tok)) { check(false, "emit: %s", e); continue; }
        ++emitted;
        SH::Module dm;
        if (const char* e = svgaemu::sm4::decode(tok.data(), tok.size(), dm)) { check(false, "decode: %s", e); continue; }
        // Inputs, the test's constants and the driver's (y and z as they are, no clip distances)
        float in[4][4][4];
        uint32_t cb[32];
        for (auto& a : in) for (auto& b2 : a) for (float& v : b2) v = frand(rng, -4, 4);
        for (uint32_t k = 0; k < 16; ++k) { const float f = frand(rng, -4, 4); memcpy(&cb[k], &f, 4); }
        for (uint32_t k = 16; k < 32; ++k) cb[k] = rng() % 3 ? rng() % 64 : static_cast<uint32_t>(rng());
        float drv[S::kSm4DriverVec4s * 4] = {1, 1, 1, 0}; // scales 1, biases 0
        auto run = [&](const SH::Module& mod, bool decoded, std::vector<uint32_t>& out, IP::Program*& prog) {
            prog = IP::create(mod);
            if (!prog) return false;
            IP::Machine mc;
            mc.bind(prog);
            mc.set_cbuf(0, reinterpret_cast<const uint8_t*>(cb), sizeof(cb));
            if (decoded) mc.set_cbuf(S::kSm4DriverCb, reinterpret_cast<const uint8_t*>(drv), sizeof(drv));
            for (uint32_t i = 0; i < mod.inputs.size(); ++i) {
                const uint32_t src = decoded ? mod.inputs[i].index : i; // the emitter's register is the input's index
                for (uint32_t c = 0; c < 4; ++c)
                    for (uint32_t l = 0; l < 4; ++l) mc.in(i)->v[c][l] = __builtin_bit_cast(uint32_t, in[src < 4 ? src : 0][c][l]);
            }
            mc.run(0xf, false);
            out.assign(gen.m.outputs.size() * 16, 0);
            for (uint32_t o = 0; o < gen.m.outputs.size(); ++o) {
                const SH::Io& io = gen.m.outputs[o];
                const uint32_t at = !decoded ? o : io.sem == SH::Sem::kPosition ? IP::find_output(prog, SH::Sem::kPosition, 0)
                                                                                : IP::find_output(prog, SH::Sem::kGeneric, static_cast<uint8_t>(o));
                if (at == ~0u) return false;
                for (uint32_t c = 0; c < 4; ++c)
                    for (uint32_t l = 0; l < 4; ++l) out[(o * 4 + c) * 4 + l] = mc.out(at)->v[c][l];
            }
            return true;
        };
        std::vector<uint32_t> a, b2;
        IP::Program *pa = nullptr, *pb = nullptr;
        const bool ra = run(gen.m, false, a, pa), rb = run(dm, true, b2, pb);
        if (pa) IP::destroy(pa);
        if (pb) IP::destroy(pb);
        bool same = ra && rb;
        for (size_t k = 0; same && k < a.size(); ++k)
            same = a[k] == b2[k] || ((a[k] | b2[k]) == 0x80000000u && k < 16); // the position's z may lose a negative zero
        if (same) ++ok;
        else if (++bad <= 3) {
            for (size_t k = 0; ra && rb && k < a.size(); ++k)
                if (a[k] != b2[k]) {
                    printf("sm4-round program %u: output %zu comp %zu lane %zu: IR %08x, SM4 %08x\n", n, k / 16, k / 4 % 4, k % 4, a[k], b2[k]);
                    break;
                }
            if (getenv("SVGA_ROUND_DUMP")) gen.dump();
        }
    }
    check(bad == 0 && emitted == count, "%u of %u programs differ, %u emitted", bad, count, emitted);
    printf("%-12s %u random programs, %u the same\n", "sm4-round", count, ok);
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t ops = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 400;
    const uint32_t seed = argc > 2 ? static_cast<uint32_t>(atoi(argv[2])) : 1;
    // SVGA_DRAW_PHASE=dx-draw, dx-draw-hw, dx-evict or dx-msaa: that one alone, up to the scene SVGA_DRAW_SCENE
    if (const char* ph = getenv("SVGA_DRAW_PHASE")) {
        const std::string p = ph;
        const char* only = getenv("SVGA_DRAW_SCENE");
        const uint32_t n = p == "dx-draw" ? ops / 4 : ops / 16;
        test_draw(seed, only ? std::min<uint32_t>(n, static_cast<uint32_t>(strtoul(only, nullptr, 10)) + 1) : n, p == "dx-draw-hw",
                  p == "dx-evict", p == "dx-msaa");
        printf("[svga] SUMMARY: %u checks, %u failed\n", g_checks, g_failed);
        return g_failed ? 1 : 0;
    }
    for (const Case& c : all_cases()) run_case(c, ops, seed);
    g_where = "svga-id-1";
    Config old;
    old.name = "svga-id-1", old.versions = 1;
    check(open(old) == nullptr, "a device without SVGA_ID_2 taken");
    test_3d(seed);
    test_sm4_round(seed, ops);
    test_draw(seed, ops / 4, false);
    test_draw(seed, ops / 16, true);
    test_draw(seed, ops / 16, false, true);
    test_draw(seed, ops / 16, false, false, true);
    printf("[svga] SUMMARY: %u checks, %u failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
