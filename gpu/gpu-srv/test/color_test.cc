// Host test: colour buffers in the driver's layout. A mock driver really tiles them in memory; every command runs on a
// tiled buffer and on a linear one with the same pixels, whatever the driver declines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mock_kernel.h"
#include "core/util/sw_pipe.h"
#include <algorithm>
#include <atomic>
#include <cstdarg>

namespace P = gpu::pipe;
using abi::Fmt2d;
using abi::GpuCmdOp;
using abi::kPipeNone;

namespace {

int g_pass, g_fail;
bool check(bool ok, const char* fmt, ...) {
    if (ok) return ++g_pass, true;
    if (++g_fail <= 30) {
        va_list ap;
        va_start(ap, fmt);
        printf("FAIL "), vprintf(fmt, ap), printf("\n");
        va_end(ap);
    }
    return false;
}

uint64_t g_seed = 1;
uint32_t rnd(uint32_t n) {
    g_seed = g_seed * 6364136223846793005ull + 1442695040888963407ull;
    return n ? static_cast<uint32_t>(g_seed >> 33) % n : 0;
}
bool one_in(uint32_t n) { return !rnd(n); }

// --- the card ---

constexpr size_t kVram = 24u << 20, kScratch = 8u << 20, kSys = 24u << 20, kSysAt = kVram + kScratch;
constexpr uint32_t kW = 320, kH = 200, kPitch = 1280, kPrivate = 8192;
std::vector<uint32_t> g_vram((kSysAt + kSys) / 4);
fb::FbDev g_card;
uint8_t* at(uint64_t off) { return reinterpret_cast<uint8_t*>(g_vram.data()) + off; }

// X: 512 bytes by 8 rows. Y: columns of 16 bytes by 32 rows. Bit 6 is swizzled as with two memory channels.
constexpr uint32_t kX = 1, kY = 2;
uint64_t tile_at(uint32_t tiling, uint32_t pitch, uint64_t x, uint64_t y) {
    uint64_t a = tiling == kX ? y / 8 * (uint64_t{pitch} * 8) + x / 512 * 4096 + y % 8 * 512 + x % 512
                              : y / 32 * (uint64_t{pitch} * 32) + x / 128 * 4096 + x % 128 / 16 * 512 + y % 32 * 16 + x % 16;
    return a ^ ((a >> 9 ^ a >> 10) & 1) << 6;
}

enum : uint32_t { kEngine = 1, kPipe = 2, kBlit = 4, kView = 8 };
uint32_t g_off, g_flaky, g_declined; // hooks that always and sometimes decline; those that did
uint32_t g_fills, g_copies2d, g_monos, g_tiled_draws, g_tiled_blits, g_views, g_reads;
uint64_t g_fence;
bool g_no_clear;
bool declines(uint32_t what) {
    const bool no = (g_off & what) || ((g_flaky & what) && one_in(2));
    if (no) g_declined |= what;
    return no;
}

const GemBo* tiled_bo(uint64_t off) {
    for (const GemBo& b : g_gem_bos)
        if (b.used && b.color.tiling && off >= b.vram_off && off < b.vram_off + b.alloc_sz) return &b;
    return nullptr;
}
// Hooks that take an offset never see a tiled buffer.
void plain(uint64_t off, uint64_t bytes, const char* hook) {
    for (const GemBo& b : g_gem_bos)
        if (b.used && b.color.tiling && off < b.vram_off + b.alloc_sz && b.vram_off < off + bytes) return void(check(false, "%s on a tiled buffer", hook));
}
void known(const fb::ColorSurf& s, const char* hook) {
    const GemBo* b = tiled_bo(s.vram_off);
    check(b && b->color.vram_off == s.vram_off && b->color.pitch == s.pitch && b->color.tiling == s.tiling && b->color.bytes == s.bytes &&
          b->color.width == s.width && b->color.height == s.height && !(s.vram_off % s.align), "%s: not the buffer that was made", hook);
}

uint32_t pixel_bytes(abi::PipeFmt f) { return P::fmt_info(f).bytes; }
uint8_t* byte_of(const fb::ColorSurf& s, uint64_t x, uint64_t y) {
    return at(s.vram_off + (s.tiling ? tile_at(s.tiling, s.pitch, x, y) : y * s.pitch + x));
}

// Tiled surfaces of a pipe call, linear in scratch memory while the software pipe runs
struct Linear {
    struct Item {
        fb::ColorSurf s;
        uint64_t off;
        bool out;
    };
    std::vector<Item> items;
    uint64_t next = kVram;
    void take(P::Mem& mem, uint32_t& pitch, uint32_t& tiling, abi::PipeFmt fmt, uint32_t w, uint32_t h, bool out, const char* what) {
        if (!tiling) {
            if (mem.size) plain(mem.vram, mem.size, what);
            return;
        }
        fb::ColorSurf s;
        s.vram_off = mem.vram, s.fmt = fmt, s.width = w, s.height = h, s.tiling = tiling, s.pitch = pitch, s.bytes = mem.size;
        const GemBo* b = tiled_bo(mem.vram);
        s.align = b ? b->color.align : 1;
        known(s, what);
        const uint32_t row = w * pixel_bytes(fmt), lp = (row + 255) & ~255u;
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < row; ++x) *at(next + uint64_t{y} * lp + x) = *byte_of(s, x, y);
        items.push_back({s, next, out});
        mem = {next, uint64_t{lp} * h}, pitch = lp, tiling = 0;
        next += (mem.size + 4095) & ~uint64_t{4095};
        if (next > kVram + kScratch) printf("scratch\n"), abort();
    }
    void take(P::Surface& s, bool out, const char* what) {
        if (s.valid()) take(s.mem, s.pitch, s.tiling, s.fmt, s.width, s.height, out, what);
    }
    void take(P::Texture& t, const char* what) {
        if (t.fmt != abi::PipeFmt::kNone) take(t.mem, t.pitch, t.tiling, t.fmt, t.width, t.height, false, what);
    }
    ~Linear() {
        for (const Item& i : items) {
            const uint32_t row = i.s.width * pixel_bytes(i.s.fmt), lp = (row + 255) & ~255u;
            for (uint32_t y = 0; i.out && y < i.s.height; ++y)
                for (uint32_t x = 0; x < row; ++x) *byte_of(i.s, x, y) = *at(i.off + uint64_t{y} * lp + x);
        }
    }
};

bool card_draw(fb::FbDev*, P::State& st, const P::Draw& d) {
    auto s = std::make_unique<P::State>(st);
    Linear l;
    for (uint32_t i = 0; i < s->ncolor; ++i) g_tiled_draws += s->color[i].tiling != 0, l.take(s->color[i], true, "a draw");
    for (P::TexBinding& b : s->tex[1]) g_tiled_draws += b.tex.tiling != 0, l.take(b.tex, "a texture");
    return gpu::sw::sw_pipe_draw(at(0), kSysAt + kSys, *s, d, nullptr, nullptr);
}
bool card_clear(fb::FbDev*, P::State& st, const P::Clear& c) {
    if (g_no_clear) return false;
    auto s = std::make_unique<P::State>(st);
    Linear l;
    for (uint32_t i = 0; i < s->ncolor; ++i) l.take(s->color[i], true, "a clear");
    return gpu::sw::sw_pipe_clear(at(0), kSysAt + kSys, *s, c);
}
bool card_blit(fb::FbDev*, const P::Surface& d, const P::Rect& dr, const P::Surface& s, const P::Rect& sr, abi::PipeFilter f, bool mx, bool my) {
    if (mx || my || declines(kBlit)) return false;
    g_tiled_blits += d.tiling || s.tiling;
    P::Surface ds = d, ss = s;
    Linear l;
    l.take(ss, false, "the source of a blit"), l.take(ds, true, "a blit");
    return gpu::sw::sw_pipe_blit(at(0), kSysAt + kSys, ds, dr, ss, sr, f);
}

bool card_layout(fb::FbDev*, fb::ColorSurf& s) {
    check(s.use & abi::kTexUseTarget, "a layout is only for buffers with a hint");
    check(s.width && s.height && !s.vram_off && pixel_bytes(s.fmt), "what color_layout gets");
    const bool shown = s.use & abi::kTexUseScanout;
    const uint32_t tw = shown ? 512 : 128, th = shown ? 8 : 32;
    s.tiling = shown ? kX : kY, s.shows = shown && pixel_bytes(s.fmt) == 4;
    s.pitch = (s.width * pixel_bytes(s.fmt) + tw - 1) / tw * tw + tw; // a tile more than needed
    s.align = shown ? 65536 : 8192;
    s.bytes = uint64_t{s.pitch} * ((s.height + th - 1) / th * th) + kPrivate;
    return true;
}

// System pages behind video memory, zeroed and anywhere that color_layout's alignment allows
struct SysPages { uint64_t off, bytes; };
std::vector<SysPages> g_sys;
uint32_t g_sys_takes;
bool card_sys_take(fb::FbDev* d, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    uint64_t to = kSysAt;
    for (const SysPages& p : g_sys) // in order of their offsets
        if (to + bytes > p.off) to = (p.off + p.bytes + 8191) & ~uint64_t{8191};
        else break;
    if (to + bytes > kSysAt + kSys) return false;
    g_sys.insert(std::find_if(g_sys.begin(), g_sys.end(), [&](const SysPages& p) { return p.off > to; }), {to, bytes});
    d->sys_used += bytes, ++g_sys_takes;
    return memset(at(to), 0, bytes), off = to, cpu = at(to), true;
}
void card_sys_give(fb::FbDev* d, uint64_t off) {
    const auto p = std::find_if(g_sys.begin(), g_sys.end(), [&](const SysPages& x) { return x.off == off; });
    if (check(p != g_sys.end(), "system pages given back twice")) d->sys_used -= p->bytes, g_sys.erase(p);
}

struct Display {
    bool tiled = false;
    fb::ColorSurf s;
    uint32_t off = 0, shows = 0;
} g_display;

std::vector<uint8_t> g_stage;
uint32_t g_stage_pitch;
P::Rect g_stage_r;
bool g_open, g_lose_in_read;
constexpr size_t kMargin = 64;

uint32_t g_cut_views; // views within one tile of FbDev::view_tile_w
bool card_begin(fb::FbDev* d, const fb::ColorSurf& s, const P::Rect& r, bool keep, fb::CpuRows& out) {
    known(s, "color_cpu_begin"), check(!g_open, "a second view");
    check(r.w && r.h && r.x + r.w <= s.width && r.y + r.h <= s.height, "the rectangle of a view: %u %u %u %u", r.x, r.y, r.w, r.h);
    const uint32_t pb = pixel_bytes(s.fmt), tw = d->view_tile_w, th = d->view_tile_h;
    if (tw && !(tw % pb) && !(tw / pb & 1)) { // gpu-srv cuts its views at the tiles of formats with whole, even tiles
        const bool one = r.x * pb / tw == ((r.x + r.w) * pb - 1) / tw && r.y / th == (r.y + r.h - 1) / th;
        g_cut_views += one, check(one, "a view across tiles of %u bytes by %u rows: %u %u %u %u", tw, th, r.x, r.y, r.w, r.h);
    }
    if (declines(kView) || (keep && g_card.hw_lost)) return false;
    const uint32_t b = pixel_bytes(s.fmt), row = r.w * b;
    g_open = true, g_stage_r = r, g_stage_pitch = (row + 4 * kMargin) & ~63u, ++g_views;
    g_stage.assign(size_t{g_stage_pitch} * r.h + 2 * kMargin, 0xa5);
    for (uint32_t y = 0; keep && y < r.h; ++y)
        for (uint32_t x = 0; x < row; ++x) g_stage[kMargin + size_t{y} * g_stage_pitch + x] = *byte_of(s, r.x * b + x, r.y + y);
    return out = {&g_stage[kMargin], g_stage_pitch}, true;
}
void card_end(fb::FbDev*, const fb::ColorSurf& s, const P::Rect& r, bool written) {
    known(s, "color_cpu_end");
    check(g_open && !memcmp(&r, &g_stage_r, sizeof(r)), "the end of another view"), g_open = false;
    const uint32_t b = pixel_bytes(s.fmt), row = r.w * b;
    bool outside = false;
    for (size_t i = 0; i < g_stage.size(); ++i) {
        const size_t k = i - kMargin;
        if ((i < kMargin || k % g_stage_pitch >= row || k / g_stage_pitch >= r.h) && g_stage[i] != 0xa5) outside = true;
    }
    check(!outside, "the CPU wrote outside of its view");
    for (uint32_t y = 0; written && y < r.h; ++y)
        for (uint32_t x = 0; x < row; ++x) *byte_of(s, r.x * b + x, r.y + y) = g_stage[kMargin + size_t{y} * g_stage_pitch + x];
}

bool card_read(fb::FbDev*, const fb::ColorSurf& s, const P::Rect& r, uint8_t* out, uint32_t pitch) {
    known(s, "color_read"), check(!g_open, "a read within a view");
    const uint32_t b = pixel_bytes(s.fmt), row = r.w * b;
    check(r.w && r.h && r.x + r.w <= s.width && r.y + r.h <= s.height && pitch >= row && pitch < row + 4, "the rectangle of color_read");
    if (g_lose_in_read) g_card.hw_lost = true;
    const bool fails = declines(kView) || g_card.hw_lost; // in the middle
    for (uint32_t y = 0; y < (fails ? r.h / 2 : r.h); ++y)
        for (uint32_t x = 0; x < row; ++x) out[size_t{y} * pitch + x] = fails ? 0x5a : *byte_of(s, r.x * b + x, r.y + y);
    return g_reads += !fails, !fails;
}

bool card_2d(fb::FbDev*, const fb::ColorOp& op) {
    check(op.dst && (op.dst->tiling || (op.src && op.src->tiling)), "color_2d without a tiled surface");
    if (op.dst->tiling) known(*op.dst, "color_2d"); else plain(op.dst->vram_off, op.dst->bytes, "a linear surface of color_2d");
    if (op.src) {
        if (op.src->tiling) known(*op.src, "color_2d"); else plain(op.src->vram_off, op.src->bytes, "a linear surface of color_2d");
        check(op.sx + op.w <= op.src->width && op.sy + op.h <= op.src->height, "the source rectangle");
    }
    check(op.w && op.h && op.x + op.w <= op.dst->width && op.y + op.h <= op.dst->height, "the rectangle of color_2d");
    if (declines(kEngine)) return false;
    const uint32_t b = op.bytes, row = op.w * b;
    std::vector<uint8_t> px(size_t{row} * op.h);
    auto put = [&](size_t i, uint32_t v) { for (uint32_t k = 0; k < b; ++k) px[i * b + k] = static_cast<uint8_t>(v >> 8 * k); };
    if (op.kind == fb::ColorOpKind::kFill) {
        ++g_fills;
        for (size_t i = 0; i < size_t{op.w} * op.h; ++i) put(i, op.pixel);
    } else if (op.kind == fb::ColorOpKind::kCopy) {
        ++g_copies2d;
        for (uint32_t y = 0; y < op.h; ++y)
            for (uint32_t x = 0; x < row; ++x) px[size_t{y} * row + x] = *byte_of(*op.src, op.sx * b + x, op.sy + y);
    } else {
        ++g_monos;
        check(!(op.w & 7) && op.bits_len >= size_t{op.w / 8} * op.h, "the bits of a mono operation");
        for (uint32_t y = 0; y < op.h; ++y)
            for (uint32_t x = 0; x < op.w; ++x)
                put(size_t{y} * op.w + x, op.bits[size_t{y} * (op.w / 8) + x / 8] >> (7 - x % 8) & 1 ? op.pixel : op.back);
    }
    for (uint32_t y = 0; y < op.h; ++y)
        for (uint32_t x = 0; x < row; ++x) *byte_of(*op.dst, op.x * b + x, op.y + y) = px[size_t{y} * row + x];
    return true;
}

// --- a client ---

struct Client {
    uint32_t pid, shm;
    explicit Client(uint32_t p) : pid(p), shm(100 + p) { mock::g_kernel.shm[shm].resize(2u << 20); }
    uint8_t* mem() { return mock::g_kernel.shm[shm].data(); }
    int32_t post(abi::OpCode op, uint32_t len, const char* file = "/dev/dri/card0", uint64_t off = 0) {
        mock::Request r;
        mock::g_kernel.post(r, pid, op, len ? shm : 0, len, file, off);
        return mock::g_kernel.wait(r);
    }
    int32_t call(const abi::DrmReq& r) { return memcpy(mem(), &r, sizeof(r)), post(abi::OpCode::kWrite, sizeof(r)); }
    abi::DrmResp ask(const abi::DrmReq& r) {
        abi::DrmResp a{};
        (void)call(r), post(abi::OpCode::kRead, sizeof(a));
        return memcpy(&a, mem(), sizeof(a)), a;
    }
    abi::DrmResp create(uint32_t w, uint32_t h, uint32_t flags, uint32_t use = 0, Fmt2d fmt = Fmt2d::kNative) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = flags, r.width = w, r.height = h, r.x = use, r.fmt = static_cast<uint32_t>(fmt);
        return ask(r);
    }
    uint32_t make(uint32_t w, uint32_t h, uint32_t flags, uint32_t use = 0, Fmt2d fmt = Fmt2d::kNative) {
        const abi::DrmResp a = create(w, h, flags, use, fmt);
        check(!a.status && a.handle, "create %ux%u flags %x", w, h, flags);
        return a.handle;
    }
    void close(uint32_t h) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemClose), r.handle = h;
        check(call(r) >= 0, "gem close");
    }
    int32_t submit(GpuCmdOp op, std::vector<uint32_t> cmd) {
        cmd.insert(cmd.begin(), static_cast<uint32_t>(op) | static_cast<uint32_t>(cmd.size() + 1) << 16);
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit), r.cs_bytes = static_cast<uint32_t>(cmd.size() * 4), r.cs_shm_id = shm, r.cs_shm_off = 4096;
        memcpy(mem() + 4096, cmd.data(), cmd.size() * 4);
        const int32_t n = call(r);
        abi::DrmResp a{};
        post(abi::OpCode::kRead, sizeof(a)), memcpy(&a, mem(), sizeof(a));
        return n < 0 ? n : a.status;
    }
    abi::DrmResp read(uint32_t h, const P::Rect& b, uint32_t flags, std::vector<uint32_t>& out) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kReadPixels), r.handle = h, r.flags = flags, r.x = b.x, r.y = b.y, r.width = b.w, r.height = b.h;
        r.cs_shm_id = shm, r.cs_shm_off = 4096;
        const abi::DrmResp a = ask(r);
        const auto* from = reinterpret_cast<const uint32_t*>(mem() + 4096);
        out.assign(from, from + (a.status ? 0 : a.size / 4));
        return a;
    }
    int32_t flip(uint32_t h) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kPageFlip), r.handle = h;
        return ask(r).status;
    }
    int32_t control(const char* s) { return strcpy(reinterpret_cast<char*>(mem()), s), post(abi::OpCode::kWrite, static_cast<uint32_t>(strlen(s)), "/dev/fb0/ctl"); }
    std::string status() {
        const int32_t n = post(abi::OpCode::kRead, 4000, "/dev/fb0/ctl");
        return n > 0 ? std::string(reinterpret_cast<char*>(mem()), static_cast<size_t>(n)) : std::string();
    }
    void leave() { post(abi::OpCode::kClose, 0); }
};

const GemBo& bo(uint32_t h) {
    for (const GemBo& b : g_gem_bos)
        if (b.used && b.handle == h) return b;
    printf("no buffer %u\n", h), abort();
}

// A private buffer is stable across vertex/index fetches. A command
// that writes any part of it, or a new allocation, needs a new version.
void read_versions() {
    const auto draw = g_card.pipe_draw;
    g_card.pipe_draw = nullptr;
    Client c{61};
    auto version = [&](uint32_t h) {
        gpusrv::BoView v;
        check(gpusrv::bo_view(&g_card, h, bo(h).owner, v, gpusrv::BoUse::kGeometry), "geometry view");
        return v.geometry_version;
    };
    const auto h = c.make(128, 1, abi::kGemFlagBuffer);
    const auto initial = version(h);
    check(initial && initial == version(h), "stable private geometry");
    check(c.submit(GpuCmdOp::kBufWrite, {h, 4, 4, 1234}) == 0, "modify geometry");
    const auto changed = version(h);
    check(changed && changed != initial, "buffer write revoked geometry");
    c.close(h);
    const auto next = version(c.make(128, 1, abi::kGemFlagBuffer));
    check(next && next != initial && next != changed, "allocation does not recycle geometry version");
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    r.flags = abi::kGemFlagTexture;
    r.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
    r.fmt = static_cast<uint32_t>(abi::PipeFmt::kR8G8B8A8Unorm);
    r.x = abi::kTexUseSampled;
    r.width = r.height = 32;
    r.levels = 2;
    auto texture = c.ask(r).handle;
    auto sampled = [&]() {
        gpusrv::BoView v;
        check(gpusrv::bo_view(&g_card, texture, bo(texture).owner, v, gpusrv::BoUse::kSampler), "sampled view");
        return v.tex.content_version;
    };
    const auto first = sampled();
    check(first && first == sampled(), "private texture survives sampler rebinding");
    check(c.submit(GpuCmdOp::kTexWrite, {texture, 0, 0, 2, 2, 1, 1, 0xdeadbeef}) == 0, "update one texel");
    const auto second = sampled();
    check(second && second != first && second == sampled(), "partial write revoked sampled version");
    check(c.submit(GpuCmdOp::kTexWrite, {texture, 1, 0, 3, 2, 1, 1, 0xcafebabe}) == 0, "update mip 1");
    const auto third = sampled();
    check(third && third != second, "subresource write revoked whole-image token");
    auto mip = [&]() {
        return c.submit(GpuCmdOp::kPipeBlit, {texture, 1, 0, 0, 0, 16, 16, texture, 0, 0, 0, 0, 32, 32, 1});
    };
    check(mip() == 0, "generate mip level");
    const auto fourth = sampled();
    check(fourth && fourth != third && fourth == sampled(), "blit renewed the private texture token");
    gpusrv::BoView target;
    check(gpusrv::bo_view(&g_card, texture, bo(texture).owner, target, gpusrv::BoUse::kRasterAttachment) &&
          !sampled(), "cached attachment disables texture versions");
    check(mip() == 0 && !sampled(), "blit cannot restore tracking through a writable alias");
    c.close(texture);
    texture = c.ask(r).handle;
    check(sampled() && sampled() != third, "new texture gets unique content token");
    // Simulate a client-mapped BO. Sharing through GEM import, in contrast,
    // retains one GemBo and invalidates the same token on every write.
    auto* mapped = gem_find(texture);
    mapped->shared = true;
    check(!sampled(), "shared texture must not expose a token");
    mapped->shared = false;
    c.close(texture);
    r.x |= abi::kTexUseTarget;
    texture = c.ask(r).handle;
    check(!sampled(), "writable target is not versioned");
    c.leave();
    g_card.pipe_draw = draw;
}

// Fixed-function drivers (draw_tris) take the layout as well; without a way to draw neither does
void fixed_layout() {
    const auto draw = g_card.pipe_draw;
    g_card.pipe_draw = nullptr;
    Client c{62};
    const uint32_t none = c.make(kW, kH, abi::kGemFlagVram, abi::kTexUseTarget | abi::kTexUseScanout);
    g_card.draw_tris = [](fb::FbDev*, const P::State&, const fb::tnl::Batch&) { return true; };
    const uint32_t fixed = c.make(kW, kH, abi::kGemFlagVram, abi::kTexUseTarget | abi::kTexUseScanout);
    check(!bo(none).color.tiling && bo(fixed).color.tiling == kX && bo(fixed).color.shows, "tiled buffers of a fixed-function driver");
    c.leave();
    g_card.draw_tris = nullptr, g_card.pipe_draw = draw;
}

fb::ColorSurf surf(const GemBo& b) {
    if (b.color.tiling) return b.color;
    fb::ColorSurf s;
    s.vram_off = b.vram_off, s.width = b.width, s.height = b.height, s.pitch = b.pitch;
    return s;
}
// Pixels in memory, without any help of the server
uint32_t peek(const GemBo& b, uint32_t x, uint32_t y) {
    uint32_t v = 0;
    for (uint32_t k = 0; k < b.bpp / 8; ++k) v |= uint32_t{*byte_of(surf(b), x * (b.bpp / 8) + k, y)} << 8 * k;
    return v;
}
void poke(const GemBo& b, uint32_t x, uint32_t y, uint32_t v) {
    for (uint32_t k = 0; k < b.bpp / 8; ++k) *byte_of(surf(b), x * (b.bpp / 8) + k, y) = static_cast<uint8_t>(v >> 8 * k);
}
// Nothing but pixels of the image was written: rows that take the buffer for a linear one show up here.
bool intact(const GemBo& b) {
    std::vector<bool> used(b.alloc_sz);
    for (uint32_t y = 0; y < b.height; ++y)
        for (uint32_t x = 0; x < b.width * (b.bpp / 8); ++x) used[tile_at(b.color.tiling, b.pitch, x, y)] = true;
    for (size_t i = 0; i < used.size(); ++i)
        if (!used[i] && *at(b.vram_off + i)) return false;
    return true;
}

// Fills video memory while it exists
struct Full {
    Client c{50};
    std::vector<uint32_t> all;
    explicit Full(bool fill = true) {
        const auto take = g_card.hw_sys_take;
        g_card.hw_sys_take = nullptr; // video memory only
        for (uint32_t side = 1024; fill && side >= 32; side /= 2)
            for (bool in = true; in;) all.push_back(c.make(side, side, abi::kGemFlagVram)), in = bo(all.back()).in_vram;
        g_card.hw_sys_take = take;
    }
    ~Full() { c.leave(); }
};

bool g_pairs_sys; // the tiled ones of new pairs get system pages
// The same surface twice: tiled and linear
struct Pair {
    uint32_t h[2] = {};
    uint32_t w = 0, ht = 0;
    Fmt2d fmt = Fmt2d::kArgb8888;
    bool tiled = false;
};
Pair make_pair(Client& c, uint32_t w, uint32_t h, uint32_t use, bool rgb565 = false) {
    Pair p;
    const uint32_t flags = abi::kGemFlagVram | (rgb565 ? abi::kGemFlagFmtRgb565 : 0u);
    p.w = w, p.ht = h, p.fmt = rgb565 ? Fmt2d::kRgb565 : Fmt2d::kArgb8888, p.tiled = true;
    {
        Full f(g_pairs_sys);
        p.h[0] = c.make(w, h, flags, use);
    }
    p.h[1] = c.make(w, h, flags);
    const GemBo &t = bo(p.h[0]), &l = bo(p.h[1]);
    check(t.color.tiling == (use & abi::kTexUseScanout && !t.sys ? kX : kY) && t.color.shows == (!t.sys && use & abi::kTexUseScanout && !rgb565) && !t.pixels && t.size == t.color.bytes && !(t.vram_off % t.color.align), "a tiled buffer");
    check(t.sys == g_pairs_sys, "in system pages or not");
    check(!l.color.tiling && l.pixels, "a buffer without a hint is linear");
    return p;
}
Pair make_2d(Client& c, uint32_t w, uint32_t h, Fmt2d fmt) {
    Pair p;
    p.w = w, p.ht = h, p.fmt = fmt;
    for (uint32_t& x : p.h) x = c.make(w, h, abi::kGemFlag2d | abi::kGemFlagVram, 0, fmt), check(!bo(x).color.tiling, "2D surfaces are linear");
    return p;
}
void noise(const Pair& p) {
    const GemBo &a = bo(p.h[0]), &b = bo(p.h[1]);
    const uint32_t bpp = a.bpp;
    for (uint32_t y = 0; y < p.ht; ++y)
        for (uint32_t x = 0; x < (bpp == 1 ? a.pitch : p.w); ++x) {
            uint32_t v = rnd(1u << 31) * 2 + rnd(2);
            if (bpp == 1) { *at(a.vram_off + uint64_t{y} * a.pitch + x) = *at(b.vram_off + uint64_t{y} * b.pitch + x) = static_cast<uint8_t>(v); continue; }
            if (p.fmt == Fmt2d::kArgb8888) { // premultiplied
                const uint32_t al = one_in(2) ? 255 : v >> 24;
                uint32_t o = al << 24;
                for (uint32_t k = 0; k < 24; k += 8) o |= (v >> k & 0xff) * al / 255 << k;
                v = o;
            }
            poke(a, x, y, v), poke(b, x, y, v);
        }
}
uint32_t apart(uint32_t a, uint32_t b, Fmt2d f) {
    uint32_t most = 0;
    auto field = [&](uint32_t at, uint32_t n) {
        const int d = static_cast<int>(a >> at & ((1u << n) - 1)) - static_cast<int>(b >> at & ((1u << n) - 1));
        most = std::max(most, static_cast<uint32_t>(d < 0 ? -d : d));
    };
    if (f == Fmt2d::kRgb565) field(0, 5), field(5, 6), field(11, 5);
    else for (uint32_t k = 0; k < 32; k += 8) field(k, 8);
    return most;
}
void same(const Pair& p, uint32_t tolerance, const char* what) {
    const GemBo &a = bo(p.h[0]), &b = bo(p.h[1]);
    if (a.bpp < 16) return;
    for (uint32_t y = 0; y < p.ht; ++y)
        for (uint32_t x = 0; x < p.w; ++x) {
            const uint32_t t = peek(a, x, y), l = peek(b, x, y);
            if (apart(t, l, p.fmt) <= tolerance) continue;
            check(false, "%s: pixel %u,%u of %ux%u is %08x, not %08x (off %x flaky %x)", what, x, y, p.w, p.ht, t, l, g_off, g_flaky);
            return;
        }
    ++g_pass;
    if (a.color.tiling) check(intact(a), "%s: written outside of the image (off %x flaky %x)", what, g_off, g_flaky);
}

// --- random commands ---

struct World {
    Client& c;
    std::vector<Pair> p; // 0: for flips, 1: target only, 2: 16 bits, 3: 2D surface
    Pair a1, a8;
    uint32_t buf[2];
};

void random_command(World& w) {
    const uint32_t di = rnd(4);
    const Pair d = w.p[di];
    uint32_t si = rnd(4);
    if (one_in(4)) si = di;
    const Pair s = w.p[si];
    noise(d), noise(s);
    g_declined = 0;
    auto i32 = [](int v) { return static_cast<uint32_t>(v); };
    auto near = [&](uint32_t n) { return static_cast<int>(rnd(n + 12)) - 6; };
    auto run = [&](const char* what, GpuCmdOp op, uint32_t tolerance, auto&& words) {
        const int32_t r0 = w.c.submit(op, words(0)), r1 = w.c.submit(op, words(1));
        if (r0 < 0 && r1 >= 0) { // nobody was left who could do it
            const bool all = (g_declined & (kView | kBlit)) == (kView | kBlit);
            check(all, "%s: %d on tiled, %d on linear (declined %x)", what, r0, r1, g_declined);
            for (uint32_t h : {d.h[0], s.h[0]}) if (bo(h).color.tiling) check(intact(bo(h)), "%s: a failed command wrote outside", what);
            return;
        }
        check((r0 < 0) == (r1 < 0), "%s: %d on tiled, %d on linear", what, r0, r1);
        same(d, tolerance, what);
        if (si != di) same(s, 0, "the source");
    };
    const uint32_t over = one_in(3) ? 200 : 0; // past the edge
    const uint32_t kind = rnd(11), x = rnd(d.w), y = rnd(d.ht), cw = 1 + rnd(d.w - x), ch = 1 + rnd(d.ht - y), rgb = rnd(1u << 24);
    switch (kind) {
    case 0: run("kFillRect", GpuCmdOp::kFillRect, 0, [&](int k) { return std::vector<uint32_t>{d.h[k], x, y, cw + over, ch + over, rgb}; }); break;
    case 1: {
        const uint32_t sx = rnd(s.w), sy = rnd(s.ht);
        run("kBlit2d", GpuCmdOp::kBlit2d, 1, [&](int k) { return std::vector<uint32_t>{d.h[k], s.h[k], x, y, sx, sy, cw, ch}; });
        break;
    }
    case 2: {
        const uint32_t mw = std::min((1 + rnd(5)) * 8, d.w & ~7u);
        if (!mw) return;
        std::vector<uint32_t> bits((mw / 8 * ch + 3) / 4);
        for (uint32_t& b : bits) b = rnd(1u << 31) * 2;
        const uint32_t mx = rnd(d.w - mw + 1), fg = rnd(1u << 24);
        run("kBlitMono1bpp", GpuCmdOp::kBlitMono1bpp, 1, [&](int k) {
            std::vector<uint32_t> v{d.h[k], mx, y, mw, ch, fg, rgb};
            return v.insert(v.end(), bits.begin(), bits.end()), v;
        });
        break;
    }
    case 3:
    case 4: {
        const bool src = !one_in(3), mask = one_in(4), plain_copy = one_in(2);
        const uint32_t op = plain_copy ? 1 : rnd(static_cast<uint32_t>(abi::CompOp::kCount)), n = 1 + rnd(4);
        const uint32_t color = plain_copy ? 0xffffffffu : 0xff000000u | rgb, scale = plain_copy ? 1 : 1 + rnd(2);
        std::vector<uint32_t> rects;
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t rw = 1 + rnd(d.w), rh = 1 + rnd(d.ht);
            for (int v : {near(d.w), near(d.ht), static_cast<int>(rw * scale), static_cast<int>(rh * scale)}) rects.push_back(i32(v));
            const bool mirror = !plain_copy && one_in(4);
            if (src) for (int v : {near(s.w) + (mirror ? static_cast<int>(rw) : 0), near(s.ht), mirror ? -static_cast<int>(rw) : static_cast<int>(rw), static_cast<int>(rh)}) rects.push_back(i32(v));
            if (mask) for (int v : {near(w.a8.w), near(w.a8.ht), static_cast<int>(rw), static_cast<int>(rh)}) rects.push_back(i32(v));
        }
        run("kComposite", GpuCmdOp::kComposite, 3, [&](int k) {
            std::vector<uint32_t> v{d.h[k], src ? s.h[k] : kPipeNone, mask ? w.a8.h[k] : kPipeNone, op, 0, 0, color, 0, 0, d.w, d.ht};
            return v.insert(v.end(), rects.begin(), rects.end()), v;
        });
        break;
    }
    case 5:
    case 6: { // a line of a terminal, or any glyphs
        const bool cells = one_in(2), back = cells || one_in(2), a8 = one_in(4);
        const Pair& atlas = a8 ? w.a8 : w.a1;
        const uint32_t fg = one_in(4) ? rnd(1u << 31) : 0xff000000u | rgb, bg = 0xff000000u | rnd(1u << 24), n = 1 + rnd(12);
        std::vector<uint32_t> g;
        g.push_back((i32(near(d.w)) & 0xffff) | i32(near(d.ht)) << 16), g.push_back(n), g.push_back(fg), g.push_back(bg);
        if (cells) for (uint32_t i = 0; i < n; i += 2) g.push_back(rnd(40) | rnd(40) << 16);
        else for (uint32_t i = 0; i < n; ++i) {
            const uint32_t gw = one_in(2) ? 8 : 1 + rnd(16), gh = 1 + rnd(8), ax = one_in(2) ? rnd(4) * 8 : rnd(32), ay = rnd(8);
            g.push_back(i * 8 | rnd(2) << 16), g.push_back(ax | ay << 16), g.push_back(gw | gh << 16);
        }
        run("kText", GpuCmdOp::kText, 2, [&](int k) {
            std::vector<uint32_t> v{d.h[k], atlas.h[k], (back ? abi::kTextBackground : 0u) | (cells ? abi::kTextCells : 0u), 0, 0, 0, d.w, d.ht, cells ? 8u | 8u << 16 : 0u};
            return v.insert(v.end(), g.begin(), g.end()), v;
        });
        break;
    }
    case 7: {
        const uint32_t row = cw * (bo(d.h[0]).bpp / 8);
        std::vector<uint32_t> data((size_t{row} * ch + 3) / 4);
        for (uint32_t& v : data) v = rnd(1u << 31) * 2 + rnd(2);
        run("kTexWrite", GpuCmdOp::kTexWrite, 0, [&](int k) {
            std::vector<uint32_t> v{d.h[k], 0, 0, x, y, cw, ch};
            return v.insert(v.end(), data.begin(), data.end()), v;
        });
        break;
    }
    case 8: { // between a buffer and a surface
        if (!d.tiled) return;
        const uint32_t b = bo(d.h[0]).bpp / 8, off = one_in(2) ? 0 : rnd(64) * 4, pitch = one_in(2) ? (cw * b + 255) & ~255u : cw * b + rnd(5) * 4;
        const bool to = one_in(2);
        for (uint32_t i = 0; i < bo(w.buf[0]).size; ++i) *at(bo(w.buf[0]).vram_off + i) = *at(bo(w.buf[1]).vram_off + i) = static_cast<uint8_t>(rnd(256));
        run(to ? "copy to a buffer" : "copy from a buffer", GpuCmdOp::kPipeCopyTexBuffer, 0, [&](int k) {
            return std::vector<uint32_t>{to ? abi::kPipeCopyToBuffer : 0u, d.h[k], 0, 0, x, y, cw, ch, 1, w.buf[k], off, pitch, 0};
        });
        bool equal = true;
        for (uint32_t r = 0; r < ch; ++r)
            equal &= !memcmp(at(bo(w.buf[0]).vram_off + off + uint64_t{r} * pitch), at(bo(w.buf[1]).vram_off + off + uint64_t{r} * pitch), cw * b);
        check(equal || (g_declined & (kView | kBlit)) == (kView | kBlit), "the buffer after a copy");
        break;
    }
    case 9: { // the pipe itself
        if (!d.tiled || !s.tiled || di == si || ((g_off | g_flaky) & kBlit)) return;
        const uint32_t sx = rnd(s.w), sy = rnd(s.ht), sw = 1 + rnd(s.w - sx), sh = 1 + rnd(s.ht - sy);
        run("kPipeBlit", GpuCmdOp::kPipeBlit, 1, [&](int k) { return std::vector<uint32_t>{d.h[k], 0, 0, x, y, cw, ch, s.h[k], 0, 0, sx, sy, sw, sh, 0}; });
        break;
    }
    default: {
        if (!d.tiled) return;
        float f[4] = {0.25f, 0.5f, static_cast<float>(rnd(256)) / 255.0f, 1.0f};
        uint32_t u[4];
        memcpy(u, f, sizeof(u));
        for (int k = 0; k < 2; ++k) check(w.c.submit(GpuCmdOp::kPipeSetTargets, {1, kPipeNone, 0, 0, d.h[k], 0, 0}) >= 0, "a target");
        for (int k = 0; k < 2; ++k) {
            check(w.c.submit(GpuCmdOp::kPipeSetTargets, {1, kPipeNone, 0, 0, d.h[k], 0, 0}) >= 0 &&
                  w.c.submit(GpuCmdOp::kPipeClear, {1, u[0], u[1], u[2], u[3], 0, 0}) >= 0, "a clear");
        }
        same(d, 0, "kPipeClear");
    }
    }
    // what the server reads back is what lies in memory
    const Pair& q = w.p[rnd(3)];
    const P::Rect r{rnd(q.w), rnd(q.ht), 1 + rnd(q.w), 1 + rnd(q.ht)};
    std::vector<uint32_t> a, b;
    const uint32_t flags = one_in(2) ? abi::kReadPixelsRaw : 0u;
    g_declined = 0;
    const abi::DrmResp ra = w.c.read(q.h[0], r, flags, a);
    const uint32_t declined = g_declined;
    for (uint32_t py = 0; py < q.ht; ++py)
        for (uint32_t px = 0; px < q.w; ++px) poke(bo(q.h[1]), px, py, peek(bo(q.h[0]), px, py));
    const abi::DrmResp rb = w.c.read(q.h[1], r, flags, b);
    if (ra.status) check((declined & (kView | kBlit)) == (kView | kBlit), "kReadPixels: %d", ra.status);
    else check(!rb.status && ra.width == rb.width && ra.height == rb.height && ra.size == rb.size && a == b, "kReadPixels of %ux%u, flags %x", ra.width, ra.height, flags);
}

void commands(uint32_t rounds) {
    Client c(10);
    const struct { uint32_t off, flaky; } modes[] = {
        {0, 0}, {kEngine, 0}, {kPipe, 0}, {kEngine | kPipe, 0}, {kEngine | kPipe | kView, 0}, {kView, 0}, {kBlit, 0}, {kEngine | kPipe | kBlit, 0},
        {0, kEngine}, {0, kEngine | kPipe}, {kPipe, kEngine | kView}, {0, kEngine | kPipe | kBlit | kView}, {kEngine | kPipe | kBlit | kView, 0}};
    for (uint32_t i = 0; i < rounds; ++i) {
        const auto& m = modes[i % (sizeof(modes) / sizeof(modes[0]))];
        g_off = 0, g_flaky = 0;
        World w{c, {}, {}, {}, {}};
        w.p.push_back(make_pair(c, 1 + rnd(150), 1 + rnd(90), abi::kTexUseTarget | abi::kTexUseScanout));
        w.p.push_back(make_pair(c, 1 + rnd(150), 1 + rnd(90), abi::kTexUseTarget));
        w.p.push_back(make_pair(c, 1 + rnd(150), 1 + rnd(90), abi::kTexUseTarget | abi::kTexUseScanout, true));
        w.p.push_back(make_2d(c, 1 + rnd(150), 1 + rnd(90), Fmt2d::kArgb8888));
        w.a1 = make_2d(c, 64, 32, Fmt2d::kA1), w.a8 = make_2d(c, 64, 32, Fmt2d::kA8);
        noise(w.a1), noise(w.a8);
        for (uint32_t& h : w.buf) h = c.make(150 * 4 * 2 * 90 + 4096, 1, abi::kGemFlagBuffer);
        g_off = m.off, g_flaky = m.flaky;
        for (int k = 0; k < 40; ++k) random_command(w);
        g_off = g_flaky = 0;

        const uint32_t t = w.p[0].h[0];
        check(c.submit(GpuCmdOp::kBufWrite, {t, 0, 4, 0xffffffff}) < 0 && c.submit(GpuCmdOp::kPipeCopyBuffer, {t, 0, w.buf[0], 0, 16}) < 0 &&
              c.submit(GpuCmdOp::kPipeCopyBuffer, {w.buf[0], 0, t, 0, 16}) < 0, "offsets into a tiled buffer are refused");
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kBufRead), r.handle = t, r.width = 16, r.cs_shm_id = c.shm, r.cs_shm_off = 4096;
        check(c.ask(r).status < 0, "also for kBufRead");
        for (const Pair& p : w.p) for (uint32_t h : p.h) c.close(h);
        for (uint32_t h : {w.a1.h[0], w.a1.h[1], w.a8.h[0], w.a8.h[1], w.buf[0], w.buf[1]}) c.close(h);
    }
    c.leave();
}

// --- who does it, and what is left ---

// The desktop may start before the driver enables its drawing pipe.
void scaled_composite() {
    Client c(63);
    const uint32_t dst = c.make(kW, kH, abi::kGemFlagVram), src = c.make(kW / 2, kH / 2, abi::kGemFlagVram);
    const std::vector<uint32_t> cmd{dst, src, kPipeNone, static_cast<uint32_t>(abi::CompOp::kSrc), 0, 0, 0xffffffff, 0, 0, kW, kH,
                                    0, 0, 320, 100, 0, 0, 160, 50, 0, 100, 320, 100, 0, 50, 160, 50};
    const auto draw = g_card.pipe_draw;
    const auto caps = g_card.pipe_caps;
    const auto supported = g_card.pipe_draw_supported;
    g_card.pipe_draw = nullptr, g_card.pipe_caps = nullptr;
    const auto sw = gpusrv::g_2d_sw;
    check(c.submit(GpuCmdOp::kComposite, cmd) >= 0 && gpusrv::g_2d_sw == sw + 1, "scale before pipe enable");
    g_card.pipe_draw = draw, g_card.pipe_caps = caps;
    g_card.pipe_draw_supported = [](fb::FbDev*, const P::State& st, const P::Draw& draw) {
        const auto& vb = st.vb[0];
        return draw.count == 12 && vb.stride && vb.mem.size == draw.count * vb.stride &&
               vb.mem.vram < kVram && vb.mem.size <= kVram - vb.mem.vram;
    };
    const auto hw = gpusrv::g_2d_hw;
    check(c.submit(GpuCmdOp::kComposite, cmd) >= 0 && gpusrv::g_2d_hw == hw + 1, "probe the bound vertices of both scaled rectangles");
    g_card.pipe_draw_supported = supported;
    c.leave();
}

void paths() {
    Client c(30);
    const uint32_t t = c.make(kW, kH, abi::kGemFlagVram, abi::kTexUseTarget | abi::kTexUseScanout), l = c.make(kW, kH, abi::kGemFlagVram);
    const uint32_t font = c.make(64, 32, abi::kGemFlag2d | abi::kGemFlagVram, 0, Fmt2d::kA1);
    check(bo(t).color.tiling == kX, "tiled");
    const std::vector<uint32_t> fill{t, 3, 5, 70, 60, 0x123456}, copy{t, l, 8, 9, 10, 11, 100, 50};
    const std::vector<uint32_t> line{t, font, abi::kTextBackground | abi::kTextCells, 0, 0, 0, kW, kH, 8 | 8 << 16, 16 | 16 << 16, 4, 0xff00ff00, 0xff000080, 1 | 2 << 16, 3 | 4 << 16};
    const uint32_t f = g_fills, p = g_copies2d, m = g_monos, d = g_tiled_draws, b = g_tiled_blits, v = g_views;
    check(c.submit(GpuCmdOp::kFillRect, fill) >= 0 && c.submit(GpuCmdOp::kBlit2d, copy) >= 0 && c.submit(GpuCmdOp::kText, line) >= 0, "2D commands");
    check(g_fills == f + 1 && g_copies2d == p + 1 && g_monos == m + 1 && g_tiled_draws == d && g_tiled_blits == b && g_views == v,
          "the 2D engine comes first, a line of text is one operation");
    const std::vector<uint32_t> over{t, l, kPipeNone, static_cast<uint32_t>(abi::CompOp::kSrc), 0, 0, 0xffffffff, 0, 0, kW, kH, 5, 6, 50, 40, 7, 8, 50, 40};
    check(c.submit(GpuCmdOp::kComposite, over) >= 0 && g_copies2d == p + 2 && g_tiled_draws == d && g_tiled_blits == b, "also for a plain kComposite");
    g_off = kEngine;
    check(c.submit(GpuCmdOp::kFillRect, fill) >= 0 && c.submit(GpuCmdOp::kBlit2d, copy) >= 0 && c.submit(GpuCmdOp::kText, line) >= 0, "2D commands without it");
    check(g_tiled_draws + g_tiled_blits >= d + b + 3 && g_views == v, "then the pipe, not the CPU");

    // Software does not stand in for the pipe on tiles
    const GemBo& x = bo(t);
    std::vector<uint8_t> was(at(x.vram_off), at(x.vram_off) + x.alloc_sz);
    g_off = 0, g_no_clear = true;
    check(c.submit(GpuCmdOp::kPipeSetTargets, {1, kPipeNone, 0, 0, t, 0, 0}) >= 0 && c.submit(GpuCmdOp::kPipeClear, {1, 0x3f800000, 0, 0, 0, 0, 0}) < 0, "a clear that the driver declines");
    // A native clear can share the preceding draw batch only by opt-in.
    // The command stream must still retire the work at its boundary.
    static unsigned drains, before_clear;
    g_card.pipe_raster_flush = [](fb::FbDev*, bool) { ++drains; return true; };
    g_card.pipe_clear = [](fb::FbDev*, P::State&, const P::Clear&) { before_clear = drains; return true; };
    g_card.pipe_native_only = true;
    for (bool batch : {false, true}) {
        g_card.pipe_batch_clear = batch;
        check(c.submit(GpuCmdOp::kPipeSetTargets, {1, kPipeNone, 0, 0, t, 0, 0}) >= 0, "bind before native clear");
        drains = 0, before_clear = ~0u;
        check(c.submit(GpuCmdOp::kPipeClear, {1, 0, 0, 0, 0, 0, 0}) >= 0 &&
              (batch ? before_clear == 0 : before_clear > 0) && drains > before_clear, "native clear ordering");
    }
    g_card.pipe_native_only = g_card.pipe_batch_clear = false;
    g_card.pipe_clear = card_clear, g_card.pipe_raster_flush = nullptr;
    g_no_clear = false, g_off = kBlit;
    check(c.submit(GpuCmdOp::kPipeBlit, {t, 0, 0, 0, 0, 100, 100, l, 0, 0, 0, 0, 100, 100, 0}) < 0, "a blit that it declines");
    check(!memcmp(was.data(), at(x.vram_off), was.size()), "both leave the buffer alone");

    // The copies for views return to the heap
    g_off = kEngine | kPipe | kView;
    bool ok = true;
    for (int i = 0; i < 300; ++i) ok &= c.submit(GpuCmdOp::kFillRect, {t, 0, 0, kW, kH, 0x010203}) >= 0;
    g_off |= kBlit;
    for (int i = 0; i < 300; ++i) ok &= c.submit(GpuCmdOp::kFillRect, {t, 0, 0, kW, kH, 0x010203}) < 0;
    g_off = 0;
    check(ok && c.submit(GpuCmdOp::kFillRect, fill) >= 0 && bo(c.make(2000, 2000, abi::kGemFlagVram)).in_vram, "video memory after many copies for views");
    c.leave();
}

// Old pixels are no success: the GPU is lost before a read, in the driver's read, and in the wait for a copy of the pipe
void lost() {
    for (uint32_t when = 0; when < 3; ++when)
        for (uint32_t flags : {0u, uint32_t{abi::kReadPixelsRaw}}) {
            Client c(40);
            const uint32_t t = c.make(kW, kH, abi::kGemFlagVram, abi::kTexUseTarget | abi::kTexUseScanout);
            std::vector<uint32_t> out;
            check(bo(t).color.tiling && !c.read(t, {0, 0, kW, kH}, flags, out).status, "a read before the loss");
            const auto wait = g_card.hw_wait_idle;
            g_card.hw_lost = when == 0, g_lose_in_read = when == 1;
            if (when == 2) g_off = kView, g_card.hw_wait_idle = [](fb::FbDev* d) { d->hw_lost = true; };
            const uint32_t reads = g_reads, views = g_views;
            const int32_t status = c.read(t, {0, 0, kW, kH}, flags, out).status;
            check(status < 0 && g_card.hw_lost && g_reads == reads && g_views == views, "a read with the loss at %u, flags %x: %d", when, flags, status);
            g_off = 0, g_lose_in_read = false, g_card.hw_wait_idle = wait;
            c.leave();
            g_card.hw_lost = false;
            Client n(41);
            const uint32_t u = n.make(kW, kH, abi::kGemFlagVram, abi::kTexUseTarget | abi::kTexUseScanout);
            check(u && !n.read(u, {0, 0, kW, kH}, flags, out).status, "a read once it is back");
            n.leave();
        }
}

// --- the display ---

uint32_t on_screen(uint32_t x, uint32_t y) {
    uint32_t v;
    if (!g_display.tiled) return memcpy(&v, at(g_display.off + uint64_t{y} * kPitch + x * 4), 4), v;
    uint8_t b[4];
    for (uint32_t k = 0; k < 4; ++k) b[k] = *byte_of(g_display.s, x * 4 + k, y);
    return memcpy(&v, b, 4), v;
}
void paint(uint32_t h, uint32_t tag) {
    const GemBo& b = bo(h);
    for (uint32_t y = 0; y < b.height; ++y)
        for (uint32_t x = 0; x < b.width; ++x) poke(b, x, y, 0xff000000u | tag << 16 | (y & 0xff) << 8 | (x & 0xff));
}
bool screen_is(uint32_t tag) {
    for (uint32_t y = 0; y < kH; ++y)
        for (uint32_t x = 0; x < kW; ++x)
            if ((on_screen(x, y) & 0xffffff) != (tag << 16 | (y & 0xff) << 8 | (x & 0xff))) return false;
    return true;
}
bool data_is(Client& c, uint32_t tag) { // /dev/fb0/data in pieces that do not end with a row
    uint32_t off = 0;
    for (int32_t n; off < kPitch * kH; off += static_cast<uint32_t>(n)) {
        n = c.post(abi::OpCode::kRead, 5003, "/dev/fb0/data", off);
        if (n <= 0) return false;
        for (int32_t i = 0; i < n; ++i) {
            const uint32_t p = off + static_cast<uint32_t>(i), x = p % kPitch / 4, y = p / kPitch, v = tag << 16 | (y & 0xff) << 8 | (x & 0xff);
            if (p % 4 != 3 && c.mem()[i] != (v >> p % 4 * 8 & 0xff)) return false;
        }
    }
    return c.post(abi::OpCode::kRead, 100, "/dev/fb0/data", off) == 0;
}

void display() {
    constexpr uint32_t kShown = abi::kTexUseTarget | abi::kTexUseScanout;
    Client a(20), b(21);
    const uint32_t before = a.make(kW, kH, abi::kGemFlagVram, kShown);
    check(!bo(before).color.tiling && bo(before).pixels && a.status().find(" tile_scanout=0 tile_rt=1 tiled=0") != std::string::npos, "tile_scanout starts off");
    check(a.control("set tile_scanout 1") > 0, "switched on");
    a.close(before);
    const uint32_t x = a.make(kW, kH, abi::kGemFlagVram, kShown), y = a.make(kW, kH, abi::kGemFlagVram, kShown), l = a.make(kW, kH, abi::kGemFlagVram);
    const uint32_t only = a.make(kW, kH, abi::kGemFlagVram, abi::kTexUseTarget), small = a.make(100, 60, abi::kGemFlagVram, kShown);
    const uint32_t high = a.make(kW, kH + 40, abi::kGemFlagVram, kShown);
    paint(x, 1), paint(y, 2), paint(l, 3), paint(only, 4), paint(small, 5), paint(high, 6);
    const uint64_t copies = g_copies, flips = g_flips;

    check(a.flip(x) == 0 && g_display.tiled && screen_is(1) && data_is(a, 1), "a flip to a tiled buffer");
    std::vector<uint32_t> px;
    check(!a.read(0, {3, 5, 40, 30}, 0, px).status && px[0] == 0xff010503u && px[40 * 29 + 39] == (0xff010000u | 34 << 8 | 42), "reads of what is shown");
    check(a.submit(GpuCmdOp::kPresent, {y, 0, 0, 0, 0, 0}) >= 0 && g_display.tiled && screen_is(2) && data_is(a, 2), "kPresent");
    check(a.status().find(" shown=" + std::to_string(bo(y).vram_off) + ":" + std::to_string(bo(y).pitch)) != std::string::npos, "where the display reads: %s", a.status().c_str());
    check(a.flip(l) == 0 && !g_display.tiled && screen_is(3) && data_is(a, 3), "from a tiled buffer to a linear one");
    check(a.flip(high) == 0 && g_display.tiled && screen_is(6), "a buffer higher than the screen");
    check(g_copies == copies && g_flips == flips + 4, "without any copy");

    const uint32_t masks[] = {0, kEngine, kEngine | kPipe, kEngine | kPipe | kView};
    for (uint32_t off : masks) {
        check(a.flip(x) == 0 && screen_is(1), "flip");
        memset(at(0), 0x77, kPitch * kH), g_off = off;
        check(a.flip(only) == 0 && !g_display.tiled && screen_is(4) && data_is(a, 4), "a flip to a target only copies it (off %x)", off), g_off = 0;
    }
    check(a.flip(x) == 0, "flip"), g_off = kEngine | kPipe | kView | kBlit;
    check(a.flip(only) < 0 && g_display.tiled && screen_is(1), "nobody can copy it: an error, and the screen stays"), g_off = 0;
    check(a.flip(0) == 0 && !g_display.tiled && !g_display.off, "back to the firmware's framebuffer");
    memset(at(0), 0x77, kPitch * kH);
    check(a.flip(small) == 0 && !g_display.tiled && (on_screen(99, 59) & 0xffffff) == (5u << 16 | 59 << 8 | 99) && on_screen(100, 59) == 0x77777777 && on_screen(99, 60) == 0x77777777,
          "a window smaller than the screen is copied");

    for (uint32_t off : masks) { // a part of a buffer that could be shown as a whole
        memset(at(0), 0x77, kPitch * kH), g_off = off;
        const uint64_t f = g_flips, n = g_copies;
        check(a.submit(GpuCmdOp::kPresent, {y, 0, 0, 100, 60, 0}) >= 0 && a.submit(GpuCmdOp::kPresent, {y, 200, 90, 30, 20, 0}) >= 0, "kPresent of a part (off %x)", off);
        g_off = 0;
        bool ok = !g_display.tiled && !g_display.off && g_flips == f && g_copies == n + 2;
        for (uint32_t py = 0; py < kH; ++py)
            for (uint32_t px2 = 0; px2 < kW; ++px2) {
                const bool in = (px2 < 100 && py < 60) || (px2 >= 200 && px2 < 230 && py >= 90 && py < 110);
                ok &= in ? (on_screen(px2, py) & 0xffffff) == (2u << 16 | py << 8 | (px2 & 0xff)) : on_screen(px2, py) == 0x77777777;
            }
        check(ok, "only that part changes on the screen (off %x)", off);
    }
    check(a.submit(GpuCmdOp::kPresent, {y, 0, 0, kW, kH, 0}) >= 0 && g_display.tiled && screen_is(2), "all of it: a flip");

    abi::DrmReq m{};
    m.op = static_cast<uint32_t>(abi::DrmOp::kModeSetCrtc), m.handle = x;
    check(a.ask(m).status == 0 && g_display.tiled && screen_is(1), "kModeSetCrtc");
    // Another client takes the screen and leaves.
    const uint32_t z = b.make(kW, kH, abi::kGemFlagVram, kShown);
    paint(z, 7);
    check(b.flip(z) == 0 && screen_is(7), "another client");
    b.leave();
    check(g_display.tiled && screen_is(1), "it leaves: back to the image before it");
    a.close(x);
    check(!g_display.tiled && !g_display.off, "the buffer that is shown goes: the firmware's framebuffer");
    check(a.flip(y) == 0 && g_display.tiled && screen_is(2), "flip");
    a.leave();
    check(!g_display.tiled && !g_display.off, "the client goes: the firmware's framebuffer");

    // The first buffer with kGemFlagScanout lies on the firmware's framebuffer and is linear, hint or not.
    Client d(22);
    const uint32_t f = d.make(kW, kH, abi::kGemFlagVram | abi::kGemFlagScanout, kShown), g = d.make(kW, kH, abi::kGemFlagVram | abi::kGemFlagScanout, kShown);
    check(!bo(f).color.tiling && !bo(f).vram_off && bo(f).pixels, "the firmware's framebuffer stays linear");
    check(bo(g).color.tiling == kX, "the next one is tiled");
    paint(f, 8), paint(g, 9);
    check(d.flip(g) == 0 && screen_is(9) && d.flip(f) == 0 && !g_display.tiled && screen_is(8), "flips between them");

    check(d.control("set tile_scanout 0") > 0 && d.control("set tile_x 0") < 0, "the switch");
    const uint32_t p = d.make(kW, kH, abi::kGemFlagVram, kShown), q = d.make(kW, kH, abi::kGemFlagVram, abi::kTexUseTarget);
    check(!bo(p).color.tiling && bo(q).color.tiling == kY && d.status().find(" tile_scanout=0 tile_rt=1 tiled=2") != std::string::npos, "tile_scanout off: %s", d.status().c_str());
    check(d.control("set tile_rt 0") > 0 && !bo(d.make(64, 64, abi::kGemFlagVram, abi::kTexUseTarget)).color.tiling, "tile_rt off");
    check(d.control("set tile_rt 1") > 0 && d.control("set tile_scanout 1") > 0, "both on");
    check(!bo(d.make(64, 64, abi::kGemFlagVram, abi::kTexUseSampled)).color.tiling && !bo(d.make(64, 64, abi::kGemFlagVram | abi::kGemFlagDepth24S8, abi::kTexUseDepth)).color.tiling &&
          !bo(d.make(64, 64, abi::kGemFlagVram | abi::kGemFlagMipmap, abi::kTexUseTarget)).color.tiling, "other buffers stay linear");
    d.leave();

    // Video memory is full for the tiled size
    Client e(23);
    std::vector<uint32_t> all;
    while (bo(all.emplace_back(e.make(1000, 1000, abi::kGemFlagVram, abi::kTexUseTarget))).color.tiling) {}
    check(all.size() > 3 && !bo(all.back()).color.tiling && bo(all.back()).pixels, "no room for a tiled one: linear");
    e.leave();
}

// They go back with the next allocation
void pages_back(const char* what) {
    Client c(52);
    c.make(kW, kH, abi::kGemFlagVram), c.leave();
    check(g_sys.empty() && !g_card.sys_used, "%s: %zu ranges of system pages are still held", what, g_sys.size());
}
// No plane reads system pages
void full_pool() {
    constexpr uint32_t kShown = abi::kTexUseTarget | abi::kTexUseScanout;
    g_card.hw_sys_take = card_sys_take, g_card.hw_sys_give = card_sys_give;
    {
        Client a(51);
        const uint32_t pool = a.make(kW, kH, abi::kGemFlagVram, kShown);
        Full f;
        const uint32_t x = a.make(kW, kH, abi::kGemFlagVram, kShown), y = a.make(kW, kH, abi::kGemFlagVram, abi::kTexUseTarget), l = a.make(kW, kH, abi::kGemFlagVram);
        for (uint32_t h : {x, y}) check(bo(h).sys && bo(h).color.tiling == kY && !bo(h).color.shows && !bo(h).pixels && bo(h).vram_off >= kSysAt, "tiles in system pages");
        check(bo(l).sys && !bo(l).color.tiling && bo(l).pixels, "without a hint: rows");
        paint(pool, 1), paint(x, 2), paint(y, 3);
        for (uint32_t off : {0u, uint32_t{kEngine}, uint32_t{kEngine | kPipe}, uint32_t{kPipe}}) { // without a view: no room for the linear copy
            check(a.flip(pool) == 0 && g_display.tiled && screen_is(1), "a flip to the pool"), g_off = off;
            check(a.flip(x) == 0 && !g_display.tiled && !g_display.off && screen_is(2) && data_is(a, 2), "a flip to system pages copies (off %x)", off);
            check(a.flip(y) == 0 && !g_display.tiled && !g_display.off && screen_is(3), "also that of a target only (off %x)", off), g_off = 0;
        }
        const GemBo& z = bo(a.make(kW, kH, abi::kGemFlagVram | abi::kGemFlagDepth24S8, abi::kTexUseDepth));
        check(z.sys && z.in_vram && !z.color.tiling && z.vram_off >= kSysAt, "a depth buffer in system pages");
        a.control("set tile_rt 0");
        for (uint32_t use : {kShown, uint32_t{abi::kTexUseTarget}}) { // as with drivers that have no layout of their own
            const uint32_t r = a.make(kW, kH, abi::kGemFlagVram, use);
            check(bo(r).sys && !bo(r).color.tiling && bo(r).pixels && bo(r).vram_off >= kSysAt, "tile_rt off: rows in system pages");
            paint(r, 4), check(a.flip(pool) == 0 && screen_is(1), "back to the pool");
            check(a.flip(r) == 0 && !g_display.tiled && !g_display.off && screen_is(4) && data_is(a, 4), "a flip to rows in system pages copies");
        }
        a.control("set tile_rt 1");
        std::vector<uint32_t> all; // until the system has none left, too
        while (bo(all.emplace_back(a.make(1000, 1000, abi::kGemFlagVram, abi::kTexUseTarget))).color.tiling) {}
        check(all.size() > 3 && !bo(all.back()).sys && bo(all.back()).pixels, "no system pages: rows, if the driver can draw there");
        g_card.pipe_tex_vram = true;
        constexpr uint32_t kDepth = abi::kGemFlagVram | abi::kGemFlagDepth24S8;
        check(a.create(1000, 1000, abi::kGemFlagVram, abi::kTexUseTarget).status == abi::kErrNoMem && a.create(1000, 1000, kDepth, abi::kTexUseDepth).status == abi::kErrNoMem,
              "otherwise colour and depth targets fail");
        check(bo(a.make(1000, 1000, abi::kGemFlagVram)).pixels, "what is no target gets memory of the server");
        g_card.pipe_tex_vram = false;
        a.leave();
    }
    pages_back("full_pool");
}

// Only unsynchronized private window copies can post. Explicit display
// access must retire the last submission, even when the client goes idle.
void raster_present() {
    Client c(44);
    const auto h = c.make(100, 60, abi::kGemFlagVram);
    static unsigned posts, syncs;
    static std::atomic<unsigned> finished;
    g_card.pipe_raster_present = [](fb::FbDev*, uintptr_t, uint32_t, const P::Rect&) {
        ++syncs;
        return fb::FbDev::RasterResult::kSubmitted;
    };
    g_card.pipe_post_present = [](fb::FbDev* d, uintptr_t, uint32_t, const P::Rect&) {
        ++posts;
        d->pipe_finish_present = [](fb::FbDev* dev) {
            ++finished;
            dev->pipe_finish_present = nullptr;
            return true;
        };
        return fb::FbDev::RasterResult::kSubmitted;
    };
    check(c.submit(GpuCmdOp::kPresent, {h, 0, 0, 100, 60, abi::kPageFlipFlagVsync}) >= 0 &&
          syncs == 1 && !posts, "synchronized copy waits for completion");
    check(c.submit(GpuCmdOp::kPresent, {h, 0, 0, 100, 60, 0}) >= 0 &&
          syncs == 1 && posts == 1, "asynchronous partial present");
    Client monitor(45);
    check(!monitor.status().empty() && monitor.post(abi::OpCode::kClose, 0, "/dev/fb0/ctl") == 0 &&
          !finished, "reading and closing status preserves a posted frame");
    check(c.post(abi::OpCode::kRead, 4, "/dev/fb0/data", 0) == 4, "read the posted frame");
    check(finished == 1, "retire before reading the display");
    check(c.submit(GpuCmdOp::kPresent, {h, 0, 0, 100, 60, 0}) >= 0 &&
          c.control("bogus") < 0 && finished == 2, "control writes still retire posted work");
    check(c.submit(GpuCmdOp::kPresent, {h, 0, 0, 100, 60, 0}) >= 0, "post before monitoring");
    const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (finished == 2 && std::chrono::steady_clock::now() < limit) (void)monitor.status();
    check(finished == 3, "continuous monitoring does not hold the last frame indefinitely");
    g_card.pipe_raster_present = g_card.pipe_post_present = nullptr;
    c.leave();
}

// A part is presented while the display shows a buffer that the client flipped
void parts() {
    constexpr uint32_t kShown = abi::kTexUseTarget | abi::kTexUseScanout;
    for (const bool tiled : {false, true}) {
        const char* kind = tiled ? "tiled" : "linear";
        Client a(40), b(41);
        const uint32_t full = a.make(kW, kH, abi::kGemFlagVram, tiled ? kShown : 0u), part = a.make(100, 60, abi::kGemFlagVram, tiled ? kShown : 0u);
        const uint32_t other = b.make(kW, kH, abi::kGemFlagVram, tiled ? kShown : 0u);
        check((bo(full).color.tiling != 0) == tiled && (bo(part).color.tiling != 0) == tiled, "%s buffers", kind);
        paint(full, 1), paint(part, 2), paint(other, 3);
        const GemBo& f = bo(full);
        const std::vector<uint8_t> was(at(f.vram_off), at(f.vram_off) + f.alloc_sz);
        auto screen = [&](uint32_t parts_x) { // the part at (0, 0), later also at (parts_x, 0)
            for (uint32_t y = 0; y < kH; ++y)
                for (uint32_t x = 0; x < kW; ++x) {
                    const bool one = x < 50 && y < 40, two = parts_x && x >= parts_x && x < parts_x + 10 && y < 30;
                    if ((on_screen(x, y) & 0xffffff) != ((one || two ? 2u : 1u) << 16 | (y & 0xff) << 8 | (x & 0xff))) return false;
                }
            return true;
        };
        for (const uint32_t off : {0u, uint32_t{kEngine}, uint32_t{kEngine | kPipe}, uint32_t{kEngine | kPipe | kView}}) {
            memset(at(0), 0x77, kPitch * kH);
            check(a.flip(full) == 0 && screen_is(1), "%s: a flip", kind);
            const uint64_t flips = g_flips;
            g_off = off;
            check(a.submit(GpuCmdOp::kPresent, {part, 0, 0, 50, 40, 0}) >= 0, "%s: a part (off %x)", kind, off), g_off = 0;
            check(!g_display.tiled && !g_display.off && screen(0) && g_flips == flips, "%s: the part is seen on the image shown before (off %x)", kind, off);
            for (uint32_t y = 0; y < 30; ++y) memset(at(uint64_t{y} * kPitch + 1000), 0x55, 8); // a second copy of the whole image would remove it
            check(a.submit(GpuCmdOp::kPresent, {part, 60, 0, 10, 30, 0}) >= 0 && on_screen(250, 5) == 0x55555555, "%s: the next part costs only its own copy", kind);
            for (uint32_t y = 0; y < 30; ++y)
                for (uint32_t x = 250; x < 252; ++x) *reinterpret_cast<uint32_t*>(at(uint64_t{y} * kPitch + x * 4)) = 0xff010000u | y << 8 | x;
            check(screen(60), "%s: both parts", kind);
            check(!memcmp(was.data(), at(f.vram_off), was.size()), "%s: the client's buffer is not written", kind);
        }
        memset(at(0), 0x77, kPitch * kH);
        check(a.flip(full) == 0 && a.submit(GpuCmdOp::kPresent, {part, 0, 0, kW, kH, 0}) >= 0 && !g_display.tiled && !g_display.off &&
              (on_screen(99, 59) >> 16 & 0xff) == 2 && (on_screen(100, 59) >> 16 & 0xff) == 1 && (on_screen(99, 60) >> 16 & 0xff) == 1, "%s: a rectangle larger than its buffer", kind);
        if (tiled) {
            check(a.flip(full) == 0, "flip"), g_off = kEngine | kPipe | kView | kBlit;
            check(a.submit(GpuCmdOp::kPresent, {part, 0, 0, 50, 40, 0}) < 0 && g_display.tiled && screen_is(1), "nobody can copy: an error, and the screen stays"), g_off = 0;
        }
        check(b.flip(other) == 0 && screen_is(3) && a.submit(GpuCmdOp::kPresent, {part, 0, 0, 50, 40, 0}) >= 0 && screen_is(3), "%s: the buffer of another client stays", kind);
        a.leave(), b.leave();
    }
}

// DE2 accepts the address immediately and acknowledges it at the next
// frame boundary. No GPU timeline is available for this kind of fence.
void display_fence(bool tiled) {
    Client c(47);
    const uint32_t use = tiled ? abi::kTexUseTarget | abi::kTexUseScanout : 0;
    g_card.scanout_mailbox = true;
    const uint32_t first = c.make(kW, kH, abi::kGemFlagVram, use);
    const uint32_t second = c.make(kW, kH, abi::kGemFlagVram, use);
    const uint32_t third = c.make(kW, kH, abi::kGemFlagVram, use);
    paint(first, 1), paint(second, 2), paint(third, 3);
    static uint32_t queued = 0;
    if (tiled) g_card.color_queue = [](fb::FbDev*, const fb::ColorSurf& s) {
        queued = s.vram_off;
        return s.shows;
    };
    else g_card.hw_queue_scanout = [](fb::FbDev*, uint32_t off) {
        queued = off;
        return true;
    };
    g_card.hw_scanout_pending = [](fb::FbDev*) { return true; };
    const auto before = g_buffered;
    check(c.submit(GpuCmdOp::kPresent, {first, 0, 0, kW, kH, abi::kPageFlipFlagBuffered}) >= 0, "queue display latch");
    c.status(); // a different endpoint must drain the queued flip
    check(queued == bo(first).vram_off && g_buffered == before + 1 && screen_is(1), "display latch retired");
    check(c.submit(GpuCmdOp::kPresent, {second, 0, 0, kW, kH, abi::kPageFlipFlagVsync}) >= 0 &&
          g_buffered == before + 1 && screen_is(2), "vsync bypasses queue");
    constexpr uint32_t kMailbox = abi::kPageFlipFlagBuffered | abi::kPageFlipFlagMailbox;
    const auto dropped = g_dropped;
    check(c.submit(GpuCmdOp::kPresent, {first, 0, 0, kW, kH, kMailbox}) >= 0, "mailbox arm first");
    check(c.submit(GpuCmdOp::kPresent, {second, 0, 0, kW, kH, kMailbox}) >= 0, "mailbox queue second");
    check(c.submit(GpuCmdOp::kPresent, {third, 0, 0, kW, kH, kMailbox}) >= 0, "mailbox replace second");
    check(queued == bo(first).vram_off && g_dropped == dropped + 1, "only the waiting frame is replaced");
    c.status(); // drain armed first + latest mailbox third
    check(queued == bo(third).vram_off && screen_is(3), "mailbox retired latest frame");
    check(g_scanout_pitch == (tiled ? bo(third).color.pitch : 0), "mailbox keeps the displayed pitch");
    c.leave();
    g_card.color_queue = nullptr;
    g_card.scanout_mailbox = false;
    g_card.hw_queue_scanout = nullptr;
    g_card.hw_scanout_pending = nullptr;
}

} // namespace

fb::FbDev* fb::probe_fb(abi::IoRing&) {
    fb::FbDev& d = g_card;
    d.name = "mock", d.pixels = g_vram.data(), d.hw_present = true;
    d.width = kW, d.height = kH, d.pitch = kPitch, d.bpp = 32, d.fb_bytes = kPitch * kH, d.vram_bytes = kVram;
    d.hw_wait_idle = [](fb::FbDev*) {};
    d.hw_fence = [](fb::FbDev*) -> uint64_t { return ++g_fence; };
    d.hw_fence_passed = [](fb::FbDev*, uint64_t) { return true; };
    d.hw_set_scanout = [](fb::FbDev*, uint32_t off, bool) { return plain(off, kPitch * kH, "hw_set_scanout"), g_display = {false, {}, off, g_display.shows}, true; };
    d.hw_fill_rect = [](fb::FbDev*, uint32_t off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
        plain(off + (uint64_t{y} * pitch + x) * 4, (uint64_t{h - 1} * pitch + w) * 4, "hw_fill_rect");
        for (uint32_t r = 0; r < h; ++r)
            for (uint32_t c = 0; c < w; ++c) memcpy(at(off + (uint64_t{y + r} * pitch + x + c) * 4), &rgb, 4);
        return true;
    };
    d.hw_read_rect = [](fb::FbDev*, uint64_t off, uint32_t rel, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t* out) {
        plain(off + rel + uint64_t{y} * pitch + x * 4, uint64_t{h - 1} * pitch + w * 4, "hw_read_rect");
        for (uint32_t r = 0; r < h; ++r) memcpy(out + size_t{r} * w, at(off + rel + uint64_t{y + r} * pitch + x * 4), w * 4);
        return true;
    };
    d.pipe_caps = [](fb::FbDev*, abi::PipeCaps& c) { gpu::sw::sw_pipe_caps(c); };
    d.pipe_shader_create = [](fb::FbDev*, const gpu::shader::Module& ir) { return gpu::sw::sw_shader_create(ir); };
    d.pipe_shader_destroy = [](fb::FbDev*, P::Shader* s) { gpu::sw::sw_shader_destroy(s); };
    d.pipe_draw = card_draw, d.pipe_clear = card_clear, d.pipe_blit = card_blit;
    d.pipe_draw_supported = [](fb::FbDev*, const P::State&, const P::Draw&) { return !declines(kPipe); };
    d.pipe_copy = [](fb::FbDev*, uint64_t to, uint64_t from, uint64_t n) { return plain(to, n, "pipe_copy"), plain(from, n, "pipe_copy"), memmove(at(to), at(from), n), true; };
    d.pipe_2d_pitch = 64, d.pipe_cpu_upload = true, d.pipe_tex_linear = true;
    d.color_layout = card_layout, d.color_2d = card_2d, d.color_cpu_begin = card_begin, d.color_cpu_end = card_end, d.color_read = card_read;
    d.color_show = [](fb::FbDev*, const fb::ColorSurf& s, bool) { return known(s, "color_show"), check(s.shows, "color_show"), g_display = {true, s, 0, g_display.shows + 1}, true; };
    return &d;
}

// Depth and stencil from two images: the GPU has one size for both, so the server takes only images that agree
void stencil_image() {
    Client c{60};
    const auto caps = g_card.pipe_caps;
    const auto zs = [&](uint32_t w, uint32_t h, uint32_t bits) { return c.make(w, h, abi::kGemFlagVram | bits, abi::kTexUseDepth); };
    const uint32_t z = zs(256, 128, abi::kGemFlagDepth24S8), same = zs(256, 128, abi::kGemFlagDepth24S8);
    const auto with = [&](uint32_t s) { return c.submit(GpuCmdOp::kPipeSetTargets, {0, z, 0, 0, 0, s, 0, 0}); };
    check(with(same) < 0 && with(kPipeNone) >= 0, "two images need the feature");
    g_card.pipe_caps = [](fb::FbDev*, abi::PipeCaps& k) { gpu::sw::sw_pipe_caps(k), k.features2 |= abi::kPipeFeat2StencilTarget; };
    check(with(same) >= 0, "two images of one size");
    // Force a software clear. The other aspect of each packed image must survive.
    auto* depth = at(bo(z).vram_off);
    auto* stencil = at(bo(same).vram_off);
    abi::wr_le32(depth, 0xab123456);
    abi::wr_le32(stencil, 0xcd654321);
    g_no_clear = true;
    const uint32_t mask = abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
    check(c.submit(GpuCmdOp::kPipeClear, {mask, 0, 0, 0, 0, 0x3f800000, 0x35}) >= 0, "clear two images");
    g_no_clear = false;
    check(abi::rd_le32(depth) == 0xabffffff && abi::rd_le32(stencil) == 0x35654321, "independent depth and stencil clears");
    check(with(zs(128, 128, abi::kGemFlagDepth24S8)) < 0 && with(zs(256, 64, abi::kGemFlagDepth24S8)) < 0 && with(zs(512, 128, abi::kGemFlagDepth24S8)) < 0, "stencil of another size");
    check(with(zs(256, 128, abi::kGemFlagDepth)) < 0, "an image without stencil");
    g_card.pipe_caps = caps, c.leave();
}

// kPipeFeatTexView follows FbDev::pipe_tex_views, whatever the driver's caps say
void tex_view_caps() {
    Client c{61};
    const auto caps = [&] {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kPipeCaps), r.cs_shm_id = c.shm, r.cs_shm_off = 4096;
        check(c.call(r) >= 0, "pipe caps");
        abi::PipeCaps k;
        return memcpy(&k, c.mem() + 4096, sizeof(k)), k;
    };
    const auto hook = g_card.pipe_caps;
    g_card.pipe_tex_views = false;
    check(!(caps().features & abi::kPipeFeatTexView), "no view bit without pipe_tex_views");
    g_card.pipe_caps = [](fb::FbDev*, abi::PipeCaps& k) { gpu::sw::sw_pipe_caps(k), k.features |= abi::kPipeFeatTexView; };
    check(!(caps().features & abi::kPipeFeatTexView), "a driver's own view bit is not taken");
    g_card.pipe_tex_views = true;
    check(caps().features & abi::kPipeFeatTexView, "the view bit of pipe_tex_views");
    g_card.pipe_tex_views = false, g_card.pipe_caps = hook, c.leave();
}

int main(int argc, char** argv) {
    if (argc > 2) g_seed = strtoull(argv[2], nullptr, 0);
    std::thread(server_main, 0).detach();
    scaled_composite();
    display();
    raster_present();
    read_versions();
    display_fence(false);
    g_tile_scanout = true, display_fence(true), parts(), fixed_layout();
    paths(), stencil_image(), tex_view_caps(), lost();
    g_card.pipe_tex_linear = true, commands(argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 39);
    g_card.pipe_tex_linear = false, commands(13); // sources are copied before they are sampled
    g_card.pipe_tex_linear = true, full_pool();
    g_pairs_sys = true, commands(26), g_pairs_sys = false;
    pages_back("commands"), check(g_sys_takes > 80, "only %u times system pages", g_sys_takes);
    // views within tiles of 128 bytes by 32 rows (FbDev::view_tile_w), after full_pool that wants all of video memory
    g_card.view_tile_w = 128, g_card.view_tile_h = 32, g_card.pipe_tex_linear = true, commands(13);
    g_card.view_tile_w = g_card.view_tile_h = 0, check(g_cut_views > 0, "views within a tile: %u", g_cut_views);
    check(g_fills && g_copies2d && g_monos && g_tiled_draws && g_tiled_blits && g_views && g_reads, "each path ran: %u %u %u %u %u %u", g_fills, g_copies2d, g_monos, g_tiled_draws, g_tiled_blits, g_views);
    printf("color_test: %d checks, %d failed; %u fills, %u copies, %u mono, %u draws, %u blits, %u views, %u reads\n", g_pass + g_fail, g_fail, g_fills, g_copies2d, g_monos, g_tiled_draws, g_tiled_blits, g_views, g_reads);
    fflush(stdout);
    _Exit(g_fail != 0);
}
