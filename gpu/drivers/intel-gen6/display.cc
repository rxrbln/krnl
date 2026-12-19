// Intel Sandy Bridge and Haswell display: the pipe the firmware has set up, page flips and the cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-common/render.h"
#include "regs.h"

namespace fb::gen6 {

namespace {

constexpr uint32_t kCursorBytes = 64 * 64 * 4, kFrameUs = 100000;

uint32_t rd(const Device& d, uint32_t r) { return d.rd(d.disp.pipe + r); }
void wr(const Device& d, uint32_t r, uint32_t v) { d.wr(d.disp.pipe + r, v); }
uint32_t cursor_stride(const Device& d) { return d.snb() ? reg::kSnbCurStride : reg::kPipeStride; }
void cur_wr(const Device& d, uint32_t r, uint32_t v) { d.wr(d.disp.pipe / reg::kPipeStride * cursor_stride(d) + r, v); }

// Taken up with the next write of the address
void plane_layout(Device& d, uint32_t pitch, bool tiled) {
    wr(d, reg::kDspStride, pitch);
    if (d.snb()) wr(d, reg::kDspLinOff, 0);
    wr(d, reg::kDspOffset, 0); // Sandy Bridge: of tiles only
    wr(d, reg::kDspCntr, (rd(d, reg::kDspCntr) & ~reg::kDspTiled) | (tiled ? reg::kDspTiled : 0u));
    d.disp.stride = pitch, d.disp.tiled = tiled;
}

bool show(Device& d, uint64_t off, uint64_t bytes, uint32_t pitch, bool tiled, bool vsync) {
    if (off & (kPage - 1) || off > d.vram_bytes || bytes > d.vram_bytes - off) return false;
    if (d.r3d && !before_gpu_read(d, {off, bytes})) return false;
    (void)gpu_idle(d); // the image is complete
    const uint32_t at = d.pool + static_cast<uint32_t>(off);
    if (pitch != d.disp.stride || tiled != d.disp.tiled) plane_layout(d, pitch, tiled);
    d.shown = off;
    if (vsync && d.irq.on) return irq_flip(d, at, kFrameUs), true;
    wr(d, reg::kDspSurf, at); // taken up at the next vertical blank
    if (vsync) (void)d.wait_for([&] { return rd(d, reg::kDspSurfLive) == at; }, kFrameUs);
    return true;
}

bool set_scanout_hook(FbDev* self, uint32_t off, bool vsync) {
    Device& d = dev(self);
    return show(d, off, uint64_t{d.pitch} * d.height, d.pitch, false, vsync);
}

// The cursor fetches 4 cache lines per row; the firmware leaves no watermark for a cursor it does not show.
void cursor_watermark(Device& d) {
    constexpr uint32_t kMask = 0xff, kLines = 16;
    const uint32_t n = d.disp.pipe / reg::kPipeStride, r = n == 0 ? reg::kWm0A : n == 1 ? reg::kWm0B : reg::kWm0C;
    if ((d.rd(r) & kMask) < kLines) d.rmw(r, kMask, kLines);
    if (d.disp.self_refresh) return; // these levels have room for it
    for (uint32_t i = 0; i < 3; ++i) d.rmw(reg::kWmLp1 + 4 * i, reg::kWmLpEnable, 0);
}

bool cursor_set_hook(FbDev* self, const uint32_t* argb, uint32_t hot_x, uint32_t hot_y) {
    Device& d = dev(self);
    auto* p = reinterpret_cast<volatile uint32_t*>(d.aperture + d.disp.cursor);
    for (uint32_t i = 0; i < 64 * 64; ++i) p[i] = abi::cpu_to_le32(argb[i]);
    wmb();
    d.disp.hot_x = hot_x < 64 ? hot_x : 63;
    d.disp.hot_y = hot_y < 64 ? hot_y : 63;
    return true;
}

bool cursor_move_hook(FbDev* self, int32_t x, int32_t y, bool visible) {
    Device& d = dev(self);
    Display& s = d.disp;
    x -= static_cast<int32_t>(s.hot_x);
    y -= static_cast<int32_t>(s.hot_y);
    const bool on = visible && x > -64 && y > -64 && x < static_cast<int32_t>(d.width) && y < static_cast<int32_t>(d.height);
    if (on != s.cursor_on) {
        if (on) cursor_watermark(d);
        // The cursor takes the plane's way through gamma and colour conversion.
        const uint32_t plane = rd(d, reg::kDspCntr);
        if (!d.snb()) cur_wr(d, reg::kCurFbc, 0);
        cur_wr(d, reg::kCurCntr, !on ? 0u : reg::kCurMode64Argb | (d.snb() ? reg::kNoTrickle : 0u) |
                                            (plane & reg::kDspGamma ? reg::kCurGamma : 0u) | (plane & reg::kDspCsc ? reg::kCurCsc : 0u));
        s.cursor_on = on;
    }
    const auto coord = [](int32_t v) { return v < 0 ? 1u << 15 | static_cast<uint32_t>(-v) : static_cast<uint32_t>(v); };
    cur_wr(d, reg::kCurPos, coord(y) << 16 | coord(x));
    cur_wr(d, reg::kCurBase, on ? d.pool + s.cursor : 0u);
    return true;
}

// The link keeps its timing: the fitter scales any smaller image to the panel and keeps its shape.
bool show_size(Device& d, uint32_t w, uint32_t h) {
    Display& s = d.disp;
    const uint32_t pitch = (w * 4 + 63) & ~63u, fitter = s.pipe / reg::kPipeStride * reg::kPfStride;
    if (w < 64 || h < 64 || w > s.width || h > s.height || uint64_t{pitch} * h > d.vram_bytes) return false;
    const bool native = w == s.width && h == s.height;
    if (!native && !s.can_scale) return false;
    (void)gpu_idle(d);
    uint32_t fw = s.width, fh = s.height;
    if (w * s.height > h * s.width) fh = (h * s.width / w) & ~1u;
    else fw = (w * s.height / h) & ~1u;

    for (uint32_t i = 0; i < 3; ++i) d.rmw(reg::kWmLp1 + 4 * i, reg::kWmLpEnable, 0); // computed for the old size
    d.rmw(reg::kIpsCtl, reg::kIpsEnable, 0); // only allowed with a plane on
    (void)d.wait(reg::kIpsCtl, reg::kIpsEnable, 0, kFrameUs);
    const uint32_t frame = rd(d, reg::kFrameCount);
    wr(d, reg::kDspCntr, rd(d, reg::kDspCntr) & ~reg::kDspEnable);
    wr(d, reg::kDspSurf, d.pool);
    (void)d.wait_for([&] { return rd(d, reg::kFrameCount) - frame >= 2; }, kFrameUs);
    wr(d, reg::kPipeSrc, (w - 1) << 16 | (h - 1));
    if (!native) d.wr(reg::kPfCtl + fitter, reg::kPfEnable | reg::kPfMedium | s.pipe / reg::kPipeStride << 29);
    else if (d.rd(reg::kPfCtl + fitter) & reg::kPfEnable) d.wr(reg::kPfCtl + fitter, 0);
    d.wr(reg::kPfWinPos + fitter, native ? 0 : (s.width - fw) / 2 << 16 | (s.height - fh) / 2);
    d.wr(reg::kPfWinSize + fitter, native ? 0 : fw << 16 | fh); // arms all three
    plane_layout(d, pitch, false);
    for (uint64_t i = 0; i < uint64_t{pitch} / 4 * h; ++i) reinterpret_cast<volatile uint32_t*>(d.aperture)[i] = 0;
    wmb();
    wr(d, reg::kDspCntr, rd(d, reg::kDspCntr) | reg::kDspEnable);
    wr(d, reg::kDspSurf, d.pool);
    d.width = w, d.height = h, d.pitch = pitch, d.shown = 0;
    d.fb_bytes = size_t{pitch} * h;
    if (s.self_refresh) watermarks(d, true);
    return true;
}

bool set_mode_hook(FbDev* self, uint32_t w, uint32_t h, uint32_t bpp) { return bpp == 32 && show_size(dev(self), w, h); }

void get_modes_hook(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out) {
    static constexpr uint16_t kSizes[][2] = {{1920, 1440}, {1920, 1200}, {1920, 1080}, {1600, 1200}, {1600, 900}, {1440, 960},
                                             {1280, 1024}, {1280, 960}, {1280, 800}, {1280, 720}, {1080, 720}, {1024, 768}, {800, 600}, {640, 480}};
    const Display& s = dev(self).disp;
    abi::DrmModeInfo m{};
    m.width = s.width, m.height = s.height, m.refresh_hz = s.refresh;
    m.flags = abi::kDrmModeFlagPreferred;
    (void)out.push(m);
    m.flags = 0;
    for (const auto& z : kSizes) {
        if (!s.can_scale || z[0] > s.width || z[1] > s.height || (z[0] == s.width && z[1] == s.height)) continue;
        m.width = z[0], m.height = z[1];
        (void)out.push(m);
    }
}

// 0: not known. Sandy Bridge drives a panel on its own port or else the link to the PCH, which has one clock.
uint32_t link_khz(const Device& d) {
    static constexpr uint32_t kLinkKhz[] = {540000, 270000, 162000};
    const uint32_t sel = d.rd(reg::kPortClkSelA) >> 29, port = d.snb() ? d.rd(reg::kDpA) : 0;
    if (!d.snb()) return d.disp.trans == reg::kTransEdp && sel < 3 ? kLinkKhz[sel] : 0;
    return port >> 31 && (port >> 30 & 1) == d.disp.pipe / reg::kPipeStride && (port >> 16 & 3) == 1 ? 162000 : 270000;
}

// Pixel clock from the link clock and its M/N ratio
uint32_t refresh_rate(const Device& d) {
    const uint32_t t = d.disp.trans, link = link_khz(d), n = d.rd(t + reg::kLinkN1) & 0xffffff;
    const uint32_t total = ((d.rd(t + reg::kHtotal) >> 16) + 1) * ((d.rd(t + reg::kVtotal) >> 16) + 1);
    if (!link || !n) return 60;
    const uint64_t khz = (uint64_t{link} * (d.rd(t + reg::kLinkM1) & 0xffffff)) / n;
    return static_cast<uint32_t>((khz * 1000 + total / 2) / total);
}

// Pipe behind the panel transcoder or else the first one a digital port uses.
bool find_pipe(Device& d) {
    const uint32_t edp = d.rd(reg::kDdiFuncCtlEdp);
    d.log("display: power wells ", d.rd(reg::kPowerWellBios), " ", d.rd(reg::kPowerWellDriver));
    if (edp >> 31) {
        const uint32_t in = edp >> 12 & 7;
        d.disp.pipe = (in == 5 ? 1u : in == 6 ? 2u : 0u) * reg::kPipeStride;
        d.disp.trans = reg::kTransEdp;
        d.disp.can_scale = in != 0; // input 0 bypasses the power well the fitter sits in
        d.log("display: panel transcoder ", edp, " pipe ", d.disp.pipe / reg::kPipeStride);
        return true;
    }
    for (uint32_t n = 0; n < 3; ++n) {
        if (!(d.rd(reg::kDdiFuncCtl + n * reg::kPipeStride) >> 31)) continue;
        d.disp.pipe = d.disp.trans = n * reg::kPipeStride;
        d.disp.can_scale = true;
        return true;
    }
    return d.fail("display: no active pipe");
}

// Whether an X-tiled fence shows the surface at `fb` linear to the CPU.
bool fenced(const Device& d, uint32_t fb) {
    const uint64_t end = uint64_t{fb} + uint64_t{d.pitch} * d.height;
    for (uint32_t i = 0; i < fence_count(d); ++i) {
        const uint32_t lo = d.rd(reg::kFenceLo + i * 8), hi = d.rd(reg::kFenceHi + i * 8);
        if ((lo & (reg::kFenceValid | reg::kFenceTileY)) == reg::kFenceValid && (lo & ~0xfffu) == fb &&
            uint64_t{hi & ~0xfffu} + kPage >= end && ((hi & 0xfff) + 1) * 128 == d.pitch) return true;
    }
    return false;
}

void read_timing(Device& d) {
    Display& s = d.disp;
    s.width = (d.rd(s.trans + reg::kHtotal) & 0xffff) + 1, s.height = (d.rd(s.trans + reg::kVtotal) & 0xffff) + 1;
    s.refresh = refresh_rate(d);
    d.log("display: panel ", s.width, " x ", s.height);
    d.log("display: refresh ", s.refresh, " LP watermark ", d.rd(reg::kWmLp1));
}

// The image of the cursor takes the end of the pool.
void flips_and_cursor(Device& d) {
    d.hw_set_scanout = set_scanout_hook;
    if (d.vram_bytes < d.fb_bytes + kCursorBytes) return d.log("display: no room for a cursor");
    d.vram_bytes -= kCursorBytes; // page aligned, as the pool
    d.disp.cursor = static_cast<uint32_t>(d.vram_bytes);
    d.hw_cursor = true;
    d.hw_cursor_set = cursor_set_hook;
    d.hw_cursor_move = cursor_move_hook;
}

} // namespace

// Sandy Bridge has two fixed plane/pipe pairs. Firmware timings stay, and only XRGB8888 that the CPU sees linear is accepted.
// A plane that shows another surface has it from an earlier instance of the driver, in X tiles with a pitch of its own.
bool snb_display_init(Device& d, uint32_t fb) {
    constexpr uint32_t kFormat = 0xfu << 26, kXrgb = 6u << 26, kRotate = 1u << 15;
    if (!d.width || !d.height || d.width > d.pitch / 4 || d.height > 4096 || d.width > 8192 ||
        d.pitch > 32767 || d.pte_base < 0x200000) return d.fail("display: invalid Sandy Bridge layout");
    if ((d.rd(reg::kDvsCntr) | d.rd(reg::kDvsCntr + reg::kPipeStride)) & reg::kDspEnable) return d.fail("display: active sprite");
    for (uint32_t i = 0; i < 2; ++i) {
        d.disp.pipe = d.disp.trans = i * reg::kPipeStride;
        if (!(rd(d, reg::kPipeConf) & (1u << 31))) continue;
        const uint32_t ctl = rd(d, reg::kDspCntr);
        d.log("display: plane ", ctl, " stride ", rd(d, reg::kDspStride));
        d.log("display: surface ", rd(d, reg::kDspSurf) + uint64_t{rd(d, reg::kDspLinOff)}, " source size ", rd(d, reg::kPipeSrc));
        if ((ctl & (reg::kDspEnable | kFormat | kRotate)) != (reg::kDspEnable | kXrgb)) continue;
        if (d.rd(reg::kDspCntr + (1 - i) * reg::kPipeStride) & reg::kDspEnable) continue;
        const uint32_t src = rd(d, reg::kPipeSrc);
        const bool tiled = ctl & reg::kDspTiled, window = tiled && (rd(d, reg::kDspSurf) & ~(kPage - 1)) != fb;
        if (((src >> 16) & 0x1fff) + 1 != d.width || (src & 0xfff) + 1 != d.height ||
            (!window && (rd(d, reg::kDspStride) & ~63u) != d.pitch)) continue;
        if (tiled && !window && (rd(d, reg::kDspOffset) || !fenced(d, fb)))
            return d.fail("display: tiled surface without a matching fence");
        return true;
    }
    return d.fail("display: no matching Sandy Bridge plane");
}

// Apple's firmware shows an X-tiled surface behind a fence; the kernel writes linear rows there.
bool display_make_linear(Device& d, uint32_t fb) {
    const uint32_t ctl = rd(d, reg::kDspCntr), words = d.pitch / 4 * d.height;
    const bool tiled = ctl & reg::kDspTiled;
    gpu::Vec<uint32_t> image;
    if (tiled) {
        if (!image.resize(words)) return d.fail("display: no memory for the firmware image");
        for (uint32_t i = 0; i < words; ++i) image[i] = d.pixels[i];
        for (uint32_t i = 0; i < 2; ++i) d.rmw(reg::kDpfcCtl + i * reg::kDpfcStride, reg::kDpfcEnable, 0);
    }
    fences_clear(d);
    read_timing(d);
    flips_and_cursor(d);
    if (!tiled) return true;
    for (uint32_t i = 0; i < words; ++i) d.pixels[i] = image[i];
    wmb();
    plane_layout(d, d.pitch, false);
    wr(d, reg::kDspSurf, fb);
    d.log("display: firmware surface made linear, plane ", rd(d, reg::kDspCntr));
    return true;
}

// How the firmware, or an earlier instance, left swizzling, memory channels and fences
void tiling_log(const Device& d) {
    d.log("tiling: control ", d.rd(reg::kTileCtl), " arbiter mode ", d.rd(reg::kArbMode));
    d.log("tiling: display arbiter ", d.rd(reg::kArbCtl));
    d.log("tiling: memory channels ", d.rd(reg::kDimmC0), " ", d.rd(reg::kDimmC1));
    for (uint32_t i = 0; i < fence_count(d); ++i) {
        const uint32_t lo = d.rd(reg::kFenceLo + i * 8);
        if (lo & reg::kFenceValid) d.log("tiling: fence ", lo, " ", d.rd(reg::kFenceHi + i * 8));
    }
}

// An earlier instance of the driver may have left another surface and the cursor on, in memory that is gone.
bool display_take(Device& d, uint32_t fb) {
    if (!d.snb() && !d.hsw()) return d.fail("display: needs a Sandy Bridge or Haswell display engine");
    if (d.hsw() && !find_pipe(d)) return false;
    for (uint32_t i = 0; i < (d.snb() ? 2u : 1u); ++i) {
        const uint32_t at = d.snb() ? i * reg::kSnbCurStride : d.disp.pipe;
        d.wr(reg::kCurCntr + at, 0);
        d.wr(reg::kCurBase + at, 0);
    }
    const bool tiled = rd(d, reg::kDspCntr) & reg::kDspTiled;
    const uint32_t skip = d.snb() && !tiled ? rd(d, reg::kDspLinOff) : 0;
    if (!d.snb() && rd(d, reg::kDspOffset)) return true;
    // Tiles there are the firmware's own if a fence makes rows of them, else an instance was killed in the middle of a flip.
    if ((rd(d, reg::kDspSurf) & ~(kPage - 1)) == fb && !skip && (d.snb() || !tiled || fenced(d, fb))) return true;
    if (tiled) plane_layout(d, d.pitch, false), d.log("display: X tiles of an earlier instance were shown");
    else if (skip) wr(d, reg::kDspLinOff, 0);
    wr(d, reg::kDspSurf, fb);
    (void)d.wait_for([&] { return rd(d, reg::kDspSurfLive) == fb; }, kFrameUs);
    return true;
}

// On Haswell only pipe A works without the power well.
static uint32_t pipes(const Device& d) {
    const bool well = (d.rd(reg::kPowerWellBios) | d.rd(reg::kPowerWellDriver)) & reg::kPowerWellOn;
    return d.snb() ? 2 : d.hsw() && !well ? 1 : 3;
}

// How many planes and sprites show X tiles
uint32_t tiled_planes(const Device& d) {
    uint32_t n = 0;
    const auto tiled = [&](uint32_t r) { return (d.rd(r) & (reg::kDspEnable | reg::kDspTiled)) == (reg::kDspEnable | reg::kDspTiled); };
    for (uint32_t at = 0; at < pipes(d) * reg::kPipeStride; at += reg::kPipeStride)
        n += tiled(at + reg::kDspCntr), n += tiled(at + (d.snb() ? reg::kDvsCntr : reg::kSprCntr));
    return n;
}

// What planes, sprites and cursors of all pipes read. The sprites of Sandy Bridge can scale, but none may be on there.
bool display_used(const Device& d, gpu::Vec<GttRange>& used) {
    bool ok = true;
    const auto add = [&](uint64_t at, uint64_t bytes) {
        ok = used.push({at & ~uint64_t{kPage - 1}, (at + bytes + kPage - 1) & ~uint64_t{kPage - 1}}) && ok;
    };
    const auto plane = [&](uint32_t r, uint32_t rows) {
        const uint32_t ctl = d.rd(r), pitch = d.rd(r + reg::kPlaneStride) & ~63u, y = d.rd(r + reg::kPlaneOffset) >> 16;
        const bool tiled = ctl & reg::kDspTiled;
        if (!(ctl & reg::kDspEnable)) return;
        const uint64_t skip = tiled ? 0 : d.hsw() ? uint64_t{y} * pitch : d.rd(r + reg::kPlaneLinOff);
        if (tiled) rows = (rows + y + 7) & ~7u;
        add((d.rd(r + reg::kPlaneSurf) & ~(kPage - 1)) + skip, uint64_t{pitch} * rows);
        add((d.rd(r + reg::kPlaneLive) & ~(kPage - 1)) + skip, uint64_t{pitch} * rows);
    };
    for (uint32_t i = 0; i < pipes(d); ++i) {
        const uint32_t at = i * reg::kPipeStride, sprite = at + (d.snb() ? reg::kDvsCntr : reg::kSprCntr);
        const uint32_t cur = reg::kCurCntr + i * cursor_stride(d), mode = d.rd(cur) & reg::kCurMode;
        plane(at + reg::kDspCntr, (d.rd(at + reg::kPipeSrc) & 0xfff) + 1);
        plane(sprite, (d.rd(sprite + reg::kSpriteSize) >> 16 & 0xfff) + 1);
        const uint32_t size = (mode & 7) == 2 ? 128 : (mode & 7) == 3 ? 256 : 64;
        if (mode) add(d.rd(cur + reg::kCurBase - reg::kCurCntr) & ~(kPage - 1), size * size * 4);
    }
    return ok;
}

bool display_init(Device& d) {
    Display& s = d.disp;
    read_timing(d);
    const uint32_t cntr = rd(d, reg::kDspCntr), surf = rd(d, reg::kDspSurf), src = rd(d, reg::kPipeSrc);
    d.log("display: plane ", cntr, " stride ", rd(d, reg::kDspStride));
    d.log("display: surface ", surf, " source size ", src);
    d.log("display: fitter ", d.rd(reg::kPfCtl + d.disp.pipe / reg::kPipeStride * reg::kPfStride), " watermark ", d.rd(reg::kWm0A));
    if (cntr & reg::kDspTiled) return d.fail("display: the plane shows a tiled surface");
    fences_clear(d);
    flips_and_cursor(d);
    if (!show_size(d, s.width, s.height) && !show_size(d, d.width, d.height)) return d.fail("display: no mode fits");
    d.hw_set_mode = set_mode_hook;
    d.hw_get_modes = get_modes_hook;
    return true;
}

bool show_untiled(Device& d) {
    if (!d.disp.tiled) return false;
    plane_layout(d, d.disp.stride, false);
    wr(d, reg::kDspSurf, d.pool + static_cast<uint32_t>(d.shown));
    return true;
}

bool color_show_hook(FbDev* self, const ColorSurf& s, bool vsync) {
    Device& d = dev(self);
    if (s.tiling != kTilesX || !s.shows || s.width != d.width || s.height < d.height) return false;
    return show(d, s.vram_off, s.bytes, s.pitch, true, vsync);
}

} // namespace fb::gen6
