// Ingenic JZ4780 display driver: probe and display hooks of the LCD controller with HDMI
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/ingenic_lcdc.h"
#include "common/hwio.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "drivers/fb_drv.h"
#include "drivers/ingenic-lcdc/display.h"

namespace fb {

namespace {

using namespace ingenic;

struct Gpu {
    FbDev fb;
    Display disp;
    abi::IoRing* ring = nullptr;
    uint32_t index = 0; // platform device
    bool active = false;
};
Gpu g_gpu;

bool lcdc_call(uint32_t op, uint64_t arg, uint64_t& ret) {
    abi::PlatformCall call{};
    call.op = op;
    call.arg[0] = arg;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&call), sizeof(call),
                               abi::kDevMapPlatformCall, 0);
    q.aux[0] = g_gpu.index;
    const int32_t r = usr::ring_call(*g_gpu.ring, q);
    ret = call.ret[0];
    if (r < 0) usr::KlogLine(*g_gpu.ring).s("[ingenic-lcdc] clock request ").u(op).s(" failed: -").u(static_cast<uint32_t>(-r));
    return r >= 0;
}

uint32_t pixel_clock(void*, uint32_t khz) {
    uint64_t hz = 0;
    return lcdc_call(abi::kLcdcPixelClock, khz, hz) ? static_cast<uint32_t>(hz) : 0;
}

bool map_region(uint32_t region, abi::PlatformDevInfo& out) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&out), sizeof(out), abi::kDevMapPlatform, 0);
    q.aux[0] = g_gpu.index, q.aux[1] = abi::kPlatformIngenicLcdc, q.aux[2] = region;
    return usr::ring_call(*g_gpu.ring, q) == 0 && out.mmio_va;
}

bool set_scanout(FbDev*, uint32_t off, bool vsync) {
    return display_flip(g_gpu.disp, off) && (!vsync || g_gpu.disp.lcdc.flip_wait());
}
bool queue_scanout(FbDev*, uint32_t off) { return display_flip(g_gpu.disp, off); }
bool scanout_pending(FbDev*) { return g_gpu.disp.lcdc.flip_pending(); }

void publish_mode(FbDev& fb) {
    const Display& d = g_gpu.disp;
    fb.width = d.mode.hdisplay, fb.height = d.mode.vdisplay, fb.pitch = d.pitch;
    (void)fb.set_depth(32);
    fb.fb_bytes = (static_cast<size_t>(d.pitch) * fb.height + 4095u) & ~size_t{4095u};
}

void publish_edid(FbDev& fb) {
    const gpu::Vec<uint8_t>& raw = g_gpu.disp.edid.raw;
    fb.edid_data = raw.empty() ? nullptr : raw.data();
    fb.edid_len = raw.size();
}

bool set_mode(FbDev* fb, uint32_t w, uint32_t h, uint32_t depth) {
    Display& d = g_gpu.disp;
    modes::ModeTiming m;
    return depth == 32 && display_find_mode(d, w, h, m) && display_set_mode(d, m) && (publish_mode(*fb), true);
}

void get_modes(FbDev*, gpu::Vec<abi::DrmModeInfo>& out) {
    const Display& d = g_gpu.disp;
    for (size_t i = 0; i < d.modes.size(); ++i) {
        const modes::ModeTiming& m = d.modes[i];
        abi::DrmModeInfo info{};
        info.width = m.hdisplay, info.height = m.vdisplay;
        info.refresh_hz = modes::mode_refresh(m), info.clock_khz = m.clock;
        info.hsync_start = m.hsync_start, info.hsync_end = m.hsync_end, info.htotal = m.htotal;
        info.vsync_start = m.vsync_start, info.vsync_end = m.vsync_end, info.vtotal = m.vtotal;
        info.flags = (m.flags & modes::kModePHSync ? abi::kDrmModeFlagPHSync : abi::kDrmModeFlagNHSync) |
                     (m.flags & modes::kModePVSync ? abi::kDrmModeFlagPVSync : abi::kDrmModeFlagNVSync);
        if (m.preferred) info.flags |= abi::kDrmModeFlagPreferred;
        if (m.hdisplay == d.mode.hdisplay && m.vdisplay == d.mode.vdisplay && m.clock == d.mode.clock)
            info.flags |= abi::kDrmModeFlagCurrent;
        (void)out.push(info);
    }
}

const char* output_name(const Display& d) {
    return !d.sink ? "no monitor" : !d.output ? "PHY not locked" : d.edid.valid && d.edid.hdmi ? "HDMI" : "DVI";
}

void poll_display(FbDev* fb, uint64_t) {
    Display& d = g_gpu.disp;
    const PollEvent e = display_poll(d);
    if (e == PollEvent::kNone) return;
    publish_edid(*fb);
    usr::KlogLine line(*g_gpu.ring);
    line.s("[ingenic-lcdc] ");
    if (e == PollEvent::kRestarted) line.s("no frames, controller restarted, total ").u(d.lcdc.restarts());
    else line.s("output: ").s(output_name(d));
}

bool cursor_set(FbDev*, const uint32_t* argb, uint32_t hot_x, uint32_t hot_y) {
    return g_gpu.disp.lcdc.cursor_image(argb, hot_x, hot_y);
}
bool cursor_move(FbDev*, int32_t x, int32_t y, bool visible) {
    g_gpu.disp.lcdc.cursor_move(x, y, visible);
    return true;
}

void stop(FbDev*) { display_stop(g_gpu.disp); }

uint32_t audio_rates(FbDev*) { return display_audio_rates(g_gpu.disp); }
bool audio_stream(FbDev*, uint32_t rate) { return display_audio(g_gpu.disp, rate); }

void status(FbDev*, gpu::Vec<char>& out) {
    const Display& d = g_gpu.disp;
    (void)out.fmt(" output=\"%s\" mode=%ux%u pixel_hz=%u frames=%u restarts=%u vram=%uMiB@0x%08x hdmi=%x phy=%02x audio=%u audio_rates=%02x", output_name(d),
                  d.mode.hdisplay, d.mode.vdisplay, d.pixel_hz, d.lcdc.frames(), d.lcdc.restarts(),
                  static_cast<uint32_t>(d.board.frames_bytes >> 20), d.board.frames, d.id.version, d.id.phy, d.audio_rate,
                  display_audio_rates(d));
}

} // namespace

FbDev* probe_ingenic_lcdc(abi::IoRing& ring, const abi::PlatformDevInfo& dev) {
    if (g_gpu.active || dev.kind != abi::kPlatformIngenicLcdc || !dev.mmio_va) return nullptr;
    g_gpu.ring = &ring;
    bool found = false;
    usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& p) {
        found = p.mmio_phys == dev.mmio_phys;
        g_gpu.index = i;
        return !found;
    }, abi::kPlatformIngenicLcdc);
    abi::PlatformDevInfo hdmi{}, frames{};
    uint8_t* cpu = nullptr;
    uint64_t bus = 0, max_khz = 0;
    if (!found || !map_region(1, hdmi) || !map_region(2, frames) || !usr::dma_alloc_wc(ring, kDmaBytes, uint64_t{1} << 32, cpu, bus)) {
        usr::KlogLine(ring).s("[ingenic-lcdc] no HDMI registers or memory");
        return nullptr;
    }
    g_io = {[](uintptr_t a) { return usr::mmio_le_r32(a); }, [](uintptr_t a, uint32_t v) { usr::mmio_le_w32(a, v); }};
    (void)lcdc_call(abi::kLcdcInfo, 0, max_khz);

    Board b;
    b.lcdc = static_cast<uintptr_t>(dev.mmio_va), b.hdmi = static_cast<uintptr_t>(hdmi.mmio_va);
    b.dma = {reinterpret_cast<volatile uint32_t*>(cpu), static_cast<uint32_t>(bus)};
    b.frames = static_cast<uint32_t>(frames.mmio_phys), b.frames_bytes = frames.mmio_size;
    b.max_khz = static_cast<uint32_t>(max_khz);
    b.pixel_clock = pixel_clock;
    Display& d = g_gpu.disp;
    if (!display_probe(d, b)) {
        usr::KlogLine(ring).s("[ingenic-lcdc] no usable HDMI transmitter: version 0x").x(d.id.version, 4).s(" product 0x")
            .x(d.id.product0, 2).x(d.id.product1, 2).s(" phy 0x").x(d.id.phy, 2);
        return nullptr;
    }
    __builtin_memset(reinterpret_cast<void*>(static_cast<uintptr_t>(frames.mmio_va)), 0, frames.mmio_size);
    // Any monitor should do with one of them; the preferred one first
    bool ok = display_set_mode(d, display_default_mode(d));
    for (size_t i = 0; i < d.modes.size() && !ok; ++i) ok = display_set_mode(d, d.modes[i]);
    if (!ok) {
        usr::KlogLine(ring).s("[ingenic-lcdc] no mode could be set");
        return nullptr;
    }

    FbDev& fb = g_gpu.fb;
    fb = FbDev{};
    fb.name = "ingenic-lcdc";
    fb.hw_present = true;
    fb.hw_info = "Ingenic JZ4780 LCDC + DesignWare HDMI";
    fb.pixels = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(frames.mmio_va));
    fb.vram_bytes = frames.mmio_size;
    fb.fb_dma = fb.vram_bus = frames.mmio_phys;
    publish_mode(fb);
    publish_edid(fb);
    fb.hw_set_mode = set_mode;
    fb.hw_get_modes = get_modes;
    fb.hw_set_scanout = set_scanout;
    fb.hw_queue_scanout = queue_scanout;
    fb.hw_scanout_pending = scanout_pending;
    fb.hw_poll_display = poll_display;
    fb.display_poll_us = kDisplayPollUs;
    fb.hw_cursor = true;
    fb.hw_cursor_set = cursor_set;
    fb.hw_cursor_move = cursor_move;
    fb.hw_audio_rates = audio_rates;
    fb.hw_audio_stream = audio_stream;
    fb.hw_status = status;
    fb.hw_stop = stop;
    g_gpu.active = true;
    usr::KlogLine(ring).s("[ingenic-lcdc] ").u(fb.width).s("x").u(fb.height).s("@").u(modes::mode_refresh(d.mode)).s(", pixel clock ")
        .u(d.pixel_hz).s(" Hz, ").s(output_name(d)).s(", EDID ").u(static_cast<uint32_t>(d.edid.raw.size())).s(" bytes, HDMI TX 0x")
        .x(d.id.version, 4).s(" phy 0x").x(d.id.phy, 2).s(", ").u(frames.mmio_size >> 20).s(" MiB at 0x").x(b.frames);
    return &fb;
}

} // namespace fb
