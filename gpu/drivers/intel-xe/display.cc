// Intel Xe (DG1) display bring-up: output detection over DP AUX and GMBUS, mode choice, scanout and cursor hooks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "display.h"
#include "drivers/intel-common/render.h"
#include "core/mem.h"

namespace fb::xe {

namespace {

using namespace reg;

constexpr uint32_t kScanoutAlign = 256 * 1024; // linear planes (skl_plane_min_alignment)
constexpr uint32_t kCursorBytes = 64 * 64 * 4;
constexpr uint32_t kHdmiMaxTmds = 340000; // no SCDC scrambling, so TMDS character rates above 340 MHz are not used
constexpr uint32_t kMaxHeadless = 8192; // pixels in either direction
constexpr uint32_t kDviMaxTmds = 165000;  // hdmi_port_clock_limit() for sinks without an HDMI block

bool parse_edid(Output& o, gpu::Vec<uint8_t>& raw) {
    return raw.size() >= 128 && modes::edid_parse(raw.data(), raw.size(), o.edid) && o.edid.valid;
}

// DPCD receiver capabilities answer on the AUX channel: DisplayPort sink (or active DP-to-x adapter).
bool detect_dp(Device& d, Output& o) {
    const PortInfo& p = *o.port;
    if (!power_well_enable(d, kPwrWellCtlAux, p.port, 0)) return false;
    if (!dpcd_read(d, p, 0x000, o.dp.dpcd, sizeof(o.dp.dpcd)) || !o.dp.dpcd[0] || !o.dp.dpcd[1]) {
        power_well_disable(d, kPwrWellCtlAux, p.port);
        return false;
    }
    o.type = OutType::kDp;
    o.dp.enhanced = (o.dp.dpcd[2] & 0x80) != 0;
    uint32_t rate = o.dp.dpcd[1] * 27000u, lanes = o.dp.dpcd[2] & 0x1f;
    if (rate > 810000) rate = 810000;
    if (lanes > 4) lanes = 4;
    o.max_clock = rate * lanes / 3; // 24 bpp payload of an 8b/10b link, kB/s per pixel kHz
    gpu::Vec<uint8_t> raw;
    if (aux_edid(d, p, raw)) (void)parse_edid(o, raw);
    d.log("display: DP sink on port ", p.port, " DPCD rev ", o.dp.dpcd[0]);
    return true;
}

bool detect_tmds(Device& d, Output& o) {
    gpu::Vec<uint8_t> raw;
    if (!gmbus_edid(d, o.port->ddc, raw) || !parse_edid(o, raw) || !o.edid.digital) return false;
    o.type = o.edid.hdmi ? OutType::kHdmi : OutType::kDvi;
    o.max_clock = o.edid.hdmi ? kHdmiMaxTmds : kDviMaxTmds;
    d.log("display: TMDS sink on port ", o.port->port, o.edid.hdmi ? " HDMI" : " DVI");
    return true;
}

bool pick_mode(const Output& o, uint32_t w, uint32_t h, ModeTiming& m) {
    const modes::EdidInfo* e = o.edid.valid ? &o.edid : nullptr;
    if (!w || !h) {
        if (e && modes::mode_preferred(*e, o.max_clock, m)) return true;
        w = 1024, h = 768;
    }
    return modes::mode_pick(e, w, h, o.max_clock, m);
}

// The first port that reports a sink: DP AUX first, then GMBUS DDC (docs/intel-xe.md).
Output* detect_output(Device& d) {
    Display& ds = disp(d);
    Output* use = nullptr;
    for (uint32_t i = 0; i < kNumPorts; ++i) {
        Output& o = ds.outputs[i];
        o = {};
        o.port = &kPorts[i];
        const bool hpd = hpd_connected(d, kPorts[i]);
        if (!detect_dp(d, o) && !detect_tmds(d, o)) {
            if (hpd) d.log("display: HPD set but no DDC/AUX answer on port ", kPorts[i].port);
            continue;
        }
        if (!use || (!use->edid.valid && o.edid.valid)) use = &o;
    }
    const bool edid = use && use->edid.valid && !use->edid.raw.empty();
    d.base.edid_data = edid ? use->edid.raw.data() : nullptr, d.base.edid_len = edid ? use->edid.raw.size() : 0;
    return use;
}

// The framebuffer pool starts at FbDev::pixels; pitch in 64 byte units for PLANE_STRIDE. Without an output only the
// framebuffer takes the size.
bool apply_mode(Device& d, Output* o, const ModeTiming& m) {
    const uint32_t pitch = (static_cast<uint32_t>(m.hdisplay) * 4 + 63) & ~63u;
    if (static_cast<uint64_t>(pitch) * m.vdisplay > d.scanout.size) return d.fail("display: mode exceeds the pool");
    // LMEM holds arbitrary data after power-up
    auto* px = reinterpret_cast<volatile uint64_t*>(cpu_ptr(d, d.scanout.lmem));
    for (size_t i = 0, n = static_cast<size_t>(pitch) * m.vdisplay / 8; i < n; ++i) px[i] = 0;
    if (o && (!modeset(d, *o, m) || !plane_enable(d, {d.scanout.gtt, pitch}))) return false;
    FbDev& b = d.base;
    b.width = m.hdisplay;
    b.height = m.vdisplay;
    b.pitch = pitch;
    b.bpp = 32;
    b.fb_bytes = static_cast<size_t>(pitch) * m.vdisplay;
    d.log(o ? "display: mode " : "display: no monitor, framebuffer ", m.hdisplay, " x ", m.vdisplay);
    return true;
}

bool set_mode_hook(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    Device& d = dev(self);
    if (d.bmg) { // no Xe2 display modeset yet: firmware framebuffer resolution is fixed, otherwise headless
        if (bpp != 32) return false;
        if (d.gop_fb) return width == self->width && height == self->height;
        if (!width || !height || width > kMaxHeadless || height > kMaxHeadless) return false;
        ModeTiming m;
        m.hdisplay = static_cast<uint16_t>(width), m.vdisplay = static_cast<uint16_t>(height);
        return apply_mode(d, nullptr, m);
    }
    Display& ds = disp(d);
    if (bpp != 32) return false;
    Output* o = ds.active ? ds.active : detect_output(d); // a monitor may be connected by now
    ModeTiming m;
    if (o) {
        if (!pick_mode(*o, width, height, m) || m.hdisplay != width || m.vdisplay != height) return false;
    } else {
        if (!width || !height || width > kMaxHeadless || height > kMaxHeadless) return false;
        m.hdisplay = static_cast<uint16_t>(width), m.vdisplay = static_cast<uint16_t>(height);
    }
    return apply_mode(d, o, m);
}

bool set_scanout_hook(FbDev* self, uint32_t vram_off, bool vsync) {
    Device& d = dev(self);
    if (static_cast<uint64_t>(vram_off) + d.base.fb_bytes > d.scanout.size || vram_off % kScanoutAlign) return false;
    if (d.r3d && !before_gpu_read(d, {vram_off, d.base.fb_bytes})) return false;
    if (!gpu_idle(d)) return false; // the picture must be complete before the plane shows it
    if (disp(d).active && !plane_flip(d, {d.scanout.gtt + vram_off, d.base.pitch}, vsync)) return false;
    d.shown = vram_off;
    return true;
}

bool cursor_set_hook(FbDev* self, const uint32_t* argb, uint32_t hot_x, uint32_t hot_y) {
    Device& d = dev(self);
    Display& ds = disp(d);
    if (!ds.cursor.mem) return false;
    auto* dst = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, ds.cursor.mem.lmem));
    for (uint32_t i = 0; i < 64 * 64; ++i) dst[i] = abi::cpu_to_le32(argb[i]);
    ds.cur_hot_x = hot_x < 64 ? hot_x : 63;
    ds.cur_hot_y = hot_y < 64 ? hot_y : 63;
    return true;
}

bool cursor_move_hook(FbDev* self, int32_t x, int32_t y, bool visible) {
    return cursor_update(dev(self), x, y, visible);
}

} // namespace

// Cold display init. Without a monitor the GPU works on a framebuffer nobody sees; setting a mode looks for one again.
bool display_init(Device& d) {
    if (d.bmg) { // Xe2 LPD display core differs from DG1; use the firmware framebuffer or stay headless
        d.disp = gpu::make<Display>();
        if (!d.disp) return d.fail("display: out of memory");
        if (d.gop_fb) {
            FbDev& b = d.base;
            b.width = d.gop_w, b.height = d.gop_h, b.pitch = d.gop_pitch, b.bpp = 32;
            b.fb_bytes = static_cast<size_t>(d.gop_pitch) * d.gop_h;
            auto* px = reinterpret_cast<volatile uint64_t*>(cpu_ptr(d, d.scanout.lmem));
            for (size_t i = 0, n = b.fb_bytes / 8; i < n; ++i) px[i] = 0;
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            d.wr(reg::kVfCap, 0); // flush write-combining writes before the display fetches the framebuffer
            d.log("display: firmware framebuffer ", b.width, " x ", b.height);
            return true;
        }
        ModeTiming m;
        m.hdisplay = 1920, m.vdisplay = 1080;
        return apply_mode(d, nullptr, m);
    }
    d.disp = gpu::make<Display>();
    if (!d.disp) return d.fail("display: out of memory");
    Display& ds = disp(d);
    if (!display_core_init(d)) return false;
    wm_read_latency(d);
    hpd_init(d);

    ds.cursor.mem = lmem_alloc(d, kCursorBytes, kPage, true);
    if (!ds.cursor.mem || !ggtt_map(d, ds.cursor.mem)) return d.fail("display: cursor memory");
    auto* cur = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, ds.cursor.mem.lmem));
    for (uint32_t i = 0; i < 64 * 64; ++i) cur[i] = 0;

    Output* use = detect_output(d);
    ModeTiming m;
    if (!use) m.hdisplay = 1920, m.vdisplay = 1080;
    else if (!pick_mode(*use, 0, 0, m)) return d.fail("display: no usable mode");
    return apply_mode(d, use, m);
}

bool display_connected(const Device& d) { return d.disp && (d.disp->active || d.gop_fb); }

void display_hook(Device& d) {
    FbDev& b = d.base;
    b.hw_set_mode = set_mode_hook;
    // The firmware GOP plane is fixed at the start of the pool: present via copies instead of flips.
    if (!d.gop_fb) b.hw_set_scanout = set_scanout_hook;
    b.scanout_align = kScanoutAlign;
    b.hw_cursor = d.disp && d.disp->cursor.mem;
    b.hw_cursor_set = cursor_set_hook;
    b.hw_cursor_move = cursor_move_hook;
}

} // namespace fb::xe
