// XGI Volari (Z7/Z9/Z11, V3/V3XT/V5/V8): probe, modeset, VRAM command queue, 2D & HW cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/xgi-volari/volari.h"

#include "abi/pci.h"
#include "common/klog.h"

namespace fb::volari {

VolariDev g_volari;

namespace {

uint32_t nil_pkt(const VolariDev& d) { return d.has_3d ? kNil3d : kNil2d; }

bool read_rp(const VolariDev& d, uint32_t& rp) {
    for (uint32_t i = 0; i < 8u; ++i) {
        const uint32_t r1 = r32(d.mmio, kQReadPtr) & d.qmask;
        const uint32_t r2 = r32(d.mmio, kQReadPtr) & d.qmask;
        const uint32_t r3 = r32(d.mmio, kQReadPtr) & d.qmask;
        if (((r2 - r1) & d.qmask) <= ((r3 - r1) & d.qmask) &&
            ((r3 - r1) & d.qmask) <= ((d.wp - r1) & d.qmask)) {
            rp = r1;
            return true;
        }
    }
    return false;
}

uint32_t q_space(const VolariDev& d, uint32_t rp) {
    uint32_t a = (rp - d.pos) & d.qmask;
    if (!a) a = d.qsize;
    return a > kQueueGap ? a - kQueueGap : 0u;
}

bool all_idle(const VolariDev& d) {
    for (uint32_t i = 0; i < 3u; ++i)
        if (!(r32(d.mmio, kQStatus) & kQsIdle)) return false;
    uint32_t rp = 0;
    return read_rp(d, rp) && rp == d.wp;
}

template <typename F> bool q_poll(VolariDev& d, F&& done) {
    uint32_t last = r32(d.mmio, kQReadPtr), n = 0;
    while (!d.hung) {
        if (done()) return true;
        const uint32_t rp = r32(d.mmio, kQReadPtr);
        if (rp != last) last = rp, n = 0;
        else if (++n > kStallPolls) d.hung = true;
    }
    return false;
}

struct RegVal {
    uint16_t reg;
    uint32_t val;
};

// Initial 3D pipeline state for XG40/XG42 Volari V3/V3XT/V5/V8 (SiS 315/Xabre/Volari register baseline)
constexpr RegVal kInit3d[] = {
    {0x8A84, 0x04000000}, {0x8B00, 0x001000A0}, {0x8B04, 0x00592140}, {0x8B64, 0x60000000},
    {0x8B08, 0xF0030000}, {0x8B0C, 0xFFFFFFFF}, {0x8B24, 0xFFFFFFFF}, {0x8B18, 0x07000000},
    {0x8B20, 0x0C000000}, {0x8B38, 0x00008000}, {0x8B3C, 0x04000000}, {0x8B5C, 0x00010001},
    {0x8B60, 0x00000000}, {0x8D30, 0x00000000}, {0x8BA0, 0x00030004}, {0x8BA4, 0x00000000},
    {0x8BA8, 0x00000000}, {0x8D34, 0x60510500}, {0x8D44, 0x18C6A000}, {0x8C00, 0x00030000},
    {0x8C04, 0x00000000}, {0x8C08, 0x00000000}, {0x8D38, 0x14515400}, {0x8D48, 0x18C6A000},
    {0x9400, 0x00000000}, {0x9404, 0x0002A808}, {0x9A00, 0x00004000}, {0x9A04, 0xFFFFF000},
};

bool emit_init_3d(VolariDev& d) {
    if (!d.has_3d) return true;
    if (!q_room(d, 2u * (sizeof(kInit3d) / sizeof(kInit3d[0]) + 3u + kEndListCount + kCc8b00Count + 4u)))
        return false;
    for (const RegVal& r : kInit3d) q_reg(d, r.reg, r.val);
    q_reg(d, kFence, static_cast<uint32_t>(d.seq));
    d.en0 = d.en1 = 0u;
    q_end_list(d);
    q_publish(d);
    return true;
}

bool queue_setup(VolariDev& d) {
    if (d.queue_on) return true;
    if (!(d.io.sr(0x06u) & kSr06Extended)) return false;
    const vga::Io& io = d.io;
    io.sr_rmw(0x20u, 0xFFu, kSr20Enable);
    io.sr_rmw(0x1Eu, 0xFFu, kSr1eEnable);
    io.sr(0x27u, kSr27Thresh);
    const uint8_t cr55 = io.cr(0x55u);
    io.cr(0x55u, cr55 & kCr55Keep);
    io.sr(0x26u, kSr26Reset);
    w32(d.mmio, kQWritePtr, 0u);
    const uint8_t sr26 = static_cast<uint8_t>(kSr26Vram | sr26_size(d.qsize));
    io.sr(0x26u, static_cast<uint8_t>(sr26 | kSr26Reset));
    io.sr(0x26u, sr26);
    const uint32_t rp = r32(d.mmio, kQReadPtr) & d.qmask & ~15u;
    w32(d.mmio, kQWritePtr, rp);
    w32(d.mmio, kQBase, d.qbase);
    io.cr(0x55u, cr55);
    d.wp = d.pos = rp;
    d.avail = d.qsize - kQueueGap;
    d.hung = false;
    d.queue_on = true;
    return emit_init_3d(d);
}

bool drained_2d(const VolariDev& d) {
    for (uint32_t i = 0; i < 3u; ++i)
        if ((r32(d.mmio, kQStatus) & (kQs2dIdle | kQs2dEmpty)) != (kQs2dIdle | kQs2dEmpty)) return false;
    return true;
}

uint64_t volari_fence(FbDev* self) {
    VolariDev& d = dev_of(self);
    if (!d.queue_on || d.hung || !q_room(d, 4u)) return 0u;
    if (d.has_3d) {
        while (d.pos & 15u) q_put(d, kNil3d);
        q_put(d, kReg3d | kFence);
        q_put(d, static_cast<uint32_t>(++d.seq));
        q_put(d, kNil3d);
        q_put(d, kNil3d);
    } else {
        ++d.seq;
    }
    if (d.after_2d || d.pending_2d) {
        if (!d.drain_from) d.drain_from = d.seq;
        d.pending_2d = false;
    }
    q_publish(d);
    return d.seq;
}

bool volari_fence_passed(FbDev* self, uint64_t token) {
    VolariDev& d = dev_of(self);
    if (token <= d.retired || !d.queue_on) return true;
    if (d.has_3d && !d.hung) {
        const uint32_t hw = r32(d.mmio, kFence);
        if (static_cast<int32_t>(hw - static_cast<uint32_t>(token)) >= 0) {
            if (!d.drain_from || token < d.drain_from) return d.retired = token, true;
            if (drained_2d(d)) return d.drain_from = 0u, d.retired = token, true;
        }
    }
    if (d.hung || all_idle(d)) {
        d.retired = d.seq;
        d.drain_from = 0u;
        return true;
    }
    return false;
}

bool surf_align(uint64_t off, uint32_t pitch, uint32_t cpp, uint32_t& x, sis::Surf2d& s) {
    const uint32_t mis = static_cast<uint32_t>(off & 15u);
    if (!cpp || (mis % cpp) != 0u || off + mis > 0xFFFFFFFFu) return false;
    s = {static_cast<uint32_t>(off) - mis, pitch, cpp};
    x += mis / cpp;
    return true;
}

bool emit_2d(VolariDev& d, const gpu::Vec<sis::Op2d>& ops) {
    for (const sis::Op2d& o : ops) {
        if (!q_room(d, 2u * o.n + 4u)) return false;
        while (d.pos & 15u) q_put(d, kNil2d);
        for (uint32_t i = 0; i < o.n; ++i) {
            q_put(d, kReg2d | o.reg[i]);
            q_put(d, o.val[i]);
        }
    }
    d.after_2d = d.pending_2d = true;
    return true;
}

bool do_fill(VolariDev& d, uint64_t off, uint32_t pitch, uint32_t cpp, uint32_t x, uint32_t y,
             uint32_t w, uint32_t h, uint32_t color) {
    sis::Surf2d s{};
    if (!d.queue_on || !surf_align(off, pitch, cpp, x, s)) return false;
    if (cpp < 4u) color &= (1u << (8u * cpp)) - 1u;
    gpu::Vec<sis::Op2d> ops;
    for (uint32_t done = 0; done < h;) {
        const uint32_t rows = (h - done < sis::k2dMaxRows) ? (h - done) : sis::k2dMaxRows;
        if (!ops.resize(ops.size() + 1u) ||
            !sis::op2d_fill(sis::Gen::k315, s, x, y + done, w, rows, color, ops[ops.size() - 1u]))
            return false;
        done += rows;
    }
    if (!emit_2d(d, ops)) return false;
    ++d.fills;
    return true;
}

bool do_copy(VolariDev& d, uint64_t doff, uint32_t dpitch, uint32_t dx, uint32_t dy,
             uint64_t soff, uint32_t spitch, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h, uint32_t cpp) {
    sis::Surf2d ds{}, ss{};
    if (!d.queue_on || !surf_align(doff, dpitch, cpp, dx, ds) || !surf_align(soff, spitch, cpp, sx, ss))
        return false;
    const bool same = ds.addr == ss.addr && ds.pitch == ss.pitch;
    if (!same) {
        const uint64_t d0 = ds.addr + uint64_t{dy} * dpitch, d1 = ds.addr + uint64_t{dy + h} * dpitch;
        const uint64_t s0 = ss.addr + uint64_t{sy} * spitch, s1 = ss.addr + uint64_t{sy + h} * spitch;
        if (d0 < s1 && s0 < d1) return false;
    }
    gpu::Vec<sis::Op2d> ops;
    for (uint32_t done = 0; done < h;) {
        const uint32_t rows = (h - done < sis::k2dMaxRows) ? (h - done) : sis::k2dMaxRows;
        if (same && rows != h) return false;
        if (!ops.resize(ops.size() + 1u) ||
            !sis::op2d_copy(sis::Gen::k315, ss, sx, sy + done, ds, dx, dy + done, w, rows, ops[ops.size() - 1u]))
            return false;
        done += rows;
    }
    if (!emit_2d(d, ops)) return false;
    ++d.copies;
    return true;
}

uint32_t screen_cpp(const FbDev* f) { return (f->bpp + 7u) / 8u; }

bool volari_fill_rect(FbDev* self, uint32_t off, uint32_t pitch_px, uint32_t x, uint32_t y,
                      uint32_t w, uint32_t h, uint32_t rgb) {
    const uint32_t cpp = screen_cpp(self);
    return do_fill(dev_of(self), off, pitch_px * cpp, cpp, x, y, w, h, rgb);
}

bool volari_blit_2d(FbDev* self, uint32_t dst, uint32_t src, uint32_t pitch_px, uint32_t dx, uint32_t dy,
                    uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    const uint32_t cpp = screen_cpp(self);
    return do_copy(dev_of(self), dst, pitch_px * cpp, dx, dy, src, pitch_px * cpp, sx, sy, w, h, cpp);
}

bool volari_fill_area(FbDev* self, const Area& a, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    return do_fill(dev_of(self), a.off, a.pitch, bytes, a.x, a.y, w, h, pixel);
}

bool volari_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    return do_copy(dev_of(self), dst.off, dst.pitch, dst.x, dst.y, src.off, src.pitch, src.x, src.y, w, h, bytes);
}

bool volari_vram_clear(FbDev* self, uint64_t off, uint64_t bytes) {
    VolariDev& d = dev_of(self);
    constexpr uint32_t kRow = 4096u;
    if (((off | bytes) & 3u) != 0u || off + bytes > d.base.vram_bytes) return false;
    const uint64_t rows = bytes / kRow;
    for (uint64_t r = 0; r < rows;) {
        const uint32_t n = (rows - r < sis::k2dMaxRows) ? static_cast<uint32_t>(rows - r) : sis::k2dMaxRows;
        if (!do_fill(d, off + r * kRow, kRow, 4u, 0u, 0u, kRow / 4u, n, 0u)) return false;
        r += n;
    }
    const uint32_t tail = static_cast<uint32_t>(bytes % kRow);
    return !tail || do_fill(d, off + rows * kRow, kRow, 4u, 0u, 0u, tail / 4u, 1u, 0u);
}

uint32_t screen_pitch(uint32_t w, uint32_t depth) { return fixed::align_to(w * depth_bpp(depth) / 8u, 16u); }

bool set_mode(VolariDev& d, const modes::ModeTiming& m, uint32_t depth) {
    const uint32_t pitch = screen_pitch(m.hdisplay, depth);
    if (!sis::sr06_depth(sis::Gen::k315, depth) || uint64_t{pitch} * m.vdisplay > d.base.vram_bytes ||
        pitch / 4u > 0xFFFu)
        return false;
    (void)q_wait_idle(d);
    if (!sis::crt1_set_mode(d.io, sis::Gen::k315, m, depth, pitch)) return false;
    sis::crt1_set_start(d.io, sis::Gen::k315, 0u);
    d.scanout = 0u;
    FbDev& b = d.base;
    b.width = m.hdisplay;
    b.height = m.vdisplay;
    b.pitch = pitch;
    b.fb_bytes = size_t{pitch} * m.vdisplay;
    (void)b.set_depth(depth);
    (void)queue_setup(d);
    return true;
}

bool volari_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    VolariDev& d = dev_of(self);
    if (!(self->depths & depth_bit(depth))) return false;
    modes::ModeTiming m;
    if (!modes::mode_pick(d.edid.valid ? &d.edid : nullptr, width, height, sis::kVclkMax, m) ||
        m.hdisplay != width || m.vdisplay != height)
        return false;
    return set_mode(d, m, depth);
}

bool volari_set_scanout(FbDev* self, uint32_t off, bool vsync) {
    VolariDev& d = dev_of(self);
    if ((off & 15u) != 0u || off + self->fb_bytes > self->vram_bytes) return false;
    (void)q_wait_idle(d);
    if (vsync) d.io.wait_vretrace();
    sis::crt1_set_start(d.io, sis::Gen::k315, off);
    d.scanout = off;
    return true;
}

bool volari_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    VolariDev& d = dev_of(self);
    if (!argb64x64 || !self->pixels) return false;
    d.curs_hot_x = static_cast<int32_t>(hot_x < 64u ? hot_x : 0u);
    d.curs_hot_y = static_cast<int32_t>(hot_y < 64u ? hot_y : 0u);
    volatile uint32_t* dst = self->pixels + (d.cursor_off >> 2);
    for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = abi::cpu_to_le32(argb64x64[i]);
    mb();
    return true;
}

bool volari_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    VolariDev& d = dev_of(self);
    if (!visible) {
        w32(d.mmio, kCursCtrl, (d.cursor_off >> 10) & 0x0007FFFFu);
        return true;
    }
    int32_t cx = x - d.curs_hot_x;
    int32_t cy = y - d.curs_hot_y;
    uint32_t hx = 0u, hy = 0u;
    if (cx < 0) hx = static_cast<uint32_t>(-cx < 64 ? -cx : 63), cx = 0;
    if (cy < 0) hy = static_cast<uint32_t>(-cy < 64 ? -cy : 63), cy = 0;
    w32(d.mmio, kCursX, (hx << 16) | (static_cast<uint32_t>(cx) & 0x0FFFu));
    w32(d.mmio, kCursY, (hy << 16) | (static_cast<uint32_t>(cy) & 0x0FFFu));
    w32(d.mmio, kCursCtrl, kCursEnArgb64 | ((d.cursor_off >> 10) & 0x0007FFFFu));
    return true;
}

void volari_wait_idle_hook(FbDev* self) { (void)q_wait_idle(dev_of(self)); }
void volari_flush_hook(FbDev* self) { q_publish(dev_of(self)); }
void volari_stop_hook(FbDev* self) {
    VolariDev& d = dev_of(self);
    (void)q_wait_idle(d);
    (void)volari_cursor_move(self, 0, 0, false);
}

void volari_status(FbDev* self, gpu::Vec<char>& out) {
    const VolariDev& d = dev_of(self);
    auto put = [&](const char* s) { while (*s) (void)out.push(*s++); };
    auto num = [&](uint64_t v) {
        char b[24];
        int n = 0;
        do b[n++] = static_cast<char>('0' + v % 10u), v /= 10u;
        while (v);
        while (n) (void)out.push(b[--n]);
    };
    put(" queue="), put(d.queue_on ? (d.hung ? "stopped" : "on") : "off");
    put(" fence="), num(d.seq);
    put(" fills="), num(d.fills);
    put(" copies="), num(d.copies);
    put(" triangles="), num(d.triangles);
}

// Decode Volari VRAM size from SR14 (XG20/21/27 & XG40/42 share SiS 315 SR14 encoding)
uint32_t decode_vram_size(const vga::Io& io) {
    const uint8_t r = io.sr(0x14u);
    uint64_t size = uint64_t{1} << (20u + ((r & 0xF0u) >> 4));
    const uint32_t k = (r >> 2) & 3u;
    if (k == 1u || k == 3u) size <<= 1;
    else if (k == 2u) size += size / 2u;
    if (size < (4u << 20)) size = 4u << 20;
    return size > 0x10000000u ? 0x10000000u : static_cast<uint32_t>(size);
}

void read_edid(VolariDev& d) {
    i2c::BitBang ddc;
    edid_ddc_init(ddc, &sis::kDdcOps, const_cast<vga::Io*>(&d.io), "xgi-volari DDC");
    gpu::Vec<uint8_t> raw;
    if (!edid_read_all(ddc.ad, raw) || !modes::edid_parse(raw.data(), raw.size(), d.edid) || !d.edid.valid) return;
    d.base.edid_data = d.edid.raw.data();
    d.base.edid_len = d.edid.raw.size();
}

} // namespace

void q_put(VolariDev& d, uint32_t v) {
    d.base.pixels[(d.qbase + d.pos) >> 2] = abi::cpu_to_le32(v);
    d.pos = (d.pos + 4u) & d.qmask;
    d.avail -= 4u;
}

void q_even(VolariDev& d) {
    if (d.pos & 4u) q_put(d, nil_pkt(d));
}

void q_reg(VolariDev& d, uint32_t reg, uint32_t val) {
    q_even(d);
    q_put(d, kReg3d | reg);
    q_put(d, val);
}

void q_publish(VolariDev& d) {
    if (!d.queue_on || d.pos == d.wp) return;
    while (d.pos & 15u) q_put(d, nil_pkt(d));
    mb();
    (void)d.base.pixels[(d.qbase + ((d.pos - 4u) & d.qmask)) >> 2];
    d.wp = d.pos;
    w32(d.mmio, kQWritePtr, d.wp);
}

bool q_room(VolariDev& d, uint32_t dwords) {
    if (!d.queue_on || d.hung) return false;
    const uint32_t need = 4u * dwords + 16u;
    if (need > d.qsize / 4u) return false;
    if (((d.pos - d.wp) & d.qmask) + need > kPublishAt) q_publish(d);
    if (d.avail >= need) return true;
    q_publish(d);
    return q_poll(d, [&] {
        uint32_t rp = 0;
        if (read_rp(d, rp)) d.avail = q_space(d, rp);
        return d.avail >= need;
    });
}

void q_end_list(VolariDev& d) {
    for (uint32_t i = 0; i < kEndListCount; ++i) q_reg(d, kEndList, 2u);
    q_reg(d, kEnable1, d.en1 | kCc8b04);
    q_reg(d, kEnable1, d.en1);
    for (uint32_t i = 0; i < kCc8b00Count; ++i) q_reg(d, kEnable0, d.en0 | kCc8b00);
    q_reg(d, kEnable0, d.en0);
    d.after_2d = false;
}

bool q_wait_idle(VolariDev& d) {
    if (!d.queue_on) return true;
    q_publish(d);
    return q_poll(d, [&] { return all_idle(d); });
}

FbDev* attach(abi::IoRing* ring, uint16_t device, uintptr_t vram_va, size_t map_size,
              uintptr_t mmio, const vga::Io& io, bool probe_edid) {
    if (!vram_va || !mmio || !io.ok()) return nullptr;
    if (!sis::unlock(io)) return nullptr;

    Variant var;
    const char* name = nullptr;
    const char* info = nullptr;
    bool has_3d = false;
    switch (device) {
    case abi::kPciDevXgiVolariZ:
        var = Variant::kVolariZ;
        name = "xgi-volari-z";
        info = "XGI Volari Z7/Z9/Z11";
        has_3d = false;
        break;
    case abi::kPciDevXgiVolariV:
        var = Variant::kVolariV;
        name = "xgi-volari-v";
        info = "XGI Volari V3XT/V5/V8";
        has_3d = true;
        break;
    case abi::kPciDevXgiVolariV3:
        var = Variant::kVolariV3;
        name = "xgi-volari-v3";
        info = "XGI Volari V3";
        has_3d = true;
        break;
    default: return nullptr;
    }

    VolariDev& d = g_volari;
    d = VolariDev{};
    d.ring = ring;
    d.mmio = mmio;
    d.io = io;
    d.device = device;
    d.variant = var;
    d.has_3d = has_3d;

    d.vram = decode_vram_size(io);
    if (map_size && map_size < d.vram) d.vram = static_cast<uint32_t>(map_size);
    if (d.vram < 4u * kQueueBytes) return nullptr;

    // Layout at top of VRAM: [ ... usable VRAM ... | scratch 4K | cursor 16K | command queue 512K ]
    d.qsize = kQueueBytes;
    d.qmask = kQueueBytes - 1u;
    d.qbase = d.vram - kQueueBytes;
    d.cursor_off = (d.qbase - kCursorBytes) & ~(kCursorBytes - 1u);
    d.scratch = d.cursor_off - kScratchBytes;

    FbDev& b = d.base;
    b.name = name;
    b.hw_info = info;
    b.hw_present = true;
    b.hw_2d_accel = true;
    b.hw_cursor = true;
    b.pixels = reinterpret_cast<volatile uint32_t*>(vram_va);
    b.vram_bytes = d.scratch;
    b.depths = kDepth8 | kDepth15 | kDepth16 | kDepth32;
    b.scanout_align = 4096u;
    b.hw_set_mode = volari_set_mode;
    b.hw_set_scanout = volari_set_scanout;
    b.hw_cursor_set = volari_cursor_set;
    b.hw_cursor_move = volari_cursor_move;
    b.hw_wait_idle = volari_wait_idle_hook;
    b.hw_flush = volari_flush_hook;
    b.hw_stop = volari_stop_hook;
    b.hw_fence = volari_fence;
    b.hw_fence_passed = volari_fence_passed;
    b.hw_fill_rect = volari_fill_rect;
    b.hw_blit_2d = volari_blit_2d;
    b.hw_fill_area = volari_fill_area;
    b.hw_copy_area = volari_copy_area;
    b.hw_vram_clear = volari_vram_clear;
    b.hw_status = volari_status;

    if (probe_edid) read_edid(d);

    modes::ModeTiming m;
    if ((!d.edid.valid || !modes::mode_preferred(d.edid, sis::kVclkMax, m) || m.hdisplay > 2048u || m.vdisplay > 2048u) &&
        !modes::mode_pick(nullptr, 1024u, 768u, sis::kVclkMax, m))
        return nullptr;
    const uint32_t want = (3ull * screen_pitch(m.hdisplay, 32u) * m.vdisplay <= b.vram_bytes / 2u) ? 32u : 16u;
    if (!set_mode(d, m, want)) return nullptr;

    if (d.queue_on && d.has_3d) volari_init_pipe(b);
    b.hw_3d_accel = d.queue_on && d.has_3d;

    if (ring) {
        usr::KlogLine(*ring).s("[xgi-volari] ").s(info).s(" (").x(device, 4).s(") ")
            .u(d.vram >> 10).s(" KiB, ").u(b.width).s("x").u(b.height).s(" depth ").u(b.depth())
            .s(b.hw_3d_accel ? ", 2D+3D" : ", 2D only");
    }
    return &b;
}

} // namespace fb::volari

namespace fb {

FbDev* probe_xgi_volari_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    using namespace volari;
    if (p.vendor != abi::kPciVendXgi) return nullptr;
    const uint16_t ports = abi::pci_bar_port(p, 2);
    const uintptr_t vram_va = abi::pci_bar_va(p, 0);
    const uintptr_t mmio = abi::pci_bar_va(p, 1);
    const vga::Io io = sis::relocated_io(ports);
    if (!ports || !vram_va || !mmio || !io.ok()) return nullptr;
    return attach(&ring, p.device, vram_va, p.bar[0].map_size, mmio, io, true);
}

} // namespace fb
