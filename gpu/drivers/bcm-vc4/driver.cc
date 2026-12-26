// Raspberry Pi display through the VideoCore's property mailbox, 3D on the V3D of the VideoCore IV (BCM2835 - BCM2837)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/acpi.h"
#include "abi/platform.h"
#include "hal/bcm_mbox.h"
#include "common/hwio.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "drivers/bcm-vc4/pipe.h"
#include "drivers/common/mode.h"
#include "drivers/fb_drv.h"

namespace fb {
namespace {

using namespace hal::bcm;

constexpr uint32_t kDmaTotalBytes  = 5u * 4096u; // 4 KiB mailbox + 16 KiB 64x64 ARGB cursor
constexpr uint32_t kCursorOffBytes = 4096u;

struct BcmVc4Dev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    uintptr_t mbox_va = 0;
    volatile uint32_t* mbox_buf = nullptr;
    uint64_t mbox_pa = 0;
    uint32_t alias = kVcBusAliasUncached; // of RAM on the bus
    uint32_t* cursor_buf = nullptr;
    uint64_t cursor_pa = 0;
    uint64_t fb_phys = 0;
    uint32_t virt_height = 0;
    uint8_t  edid_raw[256]{};
    size_t   edid_len = 0;
    modes::EdidInfo edid{};
};

BcmVc4Dev g_vc4{};

inline BcmVc4Dev& dev_of(FbDev* self) {
    return *reinterpret_cast<BcmVc4Dev*>(self);
}

bool mbox_call(BcmVc4Dev& d) {
    return hal::bcm::mbox_call(
        d.mbox_va, d.mbox_buf, d.mbox_pa, d.alias, kMboxPropCh,
        usr::mmio_le_r32, usr::mmio_le_w32, usr::io_mb, usr::io_mb);
}

bool read_edid_block(BcmVc4Dev& d, uint32_t block_num, uint8_t out[128]) {
    volatile uint32_t* b = d.mbox_buf;
    for (uint32_t i = 0; i < 40u; ++i) b[i] = 0u;
    b[0]  = 40u * 4u;
    b[1]  = 0u;
    b[2]  = kTagGetEdidBlock;
    b[3]  = 136u; // 4B block_num + 4B status + 128B EDID
    b[4]  = 4u;
    b[5]  = block_num;
    b[6]  = 0u;
    b[39] = 0u;
    if (!mbox_call(d) || b[6] != 0u) return false;
    for (uint32_t w = 0; w < 32u; ++w) {
        const uint32_t v = b[7u + w];
        out[w * 4u + 0u] = static_cast<uint8_t>(v & 0xFFu);
        out[w * 4u + 1u] = static_cast<uint8_t>((v >> 8) & 0xFFu);
        out[w * 4u + 2u] = static_cast<uint8_t>((v >> 16) & 0xFFu);
        out[w * 4u + 3u] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    }
    return true;
}

void probe_edid(BcmVc4Dev& d) {
    d.edid_len = 0;
    d.edid = modes::EdidInfo{};
    if (!read_edid_block(d, 0u, d.edid_raw)) return;
    d.edid_len = 128u;
    if (d.edid_raw[126] >= 1u && read_edid_block(d, 1u, d.edid_raw + 128u)) {
        d.edid_len = 256u;
    }
    if (modes::edid_parse(d.edid_raw, d.edid_len, d.edid) && d.edid.valid) {
        d.base.edid_data = d.edid_raw;
        d.base.edid_len  = d.edid_len;
    } else {
        d.edid_len = 0;
        d.base.edid_data = nullptr;
        d.base.edid_len  = 0;
    }
}

// pixels[0] at the frame's memory after the firmware placed it at bus address phys
bool follow_buffer(BcmVc4Dev& d, uint64_t phys) {
    uint64_t va = 0;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&va), sizeof(va), abi::kDevMapPhys, 112);
    q.aux[0] = phys, q.aux[1] = d.base.vram_bytes;
    if (usr::ring_call(*d.ring, q) != 0 || !va) {
        usr::KlogLine(*d.ring).s("bcm-vc4: cannot map the frame at ").x(phys);
        return false;
    }
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(va));
    return true;
}

bool vc4_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) { // depth 16 or 32
    BcmVc4Dev& d = dev_of(self);
    if (width < 320u || height < 200u || width > 4096u || height > 2160u) return false;
    if (bpp != 32u && bpp != 16u) return false;

    const uint32_t bpp_bytes = bpp / 8u;
    const uint64_t frame_bytes = static_cast<uint64_t>(width) * height * bpp_bytes;
    if (frame_bytes > self->vram_bytes) return false;
    const uint32_t req_virt_h = (frame_bytes * 2u <= self->vram_bytes) ? (height * 2u) : height;

    hal::bcm::MboxFb got{};
    if (!hal::bcm::mbox_init_fb(d.mbox_buf, width, height, req_virt_h, bpp, [&] { return mbox_call(d); }, got)) {
        return false;
    }
    if (d.fb_phys && got.phys != d.fb_phys) return false;
    if (static_cast<uint64_t>(got.pitch) * got.height > self->vram_bytes) return false;
    // The firmware may put the frame elsewhere: the CPU mapping follows it, peers read vram_bus at each use
    if (got.phys != self->vram_bus && !follow_buffer(d, got.phys)) return false;
    self->vram_bus = got.phys;

    self->width    = got.width;
    self->height   = got.height;
    self->pitch    = got.pitch;
    (void)self->set_depth(got.bpp);
    self->fb_bytes = static_cast<size_t>(got.pitch) * got.height;
    d.virt_height  = got.virt_height;
    return true;
}

bool vc4_set_scanout(FbDev* self, uint32_t vram_off, bool /*vsync*/) {
    BcmVc4Dev& d = dev_of(self);
    if (!self->pitch || !self->bpp) return false;
    if (static_cast<uint64_t>(vram_off) + self->fb_bytes > self->vram_bytes) return false;
    const uint32_t bpp_bytes = self->bpp / 8u;
    if (!bpp_bytes) return false;
    const uint32_t y_off = vram_off / self->pitch;
    const uint32_t x_off = (vram_off % self->pitch) / bpp_bytes;
    if (y_off + self->height > d.virt_height) return false;

    volatile uint32_t* b = d.mbox_buf;
    b[0] = 8u * 4u;
    b[1] = 0u;
    b[2] = kTagSetVirtOffset;
    b[3] = 8u;
    b[4] = 8u;
    b[5] = x_off;
    b[6] = y_off;
    b[7] = 0u;
    return mbox_call(d);
}

void vc4_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out) {
    BcmVc4Dev& d = dev_of(self);
    const uint32_t bpp_bytes = self->bpp ? (self->bpp / 8u) : 4u;
    if (d.edid.valid && !d.edid.modes.empty()) {
        for (size_t i = 0; i < d.edid.modes.size(); ++i) {
            const auto& m = d.edid.modes[i];
            if (static_cast<uint64_t>(m.hdisplay) * m.vdisplay * bpp_bytes > self->vram_bytes) continue;
            abi::DrmModeInfo info{};
            info.width       = m.hdisplay;
            info.height      = m.vdisplay;
            info.refresh_hz  = modes::mode_refresh(m);
            info.clock_khz   = m.clock;
            info.hsync_start = m.hsync_start;
            info.hsync_end   = m.hsync_end;
            info.htotal      = m.htotal;
            info.vsync_start = m.vsync_start;
            info.vsync_end   = m.vsync_end;
            info.vtotal      = m.vtotal;
            info.flags       = (m.preferred ? abi::kDrmModeFlagPreferred : 0u) |
                               ((m.hdisplay == self->width && m.vdisplay == self->height) ? abi::kDrmModeFlagCurrent : 0u) |
                               ((m.flags & modes::kModePHSync) ? abi::kDrmModeFlagPHSync : 0u) |
                               ((m.flags & modes::kModeNHSync) ? abi::kDrmModeFlagNHSync : 0u) |
                               ((m.flags & modes::kModePVSync) ? abi::kDrmModeFlagPVSync : 0u) |
                               ((m.flags & modes::kModeNVSync) ? abi::kDrmModeFlagNVSync : 0u);
            out.push(info);
        }
        if (!out.empty()) return;
    }
    abi::DrmModeInfo cur{};
    cur.width      = self->width;
    cur.height     = self->height;
    cur.refresh_hz = 60u;
    cur.flags      = abi::kDrmModeFlagPreferred | abi::kDrmModeFlagCurrent;
    out.push(cur);
}

bool vc4_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    BcmVc4Dev& d = dev_of(self);
    volatile uint32_t* b = d.mbox_buf;
    b[0] = 10u * 4u;
    b[1] = 0u;
    b[2] = kTagSetCursorState;
    b[3] = 16u;
    b[4] = 16u;
    b[5] = visible ? 1u : 0u;
    b[6] = static_cast<uint32_t>(x);
    b[7] = static_cast<uint32_t>(y);
    b[8] = 0u; // display coordinates
    b[9] = 0u;
    return mbox_call(d) && b[5] == 0u;
}

bool vc4_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    BcmVc4Dev& d = dev_of(self);
    if (!d.cursor_buf || d.cursor_pa >= 0x40000000ULL) return false;
    if (argb64x64) {
        for (uint32_t i = 0; i < 64u * 64u; ++i) d.cursor_buf[i] = argb64x64[i];
    } else {
        for (uint32_t i = 0; i < 64u * 64u; ++i) d.cursor_buf[i] = 0u;
        for (uint32_t y = 0; y < 14u; ++y) {
            for (uint32_t x = 0; x <= y && x < 10u; ++x) {
                const bool border = (x == 0u || x == y || y == 13u);
                d.cursor_buf[y * 64u + x] = border ? 0xFF000000u : 0xFFFFFFFFu;
            }
        }
        hot_x = 0u;
        hot_y = 0u;
    }
    usr::io_mb();

    volatile uint32_t* b = d.mbox_buf;
    b[0]  = 12u * 4u;
    b[1]  = 0u;
    b[2]  = kTagSetCursorInfo;
    b[3]  = 24u;
    b[4]  = 24u;
    b[5]  = 64u;
    b[6]  = 64u;
    b[7]  = 0u;
    b[8]  = static_cast<uint32_t>(d.cursor_pa) | d.alias;
    b[9]  = hot_x & 63u;
    b[10] = hot_y & 63u;
    b[11] = 0u;
    return mbox_call(d) && b[5] == 0u;
}

bool v3d_firmware(void* ctx, uint32_t tag, uint32_t* values, uint32_t words) {
    BcmVc4Dev& d = *static_cast<BcmVc4Dev*>(ctx);
    return hal::bcm::mbox_tag(d.mbox_buf, tag, values, words, [&] { return mbox_call(d); });
}

vc4::Device g_v3d;

// Silent without a V3D that answers: the display works without one
bool v3d_bring_up(abi::IoRing& ring, FbDev& display, vc4::Device& d) {
    abi::PlatformDevInfo gpu{};
    if (&display != &g_vc4.base || !usr::find_platform_dev(ring, abi::kPlatformBcmV3d, gpu)) return false;
    if (!usr::dt_compat_is(gpu, "brcm,bcm2835-v3d") || !gpu.mmio_va || gpu.mmio_size < vc4::reg::kWindow) return false;
    d.ring = &ring, d.display = &display;
    d.win = static_cast<uintptr_t>(gpu.mmio_va), d.irq = gpu.irq;
    d.alias = g_vc4.alias, d.firmware = v3d_firmware, d.firmware_ctx = &g_vc4;
    if (!vc4::power(d, true) || !vc4::read_ident(d)) return (void)vc4::power(d, false), false;
    vc4::quiesce(d);
    d.irq_claimed = d.irq && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, d.irq, 0, 0, 0, 0x3e4)) == 0;
    vc4::hw_init(d);
    vc4::log_ident(d);
    return true;
}

} // namespace

void attach_bcm_vc4_v3d(abi::IoRing& ring, FbDev& display) {
    vc4::Device& d = g_v3d;
    d.ready = v3d_bring_up(ring, display, d);
    // No 3D unless binner, renderer and interrupt path work
    if (d.ready && !vc4::selftest(d, vc4::g_pipe.queue)) {
        d.ready = false;
        vc4::quiesce(d), (void)vc4::power(d, false);
        vc4::bin_free(d, vc4::g_pipe.queue.offered);
    }
    if (!d.ready) return;
    vc4::attach_memory(display, d);
    vc4::attach_draw(display);
    vc4::attach_queries(display);
    display.hw_3d_accel = display.hw_stencil = true;
    display.pipe_tex_vram = true;    // server memory is not contiguous
    display.pipe_native_only = true; // what the driver refuses is not drawn in software
    display.hw_info = "bcm-vc4 V3D 2.1";
}

FbDev* probe_bcm_vc4(abi::IoRing& ring, const abi::PlatformDevInfo& dev) {
    if (dev.kind != abi::kPlatformBcmVc4Disp || !dev.mmio_va || dev.mmio_size < 0x40u) return nullptr;

    abi::FbBootInfo info{};
    auto request = [&](uint32_t len) {
        return usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                                  reinterpret_cast<uintptr_t>(&info), len, 6, 111));
    };
    int32_t rc = request(sizeof(info));
    if (rc == abi::kErrInval) rc = request(offsetof(abi::FbBootInfo, scanout_dma));
    if (rc == abi::kErrInval) rc = request(offsetof(abi::FbBootInfo, fb_dma));
    if (rc != 0 || info.present == 0 || info.fb_va == 0 || info.width == 0 || info.height == 0) {
        return nullptr;
    }

    uint64_t dma_pa = 0;
    uint64_t dma_va = 0;
    abi::Sqe dma = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, kDmaTotalBytes, 0, 134);
    dma.aux[0] = reinterpret_cast<uintptr_t>(&dma_pa);
    dma.aux[1] = reinterpret_cast<uintptr_t>(&dma_va);
    if (usr::ring_call(ring, dma) != 0 || !dma_pa || !dma_va || dma_pa + kDmaTotalBytes > 0x40000000ULL) {
        return nullptr;
    }

    g_vc4 = BcmVc4Dev{};
    g_vc4.ring       = &ring;
    g_vc4.mbox_va    = static_cast<uintptr_t>(dev.mmio_va);
    g_vc4.mbox_buf   = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(dma_va));
    g_vc4.mbox_pa    = dma_pa;
    g_vc4.alias      = vc_ram_alias(dev.mmio_phys);
    g_vc4.cursor_buf = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(dma_va) + kCursorOffBytes);
    g_vc4.cursor_pa  = dma_pa + kCursorOffBytes;
    g_vc4.fb_phys    = info.fb_dma;
    g_vc4.virt_height = info.pitch ? static_cast<uint32_t>(info.mapped_bytes / info.pitch) : info.height;

    FbDev& fb = g_vc4.base;
    fb.name           = "bcm-vc4";
    fb.hw_present     = true;
    fb.hw_info        = "VideoCore Property Mailbox KMS";
    fb.width          = info.width;
    fb.height         = info.height;
    fb.pitch          = info.pitch;
    (void)fb.set_depth(info.bpp);
    fb.depths         = kDepth16 | kDepth32; // the firmware's 16 bpp is RGB565
    fb.pixels         = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.fb_va));
    fb.fb_bytes       = static_cast<size_t>(info.pitch) * info.height;
    fb.fb_dma         = info.fb_dma;
    fb.vram_bus       = info.fb_dma; // else known after the first mode set
    fb.vram_bytes     = info.mapped_bytes;
    fb.scanout_align  = 4096u;
    fb.hw_set_mode    = vc4_set_mode;
    fb.hw_set_scanout = vc4_set_scanout;
    fb.hw_get_modes   = vc4_get_modes;

    probe_edid(g_vc4);

    // Probe VideoCore hardware cursor support; fall back to SW cursor if unsupported (e.g. QEMU).
    if (vc4_cursor_move(&fb, 0, 0, false)) {
        fb.hw_cursor      = true;
        fb.hw_cursor_set  = vc4_cursor_set;
        fb.hw_cursor_move = vc4_cursor_move;
    }

    usr::KlogLine(ring).s("bcm-vc4: ").u(fb.width).s("x").u(fb.height).s("x").u(fb.bpp)
        .s(" edid=").u(static_cast<uint32_t>(g_vc4.edid_len))
        .s(fb.hw_cursor ? " hwcursor" : " swcursor");
    return &fb;
}

} // namespace fb
