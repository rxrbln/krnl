// NVIDIA RIVA TNT to GeForce4 (NV04-NV2x): probe, instance memory and objects, PFIFO push buffer in video memory, idle
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-riva/riva_nv3.h"
#include "drivers/nv-riva/riva_kelvin_regs.h"

#include "common/klog.h"
#include "common/cmdline.h"
#include "drivers/nv-common/nv04_vga.h"
#include "common/pci_client.h"

namespace fb::riva {

RivaDev g_riva;

void sleep_ms(RivaDev* d, uint32_t ms) {
    if (d->ring) usr::sleep_ms(*d->ring, ms);
}
uint64_t now_us(RivaDev* d) { return d->ring ? usr::clock_us(*d->ring) : 0; }

uint32_t vram_usable(const RivaDev* d) { return d->hierz_off ? d->hierz_off : d->cursor_off; }

// Bytes through the framebuffer aperture in little-endian words
void vram_bytes(RivaDev* d, uint32_t at, uint8_t* data, uint32_t n, bool write) {
    while (n) {
        const uint32_t k = at & 3u, part = n < 4u - k ? n : 4u - k;
        volatile uint32_t& word = d->base.pixels[at >> 2];
        uint8_t b[4] = {};
        if (!write || part < 4u) abi::wr_le32(b, word);
        __builtin_memcpy(write ? b + k : data, write ? data : b + k, part);
        if (write) word = abi::rd_le32(b);
        at += part, data += part, n -= part;
    }
}

uint32_t ring_get(RivaDev* d) { return rd(d, kUser + kUserGet) >> 2; }
void ring_put(RivaDev* d, uint32_t words) {
    __atomic_thread_fence(__ATOMIC_SEQ_CST); // the push words leave the write-combining buffers first
    wr(d, kUser + kUserPut, words << 2);
    d->put = words, ++d->kicks;
}
void ring_word(RivaDev* d, uint32_t v) {
    d->base.pixels[(d->push_off >> 2) + d->cur++] = abi::cpu_to_le32(v);
    ++d->words;
}
// Keep more than two 100 KiB command streams in flight while a window
// blit drains. Preserve the small reservation on low-memory boards.
constexpr uint32_t push_bytes(const RivaDev* d) {
    return d->chipset == 0x28 && d->vram >= (64u << 20) ? 256u << 10 : kPushBytes;
}
uint32_t ring_words(const RivaDev* d) { return push_bytes(d) / 4 - 1; } // the last word stays free for the jump back

bool engine_idle(RivaDev* d) { return ring_get(d) == d->put && !rd(d, kGrStatus); }

void lockup(RivaDev* d, const char* where) {
    ++d->lockups;
    d->dead = d->base.hw_lost = true;
    if (!d->ring) return;
    if (d->chipset == 0x28) {
        usr::KlogLine(*d->ring).s("[riva] NSOURCE ").x(rd(d, 0x400108)).s(" NSTATUS ").x(rd(d, 0x400104))
            .s(" TRAP ").x(rd(d, 0x400704)).s(" DATA ").x(rd(d, 0x400708)).s(" HI ").x(rd(d, 0x40070c))
            .s(" CTX ").x(rd(d, 0x40014c)).s(" CACHE GET ").x(rd(d, 0x3270));
    }
    if (d->chipset == 0x03)
        usr::KlogLine(*d->ring).s("[riva] engine lockup ").s(where).s(": CACHE1 status ").x(rd(d, nv3::kCache1Status)).s(" PGRAPH status ")
            .x(rd(d, nv3::kGrStatus)).s(" intr ").x(rd(d, nv3::kGrIntr)).s(" ").x(rd(d, nv3::kGrIntr1)).s(" PFIFO intr ").x(rd(d, kFifoIntr));
    else
        usr::KlogLine(*d->ring).s("[riva] engine lockup ").s(where).s(": GET ").x(ring_get(d)).s(" PUT ").x(d->put).s(" PGRAPH status ")
            .x(rd(d, kGrStatus)).s(" intr ").x(rd(d, kGrIntr)).s(" PFIFO intr ").x(rd(d, kFifoIntr));
}

void riva_flush(FbDev* self) { push_kick(dev_of(self)); }

void riva_wait_idle(FbDev* self) {
    RivaDev* d = dev_of(self);
    push_kick(d);
    (void)wait_for(d, engine_idle, "idle");
}

void riva_hw_status(FbDev* self, gpu::Vec<char>& out) {
    const RivaDev* d = dev_of(self);
    auto num = [&](const char* key, uint64_t v) {
        char s[24];
        int n = 0;
        do s[n++] = static_cast<char>('0' + v % 10), v /= 10;
        while (v);
        out.append(" ", 1), out.append(key, __builtin_strlen(key)), out.append("=", 1);
        while (n) out.append(&s[--n], 1);
    };
    if (d->chipset == 0x28) {
        num("core_khz", riva_pll_khz(rd(d, kPramdacNvpll), d->crystal));
        num("mem_pll_khz", riva_pll_khz(rd(d, kPramdacMpll), d->crystal));
    }
    num("gpu_xform", d->transformed), num("gpu_lit", d->lit_vertices), num("host_vtx", d->host_vertices);
    num("kicks", d->kicks), num("words", d->words), num("triangles", d->triangles), num("fills", d->fills);
    num("blits", d->blits), num("clears_3d", d->clears_3d), num("lockups", d->lockups);
}

namespace {

void inst_w(RivaDev* d, uint32_t at, uint32_t v) { wr(d, kPramin + at, v); }
constexpr uint32_t obj_at(uint32_t i) { return kObjBase + 16 * i; }

// Objects with the context words the X driver precomputes, so that no method needs a software handler
void init_objects(RivaDev* d, uint32_t tnt1_bus) {
    for (uint32_t at = kRamht; at < kObjBase + 16 * kObjCount; at += 4) inst_w(d, at, 0);
    const uint32_t dma2d = (obj_at(kObjVram) >> 4) * 0x10001u;
    // Kelvin checks the DMA object class on SET_CONTEXT_DMA_TEXTURE_A (0x184).
    // A classless VRAM descriptor traps on NV28 even though 2D accepts it.
    constexpr uint32_t kDmaInMemory = 0x3d;
    const uint32_t words[kObjCount][4] = {
        {kDmaDw0 | (is_kelvin(d) ? kDmaInMemory : 0u), d->vram - 1, kDmaRw, kDmaRw},
        {kObjFlags2d | cls_surf2d(d), 0, dma2d, 0},
        {kObjFlags2d | kClsRop, 0, 0, 0},
        {kObjFlags2d | kClsPattern, 2, 0, 0},
        {kObjFlags2d | kClsClip, 0, 0, 0},
        {kObjFlags2d | (d->chipset >= 0x11 ? kClsBlit10 : kClsBlit04), 0, dma2d, 0}, // GeForce 256 has the old one only
        {kObjFlags2d | kClsGdi, 2, 0, 0},
        {is_nv10(d) ? kClsSurf3d10 : kClsSurf3d04, 0, dma2d, 0},
        {is_nv10(d) ? kClsTri10 : kClsTri04, 0, dma2d, 0},
        {tcl_class(d), 0, 0, 0}, // as nouveau's objects of the class
        // TNT1 reads its push buffer through PCI at the aperture's bus address
        {kDmaDw0 | 0x2u | (tnt1_bus ? 0x00020000u : 0u), push_bytes(d) - 1, (d->push_off + tnt1_bus) | kDmaRw, kDmaRw},
    };
    for (uint32_t i = 0; i < kObjCount; ++i) {
        for (uint32_t k = 0; k < 4; ++k) inst_w(d, obj_at(i) + 4 * k, words[i][k]);
        const bool dx6 = i == kObjSurf3d || i == kObjTri;
        if (i == kObjPush || (dx6 && (!d->has_3d || is_nv10(d))) || (i == kObjTcl && !is_nv10(d))) continue;
        ramht_insert(d, kHandle + i, kCtxValid | (i == kObjVram ? 0u : kCtxGraph) | obj_at(i) >> 4);
    }
}

void init_pgraph(RivaDev* d) {
    if (!is_nv10(d)) {
        wr(d, kGrDebug0, 0x000001ff), wr(d, kGrDebug0, 0x1230c000);
        wr(d, kGrDebug1, 0x72111101), wr(d, kGrDebug2, 0x11d5f071);
        wr(d, kGrDebug3, 0x0004ff31), wr(d, kGrDebug3, 0x4004ff31);
        wr(d, kGrIntrEn, 0), wr(d, kGrIntr, ~0u);
        wr(d, kGrCtxCtl04, 0x10010100);
        wr(d, 0x400710, ~0u), wr(d, kGrFifo, 1);
        wr(d, 0x400810, 0), wr(d, 0x400608, ~0u);
    } else if (is_kelvin(d)) {
        return kelvin_pgraph(d);
    } else {
        celsius_pgraph(d);
    }
    wr(d, kGrClipMinX, 0), wr(d, kGrClipMinY, 0), wr(d, kGrClipMaxX, 0x7fff), wr(d, kGrClipMaxY, 0x7fff);
}

} // namespace

// Objects bound to their subchannels and the 2D state that stays: plane mask pattern, raster operation
void init_channel(RivaDev* d) {
    for (uint32_t i = 0; i < kPushSkips; ++i) d->base.pixels[(d->push_off >> 2) + i] = 0;
    d->put = d->cur = kPushSkips, d->free = ring_words(d) - d->cur;
    d->s2d = nv04::State2d{};
    // NV28 copies need no destination read when the plane mask is full.
    d->s2d.source_copy = d->chipset == 0x28;
    static constexpr uint32_t kBind[] = {kObjSurf2d, kObjRop, kObjPattern, kObjClip, kObjSurf3d, kObjBlit, kObjGdi, kObjTri};
    for (uint32_t s = 0; s < 8; ++s) {
        const bool dx6 = kBind[s] == kObjSurf3d || kBind[s] == kObjTri;
        if (dx6 && is_nv10(d) && s == kScTcl) push1(d, s, kMthdObject, kHandle + kObjTcl);
        else if (!dx6 || (d->has_3d && !is_nv10(d))) push1(d, s, kMthdObject, kHandle + kBind[s]);
    }
    push1(d, kScRop, kRopRop, kRopMasked);
    const uint32_t pat[] = {2, 0, 1, 0, ~0u, ~0u, ~0u}; // LE mono, 8x8, mono, colour 0, colour 1, all ones
    push(d, kScPattern, kPatMonoFmt, pat, 7);
    push1(d, kScGdi, kGdiMonoFmt, 2);
    if (is_kelvin(d)) {
        kelvin_channel(d);
        // Loading the Kelvin context invalidates the 2D surface limits.
        // Bind both DMA ranges, then the surface, ROP and pattern used
        // by each drawing class. PRAMIN object flags alone trap on NV28.
        const uint32_t dma[2] = {kHandle + kObjVram, kHandle + kObjVram};
        push(d, kScSurf2d, 0x184, dma, 2);
        push1(d, kScGdi, 0x198, kHandle + kObjSurf2d);
        push1(d, kScGdi, 0x18c, kHandle + kObjRop);
        push1(d, kScGdi, 0x188, kHandle + kObjPattern);
        push1(d, kScGdi, 0x2fc, 1);
        push1(d, kScBlit, 0x19c, kHandle + kObjSurf2d);
        push1(d, kScBlit, 0x190, kHandle + kObjRop);
        push1(d, kScBlit, 0x18c, kHandle + kObjPattern);
        push1(d, kScBlit, 0x2fc, 1);
    } else if (is_celsius(d)) {
        celsius_channel(d);
    } else if (d->has_3d) { // video memory for both buffers and textures, the 3D surfaces of the triangle
        const uint32_t dma[3] = {kHandle + kObjVram, kHandle + kObjVram, kHandle + kObjSurf3d};
        push(d, kScSurf3d, kS3DmaColor, dma, 2);
        push(d, kScTri, kTriDmaA, dma, 3);
    }
    push_kick(d);
}

// The verified WUXGA mode uses head B. Keep routing and pitch fixed and
// change just its linear start address, after the drawing engine drains.
constexpr uint32_t kPanelStart = kPcrtcStart + nv04::kHeadStride;
constexpr uint32_t kPanelConfig = kPanelStart + 4, kStartHsync = 2;

bool panel_flip(FbDev* self, uint32_t off, bool vsync) {
    RivaDev* d = dev_of(self);
    const uint64_t end = uint64_t{off} + self->fb_bytes;
    if (d->dead || (off & 31u) || end > vram_usable(d) || end > d->bar1) return false;
    push_kick(d);
    // A full-screen draw can just exceed the normal poll budget. Avoid
    // sleeping a scheduler tick between drawing and updating the CRTC.
    if (!wait_for(d, engine_idle, "panel flip", 6000)) return false;
    if (vsync && d->ring) {
        auto io = vga_of(d);
        io.in = [](void* ctx, uintptr_t port) { return r8(static_cast<RivaDev*>(ctx)->regs, nv04::vga_window(port, 1)); };
        io.wait_vretrace();
    }
    wr(d, kPanelStart, off);
    d->scan_off = off;
    return true;
}

// On the D800 the BIOS can expose only a scaled VBE surface even when
// the second flat-panel generator is already clocked for 1920x1200.
// Change only the source raster on this known, tied-head configuration.
bool native_panel(RivaDev* d) {
    constexpr uint32_t fp = 0x682800, pitch = 1920 * 4, bytes = pitch * 1200;
    FbDev& b = d->base;
    if (d->chipset != 0x28 || b.width != 1024 || b.height != 768 || b.pitch != 4096 ||
        bytes > vram_usable(d) || bytes > d->bar1 || rd(d, fp) != 1199 || rd(d, fp + 4) != 1234 ||
        rd(d, fp + 32) != 1919 || rd(d, fp + 36) != 2183 || (rd(d, fp + 0x48) & ~0x300u) != 0x10100000 ||
        rd(d, 0x602800) || rd(d, 0x600800)) return false;

    modes::ModeTiming m{};
    m.hdisplay = 1920, m.htotal = 2184, m.vdisplay = 1200, m.vtotal = 1235;
    // CRTC sync near the frame boundary. The panel generates its own sync.
    m.hsync_start = m.htotal - 80, m.hsync_end = m.htotal - 56;
    m.vsync_start = m.vtotal - 5, m.vsync_end = m.vtotal - 4;
    vga::Crtc c;
    if (!vga::crtc_from_mode(m, pitch / 8, c)) return false;
    const nv04::CrtcExt ext = nv04::crtc_ext(c);
    const auto io = vga_of(d);
    if (io.cr(0x44) != 7) return false;
    const uint8_t lock = io.cr(0x1f);
    io.cr(0x1f, 0x57);
    if (io.cr(0x28) != 0x83 || io.cr(0x33) != 0x31) {
        if (lock != 3) io.cr(0x1f, 0x99);
        return false;
    }
    // CR11 protects CR00..07. Save all fields before changing the
    // source, and restore the VBE mode if size or pitch fails to latch.
    constexpr uint8_t fields[] = {0x19, 0x1a, 0x25, 0x2d, 0x41, 0, 1, 2, 3, 4, 5, 6, 7, 9, 0x10, 0x12, 0x13, 0x15, 0x16, 0x11};
    uint8_t saved[sizeof(fields)]{};
    for (unsigned i = 0; i < sizeof(fields); ++i) saved[i] = io.cr(fields[i]);
    constexpr uint32_t kModeMask = 3u << 8, kNative = 2u << 8;
    const uint32_t control = rd(d, fp + 0x48);
    const uint8_t shadow = io.cr(0x21);
    // Disable output before unlocking the shadow timings. The D800 BIOS
    // leaves CR53/54 blocking updates even when CR01 reads back correctly.
    const uint8_t lock53 = io.cr(0x53), lock54 = io.cr(0x54);
    constexpr uint32_t kOutputOff = 0x20000022;
    wr(d, fp + 0x48, kOutputOff);
    sleep_ms(d, 50);
    io.cr(0x21, shadow | 0xfa);
    io.cr(0x53, 0), io.cr(0x54, 0);
    const uint8_t protect = io.cr(0x11) & 0x80;
    io.unlock_crtc();
    io.cr(0x19, (io.cr(0x19) & 0x1f) | ext.repaint0);
    io.cr(0x1a, io.cr(0x1a) & ~4u);
    io.cr(0x25, (io.cr(0x25) & 0xe0) | ext.screen);
    io.cr(0x2d, (io.cr(0x2d) & 0xf0) | ext.horiz);
    io.cr(0x41, (io.cr(0x41) & 0xaa) | ext.extra);
    for (uint8_t i : fields)
        if (i < 0x19 && i != 0x11) io.cr(i, c.r[i]);
    io.cr(0x11, protect | c.r[0x11]);
    bool applied = io.cr(1) == c.r[1] && io.cr(0x12) == c.r[0x12] && io.cr(0x13) == c.r[0x13] &&
                         (io.cr(0x19) & 0xe0) == ext.repaint0 && (io.cr(0x25) & 0x0f) == (ext.screen & 0x0f) &&
                         (io.cr(0x2d) & 0x0f) == ext.horiz && (io.cr(7) & 0x42) == (c.r[7] & 0x42);
    if (applied) {
        // Native mode always reports unity. In automatic scaling mode the
        // ratio instead measures the source actually reaching the panel.
        wr(d, fp + 0x48, control & ~kModeMask);
        sleep_ms(d, 80);
        applied = rd(d, fp + 0x8c) == 0x10001000;
        if (!applied) {
            wr(d, fp + 0x48, kOutputOff);
            sleep_ms(d, 50);
            io.cr(0x21, shadow | 0xfa);
        }
    }
    if (!applied) {
        io.unlock_crtc();
        for (unsigned i = 0; i < sizeof(fields); ++i) io.cr(fields[i], saved[i]);
        io.cr(0x53, lock53), io.cr(0x54, lock54);
    }
    io.cr(0x21, shadow);
    if (lock != 3) io.cr(0x1f, 0x99);
    wr(d, fp + 0x48, applied ? (control & ~kModeMask) | kNative : control);
    if (!applied) return false;
    b.width = m.hdisplay, b.height = m.vdisplay, b.pitch = pitch, b.fb_bytes = bytes;
    b.hw_info = "NV28M native panel";
    b.hw_depth24 = true; // Kelvin pairs 32-bit color with Z24S8.
    const uint32_t config = rd(d, kPanelConfig);
    wr(d, kPanelConfig, kStartHsync);
    if (rd(d, kPanelConfig) == kStartHsync) b.hw_set_scanout = panel_flip;
    else wr(d, kPanelConfig, config); // retain hardware copies
    return true;
}

// NV28M on the Latitude D800. Firmware has already routed the panel and
// programmed its scaler. The desktop CRT path cannot reproduce that state.
// The 2D/3D methods address VRAM from BAR1 offset zero, as does the server.
bool adopt_panel(RivaDev* d, const abi::PciDevInfo& p) {
    const uint64_t bytes = uint64_t{p.fb_boot_pitch} * p.fb_boot_height;
    if (d->chipset != 0x28 || p.fb_boot_bar != 1 || p.fb_boot_off != 0 || p.fb_boot_bpp != 32 ||
        !p.fb_boot_width || !p.fb_boot_height || p.fb_boot_width > kMaxCoord || p.fb_boot_height > kMaxCoord ||
        p.fb_boot_pitch < p.fb_boot_width * 4 || (p.fb_boot_pitch & 63) || p.fb_boot_pitch >= 65536 ||
        bytes > vram_usable(d) || bytes > p.bar[1].map_size) return false;
    FbDev& b = d->base;
    b.width = p.fb_boot_width, b.height = p.fb_boot_height, b.pitch = p.fb_boot_pitch;
    b.fb_bytes = static_cast<size_t>(bytes);
    b.set_depth(32);
    init_card(d, 0);
    if (d->dead) return false; // allow the boot framebuffer fallback
    // Copy into the existing scanout. Neither linear nor tiled flips can
    // assume that the laptop panel is attached to the first CRTC.
    b.hw_set_mode = nullptr, b.hw_set_scanout = nullptr;
    b.depths = kDepth32;
    b.hw_depth24 = true;
    b.hw_info = "NV28M firmware panel";
    return true;
}

// Engine, channel and hooks of a card whose chipset, memory and apertures are known
void init_card(RivaDev* d, uint32_t tnt1_bus) {
    wr(d, kPmcIntrEn, 0);
    wr(d, kPmcEnable, 0xffff00ffu), wr(d, kPmcEnable, 0xffffffffu);
    wr(d, kPtimerNum, 8), wr(d, kPtimerDen, 3), wr(d, kPtimerIntrEn, 0), wr(d, kPtimerIntr, ~0u);
    if (d->chipset >= 0x10)
        for (uint32_t i = 0; i < 8; ++i) wr(d, kPfbTile + 16 * i, 0), wr(d, kPfbTile + 4 + 16 * i, d->vram - 1);
    init_objects(d, tnt1_bus);
    init_pgraph(d);
    init_pfifo(d, obj_at(kObjPush) >> 4, kPush1Dma, kFetch32);
    init_channel(d);

    d->base.vram_bytes = vram_usable(d);
    d->base.hw_present = d->base.hw_2d_accel = true;
    d->base.hw_3d_accel = d->has_3d;
    d->base.hw_status = riva_hw_status;
    d->base.hw_flush = riva_flush, d->base.hw_wait_idle = riva_wait_idle;
    d->base.hw_set_mode = riva_hw_set_mode, d->base.hw_set_scanout = riva_hw_set_scanout;
    d->base.scanout_align = 4096;
    d->base.depths = kDepth8 | kDepth15 | kDepth16 | kDepth32; // the CRTC scans no packed 24 bit pixels
    init_2d(d->base);
    if (d->has_3d) init_pipe(d->base);
    if (is_kelvin(d)) kelvin_pipe(d->base);
    else if (is_celsius(d) && d->has_3d) celsius_pipe(d->base);
    riva_wait_idle(&d->base); // the channel runs
    init_tiles(d);
}

} // namespace fb::riva

namespace fb {
using namespace riva;

// RIVA 128 (NV03), TNT (NV04), TNT2 (NV05), GeForce 256/2/4 MX (NV1x) and GeForce 3/4 Ti (NV2x); others return nullptr
FbDev* probe_nv_riva_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    const uintptr_t regs = abi::pci_bar_va(p, 0), fb_va = abi::pci_bar_va(p, 1);
    if (!regs || !fb_va || p.bar[0].map_size < (16u << 20)) return nullptr;
    const uint32_t boot0 = r32(regs, kPmcBoot0);
    uint32_t chipset = 0;
    if (boot0 & 0x1f000000u) chipset = (boot0 & 0x1ff00000u) >> 20;
    else if ((boot0 & 0xff00fff0u) == 0x20004000u) chipset = boot0 & 0x00f00000u ? 0x05 : 0x04;
    else if ((boot0 & 0xffff0000u) == 0x00030000u) return nv3::probe_nv3(ring, p, regs, fb_va, boot0);
    if (chipset < 0x04 || chipset > 0x2f || chipset == 0x1a || chipset == 0x1f) return nullptr; // nForce: memory from the host bridge
    RivaDev& d = g_riva;
    d = RivaDev{};
    d.ring = &ring, d.regs = regs, d.chipset = chipset, d.base.name = "nv-riva";
    d.has_3d = true;
    const uint32_t pfb = r32(regs, kPfbBoot0), strap = r32(regs, kPextdevBoot0);
    if (chipset < 0x10) {
        static constexpr uint32_t kMb[4] = {32, 4, 8, 16};
        d.vram = (pfb & 0x100u ? ((pfb >> 12 & 15u) * 2 + 2) : kMb[pfb & 3u]) << 20;
    } else {
        d.vram = r32(regs, kPfbSize) & 0xfff00000u;
    }
    d.crystal = strap & 0x40u ? 14318 : 13500;
    const uint32_t impl = p.device & 0x0ff0u;
    if ((impl == 0x0170 || impl == 0x0180 || impl >= 0x0250) && (strap & (1u << 22))) d.crystal = 27000;
    d.bar1 = p.bar[1].map_size < (1ull << 32) ? static_cast<uint32_t>(p.bar[1].map_size) : 0u;
    if (p.bar[1].map_size < d.vram) d.vram = static_cast<uint32_t>(p.bar[1].map_size);
    if (d.vram < (4u << 20)) return nullptr;
    d.push_off = d.vram - kRaminReserve - push_bytes(&d);
    d.scratch_off = d.push_off - kScratchBytes, d.cursor_off = d.scratch_off - kCursorBytes;
    if (const uint32_t hz = kelvin_hierz_bytes(&d)) {
        if (hz >= d.cursor_off) return nullptr;
        d.hierz_off = (d.cursor_off - hz) & ~4095u;
    }
    usr::KlogLine(ring).s("[riva] NV").x(chipset, 2).s(" (").x(p.device, 4).s("), ").u(d.vram >> 20).s(" MB, crystal ").u(d.crystal).s(" kHz")
        .s(is_kelvin(&d) ? ", kelvin 3D" : is_celsius(&d) ? ", celsius 3D" : "");

    d.base.pixels = reinterpret_cast<volatile uint32_t*>(fb_va);
    if (p.device == 0x0286) {
        for (uint32_t head = 0; head < 2; ++head) {
            const uint32_t fp = 0x680800 + head * 0x2000;
            usr::KlogLine(ring).s("[riva] FP head ").u(head).s(" size ").u((rd(&d, fp+32)&4095)+1).s("x").u((rd(&d, fp)&4095)+1)
                .s(" total ").u((rd(&d, fp+36)&4095)+1).s("x").u((rd(&d, fp+4)&4095)+1).s(" control ").x(rd(&d, fp+72));
        }
        if (!adopt_panel(&d, p)) {
            if (!d.dead) usr::KlogLine(ring).s("[riva] NV28M needs a 32-bit linear VBE mode at BAR1 offset zero");
            return nullptr;
        }
        if (usr::cmdline_has(ring, "vbe=1920x1200")) native_panel(&d);
        usr::KlogLine(ring).s("[riva] FP ctl ").x(rd(&d, 0x682848)).s(" ratio ").x(rd(&d, 0x68288c));
        usr::KlogLine(ring).s("[riva] NV28M panel ").u(d.base.width).s("x").u(d.base.height)
            .s(" pitch ").u(d.base.pitch);
        return &d.base;
    }
    init_card(&d, (p.device & 0x0fffu) == 0x0020 ? static_cast<uint32_t>(p.bar[1].addr) : 0u);
    if (!riva_display_init(&d)) return nullptr;
    return &d.base;
}

} // namespace fb
