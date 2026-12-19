// matrox-mga: mga_2d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mga_internal.h"

namespace fb::mga {


// What follows waits for the drawing before. DWGSYNC keeps its value, the number of the last submission: the card mixes
// the bits of different ones written right after each other.
void mga_draw_sync(MgaDev* m) {
    if (!m->dma_enabled || mga_is_storm(m)) return;
    mga_align_block(m);
    mga_emit(m, kMgaDmaPad, 0u);
    mga_emit(m, kMgaDmaPad, 0u);
    mga_emit(m, kMgaDwgSync, static_cast<uint32_t>(m->seq) << 2);
    mga_emit(m, kMgaDwgSync, static_cast<uint32_t>(m->seq) << 2);
}

// Draws only touch pixels x0 <= x < x1, y0 <= y < y1; dst_add: the origin in pixels where it is part of the addresses
void mga_set_clip(MgaDev* m, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1, uint32_t pitch_px, uint32_t dst_add) {
    const uint32_t cx = (x0 & 0xFFFu) | (((x1 - 1u) & 0xFFFu) << 16);
    const uint32_t yt = y0 * pitch_px + dst_add;
    const uint32_t yb = (y1 - 1u) * pitch_px + dst_add;
    if (cx == m->last_cxbndry && yt == m->last_ytop && yb == m->last_ybot) return;
    // Force reset of internal CLIPDIS latch on G400/G550 (mga_submit.c:119-124)
    if (mga_is_g400(m) && m->last_dwgctl != 0xFFFFFFFFu) {
        mga_align_block(m);
        mga_emit(m, kMgaDwgCtl,         m->last_dwgctl);
        mga_emit(m, kMgaLen | kMgaExec, 0x80000000u);
        mga_emit(m, kMgaDwgCtl,         m->last_dwgctl);
        mga_emit(m, kMgaLen | kMgaExec, 0x80000000u);
    }
    m->last_cxbndry = cx;
    m->last_ytop    = yt;
    m->last_ybot    = yb;
    mga_emit(m, kMgaCxBndry, cx);
    mga_emit(m, kMgaYTop,    yt);
    mga_emit(m, kMgaYBot,    yb);
}

// Destination in pixels where the chip has no DSTORG and SRCORG: YDSTORG, part of the clip and source addresses
uint32_t mga_storm_org(const MgaDev* m, uint32_t off, uint32_t cpp) { return mga_is_storm(m) ? off / cpp : 0u; }

// The plane mask and YDSTORG are only set between these two
void mga_begin(MgaDev* m, uint32_t planes, uint32_t org) {
    if (planes != ~0u) mga_emit(m, kMgaPlnWt, planes);
    if (org) mga_emit(m, kMgaYDstOrg, org);
}
void mga_end(MgaDev* m, uint32_t planes, uint32_t org) {
    if (planes != ~0u) mga_emit(m, kMgaPlnWt, ~0u);
    if (org) mga_emit(m, kMgaYDstOrg, 0u);
}

void mga_fill(MgaDev* m, uint32_t off, uint32_t pitch, uint32_t cpp, const pipe::Rect& r, uint32_t pixel, uint32_t planes) {
    if (!planes) return;
    mga_warp_suspend(m);
    const uint32_t org = mga_storm_org(m, off, cpp);
    mga_set_clip(m, 0, 0, r.x + r.w, r.y + r.h, pitch, org);
    mga_set_reg(m, m->last_maccess, kMgaMAccess, cpp == 2 ? 1u : 2u);
    mga_set_reg(m, m->last_pitch, kMgaPitch, pitch);
    mga_set_reg(m, m->last_dst_off, kMgaDstOrg, off);
    mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, kDwgTrap | kDwgSolid | kDwgArZero | kDwgSgnZero | kDwgShiftZero | kDwgReplace);
    mga_set_reg(m, m->last_fcol, kMgaFCol, pixel);
    mga_begin(m, planes, org);
    mga_emit(m, kMgaFxBndry, (r.x + r.w) << 16 | r.x);
    mga_emit(m, kMgaYDstLen | kMgaExec, r.y << 16 | r.h);
    mga_end(m, planes, org);
    if (!m->dma_enabled) mga_mb();
}

// Copy inside one format; back: from the last pixel to the first, for an overlap; flip: the last source row comes first.
// Offsets with kMgaOrgSystem are bus addresses.
void mga_copy(MgaDev* m, uint32_t dst, uint32_t dpitch, uint32_t dx, uint32_t dy, uint32_t src, uint32_t spitch, uint32_t sx, uint32_t sy,
              uint32_t w, uint32_t h, uint32_t cpp, bool flip) {
    const bool back = !flip && dst == src && (dy > sy || (dy == sy && dx > sx));
    const uint32_t org = mga_storm_org(m, dst, cpp);
    mga_warp_suspend(m);
    mga_set_clip(m, 0, 0, dx + w, dy + h, dpitch, org);
    mga_set_reg(m, m->last_maccess, kMgaMAccess, cpp == 2 ? 1u : 2u);
    mga_set_reg(m, m->last_pitch, kMgaPitch, dpitch);
    mga_set_reg(m, m->last_src_off, kMgaSrcOrg, src);
    mga_set_reg(m, m->last_dst_off, kMgaDstOrg, dst);
    mga_set_reg(m, m->last_dwgctl, kMgaDwgCtl, kDwgBitBlt | kDwgShiftZero | (back ? 0u : kDwgSgnZero) | kDwgBfCol | kDwgReplace);
    const uint32_t row = sy + (back || flip ? h - 1u : 0u), left = mga_storm_org(m, src, cpp) + row * spitch + sx, right = left + w - 1u;
    mga_begin(m, ~0u, org);
    if (back) mga_emit(m, kMgaSgn, 5u);
    mga_emit(m, kMgaAr5, back || flip ? 0u - spitch : spitch);
    mga_emit(m, kMgaAr0, back ? left : right);
    mga_emit(m, kMgaAr3, back ? right : left);
    mga_emit(m, kMgaFxBndry, (dx + w - 1u) << 16 | dx);
    mga_emit(m, kMgaYDstLen | kMgaExec, (dy + (back ? h - 1u : 0u)) << 16 | h);
    mga_end(m, ~0u, org);
    m->tex_stages = 0;
    m->tex_valid_mask = 0u;
    if (!m->dma_enabled) mga_mb();
}

// Hardware ILOAD 32-bit texture upload (avoids slow uncached PCI MMIO VRAM writes for large textures).
bool mga_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       const uint32_t* pixels) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!pixels || w == 0 || h == 0 || tex_w < 32u || (tex_w & 31u) != 0u || tex_w > 2048u || tex_h == 0u) return false;
    if ((tex_vram_off & 31u) != 0u || static_cast<uint64_t>(w) * h < 16u) return false;
    if (x > tex_w || w > tex_w - x || y > tex_h || h > tex_h - y) return false;
    if (static_cast<uint64_t>(tex_vram_off) + static_cast<uint64_t>(tex_h) * tex_w * 4u > m->base.vram_bytes) {
        return false;
    }

    mga_warp_suspend(m);
    mga_wait_idle(self);
    const uintptr_t mmio = m->mmio;
    if (m->dma_enabled) w32(mmio, kMgaOpMode, 0x00000004u);

    const uint32_t org = mga_storm_org(m, tex_vram_off, 4u);
    mga_fifo(mmio, 14);
    w32(mmio, kMgaCxBndry, ((tex_w - 1u) << 16) | 0u);
    w32(mmio, kMgaYTop, org);
    w32(mmio, kMgaYBot, (tex_h - 1u) * tex_w + org);
    w32(mmio, kMgaMAccess, 0x00000002u); // PW32
    w32(mmio, kMgaPitch, tex_w);
    w32(mmio, kMgaDstOrg, tex_vram_off);
    w32(mmio, kMgaYDstOrg, org);
    w32(mmio, kMgaPlnWt, 0xFFFFFFFFu);
    w32(mmio, kMgaDwgCtl, kDwgILoad | kDwgSgnZero | kDwgShiftZero |
                          kDwgBfCol | kDwgLinear | kDwgReplace);
    w32(mmio, kMgaFxBndry, ((x + w - 1u) << 16) | (x & 0xFFFFu));
    w32(mmio, kMgaAr0, w * h - 1u);
    w32(mmio, kMgaAr3, 0u);
    w32(mmio, kMgaYDstLen | kMgaExec, (y << 16) | (h & 0xFFFFu));

    const size_t total = static_cast<size_t>(w) * static_cast<size_t>(h);
    uint32_t avail = 0u;
    for (size_t i = 0; i < total; ++i) {
        if (avail == 0u) {
            for (uint32_t spin = 0; spin < 200000u; ++spin) {
                avail = r32(mmio, kMgaFifoStatus) & 0xFFu;
                if (avail > 0u) break;
            }
        }
        w32_fast(mmio, kMgaIload, pixels[i]);
        if (avail > 0u) --avail;
    }
    mga_wait_idle_mmio(mmio);
    w32(mmio, kMgaYDstOrg, 0u);
    if (m->dma_enabled) w32(mmio, kMgaOpMode, 0x00000000u);
    mga_invalidate_cache(m);
    return true;
}

// Hardware VRAM zeroing for new BOs >= 64 KiB (avoids slow uncached aperture CPU stores).
bool mga_hw_vram_clear(FbDev* self, uint64_t off, uint64_t bytes) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!bytes || (off & 31u) || (bytes & 3u) || off + bytes > m->base.vram_bytes) return false;
    uint64_t cur = off, rem = bytes;
    while (rem >= 4096u) {
        const uint64_t avail = rem / 4096u;
        const uint32_t rows = static_cast<uint32_t>(avail < 2048u ? avail : 2048u);
        mga_fill(m, static_cast<uint32_t>(cur), 1024u, 4u, {0, 0, 1024u, rows}, 0u, ~0u);
        cur += uint64_t{rows} * 4096u;
        rem -= uint64_t{rows} * 4096u;
    }
    if (rem) {
        const uint32_t px = static_cast<uint32_t>(rem / 4u);
        const uint32_t pitch = (px + 31u) & ~31u;
        if (cur + uint64_t{pitch} * 4u <= m->base.vram_bytes) {
            mga_fill(m, static_cast<uint32_t>(cur), pitch, 4u, {0, 0, px, 1u}, 0u, ~0u);
        } else {
            mga_wait_idle(self);
            auto* z = reinterpret_cast<volatile uint32_t*>(reinterpret_cast<volatile uint8_t*>(m->base.pixels) + cur);
            for (uint32_t i = 0; i < px; ++i) z[i] = 0u;
        }
    }
    if (m->dma_enabled) mga_dma_kick(m);
    return true;
}

bool mga_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (w == 0 || h == 0) return true;
    if (pitch_px == 0 || pitch_px > 4096u || x > pitch_px || w > pitch_px - x || y > 4095u || h > 4095u - y) {
        return false;
    }
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(y + h) * pitch_px * 4u > m->base.vram_bytes) {
        return false;
    }
    mga_fill(m, dst_vram_off, pitch_px, 4u, {x, y, w, h}, rgb & 0x00FFFFFFu, ~0u);
    if (m->dma_enabled) mga_dma_kick(m);
    return true;
}

bool mga_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (w == 0 || h == 0) return true;
    if (pitch_px == 0 || pitch_px > 4096u ||
        dx > pitch_px || w > pitch_px - dx || sx > pitch_px || w > pitch_px - sx ||
        dy > 4095u || h > 4095u - dy || sy > 4095u || h > 4095u - sy) {
        return false;
    }
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(dy + h) * pitch_px * 4u > m->base.vram_bytes ||
        static_cast<uint64_t>(src_vram_off) + static_cast<uint64_t>(sy + h) * pitch_px * 4u > m->base.vram_bytes) {
        return false;
    }
    mga_copy(m, dst_vram_off, pitch_px, dx, dy, src_vram_off, pitch_px, sx, sy, w, h, 4u);
    if (m->dma_enabled) mga_dma_kick(m);
    return true;
}

bool mga_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                          uint32_t fg_rgb, uint32_t bg_rgb,
                          const uint8_t* bits, size_t bits_len) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!bits || w == 0 || h == 0 || (w & 7u) != 0u || pitch_px == 0 || pitch_px > 4096u) return false;
    if (x > m->base.width || w > m->base.width - x || y > m->base.height || h > m->base.height - y) return false;
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(y + h) * pitch_px * 4u > m->base.vram_bytes) {
        return false;
    }
    const size_t row_bytes = w / 8u;
    const size_t need_bytes = row_bytes * h;
    if (bits_len < need_bytes) return false;

    // Bus-master DMA path: expand 1bpp into cached DMA staging and copy via bus-master BITBLT (no idle drain or MMIO ILOAD).
    if (m->dma_enabled && !mga_is_storm(m) && !(dst_vram_off & 31u) && (pitch_px & 31u) == 0u &&
        x + w < 4096u && y + h < 4096u) {
        const uint32_t spitch = (w + 31u) & ~31u, sbytes = spitch * 4u;
        if (sbytes + kMgaSysAlign + kMgaVtxAlign <= m->vtx_bytes) {
            const uint32_t half_rows = m->vtx_bytes > 2u * (kMgaSysAlign + kMgaVtxAlign)
                ? (m->vtx_bytes / 2u - kMgaSysAlign - kMgaVtxAlign) / sbytes : 0u;
            const uint32_t most = fm::max(half_rows ? half_rows : (m->vtx_bytes / 4u / sbytes), 1u);
            const uint32_t fg = fg_rgb & 0x00FFFFFFu, bg = bg_rgb & 0x00FFFFFFu;
            for (uint32_t done = 0; done < h;) {
                const uint32_t n = fm::min(h - done, most), bytes = n * sbytes;
                if (!mga_dma_room(m, 512u, bytes + kMgaSysAlign)) return false;
                m->vtx_tail = (m->vtx_tail + kMgaSysAlign - 1u) & ~(kMgaSysAlign - 1u);
                const uint32_t off = m->vtx_off + m->vtx_tail, sys = (m->dma_pa + off) | kMgaOrgSystem;
                auto* stage = reinterpret_cast<uint32_t*>(m->dma_va + off);
                m->vtx_tail += bytes;
                for (uint32_t r = 0; r < n; ++r) {
                    const uint8_t* src_row = bits + size_t{done + r} * row_bytes;
                    uint32_t* dst_row = stage + size_t{r} * spitch;
                    for (size_t b = 0; b < row_bytes; ++b) {
                        const uint8_t byte = src_row[b];
                        uint32_t* p = dst_row + b * 8u;
                        p[0] = (byte & 0x80u) ? fg : bg;
                        p[1] = (byte & 0x40u) ? fg : bg;
                        p[2] = (byte & 0x20u) ? fg : bg;
                        p[3] = (byte & 0x10u) ? fg : bg;
                        p[4] = (byte & 0x08u) ? fg : bg;
                        p[5] = (byte & 0x04u) ? fg : bg;
                        p[6] = (byte & 0x02u) ? fg : bg;
                        p[7] = (byte & 0x01u) ? fg : bg;
                    }
                }
                mga_copy(m, dst_vram_off, pitch_px, x, y + done, sys, spitch, 0, 0, w, n, 4u);
                if (m->vtx_tail - m->vtx_start >= kMgaVtxChunk && mga_dma_poll(m)) mga_dma_kick(m);
                done += n;
            }
            return true;
        }
    }

    // Fallback: drain any in-flight primary DMA before switching OPMODE to ILOAD.
    const uint32_t org = mga_storm_org(m, dst_vram_off, 4u);
    mga_warp_suspend(m);
    mga_set_clip(m, 0, 0, x + w, y + h, pitch_px, org);
    mga_wait_idle(self);
    const uintptr_t mmio = m->mmio;
    if (m->dma_enabled) w32(mmio, kMgaOpMode, 0x00000004u);

    const size_t full_words = need_bytes / 4u;
    const size_t rem_bytes = need_bytes & 3u;

    // Hardware 1-bpp monochrome expansion via ILOAD (32x less PCI bus traffic than 32-bpp writes).
    mga_fifo(mmio, 11);
    w32(mmio, kMgaMAccess, 0x00000002u);
    w32(mmio, kMgaPitch, pitch_px);
    w32(mmio, kMgaDstOrg, dst_vram_off);
    w32(mmio, kMgaYDstOrg, org);
    w32(mmio, kMgaDwgCtl, kDwgILoad | kDwgSgnZero | kDwgShiftZero |
                          kDwgBMonoWf | kDwgLinear | kDwgReplace);
    w32(mmio, kMgaFCol, fg_rgb & 0x00FFFFFFu);
    w32(mmio, kMgaBCol, bg_rgb & 0x00FFFFFFu);
    w32(mmio, kMgaFxBndry, ((x + w - 1u) << 16) | (x & 0xFFFFu));
    w32(mmio, kMgaAr0, h * w - 1u);
    w32(mmio, kMgaAr3, 0u);
    w32(mmio, kMgaYDstLen | kMgaExec, (y << 16) | (h & 0xFFFFu));

    uint32_t avail = 0;
    auto push_iload = [&](uint32_t word) {
        if (avail == 0) {
            for (uint32_t spin = 0; spin < 200000u; ++spin) {
                avail = r32(mmio, kMgaFifoStatus) & 0xFFu;
                if (avail > 0) break;
            }
        }
        w32_fast(mmio, kMgaIload, word);
        if (avail > 0) --avail;
    };
    for (size_t i = 0; i < full_words; ++i) {
        push_iload(abi::rd_le32(bits + i * 4u));
    }
    if (rem_bytes > 0) {
        uint8_t tail[4]{};
        for (size_t k = 0; k < rem_bytes; ++k) tail[k] = bits[full_words * 4u + k];
        push_iload(abi::rd_le32(tail));
    }
    mga_mb();
    mga_wait_idle_mmio(mmio);
    w32(mmio, kMgaYDstOrg, 0u);
    if (m->dma_enabled) w32(mmio, kMgaOpMode, 0x00000000u);
    mga_invalidate_cache(m);
    return true;
}

} // namespace fb::mga
