// NVIDIA RIVA: PFB tile regions of NV1x and NV2x for colour and depth buffers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The memory controller interleaves the banks of a region; every client, the CPU through the aperture included, still
// sees linear rows (nouveau maps such buffers without detiling). Turning a region on or off over live pixels moves them,
// so a buffer gets a region on its first use, while it is still zero, keeps it until it is freed, and stays linear for
// good if all eight are taken then. Depth buffers of NV2x take tags of Z compression with their region.

#include "drivers/nv-riva/riva_internal.h"

#include "drivers/common/fixed_util.h"

namespace fb::riva {

namespace {

constexpr uint32_t kTileAlign = 16384;

bool tiles(const RivaDev* d) { return d->chipset >= 0x10 && d->chipset < 0x30; }
bool nv20(const RivaDev* d) { return d->chipset >= 0x20; }

// Region registers of PFB and the copy PGRAPH keeps, as nouveau programs them with the engine idle
void program(RivaDev* d, uint32_t i, uint32_t addr, uint32_t limit, uint32_t pitch, uint32_t zcomp) {
    riva_wait_idle(&d->base);
    wr(d, kPfbTileLimit + i * 16, limit), wr(d, kPfbTileSize + i * 16, pitch), wr(d, kPfbTile + i * 16, addr);
    (void)rd(d, kPfbTile + i * 16);
    if (!nv20(d)) {
        wr(d, kGrTileLimit10 + i * 16, limit), wr(d, kGrTileSize10 + i * 16, pitch), wr(d, kGrTile10 + i * 16, addr);
        return;
    }
    wr(d, kPfbZcomp + i * 4, zcomp);
    wr(d, kGrTileLimit20 + i * 16, limit), wr(d, kGrTileSize20 + i * 16, pitch), wr(d, kGrTile20 + i * 16, addr);
    const uint32_t rdi[4][2] = {{kRdiTileLimit, limit}, {kRdiTileSize, pitch}, {kRdiTile, addr}, {kRdiZcomp, zcomp}};
    for (const auto& r : rdi) wr(d, kGrRdiIndex, r[0] + 4 * i), wr(d, kGrRdiData, r[1]);
    wr(d, kGrZcomp20 + i * 4, zcomp);
}

// Z compression of a depth buffer as nouveau's nv20/nv25 fb tile_comp: one tag per 64 bytes and memory partition,
// first fit in the tags of PFB; the card stays little-endian, so without nouveau's big-endian bit
uint32_t zcomp_word(RivaDev* d, TiledRange& t, uint32_t zeta) {
    const uint32_t last = rd(d, kPfbZcompTags), parts = (rd(d, kPfbCfg0) & 3u) + 1;
    const uint32_t n = fixed::align_to((t.bytes + 63) / 64 / parts, 64);
    uint32_t at = 0;
    for (bool moved = true; moved;) {
        moved = false;
        for (size_t i = 0; i < d->tiled.size(); ++i) {
            const TiledRange& o = d->tiled[i];
            if (o.tags && at < o.tag + o.tags && o.tag < at + n) at = o.tag + o.tags, moved = true;
        }
    }
    if (!last || uint64_t{at} + n > uint64_t{last} + 1) return 0;
    t.tag = at, t.tags = n;
    const bool z24 = zeta == kZetaZ24s8;
    if (d->chipset >= 0x25) return (z24 ? kZcompZ24s8_25 : kZcompZ16_25) | at;
    return kZcompEnable20 | (z24 ? kZcompZ24s8_20 : 0u) | at;
}

bool color_layout(FbDev* self, ColorSurf& s) {
    const RivaDev* d = dev_of(self);
    const uint32_t cpp = pipe::fmt_info(s.fmt).bytes;
    const bool target = s.fmt == pipe::PipeFmt::kB8G8R8A8Unorm || s.fmt == pipe::PipeFmt::kB5G6R5Unorm;
    if (!tiles(d) || !d->has_3d || !target || !s.width || !s.height || s.width > kMaxCoord || s.height > kMaxCoord) return false;
    s.tiling = kTilingRegion, s.pitch = tile_pitch(d, s.width * cpp), s.align = kTileAlign;
    s.bytes = tile_bytes(d, s.pitch, s.height);
    s.shows = s.pitch < 65536;
    return true;
}

bool color_show(FbDev* self, const ColorSurf& s, bool vsync) {
    const uint32_t cpp = pipe::fmt_info(s.fmt).bytes;
    if (cpp != self->bpp / 8u || s.width != self->width || s.height < self->height || s.pitch != self->pitch) return false;
    tile_touch(dev_of(self), s.vram_off, s.bytes, s.pitch);
    return riva_hw_set_scanout(self, static_cast<uint32_t>(s.vram_off), vsync);
}

bool color_cpu_begin(FbDev* self, const ColorSurf& s, const pipe::Rect& r, bool, CpuRows& out) {
    RivaDev* d = dev_of(self);
    const uint32_t cpp = pipe::fmt_info(s.fmt).bytes;
    if (s.tiling != kTilingRegion || r.x + r.w > s.width || r.y + r.h > s.height || s.vram_off + s.bytes > vram_usable(d)) return false;
    tile_touch(d, s.vram_off, s.bytes, s.pitch);
    riva_wait_idle(self);
    out.at = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(self->pixels)) + s.vram_off + uint64_t{r.y} * s.pitch + uint64_t{r.x} * cpp, out.pitch = s.pitch;
    return true;
}

void color_cpu_end(FbDev*, const ColorSurf&, const pipe::Rect&, bool) {}

} // namespace

uint32_t tile_pitch(const RivaDev* d, uint32_t row_bytes) {
    const uint32_t p = fixed::align_to(row_bytes ? row_bytes : 1u, 64);
    if (!tiles(d)) return p;
    uint32_t a = 256;
    while (a * 2 <= p / 4) a *= 2; // the X driver's max(256, round_down_pow2(pitch / 4))
    return fixed::align_to(p, a);
}

uint64_t tile_bytes(const RivaDev* d, uint32_t pitch, uint32_t height) {
    if (!tiles(d)) return uint64_t{pitch} * height;
    // whole bands, and whole 16 KiB: LIMIT keeps bits 14 and up (nv10_pfb.xml), the region runs on to there
    const uint64_t band = uint64_t{pitch} * (nv20(d) ? 64 : 32), bands = (uint64_t{pitch} * height + band - 1) / band;
    return (bands * band) % kTileAlign ? (bands + 1) * band : bands * band;
}

void tile_touch(RivaDev* d, uint64_t off, uint64_t bytes, uint32_t pitch, uint32_t zeta) {
    if (!tiles(d) || !bytes) return;
    for (size_t i = 0; i < d->tiled.size(); ++i)
        if (off < uint64_t{d->tiled[i].off} + d->tiled[i].bytes && d->tiled[i].off < off + bytes) return;
    TiledRange t{static_cast<uint32_t>(off), static_cast<uint32_t>(bytes), -1};
    const bool fits = !(off % kTileAlign) && !(bytes % kTileAlign) && !(bytes % (uint64_t{pitch} * (nv20(d) ? 64 : 32))) && off + bytes <= d->vram &&
                      pitch == tile_pitch(d, pitch);
    for (int i = 0; fits && i < static_cast<int>(kTileRegions) && t.region < 0; ++i)
        if (!(d->tile_used >> i & 1u)) t.region = i;
    const uint32_t zcomp = t.region >= 0 && zeta && nv20(d) ? zcomp_word(d, t, zeta) : 0u;
    if (!d->tiled.push(t)) return; // untracked stays linear and never gets a region
    if (t.region < 0) return;
    d->tile_used |= 1u << t.region, ++d->tile_regions;
    const uint32_t addr = t.off | (nv20(d) ? kTileValid20 | (t.tags ? kTileComp20 : 0u) : kTileValid10);
    program(d, static_cast<uint32_t>(t.region), addr, t.off + t.bytes - 1, pitch, zcomp);
}

void tile_free(FbDev* self, uint64_t off, uint64_t bytes) {
    RivaDev* d = dev_of(self);
    for (size_t i = 0; i < d->tiled.size();) {
        const TiledRange t = d->tiled[i];
        if (!(t.off >= off && uint64_t{t.off} + t.bytes <= off + bytes)) {
            ++i;
            continue;
        }
        if (t.region >= 0) program(d, static_cast<uint32_t>(t.region), 0, 0, 0, 0), d->tile_used &= ~(1u << t.region);
        d->tiled[i] = d->tiled[d->tiled.size() - 1];
        d->tiled.pop();
    }
}

void init_tiles(RivaDev* d) {
    d->tiled.clear(), d->tile_used = 0;
    if (!tiles(d)) return;
    for (uint32_t i = 0; i < kTileRegions; ++i) program(d, i, 0, 0, 0, 0);
    FbDev& b = d->base;
    b.hw_vram_free = tile_free;
    if (!d->has_3d) return;
    b.color_layout = color_layout, b.color_show = color_show, b.color_cpu_begin = color_cpu_begin, b.color_cpu_end = color_cpu_end;
}

} // namespace fb::riva
