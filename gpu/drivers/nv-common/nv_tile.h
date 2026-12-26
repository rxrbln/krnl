// NVIDIA NV10 to NV4x tile regions: where PFB and the PGRAPH copies of each chipset keep them, and their programming
// with the engine idle. Which unit has which copy follows nouveau as documentation: the fb and gr implementation of each
// chipset (nvkm/engine/device/base.c), the PFB sequences (subdev/fb nv10.c:48, nv20.c:70, nv41.c:30, nv44.c:40), the
// PGRAPH ones (engine/gr nv10.c:1049, nv20.c:149, nv40.c:173, nv44.c:31) and their addresses (engine/gr/regs.h:204-273)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// tile_set takes the driver's device D with uint32_t rd(const D*, uint32_t) and void wr(D*, uint32_t, uint32_t), found by
// argument-dependent lookup

#pragma once

#include <stdint.h>

namespace fb::nv {

constexpr uint32_t kTileRegionsMax = 15;
constexpr uint32_t kGrRdiIndex = 0x400750, kGrRdiData = 0x400754;
constexpr uint32_t kRdiTile = 0x00ea0010, kRdiTileLimit = 0x00ea0030, kRdiTileSize = 0x00ea0050, kRdiZcomp = 0x00ea0090;

// A region is three words 16 bytes apart (address with the enable bit, inclusive limit, pitch); Z compression one word
// per region 4 bytes apart. 0: the chipset has no such copy. The Z compression words of one chipset lie inside other
// registers on another (0x400980 in the 0x400900 copy of 12 regions, NV3x keeps PFB config at 0x4009a0-a8): writing or
// checking them only where tile_regs names them
struct TileRegs {
    uint32_t regions = 0;
    uint32_t pfb = 0, pfb_zcomp = 0;
    uint32_t gr[2] = {}, gr_zcomp[2] = {};
    bool rdi = false, rdi_zcomp = false; // PGRAPH's RDI copies of NV2x and NV3x
};

inline bool tile_nv47_gr(uint32_t c) { return c == 0x46 || c == 0x47 || c == 0x49 || c == 0x4b || c == 0x4c || (c & 0xf0) == 0x60; }

inline TileRegs tile_regs(uint32_t c) {
    TileRegs t;
    if (c < 0x10) return t;
    // PFB: 8 regions at 0x100240 up to NV40 and NV45, then 12 or 15 at 0x100600; Z compression words with the
    // nv20 and nv41 sequences (NV20 to NV36 but NV34, NV40, NV45; NV41 to NV43, NV47, NV49, NV4B)
    const bool low = c < 0x41 || c == 0x45;
    t.regions = low ? 8 : tile_nv47_gr(c) ? 15 : 12;
    t.pfb = low ? 0x100240 : 0x100600;
    if (c >= 0x20 && c != 0x34 && low) t.pfb_zcomp = 0x100300;
    if ((c >= 0x41 && c <= 0x43) || c == 0x47 || c == 0x49 || c == 0x4b) t.pfb_zcomp = 0x100700;
    if (c < 0x20) { // NV1x: one copy
        t.gr[0] = 0x400b00;
        return t;
    }
    if (c < 0x40) { // NV2x, NV3x: a copy, the RDI ones, Z compression but on NV34
        t.gr[0] = 0x400900, t.rdi = true;
        if (c != 0x34) t.gr_zcomp[0] = 0x400980, t.rdi_zcomp = true;
        return t;
    }
    t.gr[0] = tile_nv47_gr(c) ? 0x400d00 : 0x400900;
    if (c != 0x44 && c != 0x4a) t.gr[1] = 0x406900;
    if (c == 0x40 || c == 0x45) t.gr_zcomp[0] = 0x400980, t.gr_zcomp[1] = 0x406980;
    if (c >= 0x41 && c <= 0x43) t.gr_zcomp[0] = 0x4009c0, t.gr_zcomp[1] = 0x4069c0;
    if (c == 0x47 || c == 0x49 || c == 0x4b) t.gr_zcomp[0] = 0x400e00, t.gr_zcomp[1] = 0x4068c0;
    return t;
}

// Region i in the PGRAPH copies, as tile_set leaves them; also to restore them from PFB after a reset of PGRAPH
template <class D> void tile_set_gr(D* d, const TileRegs& t, uint32_t i, uint32_t addr, uint32_t limit, uint32_t pitch, uint32_t zcomp) {
    for (const uint32_t g : t.gr)
        if (g) wr(d, g + 16 * i + 4, limit), wr(d, g + 16 * i + 8, pitch), wr(d, g + 16 * i, addr);
    if (t.rdi) {
        const uint32_t rdi[3][2] = {{kRdiTileLimit, limit}, {kRdiTileSize, pitch}, {kRdiTile, addr}};
        for (const auto& r : rdi) wr(d, kGrRdiIndex, r[0] + 4 * i), wr(d, kGrRdiData, r[1]);
    }
    for (const uint32_t g : t.gr_zcomp)
        if (g) wr(d, g + 4 * i, zcomp);
    if (t.rdi_zcomp) wr(d, kGrRdiIndex, kRdiZcomp + 4 * i), wr(d, kGrRdiData, zcomp);
}

// Region i in PFB, then in every PGRAPH copy: the address with its enable bit last, Z compression after the region
template <class D> void tile_set(D* d, const TileRegs& t, uint32_t i, uint32_t addr, uint32_t limit, uint32_t pitch, uint32_t zcomp) {
    wr(d, t.pfb + 16 * i + 4, limit), wr(d, t.pfb + 16 * i + 8, pitch), wr(d, t.pfb + 16 * i, addr);
    (void)rd(d, t.pfb + 16 * i);
    if (t.pfb_zcomp) wr(d, t.pfb_zcomp + 4 * i, zcomp);
    tile_set_gr(d, t, i, addr, limit, pitch, zcomp);
}

} // namespace fb::nv
