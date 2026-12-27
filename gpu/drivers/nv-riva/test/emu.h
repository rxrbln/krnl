// Model of the RIVA TNT/TNT2, GeForce 256/2 MX and GeForce3/4 Ti (NV04, NV05, NV1x, NV2x) for the host test: instance
// memory and RAMHT, the DMA pusher of channel 0, the 2D objects the driver uses, the 3D surfaces and the DX6
// multitexture triangle, VGA and DDC; celsius and kelvin in emu_celsius.h and emu_kelvin.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/test/ddc_eeprom.h"
#include "drivers/nv-common/test/emu_nv04_2d.h"
#include "drivers/nv-riva/riva_regs.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace emu {

namespace R = fb::riva;

struct Card : Nv04_2d<Card> {
    std::vector<uint8_t> vram;
    std::vector<uint32_t> reg = std::vector<uint32_t>((16u << 20) / 4);
    uint32_t chipset = 0x05;
    std::function<void(const std::string&)> error;
    std::function<bool(int, int)> dbg;
    // the celsius or kelvin class of NV1x and NV2x (emu_tcl.h): its methods, object methods with the instance, the first bind
    std::function<void(uint32_t, uint32_t)> tcl_method, tcl_dma;
    std::function<void()> tcl_bind;
    // the transform pipe of NV1x as PGRAPH's PIPE_ADDRESS and PIPE_DATA load it (nouveau gr nv10.c:422-428)
    std::vector<uint32_t> xf_pipe = std::vector<uint32_t>(0x8000 / 4);
    uint32_t xf_addr = 0;
    DdcSlave* ddc = nullptr;
    // VGA
    uint8_t sr[256] = {}, gr[256] = {}, cr[256] = {}, ar[32] = {}, misc = 0, sr_i = 0, gr_i = 0, cr_i = 0, ar_i = 0, pel_mask = 0;
    bool ar_data = false;
    uint32_t palette[256] = {}, pal_at = 0, status_reads = 0;
    // DMA pusher: GET and PUT in bytes, a method whose data words are still to come
    bool repeat_method = false;
    uint32_t get = 0, put = 0, pend_subc = 0, pend_mthd = 0, pend_left = 0;
    // the engine may still run between a PUT and the CPU seeing it idle: then only the push buffer may change
    bool busy = false;
    std::vector<uint8_t> after;
    uint32_t push_lo = 0, push_hi = 0;
    uint32_t surface_dma = 0, gdi_state = 0, blit_state = 0;
    uint32_t sub_inst[8] = {~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u};
    // 3D state
    uint32_t s3_fmt = 0, s3_pitch = 0, s3_color = 0, s3_zeta = 0;
    bool s3_dma[2] = {}, tri_dma[2] = {}, tri_surf = false;
    uint32_t t_off[2] = {}, t_fmt[2] = {}, t_filter[2] = {}, cb_a[2] = {}, cb_c[2] = {}, factor = 0, blend = 0, ctrl[3] = {}, fogc = 0;
    uint32_t slot[R::kTriSlots][R::kTriVertexWords] = {};
    uint64_t triangles = 0, kicks = 0, words = 0, tiles_on = 0, zcomp_on = 0;

    void fail(const char* f, uint32_t a = 0, uint32_t b = 0) {
        char s[200];
        snprintf(s, sizeof(s), f, a, b);
        if (error) error(s);
    }
    uint32_t load(uint32_t at, uint32_t n) {
        if (uint64_t{at} + n > vram.size()) return fail("read beyond memory at %x", at), 0;
        uint32_t v = 0;
        for (uint32_t i = 0; i < n; ++i) v |= uint32_t{vram[at + i]} << 8 * i;
        return v;
    }
    void store(uint32_t at, uint32_t v, uint32_t n) {
        if (uint64_t{at} + n > vram.size()) return fail("write beyond memory at %x", at);
        if (at < push_hi && at + n > push_lo) fail("drawing into the push buffer at %x", at);
        if (at + n > vram.size() - R::kRaminReserve) fail("drawing into instance memory at %x", at);
        for (uint32_t i = 0; i < n; ++i) {
            vram[at + i] = static_cast<uint8_t>(v >> 8 * i);
            if (busy) after[at + i] = vram[at + i];
        }
    }
    // Instance memory: the words of the window from the end of video memory down
    uint32_t ramin_at(uint32_t off) { return static_cast<uint32_t>(vram.size()) - 4 - (off & ~3u); }
    uint32_t inst(uint32_t off) { return load(ramin_at(off), 4); }

    // Tile regions: pixels are linear for every client, but a region turned on or off moves those in its range
    bool tile_on(uint32_t v) const { return chipset >= 0x20 ? (v & R::kTileValid20) : (v & R::kTileValid10); }
    void tile_move(uint32_t addr, uint32_t limit, uint32_t pitch) {
        if (pitch <= 256 || limit >= vram.size()) return;
        std::vector<uint8_t> row(pitch);
        for (uint64_t at = addr; at + pitch <= uint64_t{limit} + 1; at += pitch) {
            for (uint32_t i = 0; i < pitch; ++i) row[(i + 256) % pitch] = vram[at + i];
            std::copy(row.begin(), row.end(), vram.begin() + static_cast<long>(at));
        }
    }
    // nv10_pfb.xml: BASE and the inclusive LIMIT from bit 14 (NV1x to bit 26), so a region ends on a 16 KiB boundary;
    // PITCH bits 8-15, which STATUS decodes as FACTOR 1, 3, 5, 7 (13 from NV25) << SHIFT
    uint32_t tile_mask() const { return chipset >= 0x20 ? 0xffffc000u : 0x07ffc000u; }
    uint32_t tile_limit(uint32_t limit) const { return (limit & tile_mask()) | 0x3fffu; }
    bool tile_pitch_ok(uint32_t pitch) const {
        if (!pitch || (pitch & ~0xff00u)) return false;
        uint32_t f = pitch >> 8;
        while (!(f & 1)) f >>= 1;
        return f == 1 || f == 3 || f == 5 || f == 7 || (f == 13 && chipset >= 0x25);
    }
    void tile(uint32_t off, uint32_t v) {
        const uint32_t i = (off - R::kPfbTile) / 16, old = reg[off / 4], limit = tile_limit(reg[off / 4 + 1]), pitch = reg[off / 4 + 2];
        if (busy) fail("tile region %u changed while the engine runs", i);
        const uint32_t addr = v & tile_mask(), flags = chipset >= 0x20 ? 3u : 0x80000000u;
        if (tile_on(old) && old != v) tile_move(old & tile_mask(), limit, pitch);
        if (!tile_on(v) || old == v) return;
        if ((v & ~flags) != addr || !tile_pitch_ok(pitch) || limit < addr || limit >= vram.size() - R::kRaminReserve) fail("tile region %u: %x", i, v);
        for (uint32_t j = 0; j < R::kTileRegions; ++j) {
            const uint32_t* o = &reg[(R::kPfbTile + 16 * j) / 4];
            if (j != i && tile_on(o[0]) && (o[0] & tile_mask()) <= limit && addr <= tile_limit(o[1])) fail("tile regions %u and %u overlap", i, j);
        }
        tile_move(addr, limit, pitch);
        ++tiles_on;
    }
    // NV2x Z compression of a region: the format and the tags it takes, within those of PFB and apart from the others
    uint32_t zcomp_tags(uint32_t i) const {
        const uint32_t* t = &reg[(R::kPfbTile + 16 * i) / 4];
        const uint32_t parts = (reg[R::kPfbCfg0 / 4] & 3) + 1, size = t[1] + 1 - (t[0] & tile_mask());
        return ((size + 63) / 64 / parts + 63) & ~63u;
    }
    uint32_t zcomp_tag(uint32_t v) const { return v & (chipset >= 0x25 ? 0x000fffffu : 0x03ffffffu); }
    void zcomp(uint32_t off, uint32_t v) {
        const uint32_t i = (off - R::kPfbZcomp) / 4, addr = reg[(R::kPfbTile + 16 * i) / 4];
        if (busy) fail("Z compression %u changed while the engine runs", i);
        if (!v) return;
        const bool nv25 = chipset >= 0x25;
        const uint32_t fmt = v & ~zcomp_tag(v);
        const bool fmt_ok = nv25 ? fmt == R::kZcompZ16_25 || fmt == R::kZcompZ24s8_25 : fmt == R::kZcompEnable20 || fmt == (R::kZcompEnable20 | R::kZcompZ24s8_20);
        const uint32_t tag = zcomp_tag(v), n = zcomp_tags(i), last = reg[R::kPfbZcompTags / 4];
        if (!fmt_ok || !(addr & R::kTileValid20) || !(addr & R::kTileComp20) || uint64_t{tag} + n > uint64_t{last} + 1) return fail("Z compression %u: %x", i, v);
        for (uint32_t j = 0; j < R::kTileRegions; ++j) {
            const uint32_t o = reg[(R::kPfbZcomp + 4 * j) / 4];
            if (j != i && o && (reg[(R::kPfbTile + 16 * j) / 4] & R::kTileComp20) && zcomp_tag(o) < tag + n && tag < zcomp_tag(o) + zcomp_tags(j))
                fail("Z compression %u and %u share tags", i, j);
        }
        ++zcomp_on;
    }
    // The compressed region of a depth buffer at off: true without one; false for another format or a colour buffer in it
    bool zcomp_fits(uint32_t off, bool zeta, bool z24) const {
        if (chipset < 0x20) return true;
        for (uint32_t i = 0; i < R::kTileRegions; ++i) {
            const uint32_t* t = &reg[(R::kPfbTile + 16 * i) / 4];
            if (!(t[0] & R::kTileValid20) || off < (t[0] & tile_mask()) || off > tile_limit(t[1])) continue;
            if (!(t[0] & R::kTileComp20)) return true;
            const uint32_t v = reg[(R::kPfbZcomp + 4 * i) / 4];
            return zeta && z24 == (chipset >= 0x25 ? (v & R::kZcompZ24s8_25) != 0 : (v & R::kZcompZ24s8_20) != 0);
        }
        return true;
    }
    // PGRAPH keeps a copy that has to match when the engine runs
    void tile_check() {
        if (chipset < 0x10) return;
        const uint32_t gr = chipset >= 0x20 ? R::kGrTile20 : R::kGrTile10;
        for (uint32_t i = 0; i < R::kTileRegions * 4; ++i)
            if ((i & 3) != 3 && reg[(R::kPfbTile + 4 * i) / 4] != reg[(gr + 4 * i) / 4]) return fail("PGRAPH tile region word %u differs from PFB", i);
        for (uint32_t i = 0; chipset >= 0x20 && i < R::kTileRegions; ++i)
            if (reg[(R::kPfbZcomp + 4 * i) / 4] != reg[(R::kGrZcomp20 + 4 * i) / 4]) return fail("PGRAPH Z compression %u differs from PFB", i);
    }

    // --- host side ---
    uint32_t read(uint32_t off) {
        if (off & 3) return fail("read of %x", off), 0;
        if (off >= R::kPramin && off < R::kPramin + (1u << 20)) return inst(off - R::kPramin);
        if (off == R::kUser + R::kUserGet) return get;
        if (off == R::kUser + R::kUserPut) return put;
        if (off == R::kGrStatus) {
            if (busy && get == put && !pend_left) idle();
            return 0;
        }
        if (off >= reg.size() * 4) return fail("read of %x", off), 0;
        return reg[off / 4];
    }
    void idle() {
        for (size_t i = 0; i < vram.size(); ++i)
            if (vram[i] != after[i] && (i < push_lo || i >= push_hi)) {
                fail("memory written while the engine ran, at %x: %x", static_cast<uint32_t>(i), vram[i] | after[i] << 8);
                after = vram; // reported once
                break;
            }
        busy = false;
    }
    void write(uint32_t off, uint32_t v) {
        if (off & 3 || off >= reg.size() * 4) return fail("write of %x", off);
        if (off >= R::kPramin && off < R::kPramin + (1u << 20)) {
            if (busy) fail("instance memory written while the engine runs, at %x", off);
            const uint32_t at = ramin_at(off - R::kPramin);
            for (uint32_t i = 0; i < 4; ++i) vram[at + i] = static_cast<uint8_t>(v >> 8 * i);
            return;
        }
        if (off >= 0x400000 && off < 0x402000 && busy) fail("PGRAPH register %x written while the engine runs", off);
        if (chipset >= 0x10 && off >= R::kPfbTile && off < R::kPfbTile + 16 * R::kTileRegions && !(off & 15)) tile(off, v);
        if (chipset >= 0x20 && off >= R::kPfbZcomp && off < R::kPfbZcomp + 4 * R::kTileRegions) zcomp(off, v);
        if (off >= R::kGrClipMinX && off <= R::kGrClipMaxY) uclip[(off - R::kGrClipMinX) / 4] = v;
        if (off == R::kCache1DmaPut || off == R::kCache1DmaGet) get = put = v;
        if (chipset >= 0x10 && chipset < 0x20 && off == 0x400f50) xf_addr = v;
        if (chipset >= 0x10 && chipset < 0x20 && off == 0x400f54) {
            if (xf_addr >= xf_pipe.size() * 4 || (xf_addr & 3)) return fail("transform pipe address %x", xf_addr);
            xf_pipe[xf_addr / 4] = v, xf_addr += 4;
        }
        if (off == R::kUser + R::kUserPut) return kick(v);
        if (off == R::kPcrtcStart && (v & 31)) fail("start address %x", v);
        reg[off / 4] = v;
    }
    // VGA windows of BAR0
    uint8_t read8(uint32_t off) {
        const uint32_t port = off & 0xfff;
        const uint32_t unit = off & ~0xfffu;
        if (unit == R::kPrmcio && port == 0x3d5) {
            if (cr_i == 0x3e) return static_cast<uint8_t>((ddc && ddc->scl ? 4 : 0) | (ddc && ddc->line_sda() ? 8 : 0));
            return cr[cr_i];
        }
        if (unit == R::kPrmcio && port == 0x3d4) return cr_i;
        if (unit == R::kPrmcio && port == 0x3da) {
            ar_data = false;
            return static_cast<uint8_t>(++status_reads & 4 ? 8 : 0);
        }
        if (unit == R::kPrmcio && port == 0x3c1) return ar[ar_i & 31];
        if (unit == R::kPrmvio && port == 0x3c5) return sr[sr_i];
        if (unit == R::kPrmvio && port == 0x3cf) return gr[gr_i];
        if (unit == R::kPrmvio && port == 0x3cc) return misc;
        if (unit == R::kPrmdio && port == 0x3c6) return pel_mask;
        return fail("VGA read of %x", off), 0;
    }
    void write8(uint32_t off, uint8_t v) {
        const uint32_t port = off & 0xfff;
        const uint32_t unit = off & ~0xfffu;
        if (unit == R::kPrmcio && port == 0x3d4) return void(cr_i = v);
        if (unit == R::kPrmcio && port == 0x3d5) {
            const bool ext = cr_i >= 0x19 && cr_i != 0x1f && cr_i != 0x22 && cr_i != 0x24 && cr_i != 0x26;
            if (ext && (chipset == 0x03 ? sr[0x06] : cr[0x1f]) != 0x57) return fail("extended CRTC register %x written while locked", cr_i);
            if (cr_i < 8 && (cr[0x11] & 0x80)) return fail("CRTC register %x written while protected", cr_i);
            if (cr_i == 0x3f && ddc) ddc->update(v & 0x20, v & 0x10);
            cr[cr_i] = v;
            if (cr_i == 0x1f) cr[0x1f] = v == 0x57 ? 0x57 : 0;
            return;
        }
        if (unit == R::kPrmcio && port == 0x3c0) {
            if (!ar_data) ar_i = v;
            else ar[ar_i & 31] = v;
            ar_data = !ar_data;
            return;
        }
        if (unit == R::kPrmvio && port == 0x3c2) return void(misc = v);
        if (unit == R::kPrmvio && port == 0x3c4) return void(sr_i = v);
        if (unit == R::kPrmvio && port == 0x3c5) return void(sr[sr_i] = sr_i == 0x06 && chipset == 0x03 && v != 0x57 ? 0 : v); // NV03: SR06 locks
        if (unit == R::kPrmvio && port == 0x3ce) return void(gr_i = v);
        if (unit == R::kPrmvio && port == 0x3cf) return void(gr[gr_i] = v);
        if (unit == R::kPrmdio && port == 0x3c6) return void(pel_mask = v);
        if (unit == R::kPrmdio && port == 0x3c8) return void(pal_at = v * 3u);
        if (unit == R::kPrmdio && port == 0x3c9 && pal_at < 768) {
            const uint32_t i = pal_at / 3, k = pal_at % 3;
            palette[i] = (palette[i] & ~(0xffu << (16 - 8 * k))) | uint32_t{v} << (16 - 8 * k), ++pal_at;
            return;
        }
        fail("VGA write of %x", off);
    }

    // --- DMA pusher ---
    void kick(uint32_t v) {
        ++kicks;
        if (reg[R::kFifoCaches / 4] != 1 || reg[R::kCache1DmaPush / 4] != 1 || reg[R::kCache1Push1 / 4] != R::kPush1Dma || reg[R::kCache1Pull0 / 4] != 1)
            return fail("PUT %x with the channel off", v);
        if (reg[R::kCache1DmaFetch / 4] != R::kFetch32) fail("DMA fetch %x: reads ahead of PUT", reg[R::kCache1DmaFetch / 4]);
        tile_check();
        const uint32_t obj = reg[R::kCache1DmaInstance / 4] * 16, dw0 = inst(obj), limit = inst(obj + 4), dw2 = inst(obj + 8);
        if ((dw0 & 0x00033fffu) != 0x3002 || !(dw2 & 2)) return fail("push buffer DMA object %x %x", dw0, dw2);
        const uint32_t base = (dw2 & ~0xfffu) | dw0 >> 20;
        if (v & 3 || v > limit) return fail("PUT %x beyond the push buffer, limit %x", v, limit);
        push_lo = base, push_hi = base + limit + 1;
        if (!busy) after = vram, busy = true;
        put = v;
        for (uint32_t n = 0; get != put; ++n) {
            if (n > (1u << 24)) return fail("pusher loops at %x", get);
            if (get > limit) return fail("GET %x beyond the push buffer", get);
            const uint32_t w = load(base + get, 4);
            get += 4, ++words;
            if (pend_left) {
                method(pend_subc, pend_mthd, w);
                if (!repeat_method) pend_mthd += 4;
                --pend_left;
                continue;
            }
            if ((w & 0xe0000003u) == R::kPushJump) {
                get = w & 0x1ffffffcu;
                continue;
            }
            repeat_method = w & 0x40000000u;
            if (w & 0xa0000003u) return fail("push buffer word %x at %x", w, get - 4);
            pend_subc = w >> 13 & 7, pend_mthd = w & 0x1ffc, pend_left = w >> 18 & 0x7ff;
        }
    }

    uint32_t lookup(uint32_t handle) {
        uint32_t h = 0;
        for (uint32_t v = handle; v; v >>= R::kRamhtBits) h ^= v & ((1u << R::kRamhtBits) - 1);
        if (reg[R::kFifoRamht / 4] != R::kRamhtReg) fail("RAMHT register %x", reg[R::kFifoRamht / 4]);
        for (uint32_t i = 0; i < 16; ++i) { // searched 128 bytes from the hash
            const uint32_t e = R::kRamht + ((h + i) & ((1u << R::kRamhtBits) - 1)) * 8;
            if (inst(e) == handle && (inst(e + 4) & R::kCtxValid)) {
                const uint32_t ctx = inst(e + 4);
                if (ctx & 0x7f000000u) fail("handle %x of another channel", handle);
                return ctx;
            }
        }
        return fail("handle %x not in RAMHT", handle), 0;
    }
    bool class_ok(uint32_t c) const {
        const bool nv10 = chipset >= 0x10;
        switch (c) {
        case R::kClsClip: case R::kClsRop: case R::kClsPattern: case R::kClsGdi: return true;
        case R::kClsSurf2d04: case R::kClsSurf3d04: case R::kClsTri04: return !nv10;
        case R::kClsSurf2d10: return nv10;
        case R::kClsSurf3d10: case R::kClsTri10: return nv10 && chipset < 0x20;
        case 0x0056: return chipset == 0x10;
        case 0x0096: return chipset == 0x11 || chipset == 0x15 || chipset == 0x1a;
        case 0x0099: return chipset == 0x17 || chipset == 0x18 || chipset == 0x1f;
        case 0x0097: return chipset == 0x20;
        case 0x0597: return chipset >= 0x25 && chipset < 0x30;
        case R::kClsBlit04: return chipset < 0x11;
        case R::kClsBlit10: return chipset >= 0x11;
        default: return false;
        }
    }
    uint32_t cls(uint32_t subc) { return sub_inst[subc] == ~0u ? 0 : inst(sub_inst[subc]) & 0xfff; }
    static bool is_tcl(uint32_t c) { return c == 0x0056 || c == 0x0096 || c == 0x0099 || c == 0x0097 || c == 0x0597; }

    void method(uint32_t subc, uint32_t m, uint32_t v) {
        if (m == R::kMthdObject) {
            const uint32_t ctx = lookup(v);
            if ((ctx >> 16 & 3) != 1) return fail("object %x is not of PGRAPH", v);
            const uint32_t at = (ctx & 0xffff) * 16, c = inst(at) & 0xfff;
            if (!class_ok(c)) return fail("class %x on this chipset", c);
            if (is_tcl(c)) {
                if (inst(at) != c || inst(at + 4) || inst(at + 8) || inst(at + 12)) fail("3D object %x: %x", v, inst(at));
                if (tcl_bind) tcl_bind();
            } else if (c != R::kClsSurf3d04 && c != R::kClsSurf3d10 && c != R::kClsTri04 && c != R::kClsTri10 && (inst(at) & 0x01ff0000u) != 0x01000000u) {
                fail("object %x: context %x", v, inst(at));
            }
            sub_inst[subc] = at;
            return;
        }
        const uint32_t c = cls(subc);
        if (!c) return fail("method %x on an empty subchannel %u", m, subc);
        if (chipset >= 0x20 && c == R::kClsSurf2d10 && (m == 0x184 || m == 0x188)) {
            const uint32_t at = (lookup(v) & 0xffff) * 16;
            if ((inst(at) & 0x33fff) != 0x303d || inst(at + 4) + 1 != vram.size()) return fail("invalid surface DMA %x", v);
            surface_dma |= m == 0x184 ? 1 : 2;
            return;
        }
        if (chipset >= 0x20 && (c == R::kClsGdi || c == R::kClsBlit10)) {
            const bool gdi = c == R::kClsGdi;
            uint32_t& state = gdi ? gdi_state : blit_state;
            const uint32_t pat = gdi ? 0x188 : 0x18c;
            if (m == pat || m == pat + 4 || m == pat + 16) {
                const uint32_t want = m == pat ? R::kClsPattern : m == pat + 4 ? R::kClsRop : R::kClsSurf2d10;
                if ((inst((lookup(v) & 0xffff) * 16) & 0xfff) != want) return fail("wrong 2D context %x for %x", v, m);
                state |= m == pat ? 1 : m == pat + 4 ? 2 : 4;
                return;
            }
            if (m == 0x2fc && v == 1) { state |= 8; return; }
            if (m == (gdi ? 0x404u : 0x308u) && (surface_dma != 3 || state != 15)) return fail("incomplete 2D context %x", c);
        }
        // methods of objects and operations that NV04 traps to software
        if (m >= 0x180 && m < 0x200) return dma_method(c, m, v);
        if ((m == 0x2f8 || m == 0x2fc) && !is_tcl(c)) return fail("software method %x of class %x", m, c);
        if (is_2d(c)) return method_2d(c, inst(sub_inst[subc]), m, v);
        switch (c) {
        case R::kClsSurf3d04: case R::kClsSurf3d10:
            if (m == R::kS3Format) s3_fmt = v;
            else if (m == R::kS3Pitch) s3_pitch = v;
            else if (m == R::kS3OffColor) s3_color = v;
            else if (m == R::kS3OffZeta) s3_zeta = v;
            else fail("3D surface method %x", m);
            return;
        case R::kClsTri04: case R::kClsTri10:
            return tri_method(m, v);
        case 0x0056: case 0x0096: case 0x0099: case 0x0097: case 0x0597:
            if (!tcl_method) return fail("3D method %x without a model", m);
            return tcl_method(m, v);
        default: return fail("class %x", c);
        }
    }
    void dma_method(uint32_t c, uint32_t m, uint32_t v) {
        const uint32_t ctx = lookup(v), at = (ctx & 0xffff) * 16;
        if (is_tcl(c)) return tcl_dma ? tcl_dma(m, at) : fail("3D object method %x without a model", m);
        const bool vram_dma = (inst(at) & 0x00033fffu) == 0x3000 && inst(at + 4) + 1 == vram.size();
        if ((c == R::kClsSurf3d04 || c == R::kClsSurf3d10) && (m == R::kS3DmaColor || m == R::kS3DmaZeta)) {
            if (!vram_dma) fail("3D surface DMA object %x", v);
            s3_dma[(m - R::kS3DmaColor) / 4] = vram_dma;
        } else if ((c == R::kClsTri04 || c == R::kClsTri10) && (m == R::kTriDmaA || m == R::kTriDmaB)) {
            if (!vram_dma) fail("texture DMA object %x", v);
            tri_dma[(m - R::kTriDmaA) / 4] = vram_dma;
        } else if ((c == R::kClsTri04 || c == R::kClsTri10) && m == R::kTriSurfaces) {
            const uint32_t k = inst(at) & 0xff;
            tri_surf = k == R::kClsSurf3d04 || k == R::kClsSurf3d10;
            if (!tri_surf) fail("triangle surfaces %x", v);
        } else {
            fail("object method %x of class %x traps", m, c);
        }
    }

    // --- 2D (emu_nv04_2d.h) ---
    static bool rop_and(uint32_t dw0) { return (dw0 >> 15 & 7) == 1 && (dw0 & 0x01000000u); }
    static bool clip_on(uint32_t dw0) { return dw0 & 0x2000; }

    // --- 3D ---
    void tri_method(uint32_t m, uint32_t v) {
        if (m >= R::kTriVertex && m < R::kTriVertex + 4 * R::kTriVertexWords * R::kTriSlots) {
            const uint32_t k = (m - R::kTriVertex) / 4;
            slot[k / R::kTriVertexWords][k % R::kTriVertexWords] = v;
            return;
        }
        if (m == R::kTriDraw) {
            for (uint32_t t = 0; t < 2; ++t) triangle(v >> 12 * t & 15, v >> (12 * t + 4) & 15, v >> (12 * t + 8) & 15);
            return;
        }
        for (uint32_t u = 0; u < 2; ++u) {
            if (m == R::tri_offset(u)) return void(t_off[u] = v);
            if (m == R::tri_format(u)) return void(t_fmt[u] = v);
            if (m == R::tri_filter(u)) return void(t_filter[u] = v);
            if (m == R::tri_combine_a(u)) return void(cb_a[u] = v);
            if (m == R::tri_combine_c(u)) return void(cb_c[u] = v);
        }
        switch (m) {
        case R::kTriFactor: factor = v; return;
        case R::kTriBlend: blend = v; return;
        case R::kTriCtrl0: case R::kTriCtrl1: case R::kTriCtrl2: ctrl[(m - R::kTriCtrl0) / 4] = v; return;
        case R::kTriFog: fogc = v; return;
        default: fail("triangle method %x", m);
        }
    }

    static uint32_t widen(uint32_t v, uint32_t bits) { return bits == 8 ? v : bits == 1 ? v * 255 : (v << (8 - bits)) | (v >> (2 * bits - 8)); }
    static uint32_t swz(uint32_t w, uint32_t h, uint32_t x, uint32_t y) {
        uint32_t k = 0;
        while ((2u << k) <= std::min(w, h)) ++k;
        uint32_t m = 0;
        for (uint32_t i = 0; i < k; ++i) m |= (x >> i & 1) << (2 * i) | (y >> i & 1) << (2 * i + 1);
        return m | (x >> k) << (2 * k) | (y >> k) << (2 * k);
    }
    struct Rgba {
        uint32_t c[4]; // r, g, b, a
    };
    static Rgba argb(uint32_t v) { return {{v >> 16 & 255, v >> 8 & 255, v & 255, v >> 24}}; }
    uint32_t tex_cpp(uint32_t fmt) {
        switch (fmt & 0xf00) {
        case R::kTfA8R8G8B8: case R::kTfX8R8G8B8: return 4;
        case R::kTfA1R5G5B5: case R::kTfX1R5G5B5: case R::kTfA4R4G4B4: case R::kTfR5G6B5: return 2;
        default: return fail("texture format %x", fmt), 4;
        }
    }
    Rgba decode(uint32_t fmt, uint32_t v) {
        auto f = [v](int shift, uint32_t bits) { return widen(v >> shift & ((1u << bits) - 1), bits); };
        switch (fmt & 0xf00) {
        case R::kTfA8R8G8B8: return argb(v);
        case R::kTfX8R8G8B8: return argb(v | 0xff000000u);
        case R::kTfR5G6B5: return {{f(11, 5), f(5, 6), f(0, 5), 255}};
        case R::kTfA4R4G4B4: return {{f(8, 4), f(4, 4), f(0, 4), f(12, 4)}};
        case R::kTfA1R5G5B5: return {{f(10, 5), f(5, 5), f(0, 5), f(15, 1)}};
        default: return {{f(10, 5), f(5, 5), f(0, 5), 255}};
        }
    }
    // Levels from the base on: one after the other, those above 16 bytes 64 byte aligned
    uint32_t level_at(uint32_t u, uint32_t level) {
        const uint32_t fmt = t_fmt[u], lw = fmt >> 16 & 15, lh = fmt >> 20 & 15, cpp = tex_cpp(fmt);
        uint32_t at = t_off[u];
        for (uint32_t l = 0;; ++l) {
            const uint32_t size = std::max(1u << lw >> l, 1u) * std::max(1u << lh >> l, 1u) * cpp;
            if (size > 16) at = (at + 63) & ~63u;
            if (l == level) return at;
            at += size;
        }
    }
    Rgba texel(uint32_t u, uint32_t level, int x, int y) {
        const uint32_t fmt = t_fmt[u], w = std::max(1u << (fmt >> 16 & 15) >> level, 1u), h = std::max(1u << (fmt >> 20 & 15) >> level, 1u);
        auto wrap = [&](int v, uint32_t size, uint32_t mode) {
            const int n = static_cast<int>(size);
            if (mode == R::kWrapRepeat) return v & (n - 1);
            if (mode == R::kWrapMirror) {
                const int m = v & (2 * n - 1);
                return m >= n ? 2 * n - 1 - m : m;
            }
            if (mode != R::kWrapClamp) fail("wrap mode %x", mode);
            return std::clamp(v, 0, n - 1);
        };
        // ADDRESSU/V 24-26 and 28-30, WRAPU/V (cylindrical) 27 and 31 (nv4_3d.xml FORMAT)
        if (fmt & 0x88000000u) fail("cylindrical wrap %x", fmt);
        const uint32_t tx = static_cast<uint32_t>(wrap(x, w, fmt >> 24 & 7)), ty = static_cast<uint32_t>(wrap(y, h, fmt >> 28 & 7)), cpp = tex_cpp(fmt);
        return decode(fmt, load(level_at(u, level) + swz(w, h, tx, ty) * cpp, cpp));
    }
    // Texel centres at half texels: the texture origins of the corner
    Rgba filter(uint32_t u, uint32_t level, double s, double t, bool linear) {
        const uint32_t fmt = t_fmt[u];
        const double x = s * std::max(1u << (fmt >> 16 & 15) >> level, 1u), y = t * std::max(1u << (fmt >> 20 & 15) >> level, 1u);
        if (!linear) return texel(u, level, static_cast<int>(std::floor(x)), static_cast<int>(std::floor(y)));
        const int x0 = static_cast<int>(std::floor(x - 0.5)), y0 = static_cast<int>(std::floor(y - 0.5));
        const double fx = x - 0.5 - x0, fy = y - 0.5 - y0;
        double r[4] = {};
        for (int i = 0; i < 4; ++i) {
            const Rgba c = texel(u, level, x0 + (i & 1), y0 + (i >> 1));
            for (int k = 0; k < 4; ++k) r[k] += c.c[k] * (i & 1 ? fx : 1 - fx) * (i >> 1 ? fy : 1 - fy);
        }
        Rgba o;
        for (int k = 0; k < 4; ++k) o.c[k] = static_cast<uint32_t>(r[k] + 0.5);
        return o;
    }
    // The bias in 1/8 is added to log2 rho; *_MIPMAP_NEAREST takes the level the sum truncates to
    Rgba sample(uint32_t u, double s, double t, double rho) {
        const uint32_t fl = t_filter[u], levels = t_fmt[u] >> 12 & 15, minf = fl >> 24 & 7, magf = fl >> 28 & 7;
        if ((fl & 0x0000ffffu) != R::kTfiBase || !levels || !minf || minf > 6 || !magf || magf > 2) fail("texture filter %x", fl);
        const double lambda = std::log2(std::max(rho, 1e-12)) + static_cast<int8_t>(fl >> 16 & 0xff) / 8.0;
        if (lambda <= 0) return filter(u, 0, s, t, magf == R::kFilterLinear);
        const bool lin = minf == 2 || minf == 4 || minf == 6;
        if (minf <= 2) return filter(u, 0, s, t, lin);
        const uint32_t a = std::min(static_cast<uint32_t>(lambda), levels - 1);
        if (minf <= 4 || a == levels - 1) return filter(u, a, s, t, lin);
        const double f = lambda - std::floor(lambda);
        const Rgba p = filter(u, a, s, t, lin), q = filter(u, a + 1, s, t, lin);
        Rgba o;
        for (int k = 0; k < 4; ++k) o.c[k] = static_cast<uint32_t>(p.c[k] * (1 - f) + q.c[k] * f + 0.5);
        return o;
    }
    static bool compare(uint32_t f, uint32_t a, uint32_t b) {
        switch (f) {
        case 1: return false;
        case 2: return a < b;
        case 3: return a == b;
        case 4: return a <= b;
        case 5: return a > b;
        case 6: return a != b;
        case 7: return a >= b;
        default: return true;
        }
    }
    // One channel group of a combiner stage: out = map(in0 * in1 + in2 * in3) in 8 bits
    // The primary colour comes with the fraction of its interpolation
    uint32_t combine(uint32_t word, uint32_t stage, int k, const Rgba* src, const double* prim) {
        double in[4];
        for (int i = 0; i < 4; ++i) {
            const uint32_t b = word >> 8 * i & 0xff, s = b >> 2 & 7, ch = k == 3 || (b & R::kCbAlpha) ? 3 : k;
            if (i < 3 && (b & 0xe0)) fail("combiner input %x", b);
            if (s == 0 || s == 7 || (s == R::kCbPrevious && !stage)) fail("combiner source %x in stage %u", s, stage);
            const double v = s == R::kCbPrimary ? prim[ch] : src[s].c[ch];
            in[i] = (b & R::kCbInverse ? 255 - v : v) / 255.0;
        }
        double r = in[0] * in[1] + in[2] * in[3];
        switch (word >> 29) {
        case 1: break;
        case 2: r *= 2; break;
        case 3: r *= 4; break;
        case 4: r -= 0.5; break;
        case 7: r = (r - 0.5) * 2; break;
        default: fail("combiner map %x", word >> 29);
        }
        return static_cast<uint32_t>(std::clamp(r, 0.0, 1.0) * 255 + 0.5);
    }

    void triangle(uint32_t i0, uint32_t i1, uint32_t i2) {
        if (i0 >= R::kTriSlots || i1 >= R::kTriSlots || i2 >= R::kTriSlots) return fail("vertex slot %x", i0 | i1 << 4 | i2 << 8);
        const uint32_t idx[3] = {i0, i1, i2};
        if (!tri_dma[0] || !tri_dma[1] || !tri_surf || !s3_dma[0] || !s3_dma[1]) return fail("triangle without DMA objects or surfaces");
        const uint32_t c0 = ctrl[0], bl = blend;
        if (!(c0 & R::kC0OriginCorner) || !(c0 & R::kC0ZFixed) || !(c0 & R::kC0CullNone) || (c0 & R::kC0Dither) || !(bl & R::kBlGouraud) ||
            !(bl & R::kBlPerspective) || !(bl & R::kBlMaskMsb))
            fail("control %x blend %x", c0, bl);
        double p[3][10];
        uint32_t col[3][2];
        for (int v = 0; v < 3; ++v)
            for (uint32_t k = 0; k < R::kTriVertexWords; ++k) {
                const uint32_t bits = slot[idx[v]][k];
                float f;
                memcpy(&f, &bits, 4);
                p[v][k] = f;
                if (k == 4 || k == 5) col[v][k - 4] = bits;
            }
        for (int v = 0; v < 3; ++v)
            if (!(std::fabs(p[v][0]) <= 2048) || !(std::fabs(p[v][1]) <= 2048) || !(p[v][2] >= 0 && p[v][2] <= 1) || !(p[v][3] > 0))
                return fail("vertex in slot %u outside the setup range", idx[v]);
        auto edge = [](const double* a, const double* b, double x, double y) { return (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]); };
        const double area = edge(p[0], p[1], p[2][0], p[2][1]);
        if (area == 0) return;
        ++triangles;
        const uint32_t type = s3_fmt >> 8 & 15, cf = s3_fmt & 0xff, cpp = cf == R::kS3A8R8G8B8 || cf == R::kS3X8R8G8B8 ? 4 : 2;
        if ((type != 1 && type != 2) || (cf != R::kS3A8R8G8B8 && cf != R::kS3X8R8G8B8 && cf != R::kS3R5G6B5) || (s3_color & 63) || (s3_zeta & 63))
            return fail("3D surfaces %x at %x", s3_fmt, s3_color);
        const uint32_t sw = 1u << (s3_fmt >> 16 & 15), sh = 1u << (s3_fmt >> 24 & 15);
        auto weights = [&](double x, double y, double* w) {
            for (int i = 0; i < 3; ++i) w[i] = edge(p[(i + 1) % 3], p[(i + 2) % 3], x, y) / area;
        };
        auto uv = [&](double x, double y, uint32_t u, double& s, double& t) {
            double w[3], ns = 0, nt = 0, d = 0;
            weights(x, y, w);
            for (int i = 0; i < 3; ++i) ns += w[i] * p[i][3] * p[i][6 + 2 * u], nt += w[i] * p[i][3] * p[i][7 + 2 * u], d += w[i] * p[i][3];
            s = ns / d, t = nt / d;
        };
        const int x0 = std::max(static_cast<int>(std::floor(std::min({p[0][0], p[1][0], p[2][0]}))), static_cast<int>(uclip[0]));
        const int y0 = std::max(static_cast<int>(std::floor(std::min({p[0][1], p[1][1], p[2][1]}))), static_cast<int>(uclip[1]));
        const int x1 = std::min(static_cast<int>(std::ceil(std::max({p[0][0], p[1][0], p[2][0]}))), static_cast<int>(uclip[2]) - 1);
        const int y1 = std::min(static_cast<int>(std::ceil(std::max({p[0][1], p[1][1], p[2][1]}))), static_cast<int>(uclip[3]) - 1);
        bool uses[2] = {};
        for (uint32_t s = 0; s < 2; ++s)
            for (int i = 0; i < 4; ++i)
                for (const uint32_t wd : {cb_a[s], cb_c[s]}) {
                    const uint32_t src = wd >> (8 * i + 2) & 7;
                    if (src == R::kCbTexture0 || src == R::kCbTexture1) uses[src - R::kCbTexture0] = true;
                }
        for (uint32_t u = 0; u < 2; ++u)
            if (uses[u] && ((t_off[u] & (R::kTexAlign - 1)) || (t_fmt[u] & 0xff) != (R::kTfOriginCorner | R::kTfDmaA)))
                return fail("texture %u at %x", u, t_off[u]);
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                const double cx = x + 0.5, cy = y + 0.5;
                double w[3];
                weights(cx, cy, w);
                bool in = true;
                for (int i = 0; i < 3 && in; ++i) {
                    const double *a = p[(i + 1) % 3], *b = p[(i + 2) % 3];
                    const double ex = (b[0] - a[0]) * (area > 0 ? 1 : -1), ey = (b[1] - a[1]) * (area > 0 ? 1 : -1);
                    in = w[i] > 0 || (w[i] == 0 && (ey < 0 || (ey == 0 && ex > 0)));
                }
                if (!in) continue;
                if (type == 2 && (static_cast<uint32_t>(x) >= sw || static_cast<uint32_t>(y) >= sh)) return fail("pixel %u,%u outside the swizzled surface", x, y);
                Rgba src[8] = {};
                src[R::kCbZero] = {{0, 0, 0, 0}}, src[R::kCbConstant] = argb(factor);
                // colours, specular and fog in perspective, as the PERSPECTIVE bit asks (a hardware question)
                double pw[3], pd = 0;
                for (int i = 0; i < 3; ++i) pd += w[i] * p[i][3];
                for (int i = 0; i < 3; ++i) pw[i] = w[i] * p[i][3] / pd;
                auto lin = [&](int which, int shift) {
                    double r = 0;
                    for (int i = 0; i < 3; ++i) r += pw[i] * (col[i][which] >> shift & 255);
                    return std::clamp(r, 0.0, 255.0);
                };
                Rgba spec;
                double prim[4];
                for (int k = 0; k < 4; ++k) {
                    prim[k] = lin(0, k == 3 ? 24 : 16 - 8 * k), spec.c[k] = static_cast<uint32_t>(lin(1, k == 3 ? 24 : 16 - 8 * k) + 0.5);
                    src[R::kCbPrimary].c[k] = static_cast<uint32_t>(prim[k] + 0.5);
                }
                for (uint32_t u = 0; u < 2; ++u) {
                    if (!uses[u]) continue;
                    // one level of detail for 2x2 pixels from their first row and column
                    const double qx = (x & ~1) + 0.5, qy = (y & ~1) + 0.5, tw = 1u << (t_fmt[u] >> 16 & 15), th = 1u << (t_fmt[u] >> 20 & 15);
                    double s, t, s0, t0, sx, tx, sy, ty;
                    uv(cx, cy, u, s, t), uv(qx, qy, u, s0, t0), uv(qx + 1, qy, u, sx, tx), uv(qx, qy + 1, u, sy, ty);
                    const double rho = std::max(std::hypot((sx - s0) * tw, (tx - t0) * th), std::hypot((sy - s0) * tw, (ty - t0) * th));
                    src[R::kCbTexture0 + u] = sample(u, s, t, rho);
                    if (dbg && dbg(x, y)) fprintf(stderr, "DBG unit %u s %.5f t %.5f rho %.4f filter %x format %x\n", u, s, t, rho, t_filter[u], t_fmt[u]);
                }
                Rgba c = src[R::kCbPrimary];
                for (uint32_t s = 0; s < 2; ++s) {
                    src[R::kCbPrevious] = c;
                    for (int k = 0; k < 3; ++k) c.c[k] = combine(cb_c[s], s, k, src, prim);
                    c.c[3] = combine(cb_a[s], s, 3, src, prim);
                }
                if (dbg && dbg(x, y))
                    fprintf(stderr, "DBG %d,%d prim a %.4f t1 a %u z %.6f c %u %u %u %u t0 %u %u %u %u\n", x, y, prim[3], src[6].c[3], w[0] * p[0][2] + w[1] * p[1][2] + w[2] * p[2][2], c.c[0], c.c[1], c.c[2], c.c[3], src[5].c[0], src[5].c[1], src[5].c[2], src[5].c[3]);
                if (bl & R::kBlSpecular)
                    for (int k = 0; k < 3; ++k) c.c[k] = std::min(c.c[k] + spec.c[k], 255u);
                if (bl & R::kBlFog) {
                    const Rgba fc = argb(fogc);
                    for (int k = 0; k < 3; ++k) c.c[k] = (c.c[k] * spec.c[3] + fc.c[k] * (255 - spec.c[3]) + 127) / 255;
                }
                if ((c0 & R::kC0AlphaEnable) && !compare(c0 >> 8 & 15, c.c[3], c0 & 0xff)) continue;
                shade(static_cast<uint32_t>(x), static_cast<uint32_t>(y), w, p, c, cpp, type == 2, sw, sh);
            }
    }

    // Stencil, depth, blending and the write of a fragment
    void shade(uint32_t x, uint32_t y, const double* w, const double (*p)[10], Rgba c, uint32_t cpp, bool swizzled, uint32_t sw, uint32_t sh) {
        const uint32_t c0 = ctrl[0], c1 = ctrl[1], c2 = ctrl[2], bl = blend;
        const uint32_t ca = swizzled ? s3_color + swz(sw, sh, x, y) * cpp : s3_color + y * (s3_pitch & 0xffff) + x * cpp;
        const uint32_t za = swizzled ? s3_zeta + swz(sw, sh, x, y) * cpp : s3_zeta + y * (s3_pitch >> 16) + x * cpp;
        if ((c0 & (R::kC0ZEnable | R::kC0StencilWrite)) || (c1 & R::kC1StencilEnable)) {
            const uint32_t bits = cpp == 4 ? 24 : 16, zw = load(za, cpp);
            uint32_t zv = cpp == 4 ? zw >> 8 : zw, st = cpp == 4 ? zw & 0xff : 0;
            double z = 0;
            for (int i = 0; i < 3; ++i) z += w[i] * p[i][2];
            const uint32_t nz = static_cast<uint32_t>(std::llround(std::clamp(z, 0.0, 1.0) * std::exp2(bits))) & ((1u << bits) - 1); // 1.0 wraps
            const bool zpass = !(c0 & R::kC0ZEnable) || compare(c0 >> R::kC0ZFuncShift & 15, nz, zv);
            bool spass = true;
            if (c1 & R::kC1StencilEnable) {
                if (cpp != 4) fail("stencil with a 16 bit depth buffer");
                const uint32_t ref = c1 >> 8 & 0xff, mask = c1 >> 16 & 0xff;
                spass = compare(c1 >> 4 & 15, ref & mask, st & mask);
                const uint32_t op = !spass ? c2 & 15 : !zpass ? c2 >> 4 & 15 : c2 >> 8 & 15;
                uint32_t ns = st;
                switch (op) {
                case 1: break;
                case 2: ns = 0; break;
                case 3: ns = ref; break;
                case 4: ns = std::min(st + 1, 255u); break;
                case 5: ns = st ? st - 1 : 0; break;
                case 6: ns = ~st & 0xff; break;
                case 7: ns = (st + 1) & 0xff; break;
                case 8: ns = (st - 1) & 0xff; break;
                default: fail("stencil operation %x", op);
                }
                if (c0 & R::kC0StencilWrite) {
                    const uint32_t wm = c1 >> 24;
                    st = (st & ~wm) | (ns & wm);
                }
            }
            if (dbg && dbg(static_cast<int>(x), static_cast<int>(y))) fprintf(stderr, "DBG zs at %x word %x nz %x zpass %d spass %d c0 %x c1 %x c2 %x\n", za, zw, nz, zpass, spass, c0, c1, c2);
            if (spass && zpass && (c0 & R::kC0ZEnable) && (c0 & R::kC0ZWrite)) zv = nz;
            if (c0 & (R::kC0ZEnable | R::kC0StencilWrite)) store(za, cpp == 4 ? zv << 8 | st : zv, cpp);
            if (!spass || !zpass) return;
        }
        const uint32_t dv = load(ca, cpp);
        const bool alpha = (s3_fmt & 0xff) == R::kS3A8R8G8B8;
        Rgba d = cpp == 4 ? argb(dv) : Rgba{{widen(dv >> 11, 5), widen(dv >> 5 & 63, 6), widen(dv & 31, 5), 255}};
        if (!alpha) d.c[3] = 255;
        if (bl & R::kBlEnable) {
            const uint32_t sf = bl >> R::kBlSrcShift & 15, df = bl >> R::kBlDstShift & 15;
            auto factor_of = [&](uint32_t f, int k) -> uint32_t {
                switch (f) {
                case 1: return 0;
                case 2: return 255;
                case 3: return c.c[k];
                case 4: return 255 - c.c[k];
                case 5: return c.c[3];
                case 6: return 255 - c.c[3];
                case 7: return d.c[3];
                case 8: return 255 - d.c[3];
                case 9: return d.c[k];
                case 10: return 255 - d.c[k];
                case 11: return k == 3 ? 255 : std::min(c.c[3], 255 - d.c[3]);
                default: fail("blend factor %x", f); return 0;
                }
            };
            Rgba o;
            for (int k = 0; k < 4; ++k) o.c[k] = std::min((c.c[k] * factor_of(sf, k) + d.c[k] * factor_of(df, k) + 127) / 255, 255u);
            c = o;
        }
        static constexpr uint32_t kWrite[4] = {R::kC0RedWrite, R::kC0GreenWrite, R::kC0BlueWrite, R::kC0AlphaWrite};
        for (int k = 0; k < 4; ++k)
            if (!(c0 & kWrite[k])) c.c[k] = d.c[k];
        auto q = [](uint32_t v, uint32_t bits) { return (v * ((1u << bits) - 1) + 127) / 255; };
        uint32_t px = cpp == 4 ? c.c[3] << 24 | c.c[0] << 16 | c.c[1] << 8 | c.c[2] : q(c.c[0], 5) << 11 | q(c.c[1], 6) << 5 | q(c.c[2], 5);
        if (cpp == 4 && !alpha) px = (px & 0x00ffffffu) | (dv & 0xff000000u);
        if (cpp == 2 && !(c0 & (R::kC0RedWrite | R::kC0GreenWrite | R::kC0BlueWrite))) px = dv;
        store(ca, px, cpp);
    }
};

} // namespace emu
