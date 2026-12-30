// VMware SVGA3D: the memory of gpu-srv as MOBs, the device's surfaces over it and which copy is the newest
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/mem.h"
#include "drivers/vmware-svga/svga.h"

namespace fb::svga {
namespace {

constexpr uint64_t kBoAlign = 64u << 10, kSysTop = 1ull << 32; // offsets stay below 4 GiB (uint32_t hooks of gpu-srv)

uint32_t div_up(uint32_t v, uint32_t d) { return (v + d - 1u) / d; }
uint32_t mip(uint32_t v, uint32_t l) { return v >> l ? v >> l : 1u; }

// Index of the first BO at or past off
uint32_t bo_index(const Gb& g, uint64_t off) {
    uint32_t lo_i = 0, hi_i = static_cast<uint32_t>(g.bos.size());
    while (lo_i < hi_i) {
        const uint32_t m = (lo_i + hi_i) / 2;
        if (g.bos[m]->off < off) lo_i = m + 1;
        else hi_i = m;
    }
    return lo_i;
}

// First fit between the BOs, at kBoAlign
bool place(SvgaDev& d, SysBo* bo) {
    Gb& g = d.gb;
    const uint64_t need = (uint64_t{bo->bytes} + kBoAlign - 1) & ~(kBoAlign - 1);
    uint64_t at = g.sys_base;
    uint32_t i = 0;
    for (; i < g.bos.size(); ++i) {
        if (g.bos[i]->off - at >= need) break;
        at = (g.bos[i]->off + g.bos[i]->bytes + kBoAlign - 1) & ~(kBoAlign - 1);
    }
    if (at + need > g.sys_end || !g.bos.push(nullptr)) return false;
    for (uint32_t j = static_cast<uint32_t>(g.bos.size()) - 1u; j > i; --j) g.bos[j] = g.bos[j - 1];
    g.bos[i] = bo, bo->off = at;
    return true;
}

// MOB over 4 KiB pages: those of `page` bytes are split
bool mob_over(SvgaDev& d, const uint64_t* bus, uint32_t count, uint32_t page, uint32_t bytes, Mob& m) {
    const uint32_t per = page / kPage;
    if (!per || page % kPage || !m.data.bus.resize(size_t{count} * per)) return false;
    for (uint32_t i = 0; i < count; ++i)
        for (uint32_t k = 0; k < per; ++k) m.data.bus[i * per + k] = bus[i] + uint64_t{k} * kPage;
    m.data.bytes = bytes;
    return mob_create_pages(d, m);
}

void res_destroy(SvgaDev& d, Res* r) {
    pipe_drop_sid(d, r->sid);
    (void)put3d(d, false, kCmdBindGbSurface, r->sid, kInvalidId);
    (void)put3d(d, false, kCmdDestroyGbSurface, r->sid);
    d.gb.surfaces.give(r->sid);
    usr::destroy(r);
}

// The device writes the copy of r back into the pages, in order with the commands before
bool readback(SvgaDev& d, Res& r) {
    SysBo& bo = *r.bo;
    if (!put3d(d, false, kCmdReadbackGbSurface, r.sid)) return false;
    bo.busy = d.gb.seq_last + 1u, r.dirty = false, bo.front = nullptr;
    r.gen = ++bo.gen; // the pages changed, the other copies are older now
    return true;
}

} // namespace

uint32_t fmt_block(uint32_t fmt, uint32_t& bw, uint32_t& bh) {
    bw = bh = 1;
    if ((fmt >= 101 && fmt <= 112) || (fmt >= 136 && fmt <= 138) || fmt == 143 || fmt == 144 || (fmt >= 146 && fmt <= 151)) {
        bw = bh = 4; // T:248-311 BC1..BC7, 8 bytes for BC1 and BC4
        return (fmt <= 102 || (fmt >= 107 && fmt <= 109) || fmt == 136 || fmt == 143) ? 8u : 16u;
    }
    if ((fmt >= 46 && fmt <= 48) || fmt == 122) return 16;
    if (fmt >= 49 && fmt <= 52) return 12;
    if ((fmt >= 53 && fmt <= 63) || (fmt >= 123 && fmt <= 125)) return 8;
    if (fmt <= 2 || (fmt >= 64 && fmt <= 82) || fmt == 98 || (fmt >= 113 && fmt <= 117) || (fmt >= 126 && fmt <= 131) ||
        fmt == 141 || fmt == 142)
        return fmt ? 4u : 0u;
    if (fmt == 3 || fmt == 8 || (fmt >= 83 && fmt <= 91) || (fmt >= 132 && fmt <= 134) || fmt == 139 || fmt == 140 || fmt == 145)
        return 2;
    if ((fmt >= 92 && fmt <= 96) || fmt == 135 || fmt == kFmtBuffer) return 1;
    return 0;
}

// vmw_surface_cache.h vmw_surface_get_image_offset: per layer every level, rows of whole blocks without padding
uint32_t res_pitch(const ResDesc& r, uint32_t level) {
    uint32_t bw, bh;
    const uint32_t b = fmt_block(r.fmt, bw, bh);
    return div_up(mip(r.w, level), bw) * b;
}

static uint32_t level_bytes(const ResDesc& r, uint32_t level) {
    uint32_t bw, bh;
    (void)fmt_block(r.fmt, bw, bh);
    return res_pitch(r, level) * div_up(mip(r.h, level), bh) * mip(r.depth, level);
}

uint32_t res_offset(const ResDesc& r, uint32_t level, uint32_t layer) {
    uint64_t chain = 0, below = 0;
    for (uint32_t l = 0; l < r.levels; ++l) {
        const uint32_t b = level_bytes(r, l);
        chain += b;
        if (l < level) below += b;
    }
    const uint64_t off = chain * layer + below;
    return off >> 32 ? ~0u : static_cast<uint32_t>(off);
}

// vmw_surface_cache.h:174-188: multisampled surfaces take that per sample
uint32_t res_bytes(const ResDesc& r) {
    const uint64_t b = uint64_t{res_offset(r, 0, r.layers)} * r.samples;
    return b >> 32 ? ~0u : static_cast<uint32_t>(b);
}

void mem_init(SvgaDev& d) {
    Gb& g = d.gb;
    g.sys_base = ((d.vram_size + kBoAlign - 1) & ~(kBoAlign - 1)) + kBoAlign; // a gap: never offset 0, never VRAM
    g.sys_end = kSysTop;
    d.base.sys_reach = g.sys_base < g.sys_end ? g.sys_end - g.sys_base : 0;
}

SysBo* bo_take(SvgaDev& d, uint32_t bytes) {
    FbDev& b = d.base;
    const uint64_t size = (uint64_t{bytes} + kPage - 1) & ~uint64_t{kPage - 1};
    if (!bytes || size >> 32 || (b.sys_limit && b.sys_used + size > b.sys_limit)) return nullptr;
    SysBo* bo = usr::make<SysBo>();
    if (!bo) return nullptr;
    bo->bytes = static_cast<uint32_t>(size);
    if (!place(d, bo)) return usr::destroy(bo), nullptr;
    if (!d.sys.mem_alloc(bo->bytes, false, bo->mob.data) || !mob_create_pages(d, bo->mob)) {
        bo_give(d, bo);
        return nullptr;
    }
    bo->cpu = bo->mob.data.cpu;
    b.sys_used += size;
    return bo;
}

SysBo* bo_map(SvgaDev& d, const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu) {
    const uint64_t size = uint64_t{count} * page;
    if (!count || !cpu || size >> 32) return nullptr;
    SysBo* bo = usr::make<SysBo>();
    if (!bo) return nullptr;
    bo->bytes = static_cast<uint32_t>(size), bo->shared = true, bo->cpu = cpu;
    if (!place(d, bo) || !mob_over(d, bus, count, page, bo->bytes, bo->mob)) {
        bo_give(d, bo);
        return nullptr;
    }
    return bo;
}

// The device is done with the pages once it ran the destroys
void bo_give(SvgaDev& d, SysBo* bo) {
    if (!bo) return;
    Gb& g = d.gb;
    for (Res* r : bo->res) res_destroy(d, r);
    bo->res.clear();
    if (bo->mob.id != kInvalidId) mob_destroy(d, bo->mob);
    else if (!bo->shared) d.sys.mem_free(bo->mob.data);
    const uint32_t i = bo_index(g, bo->off);
    if (i < g.bos.size() && g.bos[i] == bo) {
        for (uint32_t j = i; j + 1 < g.bos.size(); ++j) g.bos[j] = g.bos[j + 1];
        g.bos.pop();
    }
    if (!bo->shared && bo->cpu) d.base.sys_used -= bo->bytes;
    usr::destroy(bo);
}

SysBo* bo_at(SvgaDev& d, uint64_t off, uint64_t bytes) {
    const Gb& g = d.gb;
    const uint32_t i = bo_index(g, off + 1);
    if (!i) return nullptr;
    SysBo* bo = g.bos[i - 1];
    return off - bo->off < bo->bytes && bytes <= bo->bytes - (off - bo->off) ? bo : nullptr;
}

Res* res_get(SvgaDev& d, SysBo& bo, const ResDesc& desc) {
    for (Res* r : bo.res)
        if (r->desc == desc) return r;
    const uint32_t bytes = res_bytes(desc);
    uint32_t bw, bh;
    if (!d.gb.ready || !fmt_block(desc.fmt, bw, bh) || bytes == ~0u || bytes > bo.bytes || !bo.res.reserve(bo.res.size() + 1))
        return nullptr;
    Res* r = usr::make<Res>();
    if (!r) return nullptr;
    r->sid = d.gb.surfaces.take(), r->bo = &bo, r->desc = desc, r->bytes = bytes;
    // C:1175-1185 SVGA3dCmdDefineGBSurface_v2; multisampled: C:1189-1200 v3 with the standard pattern at full quality,
    // as Mesa's vmw_screen_svga.c:529-535
    const bool ms = desc.samples > 1, v3 = ms || desc.flags_hi != 0;
    const uint32_t hi = desc.flags_hi | (ms ? kSurfMultisampleHi : 0u);
    if (r->sid == kInvalidId ||
        !(v3 ? put3d(d, false, kCmdDefineGbSurfaceV3, r->sid, desc.flags, hi, desc.fmt, desc.levels,
                     ms ? desc.samples : 0u, ms ? kMsPatternStandard : 0u, ms ? kMsQualityFull : 0u, 0u,
                     desc.w, desc.h, desc.depth, desc.layers)
             : put3d(d, false, kCmdDefineGbSurfaceV2, r->sid, desc.flags, desc.fmt, desc.levels, 0u, 0u, desc.w, desc.h,
                     desc.depth, desc.layers, 0u)) ||
        !put3d(d, false, kCmdBindGbSurface, r->sid, bo.mob.id)) {
        if (r->sid != kInvalidId) d.gb.surfaces.give(r->sid);
        usr::destroy(r);
        return nullptr;
    }
    (void)bo.res.push(r);
    return r;
}

// A newer copy goes back to the pages first, then r takes them unless its copy holds them already
bool res_use(SvgaDev& d, Res& r) {
    SysBo& bo = *r.bo;
    if (bo.front && bo.front != &r && bo.front->dirty && !readback(d, *bo.front)) return false;
    if (bo.front == &r || r.gen == bo.gen) return true;
    if (!put3d(d, false, kCmdUpdateGbSurface, r.sid)) return false;
    bo.busy = d.gb.seq_last + 1u, r.gen = bo.gen;
    return true;
}

void res_wrote(Res& r) {
    r.bo->front = &r, r.dirty = true;
    r.gen = 0; // the pages are older than the copy
}

bool bo_cpu_read(SvgaDev& d, SysBo& bo) {
    if (bo.front && bo.front->dirty && !readback(d, *bo.front)) return false;
    return bo.busy <= d.gb.seq_done || cb_wait(d, bo.busy);
}

// The device must be done with the pages; part of them only: the newest contents are needed around it
bool bo_cpu_write(SvgaDev& d, SysBo& bo, bool partial) {
    if (partial) return bo_cpu_read(d, bo);
    if (bo.front) bo.front->dirty = false, bo.front = nullptr;
    return bo.busy <= d.gb.seq_done || cb_wait(d, bo.busy);
}

void bo_cpu_wrote(SysBo& bo) {
    if (bo.front) bo.front->dirty = false, bo.front = nullptr;
    ++bo.gen;
}

bool mem_read_all(SvgaDev& d) {
    for (SysBo* bo : d.gb.bos)
        if (bo->front && bo->front->dirty && !readback(d, *bo->front)) return false;
    return cb_idle(d);
}

// docs/gpu-shared-memory.md: what the GPU wrote is in the pages at the next fence, what clients wrote reaches the next
// submission
void mem_submit_end(SvgaDev& d) {
    for (SysBo* bo : d.gb.bos)
        if (bo->shared) {
            if (bo->front && bo->front->dirty) (void)readback(d, *bo->front);
            bo_cpu_wrote(*bo);
        }
}

namespace {

bool hook_take(FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    SysBo* bo = bytes >> 32 ? nullptr : bo_take(dev(self), static_cast<uint32_t>(bytes));
    if (!bo) return false;
    off = bo->off, cpu = bo->cpu;
    return true;
}

void hook_give(FbDev* self, uint64_t off) {
    SysBo* bo = bo_at(dev(self), off);
    if (bo && bo->off == off && !bo->shared) bo_give(dev(self), bo);
}

bool hook_map(FbDev* self, const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off) {
    SysBo* bo = bo_map(dev(self), bus, count, page, cpu);
    if (!bo) return false;
    off = bo->off;
    return true;
}

void hook_unmap(FbDev* self, uint64_t off) {
    SysBo* bo = bo_at(dev(self), off);
    if (bo && bo->off == off && bo->shared) bo_give(dev(self), bo);
}

uint8_t* hook_cpu(const FbDev* self, uint64_t off, uint64_t bytes) {
    SysBo* bo = bo_at(dev(const_cast<FbDev*>(self)), off, bytes ? bytes : 1);
    return bo ? bo->cpu + (off - bo->off) : nullptr;
}

// The device renders only into MOBs: no BO goes into the VRAM heap (gpu-srv vram_take keeps it empty then)
bool hook_place(FbDev*, const BoPlace&, uint64_t&) { return false; }

} // namespace

void mem_hooks(FbDev& b) {
    b.hw_sys_take = hook_take, b.hw_sys_give = hook_give, b.hw_sys_map = hook_map, b.hw_sys_unmap = hook_unmap;
    b.hw_sys_cpu = hook_cpu, b.hw_bo_place = hook_place, b.bo_place_kinds = kBoPlaceAll;
    b.pipe_tex_vram = true;
}

} // namespace fb::svga
