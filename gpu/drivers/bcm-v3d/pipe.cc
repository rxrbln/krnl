// Broadcom V3D pipe hooks: memory, fences and the work of gpu-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-v3d/pipe.h"
#include "drivers/bcm-v3d/format.h"
#include "drivers/bcm-v3d/texture.h"
#include "common/klog.h"
#include "drivers/fb_drv.h"

namespace fb::v3d {

namespace P = gpu::pipe;

Pipe g_pipe;

namespace {

constexpr uint64_t kIdleUs = 30000000u; // longer than kJobLimitUs: the hang check ends a job before

bool take(FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    Device& d = *g_pipe.dev;
    if (!bytes || bytes > 0xffffffffu - pte::kPage) return false;
    if (self->sys_limit && (bytes > self->sys_limit || self->sys_used > self->sys_limit - bytes)) return false;
    SysBo sb;
    if (!bo_alloc(d, static_cast<uint32_t>(bytes), sb.bo)) {
        // Memory held for finished work may be what is missing
        reclaim(d);
        if (!bo_alloc(d, static_cast<uint32_t>(bytes), sb.bo)) return false;
    }
    if (!g_pipe.sys.add(sb)) return bo_free(d, sb.bo), false;
    self->sys_used += sb.bo.bytes;
    off = sb.bo.gpu - kVaBase, cpu = sb.bo.cpu;
    return true;
}

// gpu-srv frees memory once queued work is done with it (FbDev::hw_sys_give)
void give(FbDev* self, uint64_t off) {
    SysBo sb;
    if (!g_pipe.sys.remove(gpu_addr(off), sb)) return;
    self->sys_used -= sb.bo.bytes;
    bo_free(*g_pipe.dev, sb.bo);
}

uint8_t* sys_cpu(const FbDev* self, uint64_t off, uint64_t bytes) {
    if (off + bytes <= self->vram_bytes) return reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(self->pixels)) + off;
    SysBo* b = sys_find(gpu_addr(off), bytes);
    return b ? b->bo.cpu + (gpu_addr(off) - b->bo.gpu) : nullptr;
}

void wait_idle(FbDev*) {
    Device& d = *g_pipe.dev;
    flush(d);
    if (!wait(d, g_pipe.queue, last_seq(g_pipe.queue), kIdleUs) && !g_pipe.queue.lost) stop_all(d, g_pipe.queue);
    reclaim(d);
}

// CPU access to [off, off + bytes) in order with queued GPU work: the jobs that use it finish first. Display memory
// has no use tracking, all work finishes.
bool ready(FbDev* self, uint64_t off, uint64_t bytes) {
    Device& d = *g_pipe.dev;
    SysBo* b = off + bytes > self->vram_bytes ? sys_find(gpu_addr(off), bytes) : nullptr;
    if (!b) return wait_idle(self), !self->hw_lost;
    if (b->in_batch && !flush(d)) return false;
    return !b->seq || wait(d, g_pipe.queue, b->seq, kIdleUs);
}

bool pipe_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    uint8_t* cpu = sys_cpu(self, dst, bytes);
    if (!cpu || !ready(self, dst, bytes)) return false;
    __builtin_memcpy(cpu, data, bytes);
    return true;
}

bool pipe_copy(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
    uint8_t *to = sys_cpu(self, dst, bytes), *from = sys_cpu(self, src, bytes);
    if (!to || !from || !ready(self, dst, bytes) || !ready(self, src, bytes)) return false;
    __builtin_memmove(to, from, bytes);
    return true;
}

uint64_t fence(FbDev*) {
    flush(*g_pipe.dev);
    return last_seq(g_pipe.queue);
}

bool fence_passed(FbDev*, uint64_t token) {
    Device& d = *g_pipe.dev;
    progress(d, g_pipe.queue);
    reclaim(d);
    return passed(g_pipe.queue, token);
}

void hw_flush(FbDev*) { flush(*g_pipe.dev); }

bool work(FbDev*, uint32_t n, GpuWork& w) {
    if (n) return false;
    const Queue& q = g_pipe.queue;
    w.count = static_cast<uint32_t>(q.next_seq);
    w.last = static_cast<uint32_t>(last_seq(q));
    w.next = static_cast<uint32_t>(q.done_seq + 1);
    w.done = static_cast<uint32_t>(q.done_seq);
    return true;
}

uint64_t tex_size(FbDev*, const P::Texture& t) {
    Layout l;
    return tex_layout(g_pipe.dev->ver(), t, l) ? l.alloc_size : 0;
}

uint64_t tex_align(FbDev*, const P::Texture& t) {
    Layout l;
    return tex_layout(g_pipe.dev->ver(), t, l) ? l.align : 0;
}

// kZ24UnormS8Uint has depth in bits 0-23, V3D D24S8 in bits 8-31 (Mesa v3dx_format_table.c: S8_UINT_Z24_UNORM)
uint32_t to_v3d_zs(uint32_t v) { return v << 8 | v >> 24; }
uint32_t from_v3d_zs(uint32_t v) { return v >> 8 | v << 24; }

// CPU access to a texture waits for the GPU work queued before
bool tex_access(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                uint32_t h, void* rows, bool write) {
    Layout l;
    if (!tex_layout(g_pipe.dev->ver(), t, l) || t.mem.size < l.size) return false;
    uint8_t* cpu = sys_cpu(self, t.mem.vram, l.size);
    if (!cpu || !ready(self, t.mem.vram, l.size)) return false;
    if (t.fmt != abi::PipeFmt::kZ24UnormS8Uint || t.stencil) return tex_copy(l, cpu, level, layer, x, y, w, h, rows, write);
    gpu::Vec<uint32_t> tmp;
    const uint64_t n = uint64_t{w} * h;
    if (!tmp.resize(n)) return false;
    uint32_t* words = static_cast<uint32_t*>(rows);
    if (write)
        for (uint64_t i = 0; i < n; ++i) tmp[i] = to_v3d_zs(words[i]);
    if (!tex_copy(l, cpu, level, layer, x, y, w, h, tmp.data(), write)) return false;
    if (!write)
        for (uint64_t i = 0; i < n; ++i) words[i] = from_v3d_zs(tmp[i]);
    return true;
}

// pipe_tex_copy of colour images in the driver's layout through the tile buffer: uploads of whole level rows
bool tex_copy_hook(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, const P::Rect& r, uint32_t aspect,
                   uint64_t vram_off, uint32_t pitch, bool to_mem) {
    Device& d = *g_pipe.dev;
    if (aspect || t.samples != 1 || t.stencil || r.x || r.y || (!t.driver_layout && !t.tiling)) return false;
    display_sync(self);
    if (!reachable(t.mem.vram, t.mem.size) || !reachable(vram_off, 1)) return false;
    P::Surface s;
    s.mem = t.mem, s.fmt = t.fmt, s.target = t.target, s.tiling = t.tiling, s.use = t.use;
    s.tex_width = t.width, s.tex_height = t.height, s.depth = t.depth, s.levels = t.levels, s.level = level, s.layer = layer;
    s.width = t.width >> level ? t.width >> level : 1, s.height = t.height >> level ? t.height >> level : 1;
    TargetKey img;
    const uint64_t rows_bytes = uint64_t{pitch} * (r.h - 1) + uint64_t{r.w} * P::fmt_info(t.fmt).bytes;
    if (!r.w || !r.h || !key_of(d.ver(), s, img) || !sys_cpu(self, vram_off, rows_bytes)) return false;
    const TargetKey rows{gpu_addr(vram_off), pitch, r.w, r.h, t.fmt, cl::kRaster};
    return to_mem ? tlb_copy(rows, img, r) : tlb_copy(img, rows, r);
}

P::Texture zs_texture(abi::PipeFmt fmt, uint32_t width, uint32_t height) {
    P::Texture t;
    t.fmt = fmt, t.width = width, t.height = height, t.driver_zs = true;
    return t;
}

uint64_t zs_size(FbDev*, abi::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t) {
    Layout l;
    return zs_format(fmt).ok && tex_layout(g_pipe.dev->ver(), zs_texture(fmt, width, height), l) ? l.alloc_size : 0;
}

uint64_t zs_align(FbDev*, abi::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t) {
    Layout l;
    return tex_layout(g_pipe.dev->ver(), zs_texture(fmt, width, height), l) ? l.align : 0;
}

bool tex_write(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
               uint32_t h, const void* data) {
    return tex_access(self, t, level, layer, x, y, w, h, const_cast<void*>(data), true);
}

bool tex_read(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
              uint32_t h, void* data) {
    return tex_access(self, t, level, layer, x, y, w, h, data, false);
}

// Colour BOs drawn to are tiled; the display shows linear rows only (whether the HVS scans out UIF is open)
bool color_layout(FbDev*, ColorSurf& c) {
    Layout l;
    if (!(c.use & abi::kTexUseTarget) || !rt_format(c.fmt).ok()) return false;
    if (!color_layout_of(g_pipe.dev->ver(), c.fmt, c.width, c.height, l)) return false;
    c.tiling = kColorTiling, c.pitch = l.level[0].stride, c.align = l.align, c.bytes = l.alloc_size, c.shows = false;
    return true;
}

bool color_show(FbDev* self, const ColorSurf& c, bool vsync) {
    if (c.tiling || !self->hw_set_scanout) return false;
    if (c.vram_off + uint64_t{c.pitch} * c.height > self->vram_bytes) return false;
    return c.pitch == self->pitch && self->hw_set_scanout(self, static_cast<uint32_t>(c.vram_off), vsync);
}

bool color_rows(FbDev* self, const ColorSurf& c, const P::Rect& r, uint8_t* rows, bool write) {
    Layout l;
    if (c.tiling != kColorTiling || !color_layout_of(g_pipe.dev->ver(), c.fmt, c.width, c.height, l)) return false;
    uint8_t* cpu = sys_cpu(self, c.vram_off, l.size);
    return cpu && tex_copy(l, cpu, 0, 0, r.x, r.y, r.w, r.h, rows, write);
}

bool color_cpu_begin(FbDev* self, const ColorSurf& c, const P::Rect& r, bool keep, CpuRows& out) {
    const uint32_t cpp = P::fmt_info(c.fmt).bytes;
    if (c.tiling != kColorTiling || !r.w || !r.h || !g_pipe.view.resize(size_t{r.w} * r.h * cpp)) return false;
    if (!ready(self, c.vram_off, 1)) return false;
    if (keep && !color_rows(self, c, r, g_pipe.view.data(), false)) return false;
    out.at = g_pipe.view.data(), out.pitch = r.w * cpp;
    return true;
}

void color_cpu_end(FbDev* self, const ColorSurf& c, const P::Rect& r, bool written) {
    if (written && g_pipe.view.size() >= size_t{r.w} * r.h * P::fmt_info(c.fmt).bytes)
        color_rows(self, c, r, g_pipe.view.data(), true);
}

bool color_read(FbDev* self, const ColorSurf& c, const P::Rect& r, uint8_t* out, uint32_t pitch) {
    const uint32_t cpp = P::fmt_info(c.fmt).bytes;
    if (c.tiling != kColorTiling || pitch != r.w * cpp || !ready(self, c.vram_off, 1)) return false;
    return color_rows(self, c, r, out, false);
}

bool clear(FbDev* self, P::State& st, const P::Clear& c) {
    Device& d = *g_pipe.dev;
    display_sync(self);
    return state_reachable(st, false) && batch_clear(d, g_pipe.queue, g_pipe.arena, g_pipe.batch, st, c);
}

} // namespace

void wait_idle_hook(FbDev* self) { wait_idle(self); }

void display_sync(FbDev* self) {
    Device& d = *g_pipe.dev;
    const uint64_t bus = self->vram_bus;
    if (bus == d.display_bus || !d.display_bytes) return;
    wait_idle(self);
    if (d.display_bus) d.table.unmap(kVaBase, d.display_bytes);
    d.display_bus = bus && d.table.map_linear(kVaBase, bus, d.display_bytes, true) ? bus : 0;
    (void)mmu_flush(d);
}

bool reachable(uint64_t off, uint64_t bytes) {
    const Device& d = *g_pipe.dev;
    return !bytes || off >= d.display_bytes || d.display_bus;
}

bool state_reachable(const P::State& st, bool indexed) {
    auto surf = [](const P::Surface& f) { return !f.valid() || reachable(f.mem.vram, f.mem.size); };
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (!surf(st.color[i])) return false;
    if (!surf(st.zs) || !surf(st.stencil)) return false;
    for (uint32_t i = 0; i < st.nattrib; ++i)
        if (!reachable(st.vb[st.attrib[i].slot].mem.vram, st.vb[st.attrib[i].slot].mem.size)) return false;
    if (indexed && !reachable(st.ib.mem.vram, st.ib.mem.size)) return false;
    for (uint32_t g = 0; g < P::kGfxStages; ++g) {
        for (const P::TexBinding& t : st.tex[g])
            if (t.bound() && !reachable(t.tex.mem.vram, t.tex.mem.size)) return false;
        for (const P::CBuf& c : st.cb[g])
            if (!c.cpu && !reachable(c.mem.vram, c.mem.size)) return false;
    }
    return true;
}

bool tlb_copy(const TargetKey& dst, const TargetKey& src, const P::Rect& r) {
    if (!batch_copy(*g_pipe.dev, g_pipe.queue, g_pipe.arena, g_pipe.batch, dst, src, r)) return false;
    // The copy is the last job: later CPU access to either image waits for it
    const uint64_t seq = last_seq(g_pipe.queue);
    if (SysBo* b = sys_find(dst.addr, 1)) b->seq = seq;
    if (SysBo* b = sys_find(src.addr, 1)) b->seq = seq;
    return true;
}

SysBo* sys_find(uint32_t gpu, uint64_t bytes) { return g_pipe.sys.find(gpu, bytes); }

void batch_uses(uint64_t off, uint64_t bytes) {
    SysBo* b = bytes ? sys_find(gpu_addr(off), 1) : nullptr;
    if (!b || b->in_batch) return;
    if (g_pipe.batch_bos.push(b->bo.gpu)) b->in_batch = true;
}

void reclaim(Device& d) { g_pipe.arena.reclaim(d, g_pipe.queue); }

// The BOs the batch used belong to its job from now on (batch_flush calls back, wherever it flushes)
void batch_submitted(uint64_t seq) {
    for (uint32_t gpu : g_pipe.batch_bos)
        if (SysBo* b = sys_find(gpu, 1)) b->in_batch = false, b->seq = seq ? seq : b->seq;
    g_pipe.batch_bos.clear();
}

bool flush(Device& d) {
    if (!g_pipe.batch.open) return true;
    if (batch_flush(d, g_pipe.queue, g_pipe.arena, g_pipe.batch)) return true;
    usr::KlogLine(*d.ring).s("bcm-v3d: batch lost: out of memory");
    return false;
}

void attach_memory(FbDev& fb, Device& d) {
    g_pipe.dev = &d;
    g_pipe.queue.cl_ctx = &g_pipe.arena;
    g_pipe.queue.cl_cpu = [](void* a, uint32_t gpu, uint32_t* avail) { return static_cast<Arena*>(a)->cpu_of(gpu, avail); };
    fb.hw_sys_take = take, fb.hw_sys_give = give, fb.hw_sys_cpu = sys_cpu;
    fb.sys_reach = d.va_bytes - (kVaBase + d.display_bytes);
    fb.hw_fence = fence, fb.hw_fence_passed = fence_passed;
    fb.hw_wait_idle = wait_idle, fb.hw_flush = hw_flush, fb.hw_work = work;
    fb.pipe_write = pipe_write, fb.pipe_copy = pipe_copy, fb.pipe_tex_copy = tex_copy_hook;
    fb.pipe_2d_pitch = 16;
    g_batch_submitted = batch_submitted;
    fb.pipe_clear = clear;
    fb.pipe_zs_size = zs_size, fb.pipe_zs_align = zs_align;
    fb.color_layout = color_layout, fb.color_show = color_show, fb.color_cpu_begin = color_cpu_begin;
    fb.color_cpu_end = color_cpu_end, fb.color_read = color_read;
    fb.pipe_tex_size = tex_size, fb.pipe_tex_align = tex_align, fb.pipe_tex_write = tex_write, fb.pipe_tex_read = tex_read;
}

} // namespace fb::v3d
