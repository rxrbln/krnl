// VideoCore IV pipe hooks: memory, textures, colour buffers, fences and the work of gpu-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/pipe.h"
#include "drivers/bcm-vc4/texture.h"

namespace fb::vc4 {

namespace P = gpu::pipe;

Pipe g_pipe;

namespace {

bool in_display(uint64_t off, uint64_t bytes) { return off + bytes <= g_pipe.fb->vram_bytes; }

SysBo* sys_find(uint64_t off, uint64_t bytes) {
    return off >= kSysBase && off < 2 * kSysBase ? g_pipe.sys.find(static_cast<uint32_t>(off - kSysBase) | g_pipe.dev->alias, bytes) : nullptr;
}

bool take(FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    Device& d = *g_pipe.dev;
    if (!bytes || bytes >= kRamEnd) return false;
    if (self->sys_limit && (bytes > self->sys_limit || self->sys_used > self->sys_limit - bytes)) return false;
    SysBo sb;
    if (!bo_alloc(d, static_cast<uint32_t>(bytes), sb.bo)) {
        // Memory held for finished work may be what is missing
        progress(d, g_pipe.queue), g_pipe.arena.reclaim(d, g_pipe.queue, 0);
        if (!bo_alloc(d, static_cast<uint32_t>(bytes), sb.bo)) return false;
    }
    if (!g_pipe.sys.add(sb)) return bo_free(d, sb.bo), false;
    self->sys_used += sb.bo.bytes;
    off = kSysBase + (sb.bo.gpu & (kRamEnd - 1)), cpu = sb.bo.cpu;
    return true;
}

// gpu-srv frees memory once queued work is done with it (FbDev::hw_sys_give)
void give(FbDev* self, uint64_t off) {
    SysBo sb;
    if (off < kSysBase || !g_pipe.sys.remove(static_cast<uint32_t>(off - kSysBase) | g_pipe.dev->alias, sb)) return;
    self->sys_used -= sb.bo.bytes;
    bo_free(*g_pipe.dev, sb.bo);
}

uint8_t* sys_cpu(const FbDev*, uint64_t off, uint64_t bytes) { return cpu_addr(off, bytes); }

bool pipe_write(FbDev*, uint64_t dst, const void* data, uint32_t bytes) {
    uint8_t* cpu = cpu_addr(dst, bytes);
    if (!cpu || !cpu_ready(dst, bytes, true)) return false;
    __builtin_memcpy(cpu, data, bytes);
    return true;
}

bool pipe_copy(FbDev*, uint64_t dst, uint64_t src, uint64_t bytes) {
    uint8_t *to = cpu_addr(dst, bytes), *from = cpu_addr(src, bytes);
    if (!to || !from || !cpu_ready(dst, bytes, true) || !cpu_ready(src, bytes, false)) return false;
    __builtin_memmove(to, from, bytes);
    return true;
}

uint64_t fence(FbDev*) {
    batch_flush();
    return last_seq(g_pipe.queue);
}

bool fence_passed(FbDev*, uint64_t token) {
    progress(*g_pipe.dev, g_pipe.queue);
    reclaim();
    return passed(g_pipe.queue, token);
}

void hw_flush(FbDev*) { batch_flush(); }
void hw_wait_idle(FbDev*) { wait_idle(); }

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
    return tex_layout(t, l) ? l.bytes : 0;
}
uint64_t tex_align(FbDev*, const P::Texture&) { return kPage; }

P::Texture zs_texture(abi::PipeFmt fmt, uint32_t width, uint32_t height) {
    P::Texture t;
    t.fmt = fmt, t.width = width, t.height = height, t.driver_zs = true;
    return t;
}
uint64_t zs_size(FbDev* fb, abi::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t) {
    return format(fmt).zs ? tex_size(fb, zs_texture(fmt, width, height)) : 0;
}
uint64_t zs_align(FbDev*, abi::PipeFmt, uint32_t, uint32_t, uint32_t) { return kPage; }

bool tex_access(const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* rows, bool write) {
    Layout l;
    if (t.stencil || !tex_layout(t, l) || t.mem.size < l.bytes) return false;
    uint8_t* cpu = cpu_addr(t.mem.vram, l.bytes);
    return cpu && cpu_ready(t.mem.vram, l.bytes, write) && tex_copy(l, format(t.fmt), cpu, level, layer, x, y, w, h, rows, write);
}
bool tex_write(FbDev*, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const void* data) {
    return tex_access(t, level, layer, x, y, w, h, static_cast<uint8_t*>(const_cast<void*>(data)), true);
}
bool tex_read(FbDev*, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, void* data) {
    return tex_access(t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}

bool color_layout_of(abi::PipeFmt fmt, uint32_t width, uint32_t height, Layout& l) {
    P::Texture t;
    t.fmt = fmt, t.width = width, t.height = height;
    return format(fmt).target && tex_layout(t, l);
}

// Colour BOs drawn to are tiled; the firmware's display shows linear rows only
bool color_layout(FbDev*, ColorSurf& c) {
    Layout l;
    if (!(c.use & abi::kTexUseTarget) || !color_layout_of(c.fmt, c.width, c.height, l)) return false;
    c.tiling = kColorTiling, c.pitch = l.level[0].stride, c.align = kPage, c.bytes = l.bytes, c.shows = false;
    return true;
}

bool color_show(FbDev* self, const ColorSurf& c, bool vsync) {
    if (c.tiling || !self->hw_set_scanout || c.vram_off + uint64_t{c.pitch} * c.height > self->vram_bytes) return false;
    return c.pitch == self->pitch && self->hw_set_scanout(self, static_cast<uint32_t>(c.vram_off), vsync);
}

bool color_rows(const ColorSurf& c, const P::Rect& r, uint8_t* rows, bool write) {
    Layout l;
    if (c.tiling != kColorTiling || !color_layout_of(c.fmt, c.width, c.height, l)) return false;
    uint8_t* cpu = cpu_addr(c.vram_off, l.bytes);
    return cpu && tex_copy(l, format(c.fmt), cpu, 0, 0, r.x, r.y, r.w, r.h, rows, write);
}

bool color_cpu_begin(FbDev*, const ColorSurf& c, const P::Rect& r, bool keep, CpuRows& out) {
    const uint32_t cpp = P::fmt_info(c.fmt).bytes;
    if (c.tiling != kColorTiling || !r.w || !r.h || !g_pipe.view.resize(size_t{r.w} * r.h * cpp)) return false;
    if (!cpu_ready(c.vram_off, 1, true) || (keep && !color_rows(c, r, g_pipe.view.data(), false))) return false;
    out.at = g_pipe.view.data(), out.pitch = r.w * cpp;
    return true;
}

void color_cpu_end(FbDev*, const ColorSurf& c, const P::Rect& r, bool written) {
    if (written && g_pipe.view.size() >= size_t{r.w} * r.h * P::fmt_info(c.fmt).bytes) color_rows(c, r, g_pipe.view.data(), true);
}

bool color_read(FbDev*, const ColorSurf& c, const P::Rect& r, uint8_t* out, uint32_t pitch) {
    return c.tiling == kColorTiling && pitch == r.w * P::fmt_info(c.fmt).bytes && cpu_ready(c.vram_off, 1, false) && color_rows(c, r, out, false);
}

bool clear(FbDev*, P::State& st, const P::Clear& c) {
    display_sync();
    return batch_clear(st, c) || shader_clear(st, c);
}

bool blit(FbDev*, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr, abi::PipeFilter filter, bool mirror_x,
          bool mirror_y) {
    display_sync();
    return draw_blit(dst, dr, src, sr, filter, mirror_x, mirror_y);
}

} // namespace

uint32_t gpu_addr(uint64_t off, uint64_t bytes) {
    const uint64_t bus = in_display(off, bytes) ? (g_pipe.display_bus ? (g_pipe.display_bus & (kRamEnd - 1)) + off : 0)
                         : off >= kSysBase ? off - kSysBase : 0;
    return bus && bus + bytes <= kRamEnd ? static_cast<uint32_t>(bus) | g_pipe.dev->alias : 0;
}

uint8_t* cpu_addr(uint64_t off, uint64_t bytes) {
    if (in_display(off, bytes)) return reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(g_pipe.fb->pixels)) + off;
    if (const SysBo* b = sys_find(off, bytes)) return b->bo.cpu + (off - kSysBase - (b->bo.gpu & (kRamEnd - 1)));
    return nullptr;
}

SysBo* batch_uses(uint64_t off, uint64_t bytes, bool write) {
    SysBo* b = bytes ? sys_find(off, 1) : nullptr;
    if (!b) return nullptr;
    if (!b->in_batch) b->in_batch = g_pipe.batch_bos.push(b->bo.gpu);
    b->batch_writes |= write;
    return b;
}

void display_sync() {
    if (g_pipe.fb->vram_bus == g_pipe.display_bus) return;
    wait_idle();
    g_pipe.display_bus = g_pipe.fb->vram_bus;
}

void wait_idle() {
    Device& d = *g_pipe.dev;
    batch_flush();
    if (!wait(d, g_pipe.queue, last_seq(g_pipe.queue), kIdleUs) && !g_pipe.queue.lost) stop_all(d, g_pipe.queue);
    reclaim();
}

void reclaim() { g_pipe.arena.reclaim(*g_pipe.dev, g_pipe.queue); }

bool cpu_ready(uint64_t off, uint64_t bytes, bool write) {
    const SysBo* b = sys_find(off, bytes); // display memory has no record of its use
    if (!b) return wait_idle(), !g_pipe.queue.lost;
    if (b->in_batch && (write || b->batch_writes) && !batch_flush()) return false;
    const uint64_t seq = write ? b->seq : b->write_seq;
    return !seq || wait(*g_pipe.dev, g_pipe.queue, seq, kIdleUs);
}

void attach_memory(FbDev& fb, Device& d) {
    g_pipe.dev = &d, g_pipe.fb = &fb;
    g_pipe.queue.cl_ctx = &g_pipe.arena;
    g_pipe.queue.cl_cpu = [](void* a, uint32_t gpu, uint32_t* avail) { return static_cast<const uint8_t*>(static_cast<Arena*>(a)->cpu_of(gpu, avail)); };
    fb.hw_sys_take = take, fb.hw_sys_give = give, fb.hw_sys_cpu = sys_cpu;
    fb.hw_fence = fence, fb.hw_fence_passed = fence_passed;
    fb.hw_wait_idle = hw_wait_idle, fb.hw_flush = hw_flush, fb.hw_work = work;
    fb.pipe_write = pipe_write, fb.pipe_copy = pipe_copy;
    fb.pipe_2d_pitch = 16;
    fb.pipe_clear = clear, fb.pipe_blit = blit;
    fb.pipe_zs_size = zs_size, fb.pipe_zs_align = zs_align;
    fb.color_layout = color_layout, fb.color_show = color_show, fb.color_cpu_begin = color_cpu_begin;
    fb.color_cpu_end = color_cpu_end, fb.color_read = color_read;
    fb.pipe_tex_size = tex_size, fb.pipe_tex_align = tex_align, fb.pipe_tex_write = tex_write, fb.pipe_tex_read = tex_read;
}

} // namespace fb::vc4
