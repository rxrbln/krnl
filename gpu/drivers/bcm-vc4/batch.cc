// VideoCore IV batches: the draws to one set of targets, binned together and rendered at flush
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/pipe.h"
#include "drivers/bcm-vc4/texture.h"

namespace fb::vc4 {

namespace P = gpu::pipe;

namespace {

constexpr uint32_t kTilePool = 96u * 1024u; // for lists beyond the first block of each tile, before the binner asks for more

uint32_t umin(uint32_t a, uint32_t b) { return a < b ? a : b; }

cl::PixelFormat pixel_format(abi::PipeFmt f) { return P::fmt_info(f).bytes == 2 && !format(f).zs ? cl::k565 : cl::kRgba8888; }

uint32_t unorm8(float v) { return v >= 1.0f ? 255u : v > 0.0f ? static_cast<uint32_t>(v * 255.0f + 0.5f) : 0u; }

// The stride of the frame that loads and stores both images right, 0 if there is none
uint32_t frame_width(const TargetKey& a, const TargetKey& b) {
    if (!a.addr || !b.addr) return a.addr ? a.stride : b.stride;
    const uint32_t w = umin(a.stride, b.stride);
    return w > a.stride - a.unit && w > b.stride - b.unit ? w : 0;
}

// The copy of a colour image in the layout of a texture of its size, whose stride a depth image has as well
bool copy_target(const P::Surface& s, P::Surface& out) {
    P::Texture t;
    Layout l;
    t.fmt = s.fmt, t.width = s.width, t.height = s.height;
    if (!tex_layout(t, l)) return false;
    Bo& bo = g_pipe.copy;
    if (bo.bytes < l.bytes) {
        wait_idle();
        bo_free(*g_pipe.dev, bo);
        if (!bo_alloc(*g_pipe.dev, l.bytes, bo)) return false;
    }
    out = {};
    out.mem = {kSysBase + (bo.gpu & (kRamEnd - 1)), l.bytes};
    out.width = s.width, out.height = s.height, out.fmt = s.fmt, out.tiling = kColorTiling, out.pitch = l.level[0].stride;
    return true;
}

bool tile_slot(uint32_t bytes, TileSlot*& slot) {
    TileSlot& s = g_pipe.slot[g_pipe.next_slot];
    if (s.bo.bytes < bytes) {
        if (s.bo.valid()) retire_bin(*g_pipe.dev, g_pipe.queue, s.bo, s.seq);
        if (!bin_alloc(*g_pipe.dev, bytes, s.bo)) {
            wait_idle(); // what finished work holds may do
            if (!bin_alloc(*g_pipe.dev, bytes, s.bo)) return false;
        }
    }
    g_pipe.next_slot ^= 1;
    slot = &s;
    return true;
}

bool begin(const TargetKey& color, const TargetKey& zs, const TargetKey& drawn, uint32_t width) {
    Batch& b = g_pipe.batch;
    b.bcl.clear(), b.state.clear();
    b.color = color, b.zs = zs, b.drawn = drawn, b.copied = {}, b.frame = {};
    b.draws = 0, b.bin_after = 0;
    b.color_clear = b.zs_clear = b.color_written = b.zs_used = b.zs_written = false;
    b.x0 = b.y0 = ~0u, b.x1 = b.y1 = 0;
    Frame& f = b.frame;
    f.width = width;
    f.height = !zs.addr ? drawn.h : !drawn.addr ? zs.h : umin(drawn.h, zs.h);
    f.color.addr = drawn.addr, f.color.mem = drawn.mem, f.color.px = pixel_format(drawn.fmt);
    f.zs.addr = zs.addr, f.zs.mem = zs.mem;
    f.tiles_x = (width + kTile - 1) / kTile;
    const uint32_t tiles_y = (f.height + kTile - 1) / kTile;
    const TileMemory m = tile_memory(f.tiles_x * tiles_y, kTilePool);
    TileSlot* slot = nullptr;
    if (!tile_slot(m.bytes, slot)) return pipe_decline(*g_pipe.fb, "no binner memory");
    b.tile_mem = slot->bo.gpu;
    f.lists = b.tile_mem + m.lists;
    cl::binning_config(b.bcl, f.lists, m.list_bytes, b.tile_mem, f.tiles_x, tiles_y);
    cl::simple(b.bcl, cl::kStartTileBinning);
    cl::prim_list_format(b.bcl);
    b.open = b.bcl.ok();
    return b.open;
}

void submitted(uint64_t seq) {
    for (uint32_t gpu : g_pipe.batch_bos) {
        SysBo* s = g_pipe.sys.find(gpu, 1);
        if (!s) continue;
        if (seq) s->seq = seq, s->write_seq = s->batch_writes ? seq : s->write_seq;
        s->in_batch = s->batch_writes = false;
    }
    g_pipe.batch_bos.clear();
}

// Loads and stores of what the draws did to the targets; false: nothing changed
bool resolve(Batch& b) {
    Frame& f = b.frame;
    const bool clear = b.color_clear || b.zs_clear;
    f.color.store = f.color.addr && (b.color_written || b.color_clear);
    f.zs.store = f.zs.addr && (b.zs_written || b.zs_clear);
    if (!f.color.store && !f.zs.store) return false;
    f.color.load = f.color.store && !b.color_clear;
    f.zs.load = f.zs.addr && (b.zs_used || f.zs.store) && !b.zs_clear;
    f.clear = clear;
    if (clear) b.x0 = b.y0 = 0, b.x1 = f.width, b.y1 = f.height;
    f.x0 = b.x0 / kTile, f.y0 = b.y0 / kTile;
    f.x1 = (umin(b.x1, f.width) + kTile - 1) / kTile, f.y1 = (umin(b.y1, f.height) + kTile - 1) / kTile;
    return f.x0 < f.x1 && f.y0 < f.y1;
}

bool submit_batch(Batch& b) {
    Device& d = *g_pipe.dev;
    Job j;
    if (b.draws) {
        cl::simple(b.bcl, cl::kIncrementSemaphore); // the rendering list waits for it
        cl::simple(b.bcl, cl::kFlush);
        if (!place_list(b.bcl, j.bin_start, j.bin_end)) return false;
        j.tile_mem = b.tile_mem, j.bin_after = b.bin_after;
    } else {
        b.frame.lists = 0;
    }
    cl::List l;
    rcl(l, b.frame);
    if (!place_list(l, j.render_start, j.render_end)) return false;
    const uint64_t seq = submit(d, g_pipe.queue, j);
    submitted(seq);
    if (!seq) return false;
    for (TileSlot& s : g_pipe.slot)
        if (s.bo.gpu == b.tile_mem) s.seq = seq;
    g_pipe.arena.retire(seq);
    return true;
}

} // namespace

bool key_of(const P::Surface& s, TargetKey& k) {
    k = {};
    if (!s.valid()) return true;
    const Format f = format(s.fmt);
    if (s.samples != 1 || s.layers != 1 || (s.tiling && s.tiling != kColorTiling) || !(f.target || f.zs)) return false;
    k.w = s.width, k.h = s.height, k.fmt = s.fmt;
    if (!k.w || !k.h || k.w > kMaxSize || k.h > kMaxSize) return false;
    if (s.pitch && !s.driver_zs && !s.tiling) {
        const uint32_t row = s.width * f.cpp;
        k.addr = gpu_addr(s.mem.vram, uint64_t{s.pitch} * (s.height - 1) + row);
        k.unit = 16 / f.cpp, k.stride = s.pitch / f.cpp, k.partial = s.pitch - row >= 16;
        return !f.zs && k.addr && !(k.addr & 15) && !(s.pitch & 15) && k.stride <= kMaxSize;
    }
    P::Texture t;
    t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height, t.levels = s.levels;
    if (s.driver_zs || s.tiling) t.target = abi::PipeTexTarget::k2D, t.width = s.width, t.height = s.height, t.levels = 1;
    Layout l;
    if (!tex_layout(t, l) || s.level >= l.levels || s.layer >= l.faces || l.bytes > s.mem.size) return false;
    const Level& v = l.level[s.level];
    const uint32_t base = gpu_addr(s.mem.vram, l.bytes);
    if (!base || (base & (kPage - 1))) return false;
    k.addr = base + s.layer * l.face_stride + v.offset;
    k.stride = v.stride / f.cpp, k.unit = utile_w(f.cpp) * (v.tiling == Tiling::kT ? 8 : 1);
    k.mem = static_cast<cl::MemFormat>(v.tiling);
    return true;
}

bool batch_targets(const P::State& st, TargetKey& color, TargetKey& zs) {
    FbDev& fb = *g_pipe.fb;
    if (st.ncolor > 1) return pipe_decline(fb, "render targets", st.ncolor);
    if (st.stencil.valid()) return pipe_decline(fb, "separate stencil");
    if (!key_of(st.ncolor ? st.color[0] : P::Surface{}, color)) return pipe_decline(fb, "colour target", pipe_ev(st.color[0].fmt));
    if (!key_of(st.zs, zs)) return pipe_decline(fb, "depth target", pipe_ev(st.zs.fmt));
    if ((color.addr && !format(color.fmt).target) || (zs.addr && !format(zs.fmt).zs)) return pipe_decline(fb, "target format");
    return color.addr || zs.addr || pipe_decline(fb, "no target");
}

bool batch_use(const P::State& st, uint32_t draws) {
    Batch& b = g_pipe.batch;
    TargetKey color, zs, drawn;
    if (!batch_targets(st, color, zs)) return false;
    if (b.open && color == b.color && zs == b.zs && b.draws + draws <= kMaxDraws) return true;
    if (!batch_flush()) return false;
    reclaim();
    drawn = color;
    P::Surface copy;
    uint32_t w = frame_width(color, zs);
    if (!w) {
        const P::Rect all{0, 0, color.w, color.h};
        if (!copy_target(st.color[0], copy) || !draw_blit(copy, all, st.color[0], all, abi::PipeFilter::kNearest, false, false) || !batch_flush())
            return false;
        if (!key_of(copy, drawn) || !(w = frame_width(drawn, zs))) return pipe_decline(*g_pipe.fb, "strides of the targets");
    }
    if (!begin(color, zs, drawn, w)) return false;
    if (copy.valid()) b.copied = st.color[0];
    return true;
}

bool batch_clear(const P::State& st, const P::Clear& c) {
    const bool masks = !(c.mask & abi::kPipeClearNoMasks);
    TargetKey color, zs;
    if (!batch_targets(st, color, zs)) return false;
    const bool clear_color = (c.mask & abi::kPipeClearColor) && color.addr;
    const bool depth = c.mask & abi::kPipeClearDepth, stencil = c.mask & abi::kPipeClearStencil;
    const bool clear_zs = zs.addr && (depth || stencil);
    uint32_t w = ~0u, h = ~0u;
    if (color.addr) w = color.w, h = color.h;
    if (zs.addr) w = umin(w, zs.w), h = umin(h, zs.h);
    // The tile buffer clears whole images: a part of them, or of their channels, is drawn
    if (st.scissor_en && (st.scissor.x || st.scissor.y || st.scissor.w < w || st.scissor.h < h)) return false;
    if (clear_color) {
        const uint32_t channels = format(color.fmt).alpha ? 0xfu : 0x7u;
        if (color.partial || w < color.w || h < color.h || (masks && (st.blend[0].color_mask & channels) != channels)) return false;
    }
    if (clear_zs) {
        if (w < zs.w || h < zs.h || !depth || (masks && !st.ds.depth_write)) return false;
        if (P::fmt_has_stencil(zs.fmt) && (!stencil || (masks && st.ds.front.writemask != 0xff))) return false;
    }
    if (!clear_color && !clear_zs) return true;
    const bool all = (clear_color || !color.addr) && (clear_zs || !zs.addr);
    Batch& b = g_pipe.batch;
    const bool same = b.open && color == b.color && zs == b.zs;
    if (same && b.draws && !all) return false; // cheaper than storing and loading the other image
    if (same && b.draws && !batch_flush()) return false;
    if (!batch_use(st)) return false;
    Frame& f = b.frame;
    if (clear_color) {
        const uint32_t red = format(color.fmt).red_byte;
        f.clear_color = unorm8(c.color[0]) << 8 * red | unorm8(c.color[1]) << 8 | unorm8(c.color[2]) << 8 * (2 - red) | unorm8(c.color[3]) << 24;
        b.color_clear = true;
        batch_uses(st.color[0].mem.vram, st.color[0].mem.size, true);
    }
    if (clear_zs) {
        const float z = c.depth;
        f.clear_z = z >= 1.0f ? 0xffffffu : z > 0.0f ? static_cast<uint32_t>(static_cast<double>(z) * 16777215.0 + 0.5) : 0u;
        f.clear_stencil = c.stencil;
        b.zs_clear = true;
        batch_uses(st.zs.mem.vram, st.zs.mem.size, true);
    }
    return true;
}

bool place_list(const cl::List& l, uint32_t& start, uint32_t& end) {
    constexpr uint32_t kPiece = 32u * 1024u, kBranchBytes = 5;
    if (!l.ok() || !l.size()) return false;
    uint8_t* link = nullptr; // room for the branch behind the piece before
    for (uint32_t at = 0; at < l.size();) {
        uint32_t n = 0;
        while (at + n < l.size()) {
            const uint32_t len = cl::length(l.data()[at + n]);
            if (!len || len > l.size() - at - n) return false;
            if (n + len > kPiece) break;
            n += len;
        }
        uint8_t* cpu = nullptr;
        uint32_t gpu = 0;
        if (!g_pipe.arena.alloc(*g_pipe.dev, n + kBranchBytes, 16, cpu, gpu)) return false;
        __builtin_memcpy(cpu, l.data() + at, n);
        if (link) link[0] = cl::kBranch, abi::wr_le32(link + 1, gpu);
        else start = gpu;
        link = cpu + n, at += n, end = gpu + n;
    }
    return true;
}

bool batch_flush() {
    Batch& b = g_pipe.batch;
    if (!b.open) return true;
    b.open = false;
    if (!resolve(b)) return submitted(0), true;
    const P::Surface back = b.color_written || b.color_clear ? b.copied : P::Surface{};
    b.copied = {};
    if (!submit_batch(b)) {
        submitted(0);
        report(*g_pipe.dev, "batch lost: out of memory");
        return false;
    }
    if (!back.valid()) return true;
    P::Surface copy;
    const P::Rect all{0, 0, back.width, back.height};
    return copy_target(back, copy) && draw_blit(back, all, copy, all, abi::PipeFilter::kNearest, false, false) && batch_flush();
}

} // namespace fb::vc4
