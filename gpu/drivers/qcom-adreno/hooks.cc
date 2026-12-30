// Adreno 7xx: gpu-srv hooks for memory, synchronization, uploads, clears and blits
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/qcom-adreno/hooks.h"
#include "drivers/qcom-adreno/static_regs.h"

#include "drivers/qcom-adreno/blit.h"
#include "drivers/qcom-adreno/fmt.h"
#include "drivers/qcom-adreno/surf.h"

namespace fb::adreno {

namespace {

using P = abi::PipeFmt;

Driver* g_driver;

constexpr uint32_t align_up(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }
uint32_t bits(float f) { return __builtin_bit_cast(uint32_t, f); }

// Format of texel copies: bits pass unchanged (SNORM would clamp -128, sRGB would round trip through linear), with
// the same UBWC compatibility as the texture format (turnip copy_format)
P copy_format(P f) {
    switch (f) {
        case P::kR8Snorm: return P::kR8Unorm;
        case P::kR8G8Snorm: return P::kR8G8Unorm;
        case P::kR8G8B8A8Snorm: case P::kR8G8B8A8Srgb: return P::kR8G8B8A8Unorm;
        case P::kB8G8R8A8Srgb: return P::kB8G8R8A8Unorm;
        case P::kR16Snorm: return P::kR16Unorm;
        case P::kR16G16Snorm: return P::kR16G16Unorm;
        case P::kR16G16B16A16Snorm: return P::kR16G16B16A16Unorm;
        case P::kR9G9B9E5Float: return P::kR32Uint;
        default: return f;
    }
}

bool integer(P f) {
    const uint8_t k = gpu::pipe::fmt_info(f).kind;
    return k == gpu::pipe::kUint || k == gpu::pipe::kSint;
}

} // namespace

bool target_of(const gpu::pipe::Surface& s, bool stencil_plane, Target& t) {
    if (!s.valid() || !s.layers) return false;
    if (!s.pitch) {
        return surf::planes(surf::shape(s), t.planes) && surf::format_view_ok(t.planes, s.storage_fmt, s.fmt) &&
               surf::target(s, t.planes, mem::Space::iova(s.mem.vram), stencil_plane, t.rt);
    }
    // Linear surfaces of gpu-srv: one image at mem
    const fmt::Info fi = fmt::info(s.fmt);
    if (stencil_plane || s.layers > 1 || s.samples > 1 || !fi.cpp || fi.block_w != 1) return false;
    layout::Desc d;
    d.width = s.width, d.height = s.height, d.cpp = fi.cpp, d.tile = layout::Tile::kLinear, d.ubwc = false;
    d.pitch = s.pitch;
    if (!layout::compute(d, t.linear)) return false;
    t.rt = rt::Surface{&t.linear, mem::Space::iova(s.mem.vram), s.fmt, 0, 0, 1};
    return true;
}


bool Driver::init(Gpu& g, const ChipInfo& chip, const Platform& p, uint64_t vram_pa, uint64_t vram_bytes,
                  uint64_t reach) {
    release();
    gpu_ = &g, chip_ = &chip;
    if (!g.create_context(ctx_)) return gpu_ = nullptr, fail("no GPU context");
    if (!space_.init(p, ctx_.pt, ctx_.asid, vram_pa, vram_bytes, reach) || !q_.init(g, ctx_, p.dma_coherent)) {
        release();
        return fail("no GPU address space");
    }
    pm4::Writer pro(q_.prologue());
    if (!static_regs::emit(pro, chip)) return release(), fail("no static registers for the chip");
    ready_ = true;
    return true;
}

void Driver::release() {
    if (!gpu_) return;
    if (ready_) (void)q_.wait_idle(kIdleTimeoutUs);
    q_.release();
    space_.release();
    gpu_->destroy_context(ctx_);
    if (g_driver == this) g_driver = nullptr;
    gpu_ = nullptr, ready_ = false, pass_open_ = false;
}

bool Driver::wait_idle() {
    end_pass();
    if (q_.wait_idle(kIdleTimeoutUs)) return true;
    // A hung GPU: reset it and tell gpu-srv, which drops the work
    const bool ok = gpu_->recover();
    if (dev_) {
        if (!ok) dev_->hw_lost = true;
        if (dev_->gpu_reset) dev_->gpu_reset(dev_, GpuReset{ok, false, 0, 0, 0});
    }
    return fail("GPU hang");
}

const uint8_t* Driver::cpu_of(uint64_t off, uint64_t bytes) const {
    const uint64_t vram = space_.vram();
    if (off >= vram) return space_.cpu(off, bytes);
    if (!dev_ || !dev_->pixels || bytes > vram - off) return nullptr;
    return reinterpret_cast<const uint8_t*>(const_cast<const uint32_t*>(dev_->pixels)) + off;
}

bool Driver::write(uint64_t off, const void* data, uint32_t bytes) {
    if (!bytes) return true;
    uint64_t iova = 0;
    uint8_t* cpu = nullptr;
    if (!q_.scratch(bytes, 64, iova, cpu)) return fail("no staging memory");
    __builtin_memcpy(cpu, data, bytes);
    return copy_from(mem::Space::iova(off), iova, bytes);
}

bool Driver::copy(uint64_t dst, uint64_t src, uint64_t bytes) {
    return copy_from(mem::Space::iova(dst), mem::Space::iova(src), bytes);
}

bool Driver::copy_from(uint64_t dst_iova, uint64_t src_iova, uint64_t bytes) {
    end_pass();
    const size_t mk = q_.mark();
    pm4::Writer& o = q_.cmd();
    blit::begin(o, *chip_);
    if (!blit::copy(o, dst_iova, src_iova, bytes)) return undo(mk, "copy");
    blit::end(o);
    return o.ok || undo(mk, "no command memory");
}

uint64_t Driver::tex_size(const gpu::pipe::Texture& t) const {
    const fmt::Info fi = fmt::info(t.fmt == P::kZ32FloatS8X24Uint ? P::kZ32Float : t.fmt);
    if (!fi.cpp) return 0;
    surf::Planes p;
    return surf::planes(surf::shape(t), p) ? p.size : 0;
}

bool Driver::staging(P f, uint32_t w, uint32_t h, layout::Layout& l, uint64_t& iova, uint8_t*& cpu) {
    const fmt::Info fi = fmt::info(f);
    layout::Desc d;
    d.width = w, d.height = h, d.cpp = fi.cpp, d.tile = layout::Tile::kLinear, d.ubwc = false;
    // The 2D engine's source pitch, and 16 texels for wide formats as imported linear layouts require
    const uint32_t a = fi.cpp > 8 ? 16 * fi.cpp : kStagingPitchAlign;
    d.pitch = align_up(w * fi.cpp, a);
    return layout::compute(d, l) && q_.scratch(l.size, 64, iova, cpu);
}

bool Driver::texel_copy(const gpu::pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                        uint32_t w, uint32_t h, bool to_tex, const Rows& rows, bool stencil_plane) {
    surf::Planes p;
    if (!surf::planes(surf::shape(t), p)) return fail("no layout");
    const layout::Layout* tl = stencil_plane ? &p.stencil : &p.main;
    P f = copy_format(t.fmt);
    if (f == P::kZ32FloatS8X24Uint) f = stencil_plane ? P::kS8Uint : P::kZ32Float;
    // Compressed formats: whole blocks as unsigned texels of their size, x/y/w/h in blocks
    const fmt::Info fi = fmt::info(t.fmt);
    layout::Layout bv;
    if (fi.block_w > 1) {
        f = fi.cpp == 16 ? P::kR32G32B32A32Uint : fi.cpp == 8 ? P::kR32G32Uint : P::kNone;
        if (f == P::kNone || !layout::block_view(*tl, level, fi.block_w, fi.block_h, bv)) return fail("block copy");
        tl = &bv, level = 0;
    }
    const uint64_t base = mem::Space::iova(t.mem.vram) + (stencil_plane ? p.stencil_offset : 0);
    const rt::Surface ts{tl, base, f, level, layer, 1};
    const rt::Surface ss{rows.layout, rows.iova, rows.mem_fmt != P::kNone ? rows.mem_fmt : f, 0, 0, 1};
    blit::Blit b;
    b.mask = rows.mask;
    const int32_t img[4] = {int32_t(x), int32_t(y), int32_t(x + w), int32_t(y + h)}, row[4] = {0, 0, int32_t(w), int32_t(h)};
    for (uint32_t i = 0; i < 4; ++i) b.dst[i] = to_tex ? img[i] : row[i], b.src[i] = to_tex ? row[i] : img[i];
    end_pass();
    const size_t mk = q_.mark();
    pm4::Writer& o = q_.cmd();
    blit::begin(o, *chip_);
    if (rows.zero_first && !to_tex) {
        const rt::Surface zs{rows.layout, rows.iova, P::kR8G8B8A8Unorm, 0, 0, 1};
        const uint32_t zero[4] = {};
        if (rows.layout->cpp != 4 || !blit::clear(o, zs, {0, 0, w, h}, zero, 0)) return undo(mk, "texel copy");
    }
    if (!blit::blit(o, to_tex ? ts : ss, to_tex ? ss : ts, b)) return undo(mk, "texel copy");
    blit::end(o);
    return o.ok || undo(mk, "no command memory");
}

bool Driver::tex_write(const gpu::pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                       uint32_t w, uint32_t h, const void* data) {
    if (!w || !h) return true;
    if (t.samples > 1) return fail("multisampled upload");
    const uint8_t* src = static_cast<const uint8_t*>(data);
    layout::Layout sl, ssl;
    uint64_t iova = 0, siova = 0;
    uint8_t *cpu = nullptr, *scpu = nullptr;
    if (t.fmt == P::kZ32FloatS8X24Uint) {
        // Packed rows of depth float, stencil byte, 24 unused bits into the two planes
        if (!staging(P::kZ32Float, w, h, sl, iova, cpu) || !staging(P::kS8Uint, w, h, ssl, siova, scpu))
            return fail("no staging memory");
        for (uint32_t r = 0; r < h; ++r)
            for (uint32_t i = 0; i < w; ++i) {
                const uint8_t* px = src + (uint64_t(r) * w + i) * 8;
                __builtin_memcpy(cpu + uint64_t(r) * sl.levels[0].pitch + 4 * i, px, 4);
                scpu[uint64_t(r) * ssl.levels[0].pitch + i] = px[4];
            }
        return texel_copy(t, level, layer, x, y, w, h, true, {iova, &sl}, false) &&
               texel_copy(t, level, layer, x, y, w, h, true, {siova, &ssl}, true);
    }
    // Rows of texels, or of blocks
    const fmt::Info fi = fmt::info(t.fmt);
    if (x % fi.block_w || y % fi.block_h) return fail("unaligned block upload");
    const uint32_t bx = x / fi.block_w, by = y / fi.block_h;
    const uint32_t bw = (w + fi.block_w - 1) / fi.block_w, bh = (h + fi.block_h - 1) / fi.block_h;
    if (!staging(t.fmt, bw, bh, sl, iova, cpu)) return fail("no staging memory");
    for (uint32_t r = 0; r < bh; ++r)
        __builtin_memcpy(cpu + uint64_t(r) * sl.levels[0].pitch, src + uint64_t(r) * bw * fi.cpp, size_t(bw) * fi.cpp);
    return texel_copy(t, level, layer, bx, by, bw, bh, true, {iova, &sl}, false);
}

bool Driver::tex_read(const gpu::pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                      uint32_t w, uint32_t h, void* data) {
    if (!w || !h) return true;
    if (t.samples > 1) return fail("multisampled readback");
    uint8_t* dst = static_cast<uint8_t*>(data);
    layout::Layout sl, ssl;
    uint64_t iova = 0, siova = 0;
    uint8_t *cpu = nullptr, *scpu = nullptr;
    const bool split = t.fmt == P::kZ32FloatS8X24Uint;
    const P f = split ? P::kZ32Float : t.fmt;
    const fmt::Info fi = fmt::info(f);
    if (x % fi.block_w || y % fi.block_h) return fail("unaligned block readback");
    x /= fi.block_w, y /= fi.block_h, w = (w + fi.block_w - 1) / fi.block_w, h = (h + fi.block_h - 1) / fi.block_h;
    if (!staging(f, w, h, sl, iova, cpu) || (split && !staging(P::kS8Uint, w, h, ssl, siova, scpu)))
        return fail("no staging memory");
    if (!texel_copy(t, level, layer, x, y, w, h, false, {iova, &sl}, false) ||
        (split && !texel_copy(t, level, layer, x, y, w, h, false, {siova, &ssl}, true)) || !wait_idle())
        return false;
    const uint32_t cpp = fi.cpp;
    for (uint32_t r = 0; r < h; ++r) {
        if (!split) {
            __builtin_memcpy(dst + uint64_t(r) * w * cpp, cpu + uint64_t(r) * sl.levels[0].pitch, size_t(w) * cpp);
            continue;
        }
        for (uint32_t i = 0; i < w; ++i) {
            uint8_t* px = dst + (uint64_t(r) * w + i) * 8;
            __builtin_memcpy(px, cpu + uint64_t(r) * sl.levels[0].pitch + 4 * i, 4);
            px[4] = scpu[uint64_t(r) * ssl.levels[0].pitch + i], px[5] = px[6] = px[7] = 0;
        }
    }
    return true;
}

bool Driver::tex_copy(const gpu::pipe::Texture& t, uint32_t level, uint32_t layer, const gpu::pipe::Rect& r,
                      uint32_t aspect, uint64_t off, uint32_t pitch, bool to_mem) {
    if (!r.w || !r.h || t.samples > 1) return false;
    const bool split = t.fmt == P::kZ32FloatS8X24Uint, z24 = t.fmt == P::kZ24UnormS8Uint;
    const bool stencil = aspect == abi::kPipeCopyStencil, depth = aspect == abi::kPipeCopyDepth;
    if (split && !aspect) return false;
    // Packed rows per aspect as gpu-srv defines them: stencil bytes, 32 bit depth (Z24: top byte 0)
    Rows rows;
    P mf = split ? (stencil ? P::kS8Uint : P::kZ32Float) : copy_format(t.fmt);
    if (z24 && stencil) mf = P::kS8Uint, rows.mask = to_mem ? 0xf : 0x8;
    if (z24 && depth) mf = P::kZ24UnormS8Uint, rows.mask = 0x7, rows.zero_first = true;
    const fmt::Info fi = fmt::info(t.fmt);
    if (fi.block_w > 1) mf = fi.cpp == 16 ? P::kR32G32B32A32Uint : fi.cpp == 8 ? P::kR32G32Uint : P::kNone;
    const fmt::Info mi = fmt::info(mf);
    if (!mi.cpp || r.x % fi.block_w || r.y % fi.block_h) return false;
    const uint32_t x = r.x / fi.block_w, y = r.y / fi.block_h;
    const uint32_t w = (r.w + fi.block_w - 1) / fi.block_w, h = (r.h + fi.block_h - 1) / fi.block_h;
    // Linear rows the 2D engine reaches: 64 byte bases, 128 byte source pitches
    if (!to_mem && pitch % kStagingPitchAlign) return false;
    layout::Desc d;
    d.width = w, d.height = h, d.cpp = mi.cpp, d.tile = layout::Tile::kLinear, d.ubwc = false, d.pitch = pitch;
    layout::Layout ml;
    if (!layout::compute(d, ml)) return false;
    rows.iova = mem::Space::iova(off), rows.layout = &ml, rows.mem_fmt = mf;
    const char* keep = reason;
    if (texel_copy(t, level, layer, x, y, w, h, !to_mem, rows, split && stencil)) return true;
    reason = keep;
    return false;
}

bool Driver::clear(const gpu::pipe::State& st, const gpu::pipe::Clear& c) {
    const bool nomask = c.mask & abi::kPipeClearNoMasks;
    auto rect = [&](const rt::Surface& s, blit::Rect& r) {
        const layout::Layout& l = *s.layout;
        r = {0, 0, l.width >> s.level ? l.width >> s.level : 1, l.height >> s.level ? l.height >> s.level : 1};
        if (!st.scissor_en) return true;
        const uint32_t x1 = st.scissor.x + st.scissor.w < r.w ? st.scissor.x + st.scissor.w : r.w;
        const uint32_t y1 = st.scissor.y + st.scissor.h < r.h ? st.scissor.y + st.scissor.h : r.h;
        if (st.scissor.x >= x1 || st.scissor.y >= y1) return false;
        r = {st.scissor.x, st.scissor.y, x1 - st.scissor.x, y1 - st.scissor.y};
        return true;
    };
    end_pass();
    const size_t mk = q_.mark();
    pm4::Writer& o = q_.cmd();
    bool begun = false;
    auto run = [&](const rt::Surface& s, const uint32_t v[4], uint32_t aspects, uint32_t channels = 0xf) {
        blit::Rect r;
        if (!rect(s, r)) return true; // empty scissor
        if (!begun) blit::begin(o, *chip_), begun = true;
        return blit::clear(o, s, r, v, aspects, channels);
    };

    if (c.mask & abi::kPipeClearColor)
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            const gpu::pipe::Surface& s = st.color[i];
            if (!s.valid()) continue;
            const uint32_t m = nomask ? 0xf : st.blend[i].color_mask & 0xfu;
            uint32_t written = 0;
            if (!blit::clear_channels(s.fmt, m, written)) return undo(mk, "colour clear with a write mask");
            if (!written) continue;
            Target t;
            if (!target_of(s, false, t)) return undo(mk, "colour clear target");
            uint32_t v[4];
            for (uint32_t k = 0; k < 4; ++k) v[k] = integer(s.fmt) ? c.color_bits[k] : bits(c.color[k]);
            if (!run(t.rt, v, 0, m)) return undo(mk, "colour clear");
        }

    const bool depth = (c.mask & abi::kPipeClearDepth) && (nomask || st.ds.depth_write) && st.zs.valid();
    const gpu::pipe::Surface& ss = gpu::pipe::stencil_target(st);
    const uint8_t wm = nomask ? 0xff : st.ds.front.writemask;
    bool stencil = (c.mask & abi::kPipeClearStencil) && ss.valid() && wm;
    if (stencil && wm != 0xff) return undo(mk, "stencil clear with a write mask");
    const uint32_t v[4] = {bits(c.depth), c.stencil, 0, 0};
    if (depth) {
        Target t;
        if (!target_of(st.zs, false, t)) return undo(mk, "depth clear target");
        // Z24S8 clears the stencil with the depth when both go to it
        const bool both = stencil && &ss == &st.zs && st.zs.fmt == P::kZ24UnormS8Uint;
        if (!run(t.rt, v, blit::kAspectDepth | (both ? blit::kAspectStencil : 0))) return undo(mk, "depth clear");
        if (both) stencil = false;
    }
    if (stencil) {
        Target t;
        const bool split = ss.fmt == P::kZ32FloatS8X24Uint;
        if (!target_of(ss, split, t)) return undo(mk, "stencil clear target");
        if (t.rt.format != P::kZ24UnormS8Uint && t.rt.format != P::kS8Uint) return undo(mk, "stencil clear format");
        if (!run(t.rt, v, blit::kAspectStencil)) return undo(mk, "stencil clear");
    }
    if (begun) blit::end(o);
    return o.ok || fail("no command memory");
}

bool Driver::blit(const gpu::pipe::Surface& dst, const gpu::pipe::Surface& src, const gpu::pipe::Blit& b) {
    const uint32_t zs = b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil);
    if (zs && (b.mask & abi::kPipeBlitColor)) return fail("mixed blit");
    if (zs && dst.fmt != src.fmt) return fail("depth/stencil blit formats");
    const bool depth = zs & abi::kPipeBlitDepth, stencil = zs & abi::kPipeBlitStencil;
    // Z24S8 in one pass with a channel mask, Z32F_S8 plane by plane
    const bool split = dst.fmt == P::kZ32FloatS8X24Uint;
    if (zs) {
        const uint8_t fl = split ? fmt::kDepth | fmt::kStencil : fmt::info(dst.fmt).flags;
        if ((depth && !(fl & fmt::kDepth)) || (stencil && !(fl & fmt::kStencil))) return fail("depth/stencil blit aspects");
        if (stencil && b.filter == abi::PipeFilter::kLinear) return fail("filtered stencil blit");
    }
    blit::Blit bb;
    for (uint32_t i = 0; i < 4; ++i) bb.dst[i] = b.dst[i], bb.src[i] = b.src[i];
    bb.linear = b.filter == abi::PipeFilter::kLinear;
    if (dst.fmt == P::kZ24UnormS8Uint) bb.mask = (depth ? 0x7u : 0) | (stencil ? 0x8u : 0);
    const blit::Rect clip{b.clip.x, b.clip.y, b.clip.w, b.clip.h};
    bb.scissor = &clip;
    end_pass();
    const size_t mk = q_.mark();
    pm4::Writer& o = q_.cmd();
    blit::begin(o, *chip_);
    for (uint32_t pass = 0; pass < 2; ++pass) {
        const bool plane = pass == 1;
        if (plane && !(split && stencil)) break;
        if (!plane && split && !depth) continue;
        Target d, s;
        if (!target_of(dst, plane, d) || !target_of(src, plane, s)) return undo(mk, "blit surfaces");
        if (d.rt.layers != s.rt.layers) return undo(mk, "blit layers");
        if (!blit::blit(o, d.rt, s.rt, bb)) return undo(mk, "blit");
    }
    blit::end(o);
    return o.ok || undo(mk, "no command memory");
}

void Driver::hook(FbDev& d) {
    g_driver = this;
    dev_ = &d;
    d.hw_flush = [](FbDev*) { g_driver->end_pass(), (void)g_driver->q_.flush(); };
    d.hw_fence = [](FbDev*) { return g_driver->end_pass(), g_driver->q_.fence(); };
    d.hw_fence_passed = [](FbDev*, uint64_t t) { return g_driver->q_.passed(t); };
    d.hw_wait_idle = [](FbDev*) { (void)g_driver->wait_idle(); };
    d.hw_stop = [](FbDev*) { (void)g_driver->wait_idle(); };

    d.sys_reach = space_.reach();
    d.sys_max_addr = 0;
    d.hw_sys_take = [](FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
        uint64_t size = 0;
        if (!bytes || bytes > self->sys_limit || self->sys_used > self->sys_limit - bytes) return false;
        if (!g_driver->space_.take(bytes, off, cpu, size)) return false;
        self->sys_used += size;
        return true;
    };
    d.hw_sys_give = [](FbDev* self, uint64_t off) {
        const uint64_t size = g_driver->space_.give(off);
        self->sys_used -= size <= self->sys_used ? size : self->sys_used;
    };
    if (space_.can_share()) {
        d.hw_sys_map = [](FbDev*, const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off) {
            return g_driver->space_.map(bus, count, page, cpu, off);
        };
        d.hw_sys_unmap = [](FbDev*, uint64_t off) { g_driver->space_.unmap(off); };
    }
    d.hw_sys_cpu = [](const FbDev*, uint64_t off, uint64_t bytes) -> uint8_t* {
        return const_cast<uint8_t*>(g_driver->cpu_of(off, bytes));
    };

    d.pipe_write = [](FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
        return g_driver->write(dst, data, bytes) || (self->pipe_reason = g_driver->reason, false);
    };
    d.pipe_copy = [](FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
        return g_driver->copy(dst, src, bytes) || (self->pipe_reason = g_driver->reason, false);
    };
    d.pipe_tex_size = [](FbDev*, const gpu::pipe::Texture& t) { return g_driver->tex_size(t); };
    d.pipe_tex_align = [](FbDev*, const gpu::pipe::Texture&) { return surf::kAlign; };
    d.pipe_tex_write = [](FbDev* self, const gpu::pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x,
                          uint32_t y, uint32_t w, uint32_t h, const void* data) {
        return g_driver->tex_write(t, level, layer, x, y, w, h, data) || (self->pipe_reason = g_driver->reason, false);
    };
    d.pipe_fmt_caps = [](FbDev*, abi::PipeFmt f) { return fmt::caps(f); };
    d.pipe_caps = [](FbDev*, abi::PipeCaps& c) { g_driver->caps(c); };
    d.pipe_tex_views = true;
    d.pipe_2d_pitch = 64;
    d.pipe_tex_linear = true;
    d.pipe_draw_supported = [](FbDev* self, const gpu::pipe::State& st, const gpu::pipe::Draw& dr) {
        return g_driver->draw_supported(st, dr) || (self->pipe_reason = g_driver->reason, false);
    };
    d.pipe_draw = [](FbDev* self, gpu::pipe::State& st, const gpu::pipe::Draw& dr) {
        return g_driver->draw(st, dr) || (self->pipe_reason = g_driver->reason, false);
    };
    d.pipe_shader_create = [](FbDev* self, const gpu::shader::Module& m) {
        gpu::pipe::Shader* sh = g_driver->shader_create(m);
        if (!sh) self->pipe_reason = g_driver->reason;
        return sh;
    };
    d.pipe_shader_destroy = [](FbDev*, gpu::pipe::Shader* sh) { g_driver->shader_destroy(sh); };
    d.pipe_dispatch_supported = [](FbDev* self, const gpu::pipe::State& st, const gpu::pipe::Dispatch& dp) {
        return g_driver->dispatch_supported(st, dp) || (self->pipe_reason = g_driver->reason, false);
    };
    d.pipe_dispatch = [](FbDev* self, gpu::pipe::State& st, const gpu::pipe::Dispatch& dp) {
        return g_driver->dispatch(st, dp) || (self->pipe_reason = g_driver->reason, false);
    };
    d.pipe_tex_copy = [](FbDev*, const gpu::pipe::Texture& t, uint32_t level, uint32_t layer, const gpu::pipe::Rect& r,
                         uint32_t aspect, uint64_t off, uint32_t pitch, bool to_mem) {
        return g_driver->tex_copy(t, level, layer, r, aspect, off, pitch, to_mem);
    };
    d.pipe_tex_read = [](FbDev* self, const gpu::pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x,
                         uint32_t y, uint32_t w, uint32_t h, void* data) {
        return g_driver->tex_read(t, level, layer, x, y, w, h, data) || (self->pipe_reason = g_driver->reason, false);
    };
    d.pipe_clear = [](FbDev* self, gpu::pipe::State& st, const gpu::pipe::Clear& c) {
        return g_driver->clear(st, c) || (self->pipe_reason = g_driver->reason, false);
    };
    d.pipe_blit_region = [](FbDev* self, const gpu::pipe::Surface& dst, const gpu::pipe::Surface& src,
                            const gpu::pipe::Blit& b) {
        return g_driver->blit(dst, src, b) || (self->pipe_reason = g_driver->reason, false);
    };
}

} // namespace fb::adreno
