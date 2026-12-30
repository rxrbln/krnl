// Software execution of the programmable pipeline: clear and blit operations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_pipe_priv.h"
#include "core/util/sw_2d.h"
#include "core/util/sw_2d_jit.h"
#include "core/util/sw_pool.h"

namespace gpu::sw {

using namespace detail;

namespace {

void fill_rows(uint8_t* base, uint32_t pitch, const Rect32& r, uint32_t bpp, const uint8_t* px, const uint8_t* wm, bool full) {
    const uint32_t w = r.x1 > r.x0 ? uint32_t(r.x1 - r.x0) : 0;
    if (full && w >= 16 && (bpp == 1 || bpp == 2 || bpp == 4)) {
        if (const sw2d::jit::FillRowFn fn = sw2d::jit::lookup_fill(static_cast<uint8_t>(bpp))) {
            uint32_t pix = 0;
            __builtin_memcpy(&pix, px, bpp);
            for (int32_t y = r.y0; y < r.y1; ++y) fn(base + uint64_t(y) * pitch + uint64_t(r.x0) * bpp, pix, w);
            return;
        }
    }
    const uint32_t n = w * bpp, vec = 16 % bpp ? 0 : n & ~15u;
    VU v, keep;
    for (uint32_t i = 0; i < 16; ++i) {
        reinterpret_cast<uint8_t*>(&v)[i] = px[i % bpp] & wm[i % bpp];
        reinterpret_cast<uint8_t*>(&keep)[i] = static_cast<uint8_t>(~wm[i % bpp]);
    }
    for (int32_t y = r.y0; y < r.y1; ++y) {
        uint8_t* row = base + uint64_t(y) * pitch + uint64_t(r.x0) * bpp;
        if (full) {
            for (uint32_t i = 0; i < vec; i += 16) __builtin_memcpy(row + i, &v, 16);
        } else {
            for (uint32_t i = 0; i < vec; i += 16) {
                VU o;
                __builtin_memcpy(&o, row + i, 16);
                o = (o & keep) | v;
                __builtin_memcpy(row + i, &o, 16);
            }
        }
        for (uint32_t i = vec; i < n; ++i) row[i] = static_cast<uint8_t>((row[i] & ~wm[i % bpp]) | (px[i % bpp] & wm[i % bpp]));
    }
}

Rect32 clear_rect(const pipe::State& s, int32_t w, int32_t h) {
    Rect32 r{0, 0, w, h};
    if (s.scissor_en) {
        const int64_t x1 = int64_t{s.scissor.x} + s.scissor.w, y1 = int64_t{s.scissor.y} + s.scissor.h;
        r.x0 = s.scissor.x < uint32_t(w) ? int32_t(s.scissor.x) : w;
        r.y0 = s.scissor.y < uint32_t(h) ? int32_t(s.scissor.y) : h;
        r.x1 = x1 < w ? int32_t(x1) : w;
        r.y1 = y1 < h ? int32_t(y1) : h;
    }
    return r;
}

template <PipeFmt F> void pack_color(const float c[4], uint8_t* out) {
    float v[4];
    for (int k = 0; k < 4; ++k) v[k] = Px<F>::kUnorm ? fm::clamp(c[k], 0.0f, 1.0f) : c[k];
    Px<F>::pack(v, out);
}

bool pack_any(PipeFmt fmt, const float c[4], uint8_t* out) {
    switch (fmt) {
#define SW_PACK_FMT(x)                                                                                                 \
    case PipeFmt::x: pack_color<PipeFmt::x>(c, out); return true;
        SW_COLOR_FORMATS(SW_PACK_FMT)
#undef SW_PACK_FMT
    default: return false;
    }
}

template <PipeFmt F> bool pack_int_fmt(const uint32_t c[4], uint8_t* out) {
    if constexpr (px_int<F>()) return Px<F>::pack_i(c, out), true;
    else return false;
}

// Integer formats: raw components, low bits kept.
bool pack_int(PipeFmt fmt, const uint32_t c[4], uint8_t* out) {
    switch (fmt) {
#define SW_PACK_INT(x)                                                                                                 \
    case PipeFmt::x: return pack_int_fmt<PipeFmt::x>(c, out);
        SW_COLOR_FORMATS(SW_PACK_INT)
#undef SW_PACK_INT
    default: return false;
    }
}

template <PipeFmt F> bool unpack_int_fmt(const uint8_t* p, uint32_t o[4]) {
    if constexpr (px_int<F>()) return Px<F>::unpack_i(p, o), true;
    else return false;
}

bool unpack_int(PipeFmt fmt, const uint8_t* p, uint32_t o[4]) {
    switch (fmt) {
#define SW_UNPACK_INT(x)                                                                                               \
    case PipeFmt::x: return unpack_int_fmt<PipeFmt::x>(p, o);
        SW_COLOR_FORMATS(SW_UNPACK_INT)
#undef SW_UNPACK_INT
    default: return false;
    }
}

using UnpackFn = void (*)(const uint8_t*, float[4]);
UnpackFn unpack_fn(PipeFmt fmt) {
    switch (fmt) {
#define SW_UNPACK_FMT(x)                                                                                               \
    case PipeFmt::x: return Px<PipeFmt::x>::unpack;
        SW_COLOR_FORMATS(SW_UNPACK_FMT)
#undef SW_UNPACK_FMT
    default: return nullptr;
    }
}

// Source coordinate of destination pixel centre p along one axis of a blit (doubles keep INT_MAX edges exact).
struct BlitAxis {
    double d0, scale, s0;
    BlitAxis(int32_t dst0, int32_t dst1, int32_t src0, int32_t src1)
        : d0(dst0), scale(double(int64_t{src1} - src0) / double(int64_t{dst1} - dst0)), s0(src0) {}
    double at(int32_t p) const { return s0 + (p + 0.5 - d0) * scale; }
};

int64_t floor_i64(double v) {
    const int64_t i = static_cast<int64_t>(v);
    return static_cast<double>(i) > v ? i - 1 : i;
}

// Destination pixel range covered by an edge pair, clipped to [lo, hi).
bool blit_span(int32_t a, int32_t b, uint32_t lo, uint32_t n, int32_t dim, int32_t& p0, int32_t& p1) {
    int64_t x0 = a < b ? a : b, x1 = a < b ? b : a;
    if (x0 < lo) x0 = lo;
    if (x1 > int64_t{lo} + n) x1 = int64_t{lo} + n;
    if (x0 < 0) x0 = 0;
    if (x1 > dim) x1 = dim;
    p0 = static_cast<int32_t>(x0), p1 = static_cast<int32_t>(x1);
    return x0 < x1;
}

// Depth of a depth texel as a [0, 1] value and back (glCopyTexImage from a 16-bit depth buffer into Z24S8)
double depth_load(PipeFmt f, const uint8_t* p) {
    if (f == PipeFmt::kZ16Unorm) return (p[0] | p[1] << 8) / 65535.0;
    if (f == PipeFmt::kZ24UnormS8Uint) return (ld32(p) & 0xffffffu) / 16777215.0;
    float v;
    __builtin_memcpy(&v, p, 4);
    return v < 0.0f ? 0.0 : v > 1.0f ? 1.0 : v;
}

void depth_store(PipeFmt f, uint8_t* p, double v) {
    if (f == PipeFmt::kZ16Unorm) {
        const uint32_t z = static_cast<uint32_t>(v * 65535.0 + 0.5);
        p[0] = static_cast<uint8_t>(z), p[1] = static_cast<uint8_t>(z >> 8);
    } else if (f == PipeFmt::kZ24UnormS8Uint) {
        st32(p, (ld32(p) & 0xff000000u) | static_cast<uint32_t>(v * 16777215.0 + 0.5));
    } else {
        const float x = static_cast<float>(v);
        __builtin_memcpy(p, &x, 4);
    }
}

// Clear colours beyond the range of an integer format become its nearest value, as hardware stores them
void clamp_int(PipeFmt fmt, const uint32_t c[4], uint32_t out[4]) {
    const pipe::FmtInfo& fi = pipe::fmt_info(fmt);
    const bool packed = fmt == PipeFmt::kR10G10B10A2Uint;
    for (uint32_t i = 0; i < 4; ++i) {
        const uint32_t bits = packed ? (i < 3 ? 10u : 2u) : fi.bytes * 8u / fi.comps;
        out[i] = c[i];
        if (bits >= 32u) continue;
        if (fi.kind == pipe::kUint) {
            const uint32_t max = (1u << bits) - 1u;
            out[i] = c[i] < max ? c[i] : max;
        } else {
            const int32_t v = static_cast<int32_t>(c[i]), max = (1 << (bits - 1u)) - 1;
            out[i] = static_cast<uint32_t>(v > max ? max : v < -max - 1 ? -max - 1 : v);
        }
    }
}

} // namespace

bool sw_pipe_blit(uint8_t* vram, uint64_t vram_size, const pipe::Surface& dst, const pipe::Rect& dr,
                  const pipe::Surface& src, const pipe::Rect& sr, abi::PipeFilter filter) {
    const uint32_t dbpp = pipe::fmt_info(dst.fmt).bytes, sbpp = pipe::fmt_info(src.fmt).bytes;
    int32_t dw, dh, sw, sh;
    if (!surface_extent(dst, vram_size, dbpp, dw, dh) || !surface_extent(src, vram_size, sbpp, sw, sh)) return false;
    if (!dr.w || !dr.h || !sr.w || !sr.h || uint64_t{dr.x} + dr.w > uint64_t(dw) || uint64_t{dr.y} + dr.h > uint64_t(dh) ||
        uint64_t{sr.x} + sr.w > uint64_t(sw) || uint64_t{sr.y} + sr.h > uint64_t(sh))
        return false;
    uint8_t* const db = mem_at(vram, dst.mem.vram);
    const uint8_t* const sb = mem_at(static_cast<const uint8_t*>(vram), src.mem.vram);
    const bool scaled = dr.w != sr.w || dr.h != sr.h;
    // Same format and no scaling: exact bit copy (also the only path for depth/stencil formats).
    if (dst.fmt == src.fmt && !scaled) {
        for (uint32_t y = 0; y < dr.h; ++y)
            __builtin_memmove(db + uint64_t{dr.y + y} * dst.pitch + uint64_t{dr.x} * dbpp,
                              sb + uint64_t{sr.y + y} * src.pitch + uint64_t{sr.x} * sbpp, uint64_t{dr.w} * dbpp);
        return true;
    }
    const UnpackFn unpack = unpack_fn(src.fmt);
    float probe[4] = {};
    uint8_t tmp[16];
    if (!unpack || !pack_any(dst.fmt, probe, tmp)) return false;
    // Sample at destination pixel centres mapped into the source rectangle; linear clamps to the source surface.
    const float kx = static_cast<float>(sr.w) / static_cast<float>(dr.w), ky = static_cast<float>(sr.h) / static_cast<float>(dr.h);
    const bool ints = pipe::fmt_is_integer(src.fmt) && pipe::fmt_is_integer(dst.fmt); // beyond float precision
    const bool linear = scaled && !ints && filter == abi::PipeFilter::kLinear;
    auto texel = [&](int32_t x, int32_t y, float o[4]) {
        x = x < 0 ? 0 : (x >= sw ? sw - 1 : x), y = y < 0 ? 0 : (y >= sh ? sh - 1 : y);
        unpack(sb + uint64_t(y) * src.pitch + uint64_t(x) * sbpp, o);
    };
    for (uint32_t y = 0; y < dr.h; ++y) {
        const float fy = static_cast<float>(sr.y) + (static_cast<float>(y) + 0.5f) * ky;
        uint8_t* row = db + uint64_t{dr.y + y} * dst.pitch;
        for (uint32_t x = 0; x < dr.w; ++x) {
            const float fx = static_cast<float>(sr.x) + (static_cast<float>(x) + 0.5f) * kx;
            float c[4];
            if (linear) {
                const float ux = fx - 0.5f, uy = fy - 0.5f;
                const int32_t x0 = static_cast<int32_t>(fm::floor(ux)), y0 = static_cast<int32_t>(fm::floor(uy));
                const float ax = ux - static_cast<float>(x0), ay = uy - static_cast<float>(y0);
                float t00[4], t10[4], t01[4], t11[4];
                texel(x0, y0, t00), texel(x0 + 1, y0, t10), texel(x0, y0 + 1, t01), texel(x0 + 1, y0 + 1, t11);
                for (int k = 0; k < 4; ++k) {
                    const float top = t00[k] + (t10[k] - t00[k]) * ax, bot = t01[k] + (t11[k] - t01[k]) * ax;
                    c[k] = top + (bot - top) * ay;
                }
            } else {
                int32_t sx = static_cast<int32_t>(fx), sy = static_cast<int32_t>(fy);
                const int32_t xmax = static_cast<int32_t>(sr.x + sr.w) - 1, ymax = static_cast<int32_t>(sr.y + sr.h) - 1;
                sx = sx < xmax ? sx : xmax, sy = sy < ymax ? sy : ymax;
                if (uint32_t v[4]; ints) {
                    (void)(unpack_int(src.fmt, sb + uint64_t(sy) * src.pitch + uint64_t(sx) * sbpp, v) &&
                           pack_int(dst.fmt, v, row + uint64_t{dr.x + x} * dbpp));
                    continue;
                }
                texel(sx, sy, c);
            }
            pack_any(dst.fmt, c, row + uint64_t{dr.x + x} * dbpp);
        }
    }
    return true;
}

bool sw_pipe_blit_region(uint8_t* vram, uint64_t vram_size, const pipe::Surface& dst, const pipe::Surface& src,
                         const pipe::Blit& b) {
    const uint32_t dbpp = pipe::fmt_info(dst.fmt).bytes, sbpp = pipe::fmt_info(src.fmt).bytes;
    const bool color = b.mask & abi::kPipeBlitColor;
    const bool zs = b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil);
    if (dst.samples > 1) {
        for (uint32_t i = 0; i < dst.samples; ++i)
            if (!sw_pipe_blit_region(vram, vram_size, pipe::sample_plane(dst, i), pipe::sample_plane(src, src.samples > 1 ? i : 0), b))
                return false;
        return true;
    }
    // Resolve: the average of the samples, or sample 0 of depth, stencil and integers
    const uint32_t ns = zs || pipe::fmt_is_integer(src.fmt) ? 1 : src.samples;
    int32_t dw, dh, sw, sh;
    if (color == zs || !surface_extent(dst, vram_size, dbpp, dw, dh) || !surface_extent(src, vram_size, sbpp, sw, sh))
        return false;
    // Aspects convert between depth formats; depth alone filters linearly (mipmap reduction like Mesa's
    // util_gen_mipmap)
    const bool zconv = zs && (dst.fmt != src.fmt || b.filter == abi::PipeFilter::kLinear);
    if (zconv && (b.mask & abi::kPipeBlitStencil) &&
        (b.filter == abi::PipeFilter::kLinear || !pipe::fmt_has_stencil(dst.fmt) || !pipe::fmt_has_stencil(src.fmt)))
        return false;
    if (b.dst[0] == b.dst[2] || b.dst[1] == b.dst[3] || b.src[0] == b.src[2] || b.src[1] == b.src[3]) return true;
    int32_t x0, x1, y0, y1;
    if (!blit_span(b.dst[0], b.dst[2], b.clip.x, b.clip.w, dw, x0, x1) ||
        !blit_span(b.dst[1], b.dst[3], b.clip.y, b.clip.h, dh, y0, y1))
        return true;
    // the pixels written: within b.cut, sampled as for all of the clip
    int32_t wx0 = x0, wx1 = x1, wy0 = y0, wy1 = y1;
    if (b.cut.w) {
        wx0 = int64_t{b.cut.x} > x0 ? int32_t(b.cut.x) : x0, wy0 = int64_t{b.cut.y} > y0 ? int32_t(b.cut.y) : y0;
        wx1 = int64_t{b.cut.x} + b.cut.w < x1 ? int32_t(b.cut.x + b.cut.w) : x1, wy1 = int64_t{b.cut.y} + b.cut.h < y1 ? int32_t(b.cut.y + b.cut.h) : y1;
        if (wx0 >= wx1 || wy0 >= wy1) return true;
    }
    const BlitAxis ax(b.dst[0], b.dst[2], b.src[0], b.src[2]), ay(b.dst[1], b.dst[3], b.src[1], b.src[3]);
    uint8_t* const db = mem_at(vram, dst.mem.vram);
    const uint8_t* const sb = mem_at(static_cast<const uint8_t*>(vram), src.mem.vram);
    const bool scaled = int64_t{b.dst[2]} - b.dst[0] != int64_t{b.src[2]} - b.src[0] &&
                        int64_t{b.dst[2]} - b.dst[0] != int64_t{b.src[0]} - b.src[2];
    const bool scaled_y = int64_t{b.dst[3]} - b.dst[1] != int64_t{b.src[3]} - b.src[1] &&
                          int64_t{b.dst[3]} - b.dst[1] != int64_t{b.src[1]} - b.src[3];
    const bool zlin = color && b.filter == abi::PipeFilter::kLinear && b.src1 && b.zw > 0.0f;
    if (zlin && (b.src1->fmt != src.fmt || b.src1->pitch != src.pitch || b.src1->samples != 1 || src.samples != 1 ||
                 b.src1->width != src.width || b.src1->height != src.height))
        return false;
    if (int32_t w1, h1; zlin && (!surface_extent(*b.src1, vram_size, sbpp, w1, h1) || w1 != sw || h1 != sh)) return false;
    const bool linear = color && b.filter == abi::PipeFilter::kLinear && (scaled || scaled_y || zlin);
    const UnpackFn unpack = color ? unpack_fn(src.fmt) : nullptr;
    float probe[4] = {};
    uint8_t tmp[16];
    const bool raw = dst.fmt == src.fmt && !linear && ns == 1;
    if (color && !raw && (!unpack || !pack_any(dst.fmt, probe, tmp))) return false;
    // Fast path for 1:1 unscaled, non-X-mirrored same-format raw color blits (including vertical flips for FBO <-> screen
    // and glCopyTexSubImage2D), using JIT SIMD copy / memcpy and SMP for large disjoint blits.
    if (color && raw && !zlin && !scaled && !scaled_y && (b.dst[2] > b.dst[0]) == (b.src[2] > b.src[0])) {
        const int64_t sx_off = int64_t{b.src[0]} - int64_t{b.dst[0]};
        int64_t cx0 = wx0, cx1 = wx1;
        if (cx0 + sx_off < 0) cx0 = -sx_off;
        if (cx1 + sx_off > sw) cx1 = int64_t{sw} - sx_off;
        if (cx0 >= cx1) return true;
        const bool y_flip = (b.dst[3] > b.dst[1]) != (b.src[3] > b.src[1]);
        int64_t cy0 = wy0, cy1 = wy1, sy_start = 0, sy_min = 0;
        if (!y_flip) {
            const int64_t sy_off = int64_t{b.src[1]} - int64_t{b.dst[1]};
            if (cy0 + sy_off < 0) cy0 = -sy_off;
            if (cy1 + sy_off > sh) cy1 = int64_t{sh} - sy_off;
            if (cy0 >= cy1) return true;
            sy_start = sy_min = cy0 + sy_off;
        } else {
            const int64_t sy_sum = int64_t{b.src[1]} + int64_t{b.dst[1]} - 1;
            if (cy0 < sy_sum - (sh - 1)) cy0 = sy_sum - (sh - 1);
            if (cy1 > sy_sum + 1) cy1 = sy_sum + 1;
            if (cy0 >= cy1) return true;
            sy_start = sy_sum - cy0;
            sy_min = sy_sum - (cy1 - 1);
        }
        const uint32_t rw = static_cast<uint32_t>(cx1 - cx0), rh = static_cast<uint32_t>(cy1 - cy0);
        const size_t row_bytes = size_t{rw} * dbpp;
        const uint8_t* const smin = sb + uint64_t(sy_min) * src.pitch + uint64_t(cx0 + sx_off) * sbpp;
        uint8_t* const dbase = db + uint64_t(cy0) * dst.pitch + uint64_t(cx0) * dbpp;
        const uintptr_t d_lo = reinterpret_cast<uintptr_t>(dbase);
        const uintptr_t d_hi = d_lo + uintptr_t(rh - 1) * dst.pitch + row_bytes;
        const uintptr_t s_lo = reinterpret_cast<uintptr_t>(smin);
        const uintptr_t s_hi = s_lo + uintptr_t(rh - 1) * src.pitch + row_bytes;
        const bool disjoint = d_hi <= s_lo || s_hi <= d_lo;
        if (disjoint) {
            const sw2d::jit::CopyRowFn cfn = row_bytes >= 64 ? sw2d::jit::lookup_copy() : nullptr;
            const uint8_t* const sbase = sb + uint64_t(sy_start) * src.pitch + uint64_t(cx0 + sx_off) * sbpp;
            const int64_t s_step = y_flip ? -int64_t{src.pitch} : int64_t{src.pitch};
            const int nt = (uint64_t{row_bytes} * rh >= 262144 && rh >= 32) ? sw_pool::ncpus() : 1;
            auto copy_range = [&](uint32_t r0, uint32_t r1) {
                for (uint32_t r = r0; r < r1; ++r) {
                    uint8_t* dp = dbase + uint64_t{r} * dst.pitch;
                    const uint8_t* sp = sbase + int64_t{r} * s_step;
                    if (cfn) cfn(dp, sp, row_bytes);
                    else __builtin_memcpy(dp, sp, row_bytes);
                }
            };
            if (nt > 1) {
                sw_pool::parallel(nt, [&](int tid) {
                    copy_range((uint32_t(tid) * rh) / uint32_t(nt), (uint32_t(tid + 1) * rh) / uint32_t(nt));
                });
            } else {
                copy_range(0, rh);
            }
            return true;
        }
        if (!y_flip && dst.pitch == src.pitch) {
            const bool back = dbase > smin;
            for (uint32_t i = 0; i < rh; ++i) {
                const uint32_t r = back ? rh - 1 - i : i;
                __builtin_memmove(dbase + uint64_t{r} * dst.pitch, smin + uint64_t{r} * src.pitch, row_bytes);
            }
            return true;
        }
    }
    // Fast path for scaled / format-converting color blits via sw2d::composite (4-core SMP + rivr JIT).
    if (color && ns == 1 && !zlin && !pipe::fmt_is_integer(src.fmt) && !pipe::fmt_is_integer(dst.fmt)) {
        auto to_fmt2d = [](PipeFmt f) -> abi::Fmt2d {
            switch (f) {
            case PipeFmt::kB8G8R8A8Unorm: return abi::Fmt2d::kArgb8888;
            case PipeFmt::kR8G8B8A8Unorm: return abi::Fmt2d::kAbgr8888;
            case PipeFmt::kB5G6R5Unorm: return abi::Fmt2d::kRgb565;
            default: return abi::Fmt2d::kNative;
            }
        };
        const abi::Fmt2d df2 = to_fmt2d(dst.fmt), sf2 = to_fmt2d(src.fmt);
        const uintptr_t d0 = reinterpret_cast<uintptr_t>(db), d1 = d0 + uintptr_t(dh) * dst.pitch;
        const uintptr_t s0 = reinterpret_cast<uintptr_t>(sb), s1 = s0 + uintptr_t(sh) * src.pitch;
        const bool disjoint = d1 <= s0 || s1 <= d0;
        if (df2 != abi::Fmt2d::kNative && sf2 != abi::Fmt2d::kNative && disjoint && x1 > x0 && y1 > y0) {
            const double fx0 = ax.at(x0), fx1 = ax.at(x1 - 1);
            const double fy0 = ay.at(y0), fy1 = ay.at(y1 - 1);
            const bool sx_in = fx0 >= 0.0 && fx0 < sw && fx1 >= 0.0 && fx1 < sw;
            const bool sy_in = fy0 >= 0.0 && fy0 < sh && fy1 >= 0.0 && fy1 < sh;
            if (sx_in && sy_in) {
                sw2d::Surf sD{db, uint32_t(dw), uint32_t(dh), dst.pitch, df2};
                sw2d::Surf sS{const_cast<uint8_t*>(sb), uint32_t(sw), uint32_t(sh), src.pitch, sf2};
                sw2d::Paint p{};
                p.op = abi::CompOp::kSrc;
                p.has_src = true;
                if (linear) p.flags = abi::kCompLinear;
                sw2d::Quad q{};
                q.x = uint32_t(x0), q.y = uint32_t(y0), q.w = uint32_t(x1 - x0), q.h = uint32_t(y1 - y0);
                q.s[0] = {fx0, ax.scale, 0, sw};
                q.s[1] = {fy0, ay.scale, 0, sh};
                const sw2d::Box cut{uint32_t(wx0), uint32_t(wy0), uint32_t(wx1), uint32_t(wy1)};
                if (sw2d::composite(sD, p, sS, {}, &q, 1, b.cut.w ? &cut : nullptr)) return true;
            }
        }
    }
    const bool ints = color && pipe::fmt_is_integer(src.fmt) && pipe::fmt_is_integer(dst.fmt); // beyond float precision
    // Packed depth/stencil aspects: depth in the low 24 bits, stencil in the high 8
    uint32_t keep = 0;
    const bool f32s8 = zs && dst.fmt == PipeFmt::kZ32FloatS8X24Uint && !zconv;
    if (f32s8) {
    } else if (zs && dst.fmt == PipeFmt::kZ24UnormS8Uint && !zconv) {
        if (!(b.mask & abi::kPipeBlitDepth)) keep |= 0xffffffu;
        if (!(b.mask & abi::kPipeBlitStencil)) keep |= 0xff000000u;
    } else if (zs && !zconv && !(b.mask & abi::kPipeBlitDepth) && !(dst.fmt == PipeFmt::kS8Uint && (b.mask & abi::kPipeBlitStencil))) {
        return true;
    }
    const uint8_t* const sb1 = zlin ? mem_at(static_cast<const uint8_t*>(vram), b.src1->mem.vram) : nullptr;
    auto texel = [&](const uint8_t* base, int64_t x, int64_t y, float o[4]) {
        x = x < 0 ? 0 : (x >= sw ? sw - 1 : x), y = y < 0 ? 0 : (y >= sh ? sh - 1 : y);
        unpack(base + uint64_t(y) * src.pitch + uint64_t(x) * sbpp, o);
    };
    for (int32_t y = wy0; y < wy1; ++y) {
        const double fy = ay.at(y);
        const int64_t sy = floor_i64(fy);
        if (sy < 0 || sy >= sh) continue;
        uint8_t* row = db + uint64_t(y) * dst.pitch;
        for (int32_t x = wx0; x < wx1; ++x) {
            const double fx = ax.at(x);
            const int64_t sx = floor_i64(fx);
            if (sx < 0 || sx >= sw) continue;
            uint8_t* d = row + uint64_t(x) * dbpp;
            const uint8_t* s = sb + uint64_t(sy) * src.pitch + uint64_t(sx) * sbpp;
            if (zconv && b.filter == abi::PipeFilter::kLinear && (scaled || scaled_y)) {
                const double ux = fx - 0.5, uy = fy - 0.5;
                const int64_t lx = floor_i64(ux), ly = floor_i64(uy);
                const double fax = ux - static_cast<double>(lx), fay = uy - static_cast<double>(ly);
                auto z = [&](int64_t tx, int64_t ty) {
                    tx = tx < 0 ? 0 : (tx >= sw ? sw - 1 : tx), ty = ty < 0 ? 0 : (ty >= sh ? sh - 1 : ty);
                    return depth_load(src.fmt, sb + uint64_t(ty) * src.pitch + uint64_t(tx) * sbpp);
                };
                const double top = z(lx, ly) + (z(lx + 1, ly) - z(lx, ly)) * fax;
                const double bot = z(lx, ly + 1) + (z(lx + 1, ly + 1) - z(lx, ly + 1)) * fax;
                depth_store(dst.fmt, d, top + (bot - top) * fay);
            } else if (zconv) {
                if (b.mask & abi::kPipeBlitDepth) depth_store(dst.fmt, d, depth_load(src.fmt, s));
                if (b.mask & abi::kPipeBlitStencil) d[stencil_byte(dst.fmt)] = s[stencil_byte(src.fmt)];
            } else if (f32s8) {
                if (b.mask & abi::kPipeBlitDepth) __builtin_memcpy(d, s, 4);
                if (b.mask & abi::kPipeBlitStencil) __builtin_memcpy(d + 4, s + 4, 4);
            } else if (keep) {
                st32(d, (ld32(d) & keep) | (ld32(s) & ~keep));
            } else if (raw) {
                __builtin_memcpy(d, s, dbpp);
            } else if (uint32_t v[4]; ints) {
                (void)(unpack_int(src.fmt, s, v) && pack_int(dst.fmt, v, d));
            } else {
                float c[4];
                if (linear) {
                    const double ux = fx - 0.5, uy = fy - 0.5;
                    const int64_t lx = floor_i64(ux), ly = floor_i64(uy);
                    const float fax = static_cast<float>(ux - static_cast<double>(lx));
                    const float fay = static_cast<float>(uy - static_cast<double>(ly));
                    auto bilinear = [&](const uint8_t* base, float o[4]) {
                        float t00[4], t10[4], t01[4], t11[4];
                        texel(base, lx, ly, t00), texel(base, lx + 1, ly, t10);
                        texel(base, lx, ly + 1, t01), texel(base, lx + 1, ly + 1, t11);
                        for (int k = 0; k < 4; ++k) {
                            const float top = t00[k] + (t10[k] - t00[k]) * fax, bot = t01[k] + (t11[k] - t01[k]) * fax;
                            o[k] = top + (bot - top) * fay;
                        }
                    };
                    bilinear(sb, c);
                    if (zlin) {
                        float c1[4];
                        bilinear(sb1, c1);
                        for (int k = 0; k < 4; ++k) c[k] += (c1[k] - c[k]) * b.zw;
                    }
                } else {
                    unpack(s, c);
                    for (uint32_t i = 1; i < ns; ++i) {
                        float o[4];
                        unpack(s + i * src.sample_stride, o);
                        for (int k = 0; k < 4; ++k) c[k] += o[k];
                    }
                    for (int k = 0; k < 4 && ns > 1; ++k) c[k] /= static_cast<float>(ns);
                }
                pack_any(dst.fmt, c, d);
            }
        }
    }
    return true;
}

bool sw_pack_clear(abi::PipeFmt fmt, const pipe::Clear& clear, uint8_t out[16]) {
    ChanLayout cl;
    if (!chan_layout(fmt, cl)) return false;
    if (!pipe::fmt_is_integer(fmt)) return pack_any(fmt, clear.color, out);
    uint32_t c[4];
    clamp_int(fmt, clear.color_bits, c);
    return pack_int(fmt, c, out);
}

bool sw_pipe_clear(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Clear& clear) {
    if (const uint32_t n = pipe::target_samples(st); n > 1) {
        pipe::State* s = gpu::make<pipe::State>();
        bool ok = s != nullptr;
        if (ok) *s = st;
        for (uint32_t i = 0; i < n && ok; ++i) {
            for (uint32_t k = 0; k < st.ncolor; ++k) s->color[k] = pipe::sample_plane(st.color[k], i);
            s->zs = pipe::sample_plane(st.zs, i);
            s->stencil = pipe::sample_plane(st.stencil, i);
            ok = sw_pipe_clear(vram, vram_size, *s, clear);
        }
        gpu::destroy(s);
        return ok;
    }
    const bool nomask = clear.mask & abi::kPipeClearNoMasks;
    if (clear.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0; i < st.ncolor && i < pipe::kMaxTargets; ++i) {
            const pipe::Surface& s = st.color[i];
            ChanLayout cl;
            int32_t w, h;
            if (!s.valid() || !chan_layout(s.fmt, cl)) continue;
            const uint32_t bpp = pipe::fmt_info(s.fmt).bytes;
            if (!surface_extent(s, vram_size, bpp, w, h)) continue;
            uint8_t px[16], wm[16], all[16];
            chan_mask(cl, nomask ? 0xf : st.blend[i].color_mask & 0xf, wm);
            for (uint32_t k = 0; k < 16; ++k) all[k] = k < bpp ? 0xff : 0; // bits of no channel (X) are kept
            bool full = true, any = false;
            for (int k = 0; k < 16; ++k) full &= wm[k] == all[k], any |= wm[k] != 0;
            const bool ints = pipe::fmt_is_integer(s.fmt);
            uint32_t c[4];
            if (ints) clamp_int(s.fmt, clear.color_bits, c);
            if (!any || !(ints ? pack_int(s.fmt, c, px) : pack_any(s.fmt, clear.color, px))) continue;
            fill_rows(mem_at(vram, s.mem.vram), s.pitch, clear_rect(st, w, h), bpp, px, wm, full);
        }
    }
    auto clear_zs = [&](const pipe::Surface& z, bool cd, uint8_t smask) {
        int32_t w, h;
        const uint32_t zb = z.codec ? 4u : pipe::fmt_info(z.fmt).bytes;
        if ((!cd && !smask) || !(z.codec || select_ds(z.fmt)) || !surface_extent(z, vram_size, zb, w, h)) return;
        uint8_t px[8] = {}, wm[8] = {};
        // floating-point buffers take the value as it is (GL 4.6 section 17.4.3)
        const bool fd = !z.codec && (z.fmt == PipeFmt::kZ32Float || z.fmt == PipeFmt::kZ32FloatS8X24Uint);
        const float d = fd ? clear.depth : fm::clamp(clear.depth, 0.0f, 1.0f);
        if (z.codec) {
            // words in the driver's encoding: its depth bits and stencil field
            const pipe::DepthCodec& c = *z.codec;
            const uint32_t smax = c.s_bits ? (1u << c.s_bits) - 1u : 0u;
            const uint32_t m = (cd ? c.mask : 0u) | (uint32_t{smask} & smax) << c.s_shift;
            const uint32_t v = ((c.enc(d) & c.mask) | (uint32_t{clear.stencil} & smax) << c.s_shift) & m;
            const Rect32 r = clear_rect(st, w, h);
            uint8_t* base = mem_at(vram, z.mem.vram);
            for (int32_t y = r.y0; m && y < r.y1; ++y)
                for (int32_t x = r.x0; x < r.x1; ++x) {
                    uint8_t* p = base + uint64_t(y) * z.pitch + uint64_t(x) * 4u;
                    st32(p, (ld32(p) & ~m) | v);
                }
            return;
        }
        if (z.fmt == PipeFmt::kZ16Unorm) {
            st16(px, static_cast<uint16_t>(unorm(d, 65535)));
            wm[0] = wm[1] = cd ? 0xff : 0;
        } else if (z.fmt == PipeFmt::kZ32Float || z.fmt == PipeFmt::kZ32FloatS8X24Uint) {
            stf(px, d);
            wm[0] = wm[1] = wm[2] = wm[3] = cd ? 0xff : 0;
            if (zb == 8) px[4] = clear.stencil, wm[4] = smask, wm[5] = wm[6] = wm[7] = smask ? 0xff : 0;
        } else {
            st32(px, unorm24(d) | uint32_t{clear.stencil} << 24);
            wm[0] = wm[1] = wm[2] = cd ? 0xff : 0, wm[3] = smask;
        }
        bool full = true, any = false;
        for (uint32_t k = 0; k < zb; ++k) full &= wm[k] == 0xff, any |= wm[k] != 0;
        if (any) fill_rows(mem_at(vram, z.mem.vram), z.pitch, clear_rect(st, w, h), zb, px, wm, full);
    };
    const bool cd = (clear.mask & abi::kPipeClearDepth) && (nomask || st.ds.depth_write);
    const uint8_t smask = (clear.mask & abi::kPipeClearStencil) ? (nomask ? 0xff : st.ds.front.writemask) : 0;
    clear_zs(st.zs, cd, st.stencil.valid() ? 0 : smask);
    if (st.stencil.valid()) clear_zs(st.stencil, false, smask);
    return true;
}

} // namespace gpu::sw
