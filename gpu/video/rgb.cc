// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "rgb.h"

namespace gpu::video::rgb {
bool setup(Params& p, FrameInfo& h, Format format, uint32_t width, uint32_t height,
           uint32_t src_pitch, uint32_t matrix, bool full) {
    if (format > Format::YUV440 || !width || !height || width > max_width || height > max_height ||
        src_pitch < width * 4 || (src_pitch & 3) || uint64_t{src_pitch} * height > UINT32_MAX ||
        (height % rows(format)) || ((width & 1) && (format == Format::YUYV ||
        format == Format::NV12 || format == Format::P010))) return false;
    if (matrix == 2) matrix = height >= 720 ? 1 : 6;
    int r, b;
    if (matrix == 1) r = 2126, b = 722;
    else if (matrix == 5 || matrix == 6) r = 2990, b = 1140;
    else if (matrix == 9) r = 2627, b = 593;
    else return false;

    h = {};
    h.width = h.visible_width = width;
    h.height = h.visible_height = height;
    h.ten_bit = format == Format::P010;
    h.format = h.ten_bit ? Format::NV12 : format;
    h.matrix = matrix;
    h.full_range = full;
    p.width = width;
    p.src_pitch = src_pitch;
    p.pitch = (h.row_bytes() + 3) & ~3u;
    p.uv = p.pitch * height;

    // Q14 coefficients for 8-bit RGB input. Preserve neutral grays by
    // making each chroma row sum to zero, even after quantization.
    const int scale = h.ten_bit ? 4 : 1;
    p.peak = h.ten_bit ? 1023 : 255;
    p.black = full ? 0 : 16 * scale;
    p.center = 128 * scale;
    auto coeff = [](int range, int num, int den) {
        return int(((int64_t{range} << 14) * num + 255 * den / 2) / (255 * den));
    };
    const int y = full ? p.peak : 219 * scale, c = full ? p.peak : 224 * scale;
    p.yr = coeff(y, r, 10000);
    p.yb = coeff(y, b, 10000);
    p.yg = coeff(y, 1, 1) - p.yr - p.yb;
    p.ub = p.vr = coeff(c, 1, 2);
    p.ur = -coeff(c, r, 2 * (10000 - b));
    p.vb = -coeff(c, b, 2 * (10000 - r));
    p.ug = -p.ub - p.ur;
    p.vg = -p.vr - p.vb;
    return true;
}

bool build(shader::Module& m, Format f) {
    using namespace shader;
    if (f > Format::YUV440) return false;
    const bool wide = f == Format::P010, packed = f == Format::YUYV;
    const bool planar = f == Format::YUV444 || f == Format::YUV440;
    const unsigned w = columns(f), h = rows(f), step = planar || f == Format::Y8 ? 1 : 2;
    m.stage = Stage::kCompute;
    m.local_size[0] = threads;
    m.cbuf(0, 4);
    m.sbuf(0, true);
    m.sbuf(1, false);
    const auto id = m.input(Sem::kGlobalId);
    auto param = [](unsigned i) { return csrc(0, i / 4, swz_rep(i % 4)); };
    auto imm = [&](uint32_t i) { return msrc(m.imm_u(i, 0, 0, 0), swz_rep(0)); };
    // Reuse scratch components after each pixel and chroma group.
    unsigned used = 0, allocated = 0, pool[32]{};
    auto op = [&](Op code, Src a, Src b) {
        unsigned i = used++;
        if (i / 4 == allocated) pool[allocated++] = m.temp();
        auto t = pool[i / 4];
        m.emit(code, rdst(t, 1u << (i % 4)), a, b);
        return rsrc(t, swz_rep(i % 4));
    };
    auto add = [&](Src a, Src b) { return op(Op::kIAdd, a, b); };
    auto mul = [&](Src a, Src b) { return op(Op::kIMul, a, b); };
    auto shl = [&](Src a, unsigned n) { return op(Op::kShl, a, imm(n)); };
    auto channel = [&](Src r, Src g, Src b, unsigned base, unsigned shift) {
        auto dot = add(add(mul(r, param(base)), mul(g, param(base+1))), mul(b, param(base+2)));
        auto v = op(Op::kIShr, add(dot, imm(1u << (shift-1))), imm(shift));
        v = add(v, param(base == 4 ? 7 : 11));
        if (base != 4) v = op(Op::kIMin, v, param(15));
        return wide ? shl(v, 6) : v;
    };
    const Src x = isrc(id, swz_rep(0)), y = isrc(id, swz_rep(1));
    const Src left = mul(x, imm(w)), top = mul(y, imm(h));
    m.emit(Op::kIf, {}, op(Op::kULt, left, param(0)));
    const Src src = mul(top, param(1)), dst = add(mul(top, param(2)), shl(x, 2));
    const Src last = op(Op::kISub, param(0), imm(1));
    const unsigned words = m.temp(), sums = m.temp(), pixel = m.temp();
    auto get = [](unsigned t, unsigned c) { return rsrc(t, swz_rep(c)); };
    auto pack = [&](unsigned word, Src v, unsigned shift) {
        if (shift) v = op(Op::kOr, get(words, word), shl(v, shift));
        m.emit(Op::kMov, rdst(words, 1u << word), v);
    };
    const unsigned mark = used;
    for (unsigned i = 0; i < w; i += step) {
        for (unsigned j = 0; j < h; ++j) {
            for (unsigned k = 0; k < step; ++k) {
                used = mark;
                auto col = op(Op::kIMin, add(left, imm(i+k)), last);
                auto addr = add(j ? add(src, param(1)) : src, shl(col, 2));
                m.emit(Op::kLdG, rdst(pixel, 1), addr).unit = 1;
                Src rgb[3];
                for (unsigned c = 0; c < 3; ++c) {
                    auto v = op(Op::kUShr, get(pixel, 0), imm(16-8*c));
                    rgb[c] = op(Op::kAnd, v, imm(255));
                    if (f != Format::Y8) {
                        auto sum = j || k ? add(get(sums, c), rgb[c]) : rgb[c];
                        m.emit(Op::kMov, rdst(sums, 1u << c), sum);
                    }
                }
                pack(j, channel(rgb[0], rgb[1], rgb[2], 4, 14), (i+k)*(32/w));
            }
        }
        if (f == Format::Y8) continue;
        // Box filter before rounding. A 2x2 group has two extra bits.
        used = mark;
        for (unsigned c = 0; c < 2; ++c) {
            auto v = channel(get(sums, 0), get(sums, 1), get(sums, 2), 8+4*c, 14+(step-1)+(h-1));
            if (packed) pack(0, v, 8+16*c);
            else if (planar) pack(2+c, v, 8*i);
            else pack(2, v, (i+c)*(wide ? 16 : 8));
        }
    }
    used = mark;
    auto store = [&](Src address, unsigned word) {
        Dst d{};
        d.mask = 1;
        m.emit(Op::kStG, d, address, get(words, word));
    };
    store(dst, 0);
    if (h == 2) store(add(dst, param(2)), 1);
    if (!packed && f != Format::Y8) {
        auto uv = add(param(3), add(mul(y, param(2)), shl(x, 2)));
        store(uv, 2);
        if (planar) store(add(uv, h == 2 ? op(Op::kUShr, param(3), imm(1)) : param(3)), 3);
    }
    m.emit(Op::kEndIf);
    return !m.failed();
}
} // namespace gpu::video::rgb
