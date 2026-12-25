// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "nv12.h"

namespace gpu::video::nv12 {
bool setup(Params& p, uint32_t width, uint32_t height, uint32_t pitch,
           uint32_t sw, uint32_t sh, uint32_t stride, uint32_t uv, uint32_t matrix, bool full,
           Format format) {
    if (!width || !height || width > 16384 || height > 16384 || pitch < width * 4 || (pitch & 3) ||
        !sw || !sh || sw > max_width || sh > max_height || (stride & 3) || sw > stride) return false;
    if ((format == Format::YUYV || format == Format::P010) && sw * 2 > stride) return false;
    if ((format == Format::NV12 || format == Format::P010) && ((sw | sh) & 1)) return false;
    if (format == Format::YUYV && (sw & 1)) return false;
    if (format != Format::Y8 && format != Format::YUYV &&
        (uv < uint64_t{sh} * stride || (uv & 3))) return false;
    if (format == Format::YUV440 && (uv % (2ull * stride))) return false;
    p.width = width;
    p.pitch = pitch;
    p.stride = stride;
    p.uv = uv;
    p.w = width;
    p.h = height;
    if (width * sh > height * sw) p.w = height * sw / sh;
    else p.h = width * sh / sw;
    if (!p.w || !p.h) return false;
    p.left = (width - p.w) / 2;
    p.top = (height - p.h) / 2;
    // Q12.20 nearest-neighbour sampling at destination pixel centres.
    p.dx = (sw << 20) / p.w;
    p.dy = (sh << 20) / p.h;
    // Q10 Y'CbCr to R'G'B'. Cb and Cr are centred at 128 in either range.
    p.gain = full ? 1024 : 1192;
    p.bias = full ? 0 : 16;
    if (matrix == 2) matrix = sh >= 720 ? 1 : 6;
    if (matrix == 1) { // BT.709
        p.rv = full ? 1613 : 1836;
        p.gu = full ? -192 : -218;
        p.gv = full ? -479 : -546;
        p.bu = full ? 1900 : 2163;
    } else if (matrix == 5 || matrix == 6) { // BT.601
        p.rv = full ? 1436 : 1634;
        p.gu = full ? -352 : -401;
        p.gv = full ? -731 : -832;
        p.bu = full ? 1815 : 2066;
    } else if (matrix == 9) { // BT.2020 non-constant luminance
        p.rv = full ? 1510 : 1719;
        p.gu = full ? -169 : -192;
        p.gv = full ? -585 : -666;
        p.bu = full ? 1927 : 2193;
    } else return false;
    return true;
}

shader::Src Builder::imm(uint32_t value) {
    return shader::msrc(m.imm_u(value, 0, 0, 0), shader::swz_rep(0));
}

// Each IR temp reserves four VGPRs. Pack scalar results across its
// components, keeping buffer loads in dedicated .x destinations.
shader::Src Builder::op(shader::Op code, shader::Src a, shader::Src b) {
    const unsigned c = component++ % 4;
    if (!c) reg = m.temp();
    m.emit(code, shader::rdst(reg, 1u << c), a, b);
    return shader::rsrc(reg, shader::swz_rep(c));
}

bool Builder::build(Format format, Address address) {
    const bool p010 = format == Format::P010;
    using namespace shader;
    m.stage = Stage::kCompute;
    m.local_size[0] = threads;
    m.cbuf(0, 4);
    m.sbuf(0, true);
    m.sbuf(1, false);
    const auto id = m.input(Sem::kGlobalId);
    const Src x = isrc(id, swz_rep(0)), y = isrc(id, swz_rep(1));
    auto param = [](unsigned i) { return csrc(0, i / 4, swz_rep(i % 4)); };
    auto add = [&](Src a, Src b) { return op(Op::kIAdd, a, b); };
    auto mul = [&](Src a, Src b) { return op(Op::kIMul, a, b); };
    auto shr = [&](Src a, unsigned shift) { return op(Op::kUShr, a, imm(shift)); };
    auto shl = [&](Src a, unsigned shift) { return op(Op::kShl, a, imm(shift)); };
    auto sample = [&](Src pos, Src step) { return shr(add(mul(pos, step), shr(step, 1)), 20); };
    auto load = [&](Src address) {
        const auto t = m.temp();
        m.emit(Op::kLdG, rdst(t, 1), op(Op::kAnd, address, imm(~3u))).unit = 1;
        return op(Op::kUShr, rsrc(t, swz_rep(0)), shl(op(Op::kAnd, address, imm(3)), 3));
    };
    auto sample_value = [&](Src a) {
        return p010 ? op(Op::kAnd, shr(a, 6), imm(1023)) : op(Op::kAnd, a, imm(255));
    };
    auto channel = [&](Src a) {
        return op(Op::kIMin, op(Op::kIMax, op(Op::kIShr, a, imm(p010 ? 12 : 10)), imm(0)), imm(255));
    };

    m.emit(Op::kIf, {}, op(Op::kULt, x, param(0)));
    const auto pixel = m.temp();
    m.emit(Op::kMov, rdst(pixel, 1), imm(0xff000000));
    const Src col = op(Op::kISub, x, param(4)), row = op(Op::kISub, y, param(5));
    m.emit(Op::kIf, {}, op(Op::kAnd, op(Op::kULt, col, param(6)), op(Op::kULt, row, param(7))));
    const Src sx = sample(col, param(8)), sy = sample(row, param(9));
    // Specialize the sampling pattern at shader creation. No per-pixel
    // format tests or intermediate conversion surfaces are needed.
    auto at = [&](Src x, Src y) { return address(*this, x, y, param(2)); };
    Src luma{}, cb{}, cr{};
    if (format == Format::YUYV) {
        // One aligned word carries Y0 Cb Y1 Cr.
        const Src pair = load(at(shl(shr(sx, 1), 2), sy));
        const Src shift = shl(op(Op::kAnd, sx, imm(1)), 4);
        luma = sample_value(op(Op::kUShr, pair, shift));
        cb = sample_value(shr(pair, 8));
        cr = shr(pair, 24);
    } else {
        const Src offset = p010 ? shl(sx, 1) : sx;
        luma = sample_value(load(at(offset, sy)));
        if (format == Format::YUV444 || format == Format::YUV440) {
            // Each plane has the same byte stride. Chroma in 4:4:0 has
            // full horizontal resolution and one row per two luma rows.
            const bool half = format == Format::YUV440;
            const Src addr = add(param(3), at(sx, half ? shr(sy, 1) : sy));
            cb = sample_value(load(addr));
            cr = sample_value(load(add(addr, half ? shr(param(3), 1) : param(3))));
        } else if (format != Format::Y8) {
            const Src pair = op(Op::kAnd, offset, imm(p010 ? ~3u : ~1u));
            const Src uv = load(add(param(3), at(pair, shr(sy, 1))));
            cb = sample_value(uv);
            cr = sample_value(shr(uv, p010 ? 16 : 8));
        }
    }
    // Keep all ten bits through the matrix multiply. Round once at XRGB output.
    const Src bias = p010 ? shl(param(11), 2) : param(11);
    const Src base = add(mul(op(Op::kISub, luma, bias), param(10)), imm(p010 ? 2048 : 512));
    Src r{}, g{}, b{};
    if (format == Format::Y8) {
        r = g = b = channel(base);
    } else {
        const Src center = imm(p010 ? 512 : 128);
        const Src u = op(Op::kISub, cb, center);
        const Src v = op(Op::kISub, cr, center);
        r = channel(add(base, mul(v, param(12))));
        g = channel(add(base, add(mul(u, param(13)), mul(v, param(14)))));
        b = channel(add(base, mul(u, param(15))));
    }
    m.emit(Op::kOr, rdst(pixel, 1), rsrc(pixel), op(Op::kOr, shl(r, 16), op(Op::kOr, shl(g, 8), b)));
    m.emit(Op::kEndIf);
    Dst store{};
    store.mask = 1;
    m.emit(Op::kStG, store, add(mul(y, param(1)), shl(x, 2)), rsrc(pixel));
    m.emit(Op::kEndIf);
    return !m.failed();
}

bool build(shader::Module& m, Format format) {
    using namespace shader;
    return Builder{m}.build(format, [](Builder& builder, Src x, Src y, Src stride) {
        return builder.op(Op::kIAdd, builder.op(Op::kIMul, y, stride), x);
    });
}
} // namespace gpu::video::nv12
