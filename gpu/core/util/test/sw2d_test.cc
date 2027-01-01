// Host test of software 2D composition: every operator and destination format, more spans than any fixed cache holds
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_2d.h"
#include <initializer_list>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
void* realloc(void* p, size_t n) { return ::realloc(p, n); }
} // namespace usr

using namespace gpu;
using abi::CompOp;
using abi::Fmt2d;

namespace {

constexpr uint32_t kW = 6, kH = 3;
int g_fail = 0, g_checks = 0;

void check(bool ok, const char* what, uint32_t op, Fmt2d d, Fmt2d s, bool mask) {
    ++g_checks;
    if (!ok && ++g_fail <= 20) printf("FAIL %s: op %u dst %u src %u mask %d\n", what, op, static_cast<uint32_t>(d), static_cast<uint32_t>(s), mask);
}

sw2d::Surf surf(uint8_t* p, Fmt2d f) {
    sw2d::Surf s;
    s.p = p, s.w = kW, s.h = kH, s.fmt = f, s.pitch = fmt2d(f).bpp == 1 ? (kW + 7) / 8 : kW * fmt2d(f).bytes();
    return s;
}

} // namespace

int main() {
    uint8_t dst[kW * kH * 4], src[kW * kH * 4], msk[kW * kH];
    for (uint32_t i = 0; i < sizeof(src); ++i) src[i] = static_cast<uint8_t>(i * 37 + 11);
    for (uint32_t i = 0; i < sizeof(msk); ++i) msk[i] = static_cast<uint8_t>(i * 53 + 7);
    sw2d::Quad q;
    q.w = kW, q.h = kH;
    for (sw2d::Axis* a : {q.s, q.m}) a[0].u0 = a[1].u0 = 0.5, a[0].hi = kW, a[1].hi = kH;
    // Transparent Over must preserve even the low two bits of a 10-bit channel.
    for (const Fmt2d fmt : {Fmt2d::kXrgb2101010, Fmt2d::kArgb2101010}) {
        uint8_t original[sizeof(dst)];
        memset(original, 1, sizeof(original));
        memcpy(dst, original, sizeof(dst));
        sw2d::Paint p;
        p.op = CompOp::kOver;
        p.color = 0;
        const bool ok = sw2d::composite(surf(dst, fmt), p, {}, {}, &q, 1);
        check(ok && !memcmp(dst, original, sizeof(dst)), "10-bit Over", static_cast<uint32_t>(p.op), fmt, Fmt2d::kNative, false);
    }
    // Drawing an opaque cell alone can skip destination reads. A translucent
    // neighbour forces the whole batch through Over. Both must agree.
    for (const Fmt2d mask : {Fmt2d::kA1, Fmt2d::kA8}) {
        uint8_t together[sizeof(dst)];
        const sw2d::Glyph cells[] = {
            {0, 0, 3, kH, 0, 0, 0x804080ff, 0xff204080},
            {3, 0, 3, kH, 3, 0, 0xffffffff, 0x60204080},
        };
        constexpr auto fmt = Fmt2d::kArgb8888;
        memcpy(together, src, sizeof(src));
        memcpy(dst, src, sizeof(src));
        const auto atlas = surf(msk, mask);
        sw2d::text(surf(together, fmt), atlas, true, cells, 2);
        for (const auto& cell : cells) sw2d::text(surf(dst, fmt), atlas, true, &cell, 1);
        check(!memcmp(together, dst, sizeof(dst)), "batched text", 0, fmt, mask, true);
        memset(dst, 0, sizeof(dst));
        sw2d::text(surf(dst, fmt), atlas, true, cells, 2);
        const size_t half = cells[0].w * fmt2d(fmt).bytes();
        check(!memcmp(together, dst, half), "opaque cell replaces destination", 0, fmt, mask, true);
        check(memcmp(together + half, dst + half, half) != 0, "translucent cell blends", 0, fmt, mask, true);
    }
    for (uint32_t op = 0; op < static_cast<uint32_t>(CompOp::kCount); ++op)
        for (uint32_t df = 1; df < static_cast<uint32_t>(Fmt2d::kCount); ++df) {
            const Fmt2d d = static_cast<Fmt2d>(df);
            if (fmt2d(d).bpp < 8) continue;
            for (const Fmt2d s : {Fmt2d::kArgb8888, Fmt2d::kRgb565, Fmt2d::kA8})
                for (const bool mask : {false, true}) {
                    memset(dst, 0x5a, sizeof(dst));
                    sw2d::Paint p;
                    p.op = static_cast<CompOp>(op), p.has_src = true, p.has_mask = mask;
                    const bool ok = sw2d::composite(surf(dst, d), p, surf(src, s), surf(msk, Fmt2d::kA8), &q, 1);
                    check(ok, "composite", op, d, s, mask);
                    if (!ok || op != static_cast<uint32_t>(CompOp::kSrc) || mask || s != Fmt2d::kArgb8888 || d != Fmt2d::kArgb8888) continue;
                    check(!memcmp(dst, src, sizeof(dst)), "a plain copy", op, d, s, mask);
                }
        }
    printf("sw2d_test: %d checks, %d failed\n", g_checks, g_fail);
    return g_fail != 0;
}
