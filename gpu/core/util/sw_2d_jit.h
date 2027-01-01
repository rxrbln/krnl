// ISA-agnostic native JIT span compiler for 2D software rendering using librivr
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/fmt2d.h"
#include <stddef.h>
#include <stdint.h>

namespace gpu::sw2d::jit {

// Bit flags baked into the compiled span kernel key.
enum Flags : uint16_t {
    kFlagHasSrc = 1 << 0,
    kFlagHasMask = 1 << 1,
    kFlagModColor = 1 << 2,
    kFlagStraightSrc = 1 << 3,
    kFlagSrcSampled = 1 << 4,
    kFlagSrcLinear = 1 << 5,
    kFlagMskSampled = 1 << 6,
    kFlagMskLinear = 1 << 7,
    kFlagTextBg = 1 << 8,
    kFlagSrcInBounds = 1 << 9,
    kFlagMskInBounds = 1 << 10,
};

struct SpanArgs {
    volatile uint8_t* dst;
    const volatile uint8_t* src0;
    const volatile uint8_t* src1;
    const volatile uint8_t* msk0;
    const volatile uint8_t* msk1;
    // 16.16 fixed-point horizontal stepping for scaled nearest/bilinear (no Tap buffer needed)
    int64_t s_u0, s_du;
    int32_t s_lo, s_hi;
    int64_t m_u0, m_du;
    int32_t m_lo, m_hi;
    uint32_t sy_f;
    uint32_t my_f;
    uint32_t color;    // premultiplied ARGB8888 (solid, modulation, or text fg)
    uint32_t bg_color; // premultiplied ARGB8888 (text bg when kFlagTextBg is set)
    uint32_t n;        // pixel count
    uint32_t src_x0;   // starting pixel index for 1bpp 1:1 source
    uint16_t color16[4], bg16[4]; // premultiplied RGBA for 10-bit destinations
    uint32_t msk_x0;   // starting pixel index for 1bpp 1:1 mask
};

using SpanFn = void (*)(const SpanArgs* args);

// Returns a cached (or freshly JIT-compiled) native span kernel for the given
// (op, dst_fmt, src_fmt, mask_fmt, flags) specialization.
SpanFn lookup_or_compile(abi::CompOp op, abi::Fmt2d dst_fmt, abi::Fmt2d src_fmt, abi::Fmt2d mask_fmt, uint16_t flags);

// Native JIT SIMD row fill (16-byte VStore when FT_VEC) and MemCopy row copy.
using FillRowFn = void (*)(volatile uint8_t* dst, uint32_t pixel, uint32_t count);
using CopyRowFn = void (*)(volatile uint8_t* dst, const volatile uint8_t* src, size_t nbytes);
FillRowFn lookup_fill(uint8_t bytes);
CopyRowFn lookup_copy();

// Separable bilinear helpers (L1 strip-tiled horizontal lerp + 1:1 SIMD vertical blend / Over).
struct HLerpArgs {
    uint32_t* dst;
    const volatile uint8_t* src;
    int64_t u0, du;
    int32_t lo, hi;
    uint32_t n;
};
struct VBlendArgs {
    volatile uint8_t* dst;
    const uint32_t* row0;
    const uint32_t* row1;
    uint32_t yf;
    uint32_t n;
};
using HLerpFn = void (*)(const HLerpArgs* args);
using VBlendFn = void (*)(const VBlendArgs* args);
HLerpFn lookup_hlerp(bool srcHasA, bool inBounds);
VBlendFn lookup_vblend(abi::CompOp op, bool dstHasA);

} // namespace gpu::sw2d::jit
