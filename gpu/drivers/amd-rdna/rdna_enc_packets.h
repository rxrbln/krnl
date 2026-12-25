// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// VCN 3 encode interface 1.20. Packet layout references: AMD ac_vcn_enc.h
// and Mesa radeonsi radeon_vcn_enc_{1_2,2_0,3_0}.c.
#pragma once
#include "video/avc_headers.h"

namespace fb::rdna::venc {

struct Layout {
    uint32_t bytes, input, pitch, uv, output, feedback, dpb, luma;
};
constexpr uint32_t aligned(uint32_t n) { return (n + 65535) & ~65535u; }
constexpr Layout layout(uint32_t width, uint32_t height, uint32_t capacity) {
    if (!abi::avc_input_bytes(width, height) || capacity < 4096 || capacity > abi::kAvcOutputBytes) return {};
    constexpr uint32_t input = 128 << 10; // firmware session at offset zero
    const uint32_t pitch = (width + 255) & ~255u, rows = (height + 15) & ~15u;
    const uint32_t y = pitch * rows, output = aligned(input + y + y / 2);
    const uint32_t feedback = aligned(output + capacity), dpb = feedback + 65536;
    const uint32_t luma = pitch * (rows < 256 ? 256 : rows);
    // Current and reference slots, each with luma and interleaved chroma.
    return {aligned(dpb + 3 * luma), input, pitch, input + y, output, feedback, dpb, luma};
}

inline unsigned output_bytes(const uint32_t* feedback) {
    return feedback && feedback[1] && feedback[6] > feedback[8] ? feedback[6] - feedback[8] : 0;
}

// Contiguous command buffers. The ring uploader aligns each task individually.
// Session packets are excluded from the firmware's task byte count.
bool build(uint32_t* dst, unsigned max_dw, unsigned& used_dw, uint64_t base, const Layout& mem,
           uint32_t width, uint32_t height, uint32_t qp, uint32_t capacity, unsigned* counts = nullptr);
} // namespace fb::rdna::venc
