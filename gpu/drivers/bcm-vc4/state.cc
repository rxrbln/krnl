// VideoCore IV draw state: the packets of the binning list and the stencil setup of the fragment shader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/state.h"

// Packet usage after Mesa src/gallium/drivers/vc4/vc4_state.c and vc4_emit.c
namespace fb::vc4 {

namespace P = gpu::pipe;

namespace {

// zero, keep, replace, incsat, decsat, invert, inc, dec
uint32_t stencil_op(abi::PipeStencilOp o) {
    return o == abi::PipeStencilOp::kKeep ? 1u : o == abi::PipeStencilOp::kZero ? 0u : static_cast<uint32_t>(o);
}

// The masks a setup word has a code for
bool mask_code(uint8_t mask, uint32_t& code) {
    switch (mask) {
    case 0x01: return code = 0, true;
    case 0x03: return code = 1, true;
    case 0x0f: return code = 2, true;
    case 0xff: return code = 3, true;
    default: return code = 0, false;
    }
}

uint32_t face_word(const P::Stencil& s, uint32_t code) {
    return code << 28 | stencil_op(s.zfail) << 25 | stencil_op(s.zpass) << 22 | stencil_op(s.fail) << 19 | static_cast<uint32_t>(s.func) << 16 |
           uint32_t{s.ref} << 8 | s.mask;
}

} // namespace

bool same_face(const P::Stencil& a, const P::Stencil& b) {
    return a.func == b.func && a.fail == b.fail && a.zfail == b.zfail && a.zpass == b.zpass && a.ref == b.ref && a.mask == b.mask &&
           a.writemask == b.writemask;
}

float viewport_z(const P::State& st, float& offset) {
    const float n = st.vp.znear, f = st.vp.zfar;
    if (st.rs.flags & abi::kPipeRsClipHalfZ) return offset = n, f - n;
    return offset = (n + f) * 0.5f, (f - n) * 0.5f;
}

Window clip_of(const P::State& st, uint32_t w, uint32_t h) {
    auto edge = [](float v, uint32_t hi) { return v <= 0.0f ? 0u : v >= static_cast<float>(hi) ? hi : static_cast<uint32_t>(v); };
    auto up = [&](float v, uint32_t hi) {
        const uint32_t e = edge(v, hi);
        return static_cast<float>(e) < v && e < hi ? e + 1 : e;
    };
    const P::Viewport& v = st.vp;
    Window c{edge(v.w < 0 ? v.x + v.w : v.x, w), edge(v.h < 0 ? v.y + v.h : v.y, h), up(v.w < 0 ? v.x : v.x + v.w, w), up(v.h < 0 ? v.y : v.y + v.h, h)};
    if (st.scissor_en) {
        const P::Rect& r = st.scissor;
        c.x0 = r.x > c.x0 ? r.x : c.x0, c.y0 = r.y > c.y0 ? r.y : c.y0;
        if (uint64_t{r.x} + r.w < c.x1) c.x1 = r.x + r.w;
        if (uint64_t{r.y} + r.h < c.y1) c.y1 = r.y + r.h;
    }
    return c;
}

StencilWords stencil_words(const P::DepthStencil& ds) {
    StencilWords w;
    if (!ds.stencil) return w;
    uint32_t front = 0, back = 0;
    const bool fits = mask_code(ds.front.writemask, front);
    w.masks = !mask_code(ds.back.writemask, back) || !fits;
    w.word[2] = ds.front.writemask | uint32_t{ds.back.writemask} << 8;
    if (same_face(ds.front, ds.back)) {
        w.faces = 1, w.word[0] = 3u << 30 | face_word(ds.front, front);
    } else {
        w.faces = 2, w.word[0] = 1u << 30 | face_word(ds.front, front), w.word[1] = 2u << 30 | face_word(ds.back, back);
    }
    return w;
}

void state_packets(cl::List& l, const P::State& st, const Window& clip, bool zs, bool polygons, bool fs_z, uint32_t flat) {
    using abi::PipeCompare;
    const P::Raster& rs = st.rs;
    cl::clip_window(l, clip.x0, clip.y0, clip.x1 - clip.x0, clip.y1 - clip.y0);

    cl::ConfigBits c;
    c.front = !polygons || !(rs.cull == abi::PipeCull::kFront || rs.cull == abi::PipeCull::kFrontAndBack);
    c.back = !polygons || !(rs.cull == abi::PipeCull::kBack || rs.cull == abi::PipeCull::kFrontAndBack);
    c.clockwise = rs.flags & abi::kPipeRsFrontCcw; // the hardware counts rows from the bottom
    c.depth_offset = polygons && (rs.flags & abi::kPipeRsOffsetFill);
    const bool depth = zs && st.ds.depth_test;
    c.depth_func = static_cast<uint32_t>(depth ? st.ds.depth_func : PipeCompare::kAlways);
    c.z_update = depth && st.ds.depth_write;
    // Early Z tests in one direction for the whole frame, less or equal: its buffer is kept up to date for later draws
    c.early_z_update = true;
    const bool less = depth && (st.ds.depth_func == PipeCompare::kLess || st.ds.depth_func == PipeCompare::kLessEqual);
    const bool zfail_keeps = !st.ds.stencil || (st.ds.front.zfail == abi::PipeStencilOp::kKeep && st.ds.back.zfail == abi::PipeStencilOp::kKeep);
    c.early_z = less && zfail_keeps && !fs_z;
    cl::config_bits(l, c);

    if (c.depth_offset) cl::depth_offset(l, rs.offset_factor, rs.offset_units * 2.0f); // twice the units, as Mesa has it
    // HW-2726: the binner takes no points below 1/8 (reference guide page 114)
    cl::point_size(l, rs.point_size > 0.125f ? rs.point_size : 0.125f);
    const float width = static_cast<float>(static_cast<int32_t>(rs.line_width + 0.5f));
    cl::line_width(l, width > 1.0f ? width : 1.0f);

    const float hw = st.vp.w * 0.5f, hh = st.vp.h * 0.5f;
    cl::clipper_xy(l, hw, hh);
    // of clip coordinates between -w and w (VsKey::clip_half_z)
    cl::clipper_z(l, (st.vp.zfar - st.vp.znear) * 0.5f, (st.vp.znear + st.vp.zfar) * 0.5f);
    cl::viewport_offset(l, st.vp.x + hw, st.vp.y + hh);
    cl::flat_shade_flags(l, flat);
}

} // namespace fb::vc4
