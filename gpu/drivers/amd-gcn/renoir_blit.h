// Renoir colour blits, included inside renoir_draw.cc's private namespace.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

// Resolve a single mip as its own image. A pipe layout already
// points at the level. A native mip chain uses the level zero pitch.
bool blit_level(FbDev* b, const P::Surface& s, const P::Rect& r, P::Texture& t, bool display = false) {
    // Only the internally selected back buffer is outside the BO heap.
    if (display) {
        const auto& d = *reinterpret_cast<Device*>(b);
        if (!d.resolve_base || s.tiling || s.mem.size != b->fb_bytes ||
            s.mem.vram != d.resolve_base + d.resolve_next * b->fb_bytes - d.dcn.fb_off) return false;
    }
    if ((!display && !client(*b, s.mem)) || !valid_color(s) || s.driver_zs || s.samples != 1 || s.layers != 1 ||
        !s.width || !s.height || s.width > 16384 || s.height > 16384 ||
        r.x >= s.width || r.y >= s.height || r.w > s.width - r.x || r.h > s.height - r.y ||
        (s.fmt != P::PipeFmt::kB8G8R8A8Unorm && s.fmt != P::PipeFmt::kR8G8B8A8Unorm)) return false;
    t.fmt = s.fmt;
    t.width = s.width;
    t.height = s.height;
    t.mem = s.mem;
    t.pitch = s.pitch;
    if (!s.pitch) {
        if (s.layer || !b->cpu_tex_view) return false;
        P::Texture chain;
        chain.mem = s.mem;
        chain.fmt = s.fmt;
        chain.width = s.tex_width;
        chain.height = s.tex_height;
        chain.depth = s.depth;
        chain.target = s.target;
        chain.levels = s.levels;
        chain.use = s.use;
        chain.driver_layout = true;
        P::TexelView v;
        if (!b->cpu_tex_view(b, chain, s.level, v) || v.width != s.width || v.height != s.height ||
            v.off < s.mem.vram || v.off > s.mem.vram + s.mem.size ||
            v.slice > s.mem.vram + s.mem.size - v.off) return false;
        t.mem = {v.off, v.slice};
        t.pitch = v.pitch;
    }
    if ((t.pitch & 255) || t.pitch < s.width * 4 || t.pitch > 65536) return false;
    const uint64_t span = uint64_t{t.pitch} * (s.height - 1) + s.width * 4;
    if (span > t.mem.size) return false;
    t.mem.size = span;
    return true;
}

bool blit_impl(FbDev* b, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
          abi::PipeFilter filter, bool mirror_x, bool mirror_y, bool display) {
    if (b->hw_lost) return false;
    if (!dr.w || !dr.h || !sr.w || !sr.h) return true;
    auto& d = *reinterpret_cast<Device*>(b);
    P::Texture to;
    P::TexBinding from;
    if (!blit_level(b, dst, dr, to, display) || !blit_level(b, src, sr, from.tex))
        return pipe_decline(*b, "Renoir blit layout");
    const auto& a = to.mem;
    const auto& m = from.tex.mem;
    // blit_level narrows the texture span. Include the full original
    // allocation here so tiled padding and DCC metadata cannot alias.
    const uint64_t dst_size = dst.tiling ? dst.mem.size : a.size;
    const uint64_t src_size = src.tiling ? src.mem.size : m.size;
    if (a.vram < m.vram + src_size && m.vram < a.vram + dst_size)
        return pipe_decline(*b, "Renoir overlapping blit");
    from.samp.min = from.samp.mag = filter;
    from.samp.mip = abi::PipeMipFilter::kNone;
    from.samp.wrap[0] = from.samp.wrap[1] = abi::PipeWrap::kClampToEdge;
    // T# and S# directly in s[0:11], followed by scale and translation.
    uint32_t user[16]{};
    if (((d.boot_scanout + a.vram) & 255) || !renoir_texture(from, d.boot_scanout + m.vram, user))
        return pipe_decline(*b, "Renoir blit descriptor");
    for (unsigned i = 0; i < 12; ++i) user[i] = abi::le32_to_cpu(user[i]);
    // The generic descriptor uses a linear base level. The validated
    // single-level SW_64KB_S image uses the same EPITCH in pixels.
    user[3] |= src.tiling << 20;
    renoir_dcc::texture(user, renoir_dcc::address(d.boot_scanout + m.vram, src.width, src.height,
                                                  src.pitch, src.tiling, src.mem.size));
    const float sx = (mirror_x ? -float(sr.w) : float(sr.w)) / float(dr.w);
    const float sy = (mirror_y ? -float(sr.h) : float(sr.h)) / float(dr.h);
    user[12] = f32_bits(sx / src.width);
    user[13] = f32_bits(sy / src.height);
    user[14] = f32_bits((float(sr.x + (mirror_x ? sr.w : 0)) - float(dr.x) * sx) / src.width);
    user[15] = f32_bits((float(sr.y + (mirror_y ? sr.h : 0)) - float(dr.y) * sy) / src.height);

    // A scissored oversized triangle. VertexID selects one of three
    // pre-divided positions. Pixel coordinates below include the half pixel.
    GcnShaderProg vs, ps;
    vs.gen = ps.gen = GcnGen::kGfx9;
    vs.v_mov_imm32(4, f32_bits(float(dr.x + 2 * dr.w)));
    vs.v_mov_imm32(5, f32_bits(float(dr.x)));
    vs.v_cmp_u32(2, 129, 0);
    vs.v_cndmask_b32(1, 261, 4);
    vs.v_mov_imm32(4, f32_bits(float(dr.y + 2 * dr.h)));
    vs.v_mov_imm32(5, f32_bits(float(dr.y)));
    vs.v_cmp_u32(2, 130, 0);
    vs.v_cndmask_b32(2, 261, 4);
    vs.v_mov_b32(3, 128);
    vs.v_mov_b32(4, 242);
    vs.exp_out(12, 1, 2, 3, 4, true, false);
    vs.exp_out(32, 4, 4, 4, 4, false, false);
    vs.s_endpgm();

    // v[0:1] perspective centre barycentrics, v[2:3] position x,y.
    ps.v_mul_f32(2, 12, 2);
    ps.v_mul_f32(3, 13, 3);
    ps.v_add_f32(2, 14, 2);
    ps.v_add_f32(3, 15, 3);
    ps.mimg_sample_op(39, 4, 2, 0, 8); // IMAGE_SAMPLE_LZ
    ps.s_waitcnt(0, 7, 15);
    ps.exp_mrt0_fp16(4, 5, 6, 7);
    ps.s_endpgm();
    if (vs.overflow || ps.overflow) return pipe_decline(*b, "Renoir blit memory");
    // ColorView can request a staging copy while draws still own the
    // shader arena. Retire the batch before reading its DCC or reusing it.
    if (!batch.drain(d)) return false;
    upload(d, d.render, vs.code.data(), vs.count);
    upload(d, d.render + 256, ps.code.data(), ps.count);
    cmd.begin();
    cmd.target(d.boot_scanout + a.vram, dst.width, dst.height, to.pitch, map_cb_fmt(dst.fmt).comp_swap,
               dr, dst.tiling, dst.mem.size);
    cmd.ctx(0x28238, {15, 15});
    cmd.ctx(0x28780, 0);
    cmd.ctx(0x2880c, 0x1010);
    cmd.ctx(0x28810, {0x90000, 0, 0x300});
    cmd.ctx(0x286c4, 0);
    cmd.ctx(0x28644, 0);
    cmd.ctx(0x286cc, {0x302, 0x302, 0, 1});
    cmd.shader(0xb120, d.mc + d.render, 8, 8, 0, nullptr, 0);
    cmd.shader(0xb020, d.mc + d.render + 256, 8, 24, 0, user, 16);
    if (!cmd.run(d, kVgtPrimTriList, 3)) {
        b->hw_lost = true;
        return pipe_decline(*b, "Renoir blit timeout");
    }
    ++d.hw_blits;
    return true;
}

bool blit(FbDev* b, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
          abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    return blit_impl(b, dst, dr, src, sr, filter, mirror_x, mirror_y, false);
}
