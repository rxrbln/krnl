// PowerVR SGX535 Pipe Backend: Clear, Raster, Flush, Present, Resolve, Discard & Queries
// Completely bus- and display-agnostic (shared across Intel Poulsbo, ARM, and MIPS SGX boards).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-sgx/pipe_internal.h"
#include "core/shader/simple_fragment.h"
#include "core/util/sw_pipe.h"
#include "drivers/common/raster.h"

namespace pvr::sgx {
namespace {

namespace P = gpu::pipe;
namespace S = gpu::shader;
using Result = fb::FbDev::RasterResult;
using detail::same_surface;
using detail::overlaps_mem;

inline uint8_t map_blend_factor(abi::PipeBlendFactor f, bool& ok) {
    switch (f) {
        case abi::PipeBlendFactor::kOne:            return kBfOne;
        case abi::PipeBlendFactor::kZero:           return kBfZero;
        case abi::PipeBlendFactor::kSrcColor:       return kBfSrcColor;
        case abi::PipeBlendFactor::kOneMinusSrcColor:   return kBfInvSrcColor;
        case abi::PipeBlendFactor::kSrcAlpha:           return kBfSrcAlpha;
        case abi::PipeBlendFactor::kOneMinusSrcAlpha:   return kBfInvSrcAlpha;
        case abi::PipeBlendFactor::kDstAlpha:           return kBfDstAlpha;
        case abi::PipeBlendFactor::kOneMinusDstAlpha:   return kBfInvDstAlpha;
        case abi::PipeBlendFactor::kDstColor:           return kBfDstColor;
        case abi::PipeBlendFactor::kOneMinusDstColor:   return kBfInvDstColor;
        case abi::PipeBlendFactor::kSrcAlphaSaturate:   return kBfSrcAlphaSat;
        case abi::PipeBlendFactor::kConstColor:         return kBfConstColor;
        case abi::PipeBlendFactor::kOneMinusConstColor: return kBfInvConstColor;
        case abi::PipeBlendFactor::kConstAlpha:         return kBfConstAlpha;
        case abi::PipeBlendFactor::kOneMinusConstAlpha: return kBfInvConstAlpha;
        default: ok = false; return kBfOne;
    }
}

inline uint8_t map_blend_eq(abi::PipeBlendEq eq, bool& ok) {
    switch (eq) {
        case abi::PipeBlendEq::kAdd:             return kBeAdd;
        case abi::PipeBlendEq::kSubtract:        return kBeSub;
        case abi::PipeBlendEq::kReverseSubtract: return kBeRevSub;
        case abi::PipeBlendEq::kMin:             return kBeMin;
        case abi::PipeBlendEq::kMax:             return kBeMax;
        default: ok = false; return kBeAdd;
    }
}

inline bool translate_blend(const P::Blend& b, BlendDesc& out) {
    if (b.logic || b.dual_source()) return false;
    out = {};
    out.enable = b.enable;
    out.mask   = b.color_mask & 0xFu;
    if (!b.enable) return true;
    bool ok = true;
    out.rgb_src    = map_blend_factor(b.src_rgb, ok);
    out.rgb_dst    = map_blend_factor(b.dst_rgb, ok);
    out.alpha_src  = map_blend_factor(b.src_a, ok);
    out.alpha_dst  = map_blend_factor(b.dst_a, ok);
    out.rgb_func   = map_blend_eq(b.eq_rgb, ok);
    out.alpha_func = map_blend_eq(b.eq_a, ok);
    return ok;
}

inline uint32_t map_stencil_op(abi::PipeStencilOp op) {
    // Gallium order (expected by state.h::isp_stencil_hw_op):
    // 0=KEEP, 1=ZERO, 2=REPLACE, 3=INCR_SAT, 4=DECR_SAT, 5=INCR_WRAP, 6=DECR_WRAP, 7=INVERT.
    switch (op) {
        case abi::PipeStencilOp::kKeep:     return 0u;
        case abi::PipeStencilOp::kZero:     return 1u;
        case abi::PipeStencilOp::kReplace:  return 2u;
        case abi::PipeStencilOp::kIncrSat:  return 3u;
        case abi::PipeStencilOp::kDecrSat:  return 4u;
        case abi::PipeStencilOp::kIncrWrap: return 5u;
        case abi::PipeStencilOp::kDecrWrap: return 6u;
        case abi::PipeStencilOp::kInvert:   return 7u;
        default:                            return 0u;
    }
}

inline uint32_t map_compare(abi::PipeCompare c) {
    switch (c) {
        case abi::PipeCompare::kNever:        return 0u;
        case abi::PipeCompare::kLess:         return 1u;
        case abi::PipeCompare::kEqual:        return 2u;
        case abi::PipeCompare::kLessEqual:    return 3u;
        case abi::PipeCompare::kGreater:      return 4u;
        case abi::PipeCompare::kNotEqual:     return 5u;
        case abi::PipeCompare::kGreaterEqual: return 6u;
        case abi::PipeCompare::kAlways:       return 7u;
        default:                              return 7u;
    }
}

inline uint32_t pack_clear_color(const float rgba[4], bool dst_rgba) {
    auto ch = [](float v) -> uint32_t {
        if (v <= 0.0f) return 0u;
        if (v >= 1.0f) return 255u;
        return static_cast<uint32_t>(v * 255.0f + 0.5f);
    };
    const uint32_t r = ch(rgba[0]), g = ch(rgba[1]), b = ch(rgba[2]), a = ch(rgba[3]);
    return dst_rgba ? ((a << 24) | (b << 16) | (g << 8) | r)
                    : ((a << 24) | (r << 16) | (g << 8) | b);
}

} // namespace

Result Pipe::clear(fb::FbDev* display, const P::State& st, const P::Clear& op) {
    if (!dev_ || !dev_->threed_ready()) return Result::kDeclined;
    const uint32_t samples = P::target_samples(st);
    if (st.ncolor != 1u || (samples != kMsaa1x && samples != kMsaa4x) || st.stencil.valid()) return Result::kDeclined;

    const auto& c = st.color[0];
    if (!fb::raster32::valid_surface(c) || c.width > 2048u || c.height > 2048u) return Result::kDeclined;
    if (c.fmt != abi::PipeFmt::kB8G8R8A8Unorm && c.fmt != abi::PipeFmt::kR8G8B8A8Unorm) return Result::kDeclined;

    const bool clear_col = (op.mask & abi::kPipeClearColor) != 0u;
    const bool clear_dep = (op.mask & abi::kPipeClearDepth) != 0u;
    const bool clear_stn = (op.mask & abi::kPipeClearStencil) != 0u;
    if (!clear_col && !clear_dep && !clear_stn) return Result::kDeclined;
    if (clear_col && !(op.mask & abi::kPipeClearNoMasks) && st.blend[0].color_mask != 0xFu) return Result::kDeclined;
    if (clear_dep || clear_stn) {
        if (!st.zs.valid() || !fb::raster32::valid_surface(st.zs) || st.zs.fmt != abi::PipeFmt::kZ24UnormS8Uint ||
            st.zs.width != c.width || st.zs.height != c.height) {
            return Result::kDeclined;
        }
        if (samples == kMsaa4x &&
            dev_->depth_bytes_for(c.width, c.height, samples) > 16u * 1024u * 1024u) {
            return Result::kDeclined;
        }
        if (clear_dep && !(op.mask & abi::kPipeClearNoMasks) && !st.ds.depth_write) return Result::kDeclined;
        if (clear_stn && !(op.mask & abi::kPipeClearNoMasks) && st.ds.front.writemask != 0xFFu) return Result::kDeclined;
    }

    bool clear_sc_en = false;
    P::Rect clear_sc{};
    if (st.scissor_en) {
        const auto& sc = st.scissor;
        if (sc.x != 0u || sc.y != 0u || sc.w != c.width || sc.h != c.height) {
            // Accept scissored color+depth clears when:
            //   (a) all 4 edges are 16px tile-aligned (RENDBOX is pixel-exact), OR
            //   (b) X/W are 16px-aligned and the scissor matches the active window viewport
            //       (e.g. tyr-glquake 800x600 on 1600x768 -> y=168..768, where the 8px tile
            //       overhang lies outside the GL window viewport).
            // pass_clear_scissored_ prevents later unscissored draws from widening RENDBOX.
            const uint32_t vpw = static_cast<uint32_t>(st.vp.w < 0.0f ? -st.vp.w : st.vp.w);
            const uint32_t vph = static_cast<uint32_t>(st.vp.h < 0.0f ? -st.vp.h : st.vp.h);
            const bool tile_aligned = ((sc.x | sc.y | sc.w | sc.h) & 15u) == 0u &&
                                      sc.w > 0u && sc.h > 0u &&
                                      sc.x + sc.w <= c.width && sc.y + sc.h <= c.height;
            // Accept sub-rect scissored clear when all 4 edges are 16px tile-aligned (RENDBOX is
            // pixel-exact), or for bottom-left window viewport clears where no draw touches outside.
            const bool win_vp_clear = (sc.x == 0u) && (sc.y + sc.h == c.height) &&
                                      ((sc.w & 15u) == 0u) && vpw == sc.w && vph == sc.h;
            if (clear_stn || (!tile_aligned && !win_vp_clear)) {
                return Result::kDeclined;
            }
            clear_sc_en = true;
            clear_sc = sc;
        }
    }

    // Flush any prior pass on a different surface — or on the same surface if this is a non-color clear
    // with pending draws, OR if the prior pass has occlusion-queried draws whose visibility counts must be harvested!
    if (pass_active_ && (!same_surface(pass_color_, c) || (!clear_col && ndraws_ > 0u) || pass_vis_used_mask_ != 0u)) {
        const bool zs_overwritten = same_surface(pass_color_, c) && clear_dep && (!pass_uses_stencil_ || clear_stn);
        if (zs_overwritten || (same_surface(pass_color_, c) && clear_col)) {
            if (!execute_pass(false, zs_overwritten || clear_dep)) return Result::kFailed;
        } else {
            if (!flush(display, false)) return Result::kFailed;
        }
    }
    if (last_presented_valid_ && same_surface(last_presented_color_, c)) {
        last_presented_valid_ = false;
    }
    if (resident_valid_ && !same_surface(resident_color_, c)) {
        if (resident_presented_ || pending_present_) {
            resident_valid_ = false;
            resident_presented_ = false;
        } else {
            (void)copy_target_to_host();
        }
    }

    const bool dst_rgba = (c.fmt == abi::PipeFmt::kR8G8B8A8Unorm);
    const bool z_resident = resident_depth_valid_ && same_surface(resident_zs_, st.zs);

    // Merge consecutive clears on the same surface when no draws have been recorded yet
    // (e.g. glClear(GL_STENCIL_BUFFER_BIT) followed by glClear(GL_DEPTH_BUFFER_BIT)!).
    const bool merge_clear = pass_active_ && same_surface(pass_color_, c) && ndraws_ == 0u &&
                             !pass_scissor_en_ && !clear_sc_en;
    if (merge_clear) {
        if (clear_col) {
            pass_clear_color_en_ = true;
            pass_clear_color_    = pack_clear_color(op.color, dst_rgba);
            pass_needs_bg_load_  = false;
            resident_valid_      = false;
            resident_cpu_inval_  = false;
        }
        if (clear_dep) {
            pass_clear_depth_en_ = true;
            pass_clear_depth_    = op.depth;
            pass_zs_             = st.zs;
        }
        if (clear_stn) {
            pass_clear_stencil_en_ = true;
            pass_clear_stencil_    = op.stencil;
            pass_uses_stencil_     = true;
            pass_zs_               = st.zs;
        }
        pass_needs_z_load_ = (!pass_clear_depth_en_ && pass_clear_stencil_en_) && z_resident;
        if (pass_clear_depth_en_ && pass_clear_stencil_en_) {
            resident_depth_valid_ = false;
        }
        if (deferred_clear_) {
            deferred_clear_op_.mask |= op.mask;
            if (clear_col) {
                for (uint32_t k = 0; k < 4u; ++k) deferred_clear_op_.color[k] = op.color[k];
            }
            if (clear_dep) {
                deferred_clear_op_.depth = op.depth;
                deferred_clear_st_.zs    = st.zs;
            }
            if (clear_stn) {
                deferred_clear_op_.stencil = op.stencil;
                deferred_clear_st_.zs      = st.zs;
            }
        }
        ++hw_clears_;
        return Result::kSubmitted;
    }

    // Start fresh pass (discarding pending draws only on a full color clear).
    reset_pass_buffers();
    pass_active_           = true;
    pass_color_            = c;
    pass_stride_px_        = dev_->color_stride_px(c.width);
    pass_samples_          = samples;
    pass_clear_color_en_   = clear_col;
    pass_clear_color_      = clear_col ? pack_clear_color(op.color, dst_rgba) : pass_clear_color_;
    pass_clear_depth_en_   = clear_dep;
    pass_clear_depth_      = clear_dep ? op.depth : 1.0f;
    pass_clear_stencil_en_ = clear_stn;
    pass_clear_stencil_    = clear_stn ? op.stencil : 0u;
    pass_uses_stencil_     = clear_stn;
    pass_zs_               = (clear_dep || clear_stn) ? st.zs : P::Surface{};
    pass_needs_bg_load_    = !clear_col;
    pass_needs_z_load_     = (!clear_dep && clear_stn) && z_resident;
    pass_writes_depth_     = false;
    pass_scissor_en_       = clear_sc_en;
    pass_clear_scissored_  = clear_sc_en;
    pass_scissor_          = clear_sc;
    if (clear_col) {
        resident_valid_     = false;
        resident_cpu_inval_ = false;
    }
    if (clear_dep && clear_stn) {
        resident_depth_valid_ = false;
    }

    deferred_clear_      = true;
    deferred_clear_st_   = st;
    deferred_clear_op_   = op;
    ++hw_clears_;
    return Result::kSubmitted;
}

Result Pipe::raster(fb::FbDev* display, const P::State& st, const P::Draw& draw) {
    if (!dev_ || !dev_->threed_ready()) return Result::kDeclined;
    auto dec = [&](uint32_t bit, uint32_t det = 0u) -> Result {
        decline_mask_ |= 1u << bit;
        if (det) decline_detail_ = det;
        return Result::kDeclined;
    };
    if (!st.fs_ir || !st.vs_ir || st.gs || st.gs_ir || st.tcs || st.tcs_ir || st.tes || st.tes_ir) {
        return dec(0u);
    }
    const uint32_t samples = P::target_samples(st);
    if (st.so.nbuf || st.views != 1u || st.ncolor != 1u || (samples != kMsaa1x && samples != kMsaa4x)) return dec(1u);
    if (draw.instances != 1u || draw.prim > abi::PipePrim::kPolygon) {
        return dec(2u, static_cast<uint32_t>(draw.prim));
    }
    if (st.rs.poly_front != abi::PipePolyMode::kFill || st.rs.poly_back != abi::PipePolyMode::kFill) {
        return dec(3u);
    }
    const uint32_t full_smask = (samples == kMsaa4x) ? 0xFu : 1u;
    if ((st.ms.mask & full_smask) != full_smask || st.ms.alpha_to_coverage || st.ms.alpha_to_one ||
        st.ms.per_sample(samples)) {
        return dec(4u);
    }
    if (st.ds.bounds || st.stencil.valid()) return dec(5u);
    if (st.rs.clip_mask != 0u || (st.rs.flags & (abi::kPipeRsDepthClamp | abi::kPipeRsDiscard |
                                                 abi::kPipeRsPolyStipple | abi::kPipeRsLineStipple |
                                                 abi::kPipeRsLineSmooth | abi::kPipeRsPointSmooth |
                                                 abi::kPipeRsTwoSide | abi::kPipeRsProgPointSize)) != 0u) {
        return dec(6u, st.rs.flags);
    }

    const auto& c = st.color[0];
    if (!fb::raster32::valid_surface(c) || c.width > 2048u || c.height > 2048u) return dec(7u);
    if (c.fmt != abi::PipeFmt::kB8G8R8A8Unorm && c.fmt != abi::PipeFmt::kR8G8B8A8Unorm) {
        return dec(8u, static_cast<uint32_t>(c.fmt));
    }

    // Pixel-exact scissor is enforced via homogeneous X/Y clip planes in append_clipped_geom();
    // track the union scissor box for RENDBOX tile culling without splitting passes.
    const bool draw_sc_en = st.scissor_en &&
        (st.scissor.x != 0u || st.scissor.y != 0u || st.scissor.w != c.width || st.scissor.h != c.height);
    const P::Rect draw_sc = draw_sc_en ? st.scissor : P::Rect{};

    const bool z_en = st.ds.depth_test && st.zs.valid();
    const bool s_en = st.ds.stencil && st.zs.valid();
    const bool zs_en = z_en || s_en;
    if (zs_en) {
        if (!fb::raster32::valid_surface(st.zs) || st.zs.fmt != abi::PipeFmt::kZ24UnormS8Uint ||
            st.zs.width != c.width || st.zs.height != c.height) {
            return dec(13u, static_cast<uint32_t>(st.zs.fmt));
        }
        if (samples == kMsaa4x &&
            dev_->depth_bytes_for(c.width, c.height, samples) > 16u * 1024u * 1024u) {
            return dec(13u, 0x400u);
        }
    }

    // 1. Validate blend state.
    BlendDesc blend{};
    if (!translate_blend(st.blend[0], blend)) return dec(9u);
    const bool dst_rgba = (c.fmt == abi::PipeFmt::kR8G8B8A8Unorm);
    if (dst_rgba) {
        // Swap R (bit 0) and B (bit 2) in color mask for RGBA8 memory byte order.
        const uint8_t m = blend.mask;
        blend.mask = static_cast<uint8_t>(((m & 1u) << 2) | (m & 2u) | ((m & 4u) >> 2) | (m & 8u));
    }
    const float bc_rgba[4] = {
        dst_rgba ? st.blend_color[2] : st.blend_color[0],
        st.blend_color[1],
        dst_rgba ? st.blend_color[0] : st.blend_color[2],
        st.blend_color[3],
    };
    const uint32_t blend_const = blend_const_pack(bc_rgba);

    // 2. Look up pre-compiled USSE fragment shader in cross-frame cache (skips IR compilation + upload!).
    const uint32_t ir_sz = static_cast<uint32_t>(st.fs_ir->code.size());
    uint32_t ir_sig = 2166136261u;
    auto fs_mix = [&](uint32_t v) { ir_sig = (ir_sig ^ v) * 16777619u; };
    fs_mix(st.fs_ir->temps);
    fs_mix(static_cast<uint32_t>(st.fs_ir->inputs.size()));
    fs_mix(static_cast<uint32_t>(st.fs_ir->imm.size()));
    for (const auto& io : st.fs_ir->inputs) fs_mix((static_cast<uint32_t>(io.sem) << 16) | io.index);
    for (uint32_t imm : st.fs_ir->imm) fs_mix(imm);
    for (const auto& ins : st.fs_ir->code) {
        fs_mix((static_cast<uint32_t>(ins.op) << 24) | (static_cast<uint32_t>(ins.dst.file) << 16) |
               (ins.dst.index << 8) | (ins.dst.mask << 4) | (ins.unit & 0xFu));
        fs_mix((static_cast<uint32_t>(ins.src[0].file) << 24) | (ins.src[0].index << 8) | ins.src[0].swizzle);
        fs_mix((static_cast<uint32_t>(ins.src[1].file) << 24) | (ins.src[1].index << 8) | ins.src[1].swizzle);
    }
    const uint32_t blend_key = (blend.enable ? 1u : 0u) |
                               (static_cast<uint32_t>(blend.mask & 0xFu) << 1) |
                               (static_cast<uint32_t>(blend.rgb_src & 0x1Fu) << 5) |
                               (static_cast<uint32_t>(blend.rgb_dst & 0x1Fu) << 10) |
                               (static_cast<uint32_t>(blend.alpha_src & 0x1Fu) << 15) |
                               (static_cast<uint32_t>(blend.alpha_dst & 0x1Fu) << 20) |
                               (static_cast<uint32_t>(blend.rgb_func & 0x7u) << 25) |
                               (static_cast<uint32_t>(blend.alpha_func & 0x7u) << 28);

    CompiledFrag cf{};
    uint32_t frag_off = 0u;
    uint32_t frag_size = 0u;
    bool frag_cached = false;
    for (uint32_t i = 0u; i < frag_cache_count_; ++i) {
        const auto& e = frag_cache_[i];
        if (e.fs_ir == st.fs_ir && e.ir_code_size == ir_sz && e.ir_sig == ir_sig &&
            e.blend_key == blend_key && e.blend_const == blend_const &&
            e.dst_rgba == (dst_rgba ? 1u : 0u)) {
            cf        = e.cf;
            frag_off  = e.off;
            frag_size = e.size;
            frag_cached = true;
            if (i > 0u) {
                FragCacheEntry tmp = frag_cache_[i];
                frag_cache_[i] = frag_cache_[0];
                frag_cache_[0] = tmp;
            }
            break;
        }
    }
    if (!frag_cached) {
        S::SimpleFragment sf{};
        if (sf.match(*st.fs_ir)) {
            if (sf.sampler == S::kNoRel) {
                if (!build_frag_color(blend, blend_const, dst_rgba, cf)) return dec(10u);
                cf.uses_color  = true;
                cf.color_input = sf.input;
            } else {
                if (!build_frag_tex_replace(blend, blend_const, dst_rgba, cf)) return dec(10u);
                cf.ntex         = 1u;
                cf.tex_unit[0]  = sf.sampler;
                cf.tex_input[0] = sf.input;
            }
        } else {
            uint32_t fail_reason = 0u;
            if (!compile_fragment_ir(*st.fs_ir, blend, blend_const, dst_rgba, cf, &fail_reason)) {
                return dec(11u, fail_reason);
            }
            if (cf.ntemps > 8u && cf.fast_bail != 0u) {
                prof_slow_bail_ = cf.fast_bail;
            }
        }
    }
    if (cf.has_kill && s_en && (st.ds.front.writemask != 0u || st.ds.back.writemask != 0u)) {
        // MOVC-based discard preserves color o0 but ISP still updates stencil; decline stencil-writing kills.
        return dec(11u, 0x00FF0002u);
    }
    if (cf.uses_color && cf.color_input < st.fs_ir->inputs.size() &&
        st.fs_ir->inputs[cf.color_input].sem == S::Sem::kPointCoord && draw.prim != abi::PipePrim::kPoints) {
        return dec(11u, 0x00FF0003u);
    }

    // 3. Validate constant buffer if shader uses uniforms (or dependent texture SA descriptors).
    const uint32_t* sa_src = nullptr;
    if (cf.sa_dwords > 32u) return dec(11u, 0x00FF0004u);
    if (cf.cb_vec4_count > 0u) {
        if (cf.cb_buf >= P::kMaxCbufs) return dec(11u, 0x00FF0005u);
        const auto& cb = st.cb[1][cf.cb_buf];
        if (!cb.cpu || cb.bytes < cf.cb_vec4_count * 16u) return dec(11u, 0x00FF0006u);
        sa_src = reinterpret_cast<const uint32_t*>(cb.cpu);
    }

    // 4. Switch or flush pass if target changed, draw slots are full, or a draw widens a scissored clear.
    if (pass_active_ && !same_surface(pass_color_, c)) {
        if (!flush(display, false)) return Result::kFailed;
    }
    if (pass_active_ && pass_clear_scissored_) {
        const bool inside = draw_sc_en &&
            draw_sc.x >= pass_scissor_.x && draw_sc.y >= pass_scissor_.y &&
            draw_sc.x + draw_sc.w <= pass_scissor_.x + pass_scissor_.w &&
            draw_sc.y + draw_sc.h <= pass_scissor_.y + pass_scissor_.h;
        if (!inside) {
            if (!execute_pass(false)) return Result::kFailed;
        }
    }
    if (pass_active_ && ndraws_ >= kMaxFrameDraws) {
        if (zs_en) pass_writes_depth_ = true;
        if (!execute_pass(false)) return Result::kFailed;
    }
    if (!pass_active_) {
        const bool same_res = resident_valid_ && same_surface(resident_color_, c);
        if (resident_valid_ && !same_res) {
            if (resident_presented_ || pending_present_) {
                resident_valid_ = false;
                resident_presented_ = false;
            } else {
                (void)copy_target_to_host();
            }
            resident_depth_valid_ = false;
        }
        pass_active_           = true;
        pass_color_            = c;
        pass_zs_               = zs_en ? st.zs : P::Surface{};
        pass_stride_px_        = dev_->color_stride_px(c.width);
        pass_samples_          = samples;
        pass_clear_color_en_   = false;
        pass_clear_depth_en_   = false;
        pass_clear_stencil_en_ = false;
        pass_uses_stencil_     = s_en;
        pass_needs_bg_load_    = true;
        pass_needs_z_load_     = zs_en && resident_depth_valid_ && same_surface(resident_zs_, st.zs);
        pass_writes_depth_     = (z_en && st.ds.depth_write) ||
                                 (s_en && (st.ds.front.writemask != 0u || st.ds.back.writemask != 0u));
        pass_scissor_en_       = draw_sc_en;
        pass_clear_scissored_  = false;
        pass_scissor_          = draw_sc;
        reset_pass_buffers();
    } else if (pass_scissor_en_ && !pass_clear_scissored_) {
        if (!draw_sc_en) {
            pass_scissor_en_ = false;
        } else {
            const uint32_t x0 = (draw_sc.x < pass_scissor_.x) ? draw_sc.x : pass_scissor_.x;
            const uint32_t y0 = (draw_sc.y < pass_scissor_.y) ? draw_sc.y : pass_scissor_.y;
            const uint32_t ax1 = pass_scissor_.x + pass_scissor_.w;
            const uint32_t ay1 = pass_scissor_.y + pass_scissor_.h;
            const uint32_t bx1 = draw_sc.x + draw_sc.w;
            const uint32_t by1 = draw_sc.y + draw_sc.h;
            const uint32_t x1 = (bx1 > ax1) ? bx1 : ax1;
            const uint32_t y1 = (by1 > ay1) ? by1 : ay1;
            pass_scissor_ = P::Rect{x0, y0, x1 - x0, y1 - y0};
        }
    }

    // 5. Upload textures (if any) into SGX texture pool.
    auto decline_clean = [&]() -> Result {
        if (ndraws_ == 0u && !deferred_clear_) pass_active_ = false;
        return Result::kDeclined;
    };
    DrawTexUnit tex_units[kMaxFragTexUnits]{};
    DrawTexUnit dep_tex_units[kMaxDepTexUnits]{};
    if (cf.ntex > 0u || cf.ndep_tex > 0u) {
        const uint64_t t_tex0 = dev_->time_us();
        auto txl_has_mips = [&](uint32_t unit) -> bool {
            if (unit >= 32u || (cf.txl_unit_mask & (1u << unit)) == 0u) return false;
            const auto& tb = st.tex[1][unit];
            return tb.samp.mip != abi::PipeMipFilter::kNone &&
                   tb.tex.levels > tb.tex.base_level + 1u &&
                   tb.tex.max_level > tb.tex.base_level;
        };
        for (uint32_t t = 0; t < cf.ntex; ++t) {
            const uint32_t unit = cf.tex_unit[t];
            if (unit >= P::kMaxUnits || txl_has_mips(unit)) {
                prof_tex_us_ += dev_->time_us() - t_tex0;
                return decline_clean();
            }
            if (!upload_texture(display, st.tex[1][unit], tex_units[t])) {
                prof_tex_us_ += dev_->time_us() - t_tex0;
                return decline_clean();
            }
        }
        for (uint32_t dt = 0; dt < cf.ndep_tex; ++dt) {
            const uint32_t unit = cf.dep_tex_unit[dt];
            if (unit >= P::kMaxUnits || txl_has_mips(unit)) {
                prof_tex_us_ += dev_->time_us() - t_tex0;
                return decline_clean();
            }
            if (!upload_texture(display, st.tex[1][unit], dep_tex_units[dt])) {
                prof_tex_us_ += dev_->time_us() - t_tex0;
                return decline_clean();
            }
        }
        prof_tex_us_ += dev_->time_us() - t_tex0;
    }

    // 6. Process vertices: try SGX535 HW T&L (USSE VS + MTE clip/viewport/cull) first,
    //    falling back to CPU T&L in the same SGX535 pass for ineligible draws.
    FrameDrawDesc hwtcl_dd{};
    uint32_t vtx_off = 0u, idx_off = 0u, idx_count = 0u, vtx_floats = 11u;
    bool cpu_flat = false;
    bool used_hwtcl = false;
    const uint64_t t_geom0 = dev_->time_us();
    if (try_append_hwtcl_draw(st, draw, cf, hwtcl_dd, idx_count)) {
        used_hwtcl = true;
        ++prof_tcl_hw_;
    } else {
        ++prof_tcl_sw_;
        const bool geom_ok = append_clipped_geom(st, draw, cf, vtx_off, idx_off, idx_count, vtx_floats, cpu_flat);
        if (!geom_ok) {
            prof_geom_us_ += dev_->time_us() - t_geom0;
            decline_mask_ |= 1u << 14;
            return decline_clean();
        }
    }
    prof_geom_us_ += dev_->time_us() - t_geom0;
    if (idx_count == 0u) {
        deferred_clear_ = false;
        ++hw_draws_;
        return Result::kSubmitted;
    }

    // 7. Upload USSE fragment shader if not already cached above.
    if (frag_off == 0u) {
        for (uint32_t i = 0u; i < frag_cache_count_; ++i) {
            const auto& e = frag_cache_[i];
            if (e.cf.ninsns == cf.ninsns && e.cf.ntemps == cf.ntemps) {
                bool match = true;
                for (uint32_t k = 0u; k < cf.ninsns; ++k) {
                    if (e.cf.code[k] != cf.code[k]) {
                        match = false;
                        break;
                    }
                }
                if (match) {
                    frag_off  = e.off;
                    frag_size = e.size;
                    break;
                }
            }
        }
    }
    if (frag_off == 0u) {
        frag_off = frame_upload_frag(dev_->usse_buf(), usse_cursor_, cf.code, cf.ninsns, frag_size);
        if (!frag_off && ndraws_ == 0u) {
            // Pool full at pass boundary: wait for in-flight 3D, then reset persistent cache cleanly and retry.
            if (!complete_pending_3d(false, 1u << 9)) return Result::kFailed;
            usse_cursor_ = kUsseFragPoolOff;
            frag_cache_count_ = 0u;
            frag_off = frame_upload_frag(dev_->usse_buf(), usse_cursor_, cf.code, cf.ninsns, frag_size);
        }
        if (!frag_off) return decline_clean();
        usse_dirty_ = true;
    }
    if (!frag_cached && frag_off != 0u) {
        FragCacheEntry ne{};
        ne.fs_ir        = st.fs_ir;
        ne.ir_code_size = ir_sz;
        ne.ir_sig       = ir_sig;
        ne.blend_key    = blend_key;
        ne.blend_const  = blend_const;
        ne.dst_rgba     = dst_rgba ? 1u : 0u;
        ne.cf           = cf;
        ne.off          = frag_off;
        ne.size         = frag_size;
        if (frag_cache_count_ < kFragCacheSize) {
            frag_cache_[frag_cache_count_++] = ne;
        } else {
            frag_cache_[kFragCacheSize - 1u] = ne;
        }
    }

    if (zs_en && !pass_zs_.valid()) pass_zs_ = st.zs;
    if (s_en) pass_uses_stencil_ = true;
    const bool s_writes = s_en && (st.ds.front.writemask != 0u || st.ds.back.writemask != 0u);
    if ((z_en && st.ds.depth_write) || s_writes) pass_writes_depth_ = true;

    // 8. Encode ISP depth/stencil/colormask state & MTE rasterizer state.
    DsaState dsa{};
    dsa.depth_enabled   = z_en;
    dsa.depth_writemask = z_en && st.ds.depth_write;
    dsa.depth_func      = map_compare(st.ds.depth_func);
    if (s_en) {
        dsa.stencil_ref      = st.ds.front.ref;
        dsa.stencil_ref_back = st.ds.back.ref;
        dsa.stencil[0].enabled   = true;
        dsa.stencil[0].func      = map_compare(st.ds.front.func);
        dsa.stencil[0].fail_op   = map_stencil_op(st.ds.front.fail);
        dsa.stencil[0].zfail_op  = map_stencil_op(st.ds.front.zfail);
        dsa.stencil[0].zpass_op  = map_stencil_op(st.ds.front.zpass);
        dsa.stencil[0].valuemask = st.ds.front.mask;
        dsa.stencil[0].writemask = st.ds.front.writemask;
        dsa.stencil[1].enabled   = true;
        dsa.stencil[1].func      = map_compare(st.ds.back.func);
        dsa.stencil[1].fail_op   = map_stencil_op(st.ds.back.fail);
        dsa.stencil[1].zfail_op  = map_stencil_op(st.ds.back.zfail);
        dsa.stencil[1].zpass_op  = map_stencil_op(st.ds.back.zpass);
        dsa.stencil[1].valuemask = st.ds.back.mask;
        dsa.stencil[1].writemask = st.ds.back.writemask;
    }

    RasterState rs{};
    rs.hw_transform     = used_hwtcl;
    rs.cull_face        = used_hwtcl
                            ? ((st.rs.cull == abi::PipeCull::kFront) ? 1u :
                               (st.rs.cull == abi::PipeCull::kBack)  ? 2u : 0u)
                            : 0u; // CPU path already culled in prepare_triangles / append_clipped_geom
    rs.front_ccw        = (st.rs.flags & abi::kPipeRsFrontCcw) != 0u;
    rs.flatshade        = !cpu_flat && ((st.rs.flags & abi::kPipeRsFlatShade) != 0u);
    rs.flatshade_first  = (st.rs.flags & abi::kPipeRsFlatFirst) != 0u;
    // krnl's kPipeRsFrontCcw is already defined in Y-down framebuffer space, so don't invert again.
    rs.target_y_flipped = false;

    FrameDrawDesc& dd = draws_[ndraws_];
    dd = {};
    if (used_hwtcl) {
        dd = hwtcl_dd;
    } else {
        dd.vtx_byte_off = vtx_off;
        dd.vtx_floats   = vtx_floats;
        dd.idx_byte_off = idx_off;
        dd.idx_count    = idx_count;
        dd.prim_type    = 0u; // TRIS
    }
    build_isp_sets(dsa, rs, blend.mask, dd.isp_ff, dd.isp_bf);
    dd.raster_word    = build_raster_word(rs);
    dd.blend_rmw          = blend_translucent(blend) || (blend.mask != 0xFu) || cf.has_kill;
    dd.color_unpacked_f32 = cf.color_unpacked_f32;
    if (active_vis_query_ && active_vis_query_->active && active_vis_query_->reg >= 0) {
        dd.vis_reg = active_vis_query_->reg;
        pass_vis_used_mask_ |= static_cast<uint8_t>(1u << static_cast<uint32_t>(active_vis_query_->reg));
        active_vis_query_->has_draws = true;
    } else {
        dd.vis_reg = -1;
    }
    dd.ntex               = cf.ntex;
    for (uint32_t t = 0; t < cf.ntex; ++t) dd.tex[t] = tex_units[t];
    dd.frag_usse_off  = frag_off;
    dd.frag_usse_size = frag_size;
    dd.frag_ntemps    = cf.ntemps;
    if (cf.sa_dwords > 0u) {
        for (uint32_t k = 0; k < cf.sa_dwords; ++k) sa_pool_[ndraws_][k] = 0u;
        const uint32_t cb_dw = cf.cb_vec4_count * 4u;
        if (sa_src && cb_dw > 0u) {
            for (uint32_t k = 0; k < cb_dw; ++k) sa_pool_[ndraws_][k] = sa_src[k];
        }
        for (uint32_t dt = 0; dt < cf.ndep_tex; ++dt) {
            const uint32_t sa_base = cf.dep_tex_sa[dt];
            sa_pool_[ndraws_][sa_base + 0u] = dep_tex_units[dt].ctl;
            sa_pool_[ndraws_][sa_base + 1u] = dep_tex_units[dt].fmt;
            sa_pool_[ndraws_][sa_base + 2u] = dep_tex_units[dt].gpu_va;
        }
        dd.sa_consts = sa_pool_[ndraws_];
        dd.sa_dwords = cf.sa_dwords;
    }

    if (dsa.depth_writemask) pass_writes_depth_ = true;

    ++ndraws_;
    deferred_clear_ = false;
    ++hw_draws_;
    return Result::kSubmitted;
}

bool Pipe::flush(fb::FbDev* display, bool slice_end) {
    if (!dev_ || !dev_->threed_ready()) return true;
    if (slice_end && pass_active_) {
        // Keep batching draws and deferred clears across command slices for offscreen back buffers.
        if (!display || !overlaps_mem(pass_color_.mem,
                                      reinterpret_cast<uintptr_t>(display->pixels),
                                      display->fb_bytes)) {
            return true;
        }
    }
    if (!pass_active_) return slice_end ? true : complete_pending_3d(true, 1u << 3);
    if (ndraws_ == 0u && deferred_clear_) {
        deferred_clear_ = false;
        if (!slice_end) {
            // Host-side flush (e.g. before a SwPipe fallback draw or occlusion query):
            // clear host color + depth directly so SwPipe sees both!
            if (!complete_pending_3d(true, 1u << 3)) return false;
            pass_active_ = false;
            if ((deferred_clear_op_.mask & abi::kPipeClearColor) != 0u) resident_valid_ = false;
            if ((deferred_clear_op_.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil)) != 0u) {
                resident_depth_valid_ = false;
            }
            return gpu::sw::sw_pipe_clear(nullptr, UINT64_MAX, deferred_clear_st_, deferred_clear_op_);
        }
        return execute_pass(false, false, true);
    }
    if (!execute_pass(false, false, slice_end)) return false;
    return slice_end ? true : complete_pending_3d(true, 1u << 3);
}

Result Pipe::present(fb::FbDev* display, uintptr_t start, uint32_t pitch, const P::Rect& r) {
    (void)pitch;
    if (!dev_ || !display || !scanout_at_surf0_ || !dev_->copy_ready()) return Result::kDeclined;
    if (pass_active_ && pass_color_.mem.vram == start &&
        pass_color_.fmt == abi::PipeFmt::kB8G8R8A8Unorm) {
        uint32_t dv_off = 0u;
        const bool is_dv = try_direct_vram_off(pass_color_, dv_off);
        const P::Surface pcol = pass_color_;
        const uint32_t pstr = is_dv ? (pass_color_.pitch / 4u) : pass_stride_px_;
        if (!execute_pass(false, true, true)) return Result::kFailed;
        if (dev_->threed_pending()) {
            pending_present_           = true;
            pending_present_display_   = display;
            pending_present_rect_      = r;
            pending_present_src_off_   = is_dv ? dv_off : dev_->target_surface_off();
            pending_present_stride_px_ = pstr;
            if (!is_dv) {
                resident_presented_    = true;
                last_presented_valid_  = true;
                last_presented_display_ = display;
                last_presented_color_  = pcol;
                last_presented_rect_   = r;
            }
            ++hw_presents_;
            return Result::kSubmitted;
        }
    } else if (pass_active_ && pass_color_.mem.vram == start) {
        if (!execute_pass(false, true, false)) return Result::kFailed;
    }
    if (!complete_pending_3d(false, 1u << 7)) return Result::kFailed;

    uint32_t src_off = 0u;
    uint32_t src_stride = 0u;
    bool from_direct = false;
    if (direct_vram_valid_ && direct_vram_color_.mem.vram == start) {
        src_off     = direct_vram_off_;
        src_stride  = direct_vram_stride_px_ * 4u;
        from_direct = true;
    } else if (resident_valid_ && resident_color_.mem.vram == start &&
               resident_color_.fmt == abi::PipeFmt::kB8G8R8A8Unorm) {
        src_off    = dev_->target_surface_off();
        src_stride = resident_stride_px_ * 4u;
    } else {
        return Result::kDeclined;
    }

    const uint64_t t_pres0 = dev_->time_us();
    const CopyConfig rect = { .dx = r.x, .dy = r.y, .sx = r.x, .sy = r.y, .w = r.w, .h = r.h };
    if (!dev_->copy_surface(0u, display->pitch, src_off, src_stride, rect, false)) {
        prof_present_us_ += dev_->time_us() - t_pres0;
        return Result::kDeclined;
    }
    prof_present_us_ += dev_->time_us() - t_pres0;
    if (!from_direct) {
        resident_presented_     = true;
        last_presented_valid_   = true;
        last_presented_display_ = display;
        last_presented_color_   = resident_color_;
        last_presented_rect_    = r;
    }
    ++hw_presents_;
    return Result::kSubmitted;
}

bool Pipe::resolve(fb::FbDev* display, uintptr_t start, uint64_t bytes) {
    if (pass_active_ && (overlaps_mem(pass_color_.mem, start, bytes) ||
                         overlaps_mem(pass_zs_.mem, start, bytes))) {
        if (ndraws_ == 0u && deferred_clear_) {
            deferred_clear_ = false;
            pass_active_ = false;
            return gpu::sw::sw_pipe_clear(nullptr, UINT64_MAX, deferred_clear_st_, deferred_clear_op_);
        }
        if (!flush(display, false)) return false;
    }
    if (direct_vram_valid_ && overlaps_mem(direct_vram_color_.mem, start, bytes)) {
        // Pixels were rendered directly into the GTT VRAM BO — just wait for SGX 3D to finish (zero memcpy!).
        if (!complete_pending_3d(true, 1u << 2)) return false;
    }
    if (resident_valid_ && overlaps_mem(resident_color_.mem, start, bytes)) {
        const bool copied = dev_->copy_ready() && complete_pending_3d(true, 1u << 5) && copy_target_to_display();
        if (!copied && !copy_target_to_host()) return false;
        if (last_presented_valid_ && overlaps_mem(last_presented_color_.mem, start, bytes)) {
            last_presented_valid_ = false;
        }
    } else if (last_presented_valid_ && overlaps_mem(last_presented_color_.mem, start, bytes)) {
        // GL_FRONT readback after SwapBuffers: sync scanout and copy the presented rect back to the front BO.
        if (!complete_pending_3d(true, 1u << 2)) return false;
        const auto* disp = last_presented_display_ ? last_presented_display_ : display;
        const auto& s = last_presented_color_;
        const auto& r = last_presented_rect_;
        if (disp && disp->pixels && fb::raster32::valid_surface(s) &&
            r.x < disp->width && r.y < disp->height && r.x < s.width && r.y < s.height) {
            const uint32_t cw = (r.w < disp->width - r.x) ? r.w : (disp->width - r.x);
            const uint32_t ch = (r.h < disp->height - r.y) ? r.h : (disp->height - r.y);
            const uint32_t rw = (cw < s.width - r.x) ? cw : (s.width - r.x);
            const uint32_t rh = (ch < s.height - r.y) ? ch : (s.height - r.y);
            const auto* fb_base = reinterpret_cast<const volatile uint8_t*>(disp->pixels);
            for (uint32_t y = 0u; y < rh; ++y) {
                const auto* srow = reinterpret_cast<const volatile uint32_t*>(
                    fb_base + static_cast<size_t>(r.y + y) * disp->pitch + static_cast<size_t>(r.x) * 4u);
                auto* drow = reinterpret_cast<uint32_t*>(fb::raster32::at(s, r.x, r.y + y));
                for (uint32_t x = 0u; x < rw; ++x) drow[x] = srow[x];
            }
        }
        last_presented_valid_ = false;
    }
    if (resident_depth_valid_ && overlaps_mem(resident_zs_.mem, start, bytes)) {
        if (!copy_depth_to_host()) return false;
    }
    return true;
}

void Pipe::discard(fb::FbDev* display, uintptr_t start, uint64_t bytes) {
    if (last_presented_valid_ && overlaps_mem(last_presented_color_.mem, start, bytes)) {
        last_presented_valid_ = false;
    }
    if (pass_active_ && (overlaps_mem(pass_color_.mem, start, bytes) ||
                         overlaps_mem(pass_zs_.mem, start, bytes))) {
        (void)flush(display, false);
    }
    const bool hit_col = resident_valid_ && overlaps_mem(resident_color_.mem, start, bytes);
    const bool hit_dv  = direct_vram_valid_ && overlaps_mem(direct_vram_color_.mem, start, bytes);
    const bool hit_zs  = resident_depth_valid_ && overlaps_mem(resident_zs_.mem, start, bytes);
    if (hit_col || hit_dv || hit_zs) {
        (void)complete_pending_3d(true, 1u << 4);
        if (hit_col) {
            resident_valid_ = false;
            resident_cpu_inval_ = false;
        }
        if (hit_dv) {
            direct_vram_valid_ = false;
        }
        if (hit_zs) {
            resident_depth_valid_ = false;
            resident_zs_cpu_inval_ = false;
        }
    }
    if (deferred_clear_ && (overlaps_mem(deferred_clear_st_.color[0].mem, start, bytes) ||
                            overlaps_mem(deferred_clear_st_.zs.mem, start, bytes))) {
        deferred_clear_ = false;
    }
    // Evict any cached texture overlapping the modified/freed memory range.
    if (bytes > 0u) {
        for (uint32_t i = 0u; i < tex_cache_count_; ) {
            const auto& e = tex_cache_[i];
            if (e.mem_start < start + bytes && start < e.mem_start + e.mem_size) {
                tex_cache_[i] = tex_cache_[--tex_cache_count_];
            } else {
                ++i;
            }
        }
    }
}

P::Query* Pipe::query_create(abi::PipeQueryType type, uint32_t stream) {
    if (!dev_ || !dev_->threed_ready() || stream != 0u) return nullptr;
    if (type != abi::PipeQueryType::kSamplesPassed) return nullptr;
    for (uint32_t i = 0u; i < kMaxQueries; ++i) {
        if (!queries_[i].in_use) {
            queries_[i] = {};
            queries_[i].in_use = true;
            return reinterpret_cast<P::Query*>(&queries_[i]);
        }
    }
    return nullptr;
}

void Pipe::query_destroy(P::Query* pq) {
    if (!pq) return;
    auto* q = reinterpret_cast<SgxQuery*>(pq);
    if (active_vis_query_ == q) active_vis_query_ = nullptr;
    q->in_use = false;
    q->active = false;
    q->reg = -1;
}

bool Pipe::query_begin(P::Query* pq) {
    if (!pq || !dev_) return false;
    auto* q = reinterpret_cast<SgxQuery*>(pq);
    if (!q->in_use || q->active) return false;

    // If this query is being resumed while its previous interval is still unsubmitted/in-flight,
    // flush and latch that interval into q->accum before allocating a register for the new interval.
    if (!q->resolved && q->reg >= 0) {
        if (pass_active_ && (pass_vis_used_mask_ & (1u << static_cast<uint32_t>(q->reg))) != 0u) {
            if (!execute_pass(false, false, false)) return false;
        }
        if (!q->resolved && dev_->threed_pending()) {
            if (!complete_pending_3d(false, 1u << 9)) return false;
        }
        if (!q->resolved && q->reg >= 0) {
            const uint64_t now = dev_->vistest_accum(static_cast<uint32_t>(q->reg));
            if (now >= q->start_count) q->accum += (now - q->start_count);
            q->resolved = true;
            q->reg = -1;
        }
    }

    // Pick a free hardware visibility counter (0..7) not used by any draw in the current unsubmitted pass
    // and not held by an unresolved ended query. Flush if all 8 registers are busy.
    auto reg_busy = [&](uint32_t r) -> bool {
        if ((pass_vis_used_mask_ & (1u << r)) != 0u) return true;
        for (uint32_t i = 0u; i < kMaxQueries; ++i) {
            if (queries_[i].in_use && !queries_[i].resolved && queries_[i].reg == static_cast<int8_t>(r)) {
                return true;
            }
        }
        return false;
    };

    int8_t chosen = -1;
    for (uint32_t k = 0u; k < kIspVistestRegs; ++k) {
        const uint32_t r = (next_vis_reg_ + k) % kIspVistestRegs;
        if (!reg_busy(r)) {
            chosen = static_cast<int8_t>(r);
            next_vis_reg_ = static_cast<uint8_t>((r + 1u) % kIspVistestRegs);
            break;
        }
    }
    if (chosen < 0) {
        // All 8 visibility registers are in use in this pass or pending: flush synchronously to harvest them.
        if (pass_active_) {
            if (!execute_pass(false, false, false)) return false;
        }
        if (!complete_pending_3d(false, 1u << 9)) return false;
        chosen = 0;
        next_vis_reg_ = 1u;
    } else if (dev_->threed_pending() && (pending_vis_mask_ & (1u << static_cast<uint32_t>(chosen))) != 0u) {
        if (!complete_pending_3d(false, 1u << 9)) return false;
    }

    q->reg = chosen;
    q->active = true;
    q->has_draws = false;
    q->resolved = false;
    q->lost = false;
    q->start_count = dev_->vistest_accum(static_cast<uint32_t>(chosen));
    q->end_pass_seq = 0u;
    active_vis_query_ = q;
    return true;
}

bool Pipe::query_end(P::Query* pq) {
    if (!pq || !dev_) return false;
    auto* q = reinterpret_cast<SgxQuery*>(pq);
    if (!q->in_use || !q->active) return false;
    q->active = false;
    if (active_vis_query_ == q) active_vis_query_ = nullptr;

    if (q->lost) {
        q->resolved = true;
        q->reg = -1;
        return true;
    }
    if (!q->has_draws) {
        q->resolved = true;
        q->reg = -1;
        return true;
    }
    // If the pass containing q's draws has not been submitted yet, record pass_seq_ so it latches on completion.
    // If it was already submitted and completed synchronously, latch immediately.
    if (pass_active_ && (pass_vis_used_mask_ & (1u << static_cast<uint32_t>(q->reg))) != 0u) {
        q->end_pass_seq = pass_seq_;
    } else if (dev_->threed_pending() && (pending_vis_mask_ & (1u << static_cast<uint32_t>(q->reg))) != 0u) {
        q->end_pass_seq = pass_seq_;
    } else {
        const uint64_t now = dev_->vistest_accum(static_cast<uint32_t>(q->reg));
        if (now >= q->start_count) q->accum += (now - q->start_count);
        q->resolved = true;
        q->reg = -1;
    }
    return true;
}

fb::QueryState Pipe::query_result(fb::FbDev*, P::Query* pq, bool wait, uint64_t& value) {
    value = 0u;
    if (!pq || !dev_) return fb::QueryState::kLost;
    auto* q = reinterpret_cast<SgxQuery*>(pq);
    if (!q->in_use || q->lost) return fb::QueryState::kLost;

    if (!q->resolved) {
        if (pass_active_ && q->reg >= 0 && (pass_vis_used_mask_ & (1u << static_cast<uint32_t>(q->reg))) != 0u) {
            if (!execute_pass(false, false, !wait)) {
                q->lost = true;
                q->resolved = true;
                q->reg = -1;
                return fb::QueryState::kLost;
            }
        }
        if (!q->resolved && dev_->threed_pending()) {
            if (!wait) {
                bool ok = true;
                if (!poll_pending_3d(ok)) return fb::QueryState::kPending;
                if (!ok || q->lost) {
                    q->lost = true;
                    q->resolved = true;
                    q->reg = -1;
                    return fb::QueryState::kLost;
                }
            } else if (!complete_pending_3d(false, 1u << 9) || q->lost) {
                q->lost = true;
                q->resolved = true;
                q->reg = -1;
                return fb::QueryState::kLost;
            }
        }
        if (q->lost) return fb::QueryState::kLost;
        if (!q->resolved && q->reg >= 0) {
            const uint64_t now = dev_->vistest_accum(static_cast<uint32_t>(q->reg));
            if (now >= q->start_count) q->accum += (now - q->start_count);
            q->resolved = true;
            q->reg = -1;
        }
    }
    if (q->lost) return fb::QueryState::kLost;
    value = q->accum;
    return fb::QueryState::kReady;
}

} // namespace pvr::sgx
