// Client-side DRM programmable pipe / compute & Rivr-JIT shader post-processing filter backend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/filter.h"
#include "core/shader/glsl.h"
#include "core/shader/ir.h"
#include "core/shader/spirv.h"

#include <cstring>
#include <string>
#include <vector>

namespace media {

struct CompiledFilterIr {
    bool                 is_compute = false;
    uint32_t             local_x = 8, local_y = 8;
    gpu::shader::Module  vs; // Fragment mode only
    gpu::shader::Module  fs; // Fragment mode only
    gpu::shader::Module  cs; // Compute mode only
    std::string          error;
};

// Compiles any FilterSpec (built-in Nearest/Linear/EPX/CRT GLSL, custom GLSL fragment/compute,
// or custom Vulkan SPIR-V fragment/compute) into validated gpu::shader::Module IR ready for
// either gpu-srv (HW GPU or server Rivr-JIT) or in-process Rivr-JIT execution.
inline bool compile_filter_ir(const FilterSpec& spec, CompiledFilterIr& out, bool prefer_compute = false,
                              bool allow_mask_lut = false) {
    using namespace gpu::shader;
    out = CompiledFilterIr{};
    if (!spec.active()) return false;

    const bool want_compute = (spec.stage == FilterStage::Compute) ||
                              (spec.stage == FilterStage::Auto && prefer_compute);

    if (spec.kind == FilterKind::CustomSpirv) {
        if (spec.spirv_words.empty()) {
            out.error = "empty SPIR-V module";
            return false;
        }
        SpirvOptions opt{};
        opt.stage = want_compute ? Stage::kCompute : Stage::kFragment;
        SpirvReflection refl{};
        SpirvError err{};
        Module mod;
        if (!spirv_to_ir(spec.spirv_words.data(), spec.spirv_words.size(), opt, mod, &refl, &err)) {
            // If stage was Auto, retry with the opposite stage before failing.
            if (spec.stage == FilterStage::Auto) {
                opt.stage = want_compute ? Stage::kFragment : Stage::kCompute;
                if (!spirv_to_ir(spec.spirv_words.data(), spec.spirv_words.size(), opt, mod, &refl, &err)) {
                    out.error = err.msg ? err.msg : "SPIR-V compile failed";
                    return false;
                }
            } else {
                out.error = err.msg ? err.msg : "SPIR-V compile failed";
                return false;
            }
        }
        const char* verr = nullptr;
        if (!validate(mod, &verr)) {
            out.error = verr ? verr : "SPIR-V IR validation failed";
            return false;
        }
        if (mod.stage == Stage::kCompute) {
            out.is_compute = true;
            out.local_x = mod.local_size[0] ? mod.local_size[0] : 8u;
            out.local_y = mod.local_size[1] ? mod.local_size[1] : 8u;
            out.cs = static_cast<Module&&>(mod);
            return true;
        }
        // Pair SPIR-V fragment shader with standard passthrough fullscreen triangle VS.
        glsl::Options vopt{};
        vopt.max_version = 330u;
        vopt.uniform_blocks = true;
        glsl::Shader vs_sh;
        const char* vs_src = filter_vs_glsl();
        if (!glsl::compile(Stage::kVertex, vs_src, std::strlen(vs_src), vopt, vs_sh)) {
            out.error = "passthrough VS compile failed";
            return false;
        }
        glsl::Shader dummy_fs;
        static constexpr char kDummyFs[] =
            "#version 330 core\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "void main() { frag_color = v_coord; }\n";
        if (!glsl::compile(Stage::kFragment, kDummyFs, sizeof(kDummyFs) - 1u, vopt, dummy_fs)) {
            out.error = "passthrough FS compile failed";
            return false;
        }
        glsl::Program prog;
        if (!glsl::link(vs_sh, dummy_fs, nullptr, 0, prog)) {
            out.error = "passthrough VS link failed";
            return false;
        }
        out.is_compute = false;
        out.vs = static_cast<Module&&>(prog.vs);
        out.fs = static_cast<Module&&>(mod);
        return true;
    }

    const char* src = nullptr;
    if (spec.kind == FilterKind::CustomGlsl) {
        if (spec.glsl_source.empty()) {
            out.error = "empty GLSL source";
            return false;
        }
        src = spec.glsl_source.c_str();
    } else if (allow_mask_lut && !want_compute && spec.stage == FilterStage::Auto && filter_uses_mask_lut(spec.kind)) {
        src = filter_mask_fs_glsl(spec.kind);
    } else if (filter_is_builtin_shader(spec.kind)) {
        src = want_compute ? filter_cs_glsl(spec.kind) : filter_fs_glsl(spec.kind);
    } else {
        out.error = "unsupported filter kind for shader IR";
        return false;
    }
    if (!src) {
        out.error = "missing shader source";
        return false;
    }

    glsl::Options opt{};
    opt.max_version = want_compute ? 430u : 330u;
    opt.uniform_blocks = true;
    opt.texture_lod = true;
    if (want_compute) {
        opt.compute = true;
        opt.images = true;
        opt.storage_buffers = true;
        opt.max_images[static_cast<uint32_t>(Stage::kCompute)] = 8u;
        opt.max_combined_images = 8u;
        opt.max_image_units = 8u;
        opt.max_compute_texture_units = 16u;
        opt.max_storage_blocks[static_cast<uint32_t>(Stage::kCompute)] = 8u;
        opt.max_combined_storage_blocks = 8u;
        opt.max_storage_bindings = 8u;
        opt.max_storage_block_size = 65536u;
        opt.max_group_count[0] = opt.max_group_count[1] = opt.max_group_count[2] = 65535u;
        opt.max_group_size[0] = opt.max_group_size[1] = 1024u;
        opt.max_group_size[2] = 64u;
        opt.max_group_invocations = 1024u;
        opt.max_shared_bytes = 32768u;
        glsl::Shader cs_sh;
        if (!glsl::compile(Stage::kCompute, src, std::strlen(src), opt, cs_sh)) {
            out.error = cs_sh.log.data() ? cs_sh.log.data() : "GLSL compute compile failed";
            return false;
        }
        glsl::Program prog;
        if (!glsl::link_compute(cs_sh, prog)) {
            out.error = prog.log.data() ? prog.log.data() : "GLSL compute link failed";
            return false;
        }
        out.is_compute = true;
        out.local_x = prog.vs.local_size[0] ? prog.vs.local_size[0] : 8u;
        out.local_y = prog.vs.local_size[1] ? prog.vs.local_size[1] : 8u;
        out.cs = static_cast<Module&&>(prog.vs);
        return true;
    }

    glsl::Shader vs_sh, fs_sh;
    const bool use_mask = allow_mask_lut && spec.stage == FilterStage::Auto && filter_uses_mask_lut(spec.kind);
    const char* vs_src = use_mask ? filter_mask_vs_glsl() : filter_vs_glsl();
    if (!glsl::compile(Stage::kVertex, vs_src, std::strlen(vs_src), opt, vs_sh)) {
        out.error = vs_sh.log.data() ? vs_sh.log.data() : "GLSL VS compile failed";
        return false;
    }
    if (!glsl::compile(Stage::kFragment, src, std::strlen(src), opt, fs_sh)) {
        out.error = fs_sh.log.data() ? fs_sh.log.data() : "GLSL FS compile failed";
        return false;
    }
    glsl::Program prog;
    if (!glsl::link(vs_sh, fs_sh, nullptr, 0, prog)) {
        out.error = prog.log.data() ? prog.log.data() : "GLSL link failed";
        return false;
    }
    out.is_compute = false;
    out.vs = static_cast<Module&&>(prog.vs);
    out.fs = static_cast<Module&&>(prog.fs);
    return true;
}

} // namespace media

// ============================================================================
// Optional In-Process Rivr-JIT Shader Callback Runner (when core/util/sw_pipe.h
// is included prior to or alongside filter_drm.h).
// Compiles ANY GLSL / SPIR-V FilterSpec to native machine code via librivr!
// ============================================================================
#if defined(MEDIA_ENABLE_SW_PIPE_JIT)
#include "core/util/sw_pipe.h"

namespace media {

class JitShaderFilter {
public:
    JitShaderFilter() = default;
    JitShaderFilter(const JitShaderFilter&) = delete;
    JitShaderFilter& operator=(const JitShaderFilter&) = delete;
    ~JitShaderFilter() { destroy(); }

    void destroy() {
        if (vs_sh_) { gpu::sw::sw_shader_destroy(vs_sh_); vs_sh_ = nullptr; }
        if (fs_sh_) { gpu::sw::sw_shader_destroy(fs_sh_); fs_sh_ = nullptr; }
        if (cs_sh_) { gpu::sw::sw_shader_destroy(cs_sh_); cs_sh_ = nullptr; }
        ready_ = false;
    }

    bool init(const FilterSpec& spec, bool prefer_compute = true) {
        destroy();
        spec_ = spec;
        if (!compile_filter_ir(spec_, ir_, prefer_compute)) return false;
        if (ir_.is_compute) {
            cs_sh_ = gpu::sw::sw_shader_create(ir_.cs);
            ready_ = cs_sh_ != nullptr;
        } else {
            vs_sh_ = gpu::sw::sw_shader_create(ir_.vs);
            fs_sh_ = gpu::sw::sw_shader_create(ir_.fs);
            ready_ = vs_sh_ != nullptr && fs_sh_ != nullptr;
        }
        if (!ready_) destroy();
        return ready_;
    }

    bool ready() const { return ready_; }
    bool is_compute() const { return ir_.is_compute; }
    const std::string& last_error() const { return ir_.error; }

    // Adapter usable as a media::FilterCallback!
    static void callback_thunk(const FilterSurface& dst, const FilterSurface& src,
                               const FilterParams& params, void* user) {
        if (auto* self = static_cast<JitShaderFilter*>(user)) self->apply_params(dst, src, params);
    }

    FilterSpec as_callback_spec() {
        FilterSpec s = spec_;
        s.kind = FilterKind::Callback;
        s.callback = &JitShaderFilter::callback_thunk;
        s.callback_user = this;
        return s;
    }

    bool apply(const FilterSurface& dst, const FilterSurface& src, uint32_t frame_index = 0) const {
        if (!ready_ || !dst.valid() || !src.valid()) return false;
        FilterParams fp = make_filter_params(spec_, src.width, src.height, dst.width, dst.height);
        if (!spec_.has_params && (spec_.kind == FilterKind::CustomGlsl || spec_.kind == FilterKind::CustomSpirv))
            fp.p3 = static_cast<float>(frame_index);
        return apply_params(dst, src, fp);
    }

    bool apply_params(const FilterSurface& dst, const FilterSurface& src, const FilterParams& fp) const {
        if (!ready_ || !dst.valid() || !src.valid()) return false;
        auto to_pipe_fmt = [](FilterPixelFmt f) -> abi::PipeFmt {
            switch (f) {
            case FilterPixelFmt::Rgba8:    return abi::PipeFmt::kR8G8B8A8Unorm;
            case FilterPixelFmt::Bgra8:    return abi::PipeFmt::kB8G8R8A8Unorm;
            case FilterPixelFmt::Rgb565:   return abi::PipeFmt::kB5G6R5Unorm;
            case FilterPixelFmt::Xrgb1555: return abi::PipeFmt::kB5G5R5A1Unorm;
            }
            return abi::PipeFmt::kR8G8B8A8Unorm;
        };

        gpu::pipe::State st{};
        const uint32_t stage = ir_.is_compute ? 2u : 1u;

        // Bind FilterParams to BOTH cbuf 0 and cbuf 1 (covers GLSL UBOs, plain uniforms, and SPIR-V push constants).
        const auto* cb_ptr = reinterpret_cast<const uint8_t*>(&fp);
        st.cb[stage][0].cpu = cb_ptr;
        st.cb[stage][0].bytes = sizeof(fp);
        st.cb[stage][1].cpu = cb_ptr;
        st.cb[stage][1].bytes = sizeof(fp);
        if (!ir_.is_compute) {
            st.cb[0][0].cpu = cb_ptr;
            st.cb[0][0].bytes = sizeof(fp);
            st.cb[0][1].cpu = cb_ptr;
            st.cb[0][1].bytes = sizeof(fp);
        }

        // Source texture on unit 0
        gpu::pipe::TexBinding& tb = st.tex[stage][0];
        tb.tex.fmt = to_pipe_fmt(src.format);
        tb.tex.target = abi::PipeTexTarget::k2D;
        tb.tex.width = src.width;
        tb.tex.height = src.height;
        tb.tex.depth = 1u;
        tb.tex.levels = 1u;
        tb.tex.layers = 1u;
        tb.tex.pitch = src.row_bytes();
        tb.tex.mem = {reinterpret_cast<uintptr_t>(src.data), uint64_t{src.row_bytes()} * src.height};
        tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
        tb.samp.min = tb.samp.mag = spec_.linear_src ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
        tb.samp.mip = abi::PipeMipFilter::kNone;

        if (ir_.is_compute) {
            st.cs = cs_sh_;
            st.cs_ir = &ir_.cs;
            gpu::pipe::Image& im = st.img[0];
            im.tex.fmt = to_pipe_fmt(dst.format);
            im.tex.target = abi::PipeTexTarget::k2D;
            im.tex.width = dst.width;
            im.tex.height = dst.height;
            im.tex.depth = 1u;
            im.tex.levels = 1u;
            im.tex.layers = 1u;
            im.tex.pitch = dst.row_bytes();
            im.tex.mem = {reinterpret_cast<uintptr_t>(dst.data), uint64_t{dst.row_bytes()} * dst.height};
            gpu::pipe::Dispatch d{};
            d.groups[0] = (dst.width + ir_.local_x - 1u) / ir_.local_x;
            d.groups[1] = (dst.height + ir_.local_y - 1u) / ir_.local_y;
            d.groups[2] = 1u;
            return gpu::sw::sw_pipe_dispatch(nullptr, ~uint64_t{0}, st, d);
        }

        st.vs = vs_sh_;
        st.vs_ir = &ir_.vs;
        st.fs = fs_sh_;
        st.fs_ir = &ir_.fs;
        st.ncolor = 1u;
        st.color[0].fmt = to_pipe_fmt(dst.format);
        st.color[0].width = dst.width;
        st.color[0].height = dst.height;
        st.color[0].pitch = dst.row_bytes();
        st.color[0].mem = {reinterpret_cast<uintptr_t>(dst.data), uint64_t{dst.row_bytes()} * dst.height};
        st.vp = {0.0f, 0.0f, static_cast<float>(dst.width), static_cast<float>(dst.height), 0.0f, 1.0f};
        st.rs.flags = abi::kPipeRsFrontCcw;
        st.blend[0].enable = false;
        st.blend[0].color_mask = 0xFu;
        gpu::pipe::Draw draw{};
        draw.prim = abi::PipePrim::kTriangles;
        draw.count = 3u;
        return gpu::sw::sw_pipe_draw(nullptr, ~uint64_t{0}, st, draw);
    }

private:
    FilterSpec          spec_{};
    CompiledFilterIr    ir_{};
    gpu::pipe::Shader*  vs_sh_ = nullptr;
    gpu::pipe::Shader*  fs_sh_ = nullptr;
    gpu::pipe::Shader*  cs_sh_ = nullptr;
    bool                ready_ = false;
};

} // namespace media
#endif

// ============================================================================
// Client-Side krnl DRM Programmable Pipeline / Compute Backend (usr::Drm2d)
// Zero new gpu-srv opcodes: submits compiled GLSL/SPIR-V shaders directly via
// kPipeShaderCreate + (kPipeDraw or kPipeDispatch). Runs on GPU hardware when
// kDrmCapPipeHw is present, or automatically via gpu-srv's multi-threaded Rivr JIT!
// ============================================================================
#if defined(MEDIA_ENABLE_DRM_PIPE)
#include "common/drm2d.h"

namespace media {

class DrmPipeVideoFilter {
public:
    DrmPipeVideoFilter() = default;
    DrmPipeVideoFilter(const DrmPipeVideoFilter&) = delete;
    DrmPipeVideoFilter& operator=(const DrmPipeVideoFilter&) = delete;

    void destroy(usr::Drm2d& drm) {
        if (vs_id_ || fs_id_ || cs_id_) {
            auto del = [&](uint32_t& id) {
                if (!id) return;
                if (drm.room() < 8u) (void)drm.submit();
                drm.begin(abi::GpuCmdOp::kPipeShaderDestroy);
                drm.put(id);
                drm.end();
                id = 0;
            };
            del(vs_id_);
            del(fs_id_);
            del(cs_id_);
            (void)drm.submit();
        }
        if (src_tex_) { drm.destroy(src_tex_); src_tex_ = 0; }
        if (mask_tex_) { drm.destroy(mask_tex_); mask_tex_ = 0; }
        if (cs_dst_tex_) { drm.destroy(cs_dst_tex_); cs_dst_tex_ = 0; }
        src_w_ = src_h_ = mask_w_ = mask_h_ = mask_src_w_ = mask_src_h_ = mask_dst_w_ = mask_dst_h_ = cs_dst_w_ = cs_dst_h_ = 0;
        src_fmt_ = abi::PipeFmt::kNone;
        use_mask_ = false;
        pipe_bound_ = false;
        ready_ = false;
    }

    bool init(usr::Drm2d& drm, const FilterSpec& spec, uint32_t shader_id_base = 0x50500001u) {
        destroy(drm);
        spec_ = spec;
        if (!spec_.active() || !(drm.caps & abi::kDrmCapPipe)) return false;

        // Query PipeCaps to check if compute is supported when requested.
        const bool want_compute = (spec_.stage == FilterStage::Compute);
        const bool want_mask = !want_compute && spec_.stage == FilterStage::Auto && filter_uses_mask_lut(spec_.kind);
        CompiledFilterIr ir;
        if (!compile_filter_ir(spec_, ir, want_compute, want_mask)) {
            err_ = ir.error;
            return false;
        }
        is_compute_ = ir.is_compute;
        use_mask_ = !is_compute_ && want_mask;
        local_x_ = ir.local_x;
        local_y_ = ir.local_y;

        auto upload_shader = [&](uint32_t id, const gpu::shader::Module& mod) -> bool {
            gpu::Vec<uint8_t> wire;
            if (!gpu::shader::serialize(mod, wire) || wire.empty()) return false;
            const uint32_t bytes = static_cast<uint32_t>(wire.size());
            const uint32_t words = 3u + (bytes + 3u) / 4u;
            if (words > usr::Drm2d::kMaxCmdBytes / 4u) return false;
            if (drm.room() < words + 16u && drm.submit() != 0) return false;
            drm.begin(abi::GpuCmdOp::kPipeShaderCreate);
            drm.put(id, bytes);
            for (uint32_t off = 0; off < bytes; off += 4u) {
                uint32_t w = 0;
                const uint32_t rem = bytes - off < 4u ? bytes - off : 4u;
                std::memcpy(&w, wire.data() + off, rem);
                drm.put(w);
            }
            drm.end();
            return drm.submit() == 0;
        };

        if (is_compute_) {
            cs_id_ = shader_id_base;
            if (!upload_shader(cs_id_, ir.cs)) {
                cs_id_ = 0;
                err_ = "gpu-srv rejected compute filter shader";
                return false;
            }
        } else {
            vs_id_ = shader_id_base;
            fs_id_ = shader_id_base + 1u;
            if (!upload_shader(vs_id_, ir.vs) || !upload_shader(fs_id_, ir.fs)) {
                destroy(drm);
                err_ = "gpu-srv rejected graphics filter shader";
                return false;
            }
        }
        ready_ = true;
        return true;
    }

    bool ready() const { return ready_; }
    bool is_compute() const { return is_compute_; }
    const FilterSpec& spec() const { return spec_; }
    const std::string& last_error() const { return err_; }

    static abi::PipeFmt to_pipe_fmt(abi::Fmt2d fmt) {
        switch (fmt) {
        case abi::Fmt2d::kRgb565:   return abi::PipeFmt::kB5G6R5Unorm;
        case abi::Fmt2d::kXrgb1555: return abi::PipeFmt::kB5G5R5A1Unorm;
        case abi::Fmt2d::kXbgr8888:
        case abi::Fmt2d::kAbgr8888: return abi::PipeFmt::kR8G8B8A8Unorm;
        default:                    return abi::PipeFmt::kB8G8R8A8Unorm;
        }
    }

    // Ensures the internal kGemFlagTexture source BO matches (w, h, fmt).
    uint32_t ensure_source(usr::Drm2d& drm, uint32_t w, uint32_t h, abi::Fmt2d fmt, bool* created = nullptr) {
        const abi::PipeFmt pf = to_pipe_fmt(fmt);
        if (src_tex_ && src_w_ == w && src_h_ == h && src_fmt_ == pf) {
            if (created) *created = false;
            return src_tex_;
        }
        if (src_tex_) { drm.destroy(src_tex_); src_tex_ = 0; }
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
        q.flags = abi::kGemFlagTexture | abi::kGemFlagVram;
        q.width = w;
        q.height = h;
        q.fmt = static_cast<uint32_t>(pf);
        q.levels = 1u;
        q.depth = 1u;
        q.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
        q.x = abi::kTexUseSampled;
        abi::DrmResp r{};
        if (drm.call(q, r) != 0 || !r.handle) {
            q.flags = abi::kGemFlagTexture;
            if (drm.call(q, r) != 0 || !r.handle) return 0;
        }
        src_tex_ = r.handle;
        src_w_ = w;
        src_h_ = h;
        src_fmt_ = pf;
        if (created) *created = true;
        return src_tex_;
    }

    // Emits GPU/JIT filter commands from src_tex_handle (kGemFlagTexture) into dst_handle
    // (kDrmHandleScanout, kGemFlag2d window BO, or kGemFlagTexture). Caller submits via drm.submit().
    // Set clear_dst=true when the opaque filter draw overwrites the entire clip rect so tile-based
    // GPUs skip reading back prior frame pixels from memory before shading.
    bool emit(usr::Drm2d& drm, uint32_t dst_handle, uint32_t src_tex_handle,
              uint32_t src_w, uint32_t src_h,
              uint32_t dst_x, uint32_t dst_y, uint32_t dst_w, uint32_t dst_h,
              uint32_t clip_x, uint32_t clip_y, uint32_t clip_w, uint32_t clip_h,
              uint32_t frame_index = 0, bool clear_dst = false) {
        if (!ready_ || !src_tex_handle || !src_w || !src_h || !dst_w || !dst_h || !clip_w || !clip_h) return false;
        auto f32 = [](float v) -> uint32_t { uint32_t u = 0; std::memcpy(&u, &v, 4); return u; };
        auto put_cb = [&](uint32_t stage, uint32_t binding, const FilterParams& fp) {
            constexpr uint32_t kWords = sizeof(FilterParams) / 4u;
            const auto* wp = reinterpret_cast<const uint32_t*>(&fp);
            drm.begin(abi::GpuCmdOp::kPipeSetConstants);
            drm.put(stage, binding, static_cast<uint32_t>(sizeof(FilterParams)));
            for (uint32_t i = 0; i < kWords; ++i) drm.put(wp[i]);
            drm.end();
        };
        auto put_tex_sampler = [&](uint32_t stage) {
            const uint32_t swz = static_cast<uint32_t>(abi::kPipeSwzR) |
                                 (static_cast<uint32_t>(abi::kPipeSwzG) << 8) |
                                 (static_cast<uint32_t>(abi::kPipeSwzB) << 16) |
                                 (static_cast<uint32_t>(abi::kPipeSwzA) << 24);
            drm.begin(abi::GpuCmdOp::kPipeSetTexture);
            drm.put(stage, 0u, src_tex_handle, static_cast<uint32_t>(abi::PipeTexTarget::k2D), swz, 0u, 0u);
            drm.end();
            const uint32_t flt = static_cast<uint32_t>(spec_.linear_src ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest);
            const uint32_t clamp = static_cast<uint32_t>(abi::PipeWrap::kClampToEdge);
            drm.begin(abi::GpuCmdOp::kPipeSetSampler);
            drm.put(stage, 0u, clamp, clamp, clamp, flt, flt, static_cast<uint32_t>(abi::PipeMipFilter::kNone),
                    f32(0.0f), f32(0.0f), f32(0.0f), 1u, abi::kPipeNone,
                    f32(0.0f), f32(0.0f), f32(0.0f), f32(1.0f));
            drm.end();
        };

        if (is_compute_) {
            if (!ensure_cs_dst(drm, dst_w, dst_h)) return false;
            const uint32_t x0 = clip_x > dst_x ? clip_x : dst_x;
            const uint32_t y0 = clip_y > dst_y ? clip_y : dst_y;
            const uint64_t cx1 = static_cast<uint64_t>(clip_x) + clip_w;
            const uint64_t cy1 = static_cast<uint64_t>(clip_y) + clip_h;
            const uint64_t dx1 = static_cast<uint64_t>(dst_x) + dst_w;
            const uint64_t dy1 = static_cast<uint64_t>(dst_y) + dst_h;
            const uint64_t x1 = cx1 < dx1 ? cx1 : dx1;
            const uint64_t y1 = cy1 < dy1 ? cy1 : dy1;
            if (x1 <= x0 || y1 <= y0) return true;
            const uint32_t loc_cx = x0 - dst_x;
            const uint32_t loc_cy = y0 - dst_y;
            const uint32_t loc_cw = static_cast<uint32_t>(x1 - x0);
            const uint32_t loc_ch = static_cast<uint32_t>(y1 - y0);
            FilterParams fp = make_filter_params(spec_, src_w, src_h, dst_w, dst_h,
                                                 loc_cx, loc_cy, loc_cw, loc_ch, 0u, 0u, src_w, src_h);
            if (!spec_.has_params && (spec_.kind == FilterKind::CustomGlsl || spec_.kind == FilterKind::CustomSpirv))
                fp.p3 = static_cast<float>(frame_index);
            if (drm.room() < 128u && drm.submit() != 0) return false;
            drm.begin(abi::GpuCmdOp::kPipeBindCompute);
            drm.put(cs_id_);
            drm.end();
            put_cb(2u, 0u, fp);
            put_cb(2u, 1u, fp);
            put_tex_sampler(2u);
            drm.begin(abi::GpuCmdOp::kPipeSetImage);
            drm.put(2u, 0u, cs_dst_tex_, static_cast<uint32_t>(abi::PipeFmt::kB8G8R8A8Unorm), 0u, 0u, 1u);
            drm.end();
            drm.begin(abi::GpuCmdOp::kPipeDispatch);
            drm.put((loc_cw + local_x_ - 1u) / local_x_, (loc_ch + local_y_ - 1u) / local_y_, 1u);
            drm.end();
            drm.begin(abi::GpuCmdOp::kPipeBlit);
            drm.put(dst_handle, 0u, 0u, dst_x + loc_cx, dst_y + loc_cy, loc_cw, loc_ch,
                    cs_dst_tex_, 0u, 0u, loc_cx, loc_cy, loc_cw, loc_ch, static_cast<uint32_t>(abi::PipeFilter::kNearest));
            drm.end();
            return true;
        }

        FilterParams fp = make_filter_params(spec_, src_w, src_h, dst_w, dst_h,
                                             clip_x, clip_y, clip_w, clip_h, dst_x, dst_y, src_w, src_h);
        if (use_mask_) {
            if (!ensure_mask(drm, src_w, src_h, dst_w, dst_h)) return false;
            fp.tex_w = static_cast<float>(dst_w) / static_cast<float>(mask_w_);
            fp.tex_h = static_cast<float>(dst_h) / static_cast<float>(mask_h_);
        } else if (!spec_.has_params && (spec_.kind == FilterKind::CustomGlsl || spec_.kind == FilterKind::CustomSpirv)) {
            fp.p3 = static_cast<float>(frame_index);
        }
        if (drm.room() < 256u && drm.submit() != 0) return false;

        if (!pipe_bound_) {
            drm.begin(abi::GpuCmdOp::kPipeBindShaders);
            drm.put(vs_id_, fs_id_);
            drm.end();
            drm.begin(abi::GpuCmdOp::kPipeSetBlend);
            drm.put(0u, 0u,
                    static_cast<uint32_t>(abi::PipeBlendFactor::kOne), static_cast<uint32_t>(abi::PipeBlendFactor::kZero),
                    static_cast<uint32_t>(abi::PipeBlendEq::kAdd),
                    static_cast<uint32_t>(abi::PipeBlendFactor::kOne), static_cast<uint32_t>(abi::PipeBlendFactor::kZero),
                    static_cast<uint32_t>(abi::PipeBlendEq::kAdd), 0xFu);
            drm.end();
            drm.begin(abi::GpuCmdOp::kPipeSetDepthStencil);
            drm.put(0u, static_cast<uint32_t>(abi::PipeCompare::kAlways),
                    0u, 0u, 0u, 0u, 0u, 0u, 0u,
                    0u, 0u, 0u, 0u, 0u, 0u, 0u);
            drm.end();
            drm.begin(abi::GpuCmdOp::kPipeSetRaster);
            drm.put(abi::kPipeRsFrontCcw, static_cast<uint32_t>(abi::PipeCull::kNone),
                    static_cast<uint32_t>(abi::PipePolyMode::kFill), static_cast<uint32_t>(abi::PipePolyMode::kFill),
                    f32(0.0f), f32(0.0f), f32(0.0f), f32(1.0f), f32(1.0f), 0u);
            drm.end();
            drm.begin(abi::GpuCmdOp::kPipeSetVertexAttribs);
            drm.put(0u);
            drm.end();
            pipe_bound_ = true;
        }
        drm.begin(abi::GpuCmdOp::kPipeSetTargets);
        drm.put(1u, abi::kPipeNone, 0u, 0u, dst_handle, 0u, 0u);
        drm.end();
        drm.begin(abi::GpuCmdOp::kPipeSetViewport);
        drm.put(f32(static_cast<float>(dst_x)), f32(static_cast<float>(dst_y)),
                f32(static_cast<float>(dst_w)), f32(static_cast<float>(dst_h)),
                f32(0.0f), f32(1.0f));
        drm.end();
        drm.begin(abi::GpuCmdOp::kPipeSetScissor);
        drm.put(1u, clip_x, clip_y, clip_w, clip_h);
        drm.end();
        if (clear_dst && (drm.caps & abi::kDrmCapPipeHw) != 0) {
            drm.begin(abi::GpuCmdOp::kPipeClear);
            drm.put(abi::kPipeClearColor, f32(0.0f), f32(0.0f), f32(0.0f), f32(1.0f), f32(1.0f), 0u);
            drm.end();
        }
        put_cb(0u, 0u, fp);
        if (!use_mask_) {
            put_cb(0u, 1u, fp);
            put_cb(1u, 0u, fp);
            put_cb(1u, 1u, fp);
        }
        put_tex_sampler(1u);
        if (use_mask_) {
            const uint32_t swz = static_cast<uint32_t>(abi::kPipeSwzR) |
                                 (static_cast<uint32_t>(abi::kPipeSwzG) << 8) |
                                 (static_cast<uint32_t>(abi::kPipeSwzB) << 16) |
                                 (static_cast<uint32_t>(abi::kPipeSwzA) << 24);
            drm.begin(abi::GpuCmdOp::kPipeSetTexture);
            drm.put(1u, 1u, mask_tex_, static_cast<uint32_t>(abi::PipeTexTarget::k2D), swz, 0u, 0u);
            drm.end();
            const uint32_t near = static_cast<uint32_t>(abi::PipeFilter::kNearest);
            const uint32_t wrap_x = static_cast<uint32_t>(mask_w_ < dst_w ? abi::PipeWrap::kRepeat : abi::PipeWrap::kClampToEdge);
            const uint32_t wrap_y = static_cast<uint32_t>(abi::PipeWrap::kClampToEdge);
            drm.begin(abi::GpuCmdOp::kPipeSetSampler);
            drm.put(1u, 1u, wrap_x, wrap_y, wrap_y, near, near, static_cast<uint32_t>(abi::PipeMipFilter::kNone),
                    f32(0.0f), f32(0.0f), f32(0.0f), 1u, abi::kPipeNone,
                    f32(0.0f), f32(0.0f), f32(0.0f), f32(1.0f));
            drm.end();
        }
        drm.begin(abi::GpuCmdOp::kPipeDraw);
        drm.put(static_cast<uint32_t>(abi::PipePrim::kTriangles), 0u, 3u, 1u, 0u);
        drm.end();
        return true;
    }

private:
    bool ensure_mask(usr::Drm2d& drm, uint32_t src_w, uint32_t src_h, uint32_t dst_w, uint32_t dst_h) {
        if (mask_tex_ && mask_src_w_ == src_w && mask_src_h_ == src_h &&
            mask_dst_w_ == dst_w && mask_dst_h_ == dst_h) {
            return true;
        }
        uint32_t mw = 0u, mh = 0u;
        filter_mask_dims(spec_.kind, src_w, dst_w, dst_h, mw, mh);
        if (!mw || !mh) return false;
        if (!mask_tex_ || mask_w_ != mw || mask_h_ != mh) {
            if (mask_tex_) { drm.destroy(mask_tex_); mask_tex_ = 0; }
            abi::DrmReq q{};
            q.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
            q.flags = abi::kGemFlagTexture | abi::kGemFlagVram;
            q.width = mw;
            q.height = mh;
            q.fmt = static_cast<uint32_t>(abi::PipeFmt::kB8G8R8A8Unorm);
            q.levels = 1u;
            q.depth = 1u;
            q.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
            q.x = abi::kTexUseSampled;
            abi::DrmResp r{};
            if (drm.call(q, r) != 0 || !r.handle) {
                q.flags = abi::kGemFlagTexture;
                if (drm.call(q, r) != 0 || !r.handle) return false;
            }
            mask_tex_ = r.handle;
            mask_w_ = mw;
            mask_h_ = mh;
        }
        std::vector<uint32_t> pixels(size_t{mw} * mh);
        build_filter_mask_bgra8(spec_, src_w, src_h, dst_w, dst_h, mw, mh, pixels.data());
        if (!drm.write(mask_tex_, abi::Fmt2d::kXrgb8888, 0u, 0u, mw, mh, pixels.data(), mw * 4u)) return false;
        mask_src_w_ = src_w;
        mask_src_h_ = src_h;
        mask_dst_w_ = dst_w;
        mask_dst_h_ = dst_h;
        return true;
    }
    bool ensure_cs_dst(usr::Drm2d& drm, uint32_t w, uint32_t h) {
        if (cs_dst_tex_ && cs_dst_w_ == w && cs_dst_h_ == h) return true;
        if (cs_dst_tex_) { drm.destroy(cs_dst_tex_); cs_dst_tex_ = 0; }
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
        q.flags = abi::kGemFlagTexture | abi::kGemFlagVram;
        q.width = w;
        q.height = h;
        q.fmt = static_cast<uint32_t>(abi::PipeFmt::kB8G8R8A8Unorm);
        q.levels = 1u;
        q.depth = 1u;
        q.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
        q.x = abi::kTexUseStorage | abi::kTexUseSampled;
        abi::DrmResp r{};
        if (drm.call(q, r) != 0 || !r.handle) {
            q.flags = abi::kGemFlagTexture;
            if (drm.call(q, r) != 0 || !r.handle) return false;
        }
        cs_dst_tex_ = r.handle;
        cs_dst_w_ = w;
        cs_dst_h_ = h;
        return true;
    }

    FilterSpec   spec_{};
    uint32_t     vs_id_ = 0, fs_id_ = 0, cs_id_ = 0;
    uint32_t     src_tex_ = 0, src_w_ = 0, src_h_ = 0;
    uint32_t     mask_tex_ = 0, mask_w_ = 0, mask_h_ = 0;
    uint32_t     mask_src_w_ = 0, mask_src_h_ = 0, mask_dst_w_ = 0, mask_dst_h_ = 0;
    abi::PipeFmt src_fmt_ = abi::PipeFmt::kNone;
    uint32_t     cs_dst_tex_ = 0, cs_dst_w_ = 0, cs_dst_h_ = 0;
    uint32_t     local_x_ = 8, local_y_ = 8;
    bool         is_compute_ = false;
    bool         use_mask_ = false;
    bool         pipe_bound_ = false;
    bool         ready_ = false;
    std::string  err_;
};

} // namespace media
#endif
