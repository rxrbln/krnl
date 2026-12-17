// Extension string: each extension with what the device needs for it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/shader/glsl.h"

namespace glint {

namespace {

// Requirements besides the programmable pipeline (kGlsl)
enum Need : uint8_t { kNone, kGlsl, kCube, kQuery, kNpot, kShadow, kTex3d, kInstancing, kIndepBlend, kIndepEnable, kDualSrc, kDepthClamp, kDepthFloat, kColorFloat, kSrgb, kPackedFloat, kTexArray,
                      kInteger, kXfb, kTexLod, kRgtc, kSamples, kNormWide, kTexMs, kCubeFaces, kTexBuffer, kTimer, kCompat, kGather, kCubeArray, kRgb10Ui, kAniso, kImgRaw, kImgCopy, kTexView, kEnhanced, kDrawParams, kSampleShading, kViewports, kVertexLayer, kVertexView, kBptc, kCull, kStencilTex, kNoAttach, kSsbo, kCounters, kImages, kCompute, kTess, kGpuShader5, kSubroutine, kMirrorClamp, kTexBufferRgb, kPrecision, kEs3, kEs31, kFineDeriv, kTargetReads, kStats };

struct Ext {
    const char* name;
    Need        need;
    bool        compat = false; // not in core profiles (as Mesa's extension table)
};

constexpr Ext kExts[] = {
    // First the ones old games look for: they copy only the start of the string
    {"GL_ARB_multitexture", kNone, true},
    {"GL_ARB_texture_compression", kGlsl, true},
    {"GL_EXT_texture_compression_s3tc", kGlsl},
    {"GL_EXT_texture_filter_anisotropic", kAniso},
    {"GL_ARB_texture_env_add", kNone, true},
    {"GL_EXT_texture_env_add", kNone, true},
    {"GL_ARB_copy_buffer", kNone},
    {"GL_ARB_map_buffer_alignment", kNone},
    {"GL_ARB_map_buffer_range", kNone},
    {"GL_ARB_pixel_buffer_object", kNone},
    {"GL_ARB_texture_env_combine", kNone, true},
    {"GL_ARB_texture_env_crossbar", kNone, true},
    {"GL_ARB_texture_mirrored_repeat", kNone, true},
    {"GL_ARB_texture_compression_rgtc", kRgtc},
    {"GL_ARB_texture_rg", kNone},
    {"GL_ARB_texture_barrier", kTargetReads},
    {"GL_NV_texture_barrier", kTargetReads},
    {"GL_ARB_texture_rgb10_a2ui", kRgb10Ui},
    {"GL_ARB_texture_multisample", kTexMs},
    {"GL_ARB_texture_cube_map_array", kCubeArray},
    {"GL_ARB_texture_gather", kGather},
    {"GL_ARB_texture_query_levels", kInteger},
    {"GL_ARB_texture_query_lod", kGather},
    {"GL_ARB_texture_storage_multisample", kTexMs},
    {"GL_ARB_vertex_array_object", kNone},
    {"GL_ARB_vertex_buffer_object", kNone},
    {"GL_ARB_window_pos", kNone, true},
    {"GL_APPLE_vertex_array_object", kNone, true},
    {"GL_EXT_blend_func_separate", kNone, true},
    {"GL_EXT_framebuffer_object", kNone},
    {"GL_EXT_pixel_buffer_object", kNone},
    {"GL_EXT_secondary_color", kNone, true},
    {"GL_EXT_vertex_array", kNone, true},
    {"GL_SGIS_generate_mipmap", kNone, true},
    {"GL_ARB_ES2_compatibility", kGlsl},
    {"GL_ARB_ES3_compatibility", kEs3},
    {"GL_ARB_ES3_1_compatibility", kEs31},
    {"GL_ARB_pipeline_statistics_query", kStats},
    {"GL_ARB_arrays_of_arrays", kGlsl},
    {"GL_ARB_base_instance", kInstancing},
    {"GL_ARB_blend_func_extended", kDualSrc},
    {"GL_ARB_buffer_storage", kGlsl},
    {"GL_ARB_clear_buffer_object", kGlsl},
    {"GL_ARB_clear_texture", kImgRaw},
    {"GL_ARB_clip_control", kGlsl},
    {"GL_ARB_color_buffer_float", kColorFloat},
    {"GL_ARB_compatibility", kCompat},
    {"GL_ARB_compressed_texture_pixel_storage", kGlsl},
    {"GL_ARB_conditional_render_inverted", kQuery},
    {"GL_ARB_conservative_depth", kInteger},
    {"GL_AMD_conservative_depth", kInteger},
    {"GL_ARB_copy_image", kImgCopy},
    {"GL_ARB_cull_distance", kCull},
    {"GL_KHR_robustness", kGlsl},
    {"GL_ARB_robustness", kGlsl},
    {"GL_KHR_debug", kNone},
    {"GL_KHR_context_flush_control", kNone},
    {"GL_KHR_no_error", kNone},
    {"GL_ARB_debug_output", kNone},
    {"GL_ARB_depth_buffer_float", kDepthFloat},
    {"GL_ARB_depth_clamp", kDepthClamp},
    {"GL_ARB_depth_texture", kShadow, true},
    {"GL_ARB_draw_buffers", kGlsl},
    {"GL_ARB_draw_buffers_blend", kIndepBlend},
    {"GL_ARB_draw_elements_base_vertex", kNone},
    {"GL_ARB_draw_indirect", kInstancing},
    {"GL_ARB_draw_instanced", kInstancing},
    {"GL_ARB_derivative_control", kFineDeriv},
    {"GL_ARB_direct_state_access", kXfb},
    {"GL_ARB_enhanced_layouts", kEnhanced},
    {"GL_ARB_explicit_attrib_location", kGlsl},
    {"GL_ARB_explicit_uniform_location", kGlsl},
    {"GL_ARB_fragment_coord_conventions", kGlsl},
    {"GL_ARB_fragment_program", kGlsl, true},
    {"GL_ARB_fragment_program_shadow", kGlsl, true},
    {"GL_ARB_fragment_shader", kGlsl},
    {"GL_ARB_framebuffer_object", kGlsl},
    {"GL_ARB_framebuffer_sRGB", kSrgb},
    {"GL_ARB_get_texture_sub_image", kGlsl},
    {"GL_ARB_half_float_pixel", kColorFloat},
    {"GL_ARB_half_float_vertex", kGlsl},
    {"GL_ARB_instanced_arrays", kInstancing},
    {"GL_ARB_indirect_parameters", kInstancing},
    {"GL_ARB_internalformat_query", kGlsl},
    {"GL_ARB_internalformat_query2", kGlsl},
    {"GL_ARB_invalidate_subdata", kGlsl},
    {"GL_ARB_multi_draw_indirect", kInstancing},
    {"GL_ARB_occlusion_query", kQuery, true},
    {"GL_ARB_occlusion_query2", kQuery},
    {"GL_NV_conditional_render", kQuery},
    {"GL_ARB_point_parameters", kGlsl, true},
    {"GL_ARB_point_sprite", kGlsl},
    {"GL_ARB_polygon_offset_clamp", kGlsl},
    {"GL_EXT_polygon_offset_clamp", kGlsl},
    {"GL_ARB_provoking_vertex", kGlsl},
    {"GL_ARB_get_program_binary", kGlsl},
    {"GL_ARB_multi_bind", kGlsl},
    {"GL_ARB_program_interface_query", kGlsl},
    {"GL_ARB_query_buffer_object", kGlsl},
    {"GL_AMD_vertex_shader_layer", kVertexLayer},
    {"GL_AMD_vertex_shader_viewport_index", kVertexView},
    {"GL_ARB_fragment_layer_viewport", kViewports},
    {"GL_ARB_sample_shading", kSampleShading},
    {"GL_ARB_sampler_objects", kGlsl},
    {"GL_ARB_shader_draw_parameters", kDrawParams},
    {"GL_ARB_shader_objects", kGlsl},
    {"GL_ARB_shading_language_100", kGlsl, true},
    {"GL_ARB_separate_shader_objects", kGlsl},
    {"GL_ARB_compute_shader", kCompute},
    {"GL_ARB_tessellation_shader", kTess},
    {"GL_ARB_gpu_shader5", kGpuShader5},
    {"GL_ARB_shader_subroutine", kSubroutine},
    {"GL_ARB_shader_atomic_counter_ops", kCounters},
    {"GL_ARB_shader_atomic_counters", kCounters},
    {"GL_ARB_shader_image_load_store", kImages},
    {"GL_ARB_shader_image_size", kImages},
    {"GL_ARB_shader_precision", kPrecision},
    {"GL_ARB_shader_group_vote", kInteger},
    {"GL_ARB_shader_texture_image_samples", kTexMs},
    {"GL_ARB_shader_storage_buffer_object", kSsbo},
    {"GL_ARB_shader_bit_encoding", kInteger},
    {"GL_ARB_shading_language_420pack", kInteger},
    {"GL_ARB_shading_language_packing", kInteger},
    {"GL_ARB_shader_texture_lod", kTexLod},
    {"GL_ARB_seamless_cube_map", kCubeFaces},
    {"GL_ARB_shadow", kShadow, true},
    {"GL_ARB_stencil_texturing", kStencilTex},
    {"GL_ARB_framebuffer_no_attachments", kNoAttach},
    {"GL_ARB_sync", kNone},
    {"GL_ARB_texture_compression_bptc", kBptc},
    {"GL_ARB_viewport_array", kViewports},
    {"GL_ARB_texture_buffer_object", kTexBuffer},
    {"GL_ARB_texture_buffer_object_rgb32", kTexBufferRgb},
    {"GL_ARB_texture_buffer_range", kTexBuffer},
    {"GL_ARB_texture_cube_map", kCube, true},
    {"GL_ARB_texture_float", kColorFloat},
    {"GL_ARB_texture_mirror_clamp_to_edge", kMirrorClamp},
    {"GL_ARB_texture_non_power_of_two", kNpot},
    {"GL_ARB_texture_rectangle", kGlsl},
    {"GL_ARB_texture_stencil8", kStencilTex},
    {"GL_ARB_texture_storage", kGlsl},
    {"GL_ARB_texture_swizzle", kGlsl},
    {"GL_ARB_texture_view", kTexView},
    {"GL_ARB_transform_feedback2", kXfb},
    {"GL_ARB_transform_feedback3", kXfb},
    {"GL_ARB_transform_feedback_instanced", kXfb},
    {"GL_ARB_transform_feedback_overflow_query", kXfb},
    {"GL_ARB_uniform_buffer_object", kGlsl},
    {"GL_ARB_vertex_attrib_binding", kGlsl},
    {"GL_ARB_vertex_program", kGlsl, true},
    {"GL_ARB_vertex_shader", kGlsl},
    {"GL_ARB_vertex_type_10f_11f_11f_rev", kGlsl},
    {"GL_ARB_vertex_type_2_10_10_10_rev", kGlsl},
    {"GL_EXT_abgr", kNone},
    {"GL_EXT_blend_color", kGlsl, true},
    {"GL_EXT_blend_equation_separate", kGlsl},
    {"GL_EXT_blend_minmax", kGlsl, true},
    {"GL_EXT_blend_subtract", kGlsl, true},
    {"GL_EXT_draw_buffers2", kIndepEnable},
    {"GL_EXT_draw_instanced", kInstancing},
    {"GL_EXT_fog_coord", kGlsl, true},
    {"GL_EXT_framebuffer_blit", kGlsl},
    {"GL_EXT_framebuffer_multisample", kSamples},
    {"GL_EXT_framebuffer_sRGB", kSrgb},
    {"GL_EXT_gpu_shader4", kInteger},
    {"GL_EXT_packed_depth_stencil", kGlsl},
    {"GL_EXT_packed_float", kPackedFloat},
    {"GL_EXT_provoking_vertex", kGlsl},
    {"GL_EXT_shadow_funcs", kShadow, true},
    {"GL_EXT_stencil_wrap", kGlsl, true},
    {"GL_EXT_texture3D", kTex3d, true},
    {"GL_EXT_texture_compression_rgtc", kRgtc},
    {"GL_EXT_texture_array", kTexArray},
    {"GL_EXT_texture_cube_map", kCube, true},
    {"GL_EXT_texture_integer", kInteger},
    {"GL_ARB_texture_filter_anisotropic", kAniso},
    {"GL_EXT_texture_lod_bias", kGlsl, true},
    {"GL_EXT_texture_rectangle", kGlsl, true},
    {"GL_EXT_texture_sRGB", kSrgb},
    {"GL_EXT_texture_sRGB_decode", kSrgb},
    {"GL_EXT_texture_shared_exponent", kPackedFloat},
    {"GL_EXT_texture_snorm", kNormWide},
    {"GL_EXT_texture_swizzle", kGlsl},
    {"GL_EXT_timer_query", kTimer},
    {"GL_ARB_timer_query", kTimer},
    {"GL_EXT_transform_feedback", kXfb},
    {"GL_EXT_vertex_array_bgra", kGlsl},
    {"GL_NV_primitive_restart", kGlsl, true},
    {"GL_NV_half_float", kNone, true},
    {"GL_NV_texture_rectangle", kGlsl, true},
    {"GL_OES_read_format", kGlsl, true},
};

bool has(Need n) {
    const GlContext& g = ctx();
    if (n == kNone) return true;
    if (!g.glsl) return false;
    const uint32_t f = g.pipe_caps.features;
    switch (n) {
    case kCube: return max_cube_size() != 0u;
    case kQuery: return query_counter_bits() != 0u;
    case kTimer: return query_timer_bits() != 0u;
    case kNpot: return f & abi::kPipeFeatNpot;
    case kShadow: return f & abi::kPipeFeatShadow;
    case kTex3d: return f & abi::kPipeFeatTex3d;
    case kInstancing: return f & abi::kPipeFeatInstancing;
    case kIndepBlend: return f & abi::kPipeFeatIndepBlend;
    case kDualSrc: return max_dual_source(g);
    case kIndepEnable: return f & (abi::kPipeFeatIndepBlend | abi::kPipeFeatIndepEnable);
    case kDepthClamp: return f & abi::kPipeFeatDepthClamp;
    case kDepthFloat: return f & abi::kPipeFeatDepthFloat;
    case kPackedFloat: return packed_float_ok();
    case kInteger: return integer_ok();
    case kXfb: return xfb_ok();
    case kRgtc: return rgtc_ok();
    case kNormWide: return norm_wide_ok();
    case kSamples: return max_samples(g) != 0u;
    case kTexMs: return tex_ms_ok();
    case kGather: return gather_ok();
    case kCubeArray: return cube_array_ok();
    case kRgb10Ui: return rgb10_a2ui_ok();
    case kAniso: return max_aniso() != 0u;
    case kImgRaw: return raw_images_ok();
    case kImgCopy: return classes_ok();
    case kTexView: return view_ok();
    case kDrawParams: return (f & abi::kPipeFeatInstancing) && tex_buffer_ok();
    case kSampleShading: return sample_shading_ok();
    case kViewports: return viewports_ok();
    case kBptc: return bptc_ok();
    case kCull: return cull_distance_ok();
    case kStencilTex: return stencil_tex_ok();
    case kNoAttach: return no_attach_ok();
    case kSsbo: return ssbo_ok();
    case kCounters: return counters_ok();
    case kImages: return images_ok();
    case kCompute: return compute_ok();
    case kTess: return tess_ok();
    case kGpuShader5: return gs5_ok();
    case kSubroutine: return subroutine_ok();
    case kFineDeriv: return glsl_options().derivative_control;
    case kTargetReads: return g.pipe_caps.features2 & abi::kPipeFeat2TargetReads;
    case kEs3: return es3_ok();
    case kEs31: return es31_ok();
    case kStats: return stats_ok();
    case kPrecision: return g.pipe_caps.features2 & abi::kPipeFeat2ShaderPrecision;
    case kMirrorClamp: return mirror_clamp_ok();
    case kTexBufferRgb: return tex_buffer_rgb_ok();
    case kVertexLayer: return vertex_layer_ok();
    case kVertexView: return vertex_layer_ok() && viewports_ok();
    case kEnhanced: return enhanced_ok();
    case kTexBuffer: return tex_buffer_ok();
    case kCompat: return !ctx().core && gl31();
    case kCubeFaces: return f & abi::kPipeFeatCubeFaces;
    case kTexLod: return f & abi::kPipeFeatInteger;
    case kTexArray: return max_tex_layers() != 0u;
    case kSrgb: return f & abi::kPipeFeatSrgb;
    case kColorFloat: return (f & abi::kPipeFeatTexFloat) && (f & abi::kPipeFeatRtFloat);
    default: return true;
    }
}

bool listed(const Ext& e) { return has(e.need) && !(e.compat && ctx().core); }

} // namespace

bool mirror_clamp_ok() { return ctx().glsl && (ctx().pipe_caps.features2 & abi::kPipeFeat2MirrorClamp); }
uint32_t max_aniso() { return ctx().glsl && ctx().pipe_caps.max_aniso >= 2u ? ctx().pipe_caps.max_aniso : 0u; }

uint32_t extension_count() {
    uint32_t n = 0;
    if (hw_fixed(ctx())) {
        while (fixed_extension(n)) ++n;
        return n;
    }
    for (const Ext& e : kExts) n += listed(e);
    return n;
}

const char* extension_name(uint32_t i) {
    if (hw_fixed(ctx())) return fixed_extension(i);
    for (const Ext& e : kExts)
        if (listed(e) && i-- == 0u) return e.name;
    return nullptr;
}

bool gl30() {
    constexpr Need kNeeds[] = {kQuery, kIndepEnable, kDepthFloat, kColorFloat, kSrgb, kPackedFloat, kTexArray, kInteger, kXfb,
                               kTexLod, kRgtc, kNpot, kTex3d, kCube, kShadow};
    for (Need n : kNeeds)
        if (!has(n)) return false;
    return glsl_max_version() >= 130u && max_samples(ctx()) >= 4u;
}

// Copy buffer and rectangle textures come with every pipe
bool gl31() {
    return gl30() && has(kInstancing) && has(kNormWide) && has(kTexBuffer) && ubo_ok() && restart_ok() && glsl_max_version() >= 140u;
}

bool gl32() {
    return gl31() && gs_ok() && fbo_direct(ctx()) && has(kDepthClamp) && has(kTexMs) && has(Need::kCubeFaces) && glsl_max_version() >= 150u;
}

// Sampler objects, texture swizzles and the packed vertex formats come with every pipe
bool gl33() { return gl32() && has(kDualSrc) && has(kRgb10Ui) && has(kTimer) && has(kQuery) && glsl_max_version() >= 330u; }

// GLSL ES 3.00 and the ETC2 formats on top of OpenGL 3.3
bool es3_ok() { return gl33() && etc2_ok() && glsl_options().max_es >= 300; }
bool stats_ok() { return (ctx().pipe_caps.features2 & abi::kPipeFeat2PipelineStats) && gl30(); }
bool es31_ok() { return es3_ok() && glsl_options().max_es >= 310; }

const char* extension_string() {
    DynArray<char>& s = ctx().extensions;
    if (s.count) return s.data;
    for (uint32_t i = 0; const char* name = extension_name(i); ++i) {
        const size_t at = s.count;
        size_t n = 0;
        while (name[n]) ++n;
        if (!s.resize(at + n + 1u)) return s.release(), "";
        if (at) s[at - 1u] = ' '; // over the previous terminator
        __builtin_memcpy(s.data + at, name, n + 1u);
    }
    return s.data;
}

} // namespace glint
