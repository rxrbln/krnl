// Extensions with what the device needs for each, and the versions of OpenGL that are made of them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/shader/glsl.h"

namespace glint {

namespace {

// Requirements besides the programmable pipeline (kGlsl)
enum Need : uint8_t { kNone, kGlsl, kCube, kQuery, kNpot, kShadow, kTex3d, kInstancing, kIndepBlend, kIndepEnable, kDualSrc, kDepthClamp, kDepthFloat, kColorFloat, kSrgb, kPackedFloat, kTexArray,
                      kInteger, kXfb, kTexLod, kRgtc, kSamples, kNormWide, kTexMs, kCubeFaces, kTexBuffer, kTimer, kCompat, kGather, kCubeArray, kRgb10Ui, kAniso, kImgRaw, kImgCopy, kTexView, kEnhanced, kDrawParams, kSampleShading, kViewports, kVertexLayer, kVertexView, kBptc, kCull, kStencilTex, kNoAttach, kSsbo, kCounters, kImages, kCompute, kTess, kGpuShader5, kSubroutine, kMirrorClamp, kTexBufferRgb, kPrecision, kEs3, kEs31, kFineDeriv, kTargetReads, kStats, kFp64, kAttrib64, kSpirv };

struct Ext {
    const char* name;
    Need        need;
    bool        compat = false; // not in core profiles (as Mesa's extension table)
};

constexpr Ext kExts[] = {
    // First the ones old games look for: they copy only the start of the string
    {"GL_ARB_multitexture", kNone, true},
    {"GL_EXT_compiled_vertex_array", kNone, true},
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
    {"GL_ARB_robust_buffer_access_behavior", kGlsl}, // gpu-srv checks the bounds for every context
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
    {"GL_ARB_gl_spirv", kSpirv},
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
    {"GL_ARB_gpu_shader_fp64", kFp64},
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
    {"GL_ARB_spirv_extensions", kSpirv},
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
    {"GL_ARB_vertex_attrib_64bit", kAttrib64},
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
    case kFp64: return fp64_ok();
    case kAttrib64: return attrib64_ok();
    case kSubroutine: return subroutine_ok();
    case kFineDeriv: return glsl_options().derivative_control;
    case kTargetReads: return g.pipe_caps.features2 & abi::kPipeFeat2TargetReads;
    case kEs3: return es3_ok();
    case kEs31: return es31_ok();
    case kStats: return stats_ok();
    case kSpirv: return spirv_ok();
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

consteval Need need_of(const char* name) {
    for (const Ext& e : kExts) {
        uint32_t i = 0;
        while (name[i] && name[i] == e.name[i]) ++i;
        if (name[i] == e.name[i]) return e.need;
    }
    __builtin_unreachable(); // not in kExts: an error when evaluated by the compiler
}

// What a version adds: the extensions of the "New Features" lists of the core profile specifications of OpenGL 3.3 to
// 4.6, as far as they need something of the device. GL_ARB_shader_precision is missing in 4.1 on purpose:
// docs/gpu-3d-interface.md, "Versions"
struct Part {
    uint8_t version;
    Need    need;
    consteval Part(uint8_t v, const char* ext) : version(v), need(need_of(ext)) {}
};
constexpr Part kParts[] = {
    {30, "GL_EXT_gpu_shader4"}, {30, "GL_NV_conditional_render"}, {30, "GL_ARB_color_buffer_float"}, {30, "GL_ARB_depth_buffer_float"},
    {30, "GL_ARB_texture_float"}, {30, "GL_EXT_packed_float"}, {30, "GL_EXT_texture_shared_exponent"}, {30, "GL_EXT_framebuffer_object"},
    {30, "GL_ARB_half_float_pixel"}, {30, "GL_EXT_framebuffer_multisample"}, {30, "GL_EXT_framebuffer_blit"}, {30, "GL_EXT_texture_integer"},
    {30, "GL_EXT_texture_array"}, {30, "GL_EXT_packed_depth_stencil"}, {30, "GL_EXT_draw_buffers2"}, {30, "GL_EXT_texture_compression_rgtc"},
    {30, "GL_EXT_transform_feedback"}, {30, "GL_EXT_framebuffer_sRGB"}, {30, "GL_ARB_shader_texture_lod"},
    {30, "GL_ARB_texture_non_power_of_two"}, {30, "GL_EXT_texture3D"}, {30, "GL_ARB_texture_cube_map"}, {30, "GL_ARB_shadow"}, // of 1.2 to 2.0
    {31, "GL_ARB_draw_instanced"}, {31, "GL_ARB_texture_buffer_object"}, {31, "GL_ARB_texture_rectangle"}, {31, "GL_ARB_uniform_buffer_object"},
    {31, "GL_EXT_texture_snorm"},
    {32, "GL_ARB_fragment_coord_conventions"}, {32, "GL_ARB_provoking_vertex"}, {32, "GL_ARB_seamless_cube_map"}, {32, "GL_ARB_texture_multisample"},
    {32, "GL_ARB_depth_clamp"},
    {33, "GL_ARB_shader_bit_encoding"}, {33, "GL_ARB_blend_func_extended"}, {33, "GL_ARB_explicit_attrib_location"}, {33, "GL_ARB_occlusion_query2"},
    {33, "GL_ARB_sampler_objects"}, {33, "GL_ARB_texture_rgb10_a2ui"}, {33, "GL_ARB_texture_swizzle"}, {33, "GL_ARB_timer_query"},
    {33, "GL_ARB_instanced_arrays"}, {33, "GL_ARB_vertex_type_2_10_10_10_rev"},
    {40, "GL_ARB_texture_query_lod"}, {40, "GL_ARB_draw_buffers_blend"}, {40, "GL_ARB_draw_indirect"}, {40, "GL_ARB_gpu_shader5"},
    {40, "GL_ARB_gpu_shader_fp64"}, {40, "GL_ARB_sample_shading"}, {40, "GL_ARB_shader_subroutine"}, {40, "GL_ARB_tessellation_shader"},
    {40, "GL_ARB_texture_buffer_object_rgb32"}, {40, "GL_ARB_texture_cube_map_array"}, {40, "GL_ARB_texture_gather"},
    {40, "GL_ARB_transform_feedback2"}, {40, "GL_ARB_transform_feedback3"},
    {41, "GL_ARB_ES2_compatibility"}, {41, "GL_ARB_get_program_binary"}, {41, "GL_ARB_separate_shader_objects"}, {41, "GL_ARB_vertex_attrib_64bit"},
    {41, "GL_ARB_viewport_array"},
    {42, "GL_ARB_texture_compression_bptc"}, {42, "GL_ARB_compressed_texture_pixel_storage"}, {42, "GL_ARB_shader_atomic_counters"},
    {42, "GL_ARB_texture_storage"}, {42, "GL_ARB_transform_feedback_instanced"}, {42, "GL_ARB_base_instance"}, {42, "GL_ARB_shader_image_load_store"},
    {42, "GL_ARB_conservative_depth"}, {42, "GL_ARB_shading_language_420pack"}, {42, "GL_ARB_internalformat_query"}, {42, "GL_ARB_map_buffer_alignment"},
    {42, "GL_ARB_shading_language_packing"},
    {43, "GL_ARB_arrays_of_arrays"}, {43, "GL_ARB_ES3_compatibility"}, {43, "GL_ARB_clear_buffer_object"}, {43, "GL_ARB_compute_shader"},
    {43, "GL_ARB_copy_image"}, {43, "GL_KHR_debug"}, {43, "GL_ARB_explicit_uniform_location"}, {43, "GL_ARB_fragment_layer_viewport"},
    {43, "GL_ARB_framebuffer_no_attachments"}, {43, "GL_ARB_internalformat_query2"}, {43, "GL_ARB_invalidate_subdata"}, {43, "GL_ARB_multi_draw_indirect"},
    {43, "GL_ARB_program_interface_query"}, {43, "GL_ARB_robust_buffer_access_behavior"}, {43, "GL_ARB_shader_image_size"},
    {43, "GL_ARB_shader_storage_buffer_object"}, {43, "GL_ARB_stencil_texturing"}, {43, "GL_ARB_texture_buffer_range"}, {43, "GL_ARB_texture_query_levels"},
    {43, "GL_ARB_texture_storage_multisample"}, {43, "GL_ARB_texture_view"}, {43, "GL_ARB_vertex_attrib_binding"},
    {44, "GL_ARB_buffer_storage"}, {44, "GL_ARB_clear_texture"}, {44, "GL_ARB_enhanced_layouts"}, {44, "GL_ARB_multi_bind"},
    {44, "GL_ARB_query_buffer_object"}, {44, "GL_ARB_texture_mirror_clamp_to_edge"}, {44, "GL_ARB_texture_stencil8"}, {44, "GL_ARB_vertex_type_10f_11f_11f_rev"},
    {45, "GL_ARB_clip_control"}, {45, "GL_ARB_cull_distance"}, {45, "GL_ARB_ES3_1_compatibility"}, {45, "GL_ARB_conditional_render_inverted"},
    {45, "GL_KHR_context_flush_control"}, {45, "GL_ARB_derivative_control"}, {45, "GL_ARB_direct_state_access"}, {45, "GL_ARB_get_texture_sub_image"},
    {45, "GL_KHR_robustness"}, {45, "GL_ARB_shader_texture_image_samples"}, {45, "GL_ARB_texture_barrier"},
    {46, "GL_ARB_indirect_parameters"}, {46, "GL_ARB_pipeline_statistics_query"}, {46, "GL_ARB_polygon_offset_clamp"}, {46, "GL_KHR_no_error"},
    {46, "GL_ARB_shader_atomic_counter_ops"}, {46, "GL_ARB_shader_draw_parameters"}, {46, "GL_ARB_shader_group_vote"}, {46, "GL_ARB_gl_spirv"},
    {46, "GL_ARB_spirv_extensions"}, {46, "GL_ARB_texture_filter_anisotropic"}, {46, "GL_ARB_transform_feedback_overflow_query"},
};

// Minimum values of the same specifications' tables "Implementation Dependent Values". A limit of a feature above that
// device and library cannot miss is left out; negative values are maxima.
struct Limit {
    uint8_t version;
    GLenum  pname;
    int32_t least;
};
constexpr Limit kLimits[] = {
    {30, GL_MAX_SAMPLES, 4}, {31, GL_MAX_VERTEX_TEXTURE_IMAGE_UNITS, 16}, {31, GL_MAX_TEXTURE_IMAGE_UNITS, 16}, {31, GL_MAX_TEXTURE_BUFFER_SIZE, 65536},
    {33, GL_MAX_TEXTURE_SIZE, 1024}, {33, GL_MAX_3D_TEXTURE_SIZE, 256}, {33, GL_MAX_CUBE_MAP_TEXTURE_SIZE, 1024}, {33, GL_MAX_ARRAY_TEXTURE_LAYERS, 256},
    {33, GL_MAX_RENDERBUFFER_SIZE, 1024}, {33, GL_MAX_DRAW_BUFFERS, 8}, {33, GL_MAX_COLOR_ATTACHMENTS, 8}, {33, GL_MAX_VERTEX_ATTRIBS, 16},
    {33, GL_MAX_GEOMETRY_TEXTURE_IMAGE_UNITS, 16}, {33, GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS, 48}, {33, GL_MAX_VERTEX_UNIFORM_COMPONENTS, 1024},
    {33, GL_MAX_VARYING_COMPONENTS, 60}, {33, GL_MAX_GEOMETRY_OUTPUT_VERTICES, 256}, {33, GL_MAX_GEOMETRY_TOTAL_OUTPUT_COMPONENTS, 1024},
    {33, GL_MAX_UNIFORM_BLOCK_SIZE, 16384}, {33, GL_MAX_VERTEX_UNIFORM_BLOCKS, 12}, {33, GL_MAX_COMBINED_UNIFORM_BLOCKS, 36},
    {33, GL_MAX_UNIFORM_BUFFER_BINDINGS, 36}, {33, GL_MAX_TRANSFORM_FEEDBACK_INTERLEAVED_COMPONENTS, 64},
    {40, GL_MAX_FRAGMENT_INPUT_COMPONENTS, 128}, // as 3.2 asks, but the G80 has fewer and runs everything else of 3.3
    {40, GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS, 80}, {40, GL_MAX_COMBINED_UNIFORM_BLOCKS, 60}, {40, GL_MAX_UNIFORM_BUFFER_BINDINGS, 60},
    {40, GL_MAX_PATCH_VERTICES, 32}, {40, GL_MAX_TESS_GEN_LEVEL, 64}, {40, GL_MAX_TESS_CONTROL_INPUT_COMPONENTS, 128},
    {40, GL_MAX_TESS_PATCH_COMPONENTS, 120}, {40, GL_MAX_TESS_CONTROL_TOTAL_OUTPUT_COMPONENTS, 4096}, {40, GL_MAX_GEOMETRY_SHADER_INVOCATIONS, 32},
    {40, GL_MAX_VERTEX_STREAMS, 4}, {40, GL_MIN_PROGRAM_TEXTURE_GATHER_OFFSET, -8}, {40, GL_MAX_PROGRAM_TEXTURE_GATHER_OFFSET, 7},
    {41, GL_MAX_TEXTURE_SIZE, 16384}, {41, GL_MAX_3D_TEXTURE_SIZE, 2048}, {41, GL_MAX_CUBE_MAP_TEXTURE_SIZE, 16384}, {41, GL_MAX_ARRAY_TEXTURE_LAYERS, 2048},
    {41, GL_MAX_RENDERBUFFER_SIZE, 16384}, {41, GL_MAX_VIEWPORTS, 16},
    {42, GL_MAX_FRAGMENT_ATOMIC_COUNTERS, 8}, {42, GL_MAX_IMAGE_UNITS, 8}, {42, GL_MAX_FRAGMENT_IMAGE_UNIFORMS, 8},
    {43, GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS, 96}, {43, GL_MAX_VERTEX_UNIFORM_BLOCKS, 14}, {43, GL_MAX_COMBINED_UNIFORM_BLOCKS, 70},
    {43, GL_MAX_UNIFORM_BUFFER_BINDINGS, 84}, {43, GL_MAX_COMPUTE_TEXTURE_IMAGE_UNITS, 16}, {43, GL_MAX_COMPUTE_ATOMIC_COUNTERS, 8},
    {43, GL_MAX_COMPUTE_WORK_GROUP_INVOCATIONS, 1024}, {43, GL_MAX_COMPUTE_SHARED_MEMORY_SIZE, 32768}, {43, GL_MAX_COMPUTE_SHADER_STORAGE_BLOCKS, 8},
    {43, GL_MAX_COMPUTE_IMAGE_UNIFORMS, 8}, {43, GL_MAX_FRAGMENT_SHADER_STORAGE_BLOCKS, 8}, {43, GL_MAX_SHADER_STORAGE_BLOCK_SIZE, 1 << 24},
    {43, GL_MAX_FRAMEBUFFER_WIDTH, 16384}, {43, GL_MAX_FRAMEBUFFER_LAYERS, 2048}, {43, GL_MAX_UNIFORM_LOCATIONS, 1024},
    {44, GL_MAX_VERTEX_ATTRIB_STRIDE, 2048},
    {45, GL_MAX_CULL_DISTANCES, 8}, {45, GL_MAX_COMBINED_CLIP_AND_CULL_DISTANCES, 8}, {45, GL_MAX_SHADER_STORAGE_BLOCK_SIZE, 1 << 27},
    {46, GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, 16},
};

bool meets(const Limit& l) {
    const ErrScope err;
    GLint v[16] = {};
    glGetIntegerv(l.pname, v);
    return err.ok() && (l.least < 0 ? v[0] <= l.least : v[0] >= l.least);
}

constexpr uint8_t kVersions[] = {30, 31, 32, 33, 40, 41, 42, 43, 44, 45, 46};

// Besides extensions and limits. GLSL from 4.00 on follows the version of OpenGL.
bool meets(uint32_t version) {
    for (const Part& p : kParts)
        if (p.version == version && !has(p.need)) return false;
    for (const Limit& l : kLimits)
        if (l.version == version && !meets(l)) return false;
    switch (version) {
    case 30: return glsl_max_version() >= 130u;
    case 31: return glsl_max_version() >= 140u;
    case 32: return glsl_max_version() >= 150u && fbo_direct(ctx()); // layers
    case 33: return glsl_max_version() >= 330u;
    default: return true;
    }
}

} // namespace

bool fp64_ok() { return has_glsl(ctx()) && glsl_options().fp64; }
bool attrib64_ok() { return has_glsl(ctx()) && glsl_options().vertex_attrib_64bit; }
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

// GLSL ES 3.00 and the ETC2 formats on top of OpenGL 3.3
bool es3_ok() { return gl33() && etc2_ok() && glsl_options().max_es >= 300; }
// SPIR-V needs explicit locations and integers, which OpenGL 3.3 has
bool spirv_ok() { return has_glsl(ctx()) && gl33(); }
bool stats_ok() { return (ctx().pipe_caps.features2 & abi::kPipeFeat2PipelineStats) && gl30(); }
bool es31_ok() { return es3_ok() && glsl_options().max_es >= 310; }

uint32_t device_version() {
    GlContext& g = ctx();
    if (hw_fixed(g)) return 10u + static_cast<uint32_t>(fixed_version()[2] - '0');
    if (!has_glsl(g)) return 15u;
    // Extensions of a version may rest on the versions before it
    for (const uint8_t v : kVersions) {
        if (!meets(v)) break;
        g.device_version = v;
    }
    return g.device_version ? g.device_version : 21u;
}

// GLX_ARB_create_context: 3.1 is core when forward compatible and has GL_ARB_compatibility otherwise, the profile counts
// from 3.2 on. Other versions may be later ones, as none up to 4.6 removes features of its profile.
bool choose_version(const VersionRequest& want) {
    constexpr uint8_t kLastMinor[] = {5, 1, 3, 6};
    GlContext& g = ctx();
    if (want.major < 1 || want.major > 4 || want.minor < 0 || want.minor > kLastMinor[want.major - 1]) return false;
    const uint32_t v = static_cast<uint32_t>(want.major * 10 + want.minor), have = g.version;
    if (v > have) return false;
    g.fwd_compat = v >= 30u && want.forward;
    if (v == 31u && !want.forward) g.version = 31u;
    return true;
}

// In a context of OpenGL 3.1 that of 3.1; the compiler still takes the later ones extensions may need
uint32_t glsl_version() { return ctx().version == 31u && glsl_max_version() > 140u ? 140u : glsl_max_version(); }

const char* version_string(bool glsl) {
    GlContext& g = ctx();
    if (!glsl && hw_fixed(g)) return fixed_version();
    char* s = glsl ? g.glsl_string : g.gl_string;
    const uint32_t v = glsl ? glsl_version() / 10u : g.version;
    *s++ = static_cast<char>('0' + v / 10u), *s++ = '.', *s++ = static_cast<char>('0' + v % 10u);
    for (const char* t = glsl ? "0" : " krnl-gl"; *t;) *s++ = *t++;
    *s = 0;
    return glsl ? g.glsl_string : g.gl_string;
}

// The texts behind #version the compiler takes, the newest one in the context's profile first
const char* glsl_version_text(uint32_t i) {
    constexpr struct { uint16_t version; const char *core, *compat; } kTexts[] = {
        {460, "460 core", "460 compatibility"}, {450, "450 core", "450 compatibility"}, {440, "440 core", "440 compatibility"}, {430, "430 core", "430 compatibility"},
        {420, "420 core", "420 compatibility"}, {410, "410 core", "410 compatibility"}, {400, "400 core", "400 compatibility"},
        {330, "330 core", "330 compatibility"}, {150, "150 core", "150 compatibility"}, {140, "140", nullptr}, {130, "130", nullptr},
        {120, "120", nullptr}, {110, "", nullptr},
    };
    const bool compat = !ctx().core;
    for (const auto& t : kTexts) {
        if (t.version > glsl_version()) continue;
        if (compat && t.compat && i-- == 0u) return t.compat;
        if (i-- == 0u) return t.core;
    }
    const uint32_t es = glsl_options().max_es;
    if (es >= 310u && i-- == 0u) return "310 es";
    if (es >= 300u && i-- == 0u) return "300 es";
    return i == 0u ? "100" : nullptr;
}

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
