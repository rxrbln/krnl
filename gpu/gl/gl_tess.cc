// Tessellation shaders (OpenGL 4.0, GL_ARB_tessellation_shader)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/shader/glsl.h"

namespace glint {

namespace sl = gpu::shader::glsl;

void tess_limits(sl::Options& o) {
    const abi::PipeCaps& c = ctx().pipe_caps;
    if (!(c.features2 & abi::kPipeFeat2Tessellation) || o.max_version < 150) return;
    auto least = [](uint32_t a, uint32_t b) { return a < b ? a : b; };
    o.tessellation = true;
    o.max_patch_vertices = c.max_patch_vertices, o.max_tess_level = c.max_tess_level;
    o.max_patch_vec4s = least(c.max_patch_vec4s, sl::kMaxVaryingVec4s), o.max_control_vec4s = c.max_tess_total_vec4s;
    o.max_varying_vec4s = least(o.max_varying_vec4s, c.max_tess_vec4s);
    o.max_control_texture_units = o.max_eval_texture_units = o.max_vertex_texture_units;
    o.max_combined_texture_units = least(o.max_combined_texture_units + 2u * o.max_vertex_texture_units, kMaxTexUnits);
}

bool tess_ok() { return has_glsl(ctx()) && glsl_options().tessellation; }

bool tess_get_integer(GLenum pname, const sl::Options& o, GLint& v) {
    const uint32_t comps = sl::stage_uniform_components(o);
    uint32_t n;
    switch (pname) {
    case GL_PATCH_VERTICES: n = ctx().patch_vertices; break;
    case GL_MAX_PATCH_VERTICES: n = o.max_patch_vertices; break;
    case GL_MAX_TESS_GEN_LEVEL: n = o.max_tess_level; break;
    case GL_MAX_TESS_CONTROL_UNIFORM_COMPONENTS: case GL_MAX_TESS_EVALUATION_UNIFORM_COMPONENTS: n = comps; break;
    case GL_MAX_TESS_CONTROL_TEXTURE_IMAGE_UNITS: n = o.max_control_texture_units; break;
    case GL_MAX_TESS_EVALUATION_TEXTURE_IMAGE_UNITS: n = o.max_eval_texture_units; break;
    case GL_MAX_TESS_CONTROL_INPUT_COMPONENTS: case GL_MAX_TESS_CONTROL_OUTPUT_COMPONENTS:
    case GL_MAX_TESS_EVALUATION_INPUT_COMPONENTS: case GL_MAX_TESS_EVALUATION_OUTPUT_COMPONENTS: n = o.max_varying_vec4s * 4u; break;
    case GL_MAX_TESS_PATCH_COMPONENTS: n = o.max_patch_vec4s * 4u; break;
    case GL_MAX_TESS_CONTROL_TOTAL_OUTPUT_COMPONENTS: n = o.max_control_vec4s * 4u; break;
    case GL_MAX_TESS_CONTROL_UNIFORM_BLOCKS: case GL_MAX_TESS_EVALUATION_UNIFORM_BLOCKS: n = o.max_stage_blocks; break;
    case GL_MAX_COMBINED_TESS_CONTROL_UNIFORM_COMPONENTS: case GL_MAX_COMBINED_TESS_EVALUATION_UNIFORM_COMPONENTS:
        n = comps + o.max_stage_blocks * (o.max_block_size / 4u);
        break;
    case GL_PRIMITIVE_RESTART_FOR_PATCHES_SUPPORTED: n = 1u; break; // libGL resolves the indices
    default: return false;
    }
    return v = static_cast<GLint>(n), o.tessellation;
}

bool tess_program_iv(const sl::Program& p, bool linked, GLenum pname, GLint* params) {
    if (pname < GL_TESS_CONTROL_OUTPUT_VERTICES || pname > GL_TESS_GEN_POINT_MODE || !tess_ok()) return false;
    const gpu::shader::Module& m = p.te;
    using gpu::shader::Domain;
    using gpu::shader::Spacing;
    if (!linked || !(pname == GL_TESS_CONTROL_OUTPUT_VERTICES ? p.has_tc : p.has_te)) return set_err(GL_INVALID_OPERATION), true;
    switch (pname) {
    case GL_TESS_CONTROL_OUTPUT_VERTICES: *params = p.tc.patch_vertices; break;
    case GL_TESS_GEN_MODE: *params = m.domain == Domain::kTriangles ? GL_TRIANGLES : m.domain == Domain::kQuads ? GL_QUADS : GL_ISOLINES; break;
    case GL_TESS_GEN_SPACING: *params = m.spacing == Spacing::kEqual ? GL_EQUAL : m.spacing == Spacing::kFractionalOdd ? GL_FRACTIONAL_ODD : GL_FRACTIONAL_EVEN; break;
    case GL_TESS_GEN_VERTEX_ORDER: *params = m.ccw ? GL_CCW : GL_CW; break;
    default: *params = m.point_mode; break;
    }
    return true;
}

} // namespace glint

using namespace glint;

extern "C" {

void glPatchParameteri(GLenum pname, GLint value) {
    if (gl_compile([=] { glPatchParameteri(pname, value); })) return;
    if (!tess_ok()) return set_err(GL_INVALID_OPERATION);
    if (pname != GL_PATCH_VERTICES) return set_err(GL_INVALID_ENUM);
    if (value <= 0 || static_cast<uint32_t>(value) > glsl_options().max_patch_vertices) return set_err(GL_INVALID_VALUE);
    glsl_imm_flush(); // primitives of the former size
    ctx().patch_vertices = static_cast<uint32_t>(value);
}

void glPatchParameterfv(GLenum pname, const GLfloat* values) {
    const uint32_t n = pname == GL_PATCH_DEFAULT_OUTER_LEVEL ? 4u : pname == GL_PATCH_DEFAULT_INNER_LEVEL ? 2u : 0u;
    if (gl_compile_data(values, n * sizeof(GLfloat), [=](const void* d) { glPatchParameterfv(pname, static_cast<const GLfloat*>(d)); })) return;
    if (!tess_ok()) return set_err(GL_INVALID_OPERATION);
    if (!n) return set_err(GL_INVALID_ENUM);
    if (!values) return;
    glsl_imm_flush();
    __builtin_memcpy(ctx().patch_levels + (n == 4u ? 0 : 4), values, n * sizeof(GLfloat));
}

} // extern "C"
