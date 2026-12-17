// Subroutines of shaders (OpenGL 4.0, GL_ARB_shader_subroutine)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/shader/glsl.h"

namespace glint {

namespace sl = gpu::shader::glsl;

bool subroutine_ok() { return has_glsl(ctx()) && glsl_options().max_version >= 150; }

namespace {

struct StageEnums { GLenum shader, subroutine, uniform; };
constexpr StageEnums kStage[kGlStages + 1u] = {
    {GL_VERTEX_SHADER, GL_VERTEX_SUBROUTINE, GL_VERTEX_SUBROUTINE_UNIFORM},
    {GL_FRAGMENT_SHADER, GL_FRAGMENT_SUBROUTINE, GL_FRAGMENT_SUBROUTINE_UNIFORM},
    {GL_GEOMETRY_SHADER, GL_GEOMETRY_SUBROUTINE, GL_GEOMETRY_SUBROUTINE_UNIFORM},
    {GL_TESS_CONTROL_SHADER, GL_TESS_CONTROL_SUBROUTINE, GL_TESS_CONTROL_SUBROUTINE_UNIFORM},
    {GL_TESS_EVALUATION_SHADER, GL_TESS_EVALUATION_SUBROUTINE, GL_TESS_EVALUATION_SUBROUTINE_UNIFORM},
    {GL_COMPUTE_SHADER, GL_COMPUTE_SUBROUTINE, GL_COMPUTE_SUBROUTINE_UNIFORM},
};

bool stage_ok(uint32_t s) { return subroutine_ok() && (s < 2u || (s == 2u ? gs_ok() : s == kGlStages ? compute_ok() : tess_ok())); }

// Stage of a shader type, with an error for unknown ones
uint32_t stage_of(GLenum type) {
    for (uint32_t s = 0; s <= kGlStages; ++s)
        if (kStage[s].shader == type && stage_ok(s)) return s;
    return set_err(GL_INVALID_ENUM), sl::kNoSlot;
}

// Interface for program queries of a shader type, which answer those of this extension; 0 raises GL_INVALID_ENUM there
GLenum interface_for(GLenum type, bool uniform) {
    for (const StageEnums& e : kStage)
        if (e.shader == type) return uniform ? e.uniform : e.subroutine;
    return 0;
}

// Program of the stage and the number of its subroutine uniform locations; null with an error when none is in use
const sl::Program* in_use(GLenum type, uint32_t& stage, uint32_t& locations) {
    stage = stage_of(type);
    if (stage == sl::kNoSlot) return nullptr;
    const sl::Program* p = glsl_stage_program(stage);
    if (!p) return set_err(GL_INVALID_OPERATION), nullptr;
    locations = sl::sub_locations(*p, stage % kGlStages);
    return p;
}

} // namespace

uint32_t subroutine_stage(GLenum interface, bool& uniform) {
    for (uint32_t s = 0; s <= kGlStages; ++s) {
        uniform = kStage[s].uniform == interface;
        if ((uniform || kStage[s].subroutine == interface) && stage_ok(s)) return s;
    }
    return sl::kNoSlot;
}

void subroutines_reset(uint32_t stages) {
    for (uint32_t s = 0; s <= kGlStages; ++s) {
        const sl::Program* p = stages >> s & 1u ? glsl_stage_program(s) : nullptr;
        for (uint32_t i = 0; p && i < p->sub_uniforms.size(); ++i) {
            const sl::SubUniform& u = p->sub_uniforms[i];
            for (uint32_t e = 0; u.stage == s % kGlStages && e < u.array; ++e) glsl_stage_store(s, u.uniform, e, p->sub_compat[u.compat]);
        }
    }
}

} // namespace glint

using namespace glint;

extern "C" {

GLint glGetSubroutineUniformLocation(GLuint program, GLenum shadertype, const GLchar* name) {
    return glGetProgramResourceLocation(program, interface_for(shadertype, true), name);
}

GLuint glGetSubroutineIndex(GLuint program, GLenum shadertype, const GLchar* name) {
    return glGetProgramResourceIndex(program, interface_for(shadertype, false), name);
}

void glGetActiveSubroutineUniformiv(GLuint program, GLenum shadertype, GLuint index, GLenum pname, GLint* values) {
    GLenum prop;
    switch (pname) {
    case GL_NUM_COMPATIBLE_SUBROUTINES: case GL_COMPATIBLE_SUBROUTINES: prop = pname; break;
    case GL_UNIFORM_SIZE: prop = GL_ARRAY_SIZE; break;
    case GL_UNIFORM_NAME_LENGTH: prop = GL_NAME_LENGTH; break;
    default: return set_err(GL_INVALID_ENUM);
    }
    glGetProgramResourceiv(program, interface_for(shadertype, true), index, 1, &prop, static_cast<GLsizei>(sl::Options{}.max_subroutines), nullptr, values);
}

void glGetActiveSubroutineUniformName(GLuint program, GLenum shadertype, GLuint index, GLsizei bufsize, GLsizei* length, GLchar* name) {
    glGetProgramResourceName(program, interface_for(shadertype, true), index, bufsize, length, name);
}

void glGetActiveSubroutineName(GLuint program, GLenum shadertype, GLuint index, GLsizei bufsize, GLsizei* length, GLchar* name) {
    glGetProgramResourceName(program, interface_for(shadertype, false), index, bufsize, length, name);
}

// One index per location; those of locations without a uniform are ignored
void glUniformSubroutinesuiv(GLenum shadertype, GLsizei count, const GLuint* indices) {
    const size_t bytes = count > 0 ? static_cast<size_t>(count) * sizeof(GLuint) : 0u;
    if (gl_compile_data(indices, bytes, [=](const void* d) { glUniformSubroutinesuiv(shadertype, count, static_cast<const GLuint*>(d)); })) return;
    uint32_t s, locations;
    const sl::Program* p = in_use(shadertype, s, locations);
    if (!p) return;
    if (count < 0 || static_cast<uint32_t>(count) != locations) return set_err(GL_INVALID_VALUE);
    if (!indices) return;
    const uint32_t known = sl::sub_indices(*p, s % kGlStages);
    for (uint32_t pass = 0; pass < 2u; ++pass) // nothing changes after an error
        for (const sl::SubUniform& u : p->sub_uniforms) {
            if (u.stage != s % kGlStages) continue;
            for (uint32_t e = 0; e < u.array; ++e) {
                const GLuint v = indices[u.location + e];
                if (pass) {
                    glsl_stage_store(s, u.uniform, e, v);
                    continue;
                }
                if (v >= known) return set_err(GL_INVALID_VALUE);
                bool fits = false;
                for (uint32_t k = 0; k < u.ncompat; ++k) fits |= p->sub_compat[u.compat + k] == v;
                if (!fits) return set_err(GL_INVALID_OPERATION);
            }
        }
}

void glGetUniformSubroutineuiv(GLenum shadertype, GLint location, GLuint* params) {
    if (begin_reject()) return;
    uint32_t s, locations;
    const sl::Program* p = in_use(shadertype, s, locations);
    if (!p) return;
    if (location < 0 || static_cast<uint32_t>(location) >= locations) return set_err(GL_INVALID_VALUE);
    const uint32_t at = static_cast<uint32_t>(location);
    for (const sl::SubUniform& u : p->sub_uniforms)
        if (params && u.stage == s % kGlStages && at >= u.location && at - u.location < u.array) *params = glsl_stage_load(s, u.uniform, at - u.location);
}

void glGetProgramStageiv(GLuint program, GLenum shadertype, GLenum pname, GLint* values) {
    if (begin_reject()) return;
    bool linked = false;
    const sl::Program* p = glsl_program(program, nullptr, &linked);
    if (!p) return;
    const uint32_t s = stage_of(shadertype);
    if (s == sl::kNoSlot) return;
    const bool has = linked && p->compute == (s == kGlStages);
    switch (pname) {
    case GL_ACTIVE_SUBROUTINES: case GL_ACTIVE_SUBROUTINE_UNIFORMS:
        return glGetProgramInterfaceiv(program, interface_for(shadertype, pname == GL_ACTIVE_SUBROUTINE_UNIFORMS), GL_ACTIVE_RESOURCES, values);
    case GL_ACTIVE_SUBROUTINE_MAX_LENGTH: case GL_ACTIVE_SUBROUTINE_UNIFORM_MAX_LENGTH:
        return glGetProgramInterfaceiv(program, interface_for(shadertype, pname == GL_ACTIVE_SUBROUTINE_UNIFORM_MAX_LENGTH), GL_MAX_NAME_LENGTH, values);
    case GL_ACTIVE_SUBROUTINE_UNIFORM_LOCATIONS:
        if (values) *values = has ? static_cast<GLint>(sl::sub_locations(*p, s % kGlStages)) : 0;
        return;
    default: return set_err(GL_INVALID_ENUM);
    }
}

} // extern "C"
