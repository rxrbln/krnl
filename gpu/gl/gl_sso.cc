// Program pipeline objects (OpenGL 4.1 section 2.11.4, GL_ARB_separate_shader_objects)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"

using namespace glint;

namespace {

constexpr GLbitfield kStageBit[kGlStages] = {GL_VERTEX_SHADER_BIT, GL_FRAGMENT_SHADER_BIT, GL_GEOMETRY_SHADER_BIT, GL_TESS_CONTROL_SHADER_BIT,
                                             GL_TESS_EVALUATION_SHADER_BIT};

GlPipeline* find(GLuint name) {
    GlContext& g = ctx();
    return name && name <= g.pipelines.count && g.pipelines[name - 1u].allocated ? &g.pipelines[name - 1u] : nullptr;
}

// A name glGenProgramPipelines returned becomes an object with its first use
GlPipeline* use(GLuint name) {
    GlPipeline* p = find(name);
    if (!p) return set_err(GL_INVALID_OPERATION), nullptr;
    p->created = true;
    return p;
}

void take(GLuint& ref, GLuint prog) {
    if (ref == prog) return;
    const GLuint old = ref;
    if (prog) glsl_prog_ref(prog, true);
    ref = prog;
    if (old) glsl_prog_ref(old, false);
}

} // namespace

namespace glint {

bool pipeline_stages(GLuint (&stage)[kGlStages]) {
    const GlPipeline* p = find(ctx().bound_pipeline);
    for (uint32_t s = 0; p && s < kGlStages; ++s) stage[s] = p->stage[s];
    return p != nullptr;
}

GLuint pipeline_compute() {
    const GlPipeline* p = find(ctx().bound_pipeline);
    return p ? p->compute : 0u;
}

GLuint pipeline_active() {
    const GlPipeline* p = find(ctx().bound_pipeline);
    return p ? p->active : 0u;
}

} // namespace glint

extern "C" {

void glGenProgramPipelines(GLsizei n, GLuint* pipelines) {
    if (begin_reject()) return;
    if (!has_glsl(ctx())) return set_err(GL_INVALID_OPERATION);
    gen_names(ctx().pipelines, n, pipelines);
}

void glDeleteProgramPipelines(GLsizei n, const GLuint* pipelines) {
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    GlContext& g = ctx();
    for (GLsizei i = 0; pipelines && i < n; ++i) {
        GlPipeline* p = find(pipelines[i]);
        if (!p) continue;
        if (g.bound_pipeline == pipelines[i]) {
            g.bound_pipeline = 0u;
            glsl_pipeline_changed();
        }
        for (GLuint& s : p->stage) take(s, 0u);
        take(p->compute, 0u);
        take(p->active, 0u);
        label_drop(GL_PROGRAM_PIPELINE, pipelines[i]);
        *p = {};
    }
}

GLboolean glIsProgramPipeline(GLuint pipeline) {
    if (begin_reject()) return GL_FALSE;
    const GlPipeline* p = find(pipeline);
    return p && p->created ? GL_TRUE : GL_FALSE;
}

void glBindProgramPipeline(GLuint pipeline) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (g.xfb.recording() || (pipeline && !use(pipeline))) return set_err(GL_INVALID_OPERATION);
    if (g.bound_pipeline == pipeline) return;
    g.bound_pipeline = pipeline;
    glsl_pipeline_changed();
    if (!glsl_in_use()) subroutines_reset(~0u);
}

void glUseProgramStages(GLuint pipeline, GLbitfield stages, GLuint program) {
    if (gl_compile([=] { glUseProgramStages(pipeline, stages, program); })) return;
    GlContext& g = ctx();
    const GLbitfield all = GL_VERTEX_SHADER_BIT | GL_FRAGMENT_SHADER_BIT | (gs_ok() ? GL_GEOMETRY_SHADER_BIT : 0u) | (compute_ok() ? GL_COMPUTE_SHADER_BIT : 0u) |
                           (tess_ok() ? GL_TESS_CONTROL_SHADER_BIT | GL_TESS_EVALUATION_SHADER_BIT : 0u);
    if (stages != GL_ALL_SHADER_BITS && (stages & ~all)) return set_err(GL_INVALID_VALUE);
    GlPipeline* p = use(pipeline);
    if (!p || (program && !glsl_separable(program))) return;
    const bool bound = g.bound_pipeline == pipeline;
    if (bound && g.xfb.recording()) return set_err(GL_INVALID_OPERATION);
    if (bound) glsl_pipeline_changed();
    const uint32_t has = program ? glsl_stages(program) : 0u;
    for (uint32_t s = 0; s < kGlStages; ++s)
        if (stages & kStageBit[s]) take(p->stage[s], has >> s & 1u ? program : 0u);
    if (stages & GL_COMPUTE_SHADER_BIT) take(p->compute, has >> kGlStages ? program : 0u);
    p->validated = false;
    uint32_t changed = stages & GL_COMPUTE_SHADER_BIT ? 1u << kGlStages : 0u;
    for (uint32_t s = 0; s < kGlStages; ++s) changed |= stages & kStageBit[s] ? 1u << s : 0u;
    if (bound && !glsl_in_use()) subroutines_reset(changed);
}

void glActiveShaderProgram(GLuint pipeline, GLuint program) {
    if (begin_reject()) return;
    GlPipeline* p = use(pipeline);
    if (!p || (program && !glsl_linked(program))) return;
    take(p->active, program);
}

void glGetProgramPipelineiv(GLuint pipeline, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    const GlPipeline* p = use(pipeline);
    if (!p || !params) return;
    switch (pname) {
    case GL_ACTIVE_PROGRAM: *params = static_cast<GLint>(p->active); break;
    case GL_VERTEX_SHADER: *params = static_cast<GLint>(p->stage[0]); break;
    case GL_FRAGMENT_SHADER: *params = static_cast<GLint>(p->stage[1]); break;
    case GL_GEOMETRY_SHADER:
        if (!gs_ok()) return set_err(GL_INVALID_ENUM);
        *params = static_cast<GLint>(p->stage[2]);
        break;
    case GL_TESS_CONTROL_SHADER: case GL_TESS_EVALUATION_SHADER:
        if (!tess_ok()) return set_err(GL_INVALID_ENUM);
        *params = static_cast<GLint>(p->stage[pname == GL_TESS_CONTROL_SHADER ? 3 : 4]);
        break;
    case GL_COMPUTE_SHADER:
        if (!compute_ok()) return set_err(GL_INVALID_ENUM);
        *params = static_cast<GLint>(p->compute);
        break;
    case GL_VALIDATE_STATUS: *params = p->validated; break;
    case GL_INFO_LOG_LENGTH: {
        GLint n = 0;
        while (p->log && p->log[n]) ++n;
        *params = n ? n + 1 : 0;
        break;
    }
    default: set_err(GL_INVALID_ENUM); break;
    }
}

void glValidateProgramPipeline(GLuint pipeline) {
    if (begin_reject()) return;
    GlPipeline* p = use(pipeline);
    if (!p) return;
    p->log = glsl_pipeline_invalid(p->stage);
    if (!p->log && !p->stage[0] && !p->stage[1] && !p->compute) p->log = "error: the pipeline has no programs";
    p->validated = !p->log;
}

void glGetProgramPipelineInfoLog(GLuint pipeline, GLsizei bufsize, GLsizei* length, GLchar* log) {
    if (begin_reject()) return;
    const GlPipeline* p = use(pipeline);
    if (!p) return;
    if (bufsize < 0) return set_err(GL_INVALID_VALUE);
    GLsizei n = 0;
    for (; p->log && p->log[n] && n + 1 < bufsize; ++n)
        if (log) log[n] = p->log[n];
    if (log && bufsize) log[n] = 0;
    if (length) *length = n;
}

} // extern "C"
