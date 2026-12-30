// OpenGL 2.0+ shader, program, and uniform API entry points
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_glsl_int.h"

using namespace glint;

using namespace glint;
namespace sl = gpu::shader::glsl;

// --- GL 2.0 API ---------------------------------------------------------------------------------

// GL_ARB_ES2_compatibility: the compiler stays resident; all precisions are IEEE single floats and 32-bit integers.
void glReleaseShaderCompiler() { (void)begin_reject(); }

void glShaderBinary(GLsizei count, const GLuint* shaders, GLenum format, const void* binary, GLsizei length) {
    if (begin_reject()) return;
    if (count < 0 || length < 0) return set_err(GL_INVALID_VALUE);
    for (GLsizei i = 0; i < count; ++i)
        if (!shader(shaders ? shaders[i] : 0u)) return;
    if (format != GL_SHADER_BINARY_FORMAT_SPIR_V || !spirv_ok()) return set_err(GL_INVALID_ENUM);
    const size_t words = static_cast<size_t>(length) / 4u;
    uint32_t head[5] = {};
    if (binary && words >= 5u) __builtin_memcpy(head, binary, sizeof(head)); // the pointer may be unaligned
    if (length % 4 || !gpu::shader::spirv_header(head, 5)) return set_err(GL_INVALID_VALUE);
    for (GLsizei i = 0; i < count; ++i) {
        ShaderObj& s = *shader(shaders[i]);
        s.src.clear(), s.sh = sl::Shader{};
        s.compiled = s.specialized = s.spirv = false;
        if (!s.module.resize(words)) return s.module.clear(), set_err(GL_OUT_OF_MEMORY);
        __builtin_memcpy(s.module.data(), binary, words * 4u);
        s.spirv = true;
    }
}

void glSpecializeShader(GLuint shader_name, const GLchar* entry, GLuint count, const GLuint* index, const GLuint* value) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (!s->spirv || s->specialized) return set_err(GL_INVALID_OPERATION);
    if (!entry || (count && (!index || !value))) return set_err(GL_INVALID_VALUE);
    const gpu::shader::Stage stage = kStageKinds[stage_of(s->type)].stage;
    using Found = gpu::shader::SpirvEntry;
    const Found f = gpu::shader::spirv_find_entry(s->module.data(), s->module.size(), entry, stage, index, count);
    if (f != Found::kFound) return set_err(f == Found::kStage ? GL_INVALID_OPERATION : GL_INVALID_VALUE);
    s->sh = sl::Shader{};
    sl::compile_spirv(stage, s->module.data(), s->module.size(), {entry, index, value, count}, S()->opt, s->sh);
    s->compiled = s->specialized = built(s->sh);
    if (s->specialized) s->module = {};
}

void glGetShaderPrecisionFormat(GLenum shadertype, GLenum precisiontype, GLint* range, GLint* precision) {
    if (begin_reject()) return;
    if (shadertype != GL_VERTEX_SHADER && shadertype != GL_FRAGMENT_SHADER) return set_err(GL_INVALID_ENUM);
    const bool fl = precisiontype >= GL_LOW_FLOAT && precisiontype <= GL_HIGH_FLOAT;
    if (!fl && (precisiontype < GL_LOW_INT || precisiontype > GL_HIGH_INT)) return set_err(GL_INVALID_ENUM);
    if (range) range[0] = fl ? 127 : 31, range[1] = fl ? 127 : 30;
    if (precision) *precision = fl ? 23 : 0;
}

GLuint glCreateShader(GLenum type) {
    if (begin_reject()) return 0u;
    if (!has_glsl(ctx())) { set_err(GL_INVALID_OPERATION); return 0; }
    if (stage_of(type) == kBindStages) return set_err(GL_INVALID_ENUM), 0u;
    ShaderObj* s = gpu::make<ShaderObj>();
    if (!s) { set_err(GL_OUT_OF_MEMORY); return 0; }
    s->type = type;
    const GLuint name = new_name({kObjShader, s, nullptr});
    if (!name) { gpu::destroy(s); set_err(GL_OUT_OF_MEMORY); }
    return name;
}

void glShaderSource(GLuint shader_name, GLsizei count, const GLchar* const* strings, const GLint* lengths) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (count < 0 || (count && !strings)) return set_err(GL_INVALID_VALUE);
    s->src.clear();
    if (s->spirv) s->module = {}, s->spirv = s->specialized = false;
    for (GLsizei i = 0; i < count; ++i) {
        if (!strings[i]) continue;
        const size_t n = lengths && lengths[i] >= 0 ? static_cast<size_t>(lengths[i]) : cstr_len(strings[i]);
        s->src.append(strings[i], n);
    }
    if (s->src.failed()) set_err(GL_OUT_OF_MEMORY);
}

void glCompileShader(GLuint shader_name) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (s->spirv) return set_err(GL_INVALID_OPERATION);
    const gpu::shader::Stage stage = kStageKinds[stage_of(s->type)].stage;
    s->sh = sl::Shader{};
    sl::compile(stage, s->src.data(), s->src.size(), S()->opt, s->sh);
    s->compiled = built(s->sh);
}

void glDeleteShader(GLuint shader_name) {
    if (begin_reject()) return;
    if (!shader_name) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    s->del = true;
    if (!s->refs) free_shader(shader_name);
}

GLboolean glIsShader(GLuint name) {
    if (begin_reject()) return GL_FALSE;
    const Obj* o = obj(name);
    return o && o->kind == kObjShader ? GL_TRUE : GL_FALSE;
}

void glGetShaderiv(GLuint shader_name, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s || !params) return;
    switch (pname) {
    case GL_SHADER_TYPE: *params = static_cast<GLint>(s->type); break;
    case GL_DELETE_STATUS: *params = s->del; break;
    case GL_COMPILE_STATUS: *params = s->compiled; break;
    case GL_INFO_LOG_LENGTH: *params = log_len(s->sh.log); break;
    case GL_SHADER_SOURCE_LENGTH: *params = s->src.size() ? static_cast<GLint>(s->src.size() + 1u) : 0; break;
    case GL_SPIR_V_BINARY:
        if (spirv_ok()) *params = s->spirv;
        else set_err(GL_INVALID_ENUM);
        break;
    default: set_err(GL_INVALID_ENUM); break;
    }
}

void glGetShaderInfoLog(GLuint shader_name, GLsizei bufsize, GLsizei* length, GLchar* log) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (bufsize < 0) return set_err(GL_INVALID_VALUE);
    const size_t n = s->sh.log.size() ? s->sh.log.size() - 1u : 0u;
    copy_str(s->sh.log.data(), n, bufsize, length, log);
}

void glGetShaderSource(GLuint shader_name, GLsizei bufsize, GLsizei* length, GLchar* source) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (bufsize < 0) return set_err(GL_INVALID_VALUE);
    copy_str(s->src.data(), s->src.size(), bufsize, length, source);
}

GLuint glCreateProgram() {
    if (begin_reject()) return 0u;
    if (!has_glsl(ctx())) { set_err(GL_INVALID_OPERATION); return 0; }
    ProgObj* p = gpu::make<ProgObj>();
    if (!p) { set_err(GL_OUT_OF_MEMORY); return 0; }
    const GLuint name = new_name({kObjProgram, nullptr, p});
    if (!name) { gpu::destroy(p); set_err(GL_OUT_OF_MEMORY); }
    return name;
}

void glAttachShader(GLuint prog, GLuint shader_name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    ShaderObj* s = p ? shader(shader_name) : nullptr;
    if (!s) return;
    for (GLuint a : p->attached)
        if (a == shader_name) return set_err(GL_INVALID_OPERATION);
    if (!p->attached.push(shader_name)) return set_err(GL_OUT_OF_MEMORY);
    ++s->refs;
}

void glDetachShader(GLuint prog, GLuint shader_name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p || !shader(shader_name)) return;
    for (size_t i = 0; i < p->attached.size(); ++i) {
        if (p->attached[i] != shader_name) continue;
        p->attached[i] = p->attached.back();
        p->attached.pop();
        shader_unref(shader_name);
        return;
    }
    set_err(GL_INVALID_OPERATION);
}

namespace {


// First byte of a program binary: the stages that are the application's own; 0 alone for a program without shaders
constexpr uint8_t kBinVs = 1, kBinFs = 2, kBinExec = 4;

// What else the compiler's output depends on: the capabilities of the pipe and the profile
uint32_t binary_key() {
    const auto* b = reinterpret_cast<const uint8_t*>(&ctx().pipe_caps);
    uint32_t h = 0x811c9dc5u ^ static_cast<uint32_t>(ctx().core);
    for (size_t i = 0; i < sizeof(abi::PipeCaps); ++i) h = (h ^ b[i]) * 0x01000193u;
    return h;
}

bool program_binary(const ProgObj& p, Vec<uint8_t>& out) {
    Vec<uint8_t> body;
    if (p.exec && !sl::save(p.prg, binary_key(), body)) return false;
    return out.push(static_cast<uint8_t>((p.own_vs ? kBinVs : 0) | (p.own_fs ? kBinFs : 0) | (p.exec ? kBinExec : 0))) &&
           out.append(body.data(), body.size());
}

} // namespace

void glLinkProgram(GLuint prog) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (xfb_uses_program(prog)) return set_err(GL_INVALID_OPERATION);
    link_program(*p);
}

void glUseProgram(GLuint prog) {
    if (gl_compile([=] { glUseProgram(prog); })) return;
    GlslState* st = S();
    if (!st) { if (prog) set_err(GL_INVALID_OPERATION); return; }
    ProgObj* p = nullptr;
    if (prog) {
        p = program(prog);
        if (!p) return;
        if (!p->linked) return set_err(GL_INVALID_OPERATION);
    }
    if (ctx().in_begin || ctx().xfb.recording()) return set_err(GL_INVALID_OPERATION);
    if (prog == st->cur_name && st->cur == p) {
        if (p && !p->prg.sub_uniforms.empty()) subroutines_reset(~0u);
        return;
    }
    // Finish collected vertices while their program is still alive. A switch
    // between two pipe programs stays ordered in the same command stream.
    const bool batch = (ctx().caps & abi::kDrmCapBufferedFlip) ||
                       (ctx().pipe_caps.features2 & abi::kPipeFeat2ProgramBatch);
    if (prog && st->cur_name && batch && has_glsl(ctx())) glsl_imm_flush();
    else flush_cs();
    state_changed(kSgAll);
    const GLuint old_name = st->cur_name;
    ProgObj* old = old_name ? st->cur : nullptr;
    st->cur = p, st->cur_name = prog, st->pipe_stale = !prog;
    if (old && old != p && old->del && !old->pipe_refs) free_program(old_name);
    subroutines_reset(~0u);
}

void glValidateProgram(GLuint prog) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    const bool clash = p->linked && units_clash(*p);
    p->validated = p->linked && !clash;
    if (p->validated) p->log.clear();
    else set_log(p->log, clash ? "error: samplers of different types use the same texture image unit" : "error: program is not linked");
}

void glDeleteProgram(GLuint prog) {
    if (begin_reject()) return;
    if (!prog) return;
    ProgObj* p = program(prog);
    if (!p) return;
    p->del = true;
    if (S()->cur_name != prog && !p->pipe_refs) free_program(prog);
}

GLboolean glIsProgram(GLuint name) {
    if (begin_reject()) return GL_FALSE;
    const Obj* o = obj(name);
    return o && o->kind == kObjProgram ? GL_TRUE : GL_FALSE;
}

void glGetProgramiv(GLuint prog, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p || !params) return;
    const sl::Program& g = p->prg;
    GLint maxlen = 0;
    if (pname == GL_COMPUTE_WORK_GROUP_SIZE && compute_ok() && !p->linked) return set_err(GL_INVALID_OPERATION);
    if (ubo_program_iv(g, pname, params) || storage_program_iv(g, pname, params) || tess_program_iv(g, p->linked, pname, params)) return;
    switch (pname) {
    case GL_DELETE_STATUS: *params = p->del; break;
    case GL_LINK_STATUS: *params = p->linked; break;
    case GL_VALIDATE_STATUS: *params = p->validated; break;
    case GL_PROGRAM_SEPARABLE: *params = p->separable; break;
    case GL_PROGRAM_BINARY_RETRIEVABLE_HINT: *params = p->linked_retrievable; break;
    case GL_PROGRAM_BINARY_LENGTH: {
        Vec<uint8_t> bin;
        if (p->linked && !program_binary(*p, bin)) return set_err(GL_OUT_OF_MEMORY);
        *params = static_cast<GLint>(bin.size());
        break;
    }
    case GL_INFO_LOG_LENGTH: *params = log_len(p->log); break;
    case GL_ATTACHED_SHADERS: *params = static_cast<GLint>(p->attached.size()); break;
    case GL_ACTIVE_UNIFORMS: *params = p->linked ? static_cast<GLint>(g.active_uniforms) : 0; break;
    case GL_ACTIVE_ATTRIBUTES: *params = p->linked ? static_cast<GLint>(g.attribs.size()) : 0; break;
    case GL_ACTIVE_UNIFORM_MAX_LENGTH:
        for (uint32_t i = 0; i < g.active_uniforms; ++i) {
            const sl::Uniform& u = g.uniforms[i];
            const GLint n = static_cast<GLint>(cstr_len(g.str(u.name)) + (g.suffixed(u.name, u.is_array) ? 4u : 1u));
            maxlen = n > maxlen ? n : maxlen;
        }
        *params = p->linked ? maxlen : 0;
        break;
    case GL_ACTIVE_ATTRIBUTE_MAX_LENGTH:
        for (const sl::Attribute& a : g.attribs) {
            const GLint n = static_cast<GLint>(cstr_len(g.str(a.name)) + 1u);
            maxlen = n > maxlen ? n : maxlen;
        }
        *params = p->linked ? maxlen : 0;
        break;
    case GL_GEOMETRY_VERTICES_OUT: case GL_GEOMETRY_INPUT_TYPE: case GL_GEOMETRY_OUTPUT_TYPE: case GL_GEOMETRY_SHADER_INVOCATIONS: {
        if (!(pname == GL_GEOMETRY_SHADER_INVOCATIONS ? gs5_ok() : gs_ok())) return set_err(GL_INVALID_ENUM);
        if (!p->linked || !g.has_gs) return set_err(GL_INVALID_OPERATION);
        *params = static_cast<GLint>(pname == GL_GEOMETRY_VERTICES_OUT ? g.gs.gs_max_vertices
                                     : pname == GL_GEOMETRY_SHADER_INVOCATIONS ? g.gs.gs_invocations
                                     : pname == GL_GEOMETRY_INPUT_TYPE ? gs_mode(g.gs.gs_in)
                                     : g.gs.gs_out == gpu::shader::GsPrim::kPoints ? GL_POINTS
                                     : g.gs.gs_out == gpu::shader::GsPrim::kLines ? GL_LINE_STRIP : GL_TRIANGLE_STRIP);
        break;
    }
    case GL_TRANSFORM_FEEDBACK_BUFFER_MODE:
        *params = static_cast<GLint>(p->prg.capture_separate ? GL_SEPARATE_ATTRIBS : GL_INTERLEAVED_ATTRIBS);
        break;
    case GL_TRANSFORM_FEEDBACK_VARYINGS: *params = static_cast<GLint>(g.captured.size()); break;
    case GL_TRANSFORM_FEEDBACK_VARYING_MAX_LENGTH:
        for (const sl::Captured& c : g.captured) {
            const GLint n = static_cast<GLint>(cstr_len(g.str(c.name)) + 1u);
            maxlen = n > maxlen ? n : maxlen;
        }
        *params = maxlen;
        break;
    default: set_err(GL_INVALID_ENUM); break;
    }
}

void glGetProgramInfoLog(GLuint prog, GLsizei bufsize, GLsizei* length, GLchar* log) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (bufsize < 0) return set_err(GL_INVALID_VALUE);
    copy_str(p->log.data(), p->log.size() ? p->log.size() - 1u : 0u, bufsize, length, log);
}

void glGetAttachedShaders(GLuint prog, GLsizei maxcount, GLsizei* count, GLuint* shaders) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (maxcount < 0) return set_err(GL_INVALID_VALUE);
    GLsizei n = 0;
    for (; n < maxcount && static_cast<size_t>(n) < p->attached.size(); ++n)
        if (shaders) shaders[n] = p->attached[static_cast<size_t>(n)];
    if (count) *count = n;
}

namespace {

// Stores a location requested for the next link
void bind_name(ProgObj& p, Vec<uint32_t>& off, Vec<uint32_t>& loc, const char* name, uint32_t index) {
    const size_t n = cstr_len(name);
    for (size_t i = 0; i < off.size(); ++i)
        if (str_eq(name, n, p.bind_names.data() + off[i])) { loc[i] = index; return; }
    off.push(static_cast<uint32_t>(p.bind_names.size()));
    loc.push(index);
    p.bind_names.append(name, n + 1u);
    if (p.bind_names.failed() || off.failed() || loc.failed()) set_err(GL_OUT_OF_MEMORY);
}

} // namespace

void glBindAttribLocation(GLuint prog, GLuint index, const GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p || !name) return;
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (usr::starts_with(name, "gl_")) return set_err(GL_INVALID_OPERATION);
    bind_name(*p, p->bind_off, p->bind_loc, name, index);
}

void glBindFragDataLocation(GLuint prog, GLuint color, const GLchar* name) { glBindFragDataLocationIndexed(prog, color, 0, name); }

void glBindFragDataLocationIndexed(GLuint prog, GLuint color, GLuint index, const GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p || !name) return;
    const sl::Options& o = S()->opt;
    if (index > 1u || color >= (index ? o.max_dual_source_draw_buffers : o.max_draw_buffers)) return set_err(GL_INVALID_VALUE);
    if (usr::starts_with(name, "gl_")) return set_err(GL_INVALID_OPERATION);
    bind_name(*p, p->frag_off, p->frag_loc, name, color | (index ? kFragIndex1 : 0u));
}

void glTransformFeedbackVaryings(GLuint prog, GLsizei count, const GLchar* const* names, GLenum mode) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (!xfb_ok() || (mode != GL_INTERLEAVED_ATTRIBS && mode != GL_SEPARATE_ATTRIBS)) return set_err(GL_INVALID_ENUM);
    if (count < 0 || (mode == GL_SEPARATE_ATTRIBS && count > static_cast<GLsizei>(sl::kMaxCaptureBuffers)))
        return set_err(GL_INVALID_VALUE);
    uint32_t skip, buffers = 1;
    for (GLsizei i = 0; i < count; ++i) {
        if (!sl::capture_layout_name(names[i], skip)) continue;
        if (mode == GL_SEPARATE_ATTRIBS || (!skip && ++buffers > sl::kMaxCaptureBuffers)) return set_err(GL_INVALID_OPERATION);
    }
    p->cap_names.clear(), p->cap_off.clear();
    p->cap_separate = mode == GL_SEPARATE_ATTRIBS;
    for (GLsizei i = 0; i < count; ++i) {
        if (!p->cap_off.push(static_cast<uint32_t>(p->cap_names.size())) ||
            !p->cap_names.append(names[i], cstr_len(names[i]) + 1u))
            return set_err(GL_OUT_OF_MEMORY);
    }
}

void glGetTransformFeedbackVarying(GLuint prog, GLuint index, GLsizei bufsize, GLsizei* length, GLsizei* size, GLenum* type,
                                   GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (index >= p->prg.captured.size() || bufsize < 0) return set_err(GL_INVALID_VALUE);
    const sl::Captured& c = p->prg.captured[index];
    const char* nm = p->prg.str(c.name);
    copy_str(nm, cstr_len(nm), bufsize, length, name);
    if (size) *size = static_cast<GLsizei>(c.size);
    if (type) *type = static_cast<GLenum>(c.type);
}

namespace {
GLint frag_output(GLuint prog, const GLchar* name, uint32_t& index) {
    if (begin_reject()) return -1;
    ProgObj* p = program(prog);
    if (!p) return -1;
    if (!p->linked) { set_err(GL_INVALID_OPERATION); return -1; }
    if (!name || usr::starts_with(name, "gl_")) return -1;
    return sl::find_frag_output(p->prg, name, cstr_len(name), &index);
}
} // namespace

GLint glGetFragDataLocation(GLuint prog, const GLchar* name) {
    uint32_t index = 0;
    return frag_output(prog, name, index);
}

GLint glGetFragDataIndex(GLuint prog, const GLchar* name) {
    uint32_t index = 0;
    return frag_output(prog, name, index) < 0 ? -1 : static_cast<GLint>(index);
}

GLint glGetAttribLocation(GLuint prog, const GLchar* name) {
    if (begin_reject()) return -1;
    ProgObj* p = program(prog);
    if (!p) return -1;
    if (!p->linked) { set_err(GL_INVALID_OPERATION); return -1; }
    if (!name || usr::starts_with(name, "gl_")) return -1;
    return sl::find_attrib(p->prg, name, cstr_len(name));
}

void glGetActiveAttrib(GLuint prog, GLuint index, GLsizei bufsize, GLsizei* length, GLint* size, GLenum* type,
                       GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (!p->linked || index >= p->prg.attribs.size() || bufsize < 0) return set_err(GL_INVALID_VALUE);
    const sl::Attribute& a = p->prg.attribs[index];
    const char* nm = p->prg.str(a.name);
    copy_str(nm, cstr_len(nm), bufsize, length, name);
    if (size) *size = static_cast<GLint>(a.array);
    if (type) *type = static_cast<GLenum>(a.type);
}

GLint glGetUniformLocation(GLuint prog, const GLchar* name) {
    if (begin_reject()) return -1;
    ProgObj* p = program(prog);
    if (!p) return -1;
    if (!p->linked) { set_err(GL_INVALID_OPERATION); return -1; }
    if (!name || usr::starts_with(name, "gl_")) return -1;
    uint32_t u, e;
    if (!sl::find_uniform(p->prg, name, cstr_len(name), u, e) || p->prg.uniforms[u].location == sl::kNoSlot) return -1;
    return static_cast<GLint>(p->prg.uniforms[u].location + e);
}

void glGetActiveUniform(GLuint prog, GLuint index, GLsizei bufsize, GLsizei* length, GLint* size, GLenum* type,
                        GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (!p->linked || index >= p->prg.active_uniforms || bufsize < 0) return set_err(GL_INVALID_VALUE);
    const sl::Uniform& u = p->prg.uniforms[index];
    const char* nm = p->prg.str(u.name);
    Vec<char> full;
    full.append(nm, cstr_len(nm));
    if (p->prg.suffixed(u.name, u.is_array)) full.append("[0]", 3);
    copy_str(full.data(), full.size(), bufsize, length, name);
    if (size) *size = static_cast<GLint>(u.array);
    if (type) *type = static_cast<GLenum>(u.type);
}

namespace {

template <class T> void get_uniform(GLuint prog, GLint loc, T* params) {
    ProgObj* p = program(prog);
    if (!p || !params) return;
    if (!p->linked) return set_err(GL_INVALID_OPERATION);
    if (loc < 0 || static_cast<uint32_t>(loc) >= p->prg.locations.size()) return set_err(GL_INVALID_OPERATION);
    const uint32_t ui = p->prg.locations[static_cast<uint32_t>(loc)].uniform, e = p->prg.locations[static_cast<uint32_t>(loc)].element;
    if (ui >= p->prg.uniforms.size()) return set_err(GL_INVALID_OPERATION);
    const sl::Uniform& u = p->prg.uniforms[ui];
    const bool opaque = is_sampler_type(u.type) || u.image != sl::kNoSlot;
    const bool dbl = sl::is_double(u.type);
    if (!pack_fits((opaque ? 1u : u.cols * u.rows) * sizeof(T))) return set_err(GL_INVALID_OPERATION);
    if (is_sampler_type(u.type)) {
        params[0] = static_cast<T>(u.sampler + e < p->units.size() ? p->units[u.sampler + e] : 0);
        return;
    }
    if (u.image != sl::kNoSlot) {
        params[0] = static_cast<T>(u.image + e < p->image_unit.size() ? p->image_unit[u.image + e] : 0);
        return;
    }
    const bool fl = !dbl && (is_float_type(u.type) || is_mat_type(u.type));
    for (uint32_t c = 0; c < u.cols; ++c)
        for (uint32_t r = 0; r < u.rows; ++r) {
            const uint32_t at = (e * u.cols + c) * u.col_slots() * 4u + (dbl ? r * 2u : r), w = load_uniform(*p, u, at);
            const uint32_t hi = dbl ? load_uniform(*p, u, at + 1u) : 0u;
            const double f = dbl ? __builtin_bit_cast(double, uint64_t{hi} << 32 | w) : __builtin_bit_cast(float, w);
            T& out = params[c * u.rows + r];
            // Floats round to the nearest integer, at most the ends of its range (GL 4.5 section 2.2.2)
            if (!fl && !dbl) out = is_uint_type(u.type) ? static_cast<T>(w) : static_cast<T>(static_cast<int32_t>(w));
            else if constexpr (__is_same(T, GLuint)) out = !(f > 0.0) ? 0u : f >= 4294967295.0 ? ~0u : static_cast<T>(f + 0.5);
            else if constexpr (__is_same(T, GLint)) out = f >= 2147483647.0 ? 0x7fffffff : f <= -2147483648.0 ? -0x7fffffff - 1 : static_cast<T>(f < 0.0 ? f - 0.5 : f + 0.5);
            else out = static_cast<T>(f);
        }
}

} // namespace

void glGetUniformfv(GLuint prog, GLint loc, GLfloat* params) {
    if (begin_reject()) return;
    get_uniform(prog, loc, params);
}
void glGetUniformdv(GLuint prog, GLint loc, GLdouble* params) {
    if (begin_reject()) return;
    get_uniform(prog, loc, params);
}
void glGetUniformiv(GLuint prog, GLint loc, GLint* params) {
    if (begin_reject()) return;
    get_uniform(prog, loc, params);
}
void glGetUniformuiv(GLuint prog, GLint loc, GLuint* params) {
    if (begin_reject()) return;
    get_uniform(prog, loc, params);
}

void glUniform1f(GLint l, GLfloat a) { set_uniform(l, 1, 1, &a, GL_FLOAT); }
void glUniform2f(GLint l, GLfloat a, GLfloat b) { const GLfloat v[2] = {a, b}; set_uniform(l, 2, 1, v, GL_FLOAT); }
void glUniform3f(GLint l, GLfloat a, GLfloat b, GLfloat c) { const GLfloat v[3] = {a, b, c}; set_uniform(l, 3, 1, v, GL_FLOAT); }
void glUniform4f(GLint l, GLfloat a, GLfloat b, GLfloat c, GLfloat d) {
    const GLfloat v[4] = {a, b, c, d};
    set_uniform(l, 4, 1, v, GL_FLOAT);
}
void glUniform1i(GLint l, GLint a) { set_uniform(l, 1, 1, &a, GL_INT); }
void glUniform2i(GLint l, GLint a, GLint b) { const GLint v[2] = {a, b}; set_uniform(l, 2, 1, v, GL_INT); }
void glUniform3i(GLint l, GLint a, GLint b, GLint c) { const GLint v[3] = {a, b, c}; set_uniform(l, 3, 1, v, GL_INT); }
void glUniform4i(GLint l, GLint a, GLint b, GLint c, GLint d) {
    const GLint v[4] = {a, b, c, d};
    set_uniform(l, 4, 1, v, GL_INT);
}
void glUniform1fv(GLint l, GLsizei n, const GLfloat* v) { set_uniform(l, 1, n, v, GL_FLOAT); }
void glUniform2fv(GLint l, GLsizei n, const GLfloat* v) { set_uniform(l, 2, n, v, GL_FLOAT); }
void glUniform3fv(GLint l, GLsizei n, const GLfloat* v) { set_uniform(l, 3, n, v, GL_FLOAT); }
void glUniform4fv(GLint l, GLsizei n, const GLfloat* v) { set_uniform(l, 4, n, v, GL_FLOAT); }
void glUniform1iv(GLint l, GLsizei n, const GLint* v) { set_uniform(l, 1, n, v, GL_INT); }
void glUniform2iv(GLint l, GLsizei n, const GLint* v) { set_uniform(l, 2, n, v, GL_INT); }
void glUniform3iv(GLint l, GLsizei n, const GLint* v) { set_uniform(l, 3, n, v, GL_INT); }
void glUniform4iv(GLint l, GLsizei n, const GLint* v) { set_uniform(l, 4, n, v, GL_INT); }
void glUniform1ui(GLint l, GLuint a) { set_uniform(l, 1, 1, &a, GL_UNSIGNED_INT); }
void glUniform2ui(GLint l, GLuint a, GLuint b) { const GLuint v[2] = {a, b}; set_uniform(l, 2, 1, v, GL_UNSIGNED_INT); }
void glUniform3ui(GLint l, GLuint a, GLuint b, GLuint c) { const GLuint v[3] = {a, b, c}; set_uniform(l, 3, 1, v, GL_UNSIGNED_INT); }
void glUniform4ui(GLint l, GLuint a, GLuint b, GLuint c, GLuint d) { const GLuint v[4] = {a, b, c, d}; set_uniform(l, 4, 1, v, GL_UNSIGNED_INT); }
void glUniform1uiv(GLint l, GLsizei n, const GLuint* v) { set_uniform(l, 1, n, v, GL_UNSIGNED_INT); }
void glUniform2uiv(GLint l, GLsizei n, const GLuint* v) { set_uniform(l, 2, n, v, GL_UNSIGNED_INT); }
void glUniform3uiv(GLint l, GLsizei n, const GLuint* v) { set_uniform(l, 3, n, v, GL_UNSIGNED_INT); }
void glUniform4uiv(GLint l, GLsizei n, const GLuint* v) { set_uniform(l, 4, n, v, GL_UNSIGNED_INT); }
void glUniform1d(GLint l, GLdouble a) { set_uniform(l, 1, 1, &a, GL_DOUBLE); }
void glUniform2d(GLint l, GLdouble a, GLdouble b) { const GLdouble v[2] = {a, b}; set_uniform(l, 2, 1, v, GL_DOUBLE); }
void glUniform3d(GLint l, GLdouble a, GLdouble b, GLdouble c) { const GLdouble v[3] = {a, b, c}; set_uniform(l, 3, 1, v, GL_DOUBLE); }
void glUniform4d(GLint l, GLdouble a, GLdouble b, GLdouble c, GLdouble d) { const GLdouble v[4] = {a, b, c, d}; set_uniform(l, 4, 1, v, GL_DOUBLE); }
void glUniform1dv(GLint l, GLsizei n, const GLdouble* v) { set_uniform(l, 1, n, v, GL_DOUBLE); }
void glUniform2dv(GLint l, GLsizei n, const GLdouble* v) { set_uniform(l, 2, n, v, GL_DOUBLE); }
void glUniform3dv(GLint l, GLsizei n, const GLdouble* v) { set_uniform(l, 3, n, v, GL_DOUBLE); }
void glUniform4dv(GLint l, GLsizei n, const GLdouble* v) { set_uniform(l, 4, n, v, GL_DOUBLE); }
void glUniformMatrix2fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 2, 2, n, t, v); }
void glUniformMatrix3fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 3, 3, n, t, v); }
void glUniformMatrix4fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 4, 4, n, t, v); }
void glUniformMatrix2x3fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 2, 3, n, t, v); }
void glUniformMatrix3x2fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 3, 2, n, t, v); }
void glUniformMatrix2x4fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 2, 4, n, t, v); }
void glUniformMatrix4x2fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 4, 2, n, t, v); }
void glUniformMatrix3x4fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 3, 4, n, t, v); }
void glUniformMatrix4x3fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 4, 3, n, t, v); }

void glProgramParameteri(GLuint prog, GLenum pname, GLint value) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (pname != GL_PROGRAM_SEPARABLE && pname != GL_PROGRAM_BINARY_RETRIEVABLE_HINT) return set_err(GL_INVALID_ENUM);
    if (value != GL_TRUE && value != GL_FALSE) return set_err(GL_INVALID_VALUE);
    (pname == GL_PROGRAM_SEPARABLE ? p->separable : p->retrievable) = value;
}

void glGetProgramBinary(GLuint prog, GLsizei bufSize, GLsizei* length, GLenum* binaryFormat, GLvoid* binary) {
    if (begin_reject()) return;
    const ProgObj* p = program(prog);
    if (!p) return;
    if (bufSize < 0) return set_err(GL_INVALID_VALUE);
    if (!p->linked) return set_err(GL_INVALID_OPERATION);
    Vec<uint8_t> bin;
    if (!program_binary(*p, bin)) return set_err(GL_OUT_OF_MEMORY);
    if (bin.size() > static_cast<size_t>(bufSize)) return set_err(GL_INVALID_OPERATION);
    if (binary) __builtin_memcpy(binary, bin.data(), bin.size());
    if (binaryFormat) *binaryFormat = GL_PROGRAM_BINARY_FORMAT_KRNL;
    if (length) *length = static_cast<GLsizei>(bin.size());
}

void glProgramBinary(GLuint prog, GLenum binaryFormat, const GLvoid* binary, GLsizei length) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (binaryFormat != GL_PROGRAM_BINARY_FORMAT_KRNL) return set_err(GL_INVALID_ENUM);
    if (length < 0) return set_err(GL_INVALID_VALUE);
    if (xfb_uses_program(prog)) return set_err(GL_INVALID_OPERATION);
    const bool keep = begin_link(*p);
    const auto* b = static_cast<const uint8_t*>(binary);
    if (b && length == 1 && !b[0] && !ctx().core) return install_empty(*p, keep);
    sl::Program np;
    if (b && length) sl::load(b + 1, static_cast<size_t>(length) - 1u, binary_key(), S()->opt, np);
    if (np.no_memory) return void(log_no_memory(p->log));
    if (!np.ok) return set_log(p->log, "error: the program binary is damaged or from another implementation");
    p->separable = np.separable;
    install_program(*p, np, keep, b[0] & kBinVs, b[0] & kBinFs);
}

GLuint glCreateShaderProgramv(GLenum type, GLsizei count, const GLchar* const* strings) {
    if (begin_reject()) return 0;
    if (count < 0) return set_err(GL_INVALID_VALUE), 0u;
    const GLuint s = glCreateShader(type);
    if (!s) return 0;
    const GLuint name = glCreateProgram();
    if (name) {
        glShaderSource(s, count, strings, nullptr), glCompileShader(s);
        const ShaderObj* so = shader(s);
        ProgObj* p = program(name);
        p->separable = true;
        if (so->compiled) glAttachShader(name, s), glLinkProgram(name), glDetachShader(name, s);
        else p->log.append(so->sh.log.data(), so->sh.log.size());
    }
    glDeleteShader(s);
    return name;
}

namespace {

// glUniform* for a program that need not be in use
struct UniformTarget {
    ProgObj* p;
    explicit UniformTarget(GLuint prog) : p(program(prog)) {
        if (p && !p->linked) set_err(GL_INVALID_OPERATION), p = nullptr;
        S()->uni_prog = p;
    }
    ~UniformTarget() { S()->uni_prog = nullptr; }
    UniformTarget(const UniformTarget&) = delete;
    UniformTarget& operator=(const UniformTarget&) = delete;
};

void prog_uniform(GLuint prog, GLint loc, uint32_t n, GLsizei count, const void* vals, GLenum src) {
    const size_t bytes = (count > 0 ? static_cast<size_t>(count) : 0u) * n * (src == GL_DOUBLE ? 8u : 4u);
    if (gl_compile_data(vals, bytes, [=](const void* d) { prog_uniform(prog, loc, n, count, d, src); })) return;
    if (!S()) return set_err(GL_INVALID_OPERATION);
    if (const UniformTarget t(prog); t.p) set_uniform(loc, n, count, vals, src);
}

template <class T> void prog_matrix(GLuint prog, GLint loc, uint32_t cols, uint32_t rows, GLsizei count, GLboolean transpose, const T* v) {
    const size_t bytes = (count > 0 ? static_cast<size_t>(count) : 0u) * cols * rows * sizeof(T);
    if (gl_compile_data(v, bytes, [=](const void* d) { prog_matrix(prog, loc, cols, rows, count, transpose, static_cast<const T*>(d)); })) return;
    if (!S()) return set_err(GL_INVALID_OPERATION);
    if (const UniformTarget t(prog); t.p) set_uniform_matrix(loc, cols, rows, count, transpose, v);
}

} // namespace

#define PROG_UNIFORM(S, T, E) \
    void glProgramUniform1##S(GLuint p, GLint l, T a) { prog_uniform(p, l, 1, 1, &a, E); } \
    void glProgramUniform2##S(GLuint p, GLint l, T a, T b) { const T v[2] = {a, b}; prog_uniform(p, l, 2, 1, v, E); } \
    void glProgramUniform3##S(GLuint p, GLint l, T a, T b, T c) { const T v[3] = {a, b, c}; prog_uniform(p, l, 3, 1, v, E); } \
    void glProgramUniform4##S(GLuint p, GLint l, T a, T b, T c, T d) { const T v[4] = {a, b, c, d}; prog_uniform(p, l, 4, 1, v, E); } \
    void glProgramUniform1##S##v(GLuint p, GLint l, GLsizei n, const T* v) { prog_uniform(p, l, 1, n, v, E); } \
    void glProgramUniform2##S##v(GLuint p, GLint l, GLsizei n, const T* v) { prog_uniform(p, l, 2, n, v, E); } \
    void glProgramUniform3##S##v(GLuint p, GLint l, GLsizei n, const T* v) { prog_uniform(p, l, 3, n, v, E); } \
    void glProgramUniform4##S##v(GLuint p, GLint l, GLsizei n, const T* v) { prog_uniform(p, l, 4, n, v, E); }
PROG_UNIFORM(f, GLfloat, GL_FLOAT)
PROG_UNIFORM(i, GLint, GL_INT)
PROG_UNIFORM(ui, GLuint, GL_UNSIGNED_INT)
PROG_UNIFORM(d, GLdouble, GL_DOUBLE)
#undef PROG_UNIFORM
#define PROG_MATRIX(N, C, R) \
    void glUniformMatrix##N##dv(GLint l, GLsizei n, GLboolean t, const GLdouble* v) { set_uniform_matrix(l, C, R, n, t, v); } \
    void glProgramUniformMatrix##N##dv(GLuint p, GLint l, GLsizei n, GLboolean t, const GLdouble* v) { prog_matrix(p, l, C, R, n, t, v); } \
    void glProgramUniformMatrix##N##fv(GLuint p, GLint l, GLsizei n, GLboolean t, const GLfloat* v) { prog_matrix(p, l, C, R, n, t, v); }
PROG_MATRIX(2, 2, 2)
PROG_MATRIX(3, 3, 3)
PROG_MATRIX(4, 4, 4)
PROG_MATRIX(2x3, 2, 3)
PROG_MATRIX(3x2, 3, 2)
PROG_MATRIX(2x4, 2, 4)
PROG_MATRIX(4x2, 4, 2)
PROG_MATRIX(3x4, 3, 4)
PROG_MATRIX(4x3, 4, 3)
#undef PROG_MATRIX

void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride,
                           const GLvoid* pointer) {
    if (begin_reject() || vao_missing()) return;
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (ctx().core && pointer && !ctx().bound_vbo) return set_err(GL_INVALID_OPERATION);
    if (!array_args(kArrAll | kArrPacked | kArrPackedFloat | arr_type(GL_FIXED), 1, 4, true, size, type, stride, pointer)) return;
    if (size == GL_BGRA && !normalized) return set_err(GL_INVALID_OPERATION);
    attrib_pointer(index, size, type, normalized ? AttribKind::kNorm : AttribKind::kFloat, stride, pointer);
}

void glEnableVertexAttribArray(GLuint index) {
    if (begin_reject() || vao_missing()) return;
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    ctx().attribs[index].enabled = true;
}

void glDisableVertexAttribArray(GLuint index) {
    if (begin_reject() || vao_missing()) return;
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    ctx().attribs[index].enabled = false;
}

void glVertexAttrib4f(GLuint index, GLfloat x, GLfloat y, GLfloat z, GLfloat w) {
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (dl_record(DlOp{DlOpKind::kVertexAttrib, index, {x, y, z, w}, 0u})) return;
    uint32_t* c = ctx().attr_cur[index];
    c[0] = fbits(x), c[1] = fbits(y), c[2] = fbits(z), c[3] = fbits(w);
    glsl_vertex_attrib(index);
}
void glVertexAttrib1f(GLuint i, GLfloat x) { glVertexAttrib4f(i, x, 0.0f, 0.0f, 1.0f); }
void glVertexAttrib2f(GLuint i, GLfloat x, GLfloat y) { glVertexAttrib4f(i, x, y, 0.0f, 1.0f); }
void glVertexAttrib3f(GLuint i, GLfloat x, GLfloat y, GLfloat z) { glVertexAttrib4f(i, x, y, z, 1.0f); }
void glVertexAttrib1fv(GLuint i, const GLfloat* v) { if (v) glVertexAttrib4f(i, v[0], 0.0f, 0.0f, 1.0f); }
void glVertexAttrib2fv(GLuint i, const GLfloat* v) { if (v) glVertexAttrib4f(i, v[0], v[1], 0.0f, 1.0f); }
void glVertexAttrib3fv(GLuint i, const GLfloat* v) { if (v) glVertexAttrib4f(i, v[0], v[1], v[2], 1.0f); }
void glVertexAttrib4fv(GLuint i, const GLfloat* v) { if (v) glVertexAttrib4f(i, v[0], v[1], v[2], v[3]); }

// GL 2.1 section 2.8: element i of every enabled array as the matching immediate command, the vertex last
void glArrayElement(GLint i) {
    if (core_rejects()) return;
    if (misc_cap_on<GL_PRIMITIVE_RESTART>() && !misc_cap_on<GL_PRIMITIVE_RESTART_FIXED_INDEX>() && static_cast<uint32_t>(i) == ctx().restart_index) return glPrimitiveRestartNV();
    array_element(i);
}

void glint::array_element(GLint i) {
    GlContext& g = ctx();
    if (i < 0) return set_err(GL_INVALID_VALUE);
    auto read = [&](const Src& s, float* v) {
        if (s.size < 1 || s.size > 4) return false;
        const size_t at = size_t{s.stride} * static_cast<size_t>(i), n = elem_bytes(s.size, s.type);
        if (s.vbo) {
            const GlBuffer* buf = find_buf(g, s.vbo);
            if (s.off + at + n > buf->size) return false;
            glsl_buffer_sync(s.vbo);
        }
        read_elem(s, s.cpu + at, v);
        return true;
    };
    auto fetch = [&](const void* ptr, uint32_t vbo, GLint size, GLenum type, bool norm, GLsizei stride, float* v) {
        Src s;
        set4(v, 0.0f, 0.0f, 0.0f, 1.0f);
        return make_src(ptr, vbo, size, type, norm, stride, s) && read(s, v);
    };
    auto generic = [&](uint32_t a, float* v) {
        Src s;
        set4(v, 0.0f, 0.0f, 0.0f, 1.0f);
        return g.attribs[a].enabled && attrib_src(g, a, s) && read(s, v);
    };
    float v[8];
    auto integers = [&](uint32_t a) {
        const GlContext::GlAttrib& at = g.attribs[a];
        if (!at.enabled || !(at.integer || at.dbl)) return false;
        if (at.dbl) {
            GLdouble d[4] = {0.0, 0.0, 0.0, 1.0};
            const bool have = generic(a, v);
            for (GLint c = 0; have && c < at.size; ++c)
                d[c] = __builtin_bit_cast(double, uint64_t{bits_at(v + c * 2 + 1)} << 32 | bits_at(v + c * 2));
            return glVertexAttribL4dv(a, d), true;
        }
        uint32_t i4[4] = {0u, 0u, 0u, 1u};
        if (generic(a, v)) __builtin_memcpy(i4, v, 4u * static_cast<uint32_t>(at.size)), glVertexAttribI4uiv(a, i4);
        return true;
    };
    for (uint32_t a = 1; a < kMaxAttribs; ++a) {
        if (integers(a)) continue;
        if (generic(a, v))
            glVertexAttrib4f(a, v[0], v[1], v[2], v[3]);
    }
    if (g.va_norm_en && fetch(g.va_norm_ptr, g.va_norm_vbo, 3, g.va_norm_type, true, g.va_norm_stride, v))
        glNormal3f(v[0], v[1], v[2]);
    if (g.va_col_en && fetch(g.va_col_ptr, g.va_col_vbo, g.va_col_sz, g.va_col_type, true, g.va_col_stride, v))
        glColor4f(v[0], v[1], v[2], v[3]);
    if (g.va_sec_en && fetch(g.va_sec_ptr, g.va_sec_vbo, g.va_sec_sz, g.va_sec_type, true, g.va_sec_stride, v))
        glSecondaryColor3f(v[0], v[1], v[2]);
    if (g.va_fog_en && fetch(g.va_fog_ptr, g.va_fog_vbo, 1, g.va_fog_type, false, g.va_fog_stride, v)) glFogCoordf(v[0]);
    if (g.va_edge_en && fetch(g.va_edge_ptr, g.va_edge_vbo, 1, GL_UNSIGNED_BYTE, false, g.va_edge_stride, v))
        glEdgeFlag(v[0] != 0.0f);
    for (uint32_t u = 0; u < kMaxTexUnits; ++u) {
        const GlTexUnit& tu = g.tex_units[u];
        if (tu.va_uv_en && fetch(tu.va_uv_ptr, tu.va_uv_vbo, tu.va_uv_sz, tu.va_uv_type, false, tu.va_uv_stride, v))
            glMultiTexCoord4f(GL_TEXTURE0 + u, v[0], v[1], v[2], v[3]);
    }
    if (integers(0)) return;
    if (generic(0, v))
        glVertexAttrib4f(0, v[0], v[1], v[2], v[3]);
    else if (g.va_pos_en && fetch(g.va_pos_ptr, g.va_pos_vbo, g.va_pos_sz, g.va_pos_type, false, g.va_pos_stride, v))
        glVertex4f(v[0], v[1], v[2], v[3]);
}

void glGetVertexAttribfv(GLuint index, GLenum pname, GLfloat* params) {
    if (begin_reject()) return;
    if (index >= kMaxAttribs || !params) return set_err(GL_INVALID_VALUE);
    if (pname == GL_CURRENT_VERTEX_ATTRIB) {
        for (int c = 0; c < 4; ++c) params[c] = __builtin_bit_cast(float, ctx().attr_cur[index][c]);
        return;
    }
    GLint v = 0;
    glGetVertexAttribiv(index, pname, &v);
    params[0] = static_cast<GLfloat>(v);
}

void glGetVertexAttribdv(GLuint index, GLenum pname, GLdouble* params) {
    if (begin_reject()) return;
    if (index >= kMaxAttribs || !params) return set_err(GL_INVALID_VALUE);
    GLfloat v[4] = {};
    glGetVertexAttribfv(index, pname, v);
    for (int c = 0; c < (pname == GL_CURRENT_VERTEX_ATTRIB ? 4 : 1); ++c) params[c] = v[c];
}

void glGetVertexAttribPointerv(GLuint index, GLenum pname, GLvoid** pointer) {
    if (begin_reject()) return;
    if (index >= kMaxAttribs || !pointer) return set_err(GL_INVALID_VALUE);
    if (pname != GL_VERTEX_ATTRIB_ARRAY_POINTER) return set_err(GL_INVALID_ENUM);
    *pointer = const_cast<void*>(ctx().attribs[index].ptr);
}

void glGetVertexAttribiv(GLuint index, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    if (index >= kMaxAttribs || !params) return set_err(GL_INVALID_VALUE);
    if (pname == GL_CURRENT_VERTEX_ATTRIB)
        for (int c = 0; c < 4; ++c) params[c] = static_cast<GLint>(__builtin_bit_cast(float, ctx().attr_cur[index][c]));
    else if (!attrib_get(ctx().attribs, index, pname, *params)) set_err(GL_INVALID_ENUM);
}

// GL_ARB_shader_objects: handles are the GL 2.0 shader and program names (one namespace)
void glDeleteObjectARB(GLuint obj) {
    if (begin_reject()) return;
    if (glIsProgram(obj)) glDeleteProgram(obj);
    else if (glIsShader(obj)) glDeleteShader(obj);
    else if (obj) set_err(GL_INVALID_VALUE);
}

GLuint glGetHandleARB(GLenum pname) {
    if (begin_reject()) return 0u;
    if (pname != GL_PROGRAM_OBJECT_ARB) return set_err(GL_INVALID_ENUM), 0u;
    GLint cur = 0;
    glGetIntegerv(GL_CURRENT_PROGRAM, &cur);
    return static_cast<GLuint>(cur);
}

void glGetObjectParameterivARB(GLuint obj, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    if (!params) return;
    const bool prog = glIsProgram(obj), sh = !prog && glIsShader(obj);
    if (!prog && !sh) return set_err(GL_INVALID_VALUE);
    if (pname == GL_OBJECT_TYPE_ARB) *params = static_cast<GLint>(prog ? GL_PROGRAM_OBJECT_ARB : GL_SHADER_OBJECT_ARB);
    else if (prog) glGetProgramiv(obj, pname, params);
    else glGetShaderiv(obj, pname, params);
}

void glGetObjectParameterfvARB(GLuint obj, GLenum pname, GLfloat* params) {
    if (begin_reject()) return;
    GLint v = 0;
    const ErrScope err;
    glGetObjectParameterivARB(obj, pname, &v);
    if (params && err.ok()) *params = static_cast<GLfloat>(v);
}

void glGetInfoLogARB(GLuint obj, GLsizei maxlen, GLsizei* length, GLchar* log) {
    if (begin_reject()) return;
    if (glIsProgram(obj)) glGetProgramInfoLog(obj, maxlen, length, log);
    else if (glIsShader(obj)) glGetShaderInfoLog(obj, maxlen, length, log);
    else set_err(GL_INVALID_VALUE);
}
