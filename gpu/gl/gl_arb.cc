// GL_ARB_vertex_program and GL_ARB_fragment_program objects, parameters and queries; programs
// compile to shader IR (core/shader/arb) and draw through the programmable pipeline (gl_glsl.cc)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "gl/gl_int.h"
#include <GL/krnl_fp.h>
#include "core/mem.h"

using namespace glint;
namespace arb = gpu::shader::arb;

namespace {

ArbState* A() { return ctx().arb; }

// Stage of a program target, -1 if unknown
int stage_of(GLenum target) {
    if (target == GL_VERTEX_PROGRAM_ARB) return 0;
    if (target == GL_FRAGMENT_PROGRAM_ARB) return 1;
    return -1;
}

void free_prog(ArbProg* p) {
    if (!p) return;
    glsl_arb_forget(*p);
    gpu::destroy(p);
}

ArbProg* lookup(GLuint name) {
    ArbState* st = A();
    return st && name && name <= st->objs.size() ? st->objs[name - 1u] : nullptr;
}

constexpr float kZero[4] = {0.0f, 0.0f, 0.0f, 0.0f};

// Parameter vector of program.env (local = false) or program.local of the bound program; storage grows
// to the highest index written, unwritten parameters read zero
float* param_ptr(GLenum target, GLuint index, bool local, bool write) {
    ArbState* st = A();
    const int s = stage_of(target);
    if (!st || s < 0) return set_err(GL_INVALID_ENUM), nullptr;
    const arb::Limits& l = st->lim[s];
    if (index >= (local ? l.local : l.env)) return set_err(GL_INVALID_VALUE), nullptr;
    gpu::Vec<float>& v = local ? st->cur[s]->local : st->env[s];
    const size_t at = size_t{index} * 4u;
    if (at >= v.size()) {
        if (!write) return const_cast<float*>(kZero);
        const size_t old = v.size();
        if (!v.resize(at + 4u)) return set_err(GL_OUT_OF_MEMORY), nullptr;
        for (size_t k = old; k < v.size(); ++k) v[k] = 0.0f;
    }
    return v.data() + at;
}

void set_param(GLenum target, GLuint index, bool local, float x, float y, float z, float w) {
    if (float* v = param_ptr(target, index, local, true)) {
        flush_tris();
        state_changed(kSgArb);
        v[0] = x, v[1] = y, v[2] = z, v[3] = w;
    }
}

} // namespace

bool glint::arb_init(const abi::PipeCaps& caps) {
    GlContext& g = ctx();
    if (g.arb) return true;
    ArbState* st = gpu::make<ArbState>();
    if (!st) return false;
    st->cur[0] = &st->def[0], st->cur[1] = &st->def[1];
    st->def[0].target = GL_VERTEX_PROGRAM_ARB, st->def[1].target = GL_FRAGMENT_PROGRAM_ARB;
    auto lim = [](uint32_t cap, uint32_t max) { return cap && cap < max ? cap : max; };
    for (uint32_t s = 0; s < 2; ++s) {
        arb::Limits& l = st->lim[s];
        const uint32_t insts = lim(s ? caps.max_fs_insts : caps.max_vs_insts, 16384);
        l.instructions = l.alu = l.tex = l.tex_indirections = insts;
        l.temps = lim(caps.max_temps, 256);
        // Room for the transform, clip planes and fog parameters position invariance and fog options add
        l.param_slots = lim(caps.max_cbuf_vec4s, 4096);
        const uint32_t added = 9u + kMaxClipPlanes;
        l.params = l.param_slots > 2u * added ? l.param_slots - added : l.param_slots / 2u;
        l.env = l.local = l.params;
        l.attribs = s ? 4u + kMaxTexCoords : lim(caps.max_attribs, gpu::pipe::kMaxAttribs);
        l.tex_coords = kMaxTexCoords;
        l.tex_units = lim(caps.max_fs_units, kMaxStageTexUnits);
        l.clip_planes = kMaxClipPlanes;
        l.draw_buffers = max_draw_buffers(g);
        l.program_matrices = kMaxProgramMatrices;
    }
    st->err.push('\0');
    g.arb = st;
    return true;
}

void glint::arb_shutdown() {
    GlContext& g = ctx();
    ArbState* st = g.arb;
    if (!st) return;
    for (ArbProg*& p : st->objs) free_prog(p), p = nullptr;
    glsl_arb_forget(st->def[0]);
    glsl_arb_forget(st->def[1]);
    gpu::destroy(st);
    g.arb = nullptr;
}

// A stage of the GLSL program in use takes precedence over the ARB program (GL 2.0 section 2.15)
const ArbProg* glint::arb_stage(uint32_t stage) {
    const ArbState* st = A();
    if (!st || !misc_cap_on(stage ? GL_FRAGMENT_PROGRAM_ARB : GL_VERTEX_PROGRAM_ARB) || glsl_stage_owned(stage))
        return nullptr;
    return st->cur[stage];
}

bool glint::arb_invalid() {
    for (uint32_t s = 0; s < 2; ++s)
        if (const ArbProg* p = arb_stage(s); p && !p->prg.ok) return true;
    return false;
}

bool glint::draw_invalid() {
    if (ctx().lost || arb_invalid() || units_invalid() || (ctx().core && !ctx().bound_vao) || dual_source_invalid(ctx())) return true;
    return draw_int(ctx()) && !glsl_stage_owned(1) && !arb_stage(1); // EXT_texture_integer, section 3.11
}

bool glint::arb_active() {
    if (glsl_active()) return false;
    for (uint32_t s = 0; s < 2; ++s)
        if (const ArbProg* p = arb_stage(s); p && p->prg.ok) return true;
    return false;
}

extern "C" {

void glGenProgramsARB(GLsizei n, GLuint* programs) {
    ArbState* st = A();
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!st) return set_err(GL_INVALID_OPERATION);
    for (GLsizei k = 0; k < n; ++k) {
        size_t i = 0;
        while (i < st->objs.size() && st->objs[i]) ++i;
        ArbProg* p = gpu::make<ArbProg>();
        if (!p || (i == st->objs.size() && !st->objs.push(nullptr))) {
            gpu::destroy(p);
            return set_err(GL_OUT_OF_MEMORY);
        }
        st->objs[i] = p;
        programs[k] = static_cast<GLuint>(i + 1u);
    }
}

void glDeleteProgramsARB(GLsizei n, const GLuint* programs) {
    ArbState* st = A();
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!st) return;
    for (GLsizei k = 0; k < n; ++k) {
        const GLuint name = programs[k];
        ArbProg* p = lookup(name);
        if (!p) continue;
        flush_tris();
        // A deleted bound program reverts the target to program 0 (ARB_vertex_program section 2.14.1.9)
        for (uint32_t s = 0; s < 2; ++s)
            if (st->cur[s] == p) st->cur[s] = &st->def[s], st->cur_name[s] = 0;
        st->objs[name - 1u] = nullptr;
        free_prog(p);
    }
}

GLboolean glIsProgramARB(GLuint program) {
    if (begin_reject()) return GL_FALSE;
    const ArbProg* p = lookup(program);
    return p && p->bound ? GL_TRUE : GL_FALSE;
}

void glBindProgramARB(GLenum target, GLuint program) {
    state_changed(kSgAll);
    if (gl_compile([=] { glBindProgramARB(target, program); })) return;
    ArbState* st = A();
    const int s = stage_of(target);
    if (s < 0) return set_err(GL_INVALID_ENUM);
    if (!st) return set_err(GL_INVALID_OPERATION);
    ArbProg* p = &st->def[s];
    if (program) {
        p = lookup(program);
        if (!p) {
            // Binding an unused name creates the program object
            while (st->objs.size() < program)
                if (!st->objs.push(nullptr)) return set_err(GL_OUT_OF_MEMORY);
            p = gpu::make<ArbProg>();
            if (!p) return set_err(GL_OUT_OF_MEMORY);
            st->objs[program - 1u] = p;
        }
        if (p->bound && p->target != target) return set_err(GL_INVALID_OPERATION);
        p->target = target, p->bound = true;
    }
    if (st->cur[s] != p) flush_tris();
    st->cur[s] = p, st->cur_name[s] = program;
}

void glProgramStringARB(GLenum target, GLenum format, GLsizei len, const void* string) {
    state_changed(kSgAll);
    if (begin_reject()) return;
    ArbState* st = A();
    const int s = stage_of(target);
    if (s < 0) return set_err(GL_INVALID_ENUM);
    if (format != GL_PROGRAM_FORMAT_ASCII_ARB) return set_err(GL_INVALID_ENUM);
    if (len < 0) return set_err(GL_INVALID_VALUE);
    if (!st) return set_err(GL_INVALID_OPERATION);
    ArbProg& p = *st->cur[s];
    const char* src = static_cast<const char*>(string);
    arb::Program prg;
    const bool ok = arb::compile(s ? gpu::shader::Stage::kFragment : gpu::shader::Stage::kVertex, src,
                                 static_cast<size_t>(len), st->lim[s], prg);
    st->err.clear();
    st->err.append(prg.err.data(), prg.err.size());
    if (st->err.empty() || st->err.back() != '\0') st->err.push('\0');
    st->err_pos = ok ? -1 : static_cast<int32_t>(prg.err_pos);
    if (!ok) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    glsl_arb_forget(p);
    p.prg = static_cast<arb::Program&&>(prg);
    p.src.clear();
    if (!p.src.append(src, static_cast<size_t>(len))) {
        p.prg.ok = false;
        return set_err(GL_OUT_OF_MEMORY);
    }
    p.serial = ++st->serial;
}

void glProgramEnvParameter4fARB(GLenum target, GLuint index, GLfloat x, GLfloat y, GLfloat z, GLfloat w) {
    if (gl_compile([=] { glProgramEnvParameter4fARB(target, index, x, y, z, w); })) return;
    set_param(target, index, false, x, y, z, w);
}
void glProgramEnvParameter4dARB(GLenum target, GLuint index, GLdouble x, GLdouble y, GLdouble z, GLdouble w) {
    glProgramEnvParameter4fARB(target, index, static_cast<float>(x), static_cast<float>(y), static_cast<float>(z),
                               static_cast<float>(w));
}
void glProgramEnvParameter4fvARB(GLenum target, GLuint index, const GLfloat* v) {
    glProgramEnvParameter4fARB(target, index, v[0], v[1], v[2], v[3]);
}
void glProgramEnvParameter4dvARB(GLenum target, GLuint index, const GLdouble* v) {
    glProgramEnvParameter4dARB(target, index, v[0], v[1], v[2], v[3]);
}
void glProgramLocalParameter4fARB(GLenum target, GLuint index, GLfloat x, GLfloat y, GLfloat z, GLfloat w) {
    if (gl_compile([=] { glProgramLocalParameter4fARB(target, index, x, y, z, w); })) return;
    set_param(target, index, true, x, y, z, w);
}
void glProgramLocalParameter4dARB(GLenum target, GLuint index, GLdouble x, GLdouble y, GLdouble z, GLdouble w) {
    glProgramLocalParameter4fARB(target, index, static_cast<float>(x), static_cast<float>(y), static_cast<float>(z),
                                 static_cast<float>(w));
}
void glProgramLocalParameter4fvARB(GLenum target, GLuint index, const GLfloat* v) {
    glProgramLocalParameter4fARB(target, index, v[0], v[1], v[2], v[3]);
}
void glProgramLocalParameter4dvARB(GLenum target, GLuint index, const GLdouble* v) {
    glProgramLocalParameter4dARB(target, index, v[0], v[1], v[2], v[3]);
}

void glGetProgramEnvParameterfvARB(GLenum target, GLuint index, GLfloat* params) {
    if (begin_reject()) return;
    if (const float* v = param_ptr(target, index, false, false))
        for (int c = 0; c < 4; ++c) params[c] = v[c];
}
void glGetProgramEnvParameterdvARB(GLenum target, GLuint index, GLdouble* params) {
    if (begin_reject()) return;
    if (const float* v = param_ptr(target, index, false, false))
        for (int c = 0; c < 4; ++c) params[c] = v[c];
}
void glGetProgramLocalParameterfvARB(GLenum target, GLuint index, GLfloat* params) {
    if (begin_reject()) return;
    if (const float* v = param_ptr(target, index, true, false))
        for (int c = 0; c < 4; ++c) params[c] = v[c];
}
void glGetProgramLocalParameterdvARB(GLenum target, GLuint index, GLdouble* params) {
    if (begin_reject()) return;
    if (const float* v = param_ptr(target, index, true, false))
        for (int c = 0; c < 4; ++c) params[c] = v[c];
}

void glGetProgramivARB(GLenum target, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    ArbState* st = A();
    const int s = stage_of(target);
    if (s < 0) return set_err(GL_INVALID_ENUM);
    if (!st) return set_err(GL_INVALID_OPERATION);
    const ArbProg& p = *st->cur[s];
    const arb::Limits& l = st->lim[s];
    const arb::Usage& u = p.prg.use;
    const bool vp = s == 0;
    auto put = [&](uint32_t v) { *params = static_cast<GLint>(v); };
    switch (pname) {
    case GL_PROGRAM_LENGTH_ARB: return put(static_cast<uint32_t>(p.src.size()));
    case GL_PROGRAM_FORMAT_ARB: return put(GL_PROGRAM_FORMAT_ASCII_ARB);
    case GL_PROGRAM_BINDING_ARB: return put(st->cur_name[s]);
    case GL_PROGRAM_INSTRUCTIONS_ARB: case GL_PROGRAM_NATIVE_INSTRUCTIONS_ARB: return put(u.instructions);
    case GL_MAX_PROGRAM_INSTRUCTIONS_ARB: case GL_MAX_PROGRAM_NATIVE_INSTRUCTIONS_ARB: return put(l.instructions);
    case GL_PROGRAM_TEMPORARIES_ARB: case GL_PROGRAM_NATIVE_TEMPORARIES_ARB: return put(u.temps);
    case GL_MAX_PROGRAM_TEMPORARIES_ARB: case GL_MAX_PROGRAM_NATIVE_TEMPORARIES_ARB: return put(l.temps);
    case GL_PROGRAM_PARAMETERS_ARB: case GL_PROGRAM_NATIVE_PARAMETERS_ARB: return put(u.params);
    case GL_MAX_PROGRAM_PARAMETERS_ARB: case GL_MAX_PROGRAM_NATIVE_PARAMETERS_ARB: return put(l.params);
    case GL_PROGRAM_ATTRIBS_ARB: case GL_PROGRAM_NATIVE_ATTRIBS_ARB: return put(u.attribs);
    case GL_MAX_PROGRAM_ATTRIBS_ARB: case GL_MAX_PROGRAM_NATIVE_ATTRIBS_ARB: return put(l.attribs);
    case GL_MAX_PROGRAM_LOCAL_PARAMETERS_ARB: return put(l.local);
    case GL_MAX_PROGRAM_ENV_PARAMETERS_ARB: return put(l.env);
    case GL_PROGRAM_UNDER_NATIVE_LIMITS_ARB: return put(p.prg.ok ? 1u : 0u);
    default: break;
    }
    if (vp) {
        switch (pname) {
        case GL_PROGRAM_ADDRESS_REGISTERS_ARB: case GL_PROGRAM_NATIVE_ADDRESS_REGISTERS_ARB: return put(u.address);
        case GL_MAX_PROGRAM_ADDRESS_REGISTERS_ARB: case GL_MAX_PROGRAM_NATIVE_ADDRESS_REGISTERS_ARB: return put(l.address);
        default: break;
        }
    } else {
        switch (pname) {
        case GL_PROGRAM_ALU_INSTRUCTIONS_ARB: case GL_PROGRAM_NATIVE_ALU_INSTRUCTIONS_ARB: return put(u.alu);
        case GL_PROGRAM_TEX_INSTRUCTIONS_ARB: case GL_PROGRAM_NATIVE_TEX_INSTRUCTIONS_ARB: return put(u.tex);
        case GL_PROGRAM_TEX_INDIRECTIONS_ARB: case GL_PROGRAM_NATIVE_TEX_INDIRECTIONS_ARB: return put(u.tex_indirections);
        case GL_MAX_PROGRAM_ALU_INSTRUCTIONS_ARB: case GL_MAX_PROGRAM_NATIVE_ALU_INSTRUCTIONS_ARB: return put(l.alu);
        case GL_MAX_PROGRAM_TEX_INSTRUCTIONS_ARB: case GL_MAX_PROGRAM_NATIVE_TEX_INSTRUCTIONS_ARB: return put(l.tex);
        case GL_MAX_PROGRAM_TEX_INDIRECTIONS_ARB: case GL_MAX_PROGRAM_NATIVE_TEX_INDIRECTIONS_ARB:
            return put(l.tex_indirections);
        default: break;
        }
    }
    set_err(GL_INVALID_ENUM);
}

void glGetProgramStringARB(GLenum target, GLenum pname, void* string) {
    if (begin_reject()) return;
    ArbState* st = A();
    const int s = stage_of(target);
    if (s < 0 || pname != GL_PROGRAM_STRING_ARB) return set_err(GL_INVALID_ENUM);
    if (!st) return set_err(GL_INVALID_OPERATION);
    const ArbProg& p = *st->cur[s];
    if (!p.src.empty()) __builtin_memcpy(string, p.src.data(), p.src.size());
}

} // extern "C"

// GL_PROGRAM_ERROR_POSITION_ARB and the program matrix queries
int glint::arb_state(GLenum pname, GLfloat* p) {
    const ArbState* st = A();
    if (!st) return 0;
    switch (pname) {
    case GL_PROGRAM_ERROR_POSITION_ARB: return p[0] = static_cast<float>(st->err_pos), 1;
    case GL_MAX_PROGRAM_MATRICES_ARB: return p[0] = static_cast<float>(kMaxProgramMatrices), 1;
    case GL_MAX_PROGRAM_MATRIX_STACK_DEPTH_ARB: return p[0] = static_cast<float>(kProgMatrixStackDepth), 1;
    case GL_CURRENT_MATRIX_STACK_DEPTH_ARB: {
        const GlContext& g = ctx();
        size_t top = g.mv_top;
        if (g.mat_mode >= GL_MATRIX0_ARB && g.mat_mode < GL_MATRIX0_ARB + kMaxProgramMatrices) top = g.prog_top[g.mat_mode - GL_MATRIX0_ARB];
        else if (g.mat_mode == GL_PROJECTION) top = g.proj_top;
        else if (g.mat_mode == GL_TEXTURE) top = g.tex_units[g.active_tex_unit].tex_top;
        return p[0] = static_cast<float>(top + 1u), 1;
    }
    default: return 0;
    }
}

const char* glint::arb_error_string() {
    const ArbState* st = A();
    return st ? st->err.data() : nullptr;
}


extern "C" int krnlFPBind(const char* source, unsigned bytes, const float (*env)[4], unsigned count) {
    auto& g = ctx();
    if (!hw_fixed(g) || !(g.pipe_caps.fixed_flags & abi::kPipeFixedFragment) ||
        bytes > 16384 || count > 6 || (count && !env) || (!source != !bytes) || (!bytes && count)) return 0;
    gpu::Vec<uint8_t> wire;
    float constants[6][4]{};
    uint32_t slots = 0;
    if (bytes) {
        arb::Limits lim;
        lim.instructions = lim.alu = lim.tex = 64;
        lim.temps = 12;
        lim.params = lim.param_slots = lim.env = 6;
        lim.tex_units = lim.tex_coords = 4;
        arb::Program fp;
        if (!arb::compile(gpu::shader::Stage::kFragment, source, bytes, lim, fp) ||
            fp.fog != arb::Fog::kNone || fp.params.size() > 6 ||
            !gpu::shader::serialize(fp.m, wire) || wire.size() > 16384) return 0;
        for (const auto& p : fp.params) {
            const float* v = p.v;
            if (p.kind == arb::ParamKind::kEnv && p.index < count) v = env[p.index];
            else if (p.kind != arb::ParamKind::kConst) return 0;
            __builtin_memcpy(constants[slots++], v, 16);
        }
    }
    flush_tris();
    if (g.last_error != GL_NO_ERROR) return 0;
    const uint32_t n = wire.size(), words = 3 + slots * 4 + (n + 3) / 4;
    if (words * 4 > kGlCsBytes) return 0;
    cs_reserve(words * 4);
    cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::kPipeFixedFragment, words));
    cs_push(n);
    cs_push(slots);
    for (uint32_t i = 0; i < slots; ++i)
        for (float v : constants[i]) {
            uint32_t bits;
            __builtin_memcpy(&bits, &v, 4);
            cs_push(bits);
        }
    for (uint32_t i = 0; i < n; i += 4) {
        uint8_t b[4]{};
        __builtin_memcpy(b, wire.data() + i, n - i < 4 ? n - i : 4);
        cs_push(abi::rd_le32(b));
    }
    flush_cs(true);
    return g.last_error == GL_NO_ERROR;
}
