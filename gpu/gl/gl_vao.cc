// Vertex array objects and instanced draws (ARB/APPLE_vertex_array_object, ARB_draw_instanced, ARB_instanced_arrays)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The bound object's state lives in GlContext, where the array commands and draws use it; a bind exchanges it.

#include "gl/gl_int.h"
#include "core/util/sw_fmt.h"

namespace glint {

namespace {

GlVao* find_vao(GlContext& g, uint32_t id) { return id && id <= g.vaos.count ? g.vaos[id - 1u] : nullptr; }

void save(const GlContext& g, GlArrayState& s) {
    s.arrays = g;
    for (size_t i = 0; i < kMaxTexUnits; ++i) s.tex[i] = g.tex_units[i];
    for (size_t i = 0; i < gpu::pipe::kMaxAttribs; ++i) s.attribs[i] = g.attribs[i];
    s.ibo = g.bound_ibo;
}

void load(GlContext& g, const GlArrayState& s) {
    static_cast<GlClientArrays&>(g) = s.arrays;
    for (size_t i = 0; i < kMaxTexUnits; ++i) static_cast<GlTexCoordArray&>(g.tex_units[i]) = s.tex[i];
    for (size_t i = 0; i < gpu::pipe::kMaxAttribs; ++i) g.attribs[i] = s.attribs[i];
    g.bound_ibo = s.ibo;
}

bool uses(const GlArrayState& s, uint32_t buf) {
    const GlClientArrays& a = s.arrays;
    bool used = s.ibo == buf || a.va_pos_vbo == buf || a.va_col_vbo == buf || a.va_norm_vbo == buf || a.va_sec_vbo == buf ||
                a.va_fog_vbo == buf || a.va_edge_vbo == buf || a.va_idx_vbo == buf;
    for (size_t i = 0; i < kMaxTexUnits; ++i) used |= s.tex[i].va_uv_vbo == buf;
    for (size_t i = 0; i < gpu::pipe::kMaxAttribs; ++i) used |= s.attribs[i].bind.buf == buf;
    return used;
}

// The first bind of an object selects the ARB or APPLE rules
bool bind_vao(GlContext& g, uint32_t id, bool arb = true) {
    if (id == g.bound_vao) return true;
    if (!g.vao_default && !(g.vao_default = static_cast<GlArrayState*>(usr::malloc(sizeof(GlArrayState)))))
        return set_err(GL_OUT_OF_MEMORY), false;
    GlVao* to = find_vao(g, id);
    GlVao* from = find_vao(g, g.bound_vao);
    save(g, from ? from->state : *g.vao_default);
    load(g, to ? to->state : *g.vao_default);
    g.bound_vao = id;
    if (to && !to->created) to->created = true, to->arb = arb;
    return true;
}

GlVao* new_vao(GlContext& g, uint32_t id) {
    if (id > g.vaos.count && !g.vaos.resize(id)) return set_err(GL_OUT_OF_MEMORY), nullptr;
    auto* v = static_cast<GlVao*>(usr::malloc(sizeof(GlVao)));
    if (!v) return set_err(GL_OUT_OF_MEMORY), nullptr;
    __builtin_memset(static_cast<void*>(v), 0, sizeof(GlVao));
    arrays_init(v->state.arrays, v->state.tex, v->state.attribs);
    return g.vaos[id - 1u] = v;
}

void gen_vaos(GLsizei n, GLuint* ids) {
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    GlContext& g = ctx();
    uint32_t id = 1;
    for (GLsizei i = 0; ids && i < n; ++i) {
        while (find_vao(g, id)) ++id;
        if (!new_vao(g, id)) return;
        ids[i] = id;
    }
}

// Draws without a pipe or in selection and feedback mode, and display lists: one draw per instance
template <class F> void per_instance(GLsizei n, const F& draw) {
    for (GLsizei i = 0; i < n; ++i) draw();
}

bool pipe_draws(const GlContext& g) { return !g.rec_list_id && !fb_mode() && (glsl_active() || ff_pipe_active()); }

} // namespace

void arrays_init(GlClientArrays& a, GlTexCoordArray* tex, GlVertexAttrib* attribs) {
    a = GlClientArrays{};
    a.va_pos_sz = a.va_col_sz = 4, a.va_sec_sz = 3;
    a.va_pos_type = a.va_col_type = a.va_norm_type = a.va_sec_type = a.va_fog_type = a.va_idx_type = GL_FLOAT;
    for (size_t i = 0; tex && i < kMaxTexUnits; ++i) tex[i] = GlTexCoordArray{}, tex[i].va_uv_sz = 4, tex[i].va_uv_type = GL_FLOAT;
    attribs_init(attribs);
}

GlVertexAttrib* vao_attribs(uint32_t id, uint32_t** ibo) {
    GlContext& g = ctx();
    GlVao* v = find_vao(g, id);
    if (id == g.bound_vao) return ibo ? void(*ibo = &g.bound_ibo) : void(), g.attribs;
    GlArrayState* s = !id ? g.vao_default : v && v->created ? &v->state : nullptr;
    if (s && ibo) *ibo = &s->ibo;
    return s ? s->attribs : nullptr;
}

void vao_create(GLsizei n, GLuint* ids) {
    if (begin_reject()) return;
    const ErrScope err;
    gen_vaos(n, ids);
    for (GLsizei i = 0; err.ok() && ids && i < n; ++i) ctx().vaos[ids[i] - 1u]->created = ctx().vaos[ids[i] - 1u]->arb = true;
}

void vao_release() {
    GlContext& g = ctx();
    for (size_t i = 0; i < g.vaos.count; ++i) usr::free(g.vaos[i]);
    g.vaos.release();
    usr::free(g.vao_default);
    g.vao_default = nullptr, g.bound_vao = 0u;
}

// Frees deleted buffers that no array state, texture or feedback object uses any more
void sweep_buffers() {
    GlContext& g = ctx();
    if (!g.deleted_bufs) return;
    g.buffers.each([&](uint32_t id, const GlBuffer& b) {
        if (b.deleted && !buffer_in_vao(id) && !buffer_in_texture(id) && !xfb_uses_buffer(id)) buffer_free(id), --g.deleted_bufs;
    });
}

// Array objects other than the bound one keep a deleted buffer alive (GL 3.0 appendix D.1.2)
bool buffer_in_vao(uint32_t id) {
    const GlContext& g = ctx();
    for (size_t i = 0; i < g.vaos.count; ++i)
        if (g.vaos[i] && i + 1u != g.bound_vao && uses(g.vaos[i]->state, id)) return true;
    return g.bound_vao && g.vao_default && uses(*g.vao_default, id);
}

// Array objects take their arrays from buffers, those of APPLE_vertex_array_object also from client memory
bool array_args(uint32_t types, GLint min_size, GLint max_size, bool bgra, GLint size, GLenum type, GLsizei stride, const void* ptr) {
    GlContext& g = ctx();
    bgra = bgra && size == GL_BGRA;
    if ((!bgra && (size < min_size || size > max_size)) || stride < 0) return set_err(GL_INVALID_VALUE), false;
    const bool packed = (types & kArrPacked) && ctx().glsl && attr_packed(type);
    const bool floats = (types & kArrPackedFloat) && ctx().glsl && type == GL_UNSIGNED_INT_10F_11F_11F_REV;
    if ((packed && !bgra && size != 4) || (floats && size != 3)) return set_err(GL_INVALID_OPERATION), false;
    if (!packed && !floats && (type < GL_BYTE || type > GL_FIXED || !(types >> (type - GL_BYTE) & 1u))) return set_err(GL_INVALID_ENUM), false;
    if (bgra && type != GL_UNSIGNED_BYTE && !packed) return set_err(GL_INVALID_OPERATION), false; // EXT_vertex_array_bgra
    const GlVao* v = find_vao(g, g.bound_vao);
    if (v && v->arb && !g.bound_vbo && ptr) return set_err(GL_INVALID_OPERATION), false;
    return true;
}

// Signed components as GL 2.1 table 2.9 for the other signed types
float packed_comp(uint32_t v, GLenum type, uint32_t c, bool norm) {
    if (type == GL_UNSIGNED_INT_10F_11F_11F_REV) {
        float f[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        gpu::sw::unpack_r11g11b10f(v, f);
        return f[c];
    }
    const uint32_t bits = c < 3u ? 10u : 2u;
    const float max = static_cast<float>((1u << bits) - 1u);
    v <<= 32u - bits - 10u * c;
    if (type == GL_UNSIGNED_INT_2_10_10_10_REV) {
        const float u = static_cast<float>(v >> (32u - bits));
        return norm ? u / max : u;
    }
    const float i = static_cast<float>(static_cast<int32_t>(v) >> (32u - bits));
    return norm ? (2.0f * i + 1.0f) / max : i;
}

bool vao_is_apple() {
    GlContext& g = ctx();
    const GlVao* v = find_vao(g, g.bound_vao);
    return v && !v->arb;
}

// Client attribute group: binds the saved object again; a deleted one comes back only under the APPLE rules
bool vao_restore(uint32_t id, bool apple) {
    GlContext& g = ctx();
    if (id && !find_vao(g, id) && (!apple || !new_vao(g, id))) return false;
    return bind_vao(g, id, !apple);
}

} // namespace glint

using namespace glint;

namespace {
// The first n components of a packed value; false with an error for other types
bool unpack_attr(GLenum type, GLuint v, uint32_t n, bool norm, float out[4], bool floats = false) {
    if (!(floats ? attr_word(type) : attr_packed(type))) return set_err(GL_INVALID_ENUM), false;
    for (uint32_t c = 0; c < 4u; ++c) out[c] = c < n ? packed_comp(v, type, c, norm) : c == 3u ? 1.0f : 0.0f;
    return true;
}
void attrib_packed(GLuint index, GLenum type, GLboolean norm, GLuint v, uint32_t n) {
    float f[4];
    if (unpack_attr(type, v, n, norm, f, true)) glVertexAttrib4f(index, f[0], f[1], f[2], f[3]);
}
void texcoord_packed(GLenum unit, GLenum type, GLuint v, uint32_t n) {
    float f[4];
    if (unpack_attr(type, v, n, false, f)) glMultiTexCoord4f(unit, f[0], f[1], f[2], f[3]);
}
void vertex_packed(GLenum type, GLuint v, uint32_t n) {
    float f[4];
    if (unpack_attr(type, v, n, false, f)) glVertex4f(f[0], f[1], f[2], f[3]);
}
void color_packed(GLenum type, GLuint v, uint32_t n) {
    float f[4];
    if (unpack_attr(type, v, n, true, f)) glColor4f(f[0], f[1], f[2], f[3]);
}
} // namespace

extern "C" {

// GL_ARB_vertex_type_2_10_10_10_rev
void glVertexAttribP1ui(GLuint index, GLenum type, GLboolean normalized, GLuint value) { attrib_packed(index, type, normalized, value, 1u); }
void glVertexAttribP1uiv(GLuint index, GLenum type, GLboolean normalized, const GLuint* value) {
    if (value) glVertexAttribP1ui(index, type, normalized, *value);
}
void glVertexAttribP2ui(GLuint index, GLenum type, GLboolean normalized, GLuint value) { attrib_packed(index, type, normalized, value, 2u); }
void glVertexAttribP2uiv(GLuint index, GLenum type, GLboolean normalized, const GLuint* value) {
    if (value) glVertexAttribP2ui(index, type, normalized, *value);
}
void glVertexAttribP3ui(GLuint index, GLenum type, GLboolean normalized, GLuint value) { attrib_packed(index, type, normalized, value, 3u); }
void glVertexAttribP3uiv(GLuint index, GLenum type, GLboolean normalized, const GLuint* value) {
    if (value) glVertexAttribP3ui(index, type, normalized, *value);
}
void glVertexAttribP4ui(GLuint index, GLenum type, GLboolean normalized, GLuint value) { attrib_packed(index, type, normalized, value, 4u); }
void glVertexAttribP4uiv(GLuint index, GLenum type, GLboolean normalized, const GLuint* value) {
    if (value) glVertexAttribP4ui(index, type, normalized, *value);
}
void glVertexP2ui(GLenum type, GLuint value) { vertex_packed(type, value, 2u); }
void glVertexP2uiv(GLenum type, const GLuint* value) {
    if (value) glVertexP2ui(type, *value);
}
void glVertexP3ui(GLenum type, GLuint value) { vertex_packed(type, value, 3u); }
void glVertexP3uiv(GLenum type, const GLuint* value) {
    if (value) glVertexP3ui(type, *value);
}
void glVertexP4ui(GLenum type, GLuint value) { vertex_packed(type, value, 4u); }
void glVertexP4uiv(GLenum type, const GLuint* value) {
    if (value) glVertexP4ui(type, *value);
}
void glTexCoordP1ui(GLenum type, GLuint coords) { texcoord_packed(GL_TEXTURE0, type, coords, 1u); }
void glTexCoordP1uiv(GLenum type, const GLuint* coords) {
    if (coords) glTexCoordP1ui(type, *coords);
}
void glTexCoordP2ui(GLenum type, GLuint coords) { texcoord_packed(GL_TEXTURE0, type, coords, 2u); }
void glTexCoordP2uiv(GLenum type, const GLuint* coords) {
    if (coords) glTexCoordP2ui(type, *coords);
}
void glTexCoordP3ui(GLenum type, GLuint coords) { texcoord_packed(GL_TEXTURE0, type, coords, 3u); }
void glTexCoordP3uiv(GLenum type, const GLuint* coords) {
    if (coords) glTexCoordP3ui(type, *coords);
}
void glTexCoordP4ui(GLenum type, GLuint coords) { texcoord_packed(GL_TEXTURE0, type, coords, 4u); }
void glTexCoordP4uiv(GLenum type, const GLuint* coords) {
    if (coords) glTexCoordP4ui(type, *coords);
}
void glMultiTexCoordP1ui(GLenum texture, GLenum type, GLuint coords) { texcoord_packed(texture, type, coords, 1u); }
void glMultiTexCoordP1uiv(GLenum texture, GLenum type, const GLuint* coords) {
    if (coords) glMultiTexCoordP1ui(texture, type, *coords);
}
void glMultiTexCoordP2ui(GLenum texture, GLenum type, GLuint coords) { texcoord_packed(texture, type, coords, 2u); }
void glMultiTexCoordP2uiv(GLenum texture, GLenum type, const GLuint* coords) {
    if (coords) glMultiTexCoordP2ui(texture, type, *coords);
}
void glMultiTexCoordP3ui(GLenum texture, GLenum type, GLuint coords) { texcoord_packed(texture, type, coords, 3u); }
void glMultiTexCoordP3uiv(GLenum texture, GLenum type, const GLuint* coords) {
    if (coords) glMultiTexCoordP3ui(texture, type, *coords);
}
void glMultiTexCoordP4ui(GLenum texture, GLenum type, GLuint coords) { texcoord_packed(texture, type, coords, 4u); }
void glMultiTexCoordP4uiv(GLenum texture, GLenum type, const GLuint* coords) {
    if (coords) glMultiTexCoordP4ui(texture, type, *coords);
}
void glColorP3ui(GLenum type, GLuint color) { color_packed(type, color, 3u); }
void glColorP3uiv(GLenum type, const GLuint* color) {
    if (color) glColorP3ui(type, *color);
}
void glColorP4ui(GLenum type, GLuint color) { color_packed(type, color, 4u); }
void glColorP4uiv(GLenum type, const GLuint* color) {
    if (color) glColorP4ui(type, *color);
}
void glNormalP3ui(GLenum type, GLuint coords) {
    float f[4];
    if (unpack_attr(type, coords, 3u, true, f)) glNormal3f(f[0], f[1], f[2]);
}
void glNormalP3uiv(GLenum type, const GLuint* coords) {
    if (coords) glNormalP3ui(type, *coords);
}
void glSecondaryColorP3ui(GLenum type, GLuint color) {
    float f[4];
    if (unpack_attr(type, color, 3u, true, f)) glSecondaryColor3f(f[0], f[1], f[2]);
}
void glSecondaryColorP3uiv(GLenum type, const GLuint* color) {
    if (color) glSecondaryColorP3ui(type, *color);
}

void glGenVertexArrays(GLsizei n, GLuint* arrays) { gen_vaos(n, arrays); }
void glGenVertexArraysAPPLE(GLsizei n, GLuint* arrays) { gen_vaos(n, arrays); }

void glBindVertexArray(GLuint array) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (array && !find_vao(g, array)) return set_err(GL_INVALID_OPERATION); // names come from glGenVertexArrays
    bind_vao(g, array);
}

void glBindVertexArrayAPPLE(GLuint array) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (array && !find_vao(g, array) && !new_vao(g, array)) return;
    bind_vao(g, array, false);
}

void glDeleteVertexArrays(GLsizei n, const GLuint* arrays) {
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    GlContext& g = ctx();
    for (GLsizei i = 0; arrays && i < n; ++i) {
        GlVao* v = find_vao(g, arrays[i]);
        if (!v) continue;
        if (g.bound_vao == arrays[i]) bind_vao(g, 0u);
        label_drop(GL_VERTEX_ARRAY, arrays[i]);
        usr::free(v);
        g.vaos[arrays[i] - 1u] = nullptr;
    }
    sweep_buffers();
}

GLboolean glIsVertexArray(GLuint array) {
    if (begin_reject()) return GL_FALSE;
    const GlVao* v = find_vao(ctx(), array);
    return v && v->created ? GL_TRUE : GL_FALSE;
}

void glVertexAttribDivisor(GLuint index, GLuint divisor) {
    if (begin_reject()) return;
    if (index >= gpu::pipe::kMaxAttribs) return set_err(GL_INVALID_VALUE);
    GlVertexAttrib& a = ctx().attribs[index];
    a.binding = index, a.bind.divisor = divisor;
}

void glDrawArraysInstanced(GLenum mode, GLint first, GLsizei count, GLsizei instances) {
    if (ctx().rec_list_id) return set_err(GL_INVALID_OPERATION); // not allowed in display lists (GL_ARB_draw_instanced)
    if (instances < 0) return set_err(GL_INVALID_VALUE);
    GlContext& g = ctx();
    if (!pipe_draws(g)) return per_instance(instances, [=] { glDrawArrays(mode, first, count); });
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (g.in_begin || draw_invalid()) return set_err(GL_INVALID_OPERATION);
    if (xfb_mode_ok(mode) && fb_draw_ok()) glsl_draw_arrays(mode, first, count, static_cast<uint32_t>(instances));
}

void glDrawElementsInstanced(GLenum mode, GLsizei count, GLenum type, const GLvoid* indices, GLsizei instances) {
    if (ctx().rec_list_id) return set_err(GL_INVALID_OPERATION);
    if (instances < 0) return set_err(GL_INVALID_VALUE);
    GlContext& g = ctx();
    if (!pipe_draws(g)) return per_instance(instances, [=] { glDrawElements(mode, count, type, indices); });
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (g.in_begin || draw_invalid() || (g.core && !g.bound_ibo)) return set_err(GL_INVALID_OPERATION);
    if (xfb_mode_ok(mode) && fb_draw_ok()) glsl_draw_elements(mode, count, type, indices, static_cast<uint32_t>(instances));
}

} // extern "C"
