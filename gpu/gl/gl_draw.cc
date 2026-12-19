// OpenGL client library: GL 1.4/1.5 entry points, VBOs, queries, pixels, and display lists
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_ctx_int.h"

using namespace glint;

// --- GL 1.4 & GL 1.5 Entry Points ---

void glSecondaryColor3f(GLfloat r, GLfloat g_c, GLfloat b) {
    if (core_rejects()) return;
    if (dl_compile_attr([=] { glSecondaryColor3f(r, g_c, b); })) return;
    GlContext& g = ctx();
    g.cur_sec_r = r, g.cur_sec_g = g_c, g.cur_sec_b = b;
}

void glSecondaryColor3fv(const GLfloat* v) {
    if (v) glSecondaryColor3f(v[0], v[1], v[2]);
}

void glSecondaryColorPointer(GLint size, GLenum type, GLsizei stride, const void* ptr) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (!array_args(kArrAll | kArrPacked, 3, 3, true, size, type, stride, ptr)) return;
    GlContext& g = ctx();
    g.va_sec_sz = size;
    g.va_sec_type = type;
    g.va_sec_stride = stride;
    g.va_sec_ptr = ptr;
    g.va_sec_vbo = g.bound_vbo;
}

void glFogCoordf(GLfloat coord) {
    if (core_rejects()) return;
    if (!dl_compile_attr([=] { glFogCoordf(coord); })) ctx().cur_fog_coord = coord;
}
void glFogCoordfv(const GLfloat* coord) {
    if (coord) glFogCoordf(*coord);
}
void glFogCoordPointer(GLenum type, GLsizei stride, const void* ptr) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (!array_args(kArrFloats, 1, 1, false, 1, type, stride, ptr)) return;
    GlContext& g = ctx();
    g.va_fog_type = type;
    g.va_fog_stride = stride;
    g.va_fog_ptr = ptr;
    g.va_fog_vbo = g.bound_vbo;
}

void glMultiDrawArrays(GLenum mode, const GLint* first, const GLsizei* count, GLsizei drawcount) {
    if (!draw_mode_valid(mode)) { set_err(GL_INVALID_ENUM); return; }
    if (drawcount < 0) { set_err(GL_INVALID_VALUE); return; }
    if (!first || !count || drawcount == 0) return;
    for (GLsizei i = 0; i < drawcount; ++i) {
        if (count[i] < 0) { set_err(GL_INVALID_VALUE); return; }
    }
    for (GLsizei i = 0; i < drawcount; ++i) {
        if (count[i] <= 0) continue;
        set_draw_param(kDrawId, static_cast<uint32_t>(i));
        glDrawArrays(mode, first[i], count[i]);
    }
    set_draw_param(kDrawId, 0);
}

void glMultiDrawElements(GLenum mode, const GLsizei* count, GLenum type, const void* const* indices, GLsizei drawcount) {
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (drawcount < 0) return set_err(GL_INVALID_VALUE);
    if (!count || !indices || drawcount == 0) return;
    for (GLsizei i = 0; i < drawcount; ++i)
        if (count[i] < 0) return set_err(GL_INVALID_VALUE);
    for (GLsizei i = 0; i < drawcount; ++i) {
        if (count[i] <= 0) continue;
        set_draw_param(kDrawId, static_cast<uint32_t>(i));
        glDrawElements(mode, count[i], type, indices[i]);
    }
    set_draw_param(kDrawId, 0);
}

void glPointParameterf(GLenum pname, GLfloat param) {
    state_changed(kSgRaster | kSgFf | kSgBuiltin);
    if (gl_compile([=] { glPointParameterf(pname, param); })) return;
    GlContext& g = ctx();
    if (pname == GL_POINT_SPRITE_COORD_ORIGIN) {
        if (param != static_cast<float>(GL_LOWER_LEFT) && param != static_cast<float>(GL_UPPER_LEFT)) return set_err(GL_INVALID_VALUE);
        g.sprite_lower_left = param == static_cast<float>(GL_LOWER_LEFT);
        return;
    }
    float* v = pname == GL_POINT_SIZE_MIN ? &g.point_size_min : pname == GL_POINT_SIZE_MAX ? &g.point_size_max
             : pname == GL_POINT_FADE_THRESHOLD_SIZE ? &g.point_fade_thresh : nullptr;
    if (!v) return set_err(GL_INVALID_ENUM);
    if (param < 0.0f) return set_err(GL_INVALID_VALUE);
    *v = param;
}

void glPointParameterfv(GLenum pname, const GLfloat* params) {
    state_changed(kSgRaster | kSgFf | kSgBuiltin);
    if (gl_compile_data(params, (pname == GL_POINT_DISTANCE_ATTENUATION ? 3u : 1u) * sizeof(GLfloat), [=](const void* d_) { glPointParameterfv(pname, static_cast<const GLfloat*>(d_)); })) return;
    if (!params) return;
    if (pname == GL_POINT_DISTANCE_ATTENUATION) {
        ctx().point_atten[0] = params[0];
        ctx().point_atten[1] = params[1];
        ctx().point_atten[2] = params[2];
    } else {
        glPointParameterf(pname, params[0]);
    }
}

GLboolean glIsBuffer(GLuint buffer) {
    if (begin_reject()) return GL_FALSE;
    const GlBuffer* bp = find_buf(ctx(), buffer);
    return (bp && bp->allocated && bp->bound && !bp->deleted) ? GL_TRUE : GL_FALSE;
}

void glGetBufferSubData(GLenum target, ptrdiff_t offset, ptrdiff_t size, void* data) {
    if (begin_reject()) return;
    uint32_t bid = 0;
    const GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return;
    if (offset < 0 || size < 0 || static_cast<size_t>(offset) > bp->size ||
        static_cast<size_t>(size) > bp->size - static_cast<size_t>(offset))
        return set_err(GL_INVALID_VALUE);
    if (bp->locked()) return set_err(GL_INVALID_OPERATION);
    if (!data || !size || !bp->ptr) return;
    glsl_buffer_sync(bid);
    __builtin_memcpy(data, bp->ptr + static_cast<size_t>(offset), static_cast<size_t>(size));
}

void glGetBufferParameteriv(GLenum target, GLenum pname, GLint* params) {
    GLint64 v = 0;
    const ErrScope err;
    glGetBufferParameteri64v(target, pname, &v);
    if (params && err.ok()) *params = v > 0x7fffffff ? 0x7fffffff : static_cast<GLint>(v);
}

void glGetBufferParameteri64v(GLenum target, GLenum pname, GLint64* params) {
    if (begin_reject()) return;
    if (!params) return;
    const GlBuffer* bp = target_buf(target);
    if (!bp) return;
    // Access of glMapBuffer mappings; glMapBufferRange ones report the one their bits allow
    const GLbitfield rw = bp->map_access & (GL_MAP_READ_BIT | GL_MAP_WRITE_BIT);
    switch (pname) {
    case GL_BUFFER_SIZE:         *params = static_cast<GLint64>(bp->size); break;
    case GL_BUFFER_USAGE:        *params = static_cast<GLint>(bp->usage ? bp->usage : GL_STATIC_DRAW); break;
    case GL_BUFFER_MAPPED:       *params = bp->mapped; break;
    case GL_BUFFER_ACCESS:       *params = static_cast<GLint>(rw == GL_MAP_READ_BIT ? GL_READ_ONLY
                                                              : rw == GL_MAP_WRITE_BIT ? GL_WRITE_ONLY : GL_READ_WRITE); break;
    case GL_BUFFER_ACCESS_FLAGS: *params = static_cast<GLint>(bp->map_access); break;
    case GL_BUFFER_MAP_OFFSET:   *params = static_cast<GLint64>(bp->map_off); break;
    case GL_BUFFER_MAP_LENGTH:   *params = static_cast<GLint64>(bp->map_len); break;
    case GL_BUFFER_IMMUTABLE_STORAGE: *params = bp->immutable; break;
    case GL_BUFFER_STORAGE_FLAGS: *params = bp->storage; break;
    default:                     set_err(GL_INVALID_ENUM); break;
    }
}

void glGetBufferPointerv(GLenum target, GLenum pname, GLvoid** params) {
    if (!params) return;
    if (pname != GL_BUFFER_MAP_POINTER) return set_err(GL_INVALID_ENUM);
    const GlBuffer* bp = target_buf(target);
    if (bp) *params = bp->mapped && bp->ptr ? bp->ptr + bp->map_off : nullptr;
}

bool glint::query_cmd(abi::GpuCmdOp op, uint32_t id, uint32_t type, uint32_t flags) {
    const bool begin = op == abi::GpuCmdOp::kPipeQueryBegin;
    cs_reserve(begin ? 16u : 8u);
    cs_push(abi::gpu_cmd_hdr(op, begin ? 4u : 2u));
    cs_push(id);
    if (begin) cs_push(type), cs_push(flags);
    return true;
}

static QueryPoll query_read(uint32_t id, uint64_t& v) {
    constexpr uint32_t kResOff = 128u;
    GlContext& g = ctx();
    flush_cs();
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kPipeQuery);
    r.handle = id;
    r.cs_shm_id = static_cast<uint32_t>(g.shm_id), r.cs_shm_off = kResOff;
    abi::DrmResp resp{};
    if (!drm_call(r, &resp)) return QueryPoll::kLost;
    const auto* p = reinterpret_cast<const uint8_t*>(g.shm_buf) + kResOff;
    const uint32_t state = abi::rd_le32(p + 4);
    if (state != abi::kPipeQueryReady) return state ? QueryPoll::kLost : QueryPoll::kPending;
    v = abi::rd_le32(p + 8) | uint64_t{abi::rd_le32(p + 12)} << 32;
    return QueryPoll::kReady;
}

// Waits here and not in the server: the kernel ends a server call after 5 s, which a legal draw may exceed
QueryPoll glint::query_poll(uint32_t id, bool wait, uint64_t& v) {
    QueryPoll p = query_read(id, v);
    if (!wait || p != QueryPoll::kPending) return p;
    for (PollWait w; p == QueryPoll::kPending; p = query_read(id, v)) w.pause();
    return p;
}

void glint::query_pause(bool pause) {
    GlContext& g = ctx();
    for (uint32_t t = 0; t < abi::kPipeQueryTypes; ++t) {
        const uint32_t id = t == kQuerySamples || t >= abi::kPipeQueryStatFirst ? g.active_query[t] : 0u;
        const GlQuery* q = find_query(g, id);
        if (!q || !q->on_server) continue;
        if (pause) query_cmd(abi::GpuCmdOp::kPipeQueryEnd, id);
        else query_cmd(abi::GpuCmdOp::kPipeQueryBegin, id, t, abi::kPipeQueryResume);
    }
}

uint32_t glint::stat_target(GLenum target) {
    using QT = abi::PipeQueryType;
    QT t;
    bool stage = true;
    switch (target) {
    case GL_VERTICES_SUBMITTED:                 t = QT::kIaVertices; break;
    case GL_PRIMITIVES_SUBMITTED:               t = QT::kIaPrims; break;
    case GL_VERTEX_SHADER_INVOCATIONS:          t = QT::kVsInvocations; break;
    case GL_TESS_CONTROL_SHADER_PATCHES:        t = QT::kTcsPatches, stage = tess_ok(); break;
    case GL_TESS_EVALUATION_SHADER_INVOCATIONS: t = QT::kTesInvocations, stage = tess_ok(); break;
    case GL_GEOMETRY_SHADER_INVOCATIONS:        t = QT::kGsInvocations, stage = gs_ok(); break;
    case GL_GEOMETRY_SHADER_PRIMITIVES_EMITTED: t = QT::kGsPrims, stage = gs_ok(); break;
    case GL_FRAGMENT_SHADER_INVOCATIONS:        t = QT::kFsInvocations; break;
    case GL_COMPUTE_SHADER_INVOCATIONS:         t = QT::kCsInvocations, stage = compute_ok(); break;
    case GL_CLIPPING_INPUT_PRIMITIVES:          t = QT::kClipInvocations; break;
    case GL_CLIPPING_OUTPUT_PRIMITIVES:         t = QT::kClipPrims; break;
    default:                                    return kNoQueryTarget;
    }
    return stage && stats_ok() ? static_cast<uint32_t>(t) : kNoQueryTarget;
}

// Query objects (GL 2.1 section 4.1.7, EXT_timer_query): names from GenQueries become objects at their first
// BeginQuery, which fixes their target.
static void end_query(GlQuery& q) {
    flush_tris();
    uint32_t& id = *query_slot(q.target, q.stream);
    q.active = false;
    if (query_target(q.target) == kNoQueryTarget) q.result = xfb_count(q.target, q.stream) - q.result, q.pending = q.gpu_part, xfb_count_close();
    else q.pending = q.on_server && query_cmd(abi::GpuCmdOp::kPipeQueryEnd, id);
    id = 0u;
}

void glGenQueries(GLsizei n, GLuint* ids) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!ids) return;
    GLsizei out = 0;
    for (size_t i = 0; i < g.queries.count && out < n; ++i)
        if (!g.queries[i].allocated) g.queries[i] = GlQuery{}, g.queries[i].allocated = true, ids[out++] = static_cast<GLuint>(i + 1u);
    while (out < n) {
        const size_t idx = g.queries.count;
        if (!g.queries.resize(idx + 1u)) return set_err(GL_OUT_OF_MEMORY);
        g.queries[idx].allocated = true;
        ids[out++] = static_cast<GLuint>(idx + 1u);
    }
}

void glDeleteQueries(GLsizei n, const GLuint* ids) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!ids) return;
    for (GLsizei i = 0; i < n; ++i) {
        GlQuery* q = find_query(g, ids[i]);
        if (!q || !q->allocated) continue;
        if (q->active) end_query(*q); // the name becomes unused at once
        if (q->on_server) query_cmd(abi::GpuCmdOp::kPipeQueryDestroy, ids[i]);
        xfb_query_drop(ids[i]);
        label_drop(GL_QUERY, ids[i]);
        *q = GlQuery{};
    }
}

GLboolean glIsQuery(GLuint id) {
    if (begin_reject()) return GL_FALSE;
    GlContext& g = ctx();
    const GlQuery* q = find_query(g, id);
    return q && q->created ? GL_TRUE : GL_FALSE;
}

void glBeginQuery(GLenum target, GLuint id) {
    if (gl_compile([=] { glBeginQuery(target, id); })) return;
    query_start(target, 0u, id);
}
void glint::query_start(GLenum target, uint32_t stream, GLuint id) {
    GlContext& g = ctx();
    uint32_t* cur = query_slot(target, stream);
    if (!cur) return set_err(GL_INVALID_ENUM);
    if (id == 0u || *cur || id == g.cond_query) return set_err(GL_INVALID_OPERATION);
    if (g.core && !(find_query(g, id) && find_query(g, id)->allocated)) return set_err(GL_INVALID_OPERATION);
    // Names never generated are accepted (compatibility profile)
    if (id > g.queries.count && !g.queries.resize(id)) return set_err(GL_OUT_OF_MEMORY);
    GlQuery& q = g.queries[id - 1u];
    // An object keeps its target; one active as another target cannot begin again
    if (q.active || (q.created && q.target != target)) return set_err(GL_INVALID_OPERATION);
    flush_tris(); // earlier geometry is not counted
    q.allocated = q.created = q.active = true;
    q.pending = q.gpu_part = false, q.result = 0u, q.target = target, q.stream = stream;
    *cur = id;
    const uint32_t t = query_target(target);
    xfb_query_drop(id);
    if (t == kNoQueryTarget) xfb_count_close(), q.result = xfb_count(target, stream); // counted on the CPU, the difference is the result
    else if (query_bits(target)) q.on_server = query_cmd(abi::GpuCmdOp::kPipeQueryBegin, id, t);
}

void glQueryCounter(GLuint id, GLenum target) {
    if (gl_compile([=] { glQueryCounter(id, target); })) return;
    GlContext& g = ctx();
    if (target != GL_TIMESTAMP || !query_timer_bits()) return set_err(GL_INVALID_ENUM);
    GlQuery* q = find_query(g, id);
    if (!q || !q->allocated || q->active || (q->created && q->target != target)) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    q->created = true, q->target = target, q->result = 0u;
    q->on_server = query_cmd(abi::GpuCmdOp::kPipeQueryBegin, id, kQueryStamp);
    q->pending = q->on_server && query_cmd(abi::GpuCmdOp::kPipeQueryEnd, id);
}

void glEndQuery(GLenum target) {
    if (gl_compile([=] { glEndQuery(target); })) return;
    query_stop(target, 0u);
}
void glint::query_stop(GLenum target, uint32_t stream) {
    GlContext& g = ctx();
    const uint32_t* cur = query_slot(target, stream);
    if (!cur) return set_err(GL_INVALID_ENUM);
    GlQuery* q = find_query(g, *cur);
    if (!q || q->target != target) return set_err(GL_INVALID_OPERATION); // both occlusion targets share a slot
    end_query(*q);
}

namespace {

// Ended query result; only QUERY_RESULT waits. False also for a QUERY_RESULT_NO_WAIT that is not available
bool query_value(GLuint id, GLenum pname, uint64_t& v) {
    if (begin_reject()) return ctx().lost && pname == GL_QUERY_RESULT_AVAILABLE && (v = GL_TRUE); // ends polling
    GlContext& g = ctx();
    GlQuery* q = find_query(g, id);
    if (!q || !q->created || q->active) return set_err(GL_INVALID_OPERATION), false;
    if (pname == GL_QUERY_TARGET) return v = q->target, true;
    if (pname != GL_QUERY_RESULT && pname != GL_QUERY_RESULT_AVAILABLE && pname != GL_QUERY_RESULT_NO_WAIT) return set_err(GL_INVALID_ENUM), false;
    if (q->pending) {
        uint64_t r = 0u;
        const bool wait = pname == GL_QUERY_RESULT;
        if (query_target(q->target) == kNoQueryTarget && q->target != GL_TIMESTAMP) {
            q->pending = !xfb_query_result(id, wait, q->result);
        } else {
            const QueryPoll p = query_poll(id, wait, r);
            if (p == QueryPoll::kReady) q->result = r;
            q->pending = p == QueryPoll::kPending;
        }
    }
    const uint64_t n = any_samples(q->target) || overflow_target(q->target) ? q->result != 0u : q->result;
    v = pname != GL_QUERY_RESULT_AVAILABLE ? n : (q->pending ? GL_FALSE : GL_TRUE);
    return pname != GL_QUERY_RESULT_NO_WAIT || !q->pending;
}

// To client memory, or at that offset in the buffer of GL_QUERY_BUFFER
template <typename T> void query_get(GLuint id, GLenum pname, T* params, uint64_t max) {
    GlContext& g = ctx();
    GlBuffer* b = g.bound_query_buf ? find_buf(g, g.bound_query_buf) : nullptr;
    const uintptr_t off = reinterpret_cast<uintptr_t>(params);
    if (b && (b->locked() || off > b->size || sizeof(T) > b->size - off)) return set_err(GL_INVALID_OPERATION);
    uint64_t v;
    if (!query_value(id, pname, v)) return;
    const T r = static_cast<T>(v < max ? v : max);
    if (b) {
        glsl_buffer_sync(g.bound_query_buf);
        __builtin_memcpy(b->ptr + off, &r, sizeof(T));
        glsl_buffer_changed(g.bound_query_buf, off, sizeof(T));
    } else if (params) {
        *params = r;
    }
}

} // namespace

// Conditional rendering (GL 3.0 section 2.14): the NO_WAIT modes draw while the result is not known
void glBeginConditionalRender(GLuint id, GLenum mode) {
    if (gl_compile([=] { glBeginConditionalRender(id, mode); })) return;
    GlContext& g = ctx();
    if (mode < GL_QUERY_WAIT || mode > GL_QUERY_BY_REGION_NO_WAIT_INVERTED) return set_err(GL_INVALID_ENUM);
    const bool inverted = mode >= GL_QUERY_WAIT_INVERTED;
    if (inverted) mode -= GL_QUERY_WAIT_INVERTED - GL_QUERY_WAIT;
    const GlQuery* q = find_query(g, id);
    if (g.cond_query) return set_err(GL_INVALID_OPERATION);
    if (!q || !q->created) return set_err(GL_INVALID_VALUE);
    uint64_t known = GL_TRUE, result = 0u;
    const bool wait = mode == GL_QUERY_WAIT || mode == GL_QUERY_BY_REGION_WAIT;
    if (q->active || (query_target(q->target) != kQuerySamples && !overflow_target(q->target))) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    if (!wait && !query_value(id, GL_QUERY_RESULT_AVAILABLE, known)) return;
    if (known && !query_value(id, GL_QUERY_RESULT, result)) return;
    g.cond_query = id, g.cond_discard = known && (result != 0u) == inverted;
}

void glEndConditionalRender() {
    if (gl_compile([] { glEndConditionalRender(); })) return;
    GlContext& g = ctx();
    if (!g.cond_query) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    g.cond_query = 0u, g.cond_discard = false;
}

void glGetQueryObjectiv(GLuint id, GLenum pname, GLint* params) { query_get(id, pname, params, 0x7fffffffu); }
void glGetQueryObjectuiv(GLuint id, GLenum pname, GLuint* params) { query_get(id, pname, params, 0xffffffffu); }
void glGetQueryObjecti64vEXT(GLuint id, GLenum pname, GLint64EXT* params) { query_get(id, pname, params, 0x7fffffffffffffffu); }
void glGetQueryObjectui64vEXT(GLuint id, GLenum pname, GLuint64EXT* params) { query_get(id, pname, params, ~uint64_t{0}); }

void glGetQueryObjecti64v(GLuint id, GLenum pname, GLint64* params) { glGetQueryObjecti64vEXT(id, pname, params); }
void glGetQueryObjectui64v(GLuint id, GLenum pname, GLuint64* params) { glGetQueryObjectui64vEXT(id, pname, params); }

// GL_ARB_polygon_offset_clamp
void glPolygonOffsetClamp(GLfloat factor, GLfloat units, GLfloat clamp) {
    state_changed(kSgRaster);
    if (gl_compile([=] { glPolygonOffsetClamp(factor, units, clamp); })) return;
    GlContext& g = ctx();
    g.poly_offset_factor = factor, g.poly_offset_units = units, g.poly_offset_clamp = clamp;
}
void glPolygonOffsetClampEXT(GLfloat factor, GLfloat units, GLfloat clamp) { glPolygonOffsetClamp(factor, units, clamp); }
void glPolygonOffset(GLfloat factor, GLfloat units) { glPolygonOffsetClamp(factor, units, 0.0f); }

namespace {
// Colour buffer selection: GL_NONE or a colour attachment on framebuffer objects, front / back on the window
bool color_buffer_ok(GLenum mode, bool fbo) {
    if (mode == GL_NONE) return true;
    if (mode >= GL_COLOR_ATTACHMENT0 && mode < GL_COLOR_ATTACHMENT0 + 32) { // the tokens OpenGL 4.5 defines
        if (fbo && mode - GL_COLOR_ATTACHMENT0 < max_draw_buffers(ctx())) return true;
        set_err(GL_INVALID_OPERATION);
        return false;
    }
    const bool win = mode == GL_FRONT || mode == GL_BACK || mode == GL_LEFT || mode == GL_FRONT_LEFT ||
                     mode == GL_BACK_LEFT || mode == GL_FRONT_AND_BACK;
    if (win && !fbo) return true;
    // Right (stereo) and auxiliary buffers name buffers a mono window without aux buffers lacks
    const bool absent = mode == GL_RIGHT || mode == GL_FRONT_RIGHT || mode == GL_BACK_RIGHT ||
                        (mode >= GL_AUX0 && mode < GL_AUX0 + 4u);
    set_err(win || absent ? GL_INVALID_OPERATION : GL_INVALID_ENUM);
    return false;
}
} // namespace

namespace {
// Draw buffers of the bound draw framebuffer; the rest become GL_NONE
void set_draw_buffers(GlContext& g, GlFbo* f, const GLenum* bufs, uint32_t n) {
    flush_tris();
    GLenum* d = f ? f->draw_bufs : g.draw_bufs;
    for (uint32_t i = 0; i < kMaxDrawBuffers; ++i) d[i] = i < n ? bufs[i] : GL_NONE;
    if (f) {
        fb_update();
    } else {
        g.front_drawn |= draws_front(g);
        g.state_dirty = true;
        fb_color_write();
    }
}
} // namespace

void glDrawBuffer(GLenum mode) {
    state_changed(kSgFrag);
    if (gl_compile([=] { glDrawBuffer(mode); })) return;
    GlContext& g = ctx();
    GlFbo* f = find_fbo(g, g.bound_fbo);
    if (!color_buffer_ok(mode, f != nullptr)) return;
    const GLenum bufs[1] = {mode};
    set_draw_buffers(g, f, bufs, 1u);
}

// Draw buffer list (GL 2.1 section 4.2.1): fragment colour i goes to bufs[i], gl_FragColor to all of them
void glDrawBuffers(GLsizei n, const GLenum* bufs) {
    state_changed(kSgFrag);
    if (gl_compile_data(bufs, (n > 0 ? static_cast<size_t>(n) : 0u) * sizeof(GLenum), [=](const void* d_) { glDrawBuffers(n, static_cast<const GLenum*>(d_)); })) return;
    GlContext& g = ctx();
    if (n < 0 || static_cast<uint32_t>(n) > max_draw_buffers(g)) return set_err(GL_INVALID_VALUE);
    if (n && !bufs) return;
    GlFbo* f = find_fbo(g, g.bound_fbo);
    for (GLsizei i = 0; i < n; ++i) {
        const GLenum b = bufs[i];
        if (b == GL_BACK && es31_ok()) { // the left one
            if (f || n != 1) return set_err(GL_INVALID_OPERATION);
            break;
        }
        // Buffers that name several colour buffers are not accepted, nor one buffer twice
        if (b == GL_FRONT || b == GL_BACK || b == GL_LEFT || b == GL_RIGHT || b == GL_FRONT_AND_BACK)
            return set_err(GL_INVALID_ENUM);
        if (!color_buffer_ok(b, f != nullptr)) return;
        for (GLsizei k = 0; k < i; ++k)
            if (b != GL_NONE && bufs[k] == b) return set_err(GL_INVALID_OPERATION);
    }
    set_draw_buffers(g, f, bufs, static_cast<uint32_t>(n));
}

void glReadBuffer(GLenum mode) {
    if (gl_compile([=] { glReadBuffer(mode); })) return;
    GlContext& g = ctx();
    GlFbo* f = find_fbo(g, g.read_fbo);
    if (!color_buffer_ok(mode, f != nullptr)) return;
    if (f) {
        f->read_buf = mode;
        fb_update();
    } else {
        g.read_buffer = mode;
    }
}

// The word before the data is the address of the allocation
uint8_t* glint::buffer_alloc(size_t bytes) {
    constexpr size_t kHead = sizeof(void*) + kMapAlign - 1u;
    if (bytes > ~size_t{0} - kHead) return nullptr;
    auto* raw = static_cast<uint8_t*>(usr::malloc(bytes + kHead));
    if (!raw) return nullptr;
    auto* p = reinterpret_cast<uint8_t*>((reinterpret_cast<uintptr_t>(raw) + kHead) & ~uintptr_t{kMapAlign - 1u});
    __builtin_memcpy(p - sizeof(void*), &raw, sizeof(void*));
    return p;
}

void glint::buffer_release(uint8_t* p) {
    void* raw = nullptr;
    if (p) __builtin_memcpy(&raw, p - sizeof(void*), sizeof(void*));
    usr::free(raw);
}

void glint::buffer_free(uint32_t id) {
    GlBuffer* b = find_buf(ctx(), id);
    if (!b) return;
    glsl_buffer_deleted(id);
    buffer_release(b->ptr), usr::free(b->seen);
    *b = GlBuffer{};
    ctx().buf_names.remove(id);
}

void glint::tex_gen_mips(GlTexture& t) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    if (comp_find(t, 0u, t.target == GL_TEXTURE_CUBE_MAP ? 0u : kCubeFaces)) {
        comp_gen_mips(t);
        g.state_dirty = true;
        return;
    }
    // Generated levels replace compressed images of an earlier format
    const uint32_t lo = t.base_level > 0 ? static_cast<uint32_t>(t.base_level) : 0u;
    for (uint32_t l = lo + 1u; l < abi::kMaxTexLevels && (t.max_level < 0 || l <= static_cast<uint32_t>(t.max_level)); ++l)
        for (uint32_t f = 0; f <= kCubeFaces; ++f) comp_drop(t.serial, l, f);
    t.has_mips = true;
    if (!t.gem_handle) { // only the triangle commands need the plain BO
        if (g.glsl && t.pipe_handle && (t.pipe_defined & 1u)) glsl_tex_gen_mips(t);
        g.state_dirty = true;
        return;
    }
    cs_reserve(8u);
    cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexGenMips, 2u));
    cs_push(t.gem_handle);
    // The typed copy reduces its own levels when its base level is current
    if (g.glsl && t.pipe_handle && (t.pipe_defined & 1u) && !(t.pipe_stale & kPipeStaleBase)) glsl_tex_gen_mips(t);
    else t.pipe_stale |= kPipeStaleMips;
    g.state_dirty = true;
}

void glGenerateMipmap(GLenum target) {
    state_changed(kSgTexObj);
    if (begin_reject()) return;
    if (tex_img_tgt(target) == kTgtCount || target == GL_TEXTURE_RECTANGLE) return set_err(GL_INVALID_ENUM);
    GlContext& g = ctx();
    if (!g.ready) return;
    GlTexture* tp = find_tex(g, g.tex_units[g.active_tex_unit].bound[tex_tgt(target)]);
    if (tp && (fmt_is_int(color_fmt(tp->ifmt)) || tp->base_fmt == GL_DEPTH_STENCIL || tp->base_fmt == GL_STENCIL_INDEX)) // do not filter, as in Mesa
        return set_err(GL_INVALID_OPERATION);
    // Cube maps: per face, from a cube complete base level (ARB_framebuffer_object)
    if (target == GL_TEXTURE_CUBE_MAP) {
        if (!tp || !(tp->pipe_defined & 1u)) return set_err(GL_INVALID_OPERATION);
        flush_tris();
        tex_resolve(*tp);
        tex_gen_mips(*tp);
        return tex_changed(*tp);
    }
    if (!tp || (!tp->gem_handle && !(g.glsl && tp->pipe_handle)) ||
        (tp->width <= 1u && tp->height <= 1u && tp->depth <= 1u))
        return;
    flush_tris();
    tex_resolve(*tp);
    tex_gen_mips(*tp);
    tex_changed(*tp);
}

// Reloads the pipe copy from the texture BO after GPU-side copies or mip generation.
void glint::tex_pipe_refresh(GlTexture& t) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    const uint8_t stale = t.pipe_stale;
    t.pipe_stale = 0u;
    if (!g.glsl || !g.shm_buf || !t.gem_handle || !t.pipe_handle) return;
    if ((t.gem_stale || !(stale & kPipeStaleBase)) && (t.pipe_defined & 1u)) {
        if (stale & kPipeStaleMips) glsl_tex_gen_mips(t);
        return;
    }
    flush_tris();
    flush_cs();
    const uint32_t w0 = t.width, h0 = t.height;
    auto* cur = static_cast<uint32_t*>(usr::malloc(static_cast<size_t>(w0) * h0 * 4u));
    if (!cur) { set_err(GL_OUT_OF_MEMORY); return; }
    RectReader rd(t.gem_handle, 0u, 0u, 0u, w0, h0);
    for (ReadTile tile; rd.next(tile);)
        for (uint32_t r = 0u; r < tile.h; ++r)
            __builtin_memcpy(cur + static_cast<size_t>(tile.y + r) * w0 + tile.x, tile.row(r), size_t{tile.w} * 4u);
    if (stale & kPipeStaleBase) glsl_tex_image(t, 0u, 0u, 0u, w0, h0, w0, GL_BGRA, GL_UNSIGNED_BYTE, cur, false, false);
    if (!(stale & kPipeStaleMips)) { usr::free(cur); return; }
    // The pipe copy carries the full chain; rebuild it from the base level with the same 2x2 box filter.
    uint32_t cw = w0, ch = h0;
    for (uint32_t lvl = 1u; (cw > 1u || ch > 1u) && lvl < t.pipe_levels; ++lvl) {
        const uint32_t nw = (cw > 1u) ? (cw >> 1) : 1u;
        const uint32_t nh = (ch > 1u) ? (ch >> 1) : 1u;
        auto* nxt = static_cast<uint32_t*>(usr::malloc(static_cast<size_t>(nw) * nh * 4u));
        if (!nxt) break;
        for (uint32_t y = 0u; y < nh; ++y) {
            const uint32_t sy0 = (y * 2u < ch) ? (y * 2u) : (ch - 1u);
            const uint32_t sy1 = (sy0 + 1u < ch) ? (sy0 + 1u) : sy0;
            for (uint32_t x = 0u; x < nw; ++x) {
                const uint32_t sx0 = (x * 2u < cw) ? (x * 2u) : (cw - 1u);
                const uint32_t sx1 = (sx0 + 1u < cw) ? (sx0 + 1u) : sx0;
                const uint32_t p[4] = {cur[static_cast<size_t>(sy0) * cw + sx0], cur[static_cast<size_t>(sy0) * cw + sx1],
                                       cur[static_cast<size_t>(sy1) * cw + sx0], cur[static_cast<size_t>(sy1) * cw + sx1]};
                uint32_t out = 0u;
                for (uint32_t sh = 0u; sh < 32u; sh += 8u) {
                    const uint32_t sum = ((p[0] >> sh) & 0xFFu) + ((p[1] >> sh) & 0xFFu) +
                                         ((p[2] >> sh) & 0xFFu) + ((p[3] >> sh) & 0xFFu) + 2u;
                    out |= ((sum >> 2) & 0xFFu) << sh;
                }
                nxt[static_cast<size_t>(y) * nw + x] = out;
            }
        }
        glsl_tex_image(t, lvl, 0u, 0u, nw, nh, nw, GL_BGRA, GL_UNSIGNED_BYTE, nxt, true, false);
        usr::free(cur);
        cur = nxt;
        cw = nw;
        ch = nh;
    }
    usr::free(cur);
}

static void copy_tex_sub_pipe2d(uint32_t k, uint32_t face, GLint level, GLint xoffset, GLint yoffset, GLint x, GLint y,
                                GLsizei width, GLsizei height) {
    GlTexture* tp = pipe2d_sub_args(k, face, level, xoffset, yoffset, width, height);
    if (!tp) return;
    if (comp_find(*tp, static_cast<uint32_t>(level), face))
        return comp_copy_sub_image(*tp, k, face, static_cast<uint32_t>(level), xoffset, yoffset, 0, x, y, width, height);
    copy_to_pipe(*tp, static_cast<uint32_t>(level), face < kCubeFaces ? face : 0u, xoffset, yoffset, x, y, width, height);
    if (level == 0 && tp->auto_mips && k != kTgtRect) tex_gen_mips(*tp);
}

void glCopyTexSubImage2D(GLenum target, GLint level, GLint xoffset, GLint yoffset,
                         GLint x, GLint y, GLsizei width, GLsizei height) {
    state_changed(kSgTexObj);
    if (gl_compile([=] { glCopyTexSubImage2D(target, level, xoffset, yoffset, x, y, width, height); })) return;
    if (uint32_t k, face; pipe2d_target(target, k, face)) return copy_tex_sub_pipe2d(k, face, level, xoffset, yoffset, x, y, width, height);
    if (target == GL_TEXTURE_1D_ARRAY) return copy_sub_1d_array(level, xoffset, yoffset, x, y, width, height);
    if (target != GL_TEXTURE_2D) return set_err(GL_INVALID_ENUM);
    copy_tex_sub_12(target, level, xoffset, yoffset, x, y, width, height);
}

void glint::copy_tex_sub_12(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLint x, GLint y, GLsizei width,
                            GLsizei height) {
    GlContext& g = ctx();
    if (!old_3d(g)) return copy_tex_sub_pipe2d(tex_tgt(target), kCubeFaces, level, xoffset, yoffset, x, y, width, height);
    GlTexture* tp = sub_rect_tex(target, level, xoffset, yoffset, width, height);
    if (!tp || tp->gem_handle == 0u || !fb_read_pixels_ok() || !width || !height) return;
    if (comp_find(*tp, static_cast<uint32_t>(level), kCubeFaces))
        return comp_copy_sub_image(*tp, kTgt2D, kCubeFaces, static_cast<uint32_t>(level), xoffset, yoffset, 0, x, y, width,
                                   height);
    flush_tris();
    tex_resolve(*tp);
    if (depth_base(tp->base_fmt)) return copy_depth_12(*tp, static_cast<uint32_t>(level), xoffset, yoffset, x, y,
                                                       width, height);
    if (!read_class_ok(color_fmt(tp->ifmt))) return;

    // Level 0 copies stay on the GPU: the read framebuffer rect goes straight into the texture BO.
    const uint32_t fb_w = fb_read_width(g), fb_h = fb_read_height(g);
    const uint32_t tw = tp->width, th = tp->height;
    if (level == 0 && g.ready && fmt_renderable(color_fmt(tp->ifmt)) && x >= 0 && y >= 0 && static_cast<uint32_t>(x) <= fb_w &&
        static_cast<uint32_t>(width) <= fb_w - static_cast<uint32_t>(x) && static_cast<uint32_t>(y) <= fb_h &&
        static_cast<uint32_t>(height) <= fb_h - static_cast<uint32_t>(y) && static_cast<uint32_t>(xoffset) <= tw &&
        static_cast<uint32_t>(width) <= tw - static_cast<uint32_t>(xoffset) && static_cast<uint32_t>(yoffset) <= th &&
        static_cast<uint32_t>(height) <= th - static_cast<uint32_t>(yoffset)) {
        const uint32_t col_bo = fb_read_color(g);
        if (!col_bo) return set_err(GL_INVALID_OPERATION);
        // The fixed-function copy takes plain surfaces only
        const bool typed = tp->pipe_fmt != kColorFmt || (g.read_fbo && g.rfb.color_fmt != kColorFmt);
        if (tp->pipe_handle && typed) {
            if (tp->pipe_stale) tex_pipe_refresh(*tp);
            // Bottom-up GL rows of the read buffer to the texture's bottom-up rows
            const int32_t d[4] = {xoffset, yoffset, xoffset + width, yoffset + height};
            const int32_t top = static_cast<int32_t>(fb_h);
            const bool up = read_up(g);
            const int32_t s[4] = {x, up ? y : top - y, x + width, up ? y + height : top - (y + height)};
            const GlImagePlace src = fb_color_place(g);
            const uint32_t clip[4] = {0u, 0u, tw, th};
            glsl_blit(tp->pipe_handle, tp->view_level, src.handle, src.level, d, s, clip, abi::kPipeBlitColor, false, tp->view_layer, src.layer,
                      raw_view(tex_view_fmt(*tp), tp->pipe_fmt), g.read_fbo ? raw_view(src.view, g.rfb.color_fmt) : abi::PipeFmt::kNone);
            tp->pipe_defined |= 1u;
            tp->gem_stale = true;
            if (tp->auto_mips) tex_gen_mips(*tp);
            g.state_dirty = true;
            tex_changed(*tp);
            return;
        }
        cs_reserve(44u);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexCopy, 11u));
        cs_push(tp->gem_handle);
        cs_push(0u);
        cs_push(static_cast<uint32_t>(xoffset));
        cs_push(static_cast<uint32_t>(yoffset));
        cs_push(col_bo != 0u ? col_bo : abi::kDrmHandleScanout);
        cs_push(static_cast<uint32_t>(x));
        cs_push(fb_h - static_cast<uint32_t>(y + height));
        cs_push(static_cast<uint32_t>(width));
        cs_push(static_cast<uint32_t>(height));
        cs_push(abi::kTexCopyFlipY | uint32_t{tex_copy_base(tp->base_fmt)} << abi::kTexCopyBaseShift);
        tp->pipe_stale |= kPipeStaleBase;
        if (tp->auto_mips) tex_gen_mips(*tp);
        g.state_dirty = true;
        tex_changed(*tp);
        return;
    }

    GLenum format, type;
    copy_transfer(color_fmt(tp->ifmt), format, type);
    const size_t nbytes = static_cast<size_t>(width) * static_cast<size_t>(height) * px_bytes(format, type);
    auto* tmp = static_cast<uint8_t*>(usr::malloc(nbytes));
    if (!tmp) { set_err(GL_OUT_OF_MEMORY); return; }

    // Temporarily save pack/unpack pixel store so glReadPixels + upload use tight packing
    const uint32_t pa = g.pack_align, pr = g.pack_row_len, px = g.pack_skip_px, py = g.pack_skip_rows;
    const GLenum clamp = g.clamp_color[2]; // glReadPixels alone clamps
    g.pack_align = 1u; g.pack_row_len = 0u; g.pack_skip_px = 0u; g.pack_skip_rows = 0u; g.clamp_color[2] = GL_FALSE;
    read_pixels(x, y, width, height, format, type, tmp);
    g.clamp_color[2] = clamp; g.pack_align = pa; g.pack_row_len = pr; g.pack_skip_px = px; g.pack_skip_rows = py;

    if (level <= 4) {
        upload_tex_subrect(tp->gem_handle, static_cast<uint32_t>(level), tp->tex_fmt, tp->base_fmt,
                           static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset),
                           static_cast<uint32_t>(width), static_cast<uint32_t>(height),
                           format, type, tmp, false);
    }
    glsl_tex_image(*tp, static_cast<uint32_t>(level), static_cast<uint32_t>(xoffset),
                   static_cast<uint32_t>(yoffset), static_cast<uint32_t>(width),
                   static_cast<uint32_t>(height), static_cast<uint32_t>(width),
                   format, type, tmp, false, false);
    usr::free(tmp);
    if (level == 0 && tp->auto_mips) tex_gen_mips(*tp);
    tex_changed(*tp);
}

// Copies a framebuffer rectangle to the raster position (section 4.3.3); the pixel transfer operations
// apply once, when the read pixels are drawn.
void glCopyPixels(GLint x, GLint y, GLsizei w, GLsizei h, GLenum type) {
    if (core_rejects()) return;
    if (gl_compile([=] { glCopyPixels(x, y, w, h, type); })) return;
    GlContext& g = ctx();
    if (w < 0 || h < 0) { set_err(GL_INVALID_VALUE); return; }
    const GLenum format = type == GL_COLOR ? GL_RGBA : type == GL_DEPTH ? GL_DEPTH_COMPONENT
                        : type == GL_STENCIL ? GL_STENCIL_INDEX
                        : type == GL_DEPTH_STENCIL && g.glsl ? GL_DEPTH_STENCIL : GL_NONE; // EXT_packed_depth_stencil
    if (format == GL_NONE) { set_err(GL_INVALID_ENUM); return; }
    const bool both = type == GL_DEPTH_STENCIL;
    if (g.in_begin || ((type == GL_DEPTH || both) && !active_has_depth(g)) ||
        ((type == GL_STENCIL || both) && !active_has_stencil(g))) {
        set_err(GL_INVALID_OPERATION);
        return;
    }
    if (draw_invalid()) return set_err(GL_INVALID_OPERATION);
    if (!fb_raster_ok() || !fb_read_pixels_ok() || !g.raster_valid || fb_raster(GL_COPY_PIXEL_TOKEN) || !w || !h) return;
    const bool f32 = read_zs_fmt(g) == abi::PipeFmt::kZ32FloatS8X24Uint;
    const GLenum dtype = both ? (f32 ? GL_FLOAT_32_UNSIGNED_INT_24_8_REV : GL_UNSIGNED_INT_24_8)
                       : type == GL_STENCIL ? GL_UNSIGNED_INT : GL_FLOAT;
    gpu::Vec<uint8_t> buf;
    if (!buf.resize(size_t{static_cast<uint32_t>(w)} * static_cast<uint32_t>(h) * px_bytes(format, dtype))) {
        set_err(GL_OUT_OF_MEMORY);
        return;
    }
    raw_read(x, y, w, h, format, dtype, buf.data());
    pixels_draw(w, h, format, dtype, buf.data(), false);
}

glint::PlainTransfer::PlainTransfer() {
    GlContext& g = ctx();
    pack[0] = g.pack_align, pack[1] = g.pack_row_len, pack[2] = g.pack_skip_px, pack[3] = g.pack_skip_rows;
    for (int i = 0; i < 4; ++i) scale[i] = g.px_scale[i], bias[i] = g.px_bias[i];
    dscale = g.depth_scale, dbias = g.depth_bias, shift = g.index_shift, offset = g.index_offset;
    map_c = g.map_color, map_s = g.map_stencil;
    g.map_color = g.map_stencil = false;
    clamp = g.clamp_color[2], g.clamp_color[2] = GL_FALSE;
    g.pack_align = 4, g.pack_row_len = g.pack_skip_px = g.pack_skip_rows = 0;
    for (int i = 0; i < 4; ++i) g.px_scale[i] = 1.0f, g.px_bias[i] = 0.0f;
    g.depth_scale = 1.0f, g.depth_bias = 0.0f, g.index_shift = g.index_offset = 0;
}

glint::PlainTransfer::~PlainTransfer() {
    GlContext& g = ctx();
    g.pack_align = pack[0], g.pack_row_len = pack[1], g.pack_skip_px = pack[2], g.pack_skip_rows = pack[3];
    for (int i = 0; i < 4; ++i) g.px_scale[i] = scale[i], g.px_bias[i] = bias[i];
    g.depth_scale = dscale, g.depth_bias = dbias, g.index_shift = shift, g.index_offset = offset;
    g.map_color = map_c, g.map_stencil = map_s, g.clamp_color[2] = clamp;
}

void glint::raw_read(GLint x, GLint y, GLsizei w, GLsizei h, GLenum format, GLenum type, void* dst) {
    const PlainTransfer plain;
    read_pixels(x, y, w, h, format, type, dst);
}

void glReadPixels(GLint x, GLint y, GLsizei width, GLsizei height, GLenum format, GLenum type, GLvoid* pixels) {
    const void* p = pixels;
    if (!px_buffer_ptr(true, format, type, width, height, 0, p)) return;
    if (begin_reject()) return;
    read_pixels(x, y, width, height, format, type, const_cast<void*>(p));
    px_buffer_written();
}

namespace {

// One row of B8G8R8A8 words as 8-bit BGR(A) or RGB(A)
void read_row(uint8_t* d, const uint32_t* s, uint32_t n, bool bgr, bool has_alpha, bool four) {
    const uint32_t a = has_alpha ? 0u : 0xff000000u;
    auto word = [&](uint32_t p) { return (bgr ? p : (p & 0xff00ff00u) | (p >> 16 & 0xffu) | (p & 0xffu) << 16) | a; };
    if (four) {
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t v = abi::cpu_to_le32(word(s[i]));
            __builtin_memcpy(d + size_t{i} * 4u, &v, 4);
        }
        return;
    }
    for (uint32_t i = 0; i < n; ++i, d += 3) {
        const uint32_t v = word(s[i]);
        d[0] = static_cast<uint8_t>(v), d[1] = static_cast<uint8_t>(v >> 8), d[2] = static_cast<uint8_t>(v >> 16);
    }
}

} // namespace

PxRow glint::px_row_kind(abi::PipeFmt fmt, GLenum base, GLenum format, GLenum type) {
    if (!px_plain()) return PxRow::kNone;
    if (raw_fmt(fmt) == kColorFmt && type == GL_UNSIGNED_BYTE && (base == GL_RGBA || base == GL_RGB) &&
        (format == GL_RGBA || format == GL_BGRA || format == GL_RGB || format == GL_BGR))
        return PxRow::kBytes;
    const bool red = base == GL_RED || base == GL_RG || base == GL_RGB || base == GL_RGBA;
    if (raw_fmt(fmt) == kColorFmt && type == GL_UNSIGNED_BYTE && red && (format == GL_RED || (format == GL_RG && base != GL_RED))) return PxRow::kRed;
    if (base != GL_RGBA || format != GL_RGBA) return PxRow::kNone;
    if (fmt == abi::PipeFmt::kR32G32B32A32Float) return type == GL_FLOAT ? PxRow::kFloats : PxRow::kNone;
    if (fmt != abi::PipeFmt::kR16G16B16A16Float) return PxRow::kNone;
    return type == GL_FLOAT ? PxRow::kHalfFloats : type == GL_HALF_FLOAT ? PxRow::kHalves : PxRow::kNone;
}

void glint::px_row(PxRow kind, uint8_t* d, const uint32_t* s, uint32_t n, GLenum format, bool has_alpha) {
    if (kind == PxRow::kRed) {
        if (format == GL_RED)
            for (uint32_t i = 0; i < n; ++i) d[i] = static_cast<uint8_t>(s[i] >> 16);
        else
            for (size_t i = 0; i < n; ++i) d[2 * i] = static_cast<uint8_t>(s[i] >> 16), d[2 * i + 1] = static_cast<uint8_t>(s[i] >> 8);
        return;
    }
    if (kind == PxRow::kFloats) return void(__builtin_memcpy(d, s, size_t{n} * 16u));
    if (kind == PxRow::kHalves || kind == PxRow::kHalfFloats) {
        for (size_t i = 0; i < size_t{n} * 4u; ++i) { // client rows may be unaligned
            const auto h = static_cast<uint16_t>(s[i / 2] >> (i & 1) * 16);
            const float f = gpu::sw::h2f(h);
            if (kind == PxRow::kHalves) __builtin_memcpy(d + i * 2u, &h, 2);
            else __builtin_memcpy(d + i * 4u, &f, 4);
        }
        return;
    }
    read_row(d, s, n, format == GL_BGRA || format == GL_BGR, has_alpha, format == GL_RGBA || format == GL_BGRA);
}

void glint::read_pixels(GLint x, GLint y, GLsizei width, GLsizei height, GLenum format, GLenum type, GLvoid* pixels) {
    GlContext& g = ctx();
    // Argument errors of GL 2.1 section 4.3.2
    if (width < 0 || height < 0) return set_err(GL_INVALID_VALUE);
    const bool packed_ds = format == GL_DEPTH_STENCIL;
    if (format == GL_INTENSITY) return set_err(GL_INVALID_ENUM);
    // RGBA mode: no colour index reads (GL 2.1 section 4.3.2)
    if (format == GL_COLOR_INDEX) return set_err(GL_INVALID_OPERATION);
    if (const GLenum e = px_error(format, type)) return set_err(e);
    if (!fb_read_pixels_ok()) return;
    const bool depth = format == GL_DEPTH_COMPONENT || packed_ds, stencil = format == GL_STENCIL_INDEX || packed_ds;
    const uint32_t zs = fb_read_zs(g);
    const bool has_d = g.read_fbo ? g.rfb.depth : zs != 0u;
    const bool has_s = g.read_fbo ? g.rfb.stencil && g.rfb.zs_24s8 : zs != 0u && g.z_is_24s8;
    if ((depth && !has_d) || (stencil && !has_s)) return set_err(GL_INVALID_OPERATION);
    if (!depth && !stencil && (!fb_read_color(g) || int_pixels(format) != (g.read_fbo && fmt_is_int(g.rfb.color_fmt))))
        return set_err(GL_INVALID_OPERATION);
    if (begin_reject()) return;
    if (!pixels || width == 0 || height == 0 || !g.ready || g.shm_buf == nullptr) return;
    flush_tris();
    flush_cs();

    const size_t bpp = px_bytes(format, type);
    const size_t pack_row_px = (g.pack_row_len > 0u) ? g.pack_row_len : static_cast<size_t>(width);
    const size_t pack_align = (g.pack_align > 0u) ? g.pack_align : 1u;
    const size_t pack_stride = ((pack_row_px * bpp) + pack_align - 1u) & ~(pack_align - 1u);
    auto* dst = reinterpret_cast<uint8_t*>(pixels);

    // OpenGL glReadPixels y=0 is bottom of framebuffer; VRAM y=0 is top.
    const uint32_t fb_w = fb_read_width(g);
    const uint32_t fb_h = fb_read_height(g);
    const bool has_alpha = fb_read_alpha(g);
    const GLenum base = g.read_fbo ? g.rfb.color_base : window_base(g);
    const abi::PipeFmt zf = depth ? read_zs_fmt(g) : stencil ? read_stencil_fmt(g) : g.read_fbo ? g.rfb.color_fmt : kColorFmt;
    // Pixels outside the framebuffer are undefined (section 4.3.2): their client memory stays untouched
    // Clip [x, x+width) x [y, y+height) against the framebuffer: the window of the default one
    const int32_t lim_w = static_cast<int32_t>(g.read_fbo ? fb_w : g.win_w);
    const int32_t lim_h = static_cast<int32_t>(g.read_fbo ? fb_h : g.win_h);
    const int32_t cx0 = (x < 0) ? 0 : x;
    const int32_t cy0 = (y < 0) ? 0 : y;
    const int32_t cx1 = (x + width > lim_w) ? lim_w : (x + width);
    const int32_t cy1 = (y + height > lim_h) ? lim_h : (y + height);
    if (cx0 >= cx1 || cy0 >= cy1) return;
    const GLsizei r_off_x = cx0 - x;
    const GLsizei r_off_y = cy0 - y;
    const GLsizei clip_w = cx1 - cx0;
    const GLsizei clip_h = cy1 - cy0;
    const bool up = read_up(g);
    auto src_x = static_cast<uint32_t>(cx0), src_y = static_cast<uint32_t>(up ? cy0 : static_cast<int32_t>(fb_h) - cy1);
    const uint32_t words = fmt_words(zf);
    // Reads take plain surfaces: images inside a texture go through a scratch one, as do depth and stencil of two images
    GlImagePlace at = depth ? fb_zs_place(g) : stencil ? fb_stencil_place(g) : fb_color_place(g);
    const bool two = packed_ds && g.read_fbo && g.rfb.zs_apart;
    uint32_t scratch = 0u;
    if (at.part || two) {
        if (!(scratch = gem_new(static_cast<uint32_t>(clip_w), static_cast<uint32_t>(clip_h), zf))) return set_err(GL_OUT_OF_MEMORY);
        const int32_t d[4] = {0, 0, clip_w, clip_h};
        const int32_t s[4] = {cx0, static_cast<int32_t>(src_y), cx1, static_cast<int32_t>(src_y) + clip_h};
        const uint32_t clip[4] = {0u, 0u, static_cast<uint32_t>(clip_w), static_cast<uint32_t>(clip_h)};
        const uint32_t mask = two ? abi::kPipeBlitDepth : depth || stencil ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
        glsl_blit(scratch, 0u, at.handle, at.level, d, s, clip, mask, false, 0u, at.layer, abi::PipeFmt::kNone, at.view);
        if (const GlImagePlace sten = fb_stencil_place(g); two)
            glsl_blit(scratch, 0u, sten.handle, sten.level, d, s, clip, abi::kPipeBlitStencil, false, 0u, sten.layer);
        flush_cs();
        at = {scratch, 0u, 0u}, src_x = src_y = 0u;
    }
    const bool clamp = read_clamp(g);
    PxRow direct = depth || stencil ? PxRow::kNone : px_row_kind(zf, base, format, type);
    if (clamp && direct != PxRow::kBytes) direct = PxRow::kNone;
    RectReader rd(at.handle ? at.handle : abi::kDrmHandleScanout, at.level, src_x, src_y, static_cast<uint32_t>(clip_w),
                  static_cast<uint32_t>(clip_h), words);
    for (ReadTile tile; rd.next(tile);) {
        for (uint32_t r = 0; r < tile.h; ++r) {
            const size_t row = tile.y + r, gl_row = static_cast<size_t>(r_off_y) + (up ? row : static_cast<size_t>(clip_h) - 1u - row);
            uint8_t* drow = dst + (gl_row + g.pack_skip_rows) * pack_stride +
                            (static_cast<size_t>(r_off_x) + tile.x + g.pack_skip_px) * bpp;
            const uint32_t* srow = tile.row(r);
            if (direct != PxRow::kNone) {
                px_row(direct, drow, srow, tile.w, format, has_alpha);
                continue;
            }
            for (uint32_t c = 0; c < tile.w; ++c) {
                float v[4];
                if (fmt_is_int(zf)) {
                    int64_t n[4];
                    int_load(zf, srow + size_t{c} * words, n);
                    if (base_lum(base) || base == GL_RED) n[1] = n[2] = 0;
                    else if (base == GL_RG) n[2] = 0;
                    else if (base == GL_ALPHA) n[0] = n[1] = n[2] = 0;
                    if (!has_alpha) n[3] = 1;
                    px_pack_int(format, type, n, drow + c * bpp);
                    continue;
                }
                if (depth || stencil) {
                    const DsTexel t = ds_load(zf, srow + size_t{c} * words);
                    if (packed_ds) {
                        px_pack_ds(type, t, drow + c * bpp);
                        continue;
                    }
                    v[0] = depth ? static_cast<float>(t.z) : static_cast<float>(t.s);
                } else {
                    color_load(zf, srow + size_t{c} * words, v);
                    if (!has_alpha) v[3] = 1.0f;
                    // Luminance and alpha buffers read back as R = L and missing components 0
                    if (base == GL_LUMINANCE || base == GL_LUMINANCE_ALPHA || base == GL_INTENSITY || base == GL_RED)
                        v[1] = v[2] = 0.0f;
                    else if (base == GL_ALPHA) v[0] = v[1] = v[2] = 0.0f;
                    else if (base == GL_RG) v[2] = 0.0f;
                }
                px_pack(format, type, v, drow + c * bpp, false, clamp);
            }
        }
    }
    gem_free(scratch);
}

// The data store lives in client memory: a mapping is a pointer into it (GL 2.1 section 2.9.1, ARB_map_buffer_range)
GLvoid* glMapBufferRange(GLenum target, GLintptr offset, GLsizeiptr length, GLbitfield access) {
    if (begin_reject()) return nullptr;
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return nullptr;
    GlBuffer& bo = *bp;
    if (offset < 0 || length <= 0 || static_cast<size_t>(offset) > bo.size ||
        static_cast<size_t>(length) > bo.size - static_cast<size_t>(offset) || (access & ~0xffu))
        return set_err(GL_INVALID_VALUE), nullptr;
    const bool rd = access & GL_MAP_READ_BIT, wr = access & GL_MAP_WRITE_BIT;
    if (bo.mapped || (!rd && !wr) ||
        (rd && (access & (GL_MAP_INVALIDATE_RANGE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT | GL_MAP_UNSYNCHRONIZED_BIT))) ||
        ((access & GL_MAP_FLUSH_EXPLICIT_BIT) && !wr) ||
        (access & (GL_MAP_READ_BIT | GL_MAP_WRITE_BIT | GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT) &
         ~(bo.immutable ? bo.storage : GLbitfield{GL_MAP_READ_BIT | GL_MAP_WRITE_BIT})))
        return set_err(GL_INVALID_OPERATION), nullptr;
    if (!bo.ptr) return set_err(GL_OUT_OF_MEMORY), nullptr;
    flush_tris();
    glsl_buffer_sync(bid);
    // Every persistent mapping is coherent: commands compare what they read with the contents earlier ones were given
    if (wr && (access & GL_MAP_PERSISTENT_BIT)) {
        bo.seen = static_cast<uint8_t*>(usr::malloc(bo.size));
        if (!bo.seen) return set_err(GL_OUT_OF_MEMORY), nullptr;
        __builtin_memcpy(bo.seen, bo.ptr, bo.size);
    }
    if (access & GL_MAP_PERSISTENT_BIT) ++ctx().persistent_maps;
    bo.mapped = true, bo.map_access = access;
    bo.map_off = static_cast<size_t>(offset), bo.map_len = static_cast<size_t>(length);
    return bo.ptr + bo.map_off;
}

GLvoid* glMapBuffer(GLenum target, GLenum access) {
    if (begin_reject()) return nullptr;
    const GLbitfield bits = access == GL_READ_ONLY ? GL_MAP_READ_BIT : access == GL_WRITE_ONLY ? GL_MAP_WRITE_BIT
                          : access == GL_READ_WRITE ? GL_MAP_READ_BIT | GL_MAP_WRITE_BIT : 0u;
    if (!bits) return set_err(GL_INVALID_ENUM), nullptr;
    GlBuffer* bp = target_buf(target);
    if (!bp) return nullptr;
    if (bp->mapped) return set_err(GL_INVALID_OPERATION), nullptr;
    if (!bp->size) return nullptr;
    return glMapBufferRange(target, 0, static_cast<GLsizeiptr>(bp->size), bits);
}

void glFlushMappedBufferRange(GLenum target, GLintptr offset, GLsizeiptr length) {
    if (begin_reject()) return;
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return;
    if (offset < 0 || length < 0 || static_cast<size_t>(offset) + static_cast<size_t>(length) > bp->map_len)
        return set_err(GL_INVALID_VALUE);
    if (!bp->mapped || !(bp->map_access & GL_MAP_FLUSH_EXPLICIT_BIT)) return set_err(GL_INVALID_OPERATION);
    glsl_buffer_sync(bid);
    if (length) glsl_buffer_changed(bid, bp->map_off + static_cast<size_t>(offset), static_cast<size_t>(length));
}

GLboolean glUnmapBuffer(GLenum target) {
    if (begin_reject()) return GL_FALSE;
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return GL_FALSE;
    if (!bp->mapped) return set_err(GL_INVALID_OPERATION), GL_FALSE;
    buffer_unmap(bid, *bp);
    return GL_TRUE;
}

void glint::buffer_unmap(uint32_t id, GlBuffer& b) {
    // Of explicitly flushed mappings the flushed ranges count
    const bool wrote = (b.map_access & (GL_MAP_WRITE_BIT | GL_MAP_FLUSH_EXPLICIT_BIT)) == GL_MAP_WRITE_BIT && !b.seen;
    const size_t at = b.map_off, n = b.map_len;
    if (!b.locked()) --ctx().persistent_maps;
    if (b.seen) glsl_buffer_sync(id), glsl_buffer_refresh(id), usr::free(b.seen), b.seen = nullptr;
    b.mapped = false, b.map_access = 0, b.map_off = b.map_len = 0;
    if (wrote) glsl_buffer_changed(id, at, n);
}

// Pixel operations with a pixel buffer bound take their pointer as an offset into it (GL 2.1 sections 3.6.1, 4.3.5);
// the image must lie inside a buffer that is not mapped.
bool glint::px_buffer_ptr(bool pack, GLenum format, GLenum type, GLsizei w, GLsizei h, GLsizei d, const void*& p) {
    // The offset is a multiple of the type's element size; unknown types raise their own error
    const uint32_t elem = px_elem_bytes(type);
    return px_buffer_range(pack, image_bytes(pack, w, h, d, format, type), elem ? elem : 1u, p);
}

// The offset of data in a pixel buffer is a multiple of its element size (ARB_pixel_buffer_object)
bool glint::px_buffer_range(bool pack, uint64_t bytes, uint32_t elem, const void*& p) {
    GlContext& g = ctx();
    const uint32_t id = pack ? g.bound_pack_buf : g.bound_unpack_buf;
    if (!id) return !pack || pack_fits(bytes) || (set_err(GL_INVALID_OPERATION), false);
    const GlBuffer* bp = find_buf(g, id);
    const uint64_t off = reinterpret_cast<uintptr_t>(p);
    if (!bp || bp->locked() || (off & (elem - 1u)) || off > bp->size || bytes > bp->size - off)
        return set_err(GL_INVALID_OPERATION), false;
    glsl_buffer_sync(id);
    if (pack) g.pack_at = static_cast<size_t>(off), g.pack_bytes = static_cast<size_t>(bytes);
    p = bp->ptr ? bp->ptr + off : nullptr;
    return true;
}

// Pack operations wrote into the bound pixel pack buffer
void glint::px_buffer_written() {
    const uint32_t id = ctx().bound_pack_buf;
    if (id && ctx().pack_bytes) glsl_buffer_changed(id, ctx().pack_at, ctx().pack_bytes);
}

static bool gl_streq(const char* a, const char* b) {
    if (!a || !b) return false;
    while (*a && *b) { if (*a++ != *b++) return false; }
    return *a == *b;
}

void* krnl_gl_get_proc_address(const char* name) {
    if (!name) return nullptr;
    struct Entry {
        const char* name;
        void* fn;
    };
#define GL_PROC(fn) {#fn, reinterpret_cast<void*>(&fn)}
#define GL_PROC_ALIAS(alias, fn) {#alias, reinterpret_cast<void*>(&fn)}
    static const Entry kEntries[] = {
        // OpenGL 4.x extensions
        GL_PROC(glGetInternalformativ),
        GL_PROC(glGetInternalformati64v),
        GL_PROC(glClearTexImage),
        GL_PROC(glClearTexSubImage),
        GL_PROC(glCopyImageSubData),
        GL_PROC(glGetTextureSubImage),
        GL_PROC(glGetCompressedTextureSubImage),
        GL_PROC(glTextureView),
        GL_PROC(glProgramParameteri),
        GL_PROC(glCreateShaderProgramv),
        GL_PROC(glGenProgramPipelines),
        GL_PROC(glDeleteProgramPipelines),
        GL_PROC(glIsProgramPipeline),
        GL_PROC(glBindProgramPipeline),
        GL_PROC(glUseProgramStages),
        GL_PROC(glActiveShaderProgram),
        GL_PROC(glGetProgramPipelineiv),
        GL_PROC(glValidateProgramPipeline),
        GL_PROC(glGetProgramPipelineInfoLog),
        GL_PROC(glBufferStorage),
        GL_PROC(glCreateTransformFeedbacks),
        GL_PROC(glTransformFeedbackBufferBase),
        GL_PROC(glTransformFeedbackBufferRange),
        GL_PROC(glGetTransformFeedbackiv),
        GL_PROC(glGetTransformFeedbacki_v),
        GL_PROC(glGetTransformFeedbacki64_v),
        GL_PROC(glCreateBuffers),
        GL_PROC(glNamedBufferStorage),
        GL_PROC(glNamedBufferData),
        GL_PROC(glNamedBufferSubData),
        GL_PROC(glCopyNamedBufferSubData),
        GL_PROC(glClearNamedBufferData),
        GL_PROC(glClearNamedBufferSubData),
        GL_PROC(glMapNamedBuffer),
        GL_PROC(glMapNamedBufferRange),
        GL_PROC(glUnmapNamedBuffer),
        GL_PROC(glFlushMappedNamedBufferRange),
        GL_PROC(glGetNamedBufferParameteriv),
        GL_PROC(glGetNamedBufferParameteri64v),
        GL_PROC(glGetNamedBufferPointerv),
        GL_PROC(glGetNamedBufferSubData),
        GL_PROC(glCreateFramebuffers),
        GL_PROC(glNamedFramebufferRenderbuffer),
        GL_PROC(glNamedFramebufferParameteri),
        GL_PROC(glNamedFramebufferTexture),
        GL_PROC(glNamedFramebufferTextureLayer),
        GL_PROC(glNamedFramebufferDrawBuffer),
        GL_PROC(glNamedFramebufferDrawBuffers),
        GL_PROC(glNamedFramebufferReadBuffer),
        GL_PROC(glInvalidateNamedFramebufferData),
        GL_PROC(glInvalidateNamedFramebufferSubData),
        GL_PROC(glClearNamedFramebufferiv),
        GL_PROC(glClearNamedFramebufferuiv),
        GL_PROC(glClearNamedFramebufferfv),
        GL_PROC(glClearNamedFramebufferfi),
        GL_PROC(glBlitNamedFramebuffer),
        GL_PROC(glCheckNamedFramebufferStatus),
        GL_PROC(glGetNamedFramebufferParameteriv),
        GL_PROC(glGetNamedFramebufferAttachmentParameteriv),
        GL_PROC(glCreateRenderbuffers),
        GL_PROC(glNamedRenderbufferStorage),
        GL_PROC(glNamedRenderbufferStorageMultisample),
        GL_PROC(glGetNamedRenderbufferParameteriv),
        GL_PROC(glCreateTextures),
        GL_PROC(glTextureBuffer),
        GL_PROC(glTextureBufferRange),
        GL_PROC(glTextureStorage1D),
        GL_PROC(glTextureStorage2D),
        GL_PROC(glTextureStorage3D),
        GL_PROC(glTextureStorage2DMultisample),
        GL_PROC(glTextureStorage3DMultisample),
        GL_PROC(glTextureSubImage1D),
        GL_PROC(glTextureSubImage2D),
        GL_PROC(glTextureSubImage3D),
        GL_PROC(glCompressedTextureSubImage1D),
        GL_PROC(glCompressedTextureSubImage2D),
        GL_PROC(glCompressedTextureSubImage3D),
        GL_PROC(glCopyTextureSubImage1D),
        GL_PROC(glCopyTextureSubImage2D),
        GL_PROC(glCopyTextureSubImage3D),
        GL_PROC(glTextureParameterf),
        GL_PROC(glTextureParameterfv),
        GL_PROC(glTextureParameteri),
        GL_PROC(glTextureParameterIiv),
        GL_PROC(glTextureParameterIuiv),
        GL_PROC(glTextureParameteriv),
        GL_PROC(glGenerateTextureMipmap),
        GL_PROC(glBindTextureUnit),
        GL_PROC(glGetTextureImage),
        GL_PROC(glGetCompressedTextureImage),
        GL_PROC(glGetTextureLevelParameterfv),
        GL_PROC(glGetTextureLevelParameteriv),
        GL_PROC(glGetTextureParameterfv),
        GL_PROC(glGetTextureParameterIiv),
        GL_PROC(glGetTextureParameterIuiv),
        GL_PROC(glGetTextureParameteriv),
        GL_PROC(glCreateVertexArrays),
        GL_PROC(glDisableVertexArrayAttrib),
        GL_PROC(glEnableVertexArrayAttrib),
        GL_PROC(glVertexArrayElementBuffer),
        GL_PROC(glVertexArrayVertexBuffer),
        GL_PROC(glVertexArrayVertexBuffers),
        GL_PROC(glVertexArrayAttribBinding),
        GL_PROC(glVertexArrayAttribFormat),
        GL_PROC(glVertexArrayAttribIFormat),
        GL_PROC(glVertexArrayAttribLFormat),
        GL_PROC(glVertexArrayBindingDivisor),
        GL_PROC(glGetVertexArrayiv),
        GL_PROC(glGetVertexArrayIndexediv),
        GL_PROC(glGetVertexArrayIndexed64iv),
        GL_PROC(glCreateSamplers),
        GL_PROC(glCreateProgramPipelines),
        GL_PROC(glCreateQueries),
        GL_PROC(glDepthRangeArrayv), GL_PROC(glDepthRangeIndexed), GL_PROC(glGetDoublei_v), GL_PROC(glGetFloati_v),
        GL_PROC(glScissorArrayv), GL_PROC(glScissorIndexed), GL_PROC(glScissorIndexedv),
        GL_PROC(glViewportArrayv), GL_PROC(glViewportIndexedf), GL_PROC(glViewportIndexedfv),
        GL_PROC(glMinSampleShading), GL_PROC(glPatchParameteri), GL_PROC(glPatchParameterfv),
        GL_PROC(glGetSubroutineUniformLocation), GL_PROC(glGetSubroutineIndex), GL_PROC(glGetActiveSubroutineUniformiv),
        GL_PROC(glGetActiveSubroutineUniformName), GL_PROC(glGetActiveSubroutineName), GL_PROC(glUniformSubroutinesuiv),
        GL_PROC(glGetUniformSubroutineuiv), GL_PROC(glGetProgramStageiv),
        GL_PROC_ALIAS(glMinSampleShadingARB, glMinSampleShading),
        GL_PROC(glGetQueryBufferObjecti64v),
        GL_PROC(glGetQueryBufferObjectiv),
        GL_PROC(glGetQueryBufferObjectui64v),
        GL_PROC(glGetQueryBufferObjectuiv),
        GL_PROC(glGenTransformFeedbacks),
        GL_PROC(glDeleteTransformFeedbacks),
        GL_PROC(glIsTransformFeedback),
        GL_PROC(glBindTransformFeedback),
        GL_PROC(glPauseTransformFeedback),
        GL_PROC(glResumeTransformFeedback),
        GL_PROC(glDrawTransformFeedback),
        GL_PROC(glDrawTransformFeedbackInstanced),
        GL_PROC(glBeginQueryIndexed),
        GL_PROC(glEndQueryIndexed),
        GL_PROC(glGetQueryIndexediv),
        GL_PROC(glDrawTransformFeedbackStream),
        GL_PROC(glDrawTransformFeedbackStreamInstanced),
        GL_PROC(glBindVertexBuffer),
        GL_PROC(glVertexAttribFormat),
        GL_PROC(glVertexAttribIFormat),
        GL_PROC(glVertexAttribLFormat),
        GL_PROC(glVertexAttribBinding),
        GL_PROC(glVertexBindingDivisor),
        GL_PROC(glBindBuffersBase),
        GL_PROC(glBindBuffersRange),
        GL_PROC(glBindTextures),
        GL_PROC(glBindSamplers),
        GL_PROC(glBindImageTextures),
        GL_PROC(glBindVertexBuffers),
        GL_PROC(glGetProgramBinary),
        GL_PROC(glProgramBinary),
        GL_PROC(glGetProgramInterfaceiv),
        GL_PROC(glGetProgramResourceIndex),
        GL_PROC(glGetProgramResourceName),
        GL_PROC(glGetProgramResourceiv),
        GL_PROC(glGetProgramResourceLocation),
        GL_PROC(glGetProgramResourceLocationIndex),
        GL_PROC(glShaderStorageBlockBinding),
        GL_PROC(glGetActiveAtomicCounterBufferiv),
        GL_PROC(glBindImageTexture),
        GL_PROC(glMemoryBarrier), GL_PROC(glMemoryBarrierByRegion), GL_PROC(glTextureBarrier), GL_PROC(glTextureBarrierNV),
        GL_PROC(glMultiDrawArraysIndirectCount), GL_PROC(glMultiDrawArraysIndirectCountARB),
        GL_PROC(glMultiDrawElementsIndirectCount), GL_PROC(glMultiDrawElementsIndirectCountARB),
        GL_PROC(glDispatchCompute),
        GL_PROC(glClipControl),
        GL_PROC(glGetGraphicsResetStatus),
        GL_PROC_ALIAS(glGetGraphicsResetStatusARB, glGetGraphicsResetStatus),
        GL_PROC(glReadnPixels),
        GL_PROC_ALIAS(glReadnPixelsARB, glReadnPixels),
        GL_PROC(glGetnUniformfv),
        GL_PROC_ALIAS(glGetnUniformfvARB, glGetnUniformfv),
        GL_PROC(glGetnUniformiv),
        GL_PROC_ALIAS(glGetnUniformivARB, glGetnUniformiv),
        GL_PROC(glGetnUniformuiv),
        GL_PROC_ALIAS(glGetnUniformuivARB, glGetnUniformuiv),
        GL_PROC(glGetnTexImage),
        GL_PROC_ALIAS(glGetnTexImageARB, glGetnTexImage),
        GL_PROC(glGetnCompressedTexImage),
        GL_PROC_ALIAS(glGetnCompressedTexImageARB, glGetnCompressedTexImage),
        GL_PROC(glGetnPolygonStipple),
        GL_PROC_ALIAS(glGetnPolygonStippleARB, glGetnPolygonStipple),
        GL_PROC(glGetnMapfv),
        GL_PROC_ALIAS(glGetnMapfvARB, glGetnMapfv),
        GL_PROC(glGetnMapdv),
        GL_PROC_ALIAS(glGetnMapdvARB, glGetnMapdv),
        GL_PROC(glGetnMapiv),
        GL_PROC_ALIAS(glGetnMapivARB, glGetnMapiv),
        GL_PROC(glGetnPixelMapfv),
        GL_PROC_ALIAS(glGetnPixelMapfvARB, glGetnPixelMapfv),
        GL_PROC(glGetnPixelMapuiv),
        GL_PROC_ALIAS(glGetnPixelMapuivARB, glGetnPixelMapuiv),
        GL_PROC(glGetnPixelMapusv),
        GL_PROC_ALIAS(glGetnPixelMapusvARB, glGetnPixelMapusv),
        GL_PROC(glDebugMessageControl),
        GL_PROC(glDebugMessageControlARB),
        GL_PROC(glDebugMessageInsert),
        GL_PROC(glDebugMessageInsertARB),
        GL_PROC(glDebugMessageCallback),
        GL_PROC(glDebugMessageCallbackARB),
        GL_PROC(glGetDebugMessageLog),
        GL_PROC(glGetDebugMessageLogARB),
        GL_PROC(glPushDebugGroup),
        GL_PROC(glPopDebugGroup),
        GL_PROC(glObjectLabel),
        GL_PROC(glGetObjectLabel),
        GL_PROC(glObjectPtrLabel),
        GL_PROC(glGetObjectPtrLabel),
        GL_PROC(glDispatchComputeIndirect),
        GL_PROC(glProgramUniform1f),
        GL_PROC(glProgramUniform1fv),
        GL_PROC(glProgramUniform2f),
        GL_PROC(glProgramUniform2fv),
        GL_PROC(glProgramUniform3f),
        GL_PROC(glProgramUniform3fv),
        GL_PROC(glProgramUniform4f),
        GL_PROC(glProgramUniform4fv),
        GL_PROC(glProgramUniform1i),
        GL_PROC(glProgramUniform1iv),
        GL_PROC(glProgramUniform2i),
        GL_PROC(glProgramUniform2iv),
        GL_PROC(glProgramUniform3i),
        GL_PROC(glProgramUniform3iv),
        GL_PROC(glProgramUniform4i),
        GL_PROC(glProgramUniform4iv),
        GL_PROC(glProgramUniform1ui),
        GL_PROC(glProgramUniform1uiv),
        GL_PROC(glProgramUniform2ui),
        GL_PROC(glProgramUniform2uiv),
        GL_PROC(glProgramUniform3ui),
        GL_PROC(glProgramUniform3uiv),
        GL_PROC(glProgramUniform4ui),
        GL_PROC(glProgramUniform4uiv),
        GL_PROC(glProgramUniformMatrix2fv),
        GL_PROC(glProgramUniformMatrix3fv),
        GL_PROC(glProgramUniformMatrix4fv),
        GL_PROC(glProgramUniformMatrix2x3fv),
        GL_PROC(glProgramUniformMatrix3x2fv),
        GL_PROC(glProgramUniformMatrix2x4fv),
        GL_PROC(glProgramUniformMatrix4x2fv),
        GL_PROC(glProgramUniformMatrix3x4fv),
        GL_PROC(glProgramUniformMatrix4x3fv),
        GL_PROC(glUniform1d),
        GL_PROC(glUniform1dv),
        GL_PROC(glUniform2d),
        GL_PROC(glUniform2dv),
        GL_PROC(glUniform3d),
        GL_PROC(glUniform3dv),
        GL_PROC(glUniform4d),
        GL_PROC(glUniform4dv),
        GL_PROC(glUniformMatrix2dv),
        GL_PROC(glUniformMatrix3dv),
        GL_PROC(glUniformMatrix4dv),
        GL_PROC(glUniformMatrix2x3dv),
        GL_PROC(glUniformMatrix3x2dv),
        GL_PROC(glUniformMatrix2x4dv),
        GL_PROC(glUniformMatrix4x2dv),
        GL_PROC(glUniformMatrix3x4dv),
        GL_PROC(glUniformMatrix4x3dv),
        GL_PROC(glProgramUniform1d),
        GL_PROC(glProgramUniform1dv),
        GL_PROC(glProgramUniform2d),
        GL_PROC(glProgramUniform2dv),
        GL_PROC(glProgramUniform3d),
        GL_PROC(glProgramUniform3dv),
        GL_PROC(glProgramUniform4d),
        GL_PROC(glProgramUniform4dv),
        GL_PROC(glProgramUniformMatrix2dv),
        GL_PROC(glProgramUniformMatrix3dv),
        GL_PROC(glProgramUniformMatrix4dv),
        GL_PROC(glProgramUniformMatrix2x3dv),
        GL_PROC(glProgramUniformMatrix3x2dv),
        GL_PROC(glProgramUniformMatrix2x4dv),
        GL_PROC(glProgramUniformMatrix4x2dv),
        GL_PROC(glProgramUniformMatrix3x4dv),
        GL_PROC(glProgramUniformMatrix4x3dv),
        GL_PROC(glGetUniformdv),
        GL_PROC(glGetnUniformdv),
        GL_PROC(glVertexAttribL1d),
        GL_PROC(glVertexAttribL1dv),
        GL_PROC(glVertexAttribL2d),
        GL_PROC(glVertexAttribL2dv),
        GL_PROC(glVertexAttribL3d),
        GL_PROC(glVertexAttribL3dv),
        GL_PROC(glVertexAttribL4d),
        GL_PROC(glVertexAttribL4dv),
        GL_PROC(glVertexAttribLPointer),
        GL_PROC(glGetVertexAttribLdv),
        GL_PROC_ALIAS(glGetnUniformdvARB, glGetnUniformdv),
        GL_PROC(glInvalidateTexSubImage),
        GL_PROC(glInvalidateTexImage),
        GL_PROC(glInvalidateBufferSubData),
        GL_PROC(glInvalidateBufferData),
        GL_PROC(glInvalidateFramebuffer),
        GL_PROC(glInvalidateSubFramebuffer),
        // GL 1.0 - 1.5 core
        GL_PROC(glActiveTexture),
        GL_PROC_ALIAS(glActiveTextureARB, glActiveTexture),
        GL_PROC(glAlphaFunc),
        GL_PROC(glBegin),
        GL_PROC(glBeginQuery),
        GL_PROC_ALIAS(glBeginQueryARB, glBeginQuery),
        GL_PROC(glBindBuffer),
        GL_PROC_ALIAS(glBindBufferARB, glBindBuffer),
        GL_PROC(glBindTexture),
        GL_PROC(glBlendColor),
        GL_PROC_ALIAS(glBlendColorEXT, glBlendColor),
        GL_PROC(glBlendEquation),
        GL_PROC_ALIAS(glBlendEquationEXT, glBlendEquation),
        GL_PROC(glBlendEquationSeparate),
        GL_PROC(glBlendEquationSeparateiARB),
        GL_PROC_ALIAS(glBlendEquationSeparatei, glBlendEquationSeparateiARB),
        GL_PROC(glBlendEquationiARB),
        GL_PROC_ALIAS(glBlendEquationi, glBlendEquationiARB),
        GL_PROC(glBlendFuncSeparateiARB),
        GL_PROC_ALIAS(glBlendFuncSeparatei, glBlendFuncSeparateiARB),
        GL_PROC(glBlendFunciARB),
        GL_PROC_ALIAS(glBlendFunci, glBlendFunciARB),
        GL_PROC(glColorMaskIndexedEXT),
        GL_PROC_ALIAS(glColorMaski, glColorMaskIndexedEXT),
        GL_PROC(glCopyBufferSubData),
        GL_PROC(glClearBufferData), GL_PROC(glClearBufferSubData),
        GL_PROC(glDisableIndexedEXT),
        GL_PROC_ALIAS(glDisablei, glDisableIndexedEXT),
        GL_PROC(glEnableIndexedEXT),
        GL_PROC_ALIAS(glEnablei, glEnableIndexedEXT),
        GL_PROC(glGetBooleanIndexedvEXT),
        GL_PROC_ALIAS(glGetBooleani_v, glGetBooleanIndexedvEXT),
        GL_PROC(glGetIntegerIndexedvEXT),
        GL_PROC_ALIAS(glGetIntegeri_v, glGetIntegerIndexedvEXT),
        GL_PROC(glGetInteger64i_v),
        GL_PROC(glIsEnabledIndexedEXT),
        GL_PROC_ALIAS(glIsEnabledi, glIsEnabledIndexedEXT),
        GL_PROC(glClampColor),
        GL_PROC_ALIAS(glClampColorARB, glClampColor),
        GL_PROC(glProvokingVertexEXT),
        GL_PROC_ALIAS(glProvokingVertex, glProvokingVertexEXT),
        GL_PROC_ALIAS(glBlendEquationSeparateEXT, glBlendEquationSeparate),
        GL_PROC(glBlendFunc),
        GL_PROC(glBlendFuncSeparate),
        GL_PROC_ALIAS(glBlendFuncSeparateEXT, glBlendFuncSeparate),
        GL_PROC(glBufferData),
        GL_PROC_ALIAS(glBufferDataARB, glBufferData),
        GL_PROC(glBufferSubData),
        GL_PROC_ALIAS(glBufferSubDataARB, glBufferSubData),
        GL_PROC(glCallList),
        GL_PROC(glClear),
        GL_PROC(glClearColor),
        GL_PROC(glClearColorIiEXT),
        GL_PROC(glClearColorIuiEXT),
        GL_PROC(glVertexAttribIPointer),
        GL_PROC_ALIAS(glVertexAttribIPointerEXT, glVertexAttribIPointer),
        GL_PROC(glVertexAttribI1i),
        GL_PROC_ALIAS(glVertexAttribI1iEXT, glVertexAttribI1i),
        GL_PROC(glVertexAttribI1iv),
        GL_PROC_ALIAS(glVertexAttribI1ivEXT, glVertexAttribI1iv),
        GL_PROC(glVertexAttribI2i),
        GL_PROC_ALIAS(glVertexAttribI2iEXT, glVertexAttribI2i),
        GL_PROC(glVertexAttribI2iv),
        GL_PROC_ALIAS(glVertexAttribI2ivEXT, glVertexAttribI2iv),
        GL_PROC(glVertexAttribI3i),
        GL_PROC_ALIAS(glVertexAttribI3iEXT, glVertexAttribI3i),
        GL_PROC(glVertexAttribI3iv),
        GL_PROC_ALIAS(glVertexAttribI3ivEXT, glVertexAttribI3iv),
        GL_PROC(glVertexAttribI4i),
        GL_PROC_ALIAS(glVertexAttribI4iEXT, glVertexAttribI4i),
        GL_PROC(glVertexAttribI4iv),
        GL_PROC_ALIAS(glVertexAttribI4ivEXT, glVertexAttribI4iv),
        GL_PROC(glVertexAttribI1ui),
        GL_PROC_ALIAS(glVertexAttribI1uiEXT, glVertexAttribI1ui),
        GL_PROC(glVertexAttribI1uiv),
        GL_PROC_ALIAS(glVertexAttribI1uivEXT, glVertexAttribI1uiv),
        GL_PROC(glVertexAttribI2ui),
        GL_PROC_ALIAS(glVertexAttribI2uiEXT, glVertexAttribI2ui),
        GL_PROC(glVertexAttribI2uiv),
        GL_PROC_ALIAS(glVertexAttribI2uivEXT, glVertexAttribI2uiv),
        GL_PROC(glVertexAttribI3ui),
        GL_PROC_ALIAS(glVertexAttribI3uiEXT, glVertexAttribI3ui),
        GL_PROC(glVertexAttribI3uiv),
        GL_PROC_ALIAS(glVertexAttribI3uivEXT, glVertexAttribI3uiv),
        GL_PROC(glVertexAttribI4ui),
        GL_PROC_ALIAS(glVertexAttribI4uiEXT, glVertexAttribI4ui),
        GL_PROC(glVertexAttribI4uiv),
        GL_PROC_ALIAS(glVertexAttribI4uivEXT, glVertexAttribI4uiv),
        GL_PROC(glVertexAttribI4bv),
        GL_PROC_ALIAS(glVertexAttribI4bvEXT, glVertexAttribI4bv),
        GL_PROC(glVertexAttribI4sv),
        GL_PROC_ALIAS(glVertexAttribI4svEXT, glVertexAttribI4sv),
        GL_PROC(glVertexAttribI4ubv),
        GL_PROC_ALIAS(glVertexAttribI4ubvEXT, glVertexAttribI4ubv),
        GL_PROC(glVertexAttribI4usv),
        GL_PROC_ALIAS(glVertexAttribI4usvEXT, glVertexAttribI4usv),
        GL_PROC(glGetVertexAttribIiv),
        GL_PROC_ALIAS(glGetVertexAttribIivEXT, glGetVertexAttribIiv),
        GL_PROC(glGetVertexAttribIuiv),
        GL_PROC_ALIAS(glGetVertexAttribIuivEXT, glGetVertexAttribIuiv),
        GL_PROC(glClearBufferiv),
        GL_PROC(glClearBufferuiv),
        GL_PROC(glClearBufferfv),
        GL_PROC(glClearBufferfi),
        GL_PROC(glTexParameterIiv),
        GL_PROC(glTexParameterIuiv),
        GL_PROC(glGetTexParameterIiv),
        GL_PROC(glGetTexParameterIuiv),
        GL_PROC_ALIAS(glTexParameterIivEXT, glTexParameterIiv),
        GL_PROC_ALIAS(glTexParameterIuivEXT, glTexParameterIuiv),
        GL_PROC_ALIAS(glGetTexParameterIivEXT, glGetTexParameterIiv),
        GL_PROC_ALIAS(glGetTexParameterIuivEXT, glGetTexParameterIuiv),
        GL_PROC(glClearDepth),
        GL_PROC(glClearDepthf),
        GL_PROC(glClearStencil),
        GL_PROC(glClientActiveTexture),
        GL_PROC_ALIAS(glClientActiveTextureARB, glClientActiveTexture),
        GL_PROC(glClipPlane),
        GL_PROC(glGetClipPlane),
        GL_PROC(glColor3d),
        GL_PROC(glColor3f),
        GL_PROC(glColor3fv),
        GL_PROC(glColor3ub),
        GL_PROC(glColor4d),
        GL_PROC(glColor4f),
        GL_PROC(glColor4fv),
        GL_PROC(glColor4ub),
        GL_PROC(glColor4ubv),
        GL_PROC(glColorMask),
        GL_PROC(glColorMaterial),
        GL_PROC(glColorPointer),
        GL_PROC(glCompressedTexImage1D),
        GL_PROC_ALIAS(glCompressedTexImage1DARB, glCompressedTexImage1D),
        GL_PROC(glCompressedTexImage3D),
        GL_PROC_ALIAS(glCompressedTexImage3DARB, glCompressedTexImage3D),
        GL_PROC(glCompressedTexSubImage1D),
        GL_PROC_ALIAS(glCompressedTexSubImage1DARB, glCompressedTexSubImage1D),
        GL_PROC(glCompressedTexSubImage3D),
        GL_PROC_ALIAS(glCompressedTexSubImage3DARB, glCompressedTexSubImage3D),
        GL_PROC(glGetCompressedTexImage),
        GL_PROC_ALIAS(glGetCompressedTexImageARB, glGetCompressedTexImage),
        GL_PROC(glCompressedTexImage2D),
        GL_PROC_ALIAS(glCompressedTexImage2DARB, glCompressedTexImage2D),
        GL_PROC(glCompressedTexSubImage2D),
        GL_PROC_ALIAS(glCompressedTexSubImage2DARB, glCompressedTexSubImage2D),
        GL_PROC(glCopyTexSubImage2D),
        GL_PROC(glCullFace),
        GL_PROC(glDeleteBuffers),
        GL_PROC_ALIAS(glDeleteBuffersARB, glDeleteBuffers),
        GL_PROC(glDeleteLists),
        GL_PROC(glDeleteQueries),
        GL_PROC_ALIAS(glDeleteQueriesARB, glDeleteQueries),
        GL_PROC(glDeleteTextures),
        GL_PROC(glDepthFunc),
        GL_PROC(glDepthMask),
        GL_PROC(glDepthRange),
        GL_PROC(glDepthRangef),
        GL_PROC(glDisable),
        GL_PROC(glDisableClientState),
        GL_PROC(glDrawArrays),
        GL_PROC(glArrayElement),
        GL_PROC(glDrawBuffer),
        GL_PROC(glDrawBuffers),
        GL_PROC_ALIAS(glDrawBuffersARB, glDrawBuffers),
        GL_PROC(glDrawElements),
        GL_PROC(glDrawRangeElements),
        GL_PROC_ALIAS(glDrawRangeElementsEXT, glDrawRangeElements),
        GL_PROC(glEnable),
        GL_PROC(glEnableClientState),
        GL_PROC(glListBase),
        GL_PROC(glCallLists),
        GL_PROC(glEnd),
        GL_PROC(glEndList),
        GL_PROC(glEndQuery),
        GL_PROC_ALIAS(glEndQueryARB, glEndQuery),
        GL_PROC(glBeginConditionalRender),
        GL_PROC(glBindBufferBase),
        GL_PROC_ALIAS(glBindBufferBaseEXT, glBindBufferBase),
        GL_PROC(glBindBufferOffsetEXT),
        GL_PROC(glBindBufferRange),
        GL_PROC(glGetUniformIndices),
        GL_PROC(glGetActiveUniformsiv),
        GL_PROC(glGetActiveUniformName),
        GL_PROC(glGetUniformBlockIndex),
        GL_PROC(glGetActiveUniformBlockiv),
        GL_PROC(glGetActiveUniformBlockName),
        GL_PROC(glUniformBlockBinding),
        GL_PROC(glFenceSync),
        GL_PROC(glIsSync),
        GL_PROC(glDeleteSync),
        GL_PROC(glClientWaitSync),
        GL_PROC(glWaitSync),
        GL_PROC(glGetSynciv),
        GL_PROC(glGetInteger64v),
        GL_PROC(glDrawElementsBaseVertex),
        GL_PROC(glDrawRangeElementsBaseVertex),
        GL_PROC(glDrawElementsInstancedBaseVertex),
        GL_PROC(glDrawArraysInstancedBaseInstance), GL_PROC(glDrawElementsInstancedBaseInstance),
        GL_PROC(glDrawElementsInstancedBaseVertexBaseInstance), GL_PROC(glDrawArraysIndirect), GL_PROC(glDrawElementsIndirect),
        GL_PROC(glMultiDrawArraysIndirect), GL_PROC(glMultiDrawElementsIndirect),
        GL_PROC(glMultiDrawElementsBaseVertex),
        GL_PROC(glTexBuffer),
        GL_PROC_ALIAS(glTexBufferARB, glTexBuffer),
        GL_PROC(glTexBufferRange),
        GL_PROC(glPrimitiveRestartIndex),
        GL_PROC(glPrimitiveRestartIndexNV),
        GL_PROC(glPrimitiveRestartNV),
        GL_PROC(glVertex2hNV),
        GL_PROC(glVertex2hvNV),
        GL_PROC(glVertex3hNV),
        GL_PROC(glVertex3hvNV),
        GL_PROC(glVertex4hNV),
        GL_PROC(glVertex4hvNV),
        GL_PROC(glNormal3hNV),
        GL_PROC(glNormal3hvNV),
        GL_PROC(glColor3hNV),
        GL_PROC(glColor3hvNV),
        GL_PROC(glColor4hNV),
        GL_PROC(glColor4hvNV),
        GL_PROC(glTexCoord1hNV),
        GL_PROC(glTexCoord1hvNV),
        GL_PROC(glTexCoord2hNV),
        GL_PROC(glTexCoord2hvNV),
        GL_PROC(glTexCoord3hNV),
        GL_PROC(glTexCoord3hvNV),
        GL_PROC(glTexCoord4hNV),
        GL_PROC(glTexCoord4hvNV),
        GL_PROC(glMultiTexCoord1hNV),
        GL_PROC(glMultiTexCoord1hvNV),
        GL_PROC(glMultiTexCoord2hNV),
        GL_PROC(glMultiTexCoord2hvNV),
        GL_PROC(glMultiTexCoord3hNV),
        GL_PROC(glMultiTexCoord3hvNV),
        GL_PROC(glMultiTexCoord4hNV),
        GL_PROC(glMultiTexCoord4hvNV),
        GL_PROC(glSecondaryColor3hNV),
        GL_PROC(glSecondaryColor3hvNV),
        GL_PROC(glFogCoordhNV),
        GL_PROC(glFogCoordhvNV),
        GL_PROC_ALIAS(glBindBufferRangeEXT, glBindBufferRange),
        GL_PROC(glBeginTransformFeedback),
        GL_PROC_ALIAS(glBeginTransformFeedbackEXT, glBeginTransformFeedback),
        GL_PROC(glEndTransformFeedback),
        GL_PROC_ALIAS(glEndTransformFeedbackEXT, glEndTransformFeedback),
        GL_PROC(glTransformFeedbackVaryings),
        GL_PROC_ALIAS(glTransformFeedbackVaryingsEXT, glTransformFeedbackVaryings),
        GL_PROC(glGetTransformFeedbackVarying),
        GL_PROC_ALIAS(glGetTransformFeedbackVaryingEXT, glGetTransformFeedbackVarying),
        GL_PROC_ALIAS(glBeginConditionalRenderNV, glBeginConditionalRender),
        GL_PROC(glEndConditionalRender),
        GL_PROC_ALIAS(glEndConditionalRenderNV, glEndConditionalRender),
        GL_PROC(glFinish),
        GL_PROC(glFlush),
        GL_PROC(glFlushMappedBufferRange),
        GL_PROC(glFogCoordPointer),
        GL_PROC_ALIAS(glFogCoordPointerEXT, glFogCoordPointer),
        GL_PROC(glFogCoordf),
        GL_PROC_ALIAS(glFogCoordfEXT, glFogCoordf),
        GL_PROC(glFogCoordfv),
        GL_PROC_ALIAS(glFogCoordfvEXT, glFogCoordfv),
        GL_PROC(glFogf),
        GL_PROC(glFogfv),
        GL_PROC(glFogi),
        GL_PROC(glFrontFace),
        GL_PROC(glFrustum),
        GL_PROC(glGenBuffers),
        GL_PROC_ALIAS(glGenBuffersARB, glGenBuffers),
        GL_PROC(glGenLists),
        GL_PROC(glGenQueries),
        GL_PROC_ALIAS(glGenQueriesARB, glGenQueries),
        GL_PROC(glGenTextures),
        GL_PROC(glGenerateMipmap),
        GL_PROC_ALIAS(glGenerateMipmapEXT, glGenerateMipmap),
        GL_PROC(glGetBooleanv),
        GL_PROC(glGetBufferParameteriv),
        GL_PROC(glGetBufferParameteri64v),
        GL_PROC_ALIAS(glGetBufferParameterivARB, glGetBufferParameteriv),
        GL_PROC(glGetBufferPointerv),
        GL_PROC_ALIAS(glGetBufferPointervARB, glGetBufferPointerv),
        GL_PROC(glGetBufferSubData),
        GL_PROC_ALIAS(glGetBufferSubDataARB, glGetBufferSubData),
        GL_PROC(glGetDoublev),
        GL_PROC(glGetError),
        GL_PROC(glGetFloatv),
        GL_PROC(glGetIntegerv),
        GL_PROC(glGetQueryObjectiv),
        GL_PROC_ALIAS(glGetQueryObjectivARB, glGetQueryObjectiv),
        GL_PROC(glGetQueryObjectuiv),
        GL_PROC_ALIAS(glGetQueryObjectuivARB, glGetQueryObjectuiv),
        GL_PROC(glGetQueryObjecti64vEXT),
        GL_PROC(glGetQueryObjectui64vEXT),
        GL_PROC(glQueryCounter),
        GL_PROC(glGetQueryObjecti64v),
        GL_PROC(glGetQueryObjectui64v),
        GL_PROC(glGetString),
        GL_PROC(glGetStringi),
        GL_PROC(glGetTexParameterfv),
        GL_PROC(glHint),
        GL_PROC(glAreTexturesResident),
        GL_PROC(glIsTexture),
        GL_PROC(glPrioritizeTextures),
        GL_PROC(glGenVertexArrays),
        GL_PROC(glGenVertexArraysAPPLE),
        GL_PROC(glBindVertexArray),
        GL_PROC(glBindVertexArrayAPPLE),
        GL_PROC(glDeleteVertexArrays),
        GL_PROC_ALIAS(glDeleteVertexArraysAPPLE, glDeleteVertexArrays),
        GL_PROC(glIsVertexArray),
        GL_PROC_ALIAS(glIsVertexArrayAPPLE, glIsVertexArray),
        GL_PROC(glVertexAttribDivisor),
        GL_PROC_ALIAS(glVertexAttribDivisorARB, glVertexAttribDivisor),
        GL_PROC(glDrawArraysInstanced),
        GL_PROC_ALIAS(glDrawArraysInstancedARB, glDrawArraysInstanced),
        GL_PROC_ALIAS(glDrawArraysInstancedEXT, glDrawArraysInstanced),
        GL_PROC(glDrawElementsInstanced),
        GL_PROC_ALIAS(glDrawElementsInstancedARB, glDrawElementsInstanced),
        GL_PROC_ALIAS(glDrawElementsInstancedEXT, glDrawElementsInstanced),
        GL_PROC(glIsBuffer),
        GL_PROC_ALIAS(glIsBufferARB, glIsBuffer),
        GL_PROC(glIsEnabled),
        GL_PROC(glIsList),
        GL_PROC(glIsQuery),
        GL_PROC_ALIAS(glIsQueryARB, glIsQuery),
        GL_PROC(glLightModelfv),
        GL_PROC(glLightModeli),
        GL_PROC(glGetLightfv),
        GL_PROC(glGetLightiv),
        GL_PROC(glGetMaterialfv),
        GL_PROC(glGetMaterialiv),
        GL_PROC(glLightf),
        GL_PROC(glLightfv),
        GL_PROC(glLineWidth),
        GL_PROC(glLoadIdentity),
        GL_PROC(glLoadMatrixf),
        GL_PROC(glLoadTransposeMatrixf),
        GL_PROC_ALIAS(glLoadTransposeMatrixfARB, glLoadTransposeMatrixf),
        GL_PROC(glMapBuffer),
        GL_PROC_ALIAS(glMapBufferARB, glMapBuffer),
        GL_PROC(glMapBufferRange),
        GL_PROC(glMaterialf),
        GL_PROC(glMaterialfv),
        GL_PROC(glMatrixMode),
        GL_PROC(glMultMatrixf),
        GL_PROC(glMultTransposeMatrixf),
        GL_PROC_ALIAS(glMultTransposeMatrixfARB, glMultTransposeMatrixf),
        GL_PROC(glMultiDrawArrays),
        GL_PROC_ALIAS(glMultiDrawArraysEXT, glMultiDrawArrays),
        GL_PROC(glMultiDrawElements),
        GL_PROC_ALIAS(glMultiDrawElementsEXT, glMultiDrawElements),
        GL_PROC(glMultiTexCoord2f),
        GL_PROC_ALIAS(glMultiTexCoord2fARB, glMultiTexCoord2f),
        GL_PROC(glMultiTexCoord2fv),
        GL_PROC_ALIAS(glMultiTexCoord2fvARB, glMultiTexCoord2fv),
        GL_PROC(glNewList),
        GL_PROC(glNormal3f),
        GL_PROC(glNormal3fv),
        GL_PROC(glNormalPointer),
        GL_PROC(glOrtho),
        GL_PROC(glPixelStorei),
        GL_PROC(glPointParameterf),
        GL_PROC_ALIAS(glPointParameterfARB, glPointParameterf),
        GL_PROC(glPointParameterfv),
        GL_PROC_ALIAS(glPointParameterfvARB, glPointParameterfv),
        GL_PROC(glPointSize),
        GL_PROC(glPolygonMode),
        GL_PROC(glPolygonOffset),
        GL_PROC(glPolygonOffsetClamp),
        GL_PROC(glPolygonOffsetClampEXT),
        GL_PROC(glPopAttrib),
        GL_PROC(glPopMatrix),
        GL_PROC(glPushAttrib),
        GL_PROC(glPushMatrix),
        GL_PROC(glReadBuffer),
        GL_PROC(glReadPixels),
        GL_PROC(glRectf),
        GL_PROC(glRotatef),
        GL_PROC(glSampleCoverage),
        GL_PROC_ALIAS(glSampleCoverageARB, glSampleCoverage),
        GL_PROC(glScalef),
        GL_PROC(glScissor),
        GL_PROC(glSecondaryColor3f),
        GL_PROC_ALIAS(glSecondaryColor3fEXT, glSecondaryColor3f),
        GL_PROC(glSecondaryColor3fv),
        GL_PROC_ALIAS(glSecondaryColor3fvEXT, glSecondaryColor3fv),
        GL_PROC(glSecondaryColorPointer),
        GL_PROC_ALIAS(glSecondaryColorPointerEXT, glSecondaryColorPointer),
        GL_PROC(glShadeModel),
        GL_PROC(glStencilFunc),
        GL_PROC(glStencilMask),
        GL_PROC(glStencilOp),
        GL_PROC(glTexCoord1f),
        GL_PROC(glTexCoord2f),
        GL_PROC(glTexCoord2fv),
        GL_PROC(glTexCoord3f),
        GL_PROC(glTexCoord4f),
        GL_PROC(glTexCoord4fv),
        GL_PROC(glEdgeFlag),
        GL_PROC(glEdgeFlagv),
        GL_PROC(glLineStipple),
        GL_PROC(glRasterPos2f),
        GL_PROC(glRasterPos2i),
        GL_PROC(glRasterPos2fv),
        GL_PROC(glRasterPos3f),
        GL_PROC(glRasterPos3fv),
        GL_PROC(glWindowPos2i),
        GL_PROC_ALIAS(glWindowPos2iARB, glWindowPos2i),
        GL_PROC(glWindowPos2f),
        GL_PROC_ALIAS(glWindowPos2fARB, glWindowPos2f),
        GL_PROC(glWindowPos3f),
        GL_PROC_ALIAS(glWindowPos3fARB, glWindowPos3f),
        GL_PROC(glLogicOp),
        GL_PROC(glClearAccum),
        GL_PROC(glPixelTransferi),
        GL_PROC(glPixelTransferf),
        GL_PROC(glPixelMapfv),
        GL_PROC(glPixelMapuiv),
        GL_PROC(glPushClientAttrib),
        GL_PROC(glPopClientAttrib),
        GL_PROC(glGetPointerv),
        GL_PROC(glInterleavedArrays),
        GL_PROC(glPixelMapusv),
        GL_PROC(glGetPixelMapfv),
        GL_PROC(glGetPixelMapuiv),
        GL_PROC(glGetPixelMapusv),
        GL_PROC(glFeedbackBuffer),
        GL_PROC(glEdgeFlagPointer),
        GL_PROC(glIndexPointer),
        GL_PROC(glPolygonStipple),
        GL_PROC(glGetPolygonStipple),
        GL_PROC(glTexGeni),
        GL_PROC(glTexGenf),
        GL_PROC(glTexGenfv),
        GL_PROC(glTexGend),
        GL_PROC(glTexGeniv),
        GL_PROC(glTexGendv),
        GL_PROC(glGetTexGenfv),
        GL_PROC(glGetTexGeniv),
        GL_PROC(glGetTexGendv),
        GL_PROC(glTexImage1D),
        GL_PROC(glTexSubImage1D),
        GL_PROC(glCopyTexImage1D),
        GL_PROC(glCopyTexSubImage1D),
        GL_PROC(glTexImage3D),
        GL_PROC_ALIAS(glTexImage3DEXT, glTexImage3D),
        GL_PROC(glTexSubImage3D),
        GL_PROC(glCopyTexSubImage3D),
        GL_PROC_ALIAS(glCopyTexSubImage3DEXT, glCopyTexSubImage3D),
        GL_PROC_ALIAS(glTexSubImage3DEXT, glTexSubImage3D),
        GL_PROC(glBitmap),
        GL_PROC(glDrawPixels),
        GL_PROC(glCopyPixels),
        GL_PROC(glAccum),
        GL_PROC(glArrayElementEXT),
        GL_PROC(glLockArraysEXT),
        GL_PROC(glUnlockArraysEXT),
        GL_PROC(glDrawArraysEXT),
        GL_PROC(glGetPointervEXT),
        GL_PROC(glVertexPointerEXT),
        GL_PROC(glNormalPointerEXT),
        GL_PROC(glColorPointerEXT),
        GL_PROC(glIndexPointerEXT),
        GL_PROC(glTexCoordPointerEXT),
        GL_PROC(glEdgeFlagPointerEXT),
        GL_PROC(glRenderMode),
        GL_PROC(glSelectBuffer),
        GL_PROC(glInitNames),
        GL_PROC(glPushName),
        GL_PROC(glPopName),
        GL_PROC(glLoadName),
        GL_PROC(glPassThrough),
        GL_PROC(glMap1f),
        GL_PROC(glMap1d),
        GL_PROC(glMap2f),
        GL_PROC(glMap2d),
        GL_PROC(glGetMapfv),
        GL_PROC(glGetMapdv),
        GL_PROC(glGetMapiv),
        GL_PROC(glEvalCoord1f),
        GL_PROC(glEvalCoord1d),
        GL_PROC(glEvalCoord1fv),
        GL_PROC(glEvalCoord1dv),
        GL_PROC(glEvalCoord2f),
        GL_PROC(glEvalCoord2d),
        GL_PROC(glEvalCoord2fv),
        GL_PROC(glEvalCoord2dv),
        GL_PROC(glEvalPoint1),
        GL_PROC(glEvalPoint2),
        GL_PROC(glMapGrid1f),
        GL_PROC(glMapGrid1d),
        GL_PROC(glMapGrid2f),
        GL_PROC(glMapGrid2d),
        GL_PROC(glEvalMesh1),
        GL_PROC(glEvalMesh2),
        GL_PROC(glPixelZoom),
        GL_PROC(glCopyTexImage2D),
        GL_PROC(glGetTexLevelParameteriv),
        GL_PROC(glGetTexLevelParameterfv),
        GL_PROC(glPixelStoref),
        GL_PROC(glGetQueryiv),
        GL_PROC_ALIAS(glGetQueryivARB, glGetQueryiv),
        GL_PROC(glStencilFuncSeparate),
        GL_PROC(glStencilOpSeparate),
        GL_PROC(glStencilMaskSeparate),
        GL_PROC(glScaled),
        GL_PROC(glLoadMatrixd),
        GL_PROC(glMultMatrixd),
        GL_PROC(glTexCoordPointer),
        GL_PROC(glTexEnvf),
        GL_PROC(glTexEnvfv),
        GL_PROC(glTexEnvi),
        GL_PROC(glTexImage2D),
        GL_PROC(glTexParameterf),
        GL_PROC(glTexParameteriv),
        GL_PROC(glTexParameterfv),
        GL_PROC(glTexParameteri),
        GL_PROC(glTexSubImage2D),
        GL_PROC(glTranslatef),
        GL_PROC(glUnmapBuffer),
        GL_PROC_ALIAS(glUnmapBufferARB, glUnmapBuffer),
        GL_PROC(glVertex2d),
        GL_PROC(glVertex2f),
        GL_PROC(glVertex2fv),
        GL_PROC(glVertex2i),
        GL_PROC(glVertex3d),
        GL_PROC(glVertex3f),
        GL_PROC(glVertex3fv),
        GL_PROC(glVertex4d),
        GL_PROC(glVertex4f),
        GL_PROC(glVertex4fv),
        GL_PROC(glVertexPointer),
        GL_PROC(glViewport),
        // FBO (EXT_framebuffer_object / GL 3.0)
        GL_PROC(glGenFramebuffers),
        GL_PROC_ALIAS(glGenFramebuffersEXT, glGenFramebuffers),
        GL_PROC(glDeleteFramebuffers),
        GL_PROC_ALIAS(glDeleteFramebuffersEXT, glDeleteFramebuffers),
        GL_PROC(glBindFramebuffer),
        GL_PROC_ALIAS(glBindFramebufferEXT, glBindFramebuffer),
        GL_PROC(glFramebufferTexture2D),
        GL_PROC_ALIAS(glFramebufferTexture2DEXT, glFramebufferTexture2D),
        GL_PROC(glCheckFramebufferStatus),
        GL_PROC_ALIAS(glCheckFramebufferStatusEXT, glCheckFramebufferStatus),
        GL_PROC(glIsFramebuffer),
        GL_PROC_ALIAS(glIsFramebufferEXT, glIsFramebuffer),
        GL_PROC(glFramebufferTexture1D),
        GL_PROC_ALIAS(glFramebufferTexture1DEXT, glFramebufferTexture1D),
        GL_PROC(glFramebufferTexture3D),
        GL_PROC_ALIAS(glFramebufferTexture3DEXT, glFramebufferTexture3D),
        GL_PROC(glFramebufferTextureLayer),
        GL_PROC(glFramebufferTexture),
        GL_PROC(glFramebufferRenderbuffer),
        GL_PROC_ALIAS(glFramebufferRenderbufferEXT, glFramebufferRenderbuffer),
        GL_PROC(glGetFramebufferAttachmentParameteriv),
        GL_PROC(glFramebufferParameteri),
        GL_PROC(glGetFramebufferParameteriv),
        GL_PROC_ALIAS(glGetFramebufferAttachmentParameterivEXT, glGetFramebufferAttachmentParameteriv),
        GL_PROC(glBlitFramebuffer),
        GL_PROC_ALIAS(glBlitFramebufferEXT, glBlitFramebuffer),
        GL_PROC(glGenRenderbuffers),
        GL_PROC_ALIAS(glGenRenderbuffersEXT, glGenRenderbuffers),
        GL_PROC(glDeleteRenderbuffers),
        GL_PROC_ALIAS(glDeleteRenderbuffersEXT, glDeleteRenderbuffers),
        GL_PROC(glBindRenderbuffer),
        GL_PROC_ALIAS(glBindRenderbufferEXT, glBindRenderbuffer),
        GL_PROC(glIsRenderbuffer),
        GL_PROC(glGenSamplers),
        GL_PROC(glDeleteSamplers),
        GL_PROC(glIsSampler),
        GL_PROC(glBindSampler),
        GL_PROC(glSamplerParameteri),
        GL_PROC(glSamplerParameterf),
        GL_PROC(glSamplerParameteriv),
        GL_PROC(glSamplerParameterfv),
        GL_PROC(glSamplerParameterIiv),
        GL_PROC(glSamplerParameterIuiv),
        GL_PROC(glGetSamplerParameteriv),
        GL_PROC(glGetSamplerParameterfv),
        GL_PROC(glGetSamplerParameterIiv),
        GL_PROC(glGetSamplerParameterIuiv),
        GL_PROC(glTexStorage1D),
        GL_PROC(glTexStorage2D),
        GL_PROC(glTexStorage3D),
        GL_PROC(glTexStorage2DMultisample),
        GL_PROC(glTexStorage3DMultisample),
        GL_PROC(glTexImage2DMultisample),
        GL_PROC(glTexImage3DMultisample),
        GL_PROC(glGetMultisamplefv),
        GL_PROC(glSampleMaski),
        GL_PROC_ALIAS(glIsRenderbufferEXT, glIsRenderbuffer),
        GL_PROC(glRenderbufferStorage),
        GL_PROC_ALIAS(glRenderbufferStorageEXT, glRenderbufferStorage),
        GL_PROC(glRenderbufferStorageMultisample),
        GL_PROC_ALIAS(glRenderbufferStorageMultisampleEXT, glRenderbufferStorageMultisample),
        GL_PROC(glGetRenderbufferParameteriv),
        GL_PROC_ALIAS(glGetRenderbufferParameterivEXT, glGetRenderbufferParameteriv),
        GL_PROC(glGetTexImage),
        // GL 2.0 / 2.1 programmable entry points
        GL_PROC(glCreateShader),
        GL_PROC(glShaderSource),
        GL_PROC(glCompileShader),
        GL_PROC(glDeleteShader),
        GL_PROC(glIsShader),
        GL_PROC(glGetShaderiv),
        GL_PROC(glGetShaderInfoLog),
        GL_PROC(glGetShaderSource),
        GL_PROC(glGetShaderPrecisionFormat),
        GL_PROC(glReleaseShaderCompiler),
        GL_PROC(glShaderBinary),
        GL_PROC(glSpecializeShader),
        GL_PROC_ALIAS(glSpecializeShaderARB, glSpecializeShader),
        GL_PROC(glCreateProgram),
        GL_PROC(glAttachShader),
        GL_PROC(glDetachShader),
        GL_PROC(glLinkProgram),
        GL_PROC(glUseProgram),
        GL_PROC(glValidateProgram),
        GL_PROC(glDeleteProgram),
        GL_PROC(glIsProgram),
        GL_PROC(glGetProgramiv),
        GL_PROC(glGetProgramInfoLog),
        GL_PROC(glGetAttachedShaders),
        GL_PROC(glBindAttribLocation),
        GL_PROC(glGetAttribLocation),
        GL_PROC(glGetActiveAttrib),
        GL_PROC(glGetUniformLocation),
        GL_PROC(glGetActiveUniform),
        GL_PROC(glGetUniformfv),
        GL_PROC(glGetUniformiv),
        GL_PROC(glUniform1f),
        GL_PROC(glUniform2f),
        GL_PROC(glUniform3f),
        GL_PROC(glUniform4f),
        GL_PROC(glUniform1i),
        GL_PROC(glUniform2i),
        GL_PROC(glUniform3i),
        GL_PROC(glUniform4i),
        GL_PROC(glUniform1fv),
        GL_PROC(glUniform2fv),
        GL_PROC(glUniform3fv),
        GL_PROC(glUniform4fv),
        GL_PROC(glUniform1iv),
        GL_PROC(glUniform2iv),
        GL_PROC(glUniform3iv),
        GL_PROC(glUniform4iv),
        GL_PROC(glUniform1ui),
        GL_PROC_ALIAS(glUniform1uiEXT, glUniform1ui),
        GL_PROC(glUniform2ui),
        GL_PROC_ALIAS(glUniform2uiEXT, glUniform2ui),
        GL_PROC(glUniform3ui),
        GL_PROC_ALIAS(glUniform3uiEXT, glUniform3ui),
        GL_PROC(glUniform4ui),
        GL_PROC_ALIAS(glUniform4uiEXT, glUniform4ui),
        GL_PROC(glUniform1uiv),
        GL_PROC_ALIAS(glUniform1uivEXT, glUniform1uiv),
        GL_PROC(glUniform2uiv),
        GL_PROC_ALIAS(glUniform2uivEXT, glUniform2uiv),
        GL_PROC(glUniform3uiv),
        GL_PROC_ALIAS(glUniform3uivEXT, glUniform3uiv),
        GL_PROC(glUniform4uiv),
        GL_PROC_ALIAS(glUniform4uivEXT, glUniform4uiv),
        GL_PROC(glGetUniformuiv),
        GL_PROC_ALIAS(glGetUniformuivEXT, glGetUniformuiv),
        GL_PROC(glBindFragDataLocation),
        GL_PROC_ALIAS(glBindFragDataLocationEXT, glBindFragDataLocation),
        GL_PROC(glGetFragDataLocation),
        GL_PROC_ALIAS(glGetFragDataLocationEXT, glGetFragDataLocation),
        GL_PROC(glBindFragDataLocationIndexed),
        GL_PROC(glGetFragDataIndex),
        GL_PROC(glUniformMatrix2fv),
        GL_PROC(glUniformMatrix3fv),
        GL_PROC(glUniformMatrix4fv),
        GL_PROC(glUniformMatrix2x3fv),
        GL_PROC(glUniformMatrix3x2fv),
        GL_PROC(glUniformMatrix2x4fv),
        GL_PROC(glUniformMatrix4x2fv),
        GL_PROC(glUniformMatrix3x4fv),
        GL_PROC(glUniformMatrix4x3fv),
        GL_PROC_ALIAS(glCreateShaderObjectARB, glCreateShader),
        GL_PROC_ALIAS(glShaderSourceARB, glShaderSource),
        GL_PROC_ALIAS(glCompileShaderARB, glCompileShader),
        GL_PROC_ALIAS(glCreateProgramObjectARB, glCreateProgram),
        GL_PROC_ALIAS(glAttachObjectARB, glAttachShader),
        GL_PROC_ALIAS(glDetachObjectARB, glDetachShader),
        GL_PROC_ALIAS(glLinkProgramARB, glLinkProgram),
        GL_PROC_ALIAS(glUseProgramObjectARB, glUseProgram),
        GL_PROC_ALIAS(glValidateProgramARB, glValidateProgram),
        GL_PROC_ALIAS(glGetAttachedObjectsARB, glGetAttachedShaders),
        GL_PROC_ALIAS(glGetShaderSourceARB, glGetShaderSource),
        GL_PROC_ALIAS(glGetUniformLocationARB, glGetUniformLocation),
        GL_PROC_ALIAS(glGetActiveUniformARB, glGetActiveUniform),
        GL_PROC_ALIAS(glGetUniformfvARB, glGetUniformfv),
        GL_PROC_ALIAS(glGetUniformivARB, glGetUniformiv),
        GL_PROC_ALIAS(glBindAttribLocationARB, glBindAttribLocation),
        GL_PROC_ALIAS(glGetActiveAttribARB, glGetActiveAttrib),
        GL_PROC_ALIAS(glGetAttribLocationARB, glGetAttribLocation),
        GL_PROC_ALIAS(glUniform1fARB, glUniform1f),
        GL_PROC_ALIAS(glUniform2fARB, glUniform2f),
        GL_PROC_ALIAS(glUniform3fARB, glUniform3f),
        GL_PROC_ALIAS(glUniform4fARB, glUniform4f),
        GL_PROC_ALIAS(glUniform1iARB, glUniform1i),
        GL_PROC_ALIAS(glUniform2iARB, glUniform2i),
        GL_PROC_ALIAS(glUniform3iARB, glUniform3i),
        GL_PROC_ALIAS(glUniform4iARB, glUniform4i),
        GL_PROC_ALIAS(glUniform1fvARB, glUniform1fv),
        GL_PROC_ALIAS(glUniform2fvARB, glUniform2fv),
        GL_PROC_ALIAS(glUniform3fvARB, glUniform3fv),
        GL_PROC_ALIAS(glUniform4fvARB, glUniform4fv),
        GL_PROC_ALIAS(glUniform1ivARB, glUniform1iv),
        GL_PROC_ALIAS(glUniform2ivARB, glUniform2iv),
        GL_PROC_ALIAS(glUniform3ivARB, glUniform3iv),
        GL_PROC_ALIAS(glUniform4ivARB, glUniform4iv),
        GL_PROC_ALIAS(glUniformMatrix2fvARB, glUniformMatrix2fv),
        GL_PROC_ALIAS(glUniformMatrix3fvARB, glUniformMatrix3fv),
        GL_PROC_ALIAS(glUniformMatrix4fvARB, glUniformMatrix4fv),
        GL_PROC(glDeleteObjectARB),
        GL_PROC(glGetHandleARB),
        GL_PROC(glGetObjectParameterivARB),
        GL_PROC(glGetObjectParameterfvARB),
        GL_PROC(glGetInfoLogARB),
        GL_PROC(glVertexAttribPointer),
        GL_PROC_ALIAS(glVertexAttribPointerARB, glVertexAttribPointer),
        GL_PROC(glEnableVertexAttribArray),
        GL_PROC_ALIAS(glEnableVertexAttribArrayARB, glEnableVertexAttribArray),
        GL_PROC(glDisableVertexAttribArray),
        GL_PROC_ALIAS(glDisableVertexAttribArrayARB, glDisableVertexAttribArray),
        GL_PROC(glVertexAttrib1f),
        GL_PROC_ALIAS(glVertexAttrib1fARB, glVertexAttrib1f),
        GL_PROC(glVertexAttrib2f),
        GL_PROC_ALIAS(glVertexAttrib2fARB, glVertexAttrib2f),
        GL_PROC(glVertexAttrib3f),
        GL_PROC_ALIAS(glVertexAttrib3fARB, glVertexAttrib3f),
        GL_PROC(glVertexAttrib4f),
        GL_PROC_ALIAS(glVertexAttrib4fARB, glVertexAttrib4f),
        GL_PROC(glVertexAttrib1fv),
        GL_PROC_ALIAS(glVertexAttrib1fvARB, glVertexAttrib1fv),
        GL_PROC(glVertexAttrib2fv),
        GL_PROC_ALIAS(glVertexAttrib2fvARB, glVertexAttrib2fv),
        GL_PROC(glVertexAttrib3fv),
        GL_PROC_ALIAS(glVertexAttrib3fvARB, glVertexAttrib3fv),
        GL_PROC(glVertexAttrib4fv),
        GL_PROC_ALIAS(glVertexAttrib4fvARB, glVertexAttrib4fv),
        GL_PROC(glGetVertexAttribfv),
        GL_PROC_ALIAS(glGetVertexAttribfvARB, glGetVertexAttribfv),
        GL_PROC(glGetVertexAttribdv),
        GL_PROC_ALIAS(glGetVertexAttribdvARB, glGetVertexAttribdv),
        GL_PROC(glGetVertexAttribPointerv),
        GL_PROC_ALIAS(glGetVertexAttribPointervARB, glGetVertexAttribPointerv),
        GL_PROC(glGetVertexAttribiv),
        GL_PROC_ALIAS(glGetVertexAttribivARB, glGetVertexAttribiv),
        // GL 1.0 - 2.1 type variants, raster position and parameter calls
        GL_PROC(glClearIndex),
        GL_PROC(glColor3b),
        GL_PROC(glColor3bv),
        GL_PROC(glColor3dv),
        GL_PROC(glColor3i),
        GL_PROC(glColor3iv),
        GL_PROC(glColor3s),
        GL_PROC(glColor3sv),
        GL_PROC(glColor3ubv),
        GL_PROC(glColor3ui),
        GL_PROC(glColor3uiv),
        GL_PROC(glColor3us),
        GL_PROC(glColor3usv),
        GL_PROC(glColor4b),
        GL_PROC(glColor4bv),
        GL_PROC(glColor4dv),
        GL_PROC(glColor4i),
        GL_PROC(glColor4iv),
        GL_PROC(glColor4s),
        GL_PROC(glColor4sv),
        GL_PROC(glColor4ui),
        GL_PROC(glColor4uiv),
        GL_PROC(glColor4us),
        GL_PROC(glColor4usv),
        GL_PROC(glFogCoordd),
        GL_PROC_ALIAS(glFogCoorddEXT, glFogCoordd),
        GL_PROC(glFogCoorddv),
        GL_PROC_ALIAS(glFogCoorddvEXT, glFogCoorddv),
        GL_PROC(glFogiv),
        GL_PROC(glGetTexEnvfv),
        GL_PROC(glGetTexEnviv),
        GL_PROC(glGetTexParameteriv),
        GL_PROC(glIndexMask),
        GL_PROC(glIndexd),
        GL_PROC(glIndexdv),
        GL_PROC(glIndexf),
        GL_PROC(glIndexfv),
        GL_PROC(glIndexi),
        GL_PROC(glIndexiv),
        GL_PROC(glIndexs),
        GL_PROC(glIndexsv),
        GL_PROC(glIndexub),
        GL_PROC(glIndexubv),
        GL_PROC(glLightModelf),
        GL_PROC(glLightModeliv),
        GL_PROC(glLighti),
        GL_PROC(glLightiv),
        GL_PROC(glLoadTransposeMatrixd),
        GL_PROC(glMateriali),
        GL_PROC(glMaterialiv),
        GL_PROC(glMultTransposeMatrixd),
        GL_PROC(glMultiTexCoord1d),
        GL_PROC_ALIAS(glMultiTexCoord1dARB, glMultiTexCoord1d),
        GL_PROC(glMultiTexCoord1dv),
        GL_PROC_ALIAS(glMultiTexCoord1dvARB, glMultiTexCoord1dv),
        GL_PROC(glMultiTexCoord1f),
        GL_PROC_ALIAS(glMultiTexCoord1fARB, glMultiTexCoord1f),
        GL_PROC(glMultiTexCoord1fv),
        GL_PROC_ALIAS(glMultiTexCoord1fvARB, glMultiTexCoord1fv),
        GL_PROC(glMultiTexCoord1i),
        GL_PROC_ALIAS(glMultiTexCoord1iARB, glMultiTexCoord1i),
        GL_PROC(glMultiTexCoord1iv),
        GL_PROC_ALIAS(glMultiTexCoord1ivARB, glMultiTexCoord1iv),
        GL_PROC(glMultiTexCoord1s),
        GL_PROC_ALIAS(glMultiTexCoord1sARB, glMultiTexCoord1s),
        GL_PROC(glMultiTexCoord1sv),
        GL_PROC_ALIAS(glMultiTexCoord1svARB, glMultiTexCoord1sv),
        GL_PROC(glMultiTexCoord2d),
        GL_PROC_ALIAS(glMultiTexCoord2dARB, glMultiTexCoord2d),
        GL_PROC(glMultiTexCoord2dv),
        GL_PROC_ALIAS(glMultiTexCoord2dvARB, glMultiTexCoord2dv),
        GL_PROC(glMultiTexCoord2i),
        GL_PROC_ALIAS(glMultiTexCoord2iARB, glMultiTexCoord2i),
        GL_PROC(glMultiTexCoord2iv),
        GL_PROC_ALIAS(glMultiTexCoord2ivARB, glMultiTexCoord2iv),
        GL_PROC(glMultiTexCoord2s),
        GL_PROC_ALIAS(glMultiTexCoord2sARB, glMultiTexCoord2s),
        GL_PROC(glMultiTexCoord2sv),
        GL_PROC_ALIAS(glMultiTexCoord2svARB, glMultiTexCoord2sv),
        GL_PROC(glMultiTexCoord3d),
        GL_PROC_ALIAS(glMultiTexCoord3dARB, glMultiTexCoord3d),
        GL_PROC(glMultiTexCoord3dv),
        GL_PROC_ALIAS(glMultiTexCoord3dvARB, glMultiTexCoord3dv),
        GL_PROC(glMultiTexCoord3f),
        GL_PROC_ALIAS(glMultiTexCoord3fARB, glMultiTexCoord3f),
        GL_PROC(glMultiTexCoord3fv),
        GL_PROC_ALIAS(glMultiTexCoord3fvARB, glMultiTexCoord3fv),
        GL_PROC(glMultiTexCoord3i),
        GL_PROC_ALIAS(glMultiTexCoord3iARB, glMultiTexCoord3i),
        GL_PROC(glMultiTexCoord3iv),
        GL_PROC_ALIAS(glMultiTexCoord3ivARB, glMultiTexCoord3iv),
        GL_PROC(glMultiTexCoord3s),
        GL_PROC_ALIAS(glMultiTexCoord3sARB, glMultiTexCoord3s),
        GL_PROC(glMultiTexCoord3sv),
        GL_PROC_ALIAS(glMultiTexCoord3svARB, glMultiTexCoord3sv),
        GL_PROC(glMultiTexCoord4d),
        GL_PROC_ALIAS(glMultiTexCoord4dARB, glMultiTexCoord4d),
        GL_PROC(glMultiTexCoord4dv),
        GL_PROC_ALIAS(glMultiTexCoord4dvARB, glMultiTexCoord4dv),
        GL_PROC(glMultiTexCoord4f),
        GL_PROC_ALIAS(glMultiTexCoord4fARB, glMultiTexCoord4f),
        GL_PROC(glMultiTexCoord4fv),
        GL_PROC_ALIAS(glMultiTexCoord4fvARB, glMultiTexCoord4fv),
        GL_PROC(glMultiTexCoord4i),
        GL_PROC_ALIAS(glMultiTexCoord4iARB, glMultiTexCoord4i),
        GL_PROC(glMultiTexCoord4iv),
        GL_PROC_ALIAS(glMultiTexCoord4ivARB, glMultiTexCoord4iv),
        GL_PROC(glMultiTexCoord4s),
        GL_PROC_ALIAS(glMultiTexCoord4sARB, glMultiTexCoord4s),
        GL_PROC(glMultiTexCoord4sv),
        GL_PROC_ALIAS(glMultiTexCoord4svARB, glMultiTexCoord4sv),
        GL_PROC(glNormal3b),
        GL_PROC(glNormal3bv),
        GL_PROC(glNormal3d),
        GL_PROC(glNormal3dv),
        GL_PROC(glNormal3i),
        GL_PROC(glNormal3iv),
        GL_PROC(glNormal3s),
        GL_PROC(glNormal3sv),
        GL_PROC(glPointParameteri),
        GL_PROC(glPointParameteriv),
        GL_PROC(glRasterPos2d),
        GL_PROC(glRasterPos2dv),
        GL_PROC(glRasterPos2iv),
        GL_PROC(glRasterPos2s),
        GL_PROC(glRasterPos2sv),
        GL_PROC(glRasterPos3d),
        GL_PROC(glRasterPos3dv),
        GL_PROC(glRasterPos3i),
        GL_PROC(glRasterPos3iv),
        GL_PROC(glRasterPos3s),
        GL_PROC(glRasterPos3sv),
        GL_PROC(glRasterPos4d),
        GL_PROC(glRasterPos4dv),
        GL_PROC(glRasterPos4f),
        GL_PROC(glRasterPos4fv),
        GL_PROC(glRasterPos4i),
        GL_PROC(glRasterPos4iv),
        GL_PROC(glRasterPos4s),
        GL_PROC(glRasterPos4sv),
        GL_PROC(glRectd),
        GL_PROC(glRectdv),
        GL_PROC(glRectfv),
        GL_PROC(glRecti),
        GL_PROC(glRectiv),
        GL_PROC(glRects),
        GL_PROC(glRectsv),
        GL_PROC(glRotated),
        GL_PROC(glSecondaryColor3b),
        GL_PROC_ALIAS(glSecondaryColor3bEXT, glSecondaryColor3b),
        GL_PROC(glSecondaryColor3bv),
        GL_PROC_ALIAS(glSecondaryColor3bvEXT, glSecondaryColor3bv),
        GL_PROC(glSecondaryColor3d),
        GL_PROC_ALIAS(glSecondaryColor3dEXT, glSecondaryColor3d),
        GL_PROC(glSecondaryColor3dv),
        GL_PROC_ALIAS(glSecondaryColor3dvEXT, glSecondaryColor3dv),
        GL_PROC(glSecondaryColor3i),
        GL_PROC_ALIAS(glSecondaryColor3iEXT, glSecondaryColor3i),
        GL_PROC(glSecondaryColor3iv),
        GL_PROC_ALIAS(glSecondaryColor3ivEXT, glSecondaryColor3iv),
        GL_PROC(glSecondaryColor3s),
        GL_PROC_ALIAS(glSecondaryColor3sEXT, glSecondaryColor3s),
        GL_PROC(glSecondaryColor3sv),
        GL_PROC_ALIAS(glSecondaryColor3svEXT, glSecondaryColor3sv),
        GL_PROC(glSecondaryColor3ub),
        GL_PROC_ALIAS(glSecondaryColor3ubEXT, glSecondaryColor3ub),
        GL_PROC(glSecondaryColor3ubv),
        GL_PROC_ALIAS(glSecondaryColor3ubvEXT, glSecondaryColor3ubv),
        GL_PROC(glSecondaryColor3ui),
        GL_PROC_ALIAS(glSecondaryColor3uiEXT, glSecondaryColor3ui),
        GL_PROC(glSecondaryColor3uiv),
        GL_PROC_ALIAS(glSecondaryColor3uivEXT, glSecondaryColor3uiv),
        GL_PROC(glSecondaryColor3us),
        GL_PROC_ALIAS(glSecondaryColor3usEXT, glSecondaryColor3us),
        GL_PROC(glSecondaryColor3usv),
        GL_PROC_ALIAS(glSecondaryColor3usvEXT, glSecondaryColor3usv),
        GL_PROC(glTexCoord1d),
        GL_PROC(glTexCoord1dv),
        GL_PROC(glTexCoord1fv),
        GL_PROC(glTexCoord1i),
        GL_PROC(glTexCoord1iv),
        GL_PROC(glTexCoord1s),
        GL_PROC(glTexCoord1sv),
        GL_PROC(glTexCoord2d),
        GL_PROC(glTexCoord2dv),
        GL_PROC(glTexCoord2i),
        GL_PROC(glTexCoord2iv),
        GL_PROC(glTexCoord2s),
        GL_PROC(glTexCoord2sv),
        GL_PROC(glTexCoord3d),
        GL_PROC(glTexCoord3dv),
        GL_PROC(glTexCoord3fv),
        GL_PROC(glTexCoord3i),
        GL_PROC(glTexCoord3iv),
        GL_PROC(glTexCoord3s),
        GL_PROC(glTexCoord3sv),
        GL_PROC(glTexCoord4d),
        GL_PROC(glTexCoord4dv),
        GL_PROC(glTexCoord4i),
        GL_PROC(glTexCoord4iv),
        GL_PROC(glTexCoord4s),
        GL_PROC(glTexCoord4sv),
        GL_PROC(glTexEnviv),
        GL_PROC(glTranslated),
        GL_PROC(glVertex2dv),
        GL_PROC(glVertex2iv),
        GL_PROC(glVertex2s),
        GL_PROC(glVertex2sv),
        GL_PROC(glVertex3dv),
        GL_PROC(glVertex3i),
        GL_PROC(glVertex3iv),
        GL_PROC(glVertex3s),
        GL_PROC(glVertex3sv),
        GL_PROC(glVertex4dv),
        GL_PROC(glVertex4i),
        GL_PROC(glVertex4iv),
        GL_PROC(glVertex4s),
        GL_PROC(glVertex4sv),
        GL_PROC(glVertexAttrib1d),
        GL_PROC_ALIAS(glVertexAttrib1dARB, glVertexAttrib1d),
        GL_PROC(glVertexAttrib1dv),
        GL_PROC_ALIAS(glVertexAttrib1dvARB, glVertexAttrib1dv),
        GL_PROC(glVertexAttrib1s),
        GL_PROC_ALIAS(glVertexAttrib1sARB, glVertexAttrib1s),
        GL_PROC(glVertexAttrib1sv),
        GL_PROC_ALIAS(glVertexAttrib1svARB, glVertexAttrib1sv),
        GL_PROC(glVertexAttrib2d),
        GL_PROC_ALIAS(glVertexAttrib2dARB, glVertexAttrib2d),
        GL_PROC(glVertexAttrib2dv),
        GL_PROC_ALIAS(glVertexAttrib2dvARB, glVertexAttrib2dv),
        GL_PROC(glVertexAttrib2s),
        GL_PROC_ALIAS(glVertexAttrib2sARB, glVertexAttrib2s),
        GL_PROC(glVertexAttrib2sv),
        GL_PROC_ALIAS(glVertexAttrib2svARB, glVertexAttrib2sv),
        GL_PROC(glVertexAttrib3d),
        GL_PROC_ALIAS(glVertexAttrib3dARB, glVertexAttrib3d),
        GL_PROC(glVertexAttrib3dv),
        GL_PROC_ALIAS(glVertexAttrib3dvARB, glVertexAttrib3dv),
        GL_PROC(glVertexAttrib3s),
        GL_PROC_ALIAS(glVertexAttrib3sARB, glVertexAttrib3s),
        GL_PROC(glVertexAttrib3sv),
        GL_PROC_ALIAS(glVertexAttrib3svARB, glVertexAttrib3sv),
        GL_PROC(glVertexAttrib4Nbv),
        GL_PROC_ALIAS(glVertexAttrib4NbvARB, glVertexAttrib4Nbv),
        GL_PROC(glVertexAttrib4Niv),
        GL_PROC_ALIAS(glVertexAttrib4NivARB, glVertexAttrib4Niv),
        GL_PROC(glVertexAttrib4Nsv),
        GL_PROC_ALIAS(glVertexAttrib4NsvARB, glVertexAttrib4Nsv),
        GL_PROC(glVertexAttrib4Nub),
        GL_PROC_ALIAS(glVertexAttrib4NubARB, glVertexAttrib4Nub),
        GL_PROC(glVertexAttrib4Nubv),
        GL_PROC_ALIAS(glVertexAttrib4NubvARB, glVertexAttrib4Nubv),
        GL_PROC(glVertexAttrib4Nuiv),
        GL_PROC_ALIAS(glVertexAttrib4NuivARB, glVertexAttrib4Nuiv),
        GL_PROC(glVertexAttrib4Nusv),
        GL_PROC_ALIAS(glVertexAttrib4NusvARB, glVertexAttrib4Nusv),
        GL_PROC(glVertexAttrib4bv),
        GL_PROC_ALIAS(glVertexAttrib4bvARB, glVertexAttrib4bv),
        GL_PROC(glVertexAttrib4d),
        GL_PROC_ALIAS(glVertexAttrib4dARB, glVertexAttrib4d),
        GL_PROC(glVertexAttrib4dv),
        GL_PROC_ALIAS(glVertexAttrib4dvARB, glVertexAttrib4dv),
        GL_PROC(glVertexAttrib4iv),
        GL_PROC_ALIAS(glVertexAttrib4ivARB, glVertexAttrib4iv),
        GL_PROC(glVertexAttrib4s),
        GL_PROC_ALIAS(glVertexAttrib4sARB, glVertexAttrib4s),
        GL_PROC(glVertexAttrib4sv),
        GL_PROC_ALIAS(glVertexAttrib4svARB, glVertexAttrib4sv),
        GL_PROC(glVertexAttrib4ubv),
        GL_PROC(glVertexAttribP1ui),
        GL_PROC(glVertexAttribP1uiv),
        GL_PROC(glVertexAttribP2ui),
        GL_PROC(glVertexAttribP2uiv),
        GL_PROC(glVertexAttribP3ui),
        GL_PROC(glVertexAttribP3uiv),
        GL_PROC(glVertexAttribP4ui),
        GL_PROC(glVertexAttribP4uiv),
        GL_PROC(glVertexP2ui),
        GL_PROC(glVertexP2uiv),
        GL_PROC(glVertexP3ui),
        GL_PROC(glVertexP3uiv),
        GL_PROC(glVertexP4ui),
        GL_PROC(glVertexP4uiv),
        GL_PROC(glTexCoordP1ui),
        GL_PROC(glTexCoordP1uiv),
        GL_PROC(glTexCoordP2ui),
        GL_PROC(glTexCoordP2uiv),
        GL_PROC(glTexCoordP3ui),
        GL_PROC(glTexCoordP3uiv),
        GL_PROC(glTexCoordP4ui),
        GL_PROC(glTexCoordP4uiv),
        GL_PROC(glMultiTexCoordP1ui),
        GL_PROC(glMultiTexCoordP1uiv),
        GL_PROC(glMultiTexCoordP2ui),
        GL_PROC(glMultiTexCoordP2uiv),
        GL_PROC(glMultiTexCoordP3ui),
        GL_PROC(glMultiTexCoordP3uiv),
        GL_PROC(glMultiTexCoordP4ui),
        GL_PROC(glMultiTexCoordP4uiv),
        GL_PROC(glColorP3ui),
        GL_PROC(glColorP3uiv),
        GL_PROC(glColorP4ui),
        GL_PROC(glColorP4uiv),
        GL_PROC(glNormalP3ui),
        GL_PROC(glNormalP3uiv),
        GL_PROC(glSecondaryColorP3ui),
        GL_PROC(glSecondaryColorP3uiv),
        GL_PROC_ALIAS(glVertexAttrib4ubvARB, glVertexAttrib4ubv),
        GL_PROC(glVertexAttrib4uiv),
        GL_PROC_ALIAS(glVertexAttrib4uivARB, glVertexAttrib4uiv),
        GL_PROC(glVertexAttrib4usv),
        GL_PROC_ALIAS(glVertexAttrib4usvARB, glVertexAttrib4usv),
        GL_PROC(glGenProgramsARB),
        GL_PROC(glDeleteProgramsARB),
        GL_PROC(glIsProgramARB),
        GL_PROC(glBindProgramARB),
        GL_PROC(glProgramStringARB),
        GL_PROC(glProgramEnvParameter4fARB),
        GL_PROC(glProgramEnvParameter4dARB),
        GL_PROC(glProgramEnvParameter4fvARB),
        GL_PROC(glProgramEnvParameter4dvARB),
        GL_PROC(glProgramLocalParameter4fARB),
        GL_PROC(glProgramLocalParameter4dARB),
        GL_PROC(glProgramLocalParameter4fvARB),
        GL_PROC(glProgramLocalParameter4dvARB),
        GL_PROC(glGetProgramEnvParameterfvARB),
        GL_PROC(glGetProgramEnvParameterdvARB),
        GL_PROC(glGetProgramLocalParameterfvARB),
        GL_PROC(glGetProgramLocalParameterdvARB),
        GL_PROC(glGetProgramivARB),
        GL_PROC(glGetProgramStringARB),
        GL_PROC(glWindowPos2d),
        GL_PROC_ALIAS(glWindowPos2dARB, glWindowPos2d),
        GL_PROC(glWindowPos2dv),
        GL_PROC_ALIAS(glWindowPos2dvARB, glWindowPos2dv),
        GL_PROC(glWindowPos2fv),
        GL_PROC_ALIAS(glWindowPos2fvARB, glWindowPos2fv),
        GL_PROC(glWindowPos2iv),
        GL_PROC_ALIAS(glWindowPos2ivARB, glWindowPos2iv),
        GL_PROC(glWindowPos2s),
        GL_PROC_ALIAS(glWindowPos2sARB, glWindowPos2s),
        GL_PROC(glWindowPos2sv),
        GL_PROC_ALIAS(glWindowPos2svARB, glWindowPos2sv),
        GL_PROC(glWindowPos3d),
        GL_PROC_ALIAS(glWindowPos3dARB, glWindowPos3d),
        GL_PROC(glWindowPos3dv),
        GL_PROC_ALIAS(glWindowPos3dvARB, glWindowPos3dv),
        GL_PROC(glWindowPos3fv),
        GL_PROC_ALIAS(glWindowPos3fvARB, glWindowPos3fv),
        GL_PROC(glWindowPos3i),
        GL_PROC_ALIAS(glWindowPos3iARB, glWindowPos3i),
        GL_PROC(glWindowPos3iv),
        GL_PROC_ALIAS(glWindowPos3ivARB, glWindowPos3iv),
        GL_PROC(glWindowPos3s),
        GL_PROC_ALIAS(glWindowPos3sARB, glWindowPos3s),
        GL_PROC(glWindowPos3sv),
        GL_PROC_ALIAS(glWindowPos3svARB, glWindowPos3sv),
    };
#undef GL_PROC
#undef GL_PROC_ALIAS
    for (const Entry& e : kEntries)
        if (gl_streq(name, e.name)) return e.fn;
    return nullptr;
}
