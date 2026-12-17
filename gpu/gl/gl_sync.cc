// Fence sync objects (GL 3.2 section 5.2, GL_ARB_sync), draws with a base vertex or instance and indirect draws
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"

using namespace glint;

namespace {

GlSync* find_sync(GLsync s) {
    GlContext& g = ctx();
    const uintptr_t i = reinterpret_cast<uintptr_t>(s);
    return i && i <= g.syncs.count && g.syncs[i - 1u].allocated ? &g.syncs[i - 1u] : nullptr;
}

uint32_t sync_query(GLsync s) { return kSyncQuery + static_cast<uint32_t>(reinterpret_cast<uintptr_t>(s) - 1u); }

bool poll(GLsync s, GlSync& o) {
    uint64_t v;
    if (!o.signaled) o.signaled = query_poll(sync_query(s), false, v) != QueryPoll::kPending;
    if (o.signaled) glsl_maps_sync();
    return o.signaled;
}

// Adds v to the indices of the draws in its scope
struct BaseVertex {
    explicit BaseVertex(GLint v) { ctx().base_vertex = v, set_draw_param(kBaseVertex, static_cast<uint32_t>(v)); }
    ~BaseVertex() { ctx().base_vertex = 0, set_draw_param(kBaseVertex, 0); }
    BaseVertex(const BaseVertex&) = delete;
    BaseVertex& operator=(const BaseVertex&) = delete;
};
struct BaseInstance {
    explicit BaseInstance(GLuint v) { ctx().base_instance = v, set_draw_param(kBaseInstance, v); }
    ~BaseInstance() { ctx().base_instance = 0, set_draw_param(kBaseInstance, 0); }
    BaseInstance(const BaseInstance&) = delete;
    BaseInstance& operator=(const BaseInstance&) = delete;
};

// Commands of an indirect draw, words each; nullptr with an error or without draws (GL 4.3 section 10.5)
const uint8_t* indirect_cmds(const GLvoid* indirect, uint32_t words, GLsizei draws, size_t& stride) {
    GlContext& g = ctx();
    const uintptr_t at = reinterpret_cast<uintptr_t>(indirect);
    if (g.rec_list_id || (g.core && !g.bound_indirect)) return set_err(GL_INVALID_OPERATION), nullptr;
    if (draws < 0 || (stride & 3u) || (at & 3u)) return set_err(GL_INVALID_VALUE), nullptr;
    const size_t bytes = words * 4u;
    if (!stride) stride = bytes;
    if (!draws) return nullptr;
    if (!g.bound_indirect) return static_cast<const uint8_t*>(indirect); // client memory in compatibility contexts
    const GlBuffer* b = find_buf(g, g.bound_indirect);
    const uint64_t last = uint64_t{static_cast<uint32_t>(draws) - 1u} * stride;
    if (!b || !b->ptr || b->locked() || at > b->size || bytes > b->size - at || last > b->size - at - bytes)
        return set_err(GL_INVALID_OPERATION), nullptr;
    glsl_buffer_sync(g.bound_indirect);
    return b->ptr + at;
}

// Number of draws at that offset in the buffer of GL_PARAMETER_BUFFER; false with an error
bool draw_count(GLintptr at, GLsizei max, GLsizei& draws) {
    GlContext& g = ctx();
    if (begin_reject()) return false;
    const GlBuffer* b = g.bound_param_buf ? find_buf(g, g.bound_param_buf) : nullptr;
    if (!b || g.rec_list_id) return set_err(GL_INVALID_OPERATION), false;
    if (at < 0 || (at & 3) || max < 0) return set_err(GL_INVALID_VALUE), false;
    if (!b->ptr || b->locked() || b->size < 4u || static_cast<size_t>(at) > b->size - 4u) return set_err(GL_INVALID_OPERATION), false;
    glsl_buffer_sync(g.bound_param_buf);
    __builtin_memcpy(&draws, b->ptr + at, sizeof(draws));
    draws = draws < 0 ? 0 : draws < max ? draws : max;
    return true;
}

void arrays_indirect(GLenum mode, const GLvoid* indirect, GLsizei draws, GLsizei stride) {
    if (begin_reject()) return;
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    size_t step = static_cast<size_t>(stride);
    const uint8_t* p = indirect_cmds(indirect, 4u, draws, step);
    for (GLsizei i = 0; p && i < draws; ++i, p += step) {
        uint32_t c[4]; // count, instances, first, base instance
        __builtin_memcpy(c, p, sizeof c);
        set_draw_param(kDrawId, static_cast<uint32_t>(i));
        if (c[0] && c[1])
            glDrawArraysInstancedBaseInstance(mode, static_cast<GLint>(c[2]), static_cast<GLsizei>(c[0]), static_cast<GLsizei>(c[1]), c[3]);
    }
    set_draw_param(kDrawId, 0);
}

void elements_indirect(GLenum mode, GLenum type, const GLvoid* indirect, GLsizei draws, GLsizei stride) {
    if (begin_reject()) return;
    if (!draw_mode_valid(mode) || (type != GL_UNSIGNED_BYTE && type != GL_UNSIGNED_SHORT && type != GL_UNSIGNED_INT))
        return set_err(GL_INVALID_ENUM);
    if (!ctx().bound_ibo) return set_err(GL_INVALID_OPERATION);
    const size_t size = type == GL_UNSIGNED_BYTE ? 1u : type == GL_UNSIGNED_SHORT ? 2u : 4u;
    size_t step = static_cast<size_t>(stride);
    const uint8_t* p = indirect_cmds(indirect, 5u, draws, step);
    for (GLsizei i = 0; p && i < draws; ++i, p += step) {
        uint32_t c[5]; // count, instances, first index, base vertex, base instance
        __builtin_memcpy(c, p, sizeof c);
        set_draw_param(kDrawId, static_cast<uint32_t>(i));
        if (c[0] && c[1])
            glDrawElementsInstancedBaseVertexBaseInstance(mode, static_cast<GLsizei>(c[0]), type, reinterpret_cast<const GLvoid*>(c[2] * size),
                                                          static_cast<GLsizei>(c[1]), static_cast<GLint>(c[3]), c[4]);
    }
    set_draw_param(kDrawId, 0);
}

} // namespace

// Most work ends within a few polls; longer waits sleep between them, so other clients are served
void glint::sync_finish() {
    GlContext& g = ctx();
    if (!has_glsl(g)) return flush_cs(); // drivers without queries run synchronously
    if (g.imm_pending) glsl_imm_flush();
    if (g.gpu_idle && !g.cs_pos) return;
    query_cmd(abi::GpuCmdOp::kPipeQueryBegin, kFinishQuery, static_cast<uint32_t>(abi::PipeQueryType::kFence));
    query_cmd(abi::GpuCmdOp::kPipeQueryEnd, kFinishQuery);
    uint64_t v;
    g.gpu_idle = query_poll(kFinishQuery, true, v) == QueryPoll::kReady;
}

// Earlier commands reach the server first but need not have completed
bool glint::gl_timestamp(GLint64& ns) {
    if (!query_timer_bits()) return false;
    uint64_t v = 0;
    query_cmd(abi::GpuCmdOp::kPipeQueryBegin, kNowQuery, kQueryStamp, abi::kPipeQueryNow);
    query_cmd(abi::GpuCmdOp::kPipeQueryEnd, kNowQuery);
    (void)query_poll(kNowQuery, true, v);
    ns = static_cast<GLint64>(v);
    return true;
}

extern "C" {

GLsync glFenceSync(GLenum condition, GLbitfield flags) {
    if (begin_reject()) return nullptr;
    GlContext& g = ctx();
    if (condition != GL_SYNC_GPU_COMMANDS_COMPLETE) return set_err(GL_INVALID_ENUM), nullptr;
    if (flags) return set_err(GL_INVALID_VALUE), nullptr;
    size_t i = 0;
    while (i < g.syncs.count && g.syncs[i].allocated) ++i;
    if (i == g.syncs.count && !g.syncs.resize(i + 1u)) return set_err(GL_OUT_OF_MEMORY), nullptr;
    g.syncs[i] = GlSync{true, !has_glsl(g)}; // drivers without queries run synchronously
    flush_tris();
    const GLsync s = reinterpret_cast<GLsync>(i + 1u);
    if (has_glsl(g)) {
        query_cmd(abi::GpuCmdOp::kPipeQueryBegin, sync_query(s), static_cast<uint32_t>(abi::PipeQueryType::kFence));
        query_cmd(abi::GpuCmdOp::kPipeQueryEnd, sync_query(s));
    }
    return s;
}

GLboolean glIsSync(GLsync sync) {
    if (begin_reject()) return GL_FALSE;
    return find_sync(sync) ? GL_TRUE : GL_FALSE;
}

void glDeleteSync(GLsync sync) {
    if (begin_reject() || !sync) return;
    GlSync* o = find_sync(sync);
    if (!o) return set_err(GL_INVALID_VALUE);
    if (has_glsl(ctx())) query_cmd(abi::GpuCmdOp::kPipeQueryDestroy, sync_query(sync));
    label_drop(GL_SYNC_FENCE, static_cast<GLuint>(reinterpret_cast<uintptr_t>(sync)));
    *o = GlSync{};
}

// Polls, so that a long wait does not hold up the server's other clients
GLenum glClientWaitSync(GLsync sync, GLbitfield flags, GLuint64 timeout) {
    if (begin_reject()) return GL_WAIT_FAILED;
    GlSync* o = find_sync(sync);
    if (!o || (flags & ~static_cast<GLbitfield>(GL_SYNC_FLUSH_COMMANDS_BIT))) return set_err(GL_INVALID_VALUE), GLenum{GL_WAIT_FAILED};
    if (poll(sync, *o)) return GL_ALREADY_SIGNALED;
    if (!timeout) return GL_TIMEOUT_EXPIRED;
    PollWait w;
    do {
        w.pause();
        if (poll(sync, *o)) return GL_CONDITION_SATISFIED;
    } while (timeout / 1000u > w.elapsed_us());
    return GL_TIMEOUT_EXPIRED;
}

// The server executes the commands of a context in order
void glWaitSync(GLsync sync, GLbitfield flags, GLuint64 timeout) {
    if (begin_reject()) return;
    if (!find_sync(sync) || flags || timeout != GL_TIMEOUT_IGNORED) return set_err(GL_INVALID_VALUE);
}

void glGetSynciv(GLsync sync, GLenum pname, GLsizei size, GLsizei* length, GLint* values) {
    if (ctx().lost && pname == GL_SYNC_STATUS && size > 0 && values) *values = GL_SIGNALED; // ends polling
    if (begin_reject()) return;
    GlSync* o = find_sync(sync);
    if (!o || size < 0) return set_err(GL_INVALID_VALUE);
    GLint v;
    switch (pname) {
    case GL_OBJECT_TYPE:    v = GL_SYNC_FENCE; break;
    case GL_SYNC_STATUS:    v = poll(sync, *o) ? GL_SIGNALED : GL_UNSIGNALED; break;
    case GL_SYNC_CONDITION: v = GL_SYNC_GPU_COMMANDS_COMPLETE; break;
    case GL_SYNC_FLAGS:     v = 0; break;
    default:                return set_err(GL_INVALID_ENUM);
    }
    const GLsizei n = size > 0 && values ? 1 : 0;
    if (n) *values = v;
    if (length) *length = n;
}

void glGetInteger64v(GLenum pname, GLint64* params) {
    if (query_reject() || !params) return;
    if (pname == GL_TIMESTAMP && gl_timestamp(*params)) return;
    if (pname == GL_MAX_SERVER_WAIT_TIMEOUT) return (void)(*params = 0x7fffffffffffffffll);
    if (pname == GL_MAX_ELEMENT_INDEX && es3_ok()) return (void)(*params = 0xffffffffll);
    GLint v[16] = {};
    const ErrScope err;
    glGetIntegerv(pname, v);
    if (!err.ok()) return;
    for (int i = 0, n = state_count(pname); i < n && i < 16; ++i) params[i] = v[i];
}

void glDrawElementsBaseVertex(GLenum mode, GLsizei count, GLenum type, const GLvoid* indices, GLint base) {
    const BaseVertex scope(base);
    glDrawElements(mode, count, type, indices);
}
void glDrawRangeElementsBaseVertex(GLenum mode, GLuint start, GLuint end, GLsizei count, GLenum type, const GLvoid* indices, GLint base) {
    const BaseVertex scope(base);
    glDrawRangeElements(mode, start, end, count, type, indices);
}
void glDrawElementsInstancedBaseVertex(GLenum mode, GLsizei count, GLenum type, const GLvoid* indices, GLsizei instances, GLint base) {
    const BaseVertex scope(base);
    glDrawElementsInstanced(mode, count, type, indices, instances);
}
void glDrawArraysInstancedBaseInstance(GLenum mode, GLint first, GLsizei count, GLsizei instances, GLuint baseinstance) {
    const BaseInstance scope(baseinstance);
    glDrawArraysInstanced(mode, first, count, instances);
}
void glDrawElementsInstancedBaseInstance(GLenum mode, GLsizei count, GLenum type, const GLvoid* indices, GLsizei instances,
                                         GLuint baseinstance) {
    const BaseInstance scope(baseinstance);
    glDrawElementsInstanced(mode, count, type, indices, instances);
}
void glDrawElementsInstancedBaseVertexBaseInstance(GLenum mode, GLsizei count, GLenum type, const GLvoid* indices, GLsizei instances,
                                                   GLint base, GLuint baseinstance) {
    const BaseInstance scope(baseinstance);
    glDrawElementsInstancedBaseVertex(mode, count, type, indices, instances, base);
}
void glDrawArraysIndirect(GLenum mode, const GLvoid* indirect) { arrays_indirect(mode, indirect, 1, 0); }
void glDrawElementsIndirect(GLenum mode, GLenum type, const GLvoid* indirect) { elements_indirect(mode, type, indirect, 1, 0); }
void glMultiDrawArraysIndirect(GLenum mode, const GLvoid* indirect, GLsizei drawcount, GLsizei stride) {
    arrays_indirect(mode, indirect, drawcount, stride);
}
void glMultiDrawElementsIndirect(GLenum mode, GLenum type, const GLvoid* indirect, GLsizei drawcount, GLsizei stride) {
    elements_indirect(mode, type, indirect, drawcount, stride);
}
void glMultiDrawArraysIndirectCount(GLenum mode, const GLvoid* indirect, GLintptr drawcount, GLsizei maxdrawcount, GLsizei stride) {
    if (GLsizei n; draw_count(drawcount, maxdrawcount, n)) arrays_indirect(mode, indirect, n, stride);
}
void glMultiDrawArraysIndirectCountARB(GLenum mode, const GLvoid* indirect, GLintptr drawcount, GLsizei maxdrawcount, GLsizei stride) {
    glMultiDrawArraysIndirectCount(mode, indirect, drawcount, maxdrawcount, stride);
}
void glMultiDrawElementsIndirectCount(GLenum mode, GLenum type, const GLvoid* indirect, GLintptr drawcount, GLsizei maxdrawcount, GLsizei stride) {
    if (GLsizei n; draw_count(drawcount, maxdrawcount, n)) elements_indirect(mode, type, indirect, n, stride);
}
void glMultiDrawElementsIndirectCountARB(GLenum mode, GLenum type, const GLvoid* indirect, GLintptr drawcount, GLsizei maxdrawcount, GLsizei stride) {
    glMultiDrawElementsIndirectCount(mode, type, indirect, drawcount, maxdrawcount, stride);
}
void glMultiDrawElementsBaseVertex(GLenum mode, const GLsizei* count, GLenum type, const GLvoid* const* indices, GLsizei draws, const GLint* base) {
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (draws < 0) return set_err(GL_INVALID_VALUE);
    if (!count || !indices || !base) return;
    for (GLsizei i = 0; i < draws; ++i)
        if (count[i] < 0) return set_err(GL_INVALID_VALUE);
    for (GLsizei i = 0; i < draws; ++i) {
        if (!count[i]) continue;
        set_draw_param(kDrawId, static_cast<uint32_t>(i));
        glDrawElementsBaseVertex(mode, count[i], type, indices[i], base[i]);
    }
    set_draw_param(kDrawId, 0);
}

} // extern "C"
