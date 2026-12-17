// Debug output: messages, their filter and groups, object labels (GL_KHR_debug, GL_ARB_debug_output)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"

using namespace glint;

namespace {

constexpr size_t kMaxMessage = 4096, kMaxLogged = 256, kMaxGroups = 64, kMaxLabel = 1024;
constexpr GLenum kLabelled[] = {GL_BUFFER, GL_SHADER, GL_PROGRAM, GL_VERTEX_ARRAY, GL_QUERY, GL_PROGRAM_PIPELINE, GL_TRANSFORM_FEEDBACK, GL_SAMPLER,
                                GL_TEXTURE, GL_RENDERBUFFER, GL_FRAMEBUFFER, GL_DISPLAY_LIST, GL_SYNC_FENCE};

struct Message {
    GLenum source, type, severity;
    GLuint id;
    GLsizei len;
    char* text; // owned, len characters and a null
};

// glDebugMessageControl: the last rule that matches a message decides
struct Rule {
    GLenum source, type, severity;
    GLuint id;
    bool one_id, on;
    bool matches(GLenum s, GLenum t, GLenum v, GLuint i) const {
        return (source == GL_DONT_CARE || source == s) && (type == GL_DONT_CARE || type == t) && (severity == GL_DONT_CARE || severity == v) &&
               (!one_id || id == i);
    }
    bool covers(const Rule& r) const { return matches(r.source, r.type, r.severity, r.id) && (!one_id || r.one_id); }
};

struct Group {
    size_t rules; // of the groups below
    Message msg;
};

} // namespace

struct glint::DebugState {
    GLDEBUGPROC callback;
    const void* user;
    bool sync;
    DynArray<Rule> rules;
    DynArray<Group> groups; // without the default one
    DynArray<Message> log;
    NameTable<char*> labels[sizeof(kLabelled) / sizeof(kLabelled[0])];
};

namespace {

DebugState* state() {
    GlContext& g = ctx();
    if (g.debug) return g.debug;
    auto* d = static_cast<DebugState*>(usr::malloc(sizeof(DebugState)));
    if (!d) return set_err(GL_OUT_OF_MEMORY), nullptr;
    __builtin_memset(static_cast<void*>(d), 0, sizeof(*d));
    if (!d->rules.resize(2)) return usr::free(d), set_err(GL_OUT_OF_MEMORY), nullptr;
    d->rules[0] = {GL_DONT_CARE, GL_DONT_CARE, GL_DONT_CARE, 0, false, true};
    d->rules[1] = {GL_DONT_CARE, GL_DONT_CARE, GL_DEBUG_SEVERITY_LOW, 0, false, false};
    return g.debug = d;
}

GLsizei text_len(const GLchar* s, GLsizei len) {
    if (len < 0)
        for (len = 0; s[len];) ++len;
    return len;
}

char* text_copy(const GLchar* s, GLsizei len) {
    auto* t = static_cast<char*>(usr::malloc(static_cast<size_t>(len) + 1u));
    if (!t) return set_err(GL_OUT_OF_MEMORY), nullptr;
    __builtin_memcpy(t, s, static_cast<size_t>(len));
    t[len] = '\0';
    return t;
}

bool enabled(const DebugState& d, GLenum source, GLenum type, GLenum severity, GLuint id) {
    for (size_t i = d.rules.count; i--;)
        if (d.rules[i].matches(source, type, severity, id)) return d.rules[i].on;
    return false;
}

// text has a null after its len characters when the source is the library
void message(DebugState& d, GLenum source, GLenum type, GLuint id, GLenum severity, GLsizei len, const GLchar* text) {
    if (!ctx().debug_output || !enabled(d, source, type, severity, id) || (!d.callback && d.log.count >= kMaxLogged)) return;
    char* t = text_copy(text, len);
    if (!t) return;
    if (d.callback) d.callback(source, type, id, severity, len, t, d.user);
    else if (d.log.resize(d.log.count + 1u)) return void(d.log[d.log.count - 1u] = {source, type, severity, id, len, t});
    usr::free(t);
}

bool own_source(GLenum s) { return s == GL_DEBUG_SOURCE_APPLICATION || s == GL_DEBUG_SOURCE_THIRD_PARTY; }
bool source_ok(GLenum s) { return s >= GL_DEBUG_SOURCE_API && s <= GL_DEBUG_SOURCE_OTHER; }
bool type_ok(GLenum t) { return (t >= GL_DEBUG_TYPE_ERROR && t <= GL_DEBUG_TYPE_OTHER) || (t >= GL_DEBUG_TYPE_MARKER && t <= GL_DEBUG_TYPE_POP_GROUP); }
bool severity_ok(GLenum s) { return (s >= GL_DEBUG_SEVERITY_HIGH && s <= GL_DEBUG_SEVERITY_LOW) || s == GL_DEBUG_SEVERITY_NOTIFICATION; }

const char* error_name(GLenum e) {
    switch (e) {
    case GL_INVALID_ENUM: return "GL_INVALID_ENUM";
    case GL_INVALID_VALUE: return "GL_INVALID_VALUE";
    case GL_INVALID_OPERATION: return "GL_INVALID_OPERATION";
    case GL_INVALID_FRAMEBUFFER_OPERATION: return "GL_INVALID_FRAMEBUFFER_OPERATION";
    case GL_STACK_OVERFLOW: return "GL_STACK_OVERFLOW";
    case GL_STACK_UNDERFLOW: return "GL_STACK_UNDERFLOW";
    case GL_OUT_OF_MEMORY: return "GL_OUT_OF_MEMORY";
    default: return "GL error";
    }
}

int label_kind(GLenum kind) {
    for (int i = 0; i < int(sizeof(kLabelled) / sizeof(kLabelled[0])); ++i)
        if (kLabelled[i] == kind) return i;
    return -1;
}

bool named(GLenum kind, GLuint name) {
    switch (kind) {
    case GL_BUFFER: return glIsBuffer(name);
    case GL_SHADER: return glIsShader(name);
    case GL_PROGRAM: return glIsProgram(name);
    case GL_VERTEX_ARRAY: return glIsVertexArray(name);
    case GL_QUERY: return glIsQuery(name);
    case GL_PROGRAM_PIPELINE: return glIsProgramPipeline(name);
    case GL_TRANSFORM_FEEDBACK: return glIsTransformFeedback(name);
    case GL_SAMPLER: return glIsSampler(name);
    case GL_TEXTURE: return glIsTexture(name);
    case GL_RENDERBUFFER: return glIsRenderbuffer(name);
    case GL_FRAMEBUFFER: return glIsFramebuffer(name);
    case GL_DISPLAY_LIST: return glIsList(name);
    default: return false;
    }
}

void set_label(GLenum kind, GLuint name, GLsizei len, const GLchar* label) {
    if (label && static_cast<size_t>(len = text_len(label, len)) >= kMaxLabel) return set_err(GL_INVALID_VALUE);
    char* text = nullptr;
    if (label && len && !(text = text_copy(label, len))) return;
    label_drop(kind, name);
    if (!text) return;
    DebugState* d = state();
    if (char** slot = d ? d->labels[label_kind(kind)].ensure(name) : nullptr) return void(*slot = text);
    usr::free(text), set_err(GL_OUT_OF_MEMORY);
}

void get_label(GLenum kind, GLuint name, GLsizei size, GLsizei* length, GLchar* out) {
    const DebugState* d = ctx().debug;
    char* const* slot = d ? d->labels[label_kind(kind)].find(name) : nullptr;
    const char* label = slot && *slot ? *slot : "";
    GLsizei n = text_len(label, -1);
    if (out) {
        if (n >= size) n = size ? size - 1 : 0;
        if (size) __builtin_memcpy(out, label, static_cast<size_t>(n)), out[n] = '\0';
    }
    if (length) *length = n;
}

bool label_target(GLenum kind, GLuint name) {
    if (kind == GL_SYNC_FENCE || label_kind(kind) < 0 || (kind == GL_DISPLAY_LIST && ctx().core)) return set_err(GL_INVALID_ENUM), false;
    if (!named(kind, name)) return set_err(GL_INVALID_VALUE), false;
    return true;
}

} // namespace

namespace glint {

void debug_error(GLenum e, const char* where) {
    DebugState* d = ctx().debug;
    if (!d) return;
    const char *const name = error_name(e), *const sep = where[0] == 'g' && where[1] == 'l' ? " in " : ", raised by ";
    gpu::Vec<char> t;
    const char* const parts[] = {name, sep, where};
    for (const char* s : parts)
        for (; *s; ++s)
            if (!t.push(*s)) return;
    message(*d, GL_DEBUG_SOURCE_API, GL_DEBUG_TYPE_ERROR, e, GL_DEBUG_SEVERITY_HIGH, static_cast<GLsizei>(t.size()), t.data());
}

void debug_release() {
    GlContext& g = ctx();
    DebugState* d = g.debug;
    if (!d) return;
    for (size_t i = 0; i < d->log.count; ++i) usr::free(d->log[i].text);
    for (size_t i = 0; i < d->groups.count; ++i) usr::free(d->groups[i].msg.text);
    for (NameTable<char*>& t : d->labels) t.each([](uint32_t, char* s) { usr::free(s); }), t.release();
    d->rules.release(), d->groups.release(), d->log.release();
    usr::free(d);
    g.debug = nullptr, g.debug_output = false;
}

bool debug_enable(GLenum cap, bool on) {
    DebugState* d = state();
    if (!d) return false;
    (cap == GL_DEBUG_OUTPUT ? ctx().debug_output : d->sync) = on;
    return true;
}

bool debug_enabled(GLenum cap) {
    const GlContext& g = ctx();
    return cap == GL_DEBUG_OUTPUT ? g.debug_output : g.debug && g.debug->sync;
}

bool debug_state(GLenum pname, GLint& v) {
    const DebugState* d = ctx().debug;
    switch (pname) {
    case GL_MAX_DEBUG_MESSAGE_LENGTH: v = kMaxMessage; break;
    case GL_MAX_DEBUG_LOGGED_MESSAGES: v = kMaxLogged; break;
    case GL_MAX_DEBUG_GROUP_STACK_DEPTH: v = kMaxGroups; break;
    case GL_MAX_LABEL_LENGTH: v = kMaxLabel; break;
    case GL_DEBUG_LOGGED_MESSAGES: v = d ? static_cast<GLint>(d->log.count) : 0; break;
    case GL_DEBUG_NEXT_LOGGED_MESSAGE_LENGTH: v = d && d->log.count ? d->log[0].len + 1 : 0; break;
    case GL_DEBUG_GROUP_STACK_DEPTH: v = d ? static_cast<GLint>(d->groups.count) + 1 : 1; break;
    default: return false;
    }
    return true;
}

bool debug_pointer(GLenum pname, GLvoid** p) {
    const DebugState* d = ctx().debug;
    if (pname == GL_DEBUG_CALLBACK_FUNCTION) return *p = d ? reinterpret_cast<void*>(d->callback) : nullptr, true;
    if (pname == GL_DEBUG_CALLBACK_USER_PARAM) return *p = d ? const_cast<void*>(d->user) : nullptr, true;
    return false;
}

void label_drop(GLenum kind, GLuint name) {
    DebugState* d = ctx().debug;
    char** slot = d ? d->labels[label_kind(kind)].find(name) : nullptr;
    if (slot) usr::free(*slot), *slot = nullptr;
}

} // namespace glint

void glDebugMessageControl(GLenum source, GLenum type, GLenum severity, GLsizei count, const GLuint* ids, GLboolean on) {
    if (count < 0) return set_err(GL_INVALID_VALUE);
    if ((source != GL_DONT_CARE && !source_ok(source)) || (type != GL_DONT_CARE && !type_ok(type)) || (severity != GL_DONT_CARE && !severity_ok(severity)))
        return set_err(GL_INVALID_ENUM);
    if (count && (source == GL_DONT_CARE || type == GL_DONT_CARE || severity != GL_DONT_CARE)) return set_err(GL_INVALID_OPERATION);
    DebugState* d = state();
    if (!d) return;
    const size_t base = d->groups.count ? d->groups[d->groups.count - 1u].rules : 0u;
    for (GLsizei i = 0; i < (count ? count : 1); ++i) {
        const Rule r = {source, type, severity, count ? ids[i] : 0u, count != 0, on != GL_FALSE};
        size_t n = base;
        for (size_t k = base; k < d->rules.count; ++k)
            if (!r.covers(d->rules[k])) d->rules[n++] = d->rules[k];
        d->rules.count = n;
        if (!d->rules.resize(n + 1u)) return set_err(GL_OUT_OF_MEMORY);
        d->rules[n] = r;
    }
}

void glDebugMessageInsert(GLenum source, GLenum type, GLuint id, GLenum severity, GLsizei length, const GLchar* buf) {
    if (!own_source(source) || !type_ok(type) || !severity_ok(severity)) return set_err(GL_INVALID_ENUM);
    if (!buf || static_cast<size_t>(length = text_len(buf, length)) >= kMaxMessage) return set_err(GL_INVALID_VALUE);
    if (DebugState* d = state()) message(*d, source, type, id, severity, length, buf);
}

void glDebugMessageCallback(GLDEBUGPROC callback, const void* user) {
    if (DebugState* d = state()) d->callback = callback, d->user = user;
}

GLuint glGetDebugMessageLog(GLuint count, GLsizei size, GLenum* sources, GLenum* types, GLuint* ids, GLenum* severities, GLsizei* lengths, GLchar* text) {
    if (text && size < 0) return set_err(GL_INVALID_VALUE), 0u;
    DebugState* d = ctx().debug;
    GLuint n = 0;
    for (; d && n < count && n < d->log.count; ++n) {
        const Message& m = d->log[n];
        if (text) {
            if (size <= m.len) break;
            __builtin_memcpy(text, m.text, static_cast<size_t>(m.len) + 1u);
            text += m.len + 1, size -= m.len + 1;
        }
        if (sources) sources[n] = m.source;
        if (types) types[n] = m.type;
        if (ids) ids[n] = m.id;
        if (severities) severities[n] = m.severity;
        if (lengths) lengths[n] = m.len + 1;
        usr::free(m.text);
    }
    if (n) {
        d->log.count -= n;
        __builtin_memmove(d->log.data, d->log.data + n, d->log.count * sizeof(Message));
    }
    return n;
}

void glPushDebugGroup(GLenum source, GLuint id, GLsizei length, const GLchar* text) {
    if (!own_source(source)) return set_err(GL_INVALID_ENUM);
    if (!text || static_cast<size_t>(length = text_len(text, length)) >= kMaxMessage) return set_err(GL_INVALID_VALUE);
    DebugState* d = state();
    if (!d) return;
    const size_t n = d->groups.count;
    if (n + 1u >= kMaxGroups) return set_err(GL_STACK_OVERFLOW);
    char* copy = text_copy(text, length);
    if (!copy) return;
    if (!d->groups.resize(n + 1u)) return usr::free(copy), set_err(GL_OUT_OF_MEMORY);
    d->groups[n] = {d->rules.count, {source, GL_DEBUG_TYPE_POP_GROUP, GL_DEBUG_SEVERITY_NOTIFICATION, id, length, copy}};
    message(*d, source, GL_DEBUG_TYPE_PUSH_GROUP, id, GL_DEBUG_SEVERITY_NOTIFICATION, length, text);
}

void glPopDebugGroup() {
    DebugState* d = ctx().debug;
    if (!d || !d->groups.count) return set_err(GL_STACK_UNDERFLOW);
    const Group top = d->groups[--d->groups.count];
    d->rules.count = top.rules;
    message(*d, top.msg.source, top.msg.type, top.msg.id, top.msg.severity, top.msg.len, top.msg.text);
    usr::free(top.msg.text);
}

void glObjectLabel(GLenum identifier, GLuint name, GLsizei length, const GLchar* label) {
    if (label_target(identifier, name)) set_label(identifier, name, length, label);
}

void glGetObjectLabel(GLenum identifier, GLuint name, GLsizei size, GLsizei* length, GLchar* label) {
    if (size < 0) return set_err(GL_INVALID_VALUE);
    if (label_target(identifier, name)) get_label(identifier, name, size, length, label);
}

// Sync objects are numbers as well, see glFenceSync
void glObjectPtrLabel(const void* ptr, GLsizei length, const GLchar* label) {
    if (!glIsSync(static_cast<GLsync>(const_cast<void*>(ptr)))) return set_err(GL_INVALID_VALUE);
    set_label(GL_SYNC_FENCE, static_cast<GLuint>(reinterpret_cast<uintptr_t>(ptr)), length, label);
}

void glGetObjectPtrLabel(const void* ptr, GLsizei size, GLsizei* length, GLchar* label) {
    if (size < 0 || !glIsSync(static_cast<GLsync>(const_cast<void*>(ptr)))) return set_err(GL_INVALID_VALUE);
    get_label(GL_SYNC_FENCE, static_cast<GLuint>(reinterpret_cast<uintptr_t>(ptr)), size, length, label);
}

void glDebugMessageControlARB(GLenum source, GLenum type, GLenum severity, GLsizei count, const GLuint* ids, GLboolean on) { glDebugMessageControl(source, type, severity, count, ids, on); }
void glDebugMessageInsertARB(GLenum source, GLenum type, GLuint id, GLenum severity, GLsizei length, const GLchar* buf) { glDebugMessageInsert(source, type, id, severity, length, buf); }
void glDebugMessageCallbackARB(GLDEBUGPROC callback, const void* user) { glDebugMessageCallback(callback, user); }
GLuint glGetDebugMessageLogARB(GLuint count, GLsizei size, GLenum* sources, GLenum* types, GLuint* ids, GLenum* severities, GLsizei* lengths, GLchar* text) {
    return glGetDebugMessageLog(count, size, sources, types, ids, severities, lengths, text);
}
