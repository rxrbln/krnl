// Queries about the interfaces of programs (OpenGL 4.3 section 7.3.1, GL_ARB_program_interface_query)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/shader/glsl.h"

namespace glint {
namespace {

namespace sl = gpu::shader::glsl;

enum : uint16_t { kUniform = 1, kBlock = 2, kInput = 4, kOutput = 8, kVarying = 16, kXfbBuffer = 32, kBufVar = 64, kStorage = 128, kCounters = 256, kSub = 512, kSubUniform = 1024,
                  kVars = kUniform | kInput | kOutput, kBlocks = kBlock | kStorage | kCounters, kUnnamed = kXfbBuffer | kCounters };

uint16_t interface_of(GLenum e) {
    bool uniform;
    if (subroutine_stage(e, uniform) != sl::kNoSlot) return uniform ? kSubUniform : kSub;
    switch (e) {
    case GL_UNIFORM: return kUniform;
    case GL_UNIFORM_BLOCK: return kBlock;
    case GL_BUFFER_VARIABLE: return ssbo_ok() ? kBufVar : 0;
    case GL_SHADER_STORAGE_BLOCK: return ssbo_ok() ? kStorage : 0;
    case GL_ATOMIC_COUNTER_BUFFER: return counters_ok() ? kCounters : 0;
    case GL_PROGRAM_INPUT: return kInput;
    case GL_PROGRAM_OUTPUT: return kOutput;
    case GL_TRANSFORM_FEEDBACK_VARYING: return xfb_ok() ? kVarying : 0;
    case GL_TRANSFORM_FEEDBACK_BUFFER: return enhanced_ok() ? kXfbBuffer : 0;
    default: return 0;
    }
}

// Interfaces a property applies to, 0 for an unknown one
uint16_t interfaces_with(GLenum prop) {
    const bool enh = enhanced_ok();
    constexpr uint16_t kMem = kUniform | kBufVar;
    switch (prop) {
    case GL_NAME_LENGTH: return kVars | kBlock | kStorage | kBufVar | kVarying | kSub | kSubUniform;
    case GL_TYPE: return kVars | kBufVar | kVarying;
    case GL_ARRAY_SIZE: return kVars | kBufVar | kVarying | kSubUniform;
    case GL_NUM_COMPATIBLE_SUBROUTINES:
    case GL_COMPATIBLE_SUBROUTINES: return subroutine_ok() ? kSubUniform : 0;
    case GL_OFFSET: return enh ? kMem | kVarying : kMem;
    case GL_BLOCK_INDEX:
    case GL_ARRAY_STRIDE:
    case GL_MATRIX_STRIDE:
    case GL_IS_ROW_MAJOR: return kMem;
    case GL_ATOMIC_COUNTER_BUFFER_INDEX: return counters_ok() ? kUniform : 0;
    case GL_TOP_LEVEL_ARRAY_SIZE:
    case GL_TOP_LEVEL_ARRAY_STRIDE: return ssbo_ok() ? kBufVar : 0;
    case GL_BUFFER_DATA_SIZE: return kBlocks;
    case GL_BUFFER_BINDING:
    case GL_NUM_ACTIVE_VARIABLES:
    case GL_ACTIVE_VARIABLES: return kBlocks | kXfbBuffer;
    case GL_REFERENCED_BY_GEOMETRY_SHADER: return gs_ok() ? kVars | kBlocks | kBufVar : 0;
    case GL_REFERENCED_BY_TESS_CONTROL_SHADER:
    case GL_REFERENCED_BY_TESS_EVALUATION_SHADER: return tess_ok() ? kVars | kBlocks | kBufVar : 0;
    case GL_IS_PER_PATCH: return tess_ok() ? kInput | kOutput : 0;
    case GL_REFERENCED_BY_COMPUTE_SHADER: return compute_ok() ? kVars | kBlocks | kBufVar : 0;
    case GL_REFERENCED_BY_VERTEX_SHADER:
    case GL_REFERENCED_BY_FRAGMENT_SHADER: return kVars | kBlocks | kBufVar;
    case GL_LOCATION: return kVars | kSubUniform;
    case GL_LOCATION_INDEX: return kOutput;
    case GL_LOCATION_COMPONENT: return enh ? kInput | kOutput : 0;
    case GL_TRANSFORM_FEEDBACK_BUFFER_INDEX: return enh ? kVarying : 0;
    case GL_TRANSFORM_FEEDBACK_BUFFER_STRIDE: return enh ? kXfbBuffer : 0;
    default: return 0;
    }
}

struct Query {
    bool linked = false;
    gpu::Vec<uint32_t>* bind = nullptr;
    const sl::Program* p; // after what glsl_program() fills in
    GLuint name_of;
    uint16_t iface;
    uint32_t stage = 0; // LinkStage of subroutines

    Query(GLuint program, GLenum interface) : p(glsl_program(program, &bind, &linked)), name_of(program), iface(interface_of(interface)) {
        if (!(iface & (kSub | kSubUniform))) return;
        bool uniform;
        stage = subroutine_stage(interface, uniform);
        linked_stage = linked && p && p->compute == (stage == kGlStages);
        stage %= kGlStages;
    }
    bool linked_stage = false; // the program can have subroutines in the stage

    // Subroutines are numbered by their index, which may leave some out; uniforms in the order of the stage's list
    const sl::Subroutine* sub(uint32_t i) const {
        for (const sl::Subroutine& s : p->subroutines)
            if (s.stage == stage && s.index == i) return &s;
        return nullptr;
    }
    const sl::SubUniform& sub_var(uint32_t i) const {
        uint32_t k = 0;
        while (p->sub_uniforms[k].stage != stage || i--) ++k;
        return p->sub_uniforms[k];
    }

    const sl::Uniform& var(uint32_t i) const { return iface == kBufVar ? p->buffer_vars[i] : p->uniforms[i]; }
    bool referenced(uint32_t stages, GLenum by) const {
        if (p->compute) return by == GL_REFERENCED_BY_COMPUTE_SHADER && (stages & 1u);
        constexpr GLenum kBy[kGlStages] = {GL_REFERENCED_BY_VERTEX_SHADER, GL_REFERENCED_BY_FRAGMENT_SHADER, GL_REFERENCED_BY_GEOMETRY_SHADER,
                                           GL_REFERENCED_BY_TESS_CONTROL_SHADER, GL_REFERENCED_BY_TESS_EVALUATION_SHADER};
        for (uint32_t s = 0; s < kGlStages; ++s)
            if (kBy[s] == by) return stages >> s & 1u;
        return false;
    }

    const gpu::Vec<sl::Resource>& io() const { return iface == kInput ? p->inputs : p->outputs; }
    uint32_t count() const {
        if (!linked) return 0;
        switch (iface) {
        case kUniform: return p->active_uniforms;
        case kSub: return linked_stage ? sl::sub_indices(*p, stage) : 0u;
        case kSubUniform: {
            uint32_t n = 0;
            for (const sl::SubUniform& u : p->sub_uniforms) n += linked_stage && u.stage == stage;
            return n;
        }
        case kBlock: return static_cast<uint32_t>(p->blocks.size());
        case kBufVar: return static_cast<uint32_t>(p->buffer_vars.size());
        case kStorage: return static_cast<uint32_t>(p->storage.size());
        case kCounters: return static_cast<uint32_t>(p->counters.size());
        case kVarying: return static_cast<uint32_t>(p->captured.size());
        case kXfbBuffer: {
            uint32_t n = 0;
            for (uint32_t b = 0; b < sl::kMaxCaptureBuffers; ++b) n += p->capture_stride[b] != 0;
            return n;
        }
        default: return static_cast<uint32_t>(io().size());
        }
    }
    // Name of resource i and whether "[0]" follows it
    const char* name(uint32_t i, bool& array) const {
        array = false;
        if (iface & (kUniform | kBufVar)) return array = var(i).is_array, p->str(var(i).name);
        if (iface == kSub) return sub(i) ? p->str(sub(i)->name) : "";
        if (iface == kSubUniform) return array = sub_var(i).is_array, p->str(sub_var(i).name);
        if (iface == kBlock) return p->str(p->blocks[i].name);
        if (iface == kStorage) return p->str(p->storage[i].name);
        if (iface == kVarying) return p->str(p->captured[i].name);
        return array = io()[i].is_array, p->str(io()[i].name);
    }
    uint32_t name_bytes(uint32_t i) const {
        bool array;
        const char* s = name(i, array);
        uint32_t n = array ? 4 : 1;
        while (*s++) ++n;
        return n;
    }
    // Binding point of active transform feedback buffer i
    uint32_t xfb_buffer(uint32_t i) const {
        uint32_t b = 0;
        while (!p->capture_stride[b] || i--) ++b;
        return b;
    }
    uint32_t xfb_index(uint32_t buffer) const {
        uint32_t n = 0;
        for (uint32_t b = 0; b < buffer; ++b) n += p->capture_stride[b] != 0;
        return n;
    }
    uint32_t variables(uint32_t i, GLint* out) const {
        if (iface == kSubUniform) {
            const sl::SubUniform& u = sub_var(i);
            for (uint32_t k = 0; out && k < u.ncompat; ++k) out[k] = static_cast<GLint>(p->sub_compat[u.compat + k]);
            return u.ncompat;
        }
        if (iface == kBlock) return ubo_block_members(*p, i, out);
        if (iface == kStorage) return storage_block_members(*p, i, out);
        if (iface == kCounters) return counter_buffer_members(*p, i, out);
        const uint32_t b = xfb_buffer(i);
        uint32_t n = 0;
        for (uint32_t k = 0; k < p->captured.size(); ++k)
            if (p->captured[k].buffer == b && p->captured[k].type != sl::GlType::kNone) {
                if (out) out[n] = static_cast<GLint>(k);
                ++n;
            }
        return n;
    }
    uint32_t find(const char* s) const {
        for (uint32_t i = 0; i < count(); ++i) {
            if (iface == kVarying && p->captured[i].type == sl::GlType::kNone) continue; // not a variable
            if (iface == kSub && !sub(i)) continue;
            bool array;
            const char *a = name(i, array), *b = s;
            while (*a && *a == *b) ++a, ++b;
            if (!*a && (!*b || (array && b[0] == '[' && b[1] == '0' && b[2] == ']' && !b[3]))) return i;
            // a captured element or block named without its "[0]"
            if (!array && !*b && a[0] == '[' && a[1] == '0' && a[2] == ']' && !a[3]) return i;
        }
        return GL_INVALID_INDEX;
    }
    GLint value(uint32_t i, GLenum prop) const;
    // Location of the variable or array element s names, -1 if it has none
    GLint location(const char* s, bool index) const;
};

GLint Query::value(uint32_t i, GLenum prop) const {
    if (prop == GL_NAME_LENGTH) return static_cast<GLint>(name_bytes(i));
    if (prop == GL_NUM_ACTIVE_VARIABLES || prop == GL_NUM_COMPATIBLE_SUBROUTINES) return static_cast<GLint>(variables(i, nullptr));
    if (iface == kSubUniform) return static_cast<GLint>(prop == GL_LOCATION ? sub_var(i).location : sub_var(i).array);
    if (iface & (kUniform | kBufVar)) {
        const sl::Uniform& u = var(i);
        const bool blk = u.block != sl::kNoSlot, mem = blk || u.counter != sl::kNoSlot;
        switch (prop) {
        case GL_TYPE: return static_cast<GLint>(u.type);
        case GL_ARRAY_SIZE: return u.unsized ? 0 : static_cast<GLint>(u.array);
        case GL_OFFSET: return mem ? static_cast<GLint>(u.block_offset) : -1;
        case GL_ATOMIC_COUNTER_BUFFER_INDEX: return u.counter != sl::kNoSlot ? static_cast<GLint>(u.counter) : -1;
        case GL_TOP_LEVEL_ARRAY_SIZE: return static_cast<GLint>(u.top_size);
        case GL_TOP_LEVEL_ARRAY_STRIDE: return static_cast<GLint>(u.top_stride);
        case GL_BLOCK_INDEX: return blk ? static_cast<GLint>(u.block) : -1;
        case GL_ARRAY_STRIDE: return mem ? static_cast<GLint>(u.array_stride) : -1;
        case GL_MATRIX_STRIDE: return mem ? static_cast<GLint>(u.matrix_stride) : -1;
        case GL_IS_ROW_MAJOR: return u.row_major;
        case GL_LOCATION: return u.builtin || u.location == sl::kNoSlot ? -1 : static_cast<GLint>(u.location);
        default: return referenced(u.stages, prop);
        }
    }
    if (iface & (kStorage | kCounters)) {
        const sl::StorageBlock& b = iface == kStorage ? p->storage[i] : p->counters[i];
        if (prop == GL_BUFFER_BINDING) return static_cast<GLint>(iface == kStorage ? *glsl_storage_bind(name_of, i) : b.binding);
        return prop == GL_BUFFER_DATA_SIZE ? static_cast<GLint>(b.size) : referenced(b.stages, prop);
    }
    if (iface == kBlock) {
        const sl::UniformBlock& b = p->blocks[i];
        if (prop == GL_BUFFER_BINDING) return static_cast<GLint>((*bind)[i]);
        return prop == GL_BUFFER_DATA_SIZE ? static_cast<GLint>(b.size) : referenced(b.stages, prop);
    }
    if (iface == kXfbBuffer) {
        const uint32_t b = xfb_buffer(i);
        return static_cast<GLint>(prop == GL_BUFFER_BINDING ? b : p->capture_stride[b]);
    }
    if (iface == kVarying) {
        const sl::Captured& c = p->captured[i];
        switch (prop) {
        case GL_TYPE: return static_cast<GLint>(c.type);
        case GL_ARRAY_SIZE: return static_cast<GLint>(c.size);
        case GL_OFFSET: return static_cast<GLint>(c.offset);
        default: return static_cast<GLint>(xfb_index(c.buffer));
        }
    }
    const sl::Resource& r = io()[i];
    switch (prop) {
    case GL_TYPE: return static_cast<GLint>(r.type);
    case GL_ARRAY_SIZE: return static_cast<GLint>(r.array);
    case GL_LOCATION: return r.location == sl::kNoSlot ? -1 : static_cast<GLint>(r.location);
    case GL_LOCATION_INDEX: return r.builtin || r.stages != 2 ? -1 : r.index;
    case GL_LOCATION_COMPONENT: return r.component;
    case GL_IS_PER_PATCH: return r.patch;
    default: return referenced(r.stages, prop);
    }
}

GLint Query::location(const char* s, bool index) const {
    size_t n = 0;
    while (s[n]) ++n;
    uint32_t i, e;
    if (iface == kSubUniform)
        return linked_stage && sl::find_sub_uniform(*p, stage, s, n, i, e) ? static_cast<GLint>(p->sub_uniforms[i].location + e) : -1;
    if (iface == kUniform) {
        if (!sl::find_uniform(*p, s, n, i, e) || i >= p->active_uniforms) return -1;
    } else if (!sl::find_resource(*p, io(), s, n, i, e)) {
        return -1;
    }
    const GLint l = value(i, index ? GL_LOCATION_INDEX : GL_LOCATION);
    return l < 0 || index ? l : l + static_cast<GLint>(e * (iface == kUniform ? 1 : io()[i].step));
}

GLint resource_location(GLuint program, GLenum interface, const char* name, bool index) {
    if (begin_reject()) return -1;
    const Query q(program, interface);
    if (!q.p) return -1;
    if (!(q.iface & (index ? uint16_t{kOutput} : uint16_t{kVars | kSubUniform}))) return set_err(GL_INVALID_ENUM), -1;
    if (!q.linked) return set_err(GL_INVALID_OPERATION), -1;
    return name ? q.location(name, index) : -1;
}

} // namespace
} // namespace glint

using namespace glint;

extern "C" {

void glGetProgramInterfaceiv(GLuint program, GLenum programInterface, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    const Query q(program, programInterface);
    if (!q.p) return;
    const uint16_t lists = pname == GL_ACTIVE_RESOURCES ? 0xffff : pname == GL_MAX_NAME_LENGTH ? 0xffff & ~kUnnamed : pname == GL_MAX_NUM_ACTIVE_VARIABLES ? kBlocks | kXfbBuffer :
                           pname == GL_MAX_NUM_COMPATIBLE_SUBROUTINES ? kSubUniform : 0;
    if (!(lists & q.iface)) return set_err(GL_INVALID_OPERATION);
    const uint32_t n = q.count();
    uint32_t v = pname == GL_ACTIVE_RESOURCES ? n : 0;
    for (uint32_t i = 0; i < n && pname != GL_ACTIVE_RESOURCES; ++i) {
        const uint32_t k = pname == GL_MAX_NAME_LENGTH ? q.name_bytes(i) : q.variables(i, nullptr);
        v = k > v ? k : v;
    }
    if (params) *params = static_cast<GLint>(v);
}

GLuint glGetProgramResourceIndex(GLuint program, GLenum programInterface, const GLchar* name) {
    if (begin_reject()) return GL_INVALID_INDEX;
    const Query q(program, programInterface);
    if (!q.p) return GL_INVALID_INDEX;
    if (!q.iface || (q.iface & kUnnamed)) return set_err(GL_INVALID_ENUM), GL_INVALID_INDEX;
    return name ? q.find(name) : GL_INVALID_INDEX;
}

void glGetProgramResourceName(GLuint program, GLenum programInterface, GLuint index, GLsizei bufSize, GLsizei* length, GLchar* name) {
    if (begin_reject()) return;
    const Query q(program, programInterface);
    if (!q.p) return;
    if (!q.iface || (q.iface & kUnnamed)) return set_err(GL_INVALID_ENUM);
    if (index >= q.count() || bufSize < 0) return set_err(GL_INVALID_VALUE);
    bool array;
    const char *s = q.name(index, array), *sub = array ? "[0]" : "";
    GLsizei n = 0;
    if (name && bufSize) {
        for (; n < bufSize - 1 && *s; ++n) name[n] = *s++;
        for (; n < bufSize - 1 && *sub; ++n) name[n] = *sub++;
        name[n] = 0;
    }
    if (length) *length = n;
}

void glGetProgramResourceiv(GLuint program, GLenum programInterface, GLuint index, GLsizei propCount, const GLenum* props, GLsizei bufSize, GLsizei* length, GLint* params) {
    if (begin_reject()) return;
    const Query q(program, programInterface);
    if (!q.p) return;
    if (!q.iface) return set_err(GL_INVALID_ENUM);
    if (propCount <= 0 || bufSize < 0 || index >= q.count()) return set_err(GL_INVALID_VALUE);
    if (!props) return;
    for (GLsizei i = 0; i < propCount; ++i)
        if (!interfaces_with(props[i])) return set_err(GL_INVALID_ENUM);
    for (GLsizei i = 0; i < propCount; ++i)
        if (!(interfaces_with(props[i]) & q.iface)) return set_err(GL_INVALID_OPERATION);
    GLsizei n = 0;
    for (GLsizei i = 0; params && i < propCount && n < bufSize; ++i) {
        if (props[i] != GL_ACTIVE_VARIABLES && props[i] != GL_COMPATIBLE_SUBROUTINES) {
            params[n++] = q.value(index, props[i]);
            continue;
        }
        gpu::Vec<GLint> list;
        if (!list.resize(q.variables(index, nullptr))) return set_err(GL_OUT_OF_MEMORY);
        q.variables(index, list.data());
        for (uint32_t k = 0; k < list.size() && n < bufSize; ++k) params[n++] = list[k];
    }
    if (length) *length = n;
}

GLint glGetProgramResourceLocation(GLuint program, GLenum programInterface, const GLchar* name) {
    return resource_location(program, programInterface, name, false);
}

GLint glGetProgramResourceLocationIndex(GLuint program, GLenum programInterface, const GLchar* name) {
    return resource_location(program, programInterface, name, true);
}

} // extern "C"
