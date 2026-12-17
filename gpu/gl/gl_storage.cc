// Memory shaders write: shader storage and atomic counter buffers, image units, compute dispatch (GL 4.2 and 4.3)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/pipe.h"
#include "core/shader/glsl.h"

namespace glint {

namespace sl = gpu::shader::glsl;
using abi::PipeFmt;

namespace {

const sl::Options& opt() { return glsl_options(); }

constexpr uint32_t kVs = 0, kFs = 1, kCs = 2, kGs = 3, kTc = 4, kTe = 5; // per-stage limits of sl::Options
constexpr uint32_t kMaxCounterBytes = 65536;

// glBindImageTexture's target rules: textures with layers to select from
bool layered_target(GLenum target) {
    return target == GL_TEXTURE_3D || target == GL_TEXTURE_CUBE_MAP || target == GL_TEXTURE_1D_ARRAY || target == GL_TEXTURE_2D_ARRAY ||
           target == GL_TEXTURE_CUBE_MAP_ARRAY || target == GL_TEXTURE_2D_MULTISAMPLE_ARRAY;
}

} // namespace

bool ssbo_ok() { return has_glsl(ctx()) && opt().storage_buffers; }
bool counters_ok() { return has_glsl(ctx()) && opt().atomic_counters; }
bool images_ok() { return has_glsl(ctx()) && opt().images; }
bool compute_ok() { return has_glsl(ctx()) && opt().compute; }

void storage_limits(sl::Options& o) {
    const abi::PipeCaps& c = ctx().pipe_caps;
    const bool fs = o.max_version >= 140 && (c.features2 & abi::kPipeFeat2FragmentStores), vs = c.features2 & abi::kPipeFeat2VertexStores;
    const bool gs = vs && o.max_version >= 150, ts = vs && o.tessellation, cs = fs && (c.features & abi::kPipeFeatCompute) && c.max_cs_threads;
    auto least = [](uint32_t a, uint32_t b) { return a < b ? a : b; };
    // Storage blocks come first, the counter buffers of a stage take the slots behind them
    constexpr uint32_t kBlocks = 8, kImages = 8; // what the extensions require of fragment and compute shaders
    const uint32_t gfx = fs ? least(c.max_gfx_storage_bufs, gpu::pipe::kMaxGfxStorageBufs) : 0u;
    const uint32_t cbufs = cs ? least(c.max_cs_storage_bufs, gpu::pipe::kMaxStorageBufs) : 0u;
    if (gfx >= kBlocks && c.max_storage_range >= 1u << 24) {
        o.storage_buffers = true;
        const uint32_t ctr = least(gfx - kBlocks, kMaxCounterBindings), cctr = cbufs > kBlocks ? least(cbufs - kBlocks, kMaxCounterBindings) : 0u;
        const uint32_t n[sl::kStages] = {vs ? kBlocks : 0u, gfx - ctr, cbufs - cctr, gs ? kBlocks : 0u, ts ? kBlocks : 0u, ts ? kBlocks : 0u};
        const uint32_t k[sl::kStages] = {vs ? ctr : 0u, ctr, cctr, gs ? ctr : 0u, ts ? ctr : 0u, ts ? ctr : 0u};
        for (uint32_t s = 0; s < sl::kStages; ++s) o.max_storage_blocks[s] = n[s], o.max_counter_buffers[s] = k[s], o.max_counters[s] = k[s] ? kMaxCounterBytes / 4u : 0u;
        const uint32_t all = n[kVs] + n[kFs] + n[kGs] + n[kTc] + n[kTe], call = k[kVs] + k[kFs] + k[kGs] + k[kTc] + k[kTe];
        o.max_combined_storage_blocks = all > n[kCs] ? all : n[kCs], o.max_combined_counter_buffers = call > k[kCs] ? call : k[kCs];
        o.max_storage_bindings = kMaxSsboBindings;
        o.max_storage_block_size = least(c.max_storage_range, 0x7ffffffcu);
        o.atomic_counters = ctr != 0u;
        o.max_combined_counters = kMaxCounterBytes / 4u, o.max_counter_bindings = kMaxCounterBindings, o.max_counter_buffer_size = kMaxCounterBytes;
    }
    const uint32_t img = fs ? least(c.max_gfx_images, gpu::pipe::kMaxGfxImages) : 0u, cimg = cs ? least(c.max_cs_images, gpu::pipe::kMaxImages) : 0u;
    if (img >= kImages && classes_ok() && tex_buffer_ok()) {
        o.images = true, o.max_image_units = kMaxImageUnits;
        const uint32_t n[sl::kStages] = {vs ? img : 0u, img, cimg, gs ? img : 0u, ts ? img : 0u, ts ? img : 0u}, all = n[kVs] + n[kFs] + n[kGs] + n[kTc] + n[kTe];
        for (uint32_t s = 0; s < sl::kStages; ++s) o.max_images[s] = n[s];
        o.max_combined_images = all > n[kCs] ? all : n[kCs];
    }
    o.max_shader_outputs = o.max_combined_images + o.max_combined_storage_blocks + o.max_draw_buffers;
    // Minimum limits of GL 4.3
    if (o.storage_buffers && o.images && cbufs > kBlocks && cimg >= kImages && c.max_cs_threads >= 1024 && c.max_cs_size_x >= 1024 && c.max_cs_size_y >= 1024 &&
        c.max_cs_size_z >= 64 && c.max_cs_shared >= 32768) {
        o.compute = true;
        for (uint32_t& n : o.max_group_count) n = 65535u;
        o.max_group_size[0] = c.max_cs_size_x, o.max_group_size[1] = c.max_cs_size_y, o.max_group_size[2] = c.max_cs_size_z;
        o.max_group_invocations = c.max_cs_threads, o.max_shared_bytes = c.max_cs_shared;
        o.max_compute_texture_units = o.max_texture_image_units;
        const uint32_t units = o.max_combined_texture_units + o.max_compute_texture_units;
        o.max_combined_texture_units = units < kMaxTexUnits ? units : kMaxTexUnits;
    }
    // GL_ARB_ES3_1_compatibility
    constexpr uint32_t kNeed = abi::kPipeFeat2HelperInput | abi::kPipeFeat2FloatExchange;
    if (o.max_es == 300 && o.compute && o.atomic_counters && o.gpu_shader5 && o.texture_ms && o.max_storage_block_size >= 1u << 27 && (c.features2 & kNeed) == kNeed)
        o.max_es = 310;
}

bool buf_slots(GLenum target, BufSlots& s) {
    GlContext& g = ctx();
    if (target == GL_UNIFORM_BUFFER && ubo_ok()) return s = {g.ubo.bind, kMaxUboBindings, kUboAlign}, true;
    if (target == GL_SHADER_STORAGE_BUFFER && ssbo_ok()) return s = {g.storage.ssbo, kMaxSsboBindings, kSsboAlign}, true;
    if (target == GL_ATOMIC_COUNTER_BUFFER && counters_ok()) return s = {g.storage.counter, kMaxCounterBindings, 4u}, true;
    return false;
}

void storage_buffer_deleted(uint32_t id) {
    GlStorage& s = ctx().storage;
    if (s.ssbo_bound == id) s.ssbo_bound = 0u;
    if (s.counter_bound == id) s.counter_bound = 0u;
    if (s.dispatch_bound == id) s.dispatch_bound = 0u;
    for (GlUboBinding& b : s.ssbo)
        if (b.buf == id) b = {};
    for (GlUboBinding& b : s.counter)
        if (b.buf == id) b = {};
}

void storage_texture_deleted(uint32_t id) {
    for (GlImageUnit& u : ctx().storage.image)
        if (u.tex == id) u = {};
}

bool storage_indexed(GLenum target, GLuint index, GLint64& v) {
    const GlStorage& st = ctx().storage;
    auto buffer = [&](const GlUboBinding* bind, uint32_t n, uint32_t what) {
        if (index >= n) return set_err(GL_INVALID_VALUE), true;
        const GlUboBinding& b = bind[index];
        return v = static_cast<GLint64>(what == 0 ? b.buf : what == 1 ? b.off : b.size), true;
    };
    switch (target) {
    case GL_SHADER_STORAGE_BUFFER_BINDING: case GL_SHADER_STORAGE_BUFFER_START: case GL_SHADER_STORAGE_BUFFER_SIZE:
        return ssbo_ok() && buffer(st.ssbo, kMaxSsboBindings, target - GL_SHADER_STORAGE_BUFFER_BINDING);
    case GL_ATOMIC_COUNTER_BUFFER_BINDING: case GL_ATOMIC_COUNTER_BUFFER_START: case GL_ATOMIC_COUNTER_BUFFER_SIZE:
        return counters_ok() && buffer(st.counter, kMaxCounterBindings, target - GL_ATOMIC_COUNTER_BUFFER_BINDING);
    case GL_MAX_COMPUTE_WORK_GROUP_COUNT: case GL_MAX_COMPUTE_WORK_GROUP_SIZE:
        if (!compute_ok()) return false;
        if (index >= 3u) return set_err(GL_INVALID_VALUE), true;
        return v = target == GL_MAX_COMPUTE_WORK_GROUP_COUNT ? opt().max_group_count[index] : opt().max_group_size[index], true;
    case GL_IMAGE_BINDING_NAME: case GL_IMAGE_BINDING_LEVEL: case GL_IMAGE_BINDING_LAYERED: case GL_IMAGE_BINDING_LAYER:
    case GL_IMAGE_BINDING_ACCESS: case GL_IMAGE_BINDING_FORMAT: break;
    default: return false;
    }
    if (!images_ok()) return false;
    if (index >= kMaxImageUnits) return set_err(GL_INVALID_VALUE), true;
    const GlImageUnit& u = st.image[index];
    v = target == GL_IMAGE_BINDING_NAME ? static_cast<GLint64>(u.tex) : target == GL_IMAGE_BINDING_LEVEL ? u.level
      : target == GL_IMAGE_BINDING_LAYERED ? u.layered : target == GL_IMAGE_BINDING_LAYER ? u.layer
      : target == GL_IMAGE_BINDING_ACCESS ? (u.access ? u.access : GL_READ_ONLY) : (u.format ? u.format : GL_R8);
    return true;
}

bool storage_get_integer(GLenum pname, const sl::Options& o, GLint& v) {
    const GlStorage& s = ctx().storage;
    auto num = [&](bool has, uint32_t n) { return v = static_cast<GLint>(n), has; };
    const bool gs = gs_ok();
    switch (pname) {
    case GL_SHADER_STORAGE_BUFFER_BINDING: return num(ssbo_ok(), s.ssbo_bound);
    case GL_MAX_VERTEX_SHADER_STORAGE_BLOCKS: return num(ssbo_ok(), o.max_storage_blocks[kVs]);
    case GL_MAX_GEOMETRY_SHADER_STORAGE_BLOCKS: return num(ssbo_ok() && gs, o.max_storage_blocks[kGs]);
    case GL_MAX_FRAGMENT_SHADER_STORAGE_BLOCKS: return num(ssbo_ok(), o.max_storage_blocks[kFs]);
    case GL_MAX_COMPUTE_SHADER_STORAGE_BLOCKS: return num(ssbo_ok() && compute_ok(), o.max_storage_blocks[kCs]);
    case GL_MAX_COMBINED_SHADER_STORAGE_BLOCKS: return num(ssbo_ok(), o.max_combined_storage_blocks);
    case GL_MAX_SHADER_STORAGE_BUFFER_BINDINGS: return num(ssbo_ok(), o.max_storage_bindings);
    case GL_MAX_SHADER_STORAGE_BLOCK_SIZE: return num(ssbo_ok(), o.max_storage_block_size);
    case GL_SHADER_STORAGE_BUFFER_OFFSET_ALIGNMENT: return num(ssbo_ok(), kSsboAlign);
    case GL_MAX_COMBINED_SHADER_OUTPUT_RESOURCES: return num(ssbo_ok() || images_ok(), o.max_shader_outputs);
    case GL_ATOMIC_COUNTER_BUFFER_BINDING: return num(counters_ok(), s.counter_bound);
    case GL_MAX_VERTEX_ATOMIC_COUNTER_BUFFERS: return num(counters_ok(), o.max_counter_buffers[kVs]);
    case GL_MAX_GEOMETRY_ATOMIC_COUNTER_BUFFERS: return num(counters_ok() && gs, o.max_counter_buffers[kGs]);
    case GL_MAX_FRAGMENT_ATOMIC_COUNTER_BUFFERS: return num(counters_ok(), o.max_counter_buffers[kFs]);
    case GL_MAX_COMPUTE_ATOMIC_COUNTER_BUFFERS: return num(counters_ok() && compute_ok(), o.max_counter_buffers[kCs]);
    case GL_MAX_COMBINED_ATOMIC_COUNTER_BUFFERS: return num(counters_ok(), o.max_combined_counter_buffers);
    case GL_MAX_VERTEX_ATOMIC_COUNTERS: return num(counters_ok(), o.max_counters[kVs]);
    case GL_MAX_GEOMETRY_ATOMIC_COUNTERS: return num(counters_ok() && gs, o.max_counters[kGs]);
    case GL_MAX_FRAGMENT_ATOMIC_COUNTERS: return num(counters_ok(), o.max_counters[kFs]);
    case GL_MAX_COMPUTE_ATOMIC_COUNTERS: return num(counters_ok() && compute_ok(), o.max_counters[kCs]);
    case GL_MAX_COMBINED_ATOMIC_COUNTERS: return num(counters_ok(), o.max_combined_counters);
    // Required by the extension whether the stages exist or not
    case GL_MAX_TESS_CONTROL_ATOMIC_COUNTER_BUFFERS: return num(counters_ok(), o.max_counter_buffers[kTc]);
    case GL_MAX_TESS_EVALUATION_ATOMIC_COUNTER_BUFFERS: return num(counters_ok(), o.max_counter_buffers[kTe]);
    case GL_MAX_TESS_CONTROL_ATOMIC_COUNTERS: return num(counters_ok(), o.max_counters[kTc]);
    case GL_MAX_TESS_EVALUATION_ATOMIC_COUNTERS: return num(counters_ok(), o.max_counters[kTe]);
    case GL_MAX_TESS_CONTROL_IMAGE_UNIFORMS: return num(images_ok(), o.max_images[kTc]);
    case GL_MAX_TESS_EVALUATION_IMAGE_UNIFORMS: return num(images_ok(), o.max_images[kTe]);
    case GL_MAX_TESS_CONTROL_SHADER_STORAGE_BLOCKS: return num(ssbo_ok(), o.max_storage_blocks[kTc]);
    case GL_MAX_TESS_EVALUATION_SHADER_STORAGE_BLOCKS: return num(ssbo_ok(), o.max_storage_blocks[kTe]);
    case GL_MAX_ATOMIC_COUNTER_BUFFER_SIZE: return num(counters_ok(), o.max_counter_buffer_size);
    case GL_MAX_ATOMIC_COUNTER_BUFFER_BINDINGS: return num(counters_ok(), o.max_counter_bindings);
    case GL_MAX_IMAGE_UNITS: return num(images_ok(), o.max_image_units);
    case GL_MAX_IMAGE_SAMPLES: return num(images_ok(), 0u);
    case GL_MAX_VERTEX_IMAGE_UNIFORMS: return num(images_ok(), o.max_images[kVs]);
    case GL_MAX_GEOMETRY_IMAGE_UNIFORMS: return num(images_ok() && gs, o.max_images[kGs]);
    case GL_MAX_FRAGMENT_IMAGE_UNIFORMS: return num(images_ok(), o.max_images[kFs]);
    case GL_MAX_COMPUTE_IMAGE_UNIFORMS: return num(images_ok() && compute_ok(), o.max_images[kCs]);
    case GL_MAX_COMBINED_IMAGE_UNIFORMS: return num(images_ok(), o.max_combined_images);
    case GL_DISPATCH_INDIRECT_BUFFER_BINDING: return num(compute_ok(), s.dispatch_bound);
    case GL_MAX_COMPUTE_UNIFORM_BLOCKS: return num(compute_ok(), o.max_stage_blocks);
    case GL_MAX_COMPUTE_TEXTURE_IMAGE_UNITS: return num(compute_ok(), o.max_compute_texture_units);
    case GL_MAX_COMPUTE_SHARED_MEMORY_SIZE: return num(compute_ok(), o.max_shared_bytes);
    case GL_MAX_COMPUTE_UNIFORM_COMPONENTS: return num(compute_ok(), sl::stage_uniform_components(o));
    case GL_MAX_COMBINED_COMPUTE_UNIFORM_COMPONENTS:
        return num(compute_ok(), sl::stage_uniform_components(o) + o.max_stage_blocks * (o.max_block_size / 4u));
    case GL_MAX_COMPUTE_WORK_GROUP_INVOCATIONS: return num(compute_ok(), o.max_group_invocations);
    default: return false;
    }
}

// True when pname is handled, by an error too
bool storage_program_iv(const sl::Program& p, GLenum pname, GLint* v) {
    if (pname == GL_ACTIVE_ATOMIC_COUNTER_BUFFERS && counters_ok()) return *v = static_cast<GLint>(p.counters.size()), true;
    if (pname != GL_COMPUTE_WORK_GROUP_SIZE || !compute_ok()) return false;
    if (!p.compute) return set_err(GL_INVALID_OPERATION), true;
    for (uint32_t i = 0; i < 3; ++i) v[i] = static_cast<GLint>(p.vs.local_size[i]);
    return true;
}

uint32_t storage_block_members(const sl::Program& p, uint32_t block, GLint* out) {
    // Elements of a block array share the members listed for the first one
    for (uint32_t head = block;; --head) {
        uint32_t n = 0;
        for (uint32_t i = 0; i < p.buffer_vars.size(); ++i) {
            if (p.buffer_vars[i].block != head) continue;
            if (out) out[n] = static_cast<GLint>(i);
            ++n;
        }
        if (n || !head) return n;
    }
}

uint32_t counter_buffer_members(const sl::Program& p, uint32_t buffer, GLint* out) {
    uint32_t n = 0;
    for (uint32_t i = 0; i < p.active_uniforms; ++i) {
        if (p.uniforms[i].counter != buffer) continue;
        if (out) out[n] = static_cast<GLint>(i);
        ++n;
    }
    return n;
}

PipeFmt image_unit_fmt(GLenum format) {
    const PipeFmt f = store_fmt(base_internal_format(static_cast<GLint>(format)), color_fmt(format));
    return f == kColorFmt ? PipeFmt::kR8G8B8A8Unorm : f;
}

bool image_view(const GlImageUnit& u, GLenum type, ImageView& v) {
    enum : uint32_t { k1D, k2D, k3D, kRect, kCube, kBuffer, k1DArray, k2DArray, kCubeArray, kKinds = 11 }; // order of the GL types
    v = {};
    GlTexture* t = u.tex ? find_tex(ctx(), u.tex) : nullptr;
    const uint32_t k = (type - GL_IMAGE_1D) % kKinds;
    if (!t || k > kCubeArray || !sl::image_format(t->ifmt)) return false;
    v.tex = t, v.fmt = image_unit_fmt(u.format);
    const uint32_t bytes = gpu::pipe::fmt_info(v.fmt).bytes;
    if (t->target == GL_TEXTURE_BUFFER) {
        TexBufferView b;
        if (k != kBuffer || !tex_buffer_view(*t, b) || gpu::pipe::fmt_info(b.fmt).bytes != bytes) return false;
        v.first = b.offset, v.layers = v.size[0] = b.elements;
        return true;
    }
    v.size[3] = t->samples; // known although such images cannot be accessed
    if (k == kBuffer || t->samples || !glsl_tex_base_ready(*t)) return false;
    const uint32_t level = static_cast<uint32_t>(u.level), base = t->base_level > 0 ? static_cast<uint32_t>(t->base_level) : 0u;
    TexPlace at;
    const bool cube = t->target == GL_TEXTURE_CUBE_MAP, is3d = t->target == GL_TEXTURE_3D;
    if (level < base || (level > base && static_cast<int32_t>(level) > t->max_level)) return false;
    for (uint32_t f = 0; f < (cube ? uint32_t{kCubeFaces} : 1u); ++f) // all faces of one storage
        if (!tex_place(*t, level, cube ? f : kCubeFaces, at) || at.handle != t->pipe_handle) return false;
    if (!gpu::pipe::fmt_view_ok(at.fmt, v.fmt) || fmt_is_ds(at.fmt)) return false;
    const uint32_t layers = cube ? kCubeFaces : at.d;
    const bool one = layered_target(t->target) && !u.layered;
    if (one && static_cast<uint32_t>(u.layer) >= layers) return false;
    // A layer by itself is a one- or two-dimensional image
    const GLenum tt = t->target;
    const bool line = tt == GL_TEXTURE_1D || tt == GL_TEXTURE_1D_ARRAY;
    const uint32_t is = one ? (line ? k1D : k2D) : line ? (tt == GL_TEXTURE_1D ? k1D : k1DArray) : is3d ? k3D : tt == GL_TEXTURE_RECTANGLE ? kRect
                      : cube ? kCube : tt == GL_TEXTURE_2D_ARRAY ? k2DArray : tt == GL_TEXTURE_CUBE_MAP_ARRAY ? kCubeArray : k2D;
    if (is != k) return false;
    v.handle = at.handle, v.level = at.level;
    v.first = one ? at.first + static_cast<uint32_t>(u.layer) : is3d ? 0u : at.first;
    v.layers = one ? 1u : is3d ? 0u : layers;
    const uint32_t size[4] = {at.w, k == k1DArray ? layers : at.h, k == kCubeArray ? layers / 6u : layers, 0u};
    __builtin_memcpy(v.size, size, sizeof(size));
    return true;
}

namespace {

void bind_image(GlImageUnit& to, const GlImageUnit& u) {
    glsl_imm_flush(), flush_tris();
    to = u;
    GlTexture* t = u.tex ? find_tex(ctx(), u.tex) : nullptr;
    if (t && t->target != GL_TEXTURE_BUFFER) t->rgba = true; // converted with the first use
}

bool program_counter(const sl::Program* p, GLuint index) {
    if (!p) return false;
    return index < p->counters.size() || (set_err(GL_INVALID_VALUE), false);
}

} // namespace
} // namespace glint

using namespace glint;

extern "C" {

void glShaderStorageBlockBinding(GLuint program, GLuint block, GLuint binding) {
    if (gl_compile([=] { glShaderStorageBlockBinding(program, block, binding); })) return;
    if (begin_reject()) return;
    if (!ssbo_ok()) return set_err(GL_INVALID_OPERATION);
    const sl::Program* p = glsl_program(program, nullptr);
    if (!p) return;
    if (block >= p->storage.size() || binding >= kMaxSsboBindings) return set_err(GL_INVALID_VALUE);
    *glsl_storage_bind(program, block) = binding;
}

void glGetActiveAtomicCounterBufferiv(GLuint program, GLuint index, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    if (!counters_ok()) return set_err(GL_INVALID_OPERATION);
    const sl::Program* p = glsl_program(program, nullptr);
    if (!program_counter(p, index) || !params) return;
    const sl::StorageBlock& b = p->counters[index];
    const uint32_t stages = p->compute ? 0u : b.stages;
    switch (pname) {
    case GL_ATOMIC_COUNTER_BUFFER_BINDING: *params = static_cast<GLint>(b.binding); break;
    case GL_ATOMIC_COUNTER_BUFFER_DATA_SIZE: *params = static_cast<GLint>(b.size); break;
    case GL_ATOMIC_COUNTER_BUFFER_ACTIVE_ATOMIC_COUNTERS: *params = static_cast<GLint>(counter_buffer_members(*p, index, nullptr)); break;
    case GL_ATOMIC_COUNTER_BUFFER_ACTIVE_ATOMIC_COUNTER_INDICES: counter_buffer_members(*p, index, params); break;
    case GL_ATOMIC_COUNTER_BUFFER_REFERENCED_BY_VERTEX_SHADER: *params = stages & 1u; break;
    case GL_ATOMIC_COUNTER_BUFFER_REFERENCED_BY_FRAGMENT_SHADER: *params = stages >> 1 & 1u; break;
    case GL_ATOMIC_COUNTER_BUFFER_REFERENCED_BY_GEOMETRY_SHADER: *params = stages >> 2 & 1u; break;
    case GL_ATOMIC_COUNTER_BUFFER_REFERENCED_BY_TESS_CONTROL_SHADER: *params = stages >> 3 & 1u; break;
    case GL_ATOMIC_COUNTER_BUFFER_REFERENCED_BY_TESS_EVALUATION_SHADER: *params = stages >> 4 & 1u; break;
    case GL_ATOMIC_COUNTER_BUFFER_REFERENCED_BY_COMPUTE_SHADER: *params = p->compute; break;
    default: set_err(GL_INVALID_ENUM); break;
    }
}

void glBindImageTexture(GLuint unit, GLuint texture, GLint level, GLboolean layered, GLint layer, GLenum access, GLenum format) {
    if (gl_compile([=] { glBindImageTexture(unit, texture, level, layered, layer, access, format); })) return;
    if (begin_reject()) return;
    if (!images_ok()) return set_err(GL_INVALID_OPERATION);
    const bool access_ok = access == GL_READ_ONLY || access == GL_WRITE_ONLY || access == GL_READ_WRITE;
    GlTexture* t = texture ? user_tex(texture) : nullptr;
    if (unit >= kMaxImageUnits || level < 0 || layer < 0 || !access_ok || !sl::image_format(format) || (texture && !t)) return set_err(GL_INVALID_VALUE);
    const bool has_layers = t && layered_target(t->target);
    bind_image(ctx().storage.image[unit], {texture, level, has_layers ? layer : 0, access, format, has_layers && layered});
}

void glBindImageTextures(GLuint first, GLsizei count, const GLuint* textures) {
    if (!bind_range(first, count, images_ok() ? kMaxImageUnits : 0u)) return;
    for (GLuint i = 0; i < static_cast<GLuint>(count); ++i) {
        GlImageUnit& u = ctx().storage.image[first + i];
        if (!textures || !textures[i]) {
            bind_image(u, {0u, 0, 0, GL_READ_ONLY, GL_R8, false});
            continue;
        }
        const GlTexture* t = user_tex(textures[i]);
        GLint size = 0;
        if (t && t->target != GL_TEXTURE_BUFFER) {
            TexBox b;
            size = level_box(*t, 0u, b) && b.w && b.h && b.d;
        }
        // Sized internal formats of textures are format layout qualifiers or no image formats at all
        if (!t || (t->target != GL_TEXTURE_BUFFER && !size) || !sl::image_format(t->ifmt)) set_err(GL_INVALID_OPERATION);
        else bind_image(u, {textures[i], 0, 0, GL_READ_WRITE, t->ifmt, layered_target(t->target)});
    }
}

// Commands run in order and see what earlier ones wrote; buffers are read back when the application asks for them
// Drivers order draws that use the same memory (kPipeFeat2TargetReads), geometry kept back must not join later one
void glTextureBarrier() {
    if (gl_compile([] { glTextureBarrier(); })) return;
    if (!begin_reject()) glsl_imm_flush(), flush_tris();
}
void glTextureBarrierNV() { glTextureBarrier(); }

void glMemoryBarrier(GLbitfield barriers) {
    if (gl_compile([=] { glMemoryBarrier(barriers); })) return;
    if (begin_reject()) return;
    if (!ssbo_ok() && !images_ok()) return set_err(GL_INVALID_OPERATION);
    const GLbitfield known = GL_VERTEX_ATTRIB_ARRAY_BARRIER_BIT | GL_ELEMENT_ARRAY_BARRIER_BIT | GL_UNIFORM_BARRIER_BIT | GL_TEXTURE_FETCH_BARRIER_BIT |
                             GL_SHADER_IMAGE_ACCESS_BARRIER_BIT | GL_COMMAND_BARRIER_BIT | GL_PIXEL_BUFFER_BARRIER_BIT | GL_TEXTURE_UPDATE_BARRIER_BIT |
                             GL_BUFFER_UPDATE_BARRIER_BIT | GL_FRAMEBUFFER_BARRIER_BIT | GL_TRANSFORM_FEEDBACK_BARRIER_BIT | GL_ATOMIC_COUNTER_BARRIER_BIT |
                             GL_SHADER_STORAGE_BARRIER_BIT | GL_CLIENT_MAPPED_BUFFER_BARRIER_BIT | GL_QUERY_BUFFER_BARRIER_BIT;
    if (barriers != GL_ALL_BARRIER_BITS && (barriers & ~known)) set_err(GL_INVALID_VALUE);
}

// Only between fragment shaders at the same place
void glMemoryBarrierByRegion(GLbitfield barriers) {
    if (gl_compile([=] { glMemoryBarrierByRegion(barriers); })) return;
    if (begin_reject()) return;
    if (!es31_ok()) return set_err(GL_INVALID_OPERATION);
    const GLbitfield known = GL_ATOMIC_COUNTER_BARRIER_BIT | GL_FRAMEBUFFER_BARRIER_BIT | GL_SHADER_IMAGE_ACCESS_BARRIER_BIT | GL_SHADER_STORAGE_BARRIER_BIT |
                             GL_TEXTURE_FETCH_BARRIER_BIT | GL_UNIFORM_BARRIER_BIT;
    if (barriers != GL_ALL_BARRIER_BITS && (barriers & ~known)) set_err(GL_INVALID_VALUE);
}

void glDispatchCompute(GLuint x, GLuint y, GLuint z) {
    if (gl_compile([=] { glDispatchCompute(x, y, z); })) return;
    if (begin_reject()) return;
    if (!compute_ok()) return set_err(GL_INVALID_OPERATION);
    const uint32_t n[3] = {x, y, z};
    for (uint32_t i = 0; i < 3; ++i)
        if (n[i] > opt().max_group_count[i]) return set_err(GL_INVALID_VALUE);
    glsl_dispatch(n, 0u);
}

void glDispatchComputeIndirect(GLintptr indirect) {
    if (begin_reject()) return;
    if (ctx().rec_list_id) return set_err(GL_INVALID_OPERATION); // the buffer may change before the list is called
    if (!compute_ok()) return set_err(GL_INVALID_OPERATION);
    if (indirect < 0 || (indirect & 3)) return set_err(GL_INVALID_VALUE);
    const GlBuffer* b = find_buf(ctx(), ctx().storage.dispatch_bound);
    if (!b || !b->ptr || b->size < 12u || static_cast<size_t>(indirect) > b->size - 12u || (b->mapped && b->locked())) return set_err(GL_INVALID_OPERATION);
    glsl_dispatch(nullptr, static_cast<size_t>(indirect));
}

} // extern "C"
