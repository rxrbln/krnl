// GLSL linker: linked programs as binaries (GL_ARB_get_program_binary)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"

namespace gpu::shader::glsl {

using namespace detail;

namespace {

constexpr uint32_t kMagic = 0x474c5042; // "GLPB", native byte order: binaries do not move between machines
constexpr uint32_t kFormat = 6;         // bumped when Program gets a field or one changes its meaning but not its size

uint32_t hash(const uint8_t* p, size_t n, uint32_t h) {
    for (size_t i = 0; i < n; ++i) h = (h ^ p[i]) * 0x01000193u;
    return h;
}

struct Header {
    uint32_t magic, version, bytes, sum;
};

struct Save {
    Vec<uint8_t>& out;
    bool ok = true;

    void raw(const void* p, size_t n) { ok = ok && out.append(static_cast<const uint8_t*>(p), n); }
    template <class T> void pod(const T& v) { raw(&v, sizeof(v)); }
    template <class T> void vec(const Vec<T>& v) {
        pod(static_cast<uint32_t>(v.size()));
        raw(v.data(), v.size() * sizeof(T));
    }
    void module(const Module& m) {
        Vec<uint8_t> wire;
        ok = ok && serialize(m, wire);
        vec(wire);
    }
};

struct Load {
    const uint8_t* p;
    size_t left;
    bool ok = true;

    void raw(void* d, size_t n) {
        if (!(ok = ok && n <= left)) return;
        __builtin_memcpy(d, p, n);
        p += n, left -= n;
    }
    template <class T> void pod(T& v) { raw(&v, sizeof(v)); }
    template <class T> void vec(Vec<T>& v) {
        uint32_t n = 0;
        pod(n);
        ok = ok && n <= left / sizeof(T) && v.resize(n);
        if (ok && n) raw(v.data(), n * sizeof(T));
    }
    void module(Module& m) {
        Vec<uint8_t> wire;
        vec(wire);
        ok = ok && deserialize(wire.data(), wire.size(), m);
    }
};

// Every field of a linked program but its log, in one order for both directions
template <class A, class P> void fields(A& a, P& p) {
    a.pod(p.compute), a.pod(p.has_gs), a.pod(p.has_tc), a.pod(p.has_te), a.pod(p.separable), a.pod(p.capture_separate), a.pod(p.color_qualified);
    a.module(p.vs), a.module(p.fs);
    if (a.ok && p.has_gs) a.module(p.gs);
    if (a.ok && p.has_tc) a.module(p.tc);
    if (a.ok && p.has_te) a.module(p.te);
    a.vec(p.strings), a.vec(p.uniforms), a.pod(p.active_uniforms), a.vec(p.locations), a.vec(p.blocks), a.vec(p.samplers);
    a.vec(p.storage), a.vec(p.counters), a.vec(p.buffer_vars), a.vec(p.images);
    a.vec(p.attribs), a.vec(p.frag_outputs), a.vec(p.captured), a.vec(p.capture_decls), a.pod(p.capture_stride);
    for (auto& d : p.defaults) a.vec(d);
    a.pod(p.uniform_vec4s), a.pod(p.spare), a.pod(p.sampler_lod), a.pod(p.sbuf_size), a.pod(p.image_size), a.pod(p.tex_samples);
    a.pod(p.varying_vec4s), a.pod(p.color_outputs), a.pod(p.int_outputs), a.pod(p.clip_distances), a.pod(p.cull_distances), a.pod(p.flags);
    a.vec(p.io_in), a.vec(p.io_out), a.vec(p.inputs), a.vec(p.outputs);
    a.vec(p.subroutines), a.vec(p.sub_uniforms), a.vec(p.sub_compat);
}

uint32_t version(uint32_t key) {
    const uint32_t v[] = {kFormat, kWireVersion, key, sizeof(Uniform), sizeof(UniformLoc), sizeof(UniformBlock), sizeof(SamplerUnit), sizeof(Attribute),
                          sizeof(FragOutput), sizeof(Captured), sizeof(CaptureDecl), sizeof(IoVar), sizeof(Resource), sizeof(StorageBlock), sizeof(ImageUnit), sizeof(Subroutine), sizeof(SubUniform), kLinkStages, kMaxCaptureBuffers};
    return hash(reinterpret_cast<const uint8_t*>(v), sizeof(v), 0x811c9dc5u);
}

} // namespace

bool save(const Program& p, uint32_t key, Vec<uint8_t>& out) {
    out.clear();
    Header h{kMagic, version(key), 0, 0};
    Save a{out};
    a.pod(h);
    fields(a, p);
    if (!a.ok) return false;
    h.bytes = static_cast<uint32_t>(out.size()), h.sum = hash(out.data() + sizeof(h), out.size() - sizeof(h), 0x811c9dc5u);
    __builtin_memcpy(out.data(), &h, sizeof(h));
    return true;
}

static bool load_all(const uint8_t* data, size_t n, uint32_t key, Program& p) {
    Load a{data, n};
    Header h{};
    a.pod(h);
    if (!a.ok || h.magic != kMagic || h.version != version(key) || h.bytes < sizeof(h) || h.bytes > n) return false;
    a.left = h.bytes - sizeof(h); // the caller may pass a larger buffer
    if (hash(a.p, a.left, 0x811c9dc5u) != h.sum) return false;
    fields(a, p);
    if (a.ok) log_str(p.log, "");
    return a.ok && !a.left;
}

bool load(const uint8_t* data, size_t n, uint32_t key, Program& p) {
    return fill(p, [&](Program& made) { return load_all(data, n, key, made); });
}

} // namespace gpu::shader::glsl
