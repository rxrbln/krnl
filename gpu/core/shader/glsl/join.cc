// GLSL linker: stages of separable programs joined for drawing (GL_ARB_separate_shader_objects)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"

namespace gpu::shader::glsl {

using namespace detail;

namespace {

template <typename T> bool copy(Vec<T>& d, const Vec<T>& s) {
    d.reset();
    return d.append(s.data(), s.size());
}

bool copy_module(const Module& s, Module& d) { return d.copy_header(s) && copy(d.code, s.code); }

// First index above all that io uses with sem, kGeneric or kPatch
uint32_t free_slot(const Vec<Io>& io, Sem sem) {
    uint32_t n = 0;
    for (const Io& i : io)
        if (i.sem == sem && i.index >= n) n = i.index + 1u;
    return n;
}

// The output slots every input variable reads: a variable at the same location and component, else one of the same name
void connect(const Program& a, const Program& b, const Module& out, Module& in) {
    Vec<uint8_t> to;
    uint32_t spares[2] = {free_slot(out.outputs, Sem::kGeneric), free_slot(out.outputs, Sem::kPatch)};
    for (const Io& i : in.inputs) {
        uint32_t at = kNone;
        const bool patch = i.sem == Sem::kPatch, user = patch || i.sem == Sem::kGeneric;
        if (user)
            for (const IoVar& v : b.io_in) {
                if (v.patch != patch || i.index < v.slot || i.index >= v.slot + v.slots) continue;
                for (const IoVar& o : a.io_out) {
                    if (o.patch != patch) continue;
                    const bool loc = v.location != kNoSlot && o.location != kNoSlot;
                    const bool same = loc ? v.location == o.location && v.component == o.component : str_eq(a.str(o.name), b.str(v.name));
                    if (same && i.index - v.slot < o.slots) at = o.slot + i.index - v.slot;
                }
            }
        to.push(static_cast<uint8_t>(!user ? i.index : at != kNone ? at : spares[patch]++));
    }
    if (to.size() != in.inputs.size()) return;
    for (uint32_t k = 0; k < to.size(); ++k) in.inputs[k].index = to[k];
}

bool provides(const Module& m, const Io& i) {
    for (const Io& o : m.outputs)
        if (o.sem == i.sem && o.index == i.index) return true;
    return false;
}

// Inputs with sem no stage writes are undefined: zero instead
void undefined_inputs(const Module& out, Module& in, Sem sem) {
    Vec<uint32_t> to;
    uint32_t n = 0;
    for (const Io& i : in.inputs) to.push(i.sem == sem && !provides(out, i) ? kNone : n++);
    if (to.size() != in.inputs.size() || n == to.size()) return;
    const uint32_t zero = in.imm_f(0.0f, 0.0f, 0.0f, 0.0f);
    for (Inst& i : in.code)
        for (Src& s : i.src) {
            if (s.file != File::kInput) continue;
            if (const uint32_t k = to[s.index]; k != kNone) s.index = k;
            else s.file = File::kImm, s.index = zero;
        }
    for (uint32_t k = 0; k < to.size(); ++k)
        if (to[k] != kNone) in.inputs[to[k]] = in.inputs[k];
    while (in.inputs.size() > n) in.inputs.pop();
}

// A stage in front of a tessellation or geometry shader writes all that one reads and leaves clipping and culling to it
void feed(Module& vs, const Module& gs) {
    uint32_t spare = free_slot(vs.outputs, Sem::kGeneric);
    for (const Io& i : gs.inputs)
        if (i.sem == Sem::kGeneric && i.index >= spare) spare = i.index + 1u;
    for (Io& o : vs.outputs)
        if (o.sem == Sem::kClipDist || o.sem == Sem::kCullDist) o.sem = Sem::kGeneric, o.index = static_cast<uint8_t>(spare++);
    for (const Io& i : gs.inputs) {
        if ((prim_input(i.sem) && (i.sem != Sem::kPatch || vs.stage != Stage::kTessCtrl)) || provides(vs, i)) continue;
        Dst d;
        d.file = File::kOutput, d.index = vs.output(i.sem, i.index, i.mask), d.mask = i.mask;
        Src s;
        s.file = File::kImm, s.index = vs.imm_f(0.0f, 0.0f, 0.0f, 0.0f);
        vs.emit(Op::kMov, d, s);
    }
}

} // namespace

static bool join_all(const Program* const (&src)[kLinkStages], Program& out) {
    out.has_gs = src[kLinkGeometry], out.has_tc = src[kLinkControl], out.has_te = src[kLinkEval], out.separable = true;
    const Program *v = src[kLinkVertex], *f = src[kLinkFragment], *last = src[out.last()];
    bool ok = true;
    for (uint32_t s = 0; s < kLinkStages; ++s) {
        if (!src[s]) continue;
        ok = ok && copy_module(src[s]->stage(s), out.stage(s)) && copy(out.defaults[s], src[s]->defaults[s]);
        out.uniform_vec4s[s] = src[s]->uniform_vec4s[s], out.spare[s] = src[s]->spare[s], out.sampler_lod[s] = src[s]->sampler_lod[s];
        out.sbuf_size[s] = src[s]->sbuf_size[s], out.image_size[s] = src[s]->image_size[s], out.tex_samples[s] = src[s]->tex_samples[s];
    }
    if (!ok) return false;
    uint32_t a = kLinkVertex;
    for (uint32_t b : kPipeOrder) {
        if (b == kLinkVertex || !src[b]) continue;
        if (src[a] != src[b]) {
            Module &from = out.stage(a), &to = out.stage(b);
            connect(*src[a], *src[b], from, to);
            if (from.stage != Stage::kTessCtrl) undefined_inputs(from, to, Sem::kPatch);
            if (b == kLinkFragment) undefined_inputs(from, to, Sem::kGeneric);
            else feed(from, to);
        }
        a = b;
    }
    for (uint32_t s = 0; s < kLinkStages; ++s) {
        const Program* p = src[s];
        bool seen = !p;
        for (uint32_t k = 0; k < s; ++k) seen |= src[k] == p;
        if (seen) continue;
        uint8_t stages = 0;
        for (uint32_t k = 0; k < kLinkStages; ++k)
            if (src[k] == p) stages |= static_cast<uint8_t>(1u << k);
        const uint32_t str = static_cast<uint32_t>(out.strings.size()), uni = static_cast<uint32_t>(out.uniforms.size()),
                       blk = static_cast<uint32_t>(out.blocks.size()), smp = static_cast<uint32_t>(out.samplers.size()),
                       sto = static_cast<uint32_t>(out.storage.size()), ctr = static_cast<uint32_t>(out.counters.size()),
                       img = static_cast<uint32_t>(out.images.size()), fit = static_cast<uint32_t>(out.sub_compat.size());
        out.strings.append(p->strings.data(), p->strings.size());
        for (Uniform u : p->uniforms) {
            u.name += str, u.stages &= stages, u.location = kNoSlot;
            if (u.sampler != kNoSlot) u.sampler += smp;
            if (u.block != kNoSlot) u.block += blk;
            if (u.counter != kNoSlot) u.counter += ctr;
            if (u.image != kNoSlot) u.image += img;
            for (uint32_t k = 0; k < kLinkStages; ++k)
                if (!(stages >> k & 1u)) u.offset[k] = kNoSlot;
            out.uniforms.push(u);
        }
        for (UniformBlock b : p->blocks) {
            b.name += str, b.stages &= stages;
            for (uint32_t k = 0; k < kLinkStages; ++k)
                if (!(stages >> k & 1u)) b.cbuf[k] = 0;
            out.blocks.push(b);
        }
        // Stages outside of the program keep their slots, they do not refer to them
        for (Uniform u : p->buffer_vars) u.name += str, u.block += sto, u.stages &= stages, out.buffer_vars.push(u);
        for (StorageBlock b : p->storage) b.name += str, b.stages &= stages, b.writes &= stages, out.storage.push(b);
        for (StorageBlock b : p->counters) b.stages &= stages, b.writes &= stages, out.counters.push(b);
        for (ImageUnit u : p->images) u.uniform += uni, u.stages &= stages, u.writes &= stages, out.images.push(u);
        for (SamplerUnit u : p->samplers) {
            u.uniform += uni, u.stages &= stages;
            out.samplers.push(u);
        }
        out.sub_compat.append(p->sub_compat.data(), p->sub_compat.size());
        for (Subroutine x : p->subroutines)
            if (stages >> x.stage & 1u) x.name += str, out.subroutines.push(x);
        for (SubUniform x : p->sub_uniforms)
            if (stages >> x.stage & 1u) x.name += str, x.uniform += uni, x.compat += fit, out.sub_uniforms.push(x);
        if (p == v)
            for (Attribute a : p->attribs) a.name += str, out.attribs.push(a);
        if (p == f)
            for (FragOutput o : p->frag_outputs) o.name += str, out.frag_outputs.push(o);
        if (p == last)
            for (Captured c : p->captured) c.name += str, out.captured.push(c);
    }
    constexpr uint32_t kLast = kPrgPointSize | kPrgClipVertex | kPrgClipDistance, kFirst = kPrgVertexId;
    out.flags = (v->flags & kFirst) | (last->flags & kLast) | (f->flags & ~(kFirst | kLast));
    out.active_uniforms = static_cast<uint32_t>(out.uniforms.size());
    out.varying_vec4s = last->varying_vec4s;
    out.color_outputs = f->color_outputs, out.int_outputs = f->int_outputs, out.clip_distances = last->clip_distances;
    out.cull_distances = last->cull_distances;
    for (uint32_t k = 0; k < 2; ++k) out.color_qualified[k] = f->color_qualified[k];
    for (uint32_t k = 0; k < kMaxCaptureBuffers; ++k) out.capture_stride[k] = last->capture_stride[k];
    out.capture_separate = last->capture_separate;
    ok = copy(out.capture_decls, last->capture_decls) && !out.strings.failed() && !out.uniforms.failed() && !out.blocks.failed() &&
         !out.samplers.failed() && !out.storage.failed() && !out.counters.failed() && !out.buffer_vars.failed() && !out.images.failed() && !out.subroutines.failed() && !out.sub_uniforms.failed() && !out.sub_compat.failed() && !out.attribs.failed() && !out.frag_outputs.failed() && !out.captured.failed();
    for (uint32_t s = 0; s < kLinkStages; ++s) ok = ok && !out.stage(s).failed();
    return ok;
}

bool join(const Program* const (&src)[kLinkStages], Program& out) {
    return fill(out, [&](Program& made) { return join_all(src, made); });
}

} // namespace gpu::shader::glsl
