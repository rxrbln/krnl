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

const Module& stage_of(const Program& p, uint32_t s) { return !s ? p.vs : s == 1 ? p.fs : p.gs; }

// First generic index above all that io uses
uint32_t free_slot(const Vec<Io>& io) {
    uint32_t n = 0;
    for (const Io& i : io)
        if (i.sem == Sem::kGeneric && i.index >= n) n = i.index + 1u;
    return n;
}

// The output slots every input variable reads: a variable at the same location and component, else one of the same name
void connect(const Program& a, const Program& b, const Module& out, Module& in) {
    const uint32_t none = free_slot(out.outputs);
    Vec<uint8_t> to;
    uint32_t spare = none;
    for (const Io& i : in.inputs) {
        uint32_t at = kNone;
        if (i.sem == Sem::kGeneric)
            for (const IoVar& v : b.io_in) {
                if (i.index < v.slot || i.index >= v.slot + v.slots) continue;
                for (const IoVar& o : a.io_out) {
                    const bool loc = v.location != kNoSlot && o.location != kNoSlot;
                    const bool same = loc ? v.location == o.location && v.component == o.component : str_eq(a.str(o.name), b.str(v.name));
                    if (same && i.index - v.slot < o.slots) at = o.slot + i.index - v.slot;
                }
            }
        to.push(static_cast<uint8_t>(i.sem != Sem::kGeneric ? i.index : at != kNone ? at : spare++));
    }
    if (to.size() != in.inputs.size()) return;
    for (uint32_t k = 0; k < to.size(); ++k) in.inputs[k].index = to[k];
}

bool provides(const Module& m, const Io& i) {
    for (const Io& o : m.outputs)
        if (o.sem == i.sem && o.index == i.index) return true;
    return false;
}

// Fragment shader inputs no stage writes are undefined: zero instead
void undefined_inputs(const Module& out, Module& in) {
    Vec<uint32_t> to;
    uint32_t n = 0;
    for (const Io& i : in.inputs) to.push(i.sem == Sem::kGeneric && !provides(out, i) ? kNone : n++);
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

// A vertex shader in front of a geometry shader writes all that one reads and leaves clipping and culling to it
void feed_geometry(Module& vs, const Module& gs) {
    uint32_t spare = free_slot(vs.outputs);
    for (const Io& i : gs.inputs)
        if (i.sem == Sem::kGeneric && i.index >= spare) spare = i.index + 1u;
    for (Io& o : vs.outputs)
        if (o.sem == Sem::kClipDist || o.sem == Sem::kCullDist) o.sem = Sem::kGeneric, o.index = static_cast<uint8_t>(spare++);
    for (const Io& i : gs.inputs) {
        if (i.sem == Sem::kPrimitiveId || provides(vs, i)) continue;
        Dst d;
        d.file = File::kOutput, d.index = vs.output(i.sem, i.index, i.mask), d.mask = i.mask;
        Src s;
        s.file = File::kImm, s.index = vs.imm_f(0.0f, 0.0f, 0.0f, 0.0f);
        vs.emit(Op::kMov, d, s);
    }
}

} // namespace

bool join(const Program* const (&src)[kLinkStages], Program& out) {
    Module* mods[kLinkStages] = {&out.vs, &out.fs, &out.gs};
    const Program *v = src[0], *f = src[1], *g = src[2], *last = g ? g : v;
    bool ok = true;
    for (uint32_t s = 0; s < kLinkStages; ++s) {
        if (!src[s]) continue;
        ok = ok && copy_module(stage_of(*src[s], s), *mods[s]) && copy(out.defaults[s], src[s]->defaults[s]);
        out.uniform_vec4s[s] = src[s]->uniform_vec4s[s], out.spare[s] = src[s]->spare[s], out.sampler_lod[s] = src[s]->sampler_lod[s];
    }
    if (!ok) return false;
    if (g && g != v) {
        connect(*v, *g, out.vs, out.gs);
        feed_geometry(out.vs, out.gs);
    }
    if (last != f) {
        Module& m = g ? out.gs : out.vs;
        connect(*last, *f, m, out.fs);
        undefined_inputs(m, out.fs);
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
                       blk = static_cast<uint32_t>(out.blocks.size()), smp = static_cast<uint32_t>(out.samplers.size());
        out.strings.append(p->strings.data(), p->strings.size());
        for (Uniform u : p->uniforms) {
            u.name += str, u.stages &= stages, u.location = kNoSlot;
            if (u.sampler != kNoSlot) u.sampler += smp;
            if (u.block != kNoSlot) u.block += blk;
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
        for (SamplerUnit u : p->samplers) {
            u.uniform += uni, u.stages &= stages;
            out.samplers.push(u);
        }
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
    out.has_gs = g != nullptr, out.separable = true, out.varying_vec4s = last->varying_vec4s;
    out.color_outputs = f->color_outputs, out.int_outputs = f->int_outputs, out.clip_distances = last->clip_distances;
    out.cull_distances = last->cull_distances;
    for (uint32_t k = 0; k < 2; ++k) out.color_qualified[k] = f->color_qualified[k];
    for (uint32_t k = 0; k < kMaxCaptureBuffers; ++k) out.capture_stride[k] = last->capture_stride[k];
    out.capture_separate = last->capture_separate;
    ok = copy(out.capture_decls, last->capture_decls) && !out.strings.failed() && !out.uniforms.failed() && !out.blocks.failed() &&
         !out.samplers.failed() && !out.attribs.failed() && !out.frag_outputs.failed() && !out.captured.failed();
    for (const Module* m : mods) ok = ok && !m->failed();
    return out.ok = ok;
}

} // namespace gpu::shader::glsl
