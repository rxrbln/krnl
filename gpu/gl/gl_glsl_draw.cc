// OpenGL programmable pipeline: gl_glsl_draw
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_glsl_int.h"

namespace glint {

// --- ARB programs ---------------------------------------------------------------------------------

// Stage module of an ARB program with its parameters moved to constant slot base
// Units a fragment program samples with a shadow target while their texture has no depth: undefined by
// ARB_fragment_program_shadow, applications expect the plain lookup
uint32_t arb_plain_units(const ArbProg& fp) {
    using T = gpu::shader::TexTarget;
    uint32_t r = 0;
    for (const gpu::shader::Sampler& sm : fp.prg.m.samplers) {
        if (sm.target != T::kShadow1D && sm.target != T::kShadow2D && sm.target != T::kShadowRect) continue;
        const GlTexture* t = sampler_tex(ctx(), sm.unit, sampler_tgt(sm.target));
        if (t && t->allocated && !depth_base(t->base_fmt)) r |= 1u << sm.unit;
    }
    return r;
}

void plain_targets(gpu::shader::Module& m, uint32_t units) {
    using T = gpu::shader::TexTarget;
    auto plain = [](T t) { return t == T::kShadow1D ? T::k1D : t == T::kShadow2D ? T::k2D : t == T::kShadowRect ? T::kRect : t; };
    for (gpu::shader::Sampler& sm : m.samplers)
        if (units >> sm.unit & 1u) sm.target = plain(sm.target);
    for (gpu::shader::Inst& in : m.code)
        if (gpu::shader::op_info(in.op).cls == gpu::shader::OpClass::kTex && (units >> in.unit & 1u)) in.target = plain(in.target);
}

bool arb_module(const ArbProg& ap, uint32_t base, gpu::shader::Module& m) {
    namespace S = gpu::shader;
    if (!copy_module(ap.prg.m, m)) return false;
    for (S::Inst& in : m.code)
        for (S::Src& sr : in.src)
            if (sr.file == S::File::kConst) sr.index += base;
    for (S::ConstBuf& c : m.cbufs)
        if (c.binding == 0) c.vec4s += base;
    return true;
}

// Fixed-function key of the stage an ARB program does not replace; a fixed-function vertex stage feeding a
// fragment program outputs what the program reads, the fragment part is unused
bool arb_ff_key(FfKey& k, const ArbProg* vp, const ArbProg* fp) {
    namespace S = gpu::shader;
    if (!ff_state_key(k)) return false;
    if (vp || !fp) return true;
    uint32_t io = 0;
    for (const S::Io& in : fp->prg.m.inputs) {
        if (in.sem == S::Sem::kTexCoord && in.index < 8) io |= 1u << in.index;
        else if (in.sem == S::Sem::kColor && in.index == 1) io |= kFfIoSecondary;
        else if (in.sem == S::Sem::kFog) io |= kFfIoFog;
    }
    const GlContext& g = ctx();
    k.unit.clear();
    for (uint32_t u = 0; u < kMaxTexCoords; ++u) k.gen[u] = io >> u & 1u ? ff_gen_codes(g.tex_units[u]) : 0u;
    k.state &= ~(uint64_t{7} << 8 | uint64_t{3} << 11); // alpha test and fog belong to the fragment program
    if (io & kFfIoFog) k.state |= uint64_t{1} << 11;
    if ((io & kFfIoSecondary) && !(k.state & kFfLighting)) k.state |= kFfColorSum;
    k.io = io;
    return true;
}

// GL_COLOR_MATERIAL members (bit = arb material member: ambient, diffuse, specular, emission) and faces
// (bits 4-5) a vertex program's state bindings follow per vertex; 0 when nothing it reads is tracked
uint32_t arb_cm_key(const ArbProg* vp) {
    namespace A = gpu::shader::arb;
    const GlContext& g = ctx();
    if (!vp || !g.color_mat_en || (vp->prg.attr_generic >> 3 & 1u)) return 0u;
    const GLenum m = g.color_mat_mode;
    const uint32_t members = m == GL_AMBIENT ? 1u : m == GL_DIFFUSE ? 2u : m == GL_AMBIENT_AND_DIFFUSE ? 3u
                           : m == GL_SPECULAR ? 4u : 8u;
    const uint32_t faces = g.color_mat_face == GL_FRONT ? 1u : g.color_mat_face == GL_BACK ? 2u : 3u;
    for (const A::Param& q : vp->prg.params) {
        if (q.kind != A::ParamKind::kState || !(faces >> q.state.a & 1u)) continue;
        const A::StateKind k = q.state.kind;
        if ((k == A::StateKind::kMaterial || k == A::StateKind::kLightProd) && q.state.b < 4 && (members >> q.state.b & 1u))
            return members | faces << 4;
        if (k == A::StateKind::kLightModelScene && (members & 0xbu)) return members | faces << 4;
    }
    return 0u;
}

// Tracked material state read per vertex from the colour (GL 2.1 section 2.14.3): computed into temps at
// the start of the vertex program; untracked inputs of products come from extra state slots
bool arb_lower_color_material(ProgObj& p, const ArbProg& vp, uint32_t cm, uint32_t& slots) {
    namespace S = gpu::shader;
    namespace A = gpu::shader::arb;
    S::Module& m = p.prg.vs;
    const uint32_t members = cm & 0xfu, faces = cm >> 4 & 3u, base = p.arb_base[0];
    const uint32_t col = m.input(S::Sem::kGeneric, 3);
    const size_t head = m.code.size();
    p.arb_extra_base = slots;
    auto extra = [&](A::StateKind kind, uint8_t a, uint8_t b, uint16_t index) {
        A::State st;
        st.kind = kind, st.a = a, st.b = b, st.index = index;
        for (uint32_t k = 0; k < p.arb_extra.size(); ++k)
            if (p.arb_extra[k] == st) return S::csrc(0, p.arb_extra_base + k);
        p.arb_extra.push(st);
        return S::csrc(0, slots++);
    };
    auto tracked = [&](uint32_t member) { return (members >> member & 1u) != 0u; };
    Vec<uint32_t> temp_of;
    if (!temp_of.resize(vp.prg.params.size())) return false;
    for (uint32_t i = 0; i < vp.prg.params.size(); ++i) {
        temp_of[i] = ~0u;
        const A::Param& q = vp.prg.params[i];
        if (q.kind != A::ParamKind::kState || !(faces >> q.state.a & 1u)) continue;
        const A::State& st = q.state;
        const S::Src c = S::isrc(col);
        if (st.kind == A::StateKind::kMaterial && st.b < 4 && tracked(st.b)) {
            temp_of[i] = m.temp();
            m.emit(S::Op::kMov, S::rdst(temp_of[i]), c);
        } else if (st.kind == A::StateKind::kLightProd && st.b < 3 && tracked(st.b)) {
            temp_of[i] = m.temp();
            m.emit(S::Op::kMul, S::rdst(temp_of[i], 7), c, extra(A::StateKind::kLight, 0, st.b, st.index));
            m.emit(S::Op::kMov, S::rdst(temp_of[i], 8), c);
        } else if (st.kind == A::StateKind::kLightModelScene && (members & 0xbu)) {
            const S::Src amb = tracked(0) ? c : extra(A::StateKind::kMaterial, st.a, 0, 0);
            const S::Src emis = tracked(3) ? c : extra(A::StateKind::kMaterial, st.a, 3, 0);
            const S::Src diff = tracked(1) ? c : extra(A::StateKind::kMaterial, st.a, 1, 0);
            temp_of[i] = m.temp();
            m.emit(S::Op::kMad, S::rdst(temp_of[i], 7), amb, extra(A::StateKind::kLightModelAmbient, 0, 0, 0), emis);
            m.emit(S::Op::kMov, S::rdst(temp_of[i], 8), diff);
        }
    }
    // The computation runs first; static reads of the replaced parameters take the temps
    Vec<S::Inst> code;
    for (size_t k = head; k < m.code.size(); ++k) code.push(m.code[k]);
    for (size_t k = 0; k < head; ++k) {
        S::Inst in = m.code[k];
        for (S::Src& sr : in.src) {
            if (sr.file != S::File::kConst || sr.rel != S::kNoRel || sr.index < base) continue;
            const uint32_t i = sr.index - base;
            if (i < temp_of.size() && temp_of[i] != ~0u) sr.file = S::File::kTemp, sr.index = temp_of[i];
        }
        code.push(in);
    }
    if (code.failed() || p.arb_extra.failed()) return false;
    m.code = static_cast<Vec<S::Inst>&&>(code);
    for (S::ConstBuf& cb : m.cbufs)
        if (cb.binding == 0) cb.vec4s = slots;
    return !m.failed();
}

bool arb_build_program(const ArbProg* vp, const ArbProg* fp, const FfKey& key, uint32_t cm, uint32_t plain, ProgObj& p, uint32_t& alpha_off) {
    namespace S = gpu::shader;
    alpha_off = sl::kNoSlot;
    if ((!vp || !fp) && !ff_link(key, 0, 0, p, alpha_off, fp != nullptr)) return false;
    if (fp) alpha_off = sl::kNoSlot;
    sl::Program& prg = p.prg;
    uint32_t slots[2];
    for (uint32_t s = 0; s < 2; ++s) slots[s] = static_cast<uint32_t>(prg.defaults[s].size() / 4u);
    bool ok = true;
    if (vp) {
        p.arb[0] = vp, p.arb_base[0] = slots[0];
        S::Module m;
        ok = arb_module(*vp, slots[0], m);
        prg.vs = static_cast<S::Module&&>(m);
        prg.vs_full = S::Module{};
        slots[0] += static_cast<uint32_t>(vp->prg.params.size());
        ok = ok && (!cm || arb_lower_color_material(p, *vp, cm, slots[0]));
        // Conventional bindings read the built-in attribute state, vertex.attrib[n] the generic one
        prg.attribs.clear();
        if (prg.strings.empty()) prg.strings.push('\0');
        for (const S::Io& in : prg.vs.inputs) {
            sl::Attribute a;
            a.type = sl::GlType::kVec4, a.location = in.index;
            a.builtin = (vp->prg.attr_conv >> in.index & 1u) != 0u || (cm && in.index == 3);
            prg.attribs.push(a);
        }
    }
    if (fp) {
        p.arb[1] = fp, p.arb_base[1] = slots[1], p.user_fs = true;
        S::Module m;
        ok = ok && arb_module(*fp, slots[1], m);
        plain_targets(m, plain);
        slots[1] += static_cast<uint32_t>(fp->prg.params.size());
        // IR sampler units become program sampler indices mapped to the GL texture units
        prg.samplers.clear();
        p.units.clear();
        uint8_t index_of[256] = {};
        for (S::Sampler& sm : m.samplers) {
            const uint8_t idx = static_cast<uint8_t>(prg.samplers.size());
            sl::SamplerUnit su;
            su.target = sm.target, su.stages = 2, su.unit[1] = idx;
            prg.samplers.push(su);
            p.units.push(sm.unit);
            index_of[sm.unit] = idx;
            sm.unit = idx;
        }
        for (S::Inst& in : m.code)
            if (S::op_info(in.op).cls == S::OpClass::kTex) in.unit = index_of[in.unit];
        prg.fs = static_cast<S::Module&&>(m);
    }
    for (uint32_t s = 0; s < 2; ++s) {
        ok = ok && prg.defaults[s].resize(size_t{slots[s]} * 4u) && p.cb[s].resize(size_t{slots[s]} * 4u);
        prg.uniform_vec4s[s] = slots[s];
    }
    return ok;
}

// The GLSL program's executables with the ARB program in place of its missing stage; the GLSL stage keeps
// its constant buffer, the ARB parameters fill the other stage's
bool mix_build_program(const ProgObj& g, const ArbProg& ap, uint32_t stage, uint32_t plain, ProgObj& p) {
    namespace SH = gpu::shader;
    sl::Program& prg = p.prg;
    const sl::Program& gp = g.prg;
    const uint32_t gs = stage ^ 1u, base = gp.uniform_vec4s[stage];
    bool ok = copy_module(stage ? gp.vs : gp.fs, stage ? prg.vs : prg.fs) && vec_copy(prg.strings, gp.strings) &&
              vec_copy(prg.uniforms, gp.uniforms) && vec_copy(prg.samplers, gp.samplers) &&
              vec_copy(p.units, g.units) && vec_copy(p.builtins, g.builtins) && vec_copy(p.cb[gs], g.cb[gs]) &&
              vec_copy(prg.defaults[gs], gp.defaults[gs]) && vec_copy(p.cb[stage], g.cb[stage]);
    prg.uniform_vec4s[gs] = gp.uniform_vec4s[gs];
    p.arb[stage] = &ap, p.arb_base[stage] = base, p.mix_src = p.blk_src = &g, p.user_fs = true;
    SH::Module m;
    ok = ok && arb_module(ap, base, m);
    plain_targets(m, plain);
    if (stage == 0) {
        if (prg.strings.empty()) ok = ok && prg.strings.push('\0');
        for (const SH::Io& in : m.inputs) {
            sl::Attribute a;
            a.type = sl::GlType::kVec4, a.location = in.index;
            a.builtin = (ap.prg.attr_conv >> in.index & 1u) != 0u;
            ok = ok && prg.attribs.push(a);
        }
        prg.vs = static_cast<SH::Module&&>(m);
        prg.int_outputs = gp.int_outputs, prg.sampler_lod[1] = gp.sampler_lod[1];
        prg.sbuf_size[1] = gp.sbuf_size[1], prg.image_size[1] = gp.image_size[1], prg.tex_samples[1] = gp.tex_samples[1];
    } else {
        prg.flags = gp.flags & sl::kPrgVertexId, prg.sampler_lod[0] = gp.sampler_lod[0];
        prg.sbuf_size[0] = gp.sbuf_size[0], prg.image_size[0] = gp.image_size[0], prg.tex_samples[0] = gp.tex_samples[0];
        ok = ok && vec_copy(prg.attribs, gp.attribs) && vec_copy(prg.attrib_halves, gp.attrib_halves);
        // Fragment program samplers after the vertex shader's, mapped to their GL texture units
        uint8_t index_of[256] = {};
        for (SH::Sampler& sm : m.samplers) {
            const uint8_t idx = static_cast<uint8_t>(prg.samplers.size());
            sl::SamplerUnit su;
            su.target = sm.target, su.stages = 2, su.unit[1] = idx;
            ok = ok && idx < kMaxUnits && prg.samplers.push(su) && p.units.push(sm.unit);
            index_of[sm.unit] = idx;
            sm.unit = idx;
        }
        for (SH::Inst& in : m.code)
            if (SH::op_info(in.op).cls == SH::OpClass::kTex) in.unit = index_of[in.unit];
        prg.fs = static_cast<SH::Module&&>(m);
    }
    const uint32_t slots = base + static_cast<uint32_t>(ap.prg.params.size());
    ok = ok && prg.defaults[stage].resize(size_t{slots} * 4u) && p.cb[stage].resize(size_t{slots} * 4u);
    prg.uniform_vec4s[stage] = slots;
    return ok;
}

// Program for the GLSL program in use: itself, or combined with the ARB program of a stage it lacks
ProgObj* mix_resolve_program(ProgObj& glsl) {
    GlslState* st = S();
    if (glsl.gs_id || glsl.te_id) return st->ff_cur = st->ff_cur && st->ff_cur->mix_src ? nullptr : st->ff_cur, &glsl;
    uint32_t stage = 2;
    const ArbProg* ap = nullptr;
    for (uint32_t s = 0; s < 2 && !ap; ++s)
        if (const ArbProg* a = arb_stage(s); a && a->prg.ok) ap = a, stage = s;
    if (!ap) {
        if (st->ff_cur && st->ff_cur->mix_src) st->ff_cur = nullptr;
        return &glsl;
    }
    ProgObj* p = nullptr;
    const uint32_t plain = stage ? arb_plain_units(*ap) : 0u;
    for (const MixEntry& e : st->mix_cache)
        if (e.glsl == &glsl && e.arb == ap && e.stage == stage && e.serial == ap->serial && e.plain == plain) p = e.prog;
    if (!p) {
        if (!(p = make_program([&](ProgObj& made) { return mix_build_program(glsl, *ap, stage, plain, made); }))) return nullptr;
        if (!st->mix_cache.push(MixEntry{&glsl, ap, stage, ap->serial, plain, p})) {
            release_link(*p);
            gpu::destroy(p);
            return set_err(GL_OUT_OF_MEMORY), nullptr;
        }
    }
    // Uniform values and sampler units of the GLSL program
    for (uint32_t s = 0; s < 2; ++s) {
        if (p->mix_gen[s] == glsl.cb_gen[s]) continue;
        const size_t n = size_t{glsl.prg.uniform_vec4s[s]} * 4u;
        for (size_t i = 0; i < n && i < glsl.cb[s].size() && i < p->cb[s].size(); ++i) p->cb[s][i] = glsl.cb[s][i];
        p->mix_gen[s] = glsl.cb_gen[s], ++p->cb_gen[s], p->sg_stale = kSgAll;
    }
    for (uint32_t i = 0; i < glsl.units.size() && i < p->units.size(); ++i) p->units[i] = glsl.units[i];
    return st->ff_cur = p;
}

ProgObj* arb_resolve_program() {
    GlslState* st = S();
    if (!st) return nullptr;
    const ArbProg* vp = arb_stage(0);
    const ArbProg* fp = arb_stage(1);
    if (vp && !vp->prg.ok) vp = nullptr;
    if (fp && !fp->prg.ok) fp = nullptr;
    FfKey& key = st->arb_key;
    if (vp && fp) key.reset();
    else if (!arb_ff_key(key, vp, fp)) return set_err(GL_OUT_OF_MEMORY), nullptr;
    const uint32_t cm = arb_cm_key(vp), plain = fp ? arb_plain_units(*fp) : 0u;
    for (const ArbEntry* e : st->arb_cache) {
        if (e->vp != vp || e->fp != fp || (vp && e->vs_serial != vp->serial) || (fp && e->fs_serial != fp->serial) ||
            !(e->key == key) || e->cm != cm || e->plain != plain)
            continue;
        set_alpha_ref(*e->prog, e->alpha_off);
        return st->ff_cur = e->prog;
    }
    ArbEntry* e = gpu::make<ArbEntry>();
    if (!e || !e->key.copy_from(key)) {
        gpu::destroy(e);
        return set_err(GL_OUT_OF_MEMORY), nullptr;
    }
    e->vp = vp, e->vs_serial = vp ? vp->serial : 0u, e->fp = fp, e->fs_serial = fp ? fp->serial : 0u, e->plain = plain, e->cm = cm;
    ProgObj* p = make_program([&](ProgObj& made) { return arb_build_program(vp, fp, e->key, cm, plain, made, e->alpha_off); });
    if (!p || !st->arb_cache.push(e)) {
        if (p) release_link(*p), gpu::destroy(p), set_err(GL_OUT_OF_MEMORY);
        gpu::destroy(e);
        return nullptr;
    }
    e->prog = p;
    set_alpha_ref(*p, e->alpha_off);
    return st->ff_cur = p;
}


void glsl_draw_arrays(GLenum mode, GLint first, GLsizei count, uint32_t instances) {
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (count < 0 || first < 0) return set_err(GL_INVALID_VALUE);
    if (!count || !instances || !ctx().ready) return;
    if (record_split(mode)) return record_passes([=] { glsl_draw_arrays(mode, first, count, instances); });
    const Instances scope(instances);
    const uint32_t lo = static_cast<uint32_t>(first), n = static_cast<uint32_t>(count);
    abi::PipePrim prim;
    const bool native = native_prim(mode, prim);
    if (!native && !build_tris(mode, nullptr, n)) return set_err(GL_OUT_OF_MEMORY);
    if (!prepare(mode, lo, lo + n - 1u, native ? 0u : idx_bytes())) return;
    draw_range(mode, n);
}

uint32_t buf_gen(uint32_t id) {
    const GlslState* st = S();
    const Mirror* m = st->mirrors.find(id);
    return m ? m->gen : 0u;
}

uint32_t idx_slot(const Vec<IdxRange>& t, uint32_t buf, uint32_t off, uint32_t count, uint32_t ib) {
    const size_t mask = t.size() - 1u;
    size_t i = (buf * 0x9e3779b1u ^ off * 0x85ebca77u ^ count * 0xc2b2ae3du ^ ib) & mask;
    while (t[i].buf && !(t[i].buf == buf && t[i].off == off && t[i].count == count && t[i].ib == ib)) i = (i + 1u) & mask;
    return static_cast<uint32_t>(i);
}

// Cached index range of a buffer range whose data did not change since it was scanned
bool idx_range_find(uint32_t buf, uint32_t off, uint32_t count, uint32_t ib, uint32_t& lo, uint32_t& hi) {
    const GlslState* st = S();
    const uint32_t gen = buf_gen(buf);
    if (!gen || st->idx_ranges.empty()) return false;
    const IdxRange& r = st->idx_ranges[idx_slot(st->idx_ranges, buf, off, count, ib)];
    if (!r.buf || r.gen != gen || !(r.cut == restart_cut(ib))) return false;
    lo = r.lo, hi = r.hi;
    return true;
}

void idx_range_store(uint32_t buf, uint32_t off, uint32_t count, uint32_t ib, uint32_t lo, uint32_t hi) {
    GlslState* st = S();
    const uint32_t gen = buf_gen(buf);
    if (!gen) return;
    Vec<IdxRange>& t = st->idx_ranges;
    if ((st->idx_used + 1u) * 2u > t.size()) {
        // Rebuilt with the entries of unchanged buffers only, so stale ranges do not accumulate
        Vec<IdxRange> old = static_cast<Vec<IdxRange>&&>(t);
        size_t live = 0;
        for (const IdxRange& r : old) live += r.buf && r.gen == buf_gen(r.buf);
        size_t cap = 16;
        while (cap < (live + 1u) * 4u) cap *= 2;
        st->idx_used = 0;
        if (!t.resize(cap)) return t.reset();
        for (const IdxRange& r : old)
            if (r.buf && r.gen == buf_gen(r.buf)) t[idx_slot(t, r.buf, r.off, r.count, r.ib)] = r, ++st->idx_used;
    }
    IdxRange& r = t[idx_slot(t, buf, off, count, ib)];
    if (!r.buf) ++st->idx_used;
    r = IdxRange{buf, off, count, gen, lo, hi, static_cast<uint8_t>(ib), restart_cut(ib)};
}

void glsl_draw_elements(GLenum mode, GLsizei count, GLenum type, const void* indices, uint32_t instances) {
    GlContext& g = ctx();
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (type != GL_UNSIGNED_BYTE && type != GL_UNSIGNED_SHORT && type != GL_UNSIGNED_INT) return set_err(GL_INVALID_ENUM);
    if (count < 0) return set_err(GL_INVALID_VALUE);
    if (!count || !instances || !g.ready) return;
    if (record_split(mode)) return record_passes([=] { glsl_draw_elements(mode, count, type, indices, instances); });
    const Instances scope(instances);
    const uint32_t n = static_cast<uint32_t>(count), ib = type_bytes(type);
    const uint8_t* src = static_cast<const uint8_t*>(indices);
    uint32_t ibo_off = 0;
    if (g.bound_ibo) {
        const GlBuffer* b = find_buf(g, g.bound_ibo);
        ibo_off = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(indices));
        if (!b || !b->ptr || ibo_off > b->size || uint64_t{n} * ib > b->size - ibo_off) return set_err(GL_INVALID_OPERATION);
        glsl_buffer_sync(g.bound_ibo);
        if (b->seen) glsl_buffer_refresh(g.bound_ibo, ibo_off, size_t{n} * ib);
        src = b->ptr + ibo_off;
    }
    if (!src) return;
    auto at = [&](uint32_t i) -> uint32_t {
        if (ib == 1) return src[i];
        if (ib == 2) { uint16_t v; __builtin_memcpy(&v, src + i * 2u, 2); return v; }
        uint32_t v; __builtin_memcpy(&v, src + i * 4u, 4); return v;
    };
    uint32_t lo = 0xffffffffu, hi = 0;
    // Index buffers keep the range of a scanned range until their data changes; client indices are scanned each time
    uint32_t cached_lo = 0, cached_hi = 0;
    const bool cached = g.bound_ibo && idx_range_find(g.bound_ibo, ibo_off, n, ib, cached_lo, cached_hi);
    // One loop per index type, without a size switch per index
    const RestartCut rc = restart_cut(ib);
    const bool restart = rc.on;
    const uint32_t cut = rc.index;
    auto range = [&](const auto* q) {
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t v = q[i];
            lo = v < lo ? v : lo, hi = v > hi ? v : hi;
        }
    };
#ifndef GL_STATE_VERIFY
    if (cached) {
        lo = cached_lo, hi = cached_hi;
    } else
#endif
    if (restart || ib == 1 || (reinterpret_cast<uintptr_t>(src) & (ib - 1u))) {
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t v = at(i);
            if (restart && v == cut) continue;
            lo = v < lo ? v : lo, hi = v > hi ? v : hi;
        }
    } else if (ib == 2) {
        range(reinterpret_cast<const uint16_t*>(src));
    } else {
        range(reinterpret_cast<const uint32_t*>(src));
    }
#ifdef GL_STATE_VERIFY
    if (cached && (lo != cached_lo || hi != cached_hi)) sg_verify_failed("index range", g.bound_ibo);
#endif
    if (g.bound_ibo && !cached) idx_range_store(g.bound_ibo, ibo_off, n, ib, lo, hi);
    if (lo > hi) return; // only restart indices
    // Vertices lo + bv .. hi + bv are fetched; the command's base vertex maps index lo to the first of them
    if (int64_t{lo} + g.base_vertex < 0 || int64_t{hi} + g.base_vertex > 0xffffffffll) return;
    const uint32_t bv = static_cast<uint32_t>(g.base_vertex);
    // Calls fn(first, count) for the indices between restart indices
    auto segments = [&](auto&& fn) {
        for (uint32_t i = 0, start = 0; i <= n; ++i)
            if (i == n || (restart && at(i) == cut)) fn(start, i - start), start = i + 1;
    };
    GlslState* st = S();
    abi::PipePrim prim;
    const bool native = native_prim(mode, prim);
    // Captured primitives are counted and placed one by one, so restart indices are resolved here, also next to
    // line loops of a single vertex, which are no primitive, and for patches, which not all hardware restarts
    bool lists = restart && ((g.xfb.recording() && !prims_unknown() && st->cap_pass != CapPass::kDraw) || mode == GL_PATCHES);
    if (restart && mode == GL_LINE_LOOP) segments([&](uint32_t, uint32_t k) { lists |= k == 1; });
    if (lists || !native) {
        Vec<uint32_t> seq, all;
        if (!seq.resize(n)) return set_err(GL_OUT_OF_MEMORY);
        bool ok = true;
        segments([&](uint32_t first, uint32_t k) {
            for (uint32_t i = 0; i < k; ++i) seq[i] = at(first + i) - lo;
            if (lists) ok = ok && append_list(mode, seq.data(), k, all, prim);
            else ok = ok && to_triangles(mode, seq.data(), k, st->idx) && all.append(st->idx.data(), st->idx.size());
        });
        if (!ok) return set_err(GL_OUT_OF_MEMORY);
        const uint32_t k = static_cast<uint32_t>(all.size());
        if (k && prepare(mode, lo + bv, hi + bv, k * 4u + 16u)) draw_indexed_stream(prim, all.data(), k, 4, 0, 0, hi - lo);
        return;
    }
    struct Prims { // of this draw only
        ~Prims() { S()->prims = 0; }
    } const prims_scope;
    if (restart) {
        segments([&](uint32_t, uint32_t k) { st->prims += prim_count(prim, k); });
        if (!st->prims) return;
    }
    const bool stream_ib = !g.bound_ibo || ib == 1 || stream_input(g.bound_ibo, uint64_t{n} * ib);
    if (!prepare(mode, lo + bv, hi + bv, stream_ib ? n * (ib == 1 ? 2u : ib) + 16u : 0u)) return;
    const int32_t base = -static_cast<int32_t>(lo);
    if (stream_ib) return draw_indexed_stream(prim, src, n, ib, base, lo, hi, rc);
    const uint32_t h = mirror(g.bound_ibo, 0, 0);
    if (!h) return set_err(GL_OUT_OF_MEMORY);
    uint32_t w[7];
    hdr(w, GpuCmdOp::kPipeSetIndexBuffer, 6);
    w[1] = h, w[2] = ibo_off, w[3] = ib, w[4] = restart, w[5] = restart ? cut : 0u;
    emit(key_of(GpuCmdOp::kPipeSetIndexBuffer), w, 6);
    draw_indexed(prim, n, base, lo, hi);
}

// Front and back materials in kPvmSlots order, then both shininesses
void mat_snapshot(const GlMaterial& front, const GlMaterial& back, float* out) {
    const GlMaterial* m[2] = {&front, &back};
    for (uint32_t f = 0; f < 2; ++f) {
        cpy4(out + f * 16u, m[f]->amb), cpy4(out + f * 16u + 4u, m[f]->diff);
        cpy4(out + f * 16u + 8u, m[f]->spec), cpy4(out + f * 16u + 12u, m[f]->emis);
    }
    out[32] = front.shininess, out[33] = back.shininess;
}

void glsl_imm_begin(GLenum mode) {
    GlslState* st = S();
    if (st) st->points = point_faces(mode), st->quads = mode == GL_QUADS || mode == GL_QUAD_STRIP;
    ProgObj* p = active_prog();
    if (!st) return;
    st->imm_mode = mode;
    st->imm.clear();
    st->imm_edge.clear();
    st->imm_mat.clear();
    st->imm_mat_on = false;
    st->imm_edges_on = edge_flags_used(mode);
    st->imm_direct_join = false;
    st->imm_join_base = 0;
    st->imm_nlocs = 0;
    if (!p) return; // no program, no vertices
    each_input(p->prg, [st](const AttrIn& in) {
        if (st->imm_nlocs < kMaxAttribs) st->imm_locs[st->imm_nlocs++] = static_cast<uint8_t>(in.input);
    });
    if (!st->imm_nlocs) st->imm_locs[st->imm_nlocs++] = 0; // counts the vertices of a shader without inputs
    const GlContext& g = ctx();
    const auto& jn = st->joined;
    abi::PipePrim prim;
    const bool native = native_prim(mode, prim);
    const uint32_t per = !native || mode == GL_POINTS ? 1u : mode == GL_LINES ? 2u : mode == GL_TRIANGLES ? 3u
                       : mode == GL_LINES_ADJACENCY ? 4u : mode == GL_TRIANGLES_ADJACENCY ? 6u
                       : mode == GL_PATCHES ? g.patch_vertices : 0u;
    const bool writes = !st->wr_bufs.empty() || !st->wr_texs.empty();
    if (g.imm_pending && !g.xfb.recording() && per != 0u && !st->imm_edges_on && !writes &&
        !record_split(mode) && jn.prog == p && jn.prim == prim && jn.native == native &&
        jn.nlocs == st->imm_nlocs && !__builtin_memcmp(jn.locs, st->imm_locs, jn.nlocs) &&
        !__builtin_memcmp(jn.sg_gen, g.sg_gen, sizeof(jn.sg_gen)) &&
        jn.v.size() * sizeof(float) < (256u << 10)) {
        st->imm_direct_join = true;
        st->imm_join_base = jn.v.size();
    }
}

void glsl_imm_vertex(float x, float y, float z, float w) {
    GlslState* st = S();
    const uint32_t nlocs = st->imm_nlocs;
    Vec<float>& vbuf = st->imm_direct_join ? st->joined.v : st->imm;
    const size_t base = vbuf.size();
    if (!vbuf.resize(base + size_t{nlocs} * 4u)) return set_err(GL_OUT_OF_MEMORY);
    float* dst = vbuf.data() + base;
    const GlContext& g = ctx();
    const bool ff_only = !glsl_active() && !arb_active();
    for (uint32_t i = 0; i < nlocs; ++i, dst += 4u) {
        const uint32_t loc = st->imm_locs[i];
        if (loc == 0u) {
            set4(dst, x, y, z, w);
        } else if (ff_only) {
            if (loc == 3u) set4(dst, g.cur_r, g.cur_g, g.cur_b, g.cur_a);
            else if (loc >= 8u && loc - 8u < kMaxTexUnits) {
                const GlTexUnit& tu = g.tex_units[loc - 8u];
                set4(dst, tu.cur_u, tu.cur_v, tu.cur_r, tu.cur_q);
            } else if (loc == 2u) set4(dst, g.cur_nx, g.cur_ny, g.cur_nz, 1.0f);
            else if (loc == 4u) set4(dst, g.cur_sec_r, g.cur_sec_g, g.cur_sec_b, 1.0f);
            else if (loc == 5u) set4(dst, g.cur_fog_coord, 0.0f, 0.0f, 1.0f);
            else set4(dst, 0.0f, 0.0f, 0.0f, 1.0f);
        } else {
            Src s;
            attr_source(imm_input(loc), s, dst, false); // arrays do not apply inside Begin/End
        }
    }
    if (st->imm_mat_on) {
        float m[kPvmFloats];
        mat_snapshot(g.mat, g.mat_back, m);
        if (!st->imm_mat.append(m, kPvmFloats)) set_err(GL_OUT_OF_MEMORY);
    }
    if (st->imm_edges_on && !st->imm_edge.push(g.edge_flag ? 1u : 0u))
        set_err(GL_OUT_OF_MEMORY);
}

void glsl_imm_material() {
    GlslState* st = S();
    if (!st || st->imm_mat_on || glsl_active() || arb_active()) return;
    if (st->imm_direct_join) {
        const size_t cnt = st->joined.v.size() - st->imm_join_base;
        if (cnt && !st->imm.append(st->joined.v.data() + st->imm_join_base, cnt)) return set_err(GL_OUT_OF_MEMORY);
        (void)st->joined.v.resize(st->imm_join_base);
        st->imm_direct_join = false;
    }
    // Vertices so far keep the materials of glBegin
    const GlContext& g = ctx();
    const size_t n = st->imm_nlocs ? st->imm.size() / (st->imm_nlocs * 4u) : 0u;
    float m[kPvmFloats];
    mat_snapshot(g.mat_begin[0], g.mat_begin[1], m);
    for (size_t i = 0; i < n; ++i) st->imm_mat.append(m, kPvmFloats);
    st->imm_mat_on = true;
}

// Switches a Begin/End primitive whose materials change between vertices to a program reading them per vertex
ProgObj* imm_material_program(ProgObj* p, uint32_t n) {
    GlslState* st = S();
    const GlContext& g = ctx();
    if (!st->imm_mat_on || glsl_active() || arb_active() || st->imm_mat.size() != size_t{n} * kPvmFloats) return p;
    float m0[kPvmFloats];
    mat_snapshot(g.mat_begin[0], g.mat_begin[1], m0);
    uint32_t pvm = 0;
    for (uint32_t v = 0; v < n; ++v) {
        const float* m = st->imm_mat.data() + size_t{v} * kPvmFloats;
        for (uint32_t s = 0; s < kPvmFloats; ++s)
            if (m[s] != m0[s]) pvm |= 1u << (s < 32u ? s / 4u : 8u);
    }
    // Slots at the location of an input, the coordinates of a texture unit (abi::kFixedMaterial), keep the glBegin material
    for (uint32_t s = 0; s < kPvmSlots; ++s)
        for (uint32_t i = 0; i < st->imm_nlocs; ++i)
            if (st->imm_locs[i] == kPvmLocs[s]) pvm &= ~(1u << s);
    uint32_t extra = 0;
    for (uint32_t s = 0; s < kPvmSlots; ++s) extra += pvm >> s & 1u;
    if (!pvm || st->imm_nlocs + extra > kMaxAttribs) return p;
    ProgObj* q = ff_resolve_program(0, pvm);
    if (!q) return p;
    // Interleave the material slots after each vertex's attributes
    const uint32_t old = st->imm_nlocs * 4u, stride = old + extra * 4u;
    Vec<float> out;
    if (!out.resize(size_t{n} * stride)) return p;
    for (uint32_t v = 0; v < n; ++v) {
        float* o = out.data() + size_t{v} * stride;
        const float* m = st->imm_mat.data() + size_t{v} * kPvmFloats;
        __builtin_memcpy(o, st->imm.data() + size_t{v} * old, old * sizeof(float));
        o += old;
        for (uint32_t s = 0; s < kPvmSlots; ++s) {
            if (!(pvm >> s & 1u)) continue;
            if (s < 8u) cpy4(o, m + s * 4u);
            else set4(o, m[32], m[33], 0.0f, 1.0f);
            o += 4;
        }
    }
    st->imm = static_cast<Vec<float>&&>(out);
    for (uint32_t s = 0; s < kPvmSlots; ++s)
        if (pvm >> s & 1u) st->imm_locs[st->imm_nlocs++] = kPvmLocs[s];
    return q;
}

// Draws the joined primitives with the pipeline state already sent: interleaved float4 per active location, one
// vertex buffer slot per location
void imm_draw(const uint8_t* edges) {
    GlContext& g = ctx();
    GlslState* st = S();
    auto& jn = st->joined;
    g.imm_pending = false; // the commands below must not come back here
    const uint32_t n = jn.n, nlocs = jn.nlocs, nidx = static_cast<uint32_t>(jn.idx.size());
    if (!n || !(jn.native || nidx)) return jn.v.clear(), jn.idx.clear(), void(jn.n = 0);
    // Attributes equal for every vertex become current values; the others keep only the components that
    // differ from the fetch defaults (0, 0, 0, 1) somewhere
    const float* data = jn.v.data();
    const auto* udata = reinterpret_cast<const uint32_t*>(data);
    const size_t vstep = size_t{nlocs} * 4u;
    uint32_t comps[kMaxAttribs], sz = 0;
    bool same[kMaxAttribs], any = false;
    for (uint32_t i = 0; i < nlocs; ++i) {
        const uint32_t* p = udata + i * 4u;
        const uint32_t v0_0 = p[0], v0_1 = p[1], v0_2 = p[2], v0_3 = p[3];
        uint32_t diff = 0, set = jn.prog && attr_int(*jn.prog, jn.locs[i]) ? 8u : 0u; // integers stay whole
        uint32_t or0 = 0, or1 = 0, or2 = 0, or3 = 0;
        for (uint32_t v = 0; v < n; ++v, p += vstep) {
            const uint32_t q0 = p[0], q1 = p[1], q2 = p[2], q3 = p[3];
            diff |= (q0 ^ v0_0) | (q1 ^ v0_1) | (q2 ^ v0_2) | (q3 ^ v0_3);
            or0 |= q0;
            or1 |= q1;
            or2 |= q2;
            or3 |= (q3 ^ 0x3f800000u);
        }
        if (or0) set |= 1u;
        if (or1) set |= 2u;
        if (or2) set |= 4u;
        if (or3) set |= 8u;
        same[i] = !diff, comps[i] = set ? 32u - static_cast<uint32_t>(__builtin_clz(set)) : 0u;
        any |= !same[i];
    }
    if (!any) same[0] = false; // one array carries the vertex count
    uint32_t var_idx[kMaxAttribs], var_cnt = 0;
    for (uint32_t i = 0; i < nlocs; ++i) {
        if (!same[i] && !comps[i]) comps[i] = 1u;
        if (!same[i]) {
            sz += comps[i];
            var_idx[var_cnt++] = i;
        }
    }
    // 16-bit indices when every vertex fits
    const uint32_t ib = n <= 0x10000u ? 2u : 4u, stride = sz * 4u;
    const uint32_t vbytes = n * stride;
    bool ok = jn.native || ib == 4u || jn.idx16.resize(nidx);
    if (ok && !jn.native && ib == 2u) {
        uint16_t* idst = jn.idx16.data();
        const uint32_t* isrc = jn.idx.data();
        for (uint32_t i = 0; i < nidx; ++i) idst[i] = static_cast<uint16_t>(isrc[i]);
    }
    auto pack_into = [&](uint32_t* dst) {
        const uint32_t* row = udata;
        for (uint32_t v = 0; v < n; ++v, row += vstep) {
            for (uint32_t j = 0; j < var_cnt; ++j) {
                const uint32_t i = var_idx[j];
                const uint32_t* src = row + i * 4u;
                const uint32_t c = comps[i];
                dst[0] = src[0];
                if (c > 1u) dst[1] = src[1];
                if (c > 2u) dst[2] = src[2];
                if (c > 3u) dst[3] = src[3];
                dst += c;
            }
        }
    };
    if (!ok) set_err(GL_OUT_OF_MEMORY);
    if (ok && stream_reserve(vbytes + 16u + nidx * ib + 16u + (edges ? edge_bytes(n) : 0u))) {
        uint32_t off = 0;
        uint8_t* direct_dst = nullptr;
        if (stream_alloc_direct(vbytes, off, direct_dst)) {
            pack_into(reinterpret_cast<uint32_t*>(direct_dst));
        } else if (jn.packed.resize(size_t{n} * sz)) {
            pack_into(reinterpret_cast<uint32_t*>(jn.packed.data()));
            off = stream_put(jn.packed.data(), vbytes);
        } else {
            set_err(GL_OUT_OF_MEMORY);
            ok = false;
        }
        if (ok) {
        emit_edge_flags(edges, n);
        uint32_t w[2 + 4 * kMaxAttribs], na = 0, at = 0;
        for (uint32_t i = 0; i < nlocs; ++i) {
            const uint32_t loc = jn.locs[i];
            uint32_t v[6];
            if (same[i]) {
                hdr(v, GpuCmdOp::kPipeSetAttribValue, 6);
                v[1] = loc;
                __builtin_memcpy(v + 2, data + i * 4u, 16);
                emit(kKeyAttr + loc, v, 6);
                continue;
            }
            hdr(v, GpuCmdOp::kPipeSetVertexBuffer, 6);
            v[1] = loc, v[2] = st->stream_h, v[3] = off + at * 4u, v[4] = stride, v[5] = 0;
            emit(kKeyVb + loc, v, 6);
            const uint32_t fmt = static_cast<uint32_t>(jn.prog && attr_int(*jn.prog, loc) ? uint_fmt(comps[i]) : float_fmt(comps[i]));
            w[2 + na * 4] = loc, w[3 + na * 4] = loc, w[4 + na * 4] = fmt, w[5 + na * 4] = 0;
            ++na, at += comps[i];
        }
        hdr(w, GpuCmdOp::kPipeSetVertexAttribs, 2 + na * 4);
        w[1] = na;
        emit(key_of(GpuCmdOp::kPipeSetVertexAttribs), w, 2 + na * 4);
        const uint32_t instances = st->instances;
        st->instances = 1, st->first_vertex = 0;
        if (jn.native) {
            draw_vertices(jn.prim, 0, n);
        } else {
            draw_indexed_stream(abi::PipePrim::kTriangles, ib == 2u ? static_cast<const void*>(jn.idx16.data()) : jn.idx.data(),
                                nidx, ib, 0, 0, n - 1u);
        }
        st->instances = instances;
        }
    }
    jn.v.clear(), jn.idx.clear(), jn.n = 0;
}

// Compile only complete position/normal primitives. Adjacent filled quads
// and quad strips have the same raster state and share the usual triangulator.
// Vertex and index buffers are little endian on every host.
bool dl_mesh(DlBlock* block, size_t i, DlMesh& m, Vec<uint32_t>& data, Vec<uint16_t>& indices) {
    GLenum mode = block->ops[i].e0;
    if (mode < GL_TRIANGLES || mode > GL_QUAD_STRIP) return false;
    const bool quads = mode == GL_QUADS || mode == GL_QUAD_STRIP;
    const auto& g = ctx();
    m.initial[0] = g.cur_nx, m.initial[1] = g.cur_ny, m.initial[2] = g.cur_nz;
    const float* normal = nullptr;
    uint32_t vertices = 0;
    bool inherited = false;
    Vec<uint32_t> seq, tri;
    auto next = [&]() -> const DlOp* {
        if (++i == block->count) i = 0, block = block->next;
        return block ? &block->ops[i] : nullptr;
    };
    for (;;) {
        const DlOp* op;
        while ((op = next()) && op->kind != DlOpKind::kEnd) {
            if (op->kind == DlOpKind::kNormal3f) {
                normal = op->f;
                continue;
            }
            if (op->kind != DlOpKind::kVertex4f || vertices > UINT16_MAX) break;
            if (!normal) inherited = true;
            uint32_t v[7];
            for (unsigned k = 0; k < 4; ++k) v[k] = abi::cpu_to_le32(fbits(op->f[k]));
            for (unsigned k = 0; k < 3; ++k) v[4 + k] = abi::cpu_to_le32(fbits((normal ? normal : m.initial)[k]));
            if (!data.append(v, 7) || (quads && !seq.push(vertices))) return false;
            ++vertices;
        }
        // Keep the completed prefix so a later unsupported Begin does not
        // force every earlier Begin to rescan the rest of the list.
        if (!op || op->kind != DlOpKind::kEnd) {
            if (!m.end) return false;
            data.resize(m.vertices * 7);
            break;
        }
        m.vertices = vertices, m.inherited = inherited;
        m.end = block, m.last = i, m.normal = normal;
        if (!quads) break;
        if (!to_triangles(mode, seq.data(), seq.size(), tri)) return false;
        for (uint32_t index : tri)
            if (!indices.push(abi::cpu_to_le16(index))) return false;
        seq.clear();
        while ((op = next()) && op->kind == DlOpKind::kNormal3f) normal = op->f;
        if (!op || op->kind != DlOpKind::kBegin || (op->e0 != GL_QUADS && op->e0 != GL_QUAD_STRIP)) break;
        mode = op->e0;
    }
    m.indices = indices.size();
    if (!m.normal) {
        for (unsigned j = 0; j < m.vertices; ++j)
            for (unsigned k = 0; k < 4; ++k) data[j * 4 + k] = data[j * 7 + k];
        data.resize(m.vertices * 4);
    }
    return m.vertices >= 3 && (!quads || m.indices);
}

// glBegin already validated this draw and selected the current program.
// Keep all non-geometric inputs and shader constants live at playback.
bool glsl_draw_list(DlBlock*& block, size_t& i) {
    auto& g = ctx();
    auto* st = S();
    if (!st || fb_mode() || !ff_pipe_active() || arb_active() || !st->ff_cur || !st->imm_nlocs ||
        g.cond_discard || g.xfb.recording() || g.poly_mode_front != GL_FILL || g.poly_mode_back != GL_FILL ||
        (g.bound_fbo && g.dfb.status != GL_FRAMEBUFFER_COMPLETE)) return false;
    auto& blob = block->ops[i].blob;
    auto* m = static_cast<DlMesh*>(blob);
    if (!m) {
        Vec<uint32_t> vertices;
        Vec<uint16_t> indices;
        DlMesh run;
        if (!dl_mesh(block, i, run, vertices, indices)) return false;
        m = static_cast<DlMesh*>(usr::malloc(sizeof(DlMesh)));
        if (!m) return false;
        const uint32_t bytes = vertices.size() * 4;
        abi::DrmReq r{};
        r.flags = abi::kGemFlagBuffer;
        r.width = bytes + run.indices * 2;
        run.handle = gem_create(r);
        if (!run.handle || !buf_write(run.handle, 0, vertices.data(), bytes) ||
            (run.indices && !buf_write(run.handle, bytes, indices.data(), run.indices * 2))) {
            gem_close(run.handle);
            usr::free(m);
            return false;
        }
        *m = run;
        blob = m;
    }
    if (m->normal && m->inherited) {
        const float n[] = {g.cur_nx, g.cur_ny, g.cur_nz};
        if (__builtin_memcmp(n, m->initial, sizeof(n))) return false;
    }
    glsl_imm_flush();
    emit_program_state(*st->ff_cur);
    emit_edge_flags(nullptr, 0);
    const uint32_t stride = m->normal ? 28 : 16;
    uint32_t b[6];
    hdr(b, GpuCmdOp::kPipeSetVertexBuffer, 6);
    b[1] = 0, b[2] = m->handle, b[3] = 0, b[4] = stride, b[5] = 0;
    emit(kKeyVb, b, 6);
    uint32_t attrs[10], count = 0;
    for (unsigned j = 0; j < st->imm_nlocs; ++j) {
        const auto loc = st->imm_locs[j];
        const auto input = imm_input(loc);
        if (loc == 0 || (input.builtin && loc == 2 && m->normal)) {
            auto* a = attrs + 2 + 4 * count++;
            a[0] = loc, a[1] = 0, a[2] = static_cast<uint32_t>(float_fmt(loc ? 3 : 4)), a[3] = loc ? 16 : 0;
        } else {
            Src s;
            float cur[4];
            attr_source(input, s, cur, false);
            hdr(b, GpuCmdOp::kPipeSetAttribValue, 6);
            b[1] = loc;
            __builtin_memcpy(b + 2, cur, 16);
            emit(kKeyAttr + loc, b, 6);
        }
    }
    hdr(attrs, GpuCmdOp::kPipeSetVertexAttribs, 2 + 4 * count);
    attrs[1] = count;
    emit(key_of(GpuCmdOp::kPipeSetVertexAttribs), attrs, 2 + 4 * count);
    const auto instances = st->instances;
    st->instances = 1, st->first_vertex = 0;
    if (m->indices) {
        hdr(b, GpuCmdOp::kPipeSetIndexBuffer, 6);
        b[1] = m->handle, b[2] = m->vertices * stride, b[3] = 2, b[4] = b[5] = 0;
        emit(key_of(GpuCmdOp::kPipeSetIndexBuffer), b, 6);
        draw_indexed(abi::PipePrim::kTriangles, m->indices, 0, 0, m->vertices - 1);
    } else {
        abi::PipePrim prim;
        native_prim(g.begin_mode, prim);
        draw_vertices(prim, 0, m->vertices);
    }
    st->instances = instances;
    if (m->normal) glNormal3f(m->normal[0], m->normal[1], m->normal[2]);
    block = m->end, i = m->last;
    return true;
}

void glsl_imm_end() {
    GlContext& g = ctx();
    GlslState* st = S();
    auto& jn = st->joined;
    // The program resolved at glBegin (a combined GLSL and ARB program is kept in ff_cur)
    ProgObj* p = glsl_active() && !(st->ff_cur && st->ff_cur->mix_src == st->cur) ? st->cur : st->ff_cur;
    if (st->imm_direct_join) {
        st->imm_direct_join = false;
        const size_t floats = jn.v.size() - st->imm_join_base;
        const uint32_t n = st->imm_nlocs ? static_cast<uint32_t>(floats / (st->imm_nlocs * 4u)) : 0u;
        const uint32_t stride = st->imm_nlocs * 16u;
        abi::PipePrim prim;
        const bool native = native_prim(st->imm_mode, prim);
        const uint32_t per = !native || st->imm_mode == GL_POINTS ? 1u : st->imm_mode == GL_LINES ? 2u : st->imm_mode == GL_TRIANGLES ? 3u
                           : st->imm_mode == GL_LINES_ADJACENCY ? 4u : st->imm_mode == GL_TRIANGLES_ADJACENCY ? 6u
                           : st->imm_mode == GL_PATCHES ? g.patch_vertices : 0u;
        const uint32_t used = per ? n - n % per : n;
        const bool fb_ok = !g.cond_discard && (!g.bound_fbo || g.dfb.status == GL_FRAMEBUFFER_COMPLETE);
        constexpr uint32_t kMaxJoinedBytes = 256u << 10;
        if (p == jn.prog && n && g.ready && fb_ok && !st->imm_mat_on &&
            (native || build_tris(st->imm_mode, nullptr, n)) &&
            (jn.n + used) * stride <= kMaxJoinedBytes) {
            if (used < n) (void)jn.v.resize(st->imm_join_base + size_t{used} * st->imm_nlocs * 4u);
            const size_t old_idx = jn.idx.size();
            bool ok = true;
            if (!native) ok = jn.idx.append(st->idx.data(), st->idx.size());
            if (!ok) {
                jn.v.clear(), jn.idx.clear(), jn.n = 0, g.imm_pending = false;
                return set_err(GL_OUT_OF_MEMORY);
            }
            for (size_t i = old_idx; i < jn.idx.size(); ++i) jn.idx[i] += jn.n;
            jn.n += used;
            return;
        }
        // Fallback: move directly-appended vertices into st->imm and run the full path.
        if (floats && !st->imm.append(jn.v.data() + st->imm_join_base, floats)) {
            (void)jn.v.resize(st->imm_join_base);
            return set_err(GL_OUT_OF_MEMORY);
        }
        (void)jn.v.resize(st->imm_join_base);
    }
    if (!p) { st->imm.clear(); return; }
    const uint32_t n = st->imm_nlocs ? static_cast<uint32_t>(st->imm.size() / (st->imm_nlocs * 4u)) : 0u;
    if (record_split(st->imm_mode)) {
        Vec<float> verts;
        if (!verts.append(st->imm.data(), st->imm.size())) return set_err(GL_OUT_OF_MEMORY);
        return record_passes([&] {
            st->imm.clear();
            if (st->imm.append(verts.data(), verts.size())) glsl_imm_end();
        });
    }
    p = imm_material_program(p, n);
    st->imm_mat.clear();
    st->imm_mat_on = false;
    const uint32_t stride = st->imm_nlocs * 16u;
    abi::PipePrim prim;
    const bool native = native_prim(st->imm_mode, prim);
    const bool fb_ok = !g.cond_discard && (!g.bound_fbo || g.dfb.status == GL_FRAMEBUFFER_COMPLETE);
    if (!n || !g.ready || !fb_ok || (!native && !build_tris(st->imm_mode, nullptr, n))) { st->imm.clear(); return; }
    const bool edges = edge_flags_used(st->imm_mode) && st->imm_edge.size() == n;
    // Vertices per primitive of independent ones
    const uint32_t per = !native || st->imm_mode == GL_POINTS ? 1u : st->imm_mode == GL_LINES ? 2u : st->imm_mode == GL_TRIANGLES ? 3u
                       : st->imm_mode == GL_LINES_ADJACENCY ? 4u : st->imm_mode == GL_TRIANGLES_ADJACENCY ? 6u : st->imm_mode == GL_PATCHES ? g.patch_vertices : 0u;
    const bool list = per != 0u;
    // An incomplete last line or triangle must not take vertices of the next primitive
    const uint32_t used = list ? n - n % per : n;
    emit_program_state(*p); // draws the joined primitives first when the state differs
    const bool writes = !st->wr_bufs.empty() || !st->wr_texs.empty(); // drawn at once, the next command may read it
    constexpr uint32_t kMaxJoinedBytes = 256u << 10;
    const bool join = g.imm_pending && !g.xfb.recording() && list && !edges && jn.prog == p && jn.prim == prim && jn.native == native && !writes &&
                      jn.nlocs == st->imm_nlocs && !__builtin_memcmp(jn.locs, st->imm_locs, jn.nlocs) &&
                      (jn.n + used) * stride <= kMaxJoinedBytes;
    if (!join) glsl_imm_flush();
    const size_t old_idx = jn.idx.size();
    bool ok = true;
    if (!join && used == n && jn.v.empty()) {
        jn.v.swap(st->imm);
    } else {
        ok = jn.v.append(st->imm.data(), size_t{used} * st->imm_nlocs * 4u);
    }
    if (!native) {
        if (!join && jn.idx.empty()) jn.idx.swap(st->idx);
        else ok = ok && jn.idx.append(st->idx.data(), st->idx.size());
    }
    st->imm.clear();
    if (!ok) {
        jn.v.clear(), jn.idx.clear(), jn.n = 0, g.imm_pending = false;
        return set_err(GL_OUT_OF_MEMORY);
    }
    for (size_t i = old_idx; i < jn.idx.size(); ++i) jn.idx[i] += jn.n;
    jn.prog = p, jn.prim = prim, jn.native = native, jn.nlocs = st->imm_nlocs, jn.n += used;
    __builtin_memcpy(jn.locs, st->imm_locs, jn.nlocs);
    __builtin_memcpy(jn.sg_gen, g.sg_gen, sizeof(jn.sg_gen));
    g.imm_pending = jn.n != 0;
    if (!list || edges || writes) imm_draw(edges ? st->imm_edge.data() : nullptr);
    st->imm_edge.clear();
}

void glsl_imm_flush() {
    if (ctx().imm_pending) imm_draw(nullptr);
}

void glsl_vertex_attrib(GLuint index) {
    GlContext& g = ctx();
    float v[4];
    __builtin_memcpy(v, g.attr_cur[0], 16);
    if (index == 0 && g.in_begin && fb_mode())
        fb_vertex(v[0], v[1], v[2], v[3]);
    else if (index == 0 && g.in_begin && (glsl_active() || arb_active()))
        glsl_imm_vertex(v[0], v[1], v[2], v[3]);
    else if (index == 0 && g.in_begin) { // the same as glVertex, which a list being compiled already has
        const uint32_t rec = g.rec_list_id;
        g.rec_list_id = 0u;
        glVertex4f(v[0], v[1], v[2], v[3]);
        g.rec_list_id = rec;
    }
}

void tex_pipe_free(GlTexture& t) {
    state_changed(kSgTexObj);
    if (!t.pipe_handle) return;
    bool last = true;
    for (size_t i = 0; t.shared && i < S()->shared.size(); ++i) {
        Vec<SharedImages>& v = S()->shared;
        if (v[i].handle != t.pipe_handle) continue;
        if ((last = !--v[i].users)) v[i] = v.back(), v.pop();
        break;
    }
    if (last) gem_close(t.pipe_handle);
    t.shared = false, t.view_level = t.view_layer = 0u;
    t.pipe_handle = t.pipe_levels = t.pipe_defined = 0;
    t.pipe_w = t.pipe_h = t.pipe_d = 0, t.pipe_fmt = abi::PipeFmt::kNone;
}

const TexImage* tex_image_find(uint32_t serial, uint32_t level, uint32_t face) {
    for (const TexImage& ti : S()->tex_images)
        if (ti.serial == serial && ti.level == level && ti.face == face) return &ti;
    return nullptr;
}

void tex_image_remove(size_t i) {
    Vec<TexImage>& v = S()->tex_images;
    v[i] = v.back();
    v.pop();
}

void tex_image_drop(uint32_t serial, uint32_t level, uint32_t face) {
    Vec<TexImage>& v = S()->tex_images;
    for (size_t i = 0; i < v.size(); ++i)
        if (v[i].serial == serial && v[i].level == level && v[i].face == face) {
            gem_close(v[i].handle);
            return tex_image_remove(i);
        }
}

// One-level pipe texture holding mip `level` of t (of one cube face) on its own
uint32_t tex_image_store(const GlTexture& t, uint32_t level, uint32_t w, uint32_t h, uint32_t d, uint32_t face) {
    tex_image_drop(t.serial, level, face);
    const abi::PipeFmt fmt = tex_store_fmt(t);
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    r.width = w, r.height = h, r.fmt = static_cast<uint32_t>(fmt), r.levels = 1, r.depth = d;
    const abi::PipeTexTarget tgt = pipe_target(t.target);
    r.target = static_cast<uint32_t>(tgt == abi::PipeTexTarget::kCube ? abi::PipeTexTarget::k2D : tgt);
    const uint32_t h_ = gem_create(r);
    if (!h_) return set_err(GL_OUT_OF_MEMORY), 0;
    if (!S()->tex_images.push(TexImage{t.serial, level, h_, w, h, d, fmt, face})) {
        gem_close(h_);
        set_err(GL_OUT_OF_MEMORY);
        return 0;
    }
    return h_;
}

// Separately stored images that fit the (re)defined mip chain are copied in, like Mesa's st_finalize_texture
void tex_images_adopt(GlTexture& t) {
    state_changed(kSgTexObj);
    Vec<TexImage>& v = S()->tex_images;
    for (size_t i = 0; i < v.size();) {
        const TexImage& ti = v[i];
        const uint32_t l = ti.level;
        const uint32_t lw = t.pipe_w >> l ? t.pipe_w >> l : 1u, lh = t.pipe_h >> l ? t.pipe_h >> l : 1u;
        const uint32_t ld = tex_slices(t, t.pipe_d, l);
        if (ti.serial != t.serial || l >= t.pipe_levels || ti.w != lw || ti.h != lh || ti.d != ld || ti.fmt != t.pipe_fmt) {
            ++i;
            continue;
        }
        const int32_t r[4] = {0, 0, static_cast<int32_t>(lw), static_cast<int32_t>(lh)};
        const uint32_t clip[4] = {0u, 0u, lw, lh};
        const uint32_t mask = fmt_is_ds(ti.fmt) ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
        for (uint32_t z = 0; z < ld; ++z)
            glsl_blit(t.pipe_handle, l, ti.handle, 0u, r, r, clip, mask, false, ti.face < kCubeFaces ? ti.face : z, z);
        tex_mark_defined(t, ti.face, l);
        gem_close(ti.handle);
        tex_image_remove(i);
    }
    const DynArray<GlCompImage>& c = ctx().comp_images;
    for (size_t i = 0; i < c.count; ++i)
        if (c[i].serial == t.serial && !(tex_levels(t, c[i].face) >> c[i].level & 1u)) glsl_comp_load(t, c[i]);
}


abi::PipeFmt tex_pipe_fmt(const GlTexture& t) {
    // Compressed chains where the pipe samples them, else their decoded texels
    if (const abi::PipeFmt f = comp_store_fmt(comp_fmt(static_cast<GLint>(t.ifmt))); f != abi::PipeFmt::kNone) return f;
    const abi::PipeFmt f = tex_store_fmt(t);
    return !t.rgba ? f : f == kColorFmt ? abi::PipeFmt::kR8G8B8A8Unorm : f == kSrgbFmt ? abi::PipeFmt::kR8G8B8A8Srgb : f;
}


// Full mip chain pipe texture with level 0 of w x h x d (1D, 2D and 3D targets)
bool tex_pipe_alloc(GlTexture& t, uint32_t w, uint32_t h, uint32_t d) {
    state_changed(kSgTexObj);
    uint32_t levels = 1;
    while ((w >> levels) || (h >> levels) || (t.target == GL_TEXTURE_3D && (d >> levels))) ++levels;
    const abi::PipeFmt fmt = tex_pipe_fmt(t);
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    r.width = w, r.height = h, r.fmt = static_cast<uint32_t>(fmt), r.levels = levels, r.depth = d;
    r.target = static_cast<uint32_t>(pipe_target(t.target));
    t.pipe_handle = gem_create(r);
    if (!t.pipe_handle) return set_err(GL_OUT_OF_MEMORY), false;
    t.pipe_levels = levels, t.pipe_fmt = fmt;
    t.pipe_w = w, t.pipe_h = h, t.pipe_d = d;
    t.width = w, t.height = h, t.depth = d;
    t.pipe_defined = 0u;
    return true;
}

// Levels of the complete mip chain
uint32_t chain_levels(const GlTexture& t) {
    if (t.storage_levels) return t.storage_levels;
    uint32_t n = 1;
    while (!t.samples && t.target != GL_TEXTURE_RECTANGLE &&
           ((t.pipe_w >> n) || (t.pipe_h >> n) || (t.target == GL_TEXTURE_3D && (t.pipe_d >> n)))) ++n;
    return n;
}

// Storage of level 0 alone is enough while nothing asks for mipmaps, like Mesa's guess in st_AllocTextureImageBuffer
bool one_level_enough(const GlTexture& t) {
    if ((t.min_filter != GL_NEAREST && t.min_filter != GL_LINEAR) || t.auto_mips || t.storage_levels || comp_fmt(static_cast<GLint>(t.ifmt)) != abi::PipeFmt::kNone) return false;
    for (const TexImage& ti : S()->tex_images)
        if (ti.serial == t.serial && ti.level) return false;
    const DynArray<GlCompImage>& c = ctx().comp_images;
    for (size_t i = 0; i < c.count; ++i)
        if (c[i].serial == t.serial) return false;
    return true;
}

// Replaces single-level storage by the whole chain once another level is needed
void tex_pipe_grow(GlTexture& t) {
    const uint32_t levels = chain_levels(t);
    if (!t.pipe_handle || t.pipe_levels >= levels) return;
    state_changed(kSgTexObj);
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    r.width = t.pipe_w, r.height = t.pipe_h, r.depth = t.pipe_d, r.levels = levels;
    r.fmt = static_cast<uint32_t>(t.pipe_fmt), r.target = static_cast<uint32_t>(pipe_target(t.target));
    const uint32_t h = gem_create(r);
    if (!h) return set_err(GL_OUT_OF_MEMORY);
    const int32_t rc[4] = {0, 0, static_cast<int32_t>(t.pipe_w), static_cast<int32_t>(t.pipe_h)};
    const uint32_t clip[4] = {0u, 0u, t.pipe_w, t.pipe_h};
    const uint32_t mask = fmt_is_ds(t.pipe_fmt) ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
    for (uint32_t z = 0; z < t.pipe_d; ++z) glsl_blit(h, 0u, t.pipe_handle, 0u, rc, rc, clip, mask, false, z, z);
    gem_close(t.pipe_handle);
    t.pipe_handle = h, t.pipe_levels = levels;
    fb_tex_moved(t);
}

// Moves the defined levels of the pipe texture into separate images and frees it
void tex_pipe_evict(GlTexture& t) {
    state_changed(kSgTexObj);
    for (uint32_t l = 0; l < t.pipe_levels; ++l) {
        if (!(t.pipe_defined >> l & 1u) || comp_find(t, l, kCubeFaces)) continue;
        const uint32_t lw = t.pipe_w >> l ? t.pipe_w >> l : 1u, lh = t.pipe_h >> l ? t.pipe_h >> l : 1u;
        const uint32_t ld = tex_slices(t, t.pipe_d, l);
        const uint32_t h = tex_image_store(t, l, lw, lh, ld, kCubeFaces);
        if (!h) continue;
        const int32_t r[4] = {0, 0, static_cast<int32_t>(lw), static_cast<int32_t>(lh)};
        const uint32_t clip[4] = {0u, 0u, lw, lh};
        const uint32_t mask = fmt_is_ds(t.pipe_fmt) ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
        for (uint32_t z = 0; z < ld; ++z) glsl_blit(h, 0u, t.pipe_handle, l, r, r, clip, mask, false, z, z);
    }
    tex_pipe_free(t);
}

// The base level image is in the pipe texture. A base level other than 0 sizes a new pipe texture from its
// image when needed, like Mesa's st_finalize_texture.
bool glsl_tex_base_ready(GlTexture& t) {
    const uint32_t b = t.base_level > 0 && t.base_level < 32 ? static_cast<uint32_t>(t.base_level) : 0u;
    if (t.pipe_handle && (t.pipe_defined >> b & 1u)) return true;
    // Cube maps and rectangle textures keep their level 0 sized chain
    if (!b || !S() || t.target == GL_TEXTURE_CUBE_MAP || t.target == GL_TEXTURE_RECTANGLE) return false;
    const TexImage* ti = tex_image_find(t.serial, b, kCubeFaces);
    TexImage comp{};
    if (const GlCompImage* im = comp_find(t, b, kCubeFaces)) {
        t.ifmt = im->ifmt, t.base_fmt = base_internal_format(static_cast<GLint>(im->ifmt));
        comp = TexImage{t.serial, b, 0u, im->w, im->h, im->d, tex_pipe_fmt(t), kCubeFaces}, ti = &comp;
    }
    if (!ti || ti->fmt != tex_pipe_fmt(t)) return false;
    const bool is3d = t.target == GL_TEXTURE_3D;
    uint32_t w = ti->w > 1 ? ti->w << b : 1u, h = ti->h > 1 ? ti->h << b : 1u;
    const uint32_t d = tex_layered(t) ? ti->d : is3d && ti->d > 1 ? ti->d << b : 1u;
    if (w == 1 && h == 1 && (d == 1 || !is3d)) w <<= b;
    const uint32_t max_tex = is3d ? 0u : ctx().pipe_caps.max_tex_size;
    if (max_tex && (w > max_tex || h > max_tex)) return false;
    if (t.pipe_handle) tex_pipe_evict(t);
    if (!tex_pipe_alloc(t, w, h, d)) return false;
    tex_images_adopt(t);
    fb_tex_moved(t);
    return (t.pipe_defined >> b & 1u) != 0u;
}

bool glsl_tex_complete(GlTexture& t, const GlSampling& s) {
    if (!glsl_tex_base_ready(t)) return false;
    if (t.samples) return true; // fetched without filters
    // Integer texels and stencil do not filter (EXT_texture_integer, section 3.8.10)
    if ((fmt_is_int(t.pipe_fmt) || tex_stencil_view(t)) && (s.mag_filter != GL_NEAREST || (s.min_filter != GL_NEAREST && s.min_filter != GL_NEAREST_MIPMAP_NEAREST)))
        return false;
    if (s.min_filter == GL_NEAREST || s.min_filter == GL_LINEAR) return true;
    const uint32_t base = t.base_level > 0 ? static_cast<uint32_t>(t.base_level) : 0u;
    if (t.max_level < static_cast<int32_t>(base)) return false;
    // q: the smaller of the chain's last level and GL_TEXTURE_MAX_LEVEL; defined levels match the base size
    const uint32_t top = chain_levels(t) - 1u;
    const uint32_t q = static_cast<int32_t>(top) < t.max_level ? top : static_cast<uint32_t>(t.max_level);
    for (uint32_t l = base; l <= q; ++l)
        if (l >= 32u || !(t.pipe_defined >> l & 1u)) return false;
    return true;
}

void glsl_tex_image(GlTexture& t, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t img_w,
                    GLenum format, GLenum type, const void* pixels, bool define, bool use_pixel_store, uint32_t z,
                    uint32_t d) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    if (!g.glsl || level >= 32u || !w || !h || !d) return;
    const bool is3d = t.target == GL_TEXTURE_3D, sliced = is3d || tex_layered(t);
    // Cube maps: z selects the face, each specified on its own
    const uint32_t face = t.target == GL_TEXTURE_CUBE_MAP ? z : kCubeFaces;
    if (define) comp_drop(t.serial, level, face);
    if (define && level == 0) {
        // Depth textures keep their depth for comparisons; colour images are stored as B8G8R8A8 or their blocks
        const abi::PipeFmt fmt = tex_pipe_fmt(t);
        const uint32_t dd = sliced ? d : face < kCubeFaces ? kCubeFaces : 1u;
        // A cube face of another size than the faces already in the chain is kept apart (cube incomplete)
        bool other = false;
        for (uint32_t f = 0; f < kCubeFaces && face < kCubeFaces; ++f) other |= f != face && (t.face_defined[f] & 1u);
        if (other && t.pipe_handle && (t.pipe_w != w || t.pipe_h != h || t.pipe_fmt != fmt)) {
            t.face_defined[face] = 0u;
            cube_update(t);
            if (comp_fmt(static_cast<GLint>(t.ifmt)) != abi::PipeFmt::kNone) return;
            const uint32_t dst = tex_image_store(t, 0u, w, h, 1u, face);
            if (dst && pixels) tex_upload(t, dst, 0u, 0u, x, y, w, h, img_w, format, type, pixels, use_pixel_store, 1u);
            return;
        }
        if (face < kCubeFaces) tex_image_drop(t.serial, 0u, face);
        uint32_t levels = 1;
        const bool mips = t.target != GL_TEXTURE_RECTANGLE;
        while (mips && ((w >> levels) || (h >> levels) || (is3d && (dd >> levels)))) ++levels;
        if (t.storage_levels) levels = t.storage_levels;
        else if (one_level_enough(t)) levels = 1;
        const uint32_t max_tex = g.pipe_caps.max_tex_size;
        if (max_tex && (w > max_tex || h > max_tex || dd > max_tex)) return;
        if (!t.pipe_handle || t.pipe_w != w || t.pipe_h != h || t.pipe_d != dd || t.pipe_fmt != fmt) {
            tex_pipe_free(t);
            const abi::PipeTexTarget tgt = pipe_target(t.target);
            abi::DrmReq r{};
            r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
            r.width = w, r.height = h, r.fmt = static_cast<uint32_t>(fmt);
            r.levels = levels, r.depth = dd, r.target = static_cast<uint32_t>(tgt);
            t.pipe_handle = gem_create(r);
            if (!t.pipe_handle) return set_err(GL_OUT_OF_MEMORY);
            t.pipe_levels = levels, t.pipe_fmt = fmt;
            t.pipe_w = w, t.pipe_h = h, t.pipe_d = dd;
            t.width = w, t.height = h, t.depth = dd;
            t.pipe_defined = 0u;
            for (uint32_t f = 0; f < kCubeFaces; ++f) t.face_defined[f] = 0u;
        }
        tex_mark_defined(t, face, 0u);
        tex_images_adopt(t);
    }
    uint32_t dst = t.pipe_handle, dst_level = level;
    // A cube face kept apart from the chain at level 0 (another size or format) is updated in its own image
    if (!define && level == 0 && face < kCubeFaces && !(tex_levels(t, face) & 1u)) {
        if (const TexImage* ti = tex_image_find(t.serial, 0u, face)) dst = ti->handle;
    }
    if (level > 0) {
        const uint32_t lw = t.width >> level ? t.width >> level : 1u, lh = t.height >> level ? t.height >> level : 1u;
        const uint32_t ld = tex_slices(t, t.depth, level);
        const bool same = w == lw && h == lh && (!sliced || d == ld);
        if (define && same && level < chain_levels(t)) tex_pipe_grow(t), dst = t.pipe_handle;
        const bool fits = t.pipe_handle && level < t.pipe_levels && same && !gpu::bc::block_bytes(t.pipe_fmt);
        if (define && fits) {
            tex_image_drop(t.serial, level, face);
            tex_mark_defined(t, face, level);
        } else if (define) {
            dst = tex_image_store(t, level, w, h, sliced ? d : 1u, face), dst_level = 0;
        } else if (const TexImage* ti = tex_image_find(t.serial, level, face)) {
            dst = ti->handle, dst_level = 0;
        } else if (!(tex_levels(t, face) >> level & 1u)) {
            return;
        }
    }
    // Separately stored cube faces are single images
    if (face < kCubeFaces && dst != t.pipe_handle) z = 0;
    if (!pixels || !dst || (dst == t.pipe_handle && level >= t.pipe_levels)) return;
    tex_upload(t, dst, dst_level, z, x, y, w, h, img_w, format, type, pixels, use_pixel_store, d);
}

// Storage of a multisampled texture, whose contents come from rendering
bool glsl_tex_image_ms(GlTexture& t, uint32_t w, uint32_t h, uint32_t d, uint32_t samples) {
    if (!ctx().glsl) return false;
    tex_pipe_free(t);
    t.pipe_levels = t.pipe_defined = 0u;
    t.width = t.pipe_w = w, t.height = t.pipe_h = h, t.depth = t.pipe_d = d, t.samples = samples;
    if (!w || !h || !d) return true;
    t.pipe_fmt = tex_pipe_fmt(t);
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled | abi::kTexUseTarget;
    r.width = w, r.height = h, r.depth = d, r.levels = 1u, r.pitch = samples;
    r.fmt = static_cast<uint32_t>(t.pipe_fmt), r.target = static_cast<uint32_t>(pipe_target(t.target));
    t.pipe_handle = gem_create(r);
    if (!t.pipe_handle) return t.width = t.height = t.depth = t.samples = 0u, false;
    t.pipe_levels = t.pipe_defined = 1u;
    return true;
}

bool tex_place(const GlTexture& t, uint32_t level, uint32_t face, TexPlace& o) {
    if (level < 32u && t.pipe_handle && tex_levels(t, face) >> level & 1u) {
        auto dim = [level](uint32_t v) { return v >> level ? v >> level : 1u; };
        return o = {t.pipe_handle, t.view_level + level, dim(t.width), dim(t.height), tex_slices(t, t.depth, level), t.pipe_fmt, false,
                    t.view_layer, tex_view_fmt(t)}, true;
    }
    o = {0u, 0u, 0u, 0u, 1u, tex_pipe_fmt(t), true, 0u, abi::PipeFmt::kNone};
    return (o.handle = glsl_tex_stored(t, level, face, o.w, o.h, o.d)) != 0u;
}

// Stores the colours of a shared image in RGBA order, the one in which other 32-bit formats see the bits GL defines
uint32_t rgba_copy(abi::DrmReq& r, uint32_t old) {
    const auto fmt = static_cast<abi::PipeFmt>(r.fmt) == kSrgbFmt ? abi::PipeFmt::kR8G8B8A8Srgb : abi::PipeFmt::kR8G8B8A8Unorm;
    r.fmt = static_cast<uint32_t>(fmt);
    const uint32_t h = gem_create(r);
    if (!h) return set_err(GL_OUT_OF_MEMORY), 0u;
    const bool is3d = r.target == static_cast<uint32_t>(abi::PipeTexTarget::k3D);
    for (uint32_t l = 0; l < r.levels; ++l) {
        const uint32_t w = r.width >> l ? r.width >> l : 1u, lh = r.height >> l ? r.height >> l : 1u;
        const uint32_t d = !is3d ? r.depth : r.depth >> l ? r.depth >> l : 1u;
        const int32_t rc[4] = {0, 0, static_cast<int32_t>(w), static_cast<int32_t>(lh)};
        const uint32_t clip[4] = {0u, 0u, w, lh};
        for (uint32_t z = 0; z < d; ++z)
            glsl_blit(h, l, old, l, rc, rc, clip, abi::kPipeBlitColor, false, z, z, abi::PipeFmt::kR8G8B8A8Unorm, kColorFmt);
    }
    return h;
}

bool shared_to_rgba(SharedImages& s) {
    const uint32_t old = s.handle, h = rgba_copy(s.req, old);
    if (!h) return false;
    gem_close(old);
    s.handle = h;
    DynArray<GlTexture>& v = ctx().textures;
    for (size_t i = 0; i < v.count; ++i) {
        GlTexture& t = v[i];
        if (!t.allocated || t.pipe_handle != old) continue;
        t.pipe_handle = h, t.pipe_fmt = t.pipe_fmt == kSrgbFmt ? abi::PipeFmt::kR8G8B8A8Srgb : abi::PipeFmt::kR8G8B8A8Unorm;
        tex_changed(t);
    }
    return true;
}

// Colours of a texture image units refer to; images stored apart from the chain follow
bool glsl_tex_to_rgba(GlTexture& t) {
    auto bgra = [](abi::PipeFmt f) { return f == kColorFmt || f == kSrgbFmt; };
    GlslState* st = S();
    if (!t.rgba || !bgra(t.pipe_fmt) || !t.pipe_handle) return true;
    if (t.shared) {
        for (SharedImages& s : st->shared)
            if (s.handle == t.pipe_handle) return shared_to_rgba(s);
        return false;
    }
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture;
    r.width = t.pipe_w, r.height = t.pipe_h, r.depth = t.pipe_d, r.levels = t.pipe_levels, r.pitch = t.samples;
    r.fmt = static_cast<uint32_t>(t.pipe_fmt), r.target = static_cast<uint32_t>(pipe_target(t.target));
    const uint32_t h = rgba_copy(r, t.pipe_handle);
    if (!h) return false;
    gem_close(t.pipe_handle);
    t.pipe_handle = h, t.pipe_fmt = static_cast<abi::PipeFmt>(r.fmt);
    for (TexImage& ti : st->tex_images) {
        if (ti.serial != t.serial || !bgra(ti.fmt)) continue;
        abi::DrmReq q{};
        q.flags = abi::kGemFlagTexture;
        q.width = ti.w, q.height = ti.h, q.depth = ti.d, q.levels = 1u;
        q.fmt = static_cast<uint32_t>(ti.fmt), q.target = static_cast<uint32_t>(ti.face < kCubeFaces ? abi::PipeTexTarget::k2D : pipe_target(t.target));
        if (const uint32_t n = rgba_copy(q, ti.handle)) gem_close(ti.handle), ti.handle = n, ti.fmt = static_cast<abi::PipeFmt>(q.fmt);
    }
    tex_changed(t);
    return true;
}

void glsl_tex_undefine(GlTexture& t, uint32_t level, uint32_t face) {
    if (!t.width) return;
    tex_resolve(t);
    if (face >= kCubeFaces) t.pipe_defined &= ~(1u << level);
    tex_image_drop(t.serial, level, face);
    comp_drop(t.serial, level, face);
    tex_changed(t);
}

bool glsl_tex_view(GlTexture& t, GlTexture& v, const ViewRange& r) {
    state_changed(kSgTexObj);
    Vec<SharedImages>& all = S()->shared;
    size_t i = 0;
    while (t.shared && i < all.size() && all[i].handle != t.pipe_handle) ++i;
    if (!t.shared) {
        SharedImages s{t.pipe_handle, 1u, {}};
        s.req.flags = abi::kGemFlagTexture, s.req.x = abi::kTexUseSampled | (t.samples ? abi::kTexUseTarget : 0u);
        s.req.width = t.pipe_w, s.req.height = t.pipe_h, s.req.depth = t.pipe_d;
        s.req.levels = t.pipe_levels, s.req.pitch = t.samples, s.req.fmt = static_cast<uint32_t>(t.pipe_fmt);
        s.req.target = static_cast<uint32_t>(pipe_target(t.target));
        i = all.size();
        if (!all.push(s)) return set_err(GL_OUT_OF_MEMORY), false;
        t.shared = true;
    }
    auto bgra = [](abi::PipeFmt f) { return raw_fmt(f) == kColorFmt; };
    abi::PipeFmt fmt = tex_pipe_fmt(v);
    if (bgra(t.pipe_fmt) && !bgra(fmt) && !shared_to_rgba(all[i])) return false;
    if (!bgra(t.pipe_fmt) && bgra(fmt)) fmt = fmt == kSrgbFmt ? abi::PipeFmt::kR8G8B8A8Srgb : abi::PipeFmt::kR8G8B8A8Unorm;
    ++all[i].users;
    auto dim = [&](uint32_t n) { return n >> r.level ? n >> r.level : 1u; };
    const bool is3d = t.target == GL_TEXTURE_3D;
    v.shared = true, v.pipe_handle = t.pipe_handle, v.pipe_fmt = fmt, v.samples = t.samples, v.fixed_samples = t.fixed_samples;
    v.width = v.pipe_w = dim(t.width), v.height = v.pipe_h = dim(t.height), v.depth = v.pipe_d = is3d ? dim(t.depth) : r.layers;
    v.view_level = t.view_level + r.level, v.view_layer = t.view_layer + r.layer;
    v.pipe_levels = r.levels, v.pipe_defined = r.levels < 32u ? (1u << r.levels) - 1u : ~0u;
    v.storage_levels = t.samples ? 0u : r.levels, v.imm_levels = t.imm_levels, v.immutable = true;
    for (uint32_t f = 0; f < kCubeFaces && v.target == GL_TEXTURE_CUBE_MAP; ++f) v.face_defined[f] = v.pipe_defined, v.face_ifmt[f] = v.ifmt;
    clamp_levels(v);
    comp_view(t, v, r);
    tex_changed(v);
    return true;
}

uint32_t glsl_tex_stored(const GlTexture& t, uint32_t level, uint32_t face, uint32_t& w, uint32_t& h, uint32_t& d) {
    if (!S()) return 0u;
    const TexImage* ti = tex_image_find(t.serial, level, face);
    if (!ti) return 0u;
    w = ti->w, h = ti->h, d = ti->d;
    return ti->handle;
}

// n client pixels to texels of t in the format zf, and these to the storage format sf through tmp where it differs
void store_texels(const GlTexture& t, abi::PipeFmt zf, abi::PipeFmt sf, GLenum format, GLenum type, const uint8_t* src,
                  uint32_t n, uint32_t* tmp, uint8_t* dst) {
    if (!depth_base(t.base_fmt)) {
        uint32_t* out = sf != zf ? tmp : reinterpret_cast<uint32_t*>(dst);
        if (fmt_is_int(zf)) px_texels_int(format, type, src, n, t.base_fmt, zf, out);
        else if (fmt_wide(zf)) px_texels_float(format, type, src, n, t.base_fmt, zf, out);
        else px_texels(format, type, src, n, t.base_fmt, false, out);
        if (sf != zf) narrow_texels(zf, sf, out, n, dst);
        return;
    }
    const size_t bpp = px_bytes(format, type);
    const uint32_t words = fmt_words(zf);
    for (uint32_t c = 0; c < n; ++c) {
        DsTexel px{};
        if (format == GL_DEPTH_STENCIL) {
            px = px_unpack_ds(type, src + c * bpp);
            if (t.base_fmt != GL_DEPTH_STENCIL) px.s = 0u;
        } else if (format == GL_STENCIL_INDEX) {
            px.s = px_unpack_stencil(type, src + c * bpp);
        } else {
            float v[4];
            px_unpack(format, type, src + c * bpp, v);
            px.z = v[0] > 0.0f ? (v[0] < 1.0f ? v[0] : 1.0f) : 0.0f;
        }
        ds_store(zf, reinterpret_cast<uint32_t*>(dst) + size_t{c} * words, px);
    }
}

// Texel rows of an image into (level, layer z) of pipe texture dst through kTexWrite chunks
void tex_upload(const GlTexture& t, uint32_t dst, uint32_t dst_level, uint32_t z, uint32_t x, uint32_t y, uint32_t w,
                uint32_t h, uint32_t img_w, GLenum format, GLenum type, const void* pixels, bool use_pixel_store,
                uint32_t d) {
    GlContext& g = ctx();
    const bool is3d = tex_stacked(t);
    const auto* src8 = reinterpret_cast<const uint8_t*>(pixels);
    const size_t src_bpp = px_bytes(format, type);
    const size_t row_px = (use_pixel_store && g.unpack_row_len > 0u) ? g.unpack_row_len : img_w;
    const size_t align = (use_pixel_store && g.unpack_align > 0u) ? g.unpack_align : 1u;
    const size_t row_stride = ((row_px * src_bpp) + align - 1u) & ~(align - 1u);
    const size_t skip_x = use_pixel_store ? g.unpack_skip_px : 0u;
    const size_t skip_y = use_pixel_store ? g.unpack_skip_rows : 0u;
    // Images of a 3D upload follow each other at GL_UNPACK_IMAGE_HEIGHT rows (GL 2.1 section 3.8.1)
    const size_t img_rows = use_pixel_store && is3d && g.unpack_img_height ? g.unpack_img_height : h;
    const size_t skip_img = use_pixel_store && is3d ? g.unpack_skip_imgs : 0u;
    // Rows (or row pieces) per kTexWrite chunk; uploads beyond one command stream go out in bulk
    const abi::PipeFmt zf = image_fmt(t.base_fmt, t.ifmt);
    const abi::PipeFmt sf = dst == t.pipe_handle ? t.pipe_fmt : tex_pipe_fmt(t);
    if (dst == t.pipe_handle) dst_level += t.view_level, z += t.view_layer;
    const uint32_t tb = texel_bytes(sf), row_bytes = w * tb;
    const bool plain_u8 = !depth_base(t.base_fmt) && px_plain() && !hw_fixed(g) && type == GL_UNSIGNED_BYTE;
    const bool direct_copy = plain_u8 &&
        ((sf == abi::PipeFmt::kR8Unorm && (format == GL_RED || format == GL_LUMINANCE)) ||
         (sf == abi::PipeFmt::kR8G8Unorm && format == GL_RG) ||
         (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ &&
          (((sf == abi::PipeFmt::kR8G8B8A8Unorm || sf == abi::PipeFmt::kR8G8B8A8Srgb) &&
            format == GL_RGBA && t.base_fmt == GL_RGBA) ||
           ((sf == kColorFmt || sf == kSrgbFmt) && format == GL_BGRA && t.base_fmt == GL_RGBA))));
    Vec<uint32_t> texels; // a row before its components are dropped
    if (!direct_copy && sf != zf && !texels.resize(size_t{w} * fmt_words(zf))) return set_err(GL_OUT_OF_MEMORY);
    const uint64_t total = uint64_t{row_bytes} * h * d;
    Bulk bk(total);
    const bool bulk = total > kCsPayload && row_bytes <= kMaxCmdPayload && bk.ready();
    const uint32_t room = bulk ? kMaxCmdPayload : payload_room(uint64_t{row_bytes} * h);
    const uint32_t rows = row_bytes <= room ? room / row_bytes : 0u;
    const uint32_t span = rows ? w : room / tb;
    for (uint32_t i = 0; i < d; ++i) {
        const uint8_t* img = src8 + (skip_img + i) * img_rows * row_stride;
        for (uint32_t r0 = 0; r0 < h; r0 += rows ? rows : 1u) {
            const uint32_t nr = rows ? (h - r0 < rows ? h - r0 : rows) : 1u;
            for (uint32_t c0 = 0; c0 < w; c0 += span) {
                const uint32_t nc = w - c0 < span ? w - c0 : span;
                // Texels convert straight into the command stream
                const uint32_t a[7] = {dst, dst_level, z + i, x + c0, y + r0, nc, nr};
                auto* buf = reinterpret_cast<uint32_t*>(bulk ? bk.push(GpuCmdOp::kTexWrite, a, 7, nr * nc * tb)
                                                             : push_payload(GpuCmdOp::kTexWrite, a, 7, nr * nc * tb));
                if (!buf) return set_err(GL_OUT_OF_MEMORY);
                if (direct_copy) {
                    const size_t chunk_row = size_t{nc} * tb;
                    const uint8_t* sp = img + (skip_y + r0) * row_stride + (skip_x + c0) * src_bpp;
                    auto* dp = reinterpret_cast<uint8_t*>(buf);
                    if (row_stride == chunk_row) {
                        __builtin_memcpy(dp, sp, size_t{nr} * chunk_row);
                    } else {
                        for (uint32_t r = 0; r < nr; ++r)
                            __builtin_memcpy(dp + size_t{r} * chunk_row, sp + size_t{r} * row_stride, chunk_row);
                    }
                    continue;
                }
                for (uint32_t r = 0; r < nr; ++r)
                    store_texels(t, zf, sf, format, type, img + (skip_y + r0 + r) * row_stride + (skip_x + c0) * src_bpp, nc,
                                 texels.data(), reinterpret_cast<uint8_t*>(buf) + size_t{r} * nc * tb);
            }
        }
    }
}

// Pixel rectangle fragments through the program's fragment stage (GL 2.1 sections 3.6.5, 3.7, 3.11): a
// window-space quad whose varyings carry the raster position's associated data; DrawPixels colours come
// from the image in place of the primary colour, a bitmap discards where it has no bit set
bool pix_fill(ProgObj& src, PixDraw kind, ProgObj& p) {
    namespace SH = gpu::shader;
    sl::Program& prg = p.prg;
    const uint32_t fslots = src.prg.uniform_vec4s[1];
    bool ok = copy_module(src.prg.fs, prg.fs);
    for (const sl::SamplerUnit& su : src.prg.samplers) ok = ok && prg.samplers.push(su);
    for (uint8_t u : src.units) ok = ok && p.units.push(u);
    const uint8_t img = static_cast<uint8_t>(prg.samplers.size());
    sl::SamplerUnit isu;
    isu.target = SH::TexTarget::k2D, isu.stages = 2, isu.unit[1] = img;
    ok = ok && img < kMaxUnits && prg.samplers.push(isu) && p.units.push(kPixImageUnit);
    // Image coordinates in the varying after the fragment stage's own
    uint8_t vary = 0;
    for (const SH::Io& in : prg.fs.inputs)
        if (in.sem == SH::Sem::kGeneric && in.index + 1u > vary) vary = static_cast<uint8_t>(in.index + 1u);
    SH::Module& vs = prg.vs;
    vs.stage = SH::Stage::kVertex;
    const uint32_t pos = vs.input(SH::Sem::kGeneric, 0), tc = vs.input(SH::Sem::kGeneric, 1);
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kPosition)), SH::isrc(pos));
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kGeneric, vary)), SH::isrc(tc));
    for (const SH::Io& in : prg.fs.inputs) {
        uint32_t slot = ~0u;
        if (in.sem == SH::Sem::kColor && in.index < 2) slot = in.index;
        else if (in.sem == SH::Sem::kFog) slot = 2;
        else if (in.sem == SH::Sem::kTexCoord && in.index < kMaxTexCoords) slot = 3u + in.index;
        else if (in.sem != SH::Sem::kGeneric) continue;
        const uint32_t o = vs.output(in.sem, in.index);
        vs.emit(SH::Op::kMov, SH::odst(o), slot == ~0u ? SH::msrc(vs.imm_f(0, 0, 0, 0)) : SH::csrc(0, slot));
    }
    vs.cbuf(0, kPixRasterSlots);
    // Image sample first; the primary colour reads it, or a bitmap kills unset pixels
    SH::Module& fs = prg.fs;
    const size_t head = fs.code.size();
    const uint32_t t = fs.temp(), tin = fs.input(SH::Sem::kGeneric, vary);
    fs.sampler(img, SH::TexTarget::k2D);
    SH::Inst& tex = fs.emit(SH::Op::kTex, SH::rdst(t), SH::isrc(tin));
    tex.unit = img, tex.target = SH::TexTarget::k2D;
    if (kind == PixDraw::kBitmap) {
        const uint32_t k = fs.temp();
        fs.emit(SH::Op::kSlt, SH::rdst(k, 1), SH::rsrc(t, SH::swz(3, 3, 3, 3)), SH::msrc(fs.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
        fs.emit(SH::Op::kKill, SH::Dst{}, SH::rsrc(k));
    }
    uint32_t col = ~0u;
    for (uint32_t i = 0; i < fs.inputs.size(); ++i)
        if (fs.inputs[i].sem == SH::Sem::kColor && fs.inputs[i].index == 0) col = i;
    Vec<SH::Inst> code;
    for (size_t i = head; i < fs.code.size(); ++i) ok = ok && code.push(fs.code[i]);
    for (size_t i = 0; i < head; ++i) {
        SH::Inst in = fs.code[i];
        if (kind == PixDraw::kColor)
            for (SH::Src& sr : in.src)
                if (sr.file == SH::File::kInput && sr.index == col && sr.rel == SH::kNoRel) sr.file = SH::File::kTemp, sr.index = t;
        ok = ok && code.push(in);
    }
    fs.code = static_cast<Vec<SH::Inst>&&>(code);
    // Window quad attributes as pix_rect binds them
    ok = ok && prg.strings.append("pos\0tc\0", 7);
    sl::Attribute a;
    a.type = sl::GlType::kVec4, a.name = 0, a.location = 0;
    ok = ok && prg.attribs.push(a);
    a.type = sl::GlType::kVec2, a.name = 4, a.location = 1;
    ok = ok && prg.attribs.push(a);
    prg.uniform_vec4s[0] = kPixRasterSlots, prg.uniform_vec4s[1] = fslots;
    prg.sbuf_size[1] = src.prg.sbuf_size[1], prg.image_size[1] = src.prg.image_size[1], prg.tex_samples[1] = src.prg.tex_samples[1];
    ok = ok && !vs.failed() && !fs.failed() && SH::validate(vs) && SH::validate(fs) &&
         prg.defaults[0].resize(size_t{kPixRasterSlots} * 4u) && vec_copy(prg.defaults[1], src.prg.defaults[1]) &&
         p.cb[0].resize(size_t{kPixRasterSlots} * 4u) && vec_copy(p.cb[1], src.cb[1]);
    p.user_fs = true, p.blk_src = src.blk_src ? src.blk_src : &src;
    return ok;
}

ProgObj* pix_variant(ProgObj& src, PixDraw kind) {
    GlslState* st = S();
    for (const PixVariant& v : st->pix_var)
        if (v.src == &src && v.kind == static_cast<uint32_t>(kind)) return v.prog;
    ProgObj* p = make_program([&](ProgObj& made) { return pix_fill(src, kind, made); });
    if (!p) return nullptr;
    if (!st->pix_var.push(PixVariant{&src, static_cast<uint32_t>(kind), p})) {
        release_link(*p);
        gpu::destroy(p);
        return set_err(GL_OUT_OF_MEMORY), nullptr;
    }
    return p;
}

// The source program's constants plus the raster position's data
void pix_variant_constants(ProgObj& src, ProgObj& p) {
    const GlContext& g = ctx();
    update_builtins(src);
    for (uint32_t i = 0; i < src.cb[1].size() && i < p.cb[1].size(); ++i) p.cb[1][i] = src.cb[1][i];
    ++p.cb_gen[1], p.sg_stale = kSgAll;
    float v[kPixRasterSlots * 4] = {};
    cpy4(v, g.raster_color), cpy4(v + 4, g.raster_color2), v[8] = g.raster_dist;
    for (uint32_t u = 0; u < kMaxTexCoords; ++u) cpy4(v + 12 + u * 4, g.raster_tex[u]);
    for (uint32_t i = 0; i < kPixRasterSlots * 4; ++i) p.cb[0][i] = fbits(v[i]);
    ++p.cb_gen[0];
}

uint32_t image_tex(abi::PipeFmt fmt, uint32_t w, uint32_t h, const uint32_t* texels, uint32_t stride, uint32_t tw, uint32_t th) {
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    r.width = tw, r.height = th;
    r.fmt = static_cast<uint32_t>(fmt);
    r.levels = 1, r.depth = 1, r.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
    const uint32_t tex = gem_create(r);
    if (!tex) return 0u;
    // Rows per kTexWrite chunk, or pieces of one row
    const uint32_t words = fmt_words(fmt), row_bytes = w * words * 4u, room = payload_room(uint64_t{row_bytes} * h);
    const uint32_t fit = row_bytes <= room ? (stride == w ? room / row_bytes : 1u) : 0u, span = fit ? w : room / (words * 4u);
    for (uint32_t r0 = 0; r0 < h; r0 += fit ? fit : 1u) {
        const uint32_t nr = fit ? (h - r0 < fit ? h - r0 : fit) : 1u;
        for (uint32_t c0 = 0; c0 < w; c0 += span) {
            const uint32_t nc = w - c0 < span ? w - c0 : span;
            const uint32_t a[7] = {tex, 0, 0, c0, r0, nc, nr};
            push_data(GpuCmdOp::kTexWrite, a, 7, texels + (size_t{r0} * stride + c0) * words, nr * nc * words * 4u);
        }
    }
    return tex;
}

bool glsl_draw_image(PixDraw kind, const uint32_t* texels, uint32_t w, uint32_t h, float x0, float y0, float x1,
                     float y1, abi::PipeFmt fmt) {
    GlContext& g = ctx();
    if (!g.glsl || !w || !h) return true;
    glsl_imm_flush();
    S()->points = 0;
    if (hw_fixed(g)) {
        const ProgObj* units = ff_resolve_program();
        return units && fixed_draw_image(kind, texels, w, h, x0, y0, x1, y1, unit_bases(*units));
    }
    // Colour fragments pass texturing, fog and the alpha test of the fixed-function pipe (GL 2.1 section 3.6.5)
    const bool colour = kind == PixDraw::kColor || kind == PixDraw::kBitmap;
    const bool zdraw = kind == PixDraw::kDepth || kind == PixDraw::kDepthDirect;
    const bool zfloat = fmt == abi::PipeFmt::kR32Float;
    ProgObj* user = colour && (glsl_active() || arb_active()) ? active_prog() : nullptr;
    if (user && !user->user_fs) user = nullptr;
    bool ff = colour && !user;
    ProgObj* p = ff ? ff_resolve_program(kind == PixDraw::kColor ? 1u : 2u) : nullptr;
    if (user) {
        ff = true; // no "col" uniform
        if (!(p = pix_variant(*user, kind))) return false;
        refresh_textures(*p);
        pix_variant_constants(*user, *p);
    } else if (p) {
        refresh_textures(*p);
        Vec<char> name;
        for (uint32_t u = 0; u < fixed_units(g); ++u) {
            name.clear(), sb_add(name, "ff_pix_tc"), sb_add_u(name, u), name.push(0);
            if (!name.failed()) pix_uniform(*p, name.data(), g.raster_tex[u], 4);
        }
        pix_uniform(*p, "ff_pix_fog", &g.raster_dist, 1);
        pix_uniform(*p, "ff_pix_col", g.raster_color, 4);
    } else {
        ff = false;
        p = pix_program(zfloat ? kPixDepthFloat : static_cast<uint32_t>(kind == PixDraw::kRaw ? PixDraw::kColor
                                                                         : zdraw             ? PixDraw::kDepth : kind));
    }
    if (!p) return false;
    const uint32_t tex = image_tex(fmt, w, h, texels, w, w, h);
    if (!tex) return false;
    const float z = g.raster_pos[2];
    switch (kind) {
    case PixDraw::kColor:
    case PixDraw::kRaw:
        emit_fragment_ops(kind == PixDraw::kRaw);
        pix_rect(*p, tex, x0, y0, x1, y1, z);
        break;
    case PixDraw::kDepth:
    case PixDraw::kBitmap:
    case PixDraw::kDepthDirect:
        if (!ff) pix_uniform(*p, "col", g.raster_color, 4);
        emit_fragment_ops(kind == PixDraw::kDepthDirect);
        if (kind == PixDraw::kDepthDirect) pix_depth_state();
        pix_rect(*p, tex, x0, y0, x1, y1, z);
        break;
    case PixDraw::kStencil:
        emit_fragment_ops();
        for (uint32_t bit = 0; bit <= 8u; ++bit) {
            const float b = bit ? static_cast<float>(1u << (bit - 1u)) : 0.0f;
            pix_uniform(*p, "bit", &b, 1);
            pix_stencil_state(bit ? 0xffu : 0u, bit ? 1u << (bit - 1u) : 0xffu);
            if (bit == 1u) query_pause(true); // the rectangle counts once
            pix_rect(*p, tex, x0, y0, x1, y1, z);
        }
        query_pause(false);
        break;
    }
    gem_close(tex);
    // The handle may come back for the next object: its binding must be sent again
    drop_key(kKeyTex + kMaxUnits + pix_image_slot(*p));
    return true;
}

void glsl_tex_delete(GlTexture& t) {
    state_changed(kSgTexObj);
    if (!ctx().glsl) return;
    comp_drop_all(t.serial);
    tex_pipe_free(t);
    Vec<TexImage>& v = S()->tex_images;
    for (size_t i = 0; i < v.size();)
        if (v[i].serial == t.serial) gem_close(v[i].handle), tex_image_remove(i);
        else ++i;
}

bool glsl_buffer_reserve(uint32_t id) {
    GlslState* st = S();
    const GlBuffer* b = find_buf(ctx(), id);
    Mirror* mp = st && b ? st->mirrors.find(id) : nullptr;
    if (!mp) return true;
    Mirror& m = *mp;
    const uint32_t bytes = static_cast<uint32_t>(b->size);
    if (m.handle && m.bytes >= bytes) return true;
    release_mirror(m);
    m.handle = gem_buffer(bytes), m.bytes = m.handle ? bytes : 0u, m.dirty = true;
    return m.handle != 0u;
}

void glsl_buffer_refresh(uint32_t id, size_t at, size_t n) {
    GlslState* st = S();
    const GlBuffer* b = find_buf(ctx(), id);
    Mirror* m = st && b && b->seen ? st->mirrors.find(id) : nullptr;
    if (!m) return; // the first use uploads all of it
    if (m->dirty || !m->handle) return void(m->gen = ++st->buf_seq);
    size_t end = n < b->size - (at < b->size ? at : b->size) ? at + n : b->size;
    const size_t map_end = b->map_off + b->map_len;
    end = end < map_end ? end : map_end;
    constexpr size_t kBlock = 64;
    auto same = [&](size_t p) {
        const size_t k = end - p < kBlock ? end - p : kBlock;
        return !__builtin_memcmp(b->ptr + p, b->seen + p, k);
    };
    for (size_t p = (at > b->map_off ? at : b->map_off) & ~(kBlock - 1u); p < end; p += kBlock) {
        if (same(p)) continue;
        const size_t from = p;
        while (p < end && !same(p)) p += kBlock;
        const size_t k = (p < end ? p : end) - from;
        __builtin_memcpy(b->seen + from, b->ptr + from, k); // the client may go on writing
        buf_write(m->handle, static_cast<uint32_t>(from), b->seen + from, static_cast<uint32_t>(k));
        m->gen = ++st->buf_seq;
    }
}

void glsl_maps_sync() {
    if (ctx().persistent_maps)
        ctx().buffers.each([](uint32_t id, GlBuffer& b) { if (b.mapped && !b.locked()) glsl_buffer_sync(id); });
}

void glsl_buffer_changed(uint32_t id, size_t at, size_t n) {
    GlslState* st = S();
    Mirror* mp = st ? st->mirrors.ensure(id) : nullptr;
    if (!mp) return;
    Mirror& m = *mp;
    const GlBuffer* b = find_buf(ctx(), id);
    const bool texels = b && b->texels;
    if (ctx().imm_pending && (texels || ubo_is_bound(id))) glsl_imm_flush(); // collected vertices read the old contents
    if (texels) state_changed(kSgTex); // the copy may move
    const size_t size = b ? b->size : 0u;
    constexpr size_t kAlign = 16;
    if (at < size && n < size - at) {
        const size_t lo = at & ~(kAlign - 1u), hi = (at + n + kAlign - 1u) & ~(kAlign - 1u);
        if (!m.dirty && !m.parts.add(lo, hi < size ? hi : size)) m.dirty = true;
    } else if (at && at < size) {
        if (!m.dirty && !m.parts.add(at & ~(kAlign - 1u), size)) m.dirty = true;
    } else {
        m.dirty = true;
    }
    m.gpu = false, m.gen = ++st->buf_seq;
}


bool buf_read(uint32_t handle, uint8_t* out, size_t size) {
    GlContext& g = ctx();
    sync_finish(); // the server would block on the GPU
    constexpr uint32_t kOff = 128u;
    (void)shm_reserve(kOff + size < kMaxReadBytes ? kOff + size : kMaxReadBytes); // smaller parts otherwise
    const size_t cap = g.shm_bytes - kOff;
    for (size_t pos = 0; pos < size;) {
        const size_t n = size - pos < cap ? size - pos : cap;
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kBufRead);
        r.handle = handle, r.x = static_cast<uint32_t>(pos), r.width = static_cast<uint32_t>(n);
        r.cs_shm_id = static_cast<uint32_t>(g.shm_id), r.cs_shm_off = kOff;
        abi::DrmResp resp{};
        if (!drm_call(r, &resp)) return false;
        __builtin_memcpy(out + pos, g.shm_buf + kOff, n);
        pos += n;
    }
    return true;
}

// Runs the vertex stage for one point on the GPU, where its textures are, and reads the captured outputs back
bool raster_vertex_gpu(ProgObj& p, const float pos[4], RasterVertex& out) {
    GlContext& g = ctx();
    GlslState* st = S();
    const auto& io = raster_vs(p.prg).outputs; // as the probe binds
    const uint32_t no = static_cast<uint32_t>(io.size()), stride = no * 16u;
    if (!(g.pipe_caps.features & abi::kPipeFeatStreamOut) || !g.ready || no > abi::kPipeMaxStreamDecls ||
        (g.bound_fbo && g.dfb.status != GL_FRAMEBUFFER_COMPLETE))
        return false;
    glsl_imm_flush();
    if (st->probe_bytes < stride) {
        gem_close(st->probe_h);
        st->probe_h = gem_buffer(stride), st->probe_bytes = st->probe_h ? stride : 0u;
    }
    Vec<uint32_t> w;
    Vec<float> v;
    if (!st->probe_h || !w.resize(7u + no * 3u) || !v.resize(no * 4u)) return false;

    const uint32_t points = st->points;
    const bool quads = st->quads;
    st->cap_pass = CapPass::kProbe, st->points = point_faces(GL_POINTS), st->quads = false;
    emit_program_state(p);
    hdr(w.data(), GpuCmdOp::kPipeSetStreamOut, static_cast<uint32_t>(w.size()));
    w[1] = 1, w[2] = no, w[3] = st->probe_h, w[4] = 0, w[5] = w[6] = stride;
    for (uint32_t i = 0; i < no; ++i) {
        w[7 + i * 3] = static_cast<uint32_t>(io[i].sem) | uint32_t{io[i].index} << 8;
        w[8 + i * 3] = 4u << 8, w[9 + i * 3] = i * 16u;
    }
    push_words(w.data(), static_cast<uint32_t>(w.size()));

    auto& jn = st->joined;
    jn.v.clear(), jn.idx.clear(), jn.nlocs = 0;
    bool ok = true;
    auto put = [&](const AttrIn& in) {
        if (jn.nlocs == kMaxAttribs) return;
        float a[4];
        Src s;
        if (in.input) attr_source(in, s, a, false);
        else cpy4(a, pos);
        jn.locs[jn.nlocs++] = static_cast<uint8_t>(in.input);
        ok = ok && jn.v.append(a, 4);
    };
    each_input(p.prg, put);
    if (!jn.nlocs) put(AttrIn{0, 0, true, false});
    jn.prog = &p, jn.prim = abi::PipePrim::kPoints, jn.native = true, jn.n = ok ? 1u : 0u;
    query_pause(true);
    imm_draw(nullptr);
    query_pause(false);
    record_end(true);
    st->cap_pass = CapPass::kBoth, st->points = points, st->quads = quads;
    if (!ok || !buf_read(st->probe_h, reinterpret_cast<uint8_t*>(v.data()), stride)) return false;
    for (uint32_t i = 0; i < no; ++i) raster_output(io[i], v.data() + i * 4u, out);
    return true;
}


void glsl_buffer_sync(uint32_t id) {
    GlslState* st = S();
    Mirror* m = st ? st->mirrors.find(id) : nullptr;
    if (!m || !m->gpu) return;
    GlContext& g = ctx();
    const uint32_t h = m->handle;
    GlBuffer* b = find_buf(g, id);
    m->gpu = false;
    if (!b || !b->ptr) return;
    Vec<uint8_t> now;
    if (!(b->seen ? now.resize(b->size) && buf_read(h, now.data(), b->size) : buf_read(h, b->ptr, b->size))) return set_err(GL_OUT_OF_MEMORY);
    // Around what the GPU wrote the client may have written through its mapping
    for (size_t i = 0; i < now.size(); ++i)
        if (now[i] != b->seen[i]) b->ptr[i] = b->seen[i] = now[i];
}

const sl::Program* glsl_program(GLuint name, Vec<uint32_t>** block_bind, bool* linked) {
    ProgObj* p = program(name);
    if (p && linked) *linked = p->linked;
    if (p && block_bind) *block_bind = &p->block_bind;
    return p ? &p->prg : nullptr;
}

void glsl_programs_used(GLuint (&prog)[kGlStages]) {
    for (GLuint& p : prog) p = 0u;
    if (S()->cur_name) prog[0] = S()->cur_name;
    else pipeline_stages(prog);
}

uint32_t glsl_capture_stream(uint32_t buffer) {
    for (const sl::CaptureDecl& d : S()->cur->prg.capture_decls)
        if (d.buffer == buffer) return d.stream;
    return 0u;
}

uint32_t glsl_capture_buffers() {
    if (!glsl_active()) return 0u;
    uint32_t mask = 0;
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i)
        if (S()->cur->prg.capture_stride[i]) mask |= 1u << i;
    return mask;
}

void glsl_buffer_deleted(uint32_t id) {
    GlslState* st = S();
    Mirror* m = st ? st->mirrors.find(id) : nullptr;
    if (!m) return;
    release_mirror(*m), m->parts.release();
    *m = {};
    m->gen = ++st->buf_seq;
}

// kPipeBlitRegion in surface coordinates (pipe::Blit)
void glsl_blit(uint32_t dst, uint32_t dst_level, uint32_t src, uint32_t src_level, const int32_t d[4], const int32_t s[4],
               const uint32_t clip[4], uint32_t mask, bool linear, uint32_t dst_layer, uint32_t src_layer,
               abi::PipeFmt dst_fmt, abi::PipeFmt src_fmt) {
    if (!ctx().glsl) return;
    const uint32_t n = dst_fmt != abi::PipeFmt::kNone || src_fmt != abi::PipeFmt::kNone ? 23u : 21u;
    uint32_t w[23];
    hdr(w, GpuCmdOp::kPipeBlitRegion, n);
    w[1] = dst, w[2] = dst_level, w[3] = dst_layer, w[4] = src, w[5] = src_level, w[6] = src_layer;
    for (int i = 0; i < 4; ++i)
        w[7 + i] = static_cast<uint32_t>(d[i]), w[11 + i] = static_cast<uint32_t>(s[i]), w[15 + i] = clip[i];
    w[19] = mask;
    w[20] = static_cast<uint32_t>(linear ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest);
    w[21] = static_cast<uint32_t>(dst_fmt), w[22] = static_cast<uint32_t>(src_fmt);
    push_words(w, n);
}

void glsl_comp_load(GlTexture& t, const GlCompImage& im) {
    const uint32_t l = im.level;
    if (!t.pipe_handle || l >= t.pipe_levels || im.ifmt != t.ifmt || im.w != (t.pipe_w >> l ? t.pipe_w >> l : 1u) ||
        im.h != (t.pipe_h >> l ? t.pipe_h >> l : 1u) || im.d != tex_slices(t, t.pipe_d, l))
        return;
    tex_image_drop(t.serial, l, im.face);
    tex_mark_defined(t, im.face, l);
    for (uint32_t z = 0; z < im.d; ++z) glsl_comp_upload(t, comp_layer(im, z), 0u, 0u, im.w, im.h);
}

// Block rows in kTexWrite chunks, split where a row exceeds one command
void glsl_comp_upload(const GlTexture& t, const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    const uint32_t layer = im.face < kCubeFaces ? im.face : im.z;
    if (!t.pipe_handle || !(tex_levels(t, im.face) >> im.level & 1u)) return;
    // Decoded where the pipe lacks the format: the region only
    if (t.pipe_fmt != im.fmt) {
        DynArray<uint32_t> px{};
        const bool half = t.pipe_fmt == abi::PipeFmt::kR16G16B16A16Float;
        if (half ? comp_decode_half(im, x, y, w, h, px) : comp_decode(im, x, y, w, h, px))
            with_packed_transfer([&] {
                tex_upload(t, t.pipe_handle, im.level, layer, x, y, w, h, w, half ? GL_RGBA : GL_BGRA, half ? GL_HALF_FLOAT : GL_UNSIGNED_BYTE,
                           px.data, false, 1u);
            });
        return px.release();
    }
    const uint32_t bb = gpu::bc::block_bytes(im.fmt), stride = (im.w + 3u) / 4u * bb;
    glsl_tex_write(t.pipe_handle, t.view_level + im.level, t.view_layer + layer, x, y, w, h, bb, 4u, im.blocks + size_t{y / 4u} * stride + size_t{x / 4u} * bb, stride);
}

void glsl_tex_write(uint32_t dst, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t bytes,
                    uint32_t dim, const uint8_t* src, size_t stride) {
    const uint32_t bw = (w + dim - 1u) / dim, bh = (h + dim - 1u) / dim, room = payload_room(uint64_t{bw} * bh * bytes);
    const uint32_t cols = room / bytes < bw ? room / bytes : bw, rows = cols < bw ? 1u : room / (bw * bytes);
    for (uint32_t r = 0; r < bh; r += rows)
        for (uint32_t c = 0; c < bw; c += cols) {
            const uint32_t nr = bh - r < rows ? bh - r : rows, nc = bw - c < cols ? bw - c : cols;
            const uint32_t tw = w - c * dim < nc * dim ? w - c * dim : nc * dim, th = h - r * dim < nr * dim ? h - r * dim : nr * dim;
            const uint32_t a[7] = {dst, level, layer, x + c * dim, y + r * dim, tw, th};
            uint8_t* d = push_payload(GpuCmdOp::kTexWrite, a, 7, nr * nc * bytes);
            for (uint32_t i = 0; i < nr; ++i)
                __builtin_memcpy(d + size_t{i} * nc * bytes, src + (size_t{r} + i) * stride + size_t{c} * bytes, nc * bytes);
        }
}

void glsl_texel(const GlTexture& t, GLenum ifmt, abi::PipeFmt fmt, GLenum format, GLenum type, const void* src, uint32_t out[4]) {
    uint32_t tmp[4] = {};
    store_texels(t, image_fmt(t.base_fmt, ifmt), fmt, format, type, static_cast<const uint8_t*>(src), 1u, tmp, reinterpret_cast<uint8_t*>(out));
}

void glsl_clear_rect(uint32_t handle, uint32_t level, uint32_t layer, abi::PipeFmt fmt, const uint32_t r[4], const uint32_t texel[4]) {
    const bool zs = fmt_is_ds(fmt);
    uint32_t w[10];
    hdr(w, GpuCmdOp::kPipeSetTargets, zs ? 5 : 9);
    w[1] = zs ? 0u : 1u, w[2] = zs ? handle : abi::kPipeNone, w[3] = zs ? level : 0u, w[4] = zs ? layer : 0u;
    w[5] = handle, w[6] = level, w[7] = layer, w[8] = static_cast<uint32_t>(raw_bits_fmt(texel_bytes(fmt)));
    emit(key_of(GpuCmdOp::kPipeSetTargets), w, zs ? 5u : 9u);
    hdr(w, GpuCmdOp::kPipeSetScissor, 6);
    w[1] = 1u, w[2] = r[0], w[3] = r[1], w[4] = r[2], w[5] = r[3];
    emit(key_of(GpuCmdOp::kPipeSetScissor), w, 6);
    const DsTexel d = zs ? ds_load(fmt, texel) : DsTexel{};
    hdr(w, GpuCmdOp::kPipeClear, 8);
    w[1] = abi::kPipeClearNoMasks | (zs ? abi::kPipeClearDepth | abi::kPipeClearStencil : abi::kPipeClearColor);
    raw_comps(texel_bytes(fmt), texel, w + 2);
    w[6] = fbits(static_cast<float>(d.z)), w[7] = d.s;
    push_words(w, 8);
}

// Mip chain of the typed copy, each level a linear 2:1 reduction of the one above (2x2 box filter).
void glsl_tex_gen_mips(GlTexture& t) {
    state_changed(kSgTexObj);
    if (t.max_level != 0) tex_pipe_grow(t);
    // The colour blit reduces 1D and 2D colour images, each cube map face and array layer
    const bool cube = t.target == GL_TEXTURE_CUBE_MAP;
    // Depth images reduce depth alone with the linear filter, like Mesa's util_gen_mipmap; stencil does not filter
    const bool zs = fmt_is_ds(t.pipe_fmt), index = t.base_fmt == GL_STENCIL_INDEX;
    // 3D textures and other storage reduce on the CPU through float images
    if (t.target == GL_TEXTURE_3D || (!zs && !fmt_can(t.pipe_fmt, abi::kFmtCapRender | abi::kFmtCapFilter))) return tex_gen_mips_cpu(t);
    // Levels base + 1 .. q from the base level (GL 2.1 section 3.8.8)
    const uint32_t base = t.base_level > 0 ? static_cast<uint32_t>(t.base_level) : 0u;
    const uint32_t q = t.max_level >= 0 && static_cast<uint32_t>(t.max_level) + 1u < t.pipe_levels
                     ? static_cast<uint32_t>(t.max_level) + 1u : t.pipe_levels;
    const abi::PipeFmt own = tex_view_fmt(t);
    const uint32_t vl = t.view_level, vf = t.view_layer;
    for (uint32_t f = 0; f < (cube ? kCubeFaces : tex_layered(t) ? t.pipe_d : 1u); ++f)
        for (uint32_t l = base + 1u; l < q; ++l) {
            const uint32_t sw = t.width >> (l - 1) ? t.width >> (l - 1) : 1u;
            const uint32_t sh = t.height >> (l - 1) ? t.height >> (l - 1) : 1u;
            const uint32_t dw = sw > 1u ? sw / 2u : 1u, dh = sh > 1u ? sh / 2u : 1u;
            if (zs) {
                const int32_t d[4] = {0, 0, static_cast<int32_t>(dw), static_cast<int32_t>(dh)};
                const int32_t s[4] = {0, 0, static_cast<int32_t>(sw), static_cast<int32_t>(sh)};
                const uint32_t clip[4] = {0u, 0u, dw, dh};
                glsl_blit(t.pipe_handle, vl + l, t.pipe_handle, vl + l - 1, d, s, clip, index ? abi::kPipeBlitStencil : abi::kPipeBlitDepth, !index && (dw != sw || dh != sh),
                          vf + f, vf + f);
                tex_mark_defined(t, f, l);
                continue;
            }
            const bool skip = t.srgb_decode == GL_SKIP_DECODE_EXT && raw_fmt(t.pipe_fmt) != t.pipe_fmt; // averages the stored values
            if (skip || own != abi::PipeFmt::kNone) {
                const int32_t d[4] = {0, 0, static_cast<int32_t>(dw), static_cast<int32_t>(dh)};
                const int32_t s[4] = {0, 0, static_cast<int32_t>(sw), static_cast<int32_t>(sh)};
                const uint32_t clip[4] = {0u, 0u, dw, dh};
                const abi::PipeFmt as = skip ? raw_fmt(t.pipe_fmt) : own;
                glsl_blit(t.pipe_handle, vl + l, t.pipe_handle, vl + l - 1, d, s, clip, abi::kPipeBlitColor, dw != sw || dh != sh, vf + f,
                          vf + f, as, as);
                tex_mark_defined(t, f, l);
                continue;
            }
            uint32_t w[16];
            hdr(w, GpuCmdOp::kPipeBlit, 16);
            w[1] = t.pipe_handle, w[2] = l, w[3] = f, w[4] = 0, w[5] = 0, w[6] = dw, w[7] = dh;
            w[8] = t.pipe_handle, w[9] = l - 1, w[10] = f, w[11] = 0, w[12] = 0, w[13] = sw, w[14] = sh;
            w[15] = static_cast<uint32_t>(dw == sw && dh == sh ? abi::PipeFilter::kNearest : abi::PipeFilter::kLinear);
            push_words(w, 16);
            tex_mark_defined(t, f, l);
        }
}

void glsl_init_image(uint32_t tex, bool zs, uint32_t alpha, float depth, uint32_t stencil) {
    if (!tex || !ctx().glsl) return;
    uint32_t w[10];
    hdr(w, GpuCmdOp::kPipeSetTargets, zs ? 5 : 8);
    w[1] = zs ? 0u : 1u, w[2] = zs ? tex : abi::kPipeNone, w[3] = w[4] = 0u, w[5] = tex, w[6] = w[7] = 0u;
    emit(key_of(GpuCmdOp::kPipeSetTargets), w, zs ? 5u : 8u);
    hdr(w, GpuCmdOp::kPipeSetScissor, 6);
    for (uint32_t i = 1; i < 6; ++i) w[i] = 0u;
    emit(key_of(GpuCmdOp::kPipeSetScissor), w, 6);
    hdr(w, GpuCmdOp::kPipeClear, 8);
    w[1] = abi::kPipeClearNoMasks | (zs ? abi::kPipeClearDepth | abi::kPipeClearStencil : abi::kPipeClearColor);
    w[2] = w[3] = w[4] = 0u, w[5] = alpha, w[6] = fbits(depth), w[7] = stencil;
    push_words(w, 8);
}

void glsl_fill_components(const GlImagePlace& at, abi::PipeFmt fmt, const uint32_t r[4], uint32_t mask) {
    if (!ctx().glsl) return;
    uint32_t w[10];
    const uint32_t n = at.view != abi::PipeFmt::kNone ? 9u : 8u;
    hdr(w, GpuCmdOp::kPipeSetTargets, static_cast<uint16_t>(n));
    w[1] = 1u, w[2] = abi::kPipeNone, w[3] = w[4] = 0u, w[5] = at.handle, w[6] = at.level, w[7] = at.layer, w[8] = static_cast<uint32_t>(at.view);
    emit(key_of(GpuCmdOp::kPipeSetTargets), w, n);
    hdr(w, GpuCmdOp::kPipeSetScissor, 6);
    w[1] = 1u, w[2] = r[0], w[3] = r[1], w[4] = r[2], w[5] = r[3];
    emit(key_of(GpuCmdOp::kPipeSetScissor), w, 6);
    hdr(w, GpuCmdOp::kPipeSetBlend, 10);
    w[1] = w[2] = 0u, w[3] = w[4] = w[6] = w[7] = static_cast<uint32_t>(abi::PipeBlendFactor::kOne);
    w[5] = w[8] = static_cast<uint32_t>(abi::PipeBlendEq::kAdd), w[9] = mask;
    emit(key_of(GpuCmdOp::kPipeSetBlend), w, 10);
    hdr(w, GpuCmdOp::kPipeClear, 8);
    w[1] = abi::kPipeClearColor, w[2] = w[3] = w[4] = w[6] = w[7] = 0u, w[5] = fmt_is_int(fmt) ? 1u : fbits(1.0f);
    push_words(w, 8);
}

// Clears draw buffer i alone, the window's buffers for 0: bound as the only target with its colour mask
void glsl_clear_color(uint32_t i, const uint32_t v[4]) {
    GlContext& g = ctx();
    GlImagePlace color[kMaxDrawBuffers];
    const uint32_t n = draw_targets(color);
    emit_fragment_ops();
    if (g.bound_fbo && (i >= n || !color[i].handle)) return;
    if (!g.bound_fbo && (i >= kMaxDrawBuffers || g.draw_bufs[i] == GL_NONE)) return; // GL 4.6 section 17.4.3.1
    const abi::PipeFmt fmt = g.bound_fbo ? g.dfb.fmts[i] : kColorFmt;
    uint32_t w[10];
    if (g.bound_fbo && n > 1u) {
        const bool raw = fmt == kSrgbFmt && !misc_cap_on<GL_FRAMEBUFFER_SRGB>();
        const bool view = raw || color[i].view != abi::PipeFmt::kNone;
        hdr(w, GpuCmdOp::kPipeSetTargets, view ? 9 : 8);
        w[1] = 1u, w[2] = abi::kPipeNone, w[3] = w[4] = 0u, w[5] = color[i].handle, w[6] = color[i].level, w[7] = color[i].layer, w[8] = static_cast<uint32_t>(raw ? raw_view(color[i].view, fmt) : color[i].view);
        emit(key_of(GpuCmdOp::kPipeSetTargets), w, view ? 9u : 8u);
        const GLenum base = g.dfb.bases[i];
        const bool alpha = base == GL_RGBA || base == GL_ALPHA || base == GL_LUMINANCE_ALPHA;
        hdr(w, GpuCmdOp::kPipeSetBlend, 10);
        w[1] = w[2] = 0u, w[3] = w[4] = w[6] = w[7] = static_cast<uint32_t>(abi::PipeBlendFactor::kOne);
        w[5] = w[8] = static_cast<uint32_t>(abi::PipeBlendEq::kAdd), w[9] = g.color_mask_all ? g.blend[i].mask & (alpha ? 0xfu : 0x7u) : 0u;
        emit(key_of(GpuCmdOp::kPipeSetBlend), w, 10);
    }
    hdr(w, GpuCmdOp::kPipeClear, 8);
    w[1] = abi::kPipeClearColor, w[6] = w[7] = 0u;
    for (int c = 0; c < 4; ++c) {
        float f;
        __builtin_memcpy(&f, &v[c], 4);
        w[2 + c] = fmt_is_int(fmt) || fmt_is_float(fmt) || fmt_is_snorm(fmt) ? v[c] : fbits(sat(f));
    }
    push_words(w, 8);
}

bool glsl_clear(GLbitfield mask) {
    GlContext& g = ctx();
    if (!g.glsl) return false;
    emit_fragment_ops();
    emit_depth_stencil(true);
    bool clr_c = (mask & GL_COLOR_BUFFER_BIT) != 0u && color_write_mask(g) != 0u && fb_any_draw_buffer(g) && (!g.bound_fbo || g.dfb.ncolors);
    if (clr_c && draw_int(g)) { // each buffer to the value of its type
        for (uint32_t i = 0; i < g.dfb.ncolors; ++i) {
            uint32_t v[4];
            for (int c = 0; c < 4; ++c) v[c] = fmt_is_int(g.dfb.fmts[i]) ? g.clear_int[c] : fbits(g.clear_color[c]);
            glsl_clear_color(i, v);
        }
        emit_fragment_ops(), emit_depth_stencil(true);
        clr_c = false;
    }
    const bool clr_d = (mask & GL_DEPTH_BUFFER_BIT) != 0u && g.depth_write && active_has_depth(g);
    const bool clr_s = (mask & GL_STENCIL_BUFFER_BIT) != 0u && active_zs_24s8(g) && active_has_stencil(g) &&
                       g.stencil_writemask != 0u;
    if (!clr_c && !clr_d && !clr_s) return true;
    const bool full_masks = (!clr_c || color_write_mask(g, true) == 0xfu) && (!clr_s || g.stencil_writemask == 0xffu);
    auto send_clear = [&](uint32_t cm) {
        uint32_t w[8];
        hdr(w, GpuCmdOp::kPipeClear, 8);
        w[1] = cm;
        for (int i = 0; i < 4; ++i) w[2 + i] = fbits(draw_unclamped(g) ? g.clear_color[i] : sat(g.clear_color[i]));
        if (!g.bound_fbo && g.win_rgb) w[5] = fbits(1.0f); // the window's alpha stays 1 for copies of it
        w[6] = fbits(g.clear_depth), w[7] = g.clear_stencil;
        push_words(w, 8);
        if (const uint32_t front = cm & abi::kPipeClearColor ? second_buffer() : 0u) {
            w[1] = cm & ~(abi::kPipeClearDepth | abi::kPipeClearStencil);
            with_target(front, [&] { push_words(w, 8); });
        }
    };
    if (full_masks) {
        send_clear((clr_c ? abi::kPipeClearColor : 0u) | (clr_d ? abi::kPipeClearDepth : 0u) |
                   (clr_s ? abi::kPipeClearStencil : 0u) | abi::kPipeClearNoMasks);
    } else {
        if (clr_c || clr_s) {
            send_clear((clr_c ? abi::kPipeClearColor : 0u) | (clr_s ? abi::kPipeClearStencil : 0u));
        }
        if (clr_d) send_clear(abi::kPipeClearDepth | abi::kPipeClearNoMasks);
    }
    return true;
}

uint32_t image_units() { return S() ? S()->opt.max_combined_texture_units : 0u; }

uint32_t attrib_bytes(GLint size, GLenum type) { return elem_bytes(size == GL_BGRA ? 4 : size, type); }

bool glsl_get_integer(GLenum pname, GLint* params) {
    GlContext& g = ctx();
    const GlslState* st = g.glsl;
    if (!st) return false;
    const sl::Options& o = st->opt;
    if (ubo_get_integer(pname, o, *params)) return true;
    if (GLint v; storage_get_integer(pname, o, v)) return *params = v, true;
    if (GLint v; tess_get_integer(pname, o, v)) return *params = v, true;
    switch (pname) {
    case GL_CURRENT_PROGRAM: *params = static_cast<GLint>(st->cur_name); return true;
    case GL_PROGRAM_PIPELINE_BINDING: *params = static_cast<GLint>(ctx().bound_pipeline); return true;
    case GL_MAX_VERTEX_ATTRIB_BINDINGS: *params = static_cast<GLint>(kMaxAttribs); return true;
    case GL_MAX_VERTEX_ATTRIB_RELATIVE_OFFSET: *params = static_cast<GLint>(kMaxVertexStride - 1u); return true;
    case GL_MAX_VERTEX_ATTRIB_STRIDE: *params = 0x7fffffff; return true; // elements too far apart for the pipe are copied
    case GL_MAX_VERTEX_ATTRIBS: *params = static_cast<GLint>(o.max_vertex_attribs); return true;
    case GL_MAX_TEXTURE_IMAGE_UNITS: *params = static_cast<GLint>(o.max_texture_image_units); return true;
    case GL_MAX_VERTEX_TEXTURE_IMAGE_UNITS: *params = static_cast<GLint>(o.max_vertex_texture_units); return true;
    case GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS: *params = static_cast<GLint>(o.max_combined_texture_units); return true;
    case GL_MAX_VERTEX_UNIFORM_COMPONENTS:
    case GL_MAX_FRAGMENT_UNIFORM_COMPONENTS: *params = static_cast<GLint>(sl::stage_uniform_components(o)); return true;
    case GL_MAX_UNIFORM_LOCATIONS: *params = static_cast<GLint>(o.max_uniform_locations); return true;
    case GL_MAX_SUBROUTINES: *params = static_cast<GLint>(o.max_subroutines); return subroutine_ok();
    case GL_MAX_SUBROUTINE_UNIFORM_LOCATIONS: *params = static_cast<GLint>(o.max_subroutine_locations); return subroutine_ok();
    case GL_MAX_VARYING_FLOATS: *params = static_cast<GLint>(o.max_varying_vec4s * 4u); return true;
    // GL_ARB_ES2_compatibility: vec4 counts, an online compiler and no binary formats
    case GL_MAX_VERTEX_UNIFORM_VECTORS:
    case GL_MAX_FRAGMENT_UNIFORM_VECTORS: *params = static_cast<GLint>(sl::stage_uniform_components(o) / 4u); return true;
    case GL_MAX_VARYING_VECTORS: *params = static_cast<GLint>(o.max_varying_vec4s); return true;
    case GL_SHADER_COMPILER: *params = GL_TRUE; return true;
    case GL_NUM_SHADER_BINARY_FORMATS: *params = spirv_ok(); return true;
    case GL_SHADER_BINARY_FORMATS:
        if (spirv_ok()) *params = GL_SHADER_BINARY_FORMAT_SPIR_V;
        return true;
    case GL_NUM_SPIR_V_EXTENSIONS:
        for (*params = 0; spirv_extension_name(static_cast<uint32_t>(*params));) ++*params;
        return spirv_ok();
    case GL_NUM_PROGRAM_BINARY_FORMATS: *params = 1; return true;
    case GL_PROGRAM_BINARY_FORMATS: *params = GL_PROGRAM_BINARY_FORMAT_KRNL; return true;
    case GL_IMPLEMENTATION_COLOR_READ_FORMAT: case GL_IMPLEMENTATION_COLOR_READ_TYPE: {
        if ((g.read_fbo && g.rfb.status != GL_FRAMEBUFFER_COMPLETE) || !fb_read_color(g)) return set_err(GL_INVALID_OPERATION), true;
        const abi::PipeFmt f = g.read_fbo ? g.rfb.color_fmt : kColorFmt;
        GLenum format = GL_RGBA, type = GL_UNSIGNED_BYTE;
        if (fmt_is_int(f)) copy_transfer(f, format, type);
        *params = static_cast<GLint>(pname == GL_IMPLEMENTATION_COLOR_READ_FORMAT ? format : type);
        return true;
    }
    case GL_MAX_DRAW_BUFFERS: *params = static_cast<GLint>(o.max_draw_buffers); return true;
    case GL_MAX_DUAL_SOURCE_DRAW_BUFFERS: *params = static_cast<GLint>(max_dual_source(g)); return max_dual_source(g);
    case GL_MAX_TEXTURE_COORDS: *params = static_cast<GLint>(hw_fixed(g) ? fixed_units(g) : o.max_texture_coords); return true;
    case GL_MAX_TRANSFORM_FEEDBACK_INTERLEAVED_COMPONENTS: *params = static_cast<GLint>(max_cap_comps()); return xfb_ok();
    case GL_MAX_TRANSFORM_FEEDBACK_SEPARATE_COMPONENTS: *params = static_cast<GLint>(max_cap_sep_comps()); return xfb_ok();
    case GL_MAX_TRANSFORM_FEEDBACK_BUFFERS: case GL_MAX_TRANSFORM_FEEDBACK_SEPARATE_ATTRIBS: *params = sl::kMaxCaptureBuffers; return xfb_ok();
    case GL_MAX_VERTEX_STREAMS: *params = static_cast<GLint>(vertex_streams()); return xfb_ok();
    case GL_MAX_GEOMETRY_SHADER_INVOCATIONS: *params = static_cast<GLint>(o.max_geometry_invocations); return o.gpu_shader5;
    case GL_FRAGMENT_INTERPOLATION_OFFSET_BITS: *params = 4; return o.gpu_shader5;
    case GL_MAX_GEOMETRY_TEXTURE_IMAGE_UNITS: *params = static_cast<GLint>(o.max_geometry_texture_units); return gs_ok();
    case GL_MAX_GEOMETRY_UNIFORM_COMPONENTS: *params = static_cast<GLint>(sl::stage_uniform_components(o)); return gs_ok();
    case GL_MAX_GEOMETRY_OUTPUT_VERTICES: *params = static_cast<GLint>(o.max_geometry_vertices); return gs_ok();
    case GL_MAX_GEOMETRY_TOTAL_OUTPUT_COMPONENTS: *params = static_cast<GLint>(o.max_geometry_components); return gs_ok();
    case GL_MAX_VERTEX_OUTPUT_COMPONENTS: case GL_MAX_GEOMETRY_INPUT_COMPONENTS:
    case GL_MAX_GEOMETRY_OUTPUT_COMPONENTS: case GL_MAX_FRAGMENT_INPUT_COMPONENTS:
        *params = static_cast<GLint>(o.max_varying_vec4s * 4u); return gs_ok();
    default: return false;
    }
}

} // namespace glint
