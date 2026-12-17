// SPIR-V front end: interface memory of the tessellation stages, and the modes both of them may declare
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/spirv/front.h"

namespace gpu::shader::spv {

bool tess_mode(uint32_t mode, uint32_t value, SpirvTessModes& t) {
    switch (mode) {
    case ModeTriangles: t.domain = Domain::kTriangles, t.set |= SpirvTessModes::kDomain; return true;
    case ModeQuads: t.domain = Domain::kQuads, t.set |= SpirvTessModes::kDomain; return true;
    case ModeIsolines: t.domain = Domain::kIsolines, t.set |= SpirvTessModes::kDomain; return true;
    case ModeSpacingEqual: t.spacing = Spacing::kEqual; return true;
    case ModeSpacingFractionalEven: t.spacing = Spacing::kFractionalEven; return true;
    case ModeSpacingFractionalOdd: t.spacing = Spacing::kFractionalOdd; return true;
    case ModeVertexOrderCw: t.ccw = false; return true;
    case ModeVertexOrderCcw: t.ccw = true; return true;
    case ModePointMode: t.point_mode = true; return true;
    case ModeOutputVertices:
        if (!value || value > kMaxPatchVertices) return false;
        t.patch_vertices = static_cast<uint8_t>(value), t.set |= SpirvTessModes::kVertices;
        return true;
    default: return false;
    }
}

bool Front::tess_modes() {
    if (m_.stage == Stage::kTessCtrl) {
        if (!(tess_.set & SpirvTessModes::kVertices)) return fail("control shader without output vertex count");
        m_.patch_vertices = tess_.patch_vertices;
        return true;
    }
    if (!(tess_.set & SpirvTessModes::kDomain)) return fail("evaluation shader without domain");
    m_.domain = tess_.domain, m_.spacing = tess_.spacing, m_.point_mode = tess_.point_mode;
    m_.ccw = tess_.ccw != opt_.tess_upper_left;
    return true;
}

// Whether an interface variable is an array of the vertices of the patch
bool Front::per_vertex(uint32_t vid, const Type* t) {
    const Deco d = deco(vid);
    switch (d.builtin) {
    case BiPrimitiveId: case BiInvocationId: case BiPatchVertices: case BiTessCoord: case BiTessLevelOuter: case BiTessLevelInner: return false;
    default: break;
    }
    if (d.flags & kDPatch) return false;
    for (uint32_t i = 0; t && t->kind == kTArr && i < kMaxTypeDepth; ++i) t = ty(t->elem);
    return !t || t->kind != kTStruct || !t->count || !(members_[t->first].d.flags & kDPatch);
}

bool Front::tess_input(IoLeaf& l, Sem& sem, uint32_t& index) {
    const bool te = m_.stage == Stage::kTessEval;
    switch (l.builtin) {
    case BiPosition: sem = Sem::kPosition; return true;
    case BiPointSize: sem = Sem::kPointSize; return true;
    case BiPrimitiveId: sem = Sem::kPrimitiveId; return true;
    case BiPatchVertices: sem = Sem::kPatchVertices; return true;
    case BiClipDistance: case BiCullDistance:
        if (l.belem >= 8) return fail("bad clip or cull distance");
        sem = l.builtin == BiClipDistance ? Sem::kClipDist : Sem::kCullDist;
        index = l.belem / 4, l.comp = static_cast<uint8_t>(l.belem % 4);
        return true;
    case BiInvocationId:
        if (te) break;
        sem = Sem::kInvocationId;
        return true;
    case BiTessCoord:
        if (!te) break;
        sem = Sem::kTessCoord;
        return true;
    case BiTessLevelOuter: case BiTessLevelInner:
        if (!te || l.belem >= (l.builtin == BiTessLevelOuter ? 4u : 2u)) break;
        sem = l.builtin == BiTessLevelOuter ? Sem::kTessOuter : Sem::kTessInner, l.comp = static_cast<uint8_t>(l.belem);
        return true;
    default: break;
    }
    return fail("unsupported input built-in", l.builtin);
}

bool Front::map_control(Var& v) {
    if (v.mapped) return true;
    const Type* t = ty(v.type);
    if (!t) return false;
    const uint32_t type = v.vslots ? t->elem : v.type, n = v.vslots ? v.vslots : t->slots;
    leaves_.clear();
    const Deco d = deco(v.id);
    uint32_t loc = d.location;
    if (!collect_io(type, d, loc, 0, d.flags, d.builtin, 0)) return false;
    const size_t base = control_.size();
    if (!control_.resize(base + n)) return fail("out of memory");
    for (const IoLeaf& l : leaves_) {
        ControlSlot& c = control_[base + l.slot];
        c.comp = l.comp, c.n = l.n;
        switch (l.builtin) {
        case BiPosition: c.sem = Sem::kPosition; break;
        case BiPointSize: c.sem = Sem::kPointSize; break;
        case BiClipDistance: case BiCullDistance:
            if (l.belem >= 8) return fail("bad clip or cull distance");
            c.sem = l.builtin == BiClipDistance ? Sem::kClipDist : Sem::kCullDist;
            c.index = static_cast<uint8_t>(l.belem / 4), c.comp = static_cast<uint8_t>(l.belem % 4);
            break;
        case BiTessLevelOuter: case BiTessLevelInner:
            if (v.vslots || l.belem >= (l.builtin == BiTessLevelOuter ? 4u : 2u)) return fail("bad tessellation level");
            c.sem = l.builtin == BiTessLevelOuter ? Sem::kTessOuter : Sem::kTessInner, c.comp = static_cast<uint8_t>(l.belem);
            break;
        case kNo:
            if (l.loc == kNo || l.loc >= 64) return fail("output without valid Location");
            c.sem = v.vslots ? Sem::kGeneric : Sem::kPatch, c.index = static_cast<uint8_t>(l.loc);
            break;
        default: return fail("unsupported output built-in", l.builtin);
        }
    }
    v.base = static_cast<uint32_t>(base), v.mapped = 1;
    return true;
}

// The output register of a slot, declared with its first use
uint32_t Front::control_reg(const ControlSlot& c) {
    const uint8_t mask = static_cast<uint8_t>(mask_n(c.n) << c.comp);
    const uint32_t r = m_.output(c.sem, c.index, mask);
    if (m_.failed() || r >= m_.outputs.size()) return fail("out of memory"), 0;
    m_.outputs[r].mask |= mask;
    return r;
}

// Slot s of a per-vertex or patch variable; slots count on through the vertices unless p has a dynamic one
Src Front::tess_src(const Ptr& p, uint32_t s) {
    const Var& v = vars_[p.var];
    Src x;
    if (v.backing == kBIn) {
        x = srcs_[v.base + s];
    } else {
        const ControlSlot& c = control_[v.base + (v.vslots ? s % v.vslots : s)];
        auto at = [&](uint32_t k) { return static_cast<uint8_t>(c.comp + k > 3 ? 3 : c.comp + k); };
        x = vosrc(v.vslots ? s / v.vslots : 0, control_reg(c), swz(at(0), at(1), at(2), at(3)));
    }
    if (p.vdyn != kNo && x.file != File::kImm) x.rel = p.vdyn, x.rel_comp = p.vdyn_c;
    return x;
}

bool Front::tess_load(const Ptr& p, uint32_t rid, uint32_t type) {
    Var& v = vars_[p.var];
    if (!(v.backing == kBIn ? map_input(v) : map_control(v))) return false;
    const Type* t = ty(type);
    if (!t || !t->slots || t->slots == kNo) return fail("bad load type");
    uint32_t tb = kNo;
    if (p.dyn != kNo) { // the elements the index may select, in a temp array
        tb = temp(p.dlen);
        for (uint32_t s = 0; s < p.dlen && ok(); ++s) emit(Op::kMov, rdst(tb + s), tess_src(p, p.dfirst + s));
        m_.array(tb, p.dlen);
    }
    auto at = [&](uint32_t s) { return tb == kNo ? tess_src(p, p.off + s) : dyn_rel(p, rsrc(tb + p.off - p.dfirst + s)); };
    if (p.comp != 0xff) {
        set_src(rid, type, op1(Op::kMov, 1, comp(at(0), p.comp)));
    } else if (p.dcomp != kNo) {
        set_src(rid, type, sel_comp(to_temp(at(0), p.vcomps), rsrc(p.dcomp, swz_rep(p.dcomp_c)), p.vcomps));
    } else {
        const uint32_t n = t->slots, r = val_temps(rid, type, n);
        for (uint32_t s = 0; s < n && ok(); ++s) emit(Op::kMov, rdst(r + s, slot_mask(type, s)), at(s));
    }
    return ok();
}

// Outputs of the control shader are memory other invocations read: every store goes there, to the own vertex
bool Front::control_store(const Ptr& p, uint32_t type, uint32_t vid, uint32_t slot0) {
    Var& v = vars_[p.var];
    if (!map_control(v)) return false;
    const Type *t = ty(type), *vt = ty(v.type);
    if (!t || !vt || !t->slots || t->slots == kNo) return fail("bad store type");
    const uint32_t n = v.vslots ? v.vslots : vt->slots, skip = p.off / n * n, off = p.off - skip;
    if (t->slots > n - off) return fail("store to the outputs of other vertices");
    auto put = [&](const ControlSlot& c, uint32_t k, uint32_t count, const Src& x) {
        Src s = x;
        uint32_t sw = 0;
        for (uint32_t i = 0; i < count; ++i) sw |= uint32_t{swz_comp(x.swizzle, i)} << (2 * (c.comp + k + i));
        s.swizzle = static_cast<uint8_t>(sw);
        emit(Op::kMov, odst(control_reg(c), static_cast<uint8_t>(mask_n(count) << (c.comp + k))), s);
    };
    auto when = [&](uint32_t idx, uint8_t c, uint32_t value) { emit(Op::kIf, {}, op2(Op::kIEq, 1, rsrc(idx, swz_rep(c)), imm_s(value))); };
    auto store = [&](uint32_t first) {
        for (uint32_t s = 0; s < t->slots && ok(); ++s) {
            const ControlSlot c = control_[v.base + first + s];
            const Src x = vsrc(vid, slot0 + s);
            if (p.comp != 0xff) {
                put(c, p.comp, 1, comp(x, 0));
            } else if (p.dcomp != kNo) {
                for (uint32_t k = 0; k < p.vcomps; ++k) when(p.dcomp, p.dcomp_c, k), put(c, k, 1, comp(x, 0)), emit(Op::kEndIf);
            } else {
                put(c, 0, c.n, x);
            }
        }
    };
    if (p.dyn == kNo) return store(off), ok();
    for (uint32_t d = 0; p.off + d + t->slots <= p.dfirst + p.dlen && ok(); d += p.dstep) when(p.dyn, p.dyn_c, d), store(off + d), emit(Op::kEndIf);
    return ok();
}

bool Front::control_init(uint32_t pid, uint32_t vid) {
    Ptr p = ptrs_[id(pid).a];
    const Var v = vars_[p.var];
    if (!v.vslots) return control_store(p, v.type, vid, 0);
    const uint32_t elem = ty(v.type)->elem, n = ty(v.type)->count, inv = m_.input(Sem::kInvocationId, 0, Interp::kFlat, 1);
    for (uint32_t k = 0; k < n && ok(); ++k) {
        emit(Op::kIf, {}, op2(Op::kIEq, 1, isrc(inv, swz_rep(0)), imm_s(k)));
        if (!control_store(p, elem, vid, k * v.vslots)) return false;
        emit(Op::kEndIf);
    }
    return ok();
}

} // namespace gpu::shader::spv

namespace gpu::shader {

bool spirv_tess_modes(const uint32_t* words, size_t count, const char* entry, Stage stage, SpirvTessModes& out) {
    using namespace spv;
    if (!words || count < 5) return false;
    const bool swapped = words[0] == __builtin_bswap32(kMagic);
    if (!swapped && words[0] != kMagic) return false;
    auto word = [&](size_t i) { return swapped ? __builtin_bswap32(words[i]) : words[i]; };
    uint32_t func = kNo;
    for (size_t at = 5; at < count;) {
        const uint32_t wc = word(at) >> 16, op = word(at) & 0xffff;
        if (!wc || wc > count - at || op == OpFunction) break;
        if (op == OpEntryPoint && wc >= 4 && func == kNo && word(at + 1) == (stage == Stage::kTessCtrl ? 1u : 2u)) {
            bool same = true;
            for (uint32_t i = 0; entry && same; ++i) {
                const uint32_t c = i / 4 < wc - 3 ? word(at + 3 + i / 4) >> (8 * (i % 4)) & 0xff : 0;
                same = c == static_cast<uint8_t>(entry[i]);
                if (!entry[i]) break;
            }
            if (same) func = word(at + 2);
        } else if (op == OpExecutionMode && wc >= 3 && word(at + 1) == func) {
            (void)tess_mode(word(at + 2), wc >= 4 ? word(at + 3) : 0, out);
        }
        at += wc;
    }
    return func != kNo;
}

} // namespace gpu::shader
