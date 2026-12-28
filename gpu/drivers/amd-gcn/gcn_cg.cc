// AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI / GFX9 wave64) shader IR compiler for gpu::pipe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The IR is selected into machine instructions on virtual registers: one VGPR per IR vec4 component, SGPRs for
// uniform values, masks and descriptors. Liveness on the logical CFG of the structured IR gives each register an
// interval in program order, a linear scan assigns them and spills VGPRs to scratch, SGPRs to VGPR lanes, and
// reloads descriptors. Encoding relaxes branches whose offsets leave the 16-bit range into long jumps.

#include "drivers/amd-gcn/gcn_cg_internal.h"

namespace fb::gcn::cg {

// Shifts blocks after pos when instructions are inserted there (pos inside block 0)
bool insert_at(Cg& g, uint32_t pos, const Vec<MInst>& ins) {
    if (ins.empty()) return true;
    Vec<MInst> nc;
    if (!nc.reserve(g.code.size() + ins.size())) return false;
    for (uint32_t i = 0; i < pos; ++i) nc.push(g.code[i]);
    for (const MInst& m : ins) nc.push(m);
    for (uint32_t i = pos; i < g.code.size(); ++i) nc.push(g.code[i]);
    for (uint32_t b = 1; b < g.blk_start.size(); ++b)
        if (g.blk_start[b] >= pos) g.blk_start[b] += static_cast<uint32_t>(ins.size());
    g.code = static_cast<Vec<MInst>&&>(nc);
    return true;
}

// CS inputs: local ids in v0..v2 (TIDIG_COMP_CNT), TGID X / Y / Z after the user SGPRs, workgroup counts at s[6:7]

} // namespace fb::gcn::cg

namespace fb::gcn {

namespace {

using namespace fb::gcn::cg;

// HS (radeonsi GFX6-8): v0 patch id, v1 rel patch (bits 0-7) and invocation (8-12). The per-vertex inputs in LDS
// slots in input order; the per-vertex outputs the HS reads back, then the patch outputs and levels in LDS slots
// after the inputs of all patches (s7): patch p's outputs at s7 + p * (output vertices * vertex stride + patch slots)
bool tcs_prologue(Cg& g, GcnPipeShader& meta, const GcnCgOpts& o) {
    const S::Module& ir = g.ir;
    const uint32_t n_in = static_cast<uint32_t>(ir.inputs.size()), n_out = static_cast<uint32_t>(ir.outputs.size());
    if (!ir.patch_vertices || ir.patch_vertices > S::kMaxPatchVertices) return false;
    g.r_vtab = g.fixed(Rc::kS, 0, 2);
    g.regs[g.r_vtab].flags = kRegWhole;
    g.sop1(kSMovB32, H(kM0), H(inline_int(-1))); // no DS address clamp
    g.sop1(kSMovB64, R(g.r_live), H(kExec));
    g.sop1(kSMovB64, R(g.r_run), H(kExec));
    const uint32_t ids = g.fixed(Rc::kV, 1);
    g.r_rp = g.vreg(Rc::kV, 1, 1, kRegSpill), g.r_inv = g.vreg(Rc::kV, 1, 1, kRegSpill);
    g.valu(VOp::kAnd, R(g.r_rp), L(0xFFu), R(ids));
    g.valu(VOp::kBfeU, R(g.r_inv), R(ids), H(128u + 8u), H(128u + 5u));
    if (!g.tess_slot.resize(n_in) || !g.out_lds.resize(n_out)) return false;
    uint32_t slots = 0;
    for (uint32_t i = 0; i < n_in; ++i) {
        const S::Io& in = ir.inputs[i];
        g.tess_slot[i] = -1;
        if (!S::prim_input(in.sem)) {
            g.tess_slot[i] = static_cast<int32_t>(slots++);
            continue;
        }
        const Opd v = in.sem == S::Sem::kPrimitiveId ? R(g.fixed(Rc::kV, 0)) : in.sem == S::Sem::kInvocationId ? R(g.r_inv)
                      : in.sem == S::Sem::kPatchVertices ? R(g.r_lay, 5) : Opd{};
        if (v.k == Opd::kNo) return false;
        meta.uses_tess_primid |= in.sem == S::Sem::kPrimitiveId;
        g.copy(R(g.io_reg(g.in_vr, i, 0)), v);
        for (uint8_t c = 1; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), H(kInl0));
    }
    uint32_t vslots = 0, pslots = 0;
    for (uint32_t i = 0; i < n_out; ++i) {
        g.out_lds[i] = -1;
        if (S::patch_io(ir.outputs[i].sem)) {
            g.out_lds[i] = static_cast<int32_t>(pslots++);
            continue;
        }
        bool read = false;
        for (const S::Inst& x : ir.code)
            for (const S::Src& sr : x.src) read |= sr.file == S::File::kOutput && sr.index == i;
        if (read) g.out_lds[i] = static_cast<int32_t>(vslots++);
    }
    g.in_stride = slots ? slots * 16u + 4u : 0u; // a dword more against LDS bank conflicts (radeonsi)
    g.out_vstride = vslots * 16u, g.out_patch_off = ir.patch_vertices * g.out_vstride;
    meta.lds_in_stride = static_cast<uint16_t>(g.in_stride), meta.lds_out_vtx = static_cast<uint16_t>(g.out_vstride);
    meta.lds_out_patch = static_cast<uint16_t>(g.out_patch_off + pslots * 16u);
    meta.hs_out_cp = ir.patch_vertices, meta.hs_domain = o.tes_domain;
    meta.tess_vtx_slots = static_cast<uint8_t>(o.tes_vtx_n), meta.tess_patch_slots = static_cast<uint8_t>(o.tes_patch_n);
    if (o.tes_vtx_n > 255u || o.tes_patch_n > 255u || o.tes_domain > static_cast<uint8_t>(S::Domain::kIsolines)) return false;
    g.r_inb = g.vreg(Rc::kV, 1, 1, kRegSpill), g.r_ob = g.vreg(Rc::kV, 1, 1, kRegSpill), g.r_ovb = g.vreg(Rc::kV, 1, 1, kRegSpill);
    const Opd t = g.tv(), u = g.tv();
    g.valu(VOp::kMulLoU, R(g.r_inb), R(g.r_lay, 0), R(g.r_rp));
    g.valu(VOp::kMulLoU, t, L(meta.lds_out_patch), R(g.r_rp));
    g.valu(VOp::kAddI, R(g.r_ob), R(g.r_lay, 1), t);
    g.valu(VOp::kMulLoU, u, L(g.out_vstride), R(g.r_inv));
    g.valu(VOp::kAddI, R(g.r_ovb), u, R(g.r_ob));
    return true;
}

// TES as VS or ES: v0, v1 u and v, v2 rel patch, v3 patch id; per-vertex inputs at offchip slots in input order,
// patch inputs (levels included) at patch slots in input order
bool tes_prologue(Cg& g, GcnPipeShader& meta, bool primid, uint32_t& hw_vgprs) {
    const S::Module& ir = g.ir;
    const uint32_t n_in = static_cast<uint32_t>(ir.inputs.size());
    g.r_vtab = g.fixed(Rc::kS, 0, 2);
    g.regs[g.r_vtab].flags = kRegWhole;
    g.r_off = g.vreg(Rc::kS, 4, 4, kRegWhole);
    MInst m;
    m.k = Mk::kSmrd, m.op = kSmLoad4, m.d = R(g.r_off), m.s[0] = R(g.r_vtab), m.a = kGcnVtxTessOff;
    g.put(m);
    g.sop1(kSMovB64, R(g.r_live), H(kExec));
    g.sop1(kSMovB64, R(g.r_run), H(kExec));
    g.r_rp = g.vreg(Rc::kV, 1, 1, kRegSpill), g.r_pvb = g.vreg(Rc::kV, 1, 1, kRegSpill);
    g.copy(R(g.r_rp), R(g.fixed(Rc::kV, 2)));
    const Opd t = g.tv();
    g.valu(VOp::kMulLoU, t, R(g.r_lay, 3), R(g.r_rp));
    g.valu(VOp::kLshlrev, R(g.r_pvb), H(128u + 4u), t);
    if (!g.tess_slot.resize(n_in)) return false;
    uint32_t vslots = 0, pslots = 0;
    auto pid = [&]() {
        meta.tes_primid = meta.uses_tess_primid = true, hw_vgprs = 4u;
        return R(g.fixed(Rc::kV, 3));
    };
    for (uint32_t i = 0; i < n_in; ++i) {
        const S::Io& in = ir.inputs[i];
        g.tess_slot[i] = -1;
        if (S::patch_io(in.sem)) {
            g.tess_slot[i] = static_cast<int32_t>(pslots++);
            continue;
        }
        if (!S::prim_input(in.sem)) {
            g.tess_slot[i] = static_cast<int32_t>(vslots++);
            continue;
        }
        Opd v[4] = {H(kInl0), H(kInl0), H(kInl0), H(kInl0)};
        if (in.sem == S::Sem::kTessCoord) {
            v[0] = R(g.fixed(Rc::kV, 0)), v[1] = R(g.fixed(Rc::kV, 1));
            if (ir.domain == S::Domain::kTriangles) {
                const Opd s = g.tv(), w = g.tv();
                g.valu(VOp::kAddF, s, v[0], v[1]);
                g.valu(VOp::kSubF, w, H(kInlF1), s);
                v[2] = w;
            }
        } else if (in.sem == S::Sem::kPrimitiveId) {
            v[0] = pid();
        } else if (in.sem == S::Sem::kPatchVertices) {
            v[0] = R(g.r_lay, 3);
        } else {
            return false;
        }
        for (uint8_t c = 0; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), v[c]);
    }
    if (primid) {
        g.r_vsprim = g.vreg(Rc::kV);
        g.copy(R(g.r_vsprim), pid());
    }
    meta.tess_vtx_slots = static_cast<uint8_t>(vslots), meta.tess_patch_slots = static_cast<uint8_t>(pslots);
    g.wait_lgkm();
    return vslots <= 255u && pslots <= 255u;
}

// HS end (ac_nir hs_finale): after a barrier every invocation stores its vertex's outputs that the TES reads to their
// offchip slots, invocation 0 of each patch the patch outputs from LDS, the GFX6-8 dynamic control word (patch 0 of
// the workgroup) and the tess factors to the TF ring at 4 + rel patch * factors * 4: outer then inner levels,
// isolines with their two outer levels swapped
bool tcs_epilogue(Cg& g, const GcnCgOpts& o) {
    const S::Module& ir = g.ir;
    const uint32_t n_out = static_cast<uint32_t>(ir.outputs.size());
    auto find = [&](S::Sem sem, uint8_t index) -> int32_t {
        for (uint32_t i = 0; i < n_out; ++i)
            if (ir.outputs[i].sem == sem && ir.outputs[i].index == index) return static_cast<int32_t>(i);
        return -1;
    };
    g.sopp(kPWait, 0x007Fu); // lgkmcnt(0): the LDS writes before the barrier
    g.sopp(kPBarrier);
    const Opd off = g.smrd(kSmLoad4, R(g.r_vtab), 0u, 4), tf = g.smrd(kSmLoad4, R(g.r_vtab), 16u, 4);
    g.wait_lgkm();
    const Opd vv = g.tv(), vt = g.tv(), vb = g.tv();
    g.valu(VOp::kMulLoU, vt, L(ir.patch_vertices), R(g.r_rp));
    g.valu(VOp::kAddI, vb, vt, R(g.r_inv));
    g.valu(VOp::kLshlrev, vv, H(128u + 4u), vb);
    for (uint32_t k = 0; k < o.tes_vtx_n; ++k) {
        const int32_t i = find(o.tes_vtx[k].sem, o.tes_vtx[k].index);
        if (i < 0 || S::patch_io(o.tes_vtx[k].sem)) continue;
        const Opd t = g.ts(), so = g.ts();
        g.sop2(kSMulI32, t, R(g.r_lay, 2), L(k));
        g.sop2(kSAddU32, so, t, R(g.r_oc));
        for (uint8_t c = 0; c < 4; ++c)
            g.mubuf(kBufStore1, R(g.io_reg(g.out_vr, static_cast<uint32_t>(i), c)), vv, off, so, c * 4u,
                    static_cast<uint16_t>(kFStore | kFOffen | kFGlc));
    }
    const Opd save = R(g.vreg(Rc::kS, 2, 2)), is0 = R(g.vreg(Rc::kS, 2, 2));
    const uint32_t skip = g.new_label();
    g.valu(VOp::kCmpEqU, is0, H(kInl0), R(g.r_inv));
    g.sop1(kSMovB64, save, H(kExec));
    g.sop2(kSAndB64, H(kExec), H(kExec), is0);
    g.branch(kPExecz, skip);
    auto lds_vec = [&](int32_t i, uint8_t n, Opd* v) { // patch output i from LDS, 0 when there is none
        for (uint8_t c = 0; c < n; ++c) {
            if (i < 0 || g.out_lds[static_cast<uint32_t>(i)] < 0) {
                v[c] = g.vgpr(H(kInl0));
                continue;
            }
            v[c] = g.tv();
            g.ds(kDsRead, v[c], R(g.r_ob), {}, g.out_patch_off + static_cast<uint32_t>(g.out_lds[static_cast<uint32_t>(i)]) * 16u + c * 4u);
        }
        g.wait_lgkm();
    };
    const Opd pv = g.tv();
    g.valu(VOp::kLshlrev, pv, H(128u + 4u), R(g.r_rp));
    for (uint32_t k = 0; k < o.tes_patch_n; ++k) {
        const int32_t i = find(o.tes_patch[k].sem, o.tes_patch[k].index);
        if (i < 0 || !S::patch_io(o.tes_patch[k].sem)) continue;
        Opd v[4];
        lds_vec(i, 4, v);
        const Opd t = g.ts(), u = g.ts(), so = g.ts();
        g.sop2(kSMulI32, t, R(g.r_lay, 4), L(k));
        g.sop2(kSAddU32, u, t, R(g.r_lay, 3));
        g.sop2(kSAddU32, so, u, R(g.r_oc));
        for (uint8_t c = 0; c < 4; ++c) g.mubuf(kBufStore1, v[c], pv, off, so, c * 4u, static_cast<uint16_t>(kFStore | kFOffen | kFGlc));
    }
    const S::Domain dom = static_cast<S::Domain>(o.tes_domain);
    const uint8_t no = static_cast<uint8_t>(S::outer_levels(dom)), ni = dom == S::Domain::kTriangles ? 1u : dom == S::Domain::kQuads ? 2u : 0u;
    Opd f[6];
    lds_vec(find(S::Sem::kTessOuter, 0), no, f);
    if (ni) lds_vec(find(S::Sem::kTessInner, 0), ni, f + no);
    if (dom == S::Domain::kIsolines) {
        const Opd t = f[0];
        f[0] = f[1], f[1] = t;
    }
    const Opd p0 = R(g.vreg(Rc::kS, 2, 2)), s0 = R(g.vreg(Rc::kS, 2, 2));
    g.valu(VOp::kCmpEqU, p0, H(kInl0), R(g.r_rp));
    g.sop1(kSMovB64, s0, H(kExec));
    g.sop2(kSAndB64, H(kExec), H(kExec), p0);
    g.mubuf(kBufStore1, g.vgpr(L(0x80000000u)), {}, tf, R(g.r_tf), 0u, static_cast<uint16_t>(kFStore | kFGlc));
    g.sop1(kSMovB64, H(kExec), s0);
    const Opd fo = g.tv();
    g.valu(VOp::kMulLoU, fo, L((no + ni) * 4u), R(g.r_rp));
    for (uint8_t j = 0; j < no + ni; ++j)
        g.mubuf(kBufStore1, f[j], fo, tf, R(g.r_tf), 4u + j * 4u, static_cast<uint16_t>(kFStore | kFOffen | kFGlc));
    g.place_label(skip);
    g.sop1(kSMovB64, H(kExec), save);
    return g.ok;
}

bool cs_prologue(Cg& g, GcnPipeShader& meta, uint32_t& hw_vgprs) {
    const S::Module& ir = g.ir;
    const uint32_t* ls = ir.local_size;
    if (!ls[0] || !ls[1] || !ls[2] || ls[0] > 1024u || ls[1] > 1024u || ls[2] > 64u ||
        uint64_t{ls[0]} * ls[1] * ls[2] > 1024u)
        return false;
    for (uint8_t c = 0; c < 3; ++c) meta.local_size[c] = ls[c];
    g.r_sbuf = g.fixed(Rc::kS, 4, 2);
    g.r_ngrp = g.fixed(Rc::kS, 6, 2);
    g.r_img = g.fixed(Rc::kS, 8, 2);
    g.regs[g.r_sbuf].flags = kRegWhole; // descriptor reloads may come after the last use seen now
    g.regs[g.r_img].flags = kRegWhole;
    if (ir.images.size() > kGcnMaxImages) return false;
    meta.img_count = static_cast<uint32_t>(ir.images.size());
    for (uint32_t i = 0; i < meta.img_count; ++i) meta.img_units[i] = ir.images[i].unit;
    uint32_t tgid[3];
    for (uint8_t c = 0; c < 3; ++c) tgid[c] = g.fixed(Rc::kS, kGcnCsUserSgprs + c);
    g.sop1(kSMovB32, H(kM0), H(inline_int(-1))); // no DS address clamp
    g.sop1(kSMovB64, R(g.r_live), H(kExec));
    g.sop1(kSMovB64, R(g.r_run), H(kExec));
    const uint32_t n_in = static_cast<uint32_t>(ir.inputs.size());
    bool need_tid = false;
    for (uint32_t i = 0; i < n_in; ++i) {
        const S::Sem s = ir.inputs[i].sem;
        need_tid |= s == S::Sem::kLocalId || s == S::Sem::kGlobalId || s == S::Sem::kLocalIndex;
    }
    uint8_t comps = 1;
    for (uint8_t c = 0; c < 3; ++c)
        if (need_tid && ls[c] > 1u) comps = static_cast<uint8_t>(c + 1u);
    meta.tid_comps = comps;
    hw_vgprs = comps;
    Opd tid[3];
    for (uint8_t c = 0; c < 3; ++c) tid[c] = need_tid && ls[c] > 1u ? R(g.fixed(Rc::kV, c)) : L(0);
    Opd ng;
    for (uint32_t i = 0; i < n_in; ++i) {
        const S::Sem sem = ir.inputs[i].sem;
        for (uint8_t c = 0; c < 4; ++c) {
            const Opd d = R(g.io_reg(g.in_vr, i, c));
            if (c == 3 || (sem == S::Sem::kLocalIndex && c > 0)) {
                g.copy(d, L(0));
                continue;
            }
            switch (sem) {
                case S::Sem::kLocalId: g.copy(d, tid[c]); break;
                case S::Sem::kGroupId: g.copy(d, R(tgid[c])); break;
                case S::Sem::kNumGroups:
                    if (ng.k == Opd::kNo) ng = g.smrd(kSmLoad4, R(g.r_ngrp), 0, 4), g.wait_lgkm();
                    g.copy(d, R(ng.v, c));
                    break;
                case S::Sem::kGlobalId: {
                    if (ls[c] == 1u) {
                        g.copy(d, R(tgid[c]));
                        break;
                    }
                    const Opd base = g.ts();
                    g.sop2(kSMulI32, base, R(tgid[c]), L(ls[c]));
                    g.valu(VOp::kAddI, d, base, tid[c]);
                    break;
                }
                case S::Sem::kLocalIndex: { // x + X * y + X * Y * z
                    Opd r = tid[0];
                    for (uint8_t k = 1; k < 3; ++k) {
                        if (ls[k] == 1u) continue;
                        const Opd t = g.tv(), sum = g.tv();
                        g.valu(VOp::kMulLoU, t, L(k == 1 ? ls[0] : ls[0] * ls[1]), tid[k]);
                        g.valu(VOp::kAddI, sum, t, r);
                        r = sum;
                    }
                    g.copy(d, r);
                    break;
                }
                default: return false;
            }
        }
    }
    return g.ok;
}

} // namespace


using namespace fb::gcn::cg;

bool gcn_compile_pipe_shader(GcnGen gen, const gpu::shader::Module& ir,
                             GcnShaderProg& out_prog, GcnPipeShader& out_meta,
                             GcnCgOpts opts) {
    // GFX9 combines LS/HS and ES/GS into merged programs. Only expose
    // standalone VS and PS until the merged stage ABI is implemented.
    if (gen == GcnGen::kGfx9 && ((ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kFragment) ||
                                 opts.ls || opts.es || opts.gs_copy_max)) return false;
    // doubles the hardware lacks (division and roots: v_rcp/v_sqrt_f64 are approximations, fract and sign; the
    // rounding ops before GFX7) become native ones first
    if (const uint32_t used = S::double_ops(ir); used & ~gcn_native_doubles(gen)) {
        S::Module low;
        if (!S::lower_doubles(ir, gcn_native_doubles(gen), low) || !S::compact_temps(low) ||
            (S::double_ops(low) & ~gcn_native_doubles(gen)))
            return false;
        return gcn_compile_pipe_shader(gen, low, out_prog, out_meta, opts);
    }
    out_prog = GcnShaderProg{};
    out_prog.gen = gen;
    out_meta = GcnPipeShader{};
    out_meta.stage = ir.stage;
    out_meta.color0_all = (ir.stage == S::Stage::kFragment && ir.color0_all);
    out_meta.early_depth = ir.stage == S::Stage::kFragment && ir.early_depth;
    out_meta.exp_f32 = opts.exp_f32;
    out_meta.rt_count = opts.rt_count;
    out_meta.col_fmt = opts.col_fmt;
    out_meta.raster = opts.raster, out_meta.clamp_mask = opts.clamp_mask, out_meta.dual_src = opts.dual_src;
    out_meta.samples = opts.samples, out_meta.per_sample = ir.stage == S::Stage::kFragment && S::per_sample(ir);

    Cg g(gen, ir, out_meta, opts);
    const uint32_t n_in = static_cast<uint32_t>(ir.inputs.size()), n_out = static_cast<uint32_t>(ir.outputs.size());
    if (!g.temp_vr.resize(ir.temps * 4u) || !g.in_vr.resize(n_in * 4u) || !g.out_vr.resize(n_out * 4u) ||
        !g.uniform.resize(ir.temps * 4u) || !g.temp_arr.resize(ir.temps))
        return false;
    for (uint32_t& x : g.temp_vr) x = kNone;
    for (uint32_t& x : g.in_vr) x = kNone;
    for (uint32_t& x : g.out_vr) x = kNone;
    if (!find_arrays(g)) return false;
    find_uniform(g);
    g.new_block();

    // User SGPRs (VS: s[0:1] vtab, s[2:3] cb, s[4:5] tex, s6 base_instance; FS: s[0:1] tex, s[2:3] cb, s6 prim_mask;
    // CS: kGcnCsUserSgprs), then the scratch wave offset (SPI system SGPR after the user SGPRs and CS TGIDs)
    const uint32_t v_inputs = g.vs ? 1u : g.gs ? 8u : g.tes ? 3u : 2u;
    uint32_t hw_vgprs = v_inputs;
    // VS stream output: the system SGPRs streamout config, write index and a buffer offset each follow the user ones;
    // ES: es2gs offset; GS: gs2vs offset and wave id. The TES runs in the VS or ES stage as a vertex shader would,
    // with the offchip offset after the stream output SGPRs, or before an unused one and the es2gs offset (ES)
    const bool vtx = g.vs || g.tes, ls = g.vs && opts.ls;
    const bool es = vtx && opts.es, copy = g.vs && opts.gs_copy_max, vs_primid = vtx && !es && !copy && !ls && opts.vs_primid;
    out_meta.vs_primid = vs_primid;
    const bool edge = g.vs && !es && !copy && !ls && opts.edge_flag;
    out_meta.edge_flag = edge;
    uint32_t r_edge = kNone;
    const gpu::pipe::StreamOut* so = vtx && !es && !ls && opts.so && opts.so->nbuf ? opts.so : nullptr;
    const uint32_t ub = g.tes ? kGcnTesUserSgprs : kGcnVsUserSgprs; // first system SGPR of the VS and ES stages
    const uint32_t hw_sgprs = g.cs    ? kGcnCsSgprs
                              : g.tcs ? kGcnHsUserSgprs + 3u
                              : so    ? ub + 2u + so->nbuf + (g.tes ? 1u : 0u) + 1u
                              : es    ? ub + (g.tes ? 3u : 1u) + 1u
                              : g.gs  ? kGcnGsUserSgprs + 3u
                              : g.tes ? ub + 2u
                                      : 8u;
    const uint32_t es2gs_sgpr = g.tes ? ub + 2u : ub;
    if (g.tes) g.r_oc = g.fixed(Rc::kS, es ? ub : so ? ub + 2u + so->nbuf : ub);
    if (g.tcs) g.r_oc = g.fixed(Rc::kS, kGcnHsUserSgprs), g.r_tf = g.fixed(Rc::kS, kGcnHsUserSgprs + 1u);
    if (g.tcs || g.tes) {
        g.r_lay = g.fixed(Rc::kS, 6, static_cast<uint8_t>(g.tcs ? 6u : 4u));
        g.regs[g.r_lay].flags = kRegWhole, g.regs[g.r_oc].flags = kRegWhole;
        if (g.tcs) g.regs[g.r_tf].flags = kRegWhole;
    }
    out_meta.es = es, out_meta.gs_copy = copy, out_meta.ls = ls, out_meta.hs = g.tcs;
    g.r_cb = g.fixed(Rc::kS, 2, 2);
    g.r_tab = g.fixed(Rc::kS, g.cs || g.fs ? 0u : 4u, 2);
    g.r_wave_off = g.fixed(Rc::kS, hw_sgprs - 1u);
    g.regs[g.r_wave_off].flags = kRegWhole;
    g.regs[g.r_cb].flags = kRegWhole; // descriptor reloads may come after the last use seen now
    g.regs[g.r_tab].flags = kRegWhole;
    g.r_live = g.vreg(Rc::kS, 2, 2, kRegSpill);
    g.r_run = g.vreg(Rc::kS, 2, 2, kRegSpill);
    if (!g.arrays.empty()) {
        g.r_scr = g.vreg(Rc::kS, 4, 4, kRegWhole);
        MInst m;
        m.k = Mk::kSmrd, m.op = kSmLoad4, m.d = R(g.r_scr), m.s[0] = R(g.r_tab), m.a = kGcnScratchDescDw * 4u;
        g.put(m);
        g.wait_lgkm();
        out_meta.uses_scratch = true;
    }
    bool sbufs = false;
    for (const S::Inst& in : ir.code) sbufs |= in.op == S::Op::kLdG || in.op == S::Op::kStG || in.op == S::Op::kAtomG;
    if (!g.cs && sbufs) { // graphics stages: the storage buffer table at the address in the texture table
        const Opd t = g.smrd(kSmLoad2, R(g.r_tab), kGcnGfxSbufPtrDw * 4u, 2);
        g.r_sbuf = t.v;
        g.regs[g.r_sbuf].flags |= kRegWhole;
        g.wait_lgkm();
    }
    if (!g.cs && !ir.images.empty()) { // graphics stages: the image table at the address in the texture table
        if (ir.images.size() > kGcnMaxImages) return false;
        out_meta.img_count = static_cast<uint32_t>(ir.images.size());
        for (uint32_t i = 0; i < out_meta.img_count; ++i) out_meta.img_units[i] = ir.images[i].unit;
        const Opd t = g.smrd(kSmLoad2, R(g.r_tab), kGcnGfxImgPtrDw * 4u, 2);
        g.r_img = t.v;
        g.regs[g.r_img].flags |= kRegWhole;
        g.wait_lgkm();
    }

    if (g.vs) {
        g.r_vtab = g.fixed(Rc::kS, 0, 2);
        g.r_base_inst = g.fixed(Rc::kS, 6);
        const uint32_t vid = g.fixed(Rc::kV, 0);
        uint32_t iid = kNone;
        g.sop1(kSMovB64, R(g.r_live), H(kExec));
        g.sop1(kSMovB64, R(g.r_run), H(kExec));
        if (ls) { // RelAutoIndex: the vertex's place among the input vertices of the HS workgroup
            g.r_rp = g.vreg(Rc::kV, 1, 1, kRegSpill);
            g.copy(R(g.r_rp), R(g.fixed(Rc::kV, 1)));
        }
        if (vs_primid) { // VSPrimID in v2 (VGT_PRIMITIVEID_EN), exported for the FS
            g.r_vsprim = g.vreg(Rc::kV);
            g.copy(R(g.r_vsprim), R(g.fixed(Rc::kV, 2)));
        }
        // copy shader: input i (GS output i) component c at GSVS dword (i * 4 + c) * max * 16 + VGPR0 (radeonsi);
        // VGPR0 includes the region of the wave's vertex stream (streamout config bits 24-25 with stream output)
        Opd ring, vo;
        if (copy) {
            out_meta.gs_max_vert = opts.gs_copy_max, out_meta.gsvs_comps = static_cast<uint16_t>(n_in * 4u);
            out_meta.gs_streams = opts.gs_copy_streams;
            ring = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxRingOff, 4);
            vo = g.tv();
            g.valu(VOp::kLshlrev, vo, H(128u + 2u), R(vid));
            if (so && opts.gs_copy_streams > 1u) {
                g.r_sid = g.vreg(Rc::kV);
                g.valu(VOp::kBfeU, R(g.r_sid), R(g.fixed(Rc::kS, ub)), H(128u + 24u), H(128u + 2u));
            }
            g.wait_lgkm();
        }
        for (uint32_t i = 0; i < n_in; ++i) {
            const S::Io& in = ir.inputs[i];
            if (copy) {
                for (uint8_t c = 0; c < 4; ++c) {
                    const uint32_t base = (i * 4u + c) * opts.gs_copy_max * 64u;
                    Opd a = vo;
                    if (base >= 4096u) a = g.tv(), g.valu(VOp::kAddI, a, L(base), vo);
                    g.mubuf(kBufLoad1, R(g.io_reg(g.in_vr, i, c)), a, ring, H(kInl0), base >= 4096u ? 0u : base,
                            static_cast<uint16_t>(kFOffen | kFGlc | kFSlc));
                }
                g.wait_vm();
                continue;
            }
            if (in.sem == S::Sem::kVertexId || in.sem == S::Sem::kInstanceId) {
                if (in.sem == S::Sem::kVertexId) {
                    g.copy(R(g.io_reg(g.in_vr, i, 0)), R(vid));
                } else {
                    // VGPR_COMP_CNT = 3: INSTANCE_ID in v3 (LS: 2, in v2)
                    out_meta.uses_instance_id = true;
                    if (iid == kNone) iid = g.fixed(Rc::kV, ls ? 2u : 3u);
                    hw_vgprs = ls ? 3u : 4u;
                    g.copy(R(g.io_reg(g.in_vr, i, 0)), R(iid));
                }
                for (uint8_t c = 1; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), H(kInl0));
                continue;
            }
            if (in.sem != S::Sem::kGeneric || in.index >= 16u) return false;
            out_meta.attrib_mask |= 1u << in.index;
            const Opd vb = g.smrd(kSmLoad4, R(g.r_vtab), in.index * 16u, 4);
            // instance divisor {enabled, m, s1, s2} after the V#s: base_instance + INSTANCE_ID / divisor as
            // (t + ((n - t) >> s1)) >> s2 with t = mulhi(m, n) (Granlund-Montgomery), else VERTEX_ID
            const Opd dv = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxDivOff + in.index * 16u, 4);
            g.wait_lgkm();
            out_meta.uses_instance_id = true;
            if (iid == kNone) iid = g.fixed(Rc::kV, ls ? 2u : 3u);
            hw_vgprs = ls ? 3u : 4u;
            const Opd t = g.tv(), u = g.tv(), u1 = g.tv(), u2 = g.tv(), q = g.tv(), ii = g.tv(), idx = g.tv();
            const Opd on = R(g.vreg(Rc::kS, 2, 2));
            g.valu(VOp::kMulHiU, t, R(dv.v, 1), R(iid));
            g.valu(VOp::kSubI, u, R(iid), t);
            g.valu(VOp::kLshrrev, u1, R(dv.v, 2), u);
            g.valu(VOp::kAddI, u2, u1, t);
            g.valu(VOp::kLshrrev, q, R(dv.v, 3), u2);
            g.valu(VOp::kAddI, ii, R(g.r_base_inst), q);
            g.valu(VOp::kCmpGtU, on, R(dv.v, 0), g.vgpr(H(kInl0)));
            g.valu(VOp::kCndmask, idx, R(vid), ii, on);
            const Opd v = R(g.vreg(Rc::kV, 4, 1));
            g.mubuf(kBufLoadFmt4, v, idx, vb, H(kInl0), 0, kFIdxen); // BUFFER_LOAD_FORMAT_XYZW by vertex index
            g.wait_vm();
            for (uint8_t c = 0; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), R(v.v, c));
        }
        if (vs_primid && hw_vgprs < 3u) hw_vgprs = 3u;
        if (edge) { // byte of the vertex as R8 UINT, 0 or 1 (radeonsi's umin with 1)
            const Opd eb = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxEdgeOff, 4), ev = g.tv();
            g.wait_lgkm();
            g.mubuf(kBufLoadFmt1, ev, R(vid), eb, H(kInl0), 0, kFIdxen);
            g.wait_vm();
            r_edge = g.vreg(Rc::kV);
            g.valu(VOp::kMinU, R(r_edge), H(128u + 1u), ev);
        }
        if (ls && hw_vgprs < 2u) hw_vgprs = 2u; // RelAutoIndex in v1
    } else if (g.tcs) {
        if (!tcs_prologue(g, out_meta, opts)) return false;
    } else if (g.tes) {
        if (!tes_prologue(g, out_meta, vs_primid, hw_vgprs)) return false;
    } else if (g.gs) {
        // v0, v1 vertex offsets 0, 1, v2 primitive id, v3..v6 offsets 2..5, v7 invocation id (SI-VI)
        g.r_vtab = g.fixed(Rc::kS, 0, 2);
        g.r_gs2vs = g.fixed(Rc::kS, kGcnGsUserSgprs), g.r_wave = g.fixed(Rc::kS, kGcnGsUserSgprs + 1u);
        g.regs[g.r_gs2vs].flags = kRegWhole, g.regs[g.r_wave].flags = kRegWhole;
        // the GS table: the ESGS V#, then the GSVS V# of each vertex stream
        const uint32_t streams = S::vertex_streams(ir);
        if (streams > S::kMaxVertexStreams) return false;
        g.r_esgs = g.vreg(Rc::kS, 4, 4, kRegWhole);
        for (uint32_t k = 0; k <= streams; ++k) {
            const uint32_t r = k ? (g.r_gsvs[k - 1u] = g.vreg(Rc::kS, 4, 4, kRegWhole)) : g.r_esgs;
            MInst m;
            m.k = Mk::kSmrd, m.op = kSmLoad4, m.d = R(r), m.s[0] = R(g.r_vtab), m.a = k * 16u;
            g.put(m);
        }
        g.wait_lgkm();
        g.sop1(kSMovB64, R(g.r_live), H(kExec));
        g.sop1(kSMovB64, R(g.r_run), H(kExec));
        for (uint32_t k = 0; k < streams; ++k) {
            g.r_cnt[k] = g.vreg(Rc::kV);
            g.copy(R(g.r_cnt[k]), H(kInl0));
        }
        out_meta.gs_streams = static_cast<uint8_t>(streams);
        if (!g.gs_slot.resize(n_in)) return false;
        uint32_t slots = 0;
        for (uint32_t i = 0; i < n_in; ++i) {
            const S::Io& in = ir.inputs[i];
            g.gs_slot[i] = -1;
            if (!S::prim_input(in.sem)) {
                g.gs_slot[i] = static_cast<int32_t>(slots++);
                continue;
            }
            g.copy(R(g.io_reg(g.in_vr, i, 0)), R(g.fixed(Rc::kV, in.sem == S::Sem::kPrimitiveId ? 2u : 7u)));
            for (uint8_t c = 1; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), H(kInl0));
        }
        if (slots > 255u || ir.gs_max_vertices == 0u) return false;
        // one vec4 at least: VGT_ESGS_RING_ITEMSIZE 0 hangs the VGT (radeonsi's ES vertex always holds its outputs)
        out_meta.esgs_slots = static_cast<uint16_t>(slots ? slots : 1u), out_meta.gs_max_vert = ir.gs_max_vertices;
        out_meta.gsvs_comps = static_cast<uint16_t>(n_out * 4u);
    } else if (g.cs) {
        if (!cs_prologue(g, out_meta, hw_vgprs)) return false;
    } else {
        g.r_prim = g.fixed(Rc::kS, 6);
        const bool per_sample = opts.raster & kGcnFsPerSample;
        const uint8_t stip = opts.raster & kGcnFsStipple;
        auto varying = [](S::Sem v) {
            return v == S::Sem::kGeneric || v == S::Sem::kColor || v == S::Sem::kTexCoord || v == S::Sem::kFog ||
                   v == S::Sem::kPointCoord || v == S::Sem::kPrimitiveId || v == S::Sem::kLayer || v == S::Sem::kViewport ||
                   v == S::Sem::kClipDist || v == S::Sem::kCullDist;
        };
        // primitive id and layer: integer parameters of the GS copy shader, flat; point coordinates interpolate
        auto flat_in = [](const S::Io& in) {
            return in.sem == S::Sem::kPrimitiveId || in.sem == S::Sem::kLayer || in.sem == S::Sem::kViewport ||
                   (in.interp == S::Interp::kFlat && in.sem != S::Sem::kPointCoord);
        };
        // SPI_PS_INPUT_ENA (= ADDR): barycentrics at bit linear * 4 + location (sample 0, center 1, centroid 2),
        // POS_X..W_FLOAT, FRONT_FACE, ANCILLARY (sample id), SAMPLE_COVERAGE; their VGPRs follow in bit order
        auto bary = [](const S::Io& in, uint32_t loc) { return 1u << ((in.interp == S::Interp::kNoPerspective ? 4u : 0u) + loc); };
        auto loc_of = [&](const S::Io& in) -> uint32_t { return in.sample || per_sample ? 0u : in.centroid ? 2u : 1u; };
        uint32_t ena = 0;
        for (uint32_t i = 0; i < n_in; ++i) {
            const S::Io& in = ir.inputs[i];
            if (varying(in.sem) && !flat_in(in)) ena |= bary(in, loc_of(in));
            if (in.sem == S::Sem::kFragCoord || in.sem == S::Sem::kSamplePos) ena |= 0xFu << 8;
            if (in.sem == S::Sem::kFrontFace || (in.sem == S::Sem::kColor && (opts.raster & kGcnFsTwoSide))) ena |= 1u << 12;
            if (in.sem == S::Sem::kSampleId) ena |= 1u << 13;
            if (in.sem == S::Sem::kSampleMask) ena |= 1u << 14 | (per_sample ? 1u << 13 : 0u);
        }
        bool interp_ops = false, interp_off = false;
        for (const S::Inst& x : ir.code) {
            if (!S::is_interp(x.op) || x.src[0].index >= n_in) continue;
            const S::Io& in = ir.inputs[x.src[0].index];
            interp_ops = true;
            if (flat_in(in) || (x.op == S::Op::kInterpS && opts.samples <= 1u)) continue;
            interp_off |= x.op != S::Op::kInterpC;
            ena |= bary(in, x.op == S::Op::kInterpC ? 2u : 1u);
        }
        for (const S::Inst& x : ir.code)
            out_meta.interp_sample |= x.op == S::Op::kInterpS && x.src[0].index < n_in && !flat_in(ir.inputs[x.src[0].index]);
        if (stip) ena |= 0xFu << 8, out_meta.uses_kill = true;
        if (stip && stip != kGcnFsStipple) ena |= 1u << 12;
        if (!(ena & 0x77u)) ena |= 1u << 1; // one barycentric pair at least (radeonsi)
        if ((ena >> 11 & 1u) && !(ena & 0xFu)) ena |= 1u << 1; // POS_W_FLOAT needs a perspective pair (radeonsi)
        out_meta.ps_input_ena = static_cast<uint16_t>(ena);
        out_meta.uses_frag_coord = ena >> 8 & 1u;
        out_meta.uses_front_face = ena >> 12 & 1u;
        static constexpr uint8_t kInVgprs[16] = {2, 2, 2, 3, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1};
        auto at = [&](uint32_t bit) {
            uint32_t n = 0;
            for (uint32_t k = 0; k < bit; ++k) n += (ena >> k & 1u) ? kInVgprs[k] : 0u;
            return n;
        };
        hw_vgprs = at(16);
        const uint32_t pos = at(8), ff = at(12), anc = at(13), cov = at(14);
        // r_live the pixels the wave started with: the exports run without the helper lanes (LLVM and ACO)
        g.sop1(kSMovB32, H(kM0), R(g.r_prim));
        g.sop1(kSMovB64, R(g.r_live), H(kExec));
        g.sop1(kSWqmB64, H(kExec), H(kExec));
        g.sop1(kSMovB64, R(g.r_run), H(kExec));
        for (uint32_t b = 0; b < 7; ++b)
            for (uint32_t k = 0; k < 2; ++k) {
                uint32_t& r = g.ij[b >> 2][b & 3u][k];
                r = kNone;
                if (b == 3 || !(ena >> b & 1u)) continue;
                r = g.vreg(Rc::kV);
                g.copy(R(r), R(g.fixed(Rc::kV, at(b) + k)));
            }
        if (interp_off) g.r_yscale = g.vreg(Rc::kS), g.copy(R(g.r_yscale), R(g.fixed(Rc::kS, 5)));
        if (interp_ops && (opts.raster & kGcnFsTwoSide)) g.r_face = g.vreg(Rc::kV), g.copy(R(g.r_face), R(g.fixed(Rc::kV, ff)));
        auto ij_of = [&](const S::Io& in, uint32_t k) {
            return R(g.ij[in.interp == S::Interp::kNoPerspective ? 1 : 0][loc_of(in)][k]);
        };
        uint32_t param = 0;
        // stipple: bit x % 32 of the row at (y % 32) * 4 in the stipple V#; the pixel stays a helper lane (only
        // r_live drops it) so derivatives of its quad hold
        if (stip) {
            const Opd xi = g.tv(), yi = g.tv(), off = g.tv(), off4 = g.tv(), row = g.tv(), bit = g.tv(), b1 = g.tv();
            const Opd desc = g.smrd(kSmLoad4, R(g.r_tab), kGcnStippleDescDw * 4u, 4);
            g.valu(VOp::kCvtU32F32, xi, R(g.fixed(Rc::kV, pos)));
            g.valu(VOp::kCvtU32F32, yi, R(g.fixed(Rc::kV, pos + 1u)));
            g.valu(VOp::kAnd, off, H(128u + 31u), yi);
            g.valu(VOp::kLshlrev, off4, H(128u + 2u), off);
            g.wait_lgkm();
            g.mubuf(kBufLoad1, row, off4, desc, H(kInl0), 0, kFOffen);
            g.wait_vm();
            g.valu(VOp::kLshrrev, bit, xi, row);
            g.valu(VOp::kAnd, b1, H(128u + 1u), bit);
            const Opd gap = R(g.vreg(Rc::kS, 2, 2));
            g.valu(VOp::kCmpEqU, gap, H(kInl0), b1);
            if (stip != kGcnFsStipple) { // one face fills: front where FRONT_FACE is positive
                const Opd face = R(g.vreg(Rc::kS, 2, 2));
                g.valu(VOp::kCmpLtF, face, H(kInl0), R(g.fixed(Rc::kV, ff)));
                g.sop2(stip == kGcnFsStippleFront ? kSAndB64 : kSAndn2B64, gap, gap, face);
            }
            g.has_kill_or_ret = true;
            g.sop2(kSAndn2B64, R(g.r_live), R(g.r_live), gap);
        }
        if (!g.in_param.resize(n_in)) return false;
        for (uint32_t i = 0; i < n_in; ++i) {
            const S::Io& in = ir.inputs[i];
            g.in_param[i] = -1;
            auto zero = [&](uint8_t from) {
                for (uint8_t c = from; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), H(kInl0));
            };
            if (in.sem == S::Sem::kFragCoord || in.sem == S::Sem::kSamplePos) {
                // y = POS_Y * s5 + s4 (pipe::coord_rows), w = 1 / POS_W; the sample position: their fractions (POS
                // at the sample with POS_FLOAT_LOCATION)
                const bool sp = in.sem == S::Sem::kSamplePos;
                const Opd ty = g.tv(), y = sp ? g.tv() : R(g.io_reg(g.in_vr, i, 1));
                g.valu(VOp::kMulF, ty, R(g.fixed(Rc::kS, 5)), R(g.fixed(Rc::kV, pos + 1u)));
                g.valu(VOp::kAddF, y, R(g.fixed(Rc::kS, 4)), ty);
                if (sp) {
                    g.valu(VOp::kFract, R(g.io_reg(g.in_vr, i, 0)), R(g.fixed(Rc::kV, pos)));
                    g.valu(VOp::kFract, R(g.io_reg(g.in_vr, i, 1)), y);
                    zero(2);
                    continue;
                }
                g.copy(R(g.io_reg(g.in_vr, i, 0)), R(g.fixed(Rc::kV, pos)));
                g.copy(R(g.io_reg(g.in_vr, i, 2)), R(g.fixed(Rc::kV, pos + 2u)));
                g.valu(VOp::kRcp, R(g.io_reg(g.in_vr, i, 3)), R(g.fixed(Rc::kV, pos + 3u)));
                continue;
            }
            if (in.sem == S::Sem::kHelper) { // the lanes s_wqm added, and those the stipple leaves out
                g.valu(VOp::kCndmask, R(g.io_reg(g.in_vr, i, 0)), H(193u), H(kInl0), R(g.r_live));
                zero(1);
                continue;
            }
            if (in.sem == S::Sem::kFrontFace) {
                g.valu(VOp::kCmpLtF, H(kVcc), H(kInl0), R(g.fixed(Rc::kV, ff)));
                g.valu(VOp::kCndmask, R(g.io_reg(g.in_vr, i, 0)), H(kInl0), H(193u), H(kVcc));
                zero(1);
                continue;
            }
            // ANCILLARY bits 8..11: the sample; the coverage of the pixel, of its sample when shading per sample
            if (in.sem == S::Sem::kSampleId || (in.sem == S::Sem::kSampleMask && per_sample)) {
                const Opd sid = in.sem == S::Sem::kSampleId ? R(g.io_reg(g.in_vr, i, 0)) : g.tv();
                g.valu(VOp::kBfeU, sid, R(g.fixed(Rc::kV, anc)), H(128u + 8u), H(128u + 4u));
                if (in.sem == S::Sem::kSampleMask) {
                    const Opd bit = g.tv();
                    g.valu(VOp::kLshlrev, bit, sid, H(128u + 1u));
                    g.valu(VOp::kAnd, R(g.io_reg(g.in_vr, i, 0)), bit, R(g.fixed(Rc::kV, cov)));
                }
                zero(1);
                continue;
            }
            if (in.sem == S::Sem::kSampleMask) {
                g.copy(R(g.io_reg(g.in_vr, i, 0)), R(g.fixed(Rc::kV, cov)));
                zero(1);
                continue;
            }
            // point coordinates: a parameter the SPI fills with the sprite's (s, t, 0, 1) (PT_SPRITE_TEX)
            if (varying(in.sem)) {
                if (param >= GcnPipeShader::kMaxParams) return false;
                const bool ints = in.sem == S::Sem::kPrimitiveId || in.sem == S::Sem::kLayer || in.sem == S::Sem::kViewport;
                const S::Interp interp = ints ? S::Interp::kFlat : in.interp;
                const bool flat = flat_in(in);
                out_meta.varyings[param] = {in.sem, in.index, interp};
                g.in_param[i] = static_cast<int32_t>(param);
                for (uint8_t c = 0; c < 4; ++c)
                    g.intrp(R(g.io_reg(g.in_vr, i, c)), param, c, flat ? Opd{} : ij_of(in, 0), flat ? Opd{} : ij_of(in, 1));
                ++param;
                // two-sided: the back colour in the next parameter replaces the front one on back faces
                if (in.sem == S::Sem::kColor && (opts.raster & kGcnFsTwoSide)) {
                    if (param >= GcnPipeShader::kMaxParams) return false;
                    out_meta.varyings[param] = {S::Sem::kBackColor, in.index, in.interp};
                    const Opd face = R(g.vreg(Rc::kS, 2, 2));
                    g.valu(VOp::kCmpLtF, face, H(kInl0), R(g.fixed(Rc::kV, ff)));
                    for (uint8_t c = 0; c < 4; ++c) {
                        const Opd b = g.tv();
                        g.intrp(b, param, c, flat ? Opd{} : ij_of(in, 0), flat ? Opd{} : ij_of(in, 1));
                        const Opd f = R(g.io_reg(g.in_vr, i, c));
                        g.valu(VOp::kCndmask, f, b, f, face);
                    }
                    ++param;
                }
                continue;
            }
            return false; // unsupported FS input semantic
        }
        out_meta.num_params = param;
    }
    g.prologue_end = static_cast<uint32_t>(g.code.size());

    const size_t n_inst = ir.code.size();
    for (size_t i = 0; i < n_inst; ++i) {
        const S::Inst& ins = ir.code[i];
        if (ins.op == S::Op::kRet && i + 1u == n_inst) break;
        if (!g.emit_inst(ins) || !g.ok) return false;
    }
    if (!g.ifs.empty() || !g.loops.empty()) return false;
    const uint32_t last = g.cur_blk();
    const uint32_t endb = g.new_block();
    g.edge(last, endb);
    for (uint32_t b : g.rets) g.edge(b, endb);
    if (g.has_kill_or_ret || g.fs || g.tcs) g.sop1(kSMovB64, H(kExec), R(g.r_live));
    if (g.fs && out_meta.uses_kill) { // all lanes killed: the NULL export with DONE and EXEC 0, as LLVM and ACO
        const uint32_t live = g.new_label();
        g.branch(kPExecnz, live);
        const Opd v[4] = {};
        g.exp(9u, v, 0x0, kFVm | kFDone);
        g.sopp(kPEnd);
        g.place_label(live);
    }

    // Exports. ES: the outputs the GS reads to their ESGS slots, k * 16 + c * 4 in a V# swizzled across the lanes
    // at the es2gs offset (radeonsi gfx6 layout); GS: GS_DONE
    if (ls) { // LS: the outputs the HS reads to their LDS slots at RelAutoIndex * stride (radeonsi)
        if (opts.ls_slots > 255u) return false;
        const uint32_t stride = opts.ls_slots ? opts.ls_slots * 16u + 4u : 0u;
        out_meta.lds_in_stride = static_cast<uint16_t>(stride);
        g.sop1(kSMovB32, H(kM0), H(inline_int(-1)));
        const Opd a = g.tv();
        g.valu(VOp::kMulLoU, a, L(stride), R(g.r_rp));
        for (uint32_t k = 0; k < opts.ls_slots; ++k)
            for (uint32_t i = 0; i < n_out; ++i) {
                if (ir.outputs[i].sem != opts.ls[k].sem || ir.outputs[i].index != opts.ls[k].index) continue;
                for (uint8_t c = 0; c < 4; ++c) g.ds(kDsWrite, {}, a, R(g.io_reg(g.out_vr, i, c)), k * 16u + c * 4u);
            }
    } else if (es) {
        out_meta.esgs_slots = static_cast<uint16_t>(opts.es_slots);
        const Opd ring = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxRingOff, 4);
        g.wait_lgkm();
        if (opts.es_slots > 255u) return false;
        for (uint32_t k = 0; k < opts.es_slots; ++k)
            for (uint32_t i = 0; i < n_out; ++i) {
                if (ir.outputs[i].sem != opts.es[k].sem || ir.outputs[i].index != opts.es[k].index) continue;
                for (uint8_t c = 0; c < 4; ++c)
                    g.mubuf(kBufStore1, R(g.io_reg(g.out_vr, i, c)), {}, ring, R(g.fixed(Rc::kS, es2gs_sgpr)),
                            k * 16u + c * 4u, static_cast<uint16_t>(kFStore | kFGlc | kFSlc));
            }
    } else if (g.gs) {
        g.sop1(kSMovB64, H(kExec), R(g.r_live)); // GS_DONE never with EXEC 0: every lane that started
        g.sopp(kPWait, 0x0F70u);
        g.gs_msg(kMsgGsDone);
    } else if (g.tcs) {
        if (!tcs_epilogue(g, opts)) return false;
    } else if (vtx) {
        int32_t pos_idx = -1, psize_idx = -1, layer_idx = -1, vp_idx = -1, clip_idx[2] = {-1, -1}, cull_idx[2] = {-1, -1};
        uint32_t params = 0;
        auto outv = [&](uint32_t o, uint8_t c) { return R(g.io_reg(g.out_vr, o, c)); };
        // Stream output (radeonsi's legacy streamout): lanes below the VGT's vertex count store their captured
        // components at (write index + lane) * stride + buffer offset * 4
        if (so) {
            out_meta.so_nbuf = static_cast<uint8_t>(so->nbuf);
            const Opd lane = g.tv(), lo = g.tv(), cnt = g.tv(), idx = g.tv();
            const uint32_t cfg = g.fixed(Rc::kS, ub), widx = g.fixed(Rc::kS, ub + 1u);
            g.valu(VOp::kMbcntLo, lo, H(193u), H(kInl0));
            g.valu(VOp::kMbcntHi, lane, H(193u), lo);
            g.valu(VOp::kBfeU, cnt, R(cfg), H(128u + 16u), H(128u + 7u));
            g.valu(VOp::kAddI, idx, R(widx), lane);
            const Opd in = R(g.vreg(Rc::kS, 2, 2));
            g.valu(VOp::kCmpGtU, in, cnt, lane);
            Opd off[abi::kPipeMaxStreamBuffers], vb[abi::kPipeMaxStreamBuffers];
            for (uint32_t b = 0; b < so->nbuf; ++b) { // lanes past the count store out of range (buffers < 2 GiB)
                const Opd t = g.tv(), u = g.tv(), sb = g.ts();
                off[b] = g.tv();
                g.valu(VOp::kMulLoU, t, L(so->buf[b].stride), idx);
                g.sop2(kSLshlB32, sb, R(g.fixed(Rc::kS, ub + 2u + b)), H(128u + 2u));
                g.valu(VOp::kAddI, u, sb, t);
                Opd inb = in;
                if (g.r_sid != kNone) { // buffers of other streams than the wave's store nothing
                    const Opd m = R(g.vreg(Rc::kS, 2, 2));
                    inb = R(g.vreg(Rc::kS, 2, 2));
                    g.valu(VOp::kCmpEqU, m, L(so->buf[b].stream), R(g.r_sid));
                    g.sop2(kSAndB64, inb, in, m);
                }
                g.valu(VOp::kCndmask, off[b], L(0x80000000u), u, inb);
                vb[b] = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxSoOff + b * 16u, 4);
            }
            g.wait_lgkm();
            for (uint32_t k = 0; k < so->ndecl; ++k) {
                const gpu::pipe::StreamDecl& sd = so->decl[k];
                uint32_t o = n_out;
                for (uint32_t i = 0; i < n_out; ++i)
                    if (ir.outputs[i].sem == sd.sem && ir.outputs[i].index == sd.index) o = i;
                if (o == n_out || sd.buffer >= so->nbuf || sd.first + sd.count > 4u || sd.offset + sd.count * 4u > 4096u)
                    return false;
                for (uint8_t c = 0; c < sd.count; ++c)
                    g.mubuf(kBufStore1, outv(o, static_cast<uint8_t>(sd.first + c)), off[sd.buffer], vb[sd.buffer], H(kInl0),
                            sd.offset + c * 4u, static_cast<uint16_t>(kFStore | kFOffen | kFGlc));
            }
            if (g.r_sid != kNone) { // vertices of streams above 0 are not rasterized: their waves end without exports
                const Opd save = R(g.vreg(Rc::kS, 2, 2)), m = R(g.vreg(Rc::kS, 2, 2));
                const uint32_t rast = g.new_label();
                g.valu(VOp::kCmpEqU, m, H(kInl0), R(g.r_sid));
                g.sop1(kSMovB64, save, H(kExec));
                g.sop2(kSAndB64, H(kExec), H(kExec), m);
                g.branch(kPExecnz, rast);
                g.sopp(kPWait, 0x0F70u);
                g.sopp(kPEnd);
                g.place_label(rast);
                g.sop1(kSMovB64, H(kExec), save);
            }
        }
        for (uint32_t i = 0; i < n_out; ++i) {
            const S::Io& o = ir.outputs[i];
            if (o.sem == S::Sem::kPosition) {
                pos_idx = static_cast<int32_t>(i);
            } else if (o.sem == S::Sem::kPointSize) {
                psize_idx = static_cast<int32_t>(i);
                out_meta.writes_point_size = true;
            } else if (o.sem == S::Sem::kClipDist && o.index < 2u) {
                clip_idx[o.index] = static_cast<int32_t>(i);
                out_meta.clip_dist_mask |= static_cast<uint8_t>(0xFu << (o.index * 4u));
            } else if (o.sem == S::Sem::kCullDist && o.index < 2u) {
                cull_idx[o.index] = static_cast<int32_t>(i);
            }
            if (o.sem == S::Sem::kGeneric || o.sem == S::Sem::kColor || o.sem == S::Sem::kTexCoord ||
                o.sem == S::Sem::kFog || o.sem == S::Sem::kBackColor || o.sem == S::Sem::kPrimitiveId ||
                o.sem == S::Sem::kLayer || o.sem == S::Sem::kViewport) {
                if (o.sem == S::Sem::kLayer) layer_idx = static_cast<int32_t>(i), out_meta.writes_layer = true;
                if (o.sem == S::Sem::kViewport) vp_idx = static_cast<int32_t>(i), out_meta.writes_viewport = true;
                if (params >= GcnPipeShader::kMaxParams) return false;
                out_meta.varyings[params] = {o.sem, o.index, o.interp};
                const Opd v[4] = {outv(i, 0), outv(i, 1), outv(i, 2), outv(i, 3)};
                g.exp(static_cast<uint8_t>(32u + params), v, 0xF, 0);
                ++params;
            }
        }
        if (vs_primid) {
            if (params >= GcnPipeShader::kMaxParams) return false;
            out_meta.varyings[params] = {S::Sem::kPrimitiveId, 0, S::Interp::kFlat};
            const Opd v[4] = {R(g.r_vsprim), {}, {}, {}};
            g.exp(static_cast<uint8_t>(32u + params++), v, 0x1, 0); // .x, an integer
        }
        // distances also as parameters for fragment shaders that read them, while parameters are left
        for (uint32_t i = 0; i < n_out && params < GcnPipeShader::kMaxParams; ++i) {
            const S::Io& o = ir.outputs[i];
            if (o.sem != S::Sem::kClipDist && o.sem != S::Sem::kCullDist) continue;
            out_meta.varyings[params] = {o.sem, o.index, o.interp};
            const Opd v[4] = {outv(i, 0), outv(i, 1), outv(i, 2), outv(i, 3)};
            g.exp(static_cast<uint8_t>(32u + params++), v, 0xF, 0);
        }
        out_meta.num_params = params;
        // position vectors after POS0 come packed in the order the PA takes them: misc (point size x, edge flag y,
        // layer z, viewport index w on GFX6-8), then clip distances 0..3 and 4..7 (radeonsi's VS_OUT_MISC_VEC_ENA,
        // VS_OUT_CCDIST0/1_VEC_ENA)
        uint8_t pos_n = 1;
        if (psize_idx >= 0 || layer_idx >= 0 || vp_idx >= 0 || r_edge != kNone) { // edge flag y, an integer
            const Opd v[4] = {psize_idx >= 0 ? outv(static_cast<uint32_t>(psize_idx), 0) : Opd{},
                              r_edge != kNone ? R(r_edge) : Opd{},
                              layer_idx >= 0 ? outv(static_cast<uint32_t>(layer_idx), 0) : Opd{},
                              vp_idx >= 0 ? outv(static_cast<uint32_t>(vp_idx), 0) : Opd{}};
            g.exp(static_cast<uint8_t>(12u + pos_n++), v,
                  (psize_idx >= 0 ? 0x1u : 0u) | (r_edge != kNone ? 0x2u : 0u) | (layer_idx >= 0 ? 0x4u : 0u) |
                      (vp_idx >= 0 ? 0x8u : 0u), 0);
        }
        // the 8 distances of the PA: clip distance k in slot k, cull distances packed behind the written clip
        // components (radeonsi's culldist_mask << num_clipdist)
        Opd dist[8] = {};
        for (uint32_t c = 0; c < 2; ++c)
            if (clip_idx[c] >= 0)
                for (uint8_t k = 0; k < 4; ++k) dist[c * 4u + k] = outv(static_cast<uint32_t>(clip_idx[c]), k);
        if (cull_idx[0] >= 0 || cull_idx[1] >= 0) {
            uint32_t clip_n = 0;
            for (uint32_t c = 0; c < 2; ++c)
                if (clip_idx[c] >= 0) {
                    const uint8_t m = ir.outputs[static_cast<uint32_t>(clip_idx[c])].mask & 0xFu;
                    if (m) clip_n = c * 4u + (32u - static_cast<uint32_t>(__builtin_clz(m)));
                }
            out_meta.clip_dist_mask &= static_cast<uint8_t>((1u << clip_n) - 1u);
            for (uint32_t c = 0; c < 2; ++c)
                for (uint8_t k = 0; cull_idx[c] >= 0 && k < 4; ++k) {
                    if (!(ir.outputs[static_cast<uint32_t>(cull_idx[c])].mask >> k & 1u)) continue;
                    const uint32_t slot = clip_n + c * 4u + k;
                    if (slot >= 8u) return false;
                    dist[slot] = outv(static_cast<uint32_t>(cull_idx[c]), k);
                    out_meta.cull_dist_mask |= static_cast<uint8_t>(1u << slot);
                }
        }
        for (uint32_t c = 0; c < 2; ++c) {
            const uint32_t m = ((out_meta.clip_dist_mask | out_meta.cull_dist_mask) >> (c * 4u)) & 0xFu;
            if (!m) continue;
            const Opd v[4] = {dist[c * 4u], dist[c * 4u + 1u], dist[c * 4u + 2u], dist[c * 4u + 3u]};
            g.exp(static_cast<uint8_t>(12u + pos_n++), v, static_cast<uint8_t>(m), 0);
        }
        out_meta.pos_exports = pos_n;
        if (pos_idx >= 0) {
            const uint32_t o = static_cast<uint32_t>(pos_idx);
            const Opd v[4] = {outv(o, 0), outv(o, 1), outv(o, 2), outv(o, 3)};
            g.exp(12u, v, 0xF, kFDone); // POS0
        } else { // no position written (vertex shaders before a geometry shader that makes its own): (0, 0, 0, 1)
            const Opd z = g.vgpr(H(kInl0)), one = g.vgpr(L(0x3F800000u));
            const Opd v[4] = {z, z, z, one};
            g.exp(12u, v, 0xF, kFDone);
        }
    } else if (!g.cs) {
        Vec<uint32_t> mrt;
        int32_t depth_idx = -1, color1 = -1, mask_idx = -1;
        for (uint32_t i = 0; i < n_out; ++i) {
            const S::Io& o = ir.outputs[i];
            if (o.sem == S::Sem::kColor1) {
                color1 = static_cast<int32_t>(i);
                out_meta.writes_color1 = true;
            } else if (opts.dual_src && o.sem == S::Sem::kColor && o.index > 0u) {
                continue; // dual-source blending draws target 0 only
            } else if (o.sem == S::Sem::kColor && o.index < 8u) {
                out_meta.mrt_mask |= static_cast<uint8_t>(1u << o.index);
                mrt.push(i);
            } else if (o.sem == S::Sem::kDepth) {
                depth_idx = static_cast<int32_t>(i);
                out_meta.writes_depth = true;
            } else if (o.sem == S::Sem::kSampleMask) {
                mask_idx = static_cast<int32_t>(i);
                out_meta.writes_mask = true;
            }
        }
        // MRT exports in the SPI_SHADER_COL_FORMAT of their target (ZERO: none)
        struct Mrt {
            uint8_t target;
            uint32_t o, fmt;
        };
        Vec<Mrt> exps;
        auto add = [&](uint8_t target, uint32_t o) {
            const uint32_t f = opts.col_fmt == kGcnColFmtAuto ? (opts.exp_f32 ? kGcnSpi32Abgr : kGcnSpiFp16Abgr)
                                                              : (opts.col_fmt >> (target * 4u)) & 0xFu;
            if (f != kGcnSpiZero && !exps.push({target, o, f})) g.ok = false;
        };
        if (!mrt.empty() && out_meta.color0_all && opts.rt_count > 1u) {
            for (uint8_t rt = 0; rt < opts.rt_count; ++rt) add(rt, mrt[0]);
        } else {
            for (uint32_t k = 0; k < mrt.size(); ++k) add(ir.outputs[mrt[k]].index, mrt[k]);
        }
        // one colour unwritten: the other stands in for it (gpu::sw blends colour 0 as the second one)
        int32_t color0 = -1;
        for (uint32_t k = 0; k < mrt.size() && color0 < 0; ++k)
            if (ir.outputs[mrt[k]].index == 0u) color0 = static_cast<int32_t>(mrt[k]);
        if (opts.dual_src && color0 < 0 && color1 >= 0) out_meta.mrt_mask |= 1u, add(0u, static_cast<uint32_t>(color1));
        if (opts.dual_src && color1 < 0) color1 = color0;
        if (opts.dual_src && color1 >= 0) out_meta.mrt_mask |= 2u, add(1u, static_cast<uint32_t>(color1));
        auto emit_mrt = [&](const Mrt& e, bool done) {
            Opd v[4];
            for (uint8_t c = 0; c < 4; ++c) v[c] = R(g.io_reg(g.out_vr, e.o, c));
            if (opts.clamp_mask >> e.target & 1u) // to [0, 1] (NaN to 0, as v_max_f32 picks the number)
                for (uint8_t c = 0; c < 4; ++c) {
                    const Opd lo = g.tv(), hi = g.tv();
                    g.valu(VOp::kMaxF, lo, H(kInl0), v[c]);
                    g.valu(VOp::kMinF, hi, H(kInlF1), lo);
                    v[c] = hi;
                }
            const uint16_t fl = static_cast<uint16_t>(kFVm | (done ? kFDone : 0));
            uint8_t en = 0xF;
            VOp pk = VOp::kPkrtz;
            switch (e.fmt) {
                case kGcnSpi32R: en = 0x1; break;
                case kGcnSpi32Gr: en = 0x3; break;
                case kGcnSpi32Ar: en = 0x9; break;
                case kGcnSpi32Abgr: break;
                case kGcnSpiUnorm16Abgr: pk = VOp::kPknormU16; break;
                case kGcnSpiSnorm16Abgr: pk = VOp::kPknormI16; break;
                case kGcnSpiUint16Abgr: pk = VOp::kPkU16U32; break;
                case kGcnSpiSint16Abgr: pk = VOp::kPkI16I32; break;
                default: break; // FP16_ABGR
            }
            if (e.fmt <= kGcnSpi32Ar || e.fmt == kGcnSpi32Abgr) {
                g.exp(e.target, v, en, fl);
                return;
            }
            const Opd lo = g.tv(), hi = g.tv();
            g.valu(pk, lo, v[0], v[1]);
            g.valu(pk, hi, v[2], v[3]);
            const Opd pv[4] = {lo, hi, {}, {}};
            g.exp(e.target, pv, 0xF, static_cast<uint16_t>(fl | kFCompr));
        };
        if (depth_idx < 0 && mask_idx >= 0) { // MRTZ of the sample mask alone: UINT16_ABGR, B in vsrc1 (radeonsi)
            const Opd v[4] = {{}, R(g.io_reg(g.out_vr, static_cast<uint32_t>(mask_idx), 0)), {}, {}};
            g.exp(8u, v, 0xC, static_cast<uint16_t>(kFVm | kFCompr | (exps.empty() ? kFDone : 0)));
        } else if (depth_idx >= 0 || mask_idx >= 0) { // MRTZ: depth in R, the sample mask in B (SPI_SHADER_32_ABGR)
            Opd v[4] = {};
            if (depth_idx >= 0) v[0] = R(g.io_reg(g.out_vr, static_cast<uint32_t>(depth_idx), 0));
            if (mask_idx >= 0) v[2] = R(g.io_reg(g.out_vr, static_cast<uint32_t>(mask_idx), 0));
            const uint8_t en = static_cast<uint8_t>((depth_idx >= 0 ? 1u : 0u) | (mask_idx >= 0 ? 4u : 0u));
            g.exp(8u, v, en, static_cast<uint16_t>(kFVm | (exps.empty() ? kFDone : 0)));
        } else if (exps.empty()) {
            const Opd v[4] = {};
            g.exp(9u, v, 0x0, kFVm | kFDone); // NULL target
        }
        for (uint32_t k = 0; k < exps.size(); ++k) emit_mrt(exps[k], k + 1u == exps.size());
    }
    g.sopp(kPEnd);
    if (!g.ok) return false;

    // Constant and storage buffer V#s in the prologue
    {
        Vec<MInst> loads;
        auto load = [&](uint32_t v) {
            if (v == kNone) return;
            MInst m = g.remat[g.regs[v].remat];
            m.d = R(v);
            loads.push(m);
        };
        for (uint32_t v : g.cb_desc) load(v);
        for (uint32_t v : g.sb_desc) load(v);
        for (uint32_t v : g.im_desc) load(v);
        for (uint32_t v : g.im_geo) load(v);
        if (!loads.empty()) {
            MInst w;
            w.k = Mk::kSopp, w.op = kPWait, w.a = 0x007Fu;
            loads.push(w);
        }
        if (!insert_at(g, g.prologue_end, loads)) return false;
    }

    // Temps read before any write hold 0, as in the IR
    if (!cg_zero_entry_temps(g)) return false;

    return cg_ra_and_encode(g, gen, ir, opts, hw_sgprs, hw_vgprs, out_prog, out_meta);
}

} // namespace fb::gcn
