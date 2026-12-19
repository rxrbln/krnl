// GFX10.3 native HW tessellation (merged LS-HS + TES) and geometry shader (merged ES-GS + Copy VS) tests.
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "drivers/amd-rdna/rdna_vertex.h"
#include <cassert>
#include <cstdio>

using namespace fb::rdna;
using namespace gpu::shader;

namespace {

void dump(const gpu::Vec<uint32_t>& code) {
    assert(!code.empty());
    for (uint32_t w : code)
        std::printf("0x%02x 0x%02x 0x%02x 0x%02x\n", w & 255, w >> 8 & 255, w >> 16 & 255, w >> 24);
    std::puts("end");
}

Module make_vs() {
    Module m;
    m.stage = Stage::kVertex;
    const auto p = isrc(m.input(Sem::kGeneric, 0));
    const auto c = isrc(m.input(Sem::kGeneric, 1));
    m.emit(Op::kMov, odst(m.output(Sem::kPosition)), p);
    m.emit(Op::kMov, odst(m.output(Sem::kColor)), c);
    return m;
}

Module make_tcs() {
    Module m;
    m.stage = Stage::kTessCtrl;
    m.patch_vertices = 3;
    const auto in_pos = m.input(Sem::kPosition);
    const auto in_col = m.input(Sem::kColor);
    const auto inv = isrc(m.input(Sem::kInvocationId));
    (void)m.input(Sem::kPrimitiveId);
    (void)m.input(Sem::kPatchVertices);
    const auto out_pos = odst(m.output(Sem::kPosition));
    const auto out_col = odst(m.output(Sem::kColor));
    const auto out_patch = odst(m.output(Sem::kPatch, 0));
    const auto out_outer = odst(m.output(Sem::kTessOuter));
    const auto out_inner = odst(m.output(Sem::kTessInner));
    const auto r = m.temp();
    m.emit(Op::kMov, rdst(r, 1), inv);
    // Copy per-vertex control point indexed by gl_InvocationID.
    Src p_in = isrc(in_pos);
    p_in.rel = r, p_in.rel_comp = 0;
    Src c_in = isrc(in_col);
    c_in.rel = r, c_in.rel_comp = 0;
    m.emit(Op::kMov, out_pos, p_in);
    m.emit(Op::kMov, out_col, c_in);
    m.emit(Op::kMov, out_patch, msrc(m.imm_f(1, 0.5f, 0.25f, 1)));
    m.emit(Op::kMov, out_outer, msrc(m.imm_f(4, 4, 4, 1)));
    m.emit(Op::kMov, out_inner, msrc(m.imm_f(2, 1, 1, 1)));
    m.emit(Op::kBarrier);
    return m;
}

Module make_tes() {
    Module m;
    m.stage = Stage::kTessEval;
    m.domain = Domain::kTriangles;
    m.spacing = Spacing::kEqual;
    m.ccw = true;
    const auto in_pos = m.input(Sem::kPosition);
    const auto in_col = m.input(Sem::kColor);
    const auto in_patch = isrc(m.input(Sem::kPatch, 0));
    const auto tc = isrc(m.input(Sem::kTessCoord));
    (void)m.input(Sem::kPrimitiveId);
    const auto out_pos = odst(m.output(Sem::kPosition));
    const auto out_col = odst(m.output(Sem::kColor));
    const auto acc = m.temp();
    Src p0 = isrc(in_pos); p0.buf = 0;
    Src p1 = isrc(in_pos); p1.buf = 1;
    Src p2 = isrc(in_pos); p2.buf = 2;
    m.emit(Op::kMul, rdst(acc), p0, swizzled(tc, swz_rep(0)));
    m.emit(Op::kMad, rdst(acc), p1, swizzled(tc, swz_rep(1)), rsrc(acc));
    m.emit(Op::kMad, rdst(acc), p2, swizzled(tc, swz_rep(2)), rsrc(acc));
    m.emit(Op::kMov, out_pos, rsrc(acc));
    Src c0 = isrc(in_col); c0.buf = 0;
    m.emit(Op::kMul, out_col, c0, in_patch);
    return m;
}

Module make_gs(GsPrim in_prim, uint8_t invocations, bool point_size) {
    Module m;
    m.stage = Stage::kGeometry;
    m.gs_in = in_prim;
    m.gs_out = GsPrim::kTriangles;
    m.gs_max_vertices = 3;
    m.gs_invocations = invocations;
    const auto in_pos = m.input(Sem::kPosition);
    const auto in_col = m.input(Sem::kColor);
    const auto pid = isrc(m.input(Sem::kPrimitiveId));
    const auto id = invocations > 1 ? isrc(m.input(Sem::kInvocationId)) : pid;
    const auto out_pos = odst(m.output(Sem::kPosition));
    const auto out_col = odst(m.output(Sem::kColor));
    const auto out_ps = point_size ? odst(m.output(Sem::kPointSize)) : Dst{};
    const uint32_t nv = gs_prim_vertices(in_prim);
    const uint32_t step = nv == 6 ? 2u : 1u;
    for (uint32_t k = 0; k < 3; ++k) {
        const uint32_t vi = (k * step) % nv;
        Src p = isrc(in_pos); p.buf = static_cast<uint8_t>(vi);
        Src c = isrc(in_col); c.buf = static_cast<uint8_t>(vi);
        m.emit(Op::kMov, out_pos, p);
        m.emit(Op::kMov, out_col, c);
        if (point_size) m.emit(Op::kI2F, out_ps, id);
        m.emit(Op::kEmit);
    }
    m.emit(Op::kEndPrim);
    return m;
}

} // namespace

int main() {
    Module vs = make_vs(), tcs = make_tcs(), tes = make_tes();
    Module fs;
    fs.stage = Stage::kFragment;
    fs.input(Sem::kColor);
    const uint8_t fs_in[] = {0};

    gpu::pipe::State st;
    st.vs_ir = &vs;
    st.tcs_ir = &tcs;
    st.tes_ir = &tes;
    st.fs_ir = &fs;
    st.nattrib = 2;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    st.attrib[1] = {1, 0, abi::PipeFmt::kR32G32B32A32Float, 16};
    st.vb[0].stride = 32;
    st.patch_vertices = 3;

    // 1. Tessellation: plan_tess + compile_lshs + compile_tes.
    TessLayout tl{};
    assert(plan_tess(vs, tcs, tes, 3, tl));
    assert(tl.in_cp == 3 && tl.out_cp == 3 && tl.num_patches == 10);
    assert(tl.ls_slots == 2 && tl.hs_v_slots == 2 && tl.hs_p_slots == 1);
    assert(tl.outer_out >= 0 && tl.inner_out >= 0);
    TessShader lshs{};
    VertexShader tes_sh{};
    assert(compile_lshs(Isa::kGfx103, st, vs, tcs, tes, tl, lshs));
    assert(lshs.num_vgprs >= 16 && lshs.num_vgprs <= 256 && lshs.lds_bytes == tl.lds_bytes);
    assert(compile_tes(Isa::kGfx103, st, tes, tl, fs_in, 1, tes_sh));
    assert(tes_sh.num_vgprs >= 16 && tes_sh.num_vgprs <= 256);
    dump(lshs.code);
    dump(tes_sh.code);

    // 2. VS + GS (triangles, 1 invocation).
    Module gs1 = make_gs(GsPrim::kTriangles, 1, false);
    GsLayout gl1{};
    assert(plan_gs(st, vs, gs1, fs_in, 1, gl1));
    assert(gl1.in_verts == 3 && gl1.es_slots == 2 && gl1.gs_out_slots == 2 && gl1.max_verts == 3);
    assert(gl1.es_verts_per_subgrp == 32 && gl1.gs_prims_per_subgrp == 16);
    GsShader esgs1{};
    VertexShader copy1{};
    assert(compile_esgs(Isa::kGfx103, st, vs, gs1, gl1, nullptr, esgs1));
    assert(compile_gs_copy(Isa::kGfx103, gl1, copy1));
    dump(esgs1.code);
    dump(copy1.code);

    // 3. VS + GS with two hardware invocations + triangles_adj (6 verts) + point size.
    st.rs.flags = abi::kPipeRsProgPointSize;
    Module gs2 = make_gs(GsPrim::kTrianglesAdj, 2, true);
    GsLayout gl2{};
    assert(plan_gs(st, vs, gs2, fs_in, 1, gl2));
    assert(gl2.in_verts == 6 && gl2.max_verts == 3 && gl2.point_size && gl2.pos1_slot == 1);
    GsShader esgs2{};
    VertexShader copy2{};
    assert(compile_esgs(Isa::kGfx103, st, vs, gs2, gl2, nullptr, esgs2));
    assert(compile_gs_copy(Isa::kGfx103, gl2, copy2));
    assert(copy2.point_size);
    dump(esgs2.code);
    dump(copy2.code);
    st.rs.flags = 0;

    // 4. Combined TES + GS (ES = TES).
    GsLayout gl3{};
    assert(plan_gs(st, tes, gs1, fs_in, 1, gl3));
    GsShader esgs3{};
    VertexShader copy3{};
    assert(compile_esgs(Isa::kGfx103, st, tes, gs1, gl3, &tl, esgs3));
    assert(compile_gs_copy(Isa::kGfx103, gl3, copy3));
    dump(esgs3.code);
    dump(copy3.code);

    // Geometry-rows uses one Wave32 with a separate 32-vertex strip per lane.
    Module rows = make_gs(GsPrim::kPoints, 32, false);
    rows.gs_max_vertices = 32;
    GsLayout row_layout{};
    assert(plan_gs(st, vs, rows, fs_in, 1, row_layout));
    assert(row_layout.gs_prims_per_subgrp == 1 && row_layout.max_verts == 32 && row_layout.gsvs_itemsize == 256);

    // Reject GFX11 and invalid layouts.
    assert(!compile_lshs(Isa::kGfx11, st, vs, tcs, tes, tl, lshs));
    assert(!compile_esgs(Isa::kGfx11, st, vs, gs1, gl1, nullptr, esgs1));
    assert(!compile_gs_copy(Isa::kGfx11, gl1, copy1));
}
