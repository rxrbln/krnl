// Host checks for GP input assembly, shader specialization and clipping
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "core/util/geometry.h"
#include "drivers/mali-400/gp_lower.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

int main() {
    using namespace gpu::shader;
    namespace fm = gpu::fmath;
    Module vs;
    const auto v = isrc(vs.input(Sem::kGeneric));
    const auto pos = odst(vs.output(Sem::kPosition));
    const auto col = odst(vs.output(Sem::kColor));
    vs.cbuf(0, 2);
    vs.emit(Op::kMul, pos, v, csrc(0, 0));
    vs.emit(Op::kMov, col, v);
    gpu::pipe::State st;
    st.vs_ir = &vs;
    st.vp = {0, 64, 64, -64, 0, 1};
    uint8_t uniforms[32]{};
    for (unsigned i = 0; i < 4; ++i) abi::wr_le32(uniforms + i * 4, fm::bits(1));
    st.cb[0][0] = {uniforms, {}, sizeof(uniforms)};
    uint8_t vertices[4][16]{};
    for (unsigned i = 0; i < 4; ++i) {
        abi::wr_le32(vertices[i], fm::bits(i / 4.0f));
        abi::wr_le32(vertices[i] + 4, fm::bits(i & 1));
        abi::wr_le32(vertices[i] + 8, fm::bits(0.5f));
        abi::wr_le32(vertices[i] + 12, fm::bits(1));
    }
    const uint8_t indices[] = {0, 1, 2, 3, 255, 3, 2, 1};
    st.ib = {{uintptr_t(indices), sizeof(indices)}, 1, true, 255};
    st.vb[0] = {{uintptr_t(vertices), sizeof(vertices)}, 16};
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float};
    st.nattrib = 1;
    gpu::pipe::Draw d{abi::PipePrim::kTriangleStrip, true, 0, sizeof(indices)};
    gpu::pipe::GeometryKey original, key;
    assert(!key.capture(st, d, true));
    st.vb[0].version = 1;
    assert(!key.capture(st, d, true));
    st.ib.version = 2;
    assert(original.capture(st, d, true));
    auto changed = [&] { return key.capture(st, d, true) && !(key == original); };
    assert(!changed());
    ++st.vb[0].version;
    assert(changed());
    --st.vb[0].version;
    --st.vb[0].mem.size;
    assert(changed());
    ++st.vb[0].mem.size;
    ++st.vb[0].stride;
    assert(changed());
    --st.vb[0].stride;
    ++st.attrib[0].offset;
    assert(changed());
    --st.attrib[0].offset;
    ++st.ib.version;
    assert(changed());
    --st.ib.version;
    st.ib.restart = false;
    assert(changed());
    st.ib.restart = true;
    ++d.base_vertex;
    assert(changed());
    --d.base_vertex;
    st.rs.flags = abi::kPipeRsFlatFirst;
    assert(changed());
    st.rs.flags = 0;
    st.nattrib = 0;
    assert(original.capture(st, d, true));
    st.attrib_value[0][0] = 1;
    assert(changed());
    st.nattrib = 1;
    assert(original.capture(st, d, true));
    abi::wr_le32(uniforms, fm::bits(0.5f));
    assert(!changed()); // reuse inputs across different transforms
    abi::wr_le32(uniforms, fm::bits(1));
    fb::mali::Inputs in;
    // Compare the remapped triangle stream with the general assembler.
    // Enabling restart without a matching index selects the latter.
    {
        auto mesh = st;
        using F = abi::PipeFmt;
        const uint8_t ids[] = {255, 1, 2, 3, 1, 4, 2, 254};
        auto tri = d;
        tri.prim = abi::PipePrim::kTriangles;
        tri.first = 1;
        tri.base_vertex = -1;
        tri.count = 7; // incomplete last primitive
        mesh.ib = {{uintptr_t(ids), sizeof(ids)}, 1, false, 255};
        fb::mali::Inputs fast, ref;
        for (auto fmt : {F::kR32G32B32A32Float, F::kR32G32B32Float, F::kR32G32Float,
                         F::kR8G8B8A8Unorm, F::kR16G16Float}) {
            mesh.attrib[0].fmt = fmt;
            mesh.ib.restart = false;
            assert(!fast.prepare(mesh, tri, false, 5));
            assert(fast.prepare(mesh, tri, false, 6));
            mesh.ib.restart = true;
            assert(ref.prepare(mesh, tri, false, 6));
            assert(fast.indices.size() == 6 && fast.data.size() == 16);
            assert(ref.indices.size() == fast.indices.size() && ref.data.size() == fast.data.size());
            assert(!__builtin_memcmp(ref.indices.data(), fast.indices.data(), 12));
            assert(!__builtin_memcmp(ref.data.data(), fast.data.data(), 64));
        }
        // A stale map entry must not survive generation wrap or a
        // transition between indexed and sequential input.
        mesh.ib.restart = false;
        fast.generation = UINT16_MAX;
        assert(fast.prepare(mesh, tri, false, 6));
        assert(fast.generation == 1 && !__builtin_memcmp(fast.indices.data(), ref.indices.data(), 12));
        auto seq = tri;
        seq.first = 0;
        seq.count = 3;
        seq.indexed = false;
        assert(fast.prepare(mesh, seq));
        assert(fast.indices.size() == 3 && fast.indices[2] == 2);
        assert(fast.prepare(mesh, tri, false, 6));
        assert(!__builtin_memcmp(fast.data.data(), ref.data.data(), 64));
        mesh.ib.restart = false;
        mesh.attrib[0].fmt = F::kR32G32B32A32Float;
        --mesh.vb[0].mem.size;
        assert(!fast.prepare(mesh, tri));
        assert(fast.prepare(mesh, tri, false, 6, 0));
        for (float x : fast.data) assert(x == 0);
        mesh.vb[0].stride = 0;
        assert(fast.prepare(mesh, tri));
        mesh.nattrib = 0;
        mesh.attrib_value[0][0] = fm::bits(0.75f);
        assert(fast.prepare(mesh, tri) && fast.data[12] == 0.75f);
    }
    assert(!in.prepare(st, d, true, 8));
    assert(in.prepare(st, d, true, 9) && in.indices.size() == 9);
    const unsigned order[] = {0, 1, 2, 2, 1, 3, 3, 2, 1};
    for (unsigned j = 0; j < 9; ++j) {
        const auto* p = in.data.data() + in.indices[j] * 8;
        assert(p[0] == order[j] / 4.0f && p[4] == order[j / 3 * 3 + 2] / 4.0f);
    }
    st.rs.flags = abi::kPipeRsFlatFirst;
    assert(in.prepare(st, d, true) && in.data[in.indices[4] * 8 + 4] == 0.25f);
    st.vb[0].mem.size--;
    assert(!in.prepare(st, d));
    st.vb[0].mem.size++;
    assert(in.prepare(st, d));
    // Instance attributes use base_instance for every referenced vertex.
    // A zero stride also repeats one element, even for large vertex IDs.
    {
        fb::mali::Inputs packed;
        auto vb = st.vb[0];
        st.vb[0].divisor = 2;
        d.base_instance = 3;
        assert(packed.prepare(st, d, true));
        for (unsigned i = 0; i < packed.data.size(); i += 4) assert(packed.data[i] == 0.75f);
        ++st.attrib[0].offset;
        assert(!packed.prepare(st, d));
        st.attrib[0].offset = 16;
        st.vb[0].divisor = st.vb[0].stride = 0;
        d.base_instance = 0;
        d.base_vertex = 1000000;
        assert(packed.prepare(st, d));
        for (unsigned i = 0; i < packed.data.size(); i += 4) assert(packed.data[i] == 0.25f);
        st.vb[0] = vb;
        st.attrib[0].offset = 0;
        assert(!packed.prepare(st, d));
        d.base_vertex = 0;
    }
    // A restart index the index type cannot hold never restarts (GL 4.6 section 10.3.6): 0xffff is a vertex then
    {
        const auto saved_ib = st.ib;
        const auto saved_vb = st.vb[0];
        std::vector<uint8_t> many(65536 * 16);
        const uint16_t idx16[] = {0, 1, 2, 3, 0xffff, 3, 2, 1};
        st.vb[0] = {{uintptr_t(many.data()), many.size()}, 16};
        for (uint32_t ri : {0xffffffffu, 0xffffu}) {
            st.ib = {{uintptr_t(idx16), sizeof(idx16)}, 2, true, ri};
            fb::mali::Inputs in16;
            gpu::pipe::Draw d16{abi::PipePrim::kTriangleStrip, true, 0, 8};
            assert(in16.prepare(st, d16) && in16.indices.size() == (ri == 0xffffu ? 9u : 18u));
        }
        st.ib = saved_ib, st.vb[0] = saved_vb;
    }
    static fb::gp::Compiler compiler;
    fb::gp::AttributeBounds bounds;
    assert(bounds.measure(in, false));
    auto compile = [&] { return compiler.compile(st, bounds, {Sem::kColor}, false, {0, 0, 64, 64}); };
    assert(compile() && compiler.bounds[0].hi == 56 && compiler.program.count);
    // A changed viewport and origin must update both uniforms and bounds.
    st.vp = {12, 60, 32, -16, 0, 1};
    assert(compiler.compile(st, bounds, {Sem::kColor}, false, {8, 4, 64, 64}));
    assert(compiler.bounds[0].hi == 32 && compiler.bounds[1].lo == 40);
    st.vp = {0, 64, 64, -64, 0, 1};
    assert(compile() && compiler.bounds[0].hi == 56);
    // Reuse the specialized shader for a short prefix and the complete
    // draw. A vertex outside the prefix still forces homogeneous clipping.
    auto wider = bounds;
    wider.channels[3].lo = 0;
    assert(!compiler.prove(wider));
    assert(compiler.prove(bounds) && compiler.bounds[0].hi == 56);
    wider = bounds;
    ++wider.attribs;
    assert(!compiler.prove(wider));
    abi::wr_le32(uniforms, fm::bits(0.5f));
    assert(compile() && compiler.bounds[0].hi == 44);
    abi::wr_le32(uniforms + 12, fm::bits(0.25f));
    assert(!compile()); // z exceeds w, including on a cache hit
    abi::wr_le32(uniforms + 12, fm::bits(1));
    assert(compile());
    st.cb[0][0].bytes = 15;
    assert(!compile());
    st.cb[0][0].bytes = sizeof(uniforms);
    // A folded condition must specialize again when its uniform changes.
    const auto t = vs.temp();
    vs.emit(Op::kSeq, rdst(t), csrc(0, 1), msrc(vs.imm_f(0, 0, 0, 0)));
    vs.emit(Op::kIf, {}, rsrc(t));
    vs.emit(Op::kMov, pos, v);
    vs.emit(Op::kEndIf);
    assert(compile() && compiler.bounds[0].hi == 56);
    abi::wr_le32(uniforms + 16, fm::bits(1));
    assert(compile() && compiler.bounds[0].hi == 44);
    // A flat colour and smooth texture coordinates use distinct attribute
    // banks. Switching the provoking slot must invalidate the compiled VS.
    vs.emit(Op::kMov, odst(vs.output(Sem::kTexCoord)), v);
    const Io inputs[] = {{Sem::kColor}, {Sem::kTexCoord}};
    assert(in.prepare(st, d, true) && bounds.measure(in, true));
    for (unsigned mask : {1u, 2u, 3u, 1u}) {
        assert(compiler.compile_multi(st, bounds, inputs, 2, true, {0, 0, 64, 64}, mask));
        const auto& p = compiler.program;
        assert(p.count >= 8);
        for (unsigned lane = 0; lane < 8; ++lane) {
            const auto w = abi::le32_to_cpu(p.words[p.count - 8 + lane][1]);
            assert(((w >> 26) & 31u) == 16u + ((mask >> (lane / 4)) & 1u));
        }
    }
    assert(in.prepare(st, d) && bounds.measure(in, false));
    // A perspective transform with z = w - 1. Independent z and w
    // extrema fail even though every vertex is inside the depth planes.
    Module matrix;
    const auto a = matrix.input(Sem::kGeneric), tmp = matrix.temp();
    matrix.cbuf(0, 4);
    matrix.emit(Op::kMul, rdst(tmp), csrc(0, 0), isrc(a, swz_rep(0)));
    for (unsigned i = 1; i < 4; ++i)
        matrix.emit(Op::kMad, rdst(tmp), csrc(0, i), isrc(a, swz_rep(i)), rsrc(tmp));
    matrix.emit(Op::kMov, odst(matrix.output(Sem::kPosition)), rsrc(tmp));
    matrix.emit(Op::kMov, odst(matrix.output(Sem::kColor)), isrc(a));
    uint8_t coeff[64]{};
    auto set = [&](unsigned k, float x) { abi::wr_le32(coeff + 4 * k, fm::bits(x)); };
    set(0, 1); set(5, 1); set(10, 1); set(11, 1); set(14, -1);
    st.vs_ir = &matrix;
    st.cb[0][0] = {coeff, {}, sizeof(coeff)};
    auto project = [&](bool flat = false) {
        const Io color{Sem::kColor};
        assert(in.prepare(st, d, flat) && bounds.measure(in, flat));
        assert(compiler.specialize(st, &color, 1, flat, {0, 0, 64, 64}));
        assert(!compiler.prove(bounds));
        return compiler.projective() && compiler.prove_matrix(in);
    };
    for (unsigned i = 0; i < 4; ++i) abi::wr_le32(vertices[i] + 8, fm::bits(2 + 2 * i));
    assert(project() && compiler.bounds[0].lo <= 32 && compiler.bounds[0].hi >= 35 && compiler.bounds[0].hi < 36);
    assert(project(true) && compiler.bounds[1].lo <= 24 && compiler.bounds[1].hi >= 32);
    set(14, 1);
    assert(!project()); // changed uniform crosses the far plane
    set(14, -1);
    abi::wr_le32(vertices[3] + 8, fm::bits(0.75f));
    assert(project());
    st.rs.flags |= abi::kPipeRsClipHalfZ;
    assert(!project());
    st.rs.flags &= ~abi::kPipeRsClipHalfZ;
    abi::wr_le32(vertices[3] + 8, fm::bits(0.25f));
    assert(!project(true)); // clipped in the tail of the indexed draw
    abi::wr_le32(vertices[3] + 8, fm::bits(0));
    assert(!project());
    abi::wr_le32(vertices[3] + 8, fm::bits(8));
    set(0, 4096);
    assert(!project()); // guard band
    set(0, 1);
    matrix.code[1].src[1].swizzle = swz_rep(0);
    assert(!project()); // unrelated shader expression
    // A vec3 position uses a translation column, independent of attribute W.
    matrix.code[1].src[1].swizzle = swz_rep(1);
    matrix.code[3].op = Op::kAdd;
    matrix.code[3].src[1] = rsrc(tmp);
    matrix.code[3].src[2] = {};
    abi::wr_le32(vertices[3] + 12, fm::bits(-500));
    assert(project());
    set(14, 1);
    assert(!project());
    set(14, -1);

    // Model and projection remain separate. Changing the model on a
    // cached program must change the proof, including the indexed tail.
    Module pair;
    const auto xyz = pair.input(Sem::kGeneric);
    const auto flags = pair.input(Sem::kGeneric, 1);
    const auto world = pair.temp(), clip = pair.temp();
    pair.cbuf(0, 8);
    pair.emit(Op::kMul, rdst(world), csrc(0, 4), isrc(xyz, swz_rep(0)));
    for (unsigned i = 1; i < 3; ++i)
        pair.emit(Op::kMad, rdst(world), csrc(0, i + 4), isrc(xyz, swz_rep(i)), rsrc(world));
    pair.emit(Op::kAdd, rdst(world), csrc(0, 7), rsrc(world));
    pair.emit(Op::kMul, rdst(clip), csrc(0, 0), rsrc(world, swz_rep(0)));
    for (unsigned i = 1; i < 4; ++i)
        pair.emit(Op::kMad, rdst(clip), csrc(0, i), rsrc(world, swz_rep(i)), rsrc(clip));
    pair.emit(Op::kMov, odst(pair.output(Sem::kPosition)), rsrc(clip));
    pair.emit(Op::kMov, odst(pair.output(Sem::kColor)), rsrc(world));
    pair.emit(Op::kMov, odst(pair.output(Sem::kGeneric, 1)), isrc(flags));
    uint8_t matrices[128]{};
    __builtin_memcpy(matrices, coeff, sizeof(coeff));
    for (unsigned i = 0; i < 4; ++i) abi::wr_le32(matrices + 64 + 20 * i, fm::bits(1));
    st.vs_ir = &pair;
    st.cb[0][0] = {matrices, {}, sizeof(matrices)};
    assert(project());
    abi::wr_le32(matrices + 104, fm::bits(-1));
    abi::wr_le32(matrices + 120, fm::bits(7.75f));
    assert(!project());
    abi::wr_le32(matrices + 120, fm::bits(10));
    assert(project());

    // Dropping the flat integer input from the specialized fragment
    // program removes the corresponding vertex fetch, and only that one.
    st.nattrib = 2;
    st.attrib[1] = {1, 0, abi::PipeFmt::kR32Uint};
    assert(compiler.used_inputs == 1);
    assert(in.prepare(st, d, false, UINT16_MAX, compiler.used_inputs));
    const Io both[] = {{Sem::kColor}, {Sem::kGeneric, 1}};
    assert(compiler.specialize(st, both, 2, false, {0, 0, 64, 64}));
    assert(compiler.used_inputs == 3);
    assert(!in.prepare(st, d, false, UINT16_MAX, compiler.used_inputs));
    st.nattrib = 1;
    st.vs_ir = &vs;
    st.cb[0][0] = {uniforms, {}, sizeof(uniforms)};
    vs.code[0].exact = true;
    assert(!compile());
    std::puts("Mali GP input and compiler checks passed");
}
