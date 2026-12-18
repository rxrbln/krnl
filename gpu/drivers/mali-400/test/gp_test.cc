// Host checks for GP input assembly, shader specialization and clipping
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "core/util/geometry.h"
#include "drivers/mali-400/gp_lower.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>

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
    static fb::gp::Compiler compiler;
    fb::gp::AttributeBounds bounds;
    assert(bounds.measure(in, false));
    auto compile = [&] { return compiler.compile(st, bounds, {Sem::kColor}, false, {0, 0, 64, 64}); };
    assert(compile() && compiler.bounds[0].hi == 56 && compiler.program.count);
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
    vs.code[0].exact = true;
    assert(!compile());
    std::puts("Mali GP input and compiler checks passed");
}
