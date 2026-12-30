// Wave32 vertex compilation for interleaved attributes, uniforms and current values.
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "drivers/amd-rdna/rdna_vertex.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using namespace fb::rdna;
using namespace gpu::shader;

int main() {
    Module vs, fs;
    vs.stage = Stage::kVertex;
    fs.stage = Stage::kFragment;
    const auto pos = isrc(vs.input(Sem::kGeneric, 0));
    const auto normal = isrc(vs.input(Sem::kGeneric, 2));
    const auto color = isrc(vs.input(Sem::kGeneric, 3));
    const auto col = odst(vs.output(Sem::kColor));
    const auto clip = odst(vs.output(Sem::kPosition));
    fs.input(Sem::kColor);
    fs.input(Sem::kTexCoord); // never written by the VS
    vs.cbuf(3, 5);
    const auto r = vs.temp();
    for (uint8_t i = 0; i < 4; ++i) {
        const auto c = csrc(3, i);
        const auto v = swizzled(pos, swz_rep(i));
        if (i) vs.emit(Op::kMad, rdst(r), c, v, rsrc(r));
        else vs.emit(Op::kMul, rdst(r), c, v);
    }
    vs.emit(Op::kMov, clip, rsrc(r));
    vs.emit(Op::kDp3, rdst(r, 1), normal, csrc(3, 4));
    vs.emit(Op::kMov, col, color);
    vs.emit(Op::kIf, {}, rsrc(r));
    vs.emit(Op::kRet);
    vs.emit(Op::kEndIf);
    vs.emit(Op::kMov, col, msrc(vs.imm_f(0, 0, 0, 1)));

    gpu::pipe::State st;
    st.vs_ir = &vs;
    st.fs_ir = &fs;
    st.nattrib = 2;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32Float, 0};
    st.attrib[1] = {2, 0, abi::PipeFmt::kR32G32Float, 12};
    st.vb[0].stride = 20;
    VertexShader shader;
    for (Isa target : {Isa::kGfx101, Isa::kGfx103, Isa::kGfx11, Isa::kGfx12}) {
        assert(compile_vertex(target, st, 0, shader) && !shader.instance_id);
        assert(shader.num_vgprs == wave32_vgpr_alloc(target, 40));
        for (uint32_t w : shader.code)
            std::printf("0x%02x 0x%02x 0x%02x 0x%02x\n", w & 255, w >> 8 & 255, w >> 16 & 255, w >> 24);
        std::puts("end");
        // General linking: the unlinked texture coordinate first, then the colour.
        const uint8_t linked[] = {1, 0};
        assert(compile_vertex(target, st, linked, 2, shader));
        assert(shader.num_vgprs == wave32_vgpr_alloc(target, 40));
        for (uint32_t w : shader.code)
            std::printf("0x%02x 0x%02x 0x%02x 0x%02x\n", w & 255, w >> 8 & 255, w >> 16 & 255, w >> 24);
        std::puts("end");
        // gl_VertexID: the record number plus the base after the V# table.
        Module vid;
        vid.stage = Stage::kVertex;
        const auto id = isrc(vid.input(Sem::kVertexId));
        const auto inst = isrc(vid.input(Sem::kInstanceId));
        const auto sum = vid.temp();
        vid.emit(Op::kIAdd, rdst(sum), id, inst);
        vid.emit(Op::kI2F, odst(vid.output(Sem::kPosition)), rsrc(sum));
        gpu::pipe::State ids = st;
        ids.vs_ir = &vid;
        assert(compile_vertex(target, ids, nullptr, 0, shader) && shader.instance_id);
        for (uint32_t w : shader.code)
            std::printf("0x%02x 0x%02x 0x%02x 0x%02x\n", w & 255, w >> 8 & 255, w >> 16 & 255, w >> 24);
        std::puts("end");
        // Instance rate attributes: the instance index divided by 1, 4 and 3.
        Module inst_vs;
        inst_vs.stage = Stage::kVertex;
        (void)inst_vs.temp(); // inputs from v20 as above
        for (uint8_t i = 0; i < 3; ++i) inst_vs.emit(Op::kMov, odst(inst_vs.output(i ? Sem::kGeneric : Sem::kPosition, i)),
                                                     isrc(inst_vs.input(Sem::kGeneric, i)));
        gpu::pipe::State ist = st;
        ist.vs_ir = &inst_vs;
        ist.nattrib = 3;
        for (uint8_t i = 0; i < 3; ++i) ist.attrib[i] = {i, static_cast<uint8_t>(i + 1), abi::PipeFmt::kR16G16B16A16Sscaled, 0};
        ist.vb[1].divisor = 1, ist.vb[2].divisor = 4, ist.vb[3].divisor = 3;
        assert(compile_vertex(target, ist, nullptr, 0, shader) && shader.instance_id);
        for (uint32_t w : shader.code)
            std::printf("0x%02x 0x%02x 0x%02x 0x%02x\n", w & 255, w >> 8 & 255, w >> 16 & 255, w >> 24);
        std::puts("end");
        const uint8_t beyond[] = {2};
        assert(!compile_vertex(target, st, beyond, 1, shader));
        assert(!compile_vertex(target, st, 1, shader) && shader.code.empty() && !shader.num_vgprs);
        // Formats, strides and alignment are the descriptor's (vertex_descriptor).
        st.attrib[1].fmt = abi::PipeFmt::kR16G16Float, st.attrib[1].offset = 2;
        assert(compile_vertex(target, st, 0, shader) && !shader.instance_id);
        st.attrib[1].fmt = abi::PipeFmt::kR32G32Float, st.attrib[1].offset = 12;
        fs.inputs[0].index = 1;
        assert(!compile_vertex(target, st, 0, shader));
        fs.inputs[0].index = 0;
        st.rs.clip_mask = 1;
        assert(compile_vertex(target, st, 0, shader));
        st.rs.clip_mask = 0;
    }
    {
        Module mixed;
        mixed.stage = Stage::kVertex;
        const auto v = isrc(mixed.input(Sem::kGeneric));
        mixed.emit(Op::kMov, odst(mixed.output(Sem::kPosition)), v);
        mixed.emit(Op::kMov, odst(mixed.output(Sem::kPointSize, 0, 1), 1), v);
        mixed.emit(Op::kMov, odst(mixed.output(Sem::kClipDist, 0, 7), 7), v);
        mixed.emit(Op::kMov, odst(mixed.output(Sem::kCullDist)), v);
        mixed.emit(Op::kMov, odst(mixed.output(Sem::kCullDist, 1, 1), 1), v);
        gpu::pipe::State state;
        state.vs_ir = &mixed, state.fs_ir = &fs;
        state.rs.clip_mask = 7, state.rs.flags = abi::kPipeRsProgPointSize;
        assert(compile_vertex(Isa::kGfx103, state, nullptr, 0, shader));
        assert(shader.point_size && shader.clip_mask == 7 && shader.cull_mask == 0xf8);
        mixed.outputs[2].mask = state.rs.clip_mask = 15;
        assert(!compile_vertex(Isa::kGfx103, state, nullptr, 0, shader));
    }
    vs.temp(64);
    assert(!compile_vertex(Isa::kGfx103, st, 0, shader));
}
