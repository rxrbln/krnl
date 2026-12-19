// Host checks of RDNA code generation through the libGL and libvk shader frontends.
// SPDX-License-Identifier: GPL-2.0-only

#include "host_alloc.h"
#include "core/shader/glsl.h"
#include "core/shader/spirv.h"
#include "drivers/amd-rdna/rdna_cg.h"
#include "vksuite/shaders.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>

namespace {

using namespace gpu::shader;
using namespace fb::rdna;

void check(Isa isa, const Module& m) {
    ComputeShader cs;
    if (!compile_compute(isa, m, cs)) {
        char text[8192];
        dump(m, text, sizeof(text));
        std::fprintf(stderr, "compile failed\n%s\n", text);
        std::abort();
    }
    assert(cs.lds_bytes == m.shared_bytes && !cs.code.empty() && cs.num_vgprs <= 256);
    assert(cs.code.back() == (isa == Isa::kGfx11 ? 0xbfb00000u : 0xbf810000u));
    for (uint32_t w : cs.code)
        std::printf("0x%02x 0x%02x 0x%02x 0x%02x\n", w & 255, w >> 8 & 255, w >> 16 & 255, w >> 24);
}

template <size_t N> void vulkan(Isa isa, const uint32_t (&spv)[N]) {
    Module m;
    SpirvOptions opt;
    opt.stage = Stage::kCompute;
    assert(spirv_to_ir(spv, N, opt, m));
    check(isa, m);
}

void gather() {
    Module m;
    m.stage = Stage::kCompute;
    m.sampler(0, TexTarget::k2D);
    const auto coord = msrc(m.imm_f(0.5f, 0.5f, 0, 0));
    const auto dst = rdst(m.temp());
    for (uint32_t c = 0; c < 4; ++c) {
        auto& i = m.emit(Op::kTg4, dst, coord, msrc(m.imm_u(c, 0, 0, 0)));
        i.offset[0] = c == 3 ? -1 : 0;
    }
    check(Isa::kGfx103, m);
}

void gl(Isa isa) {
    constexpr char src[] =
        "#version 430\n"
        "layout(local_size_x = 8, local_size_y = 4) in;\n"
        "layout(std430, binding = 0) buffer A { uvec2 a[]; };\n"
        "void main() { uint i = gl_GlobalInvocationID.x + gl_GlobalInvocationID.y * 8u; uvec2 t = a[i];\n"
        "  t.xy = t.yx; a[i] = t * 5u + gl_WorkGroupID.xy; }\n";
    glsl::Options opt;
    opt.max_version = 430;
    opt.compute = opt.storage_buffers = true;
    opt.max_group_invocations = 1024;
    opt.max_shared_bytes = 65536;
    for (unsigned k = 0; k < 3; ++k) opt.max_group_size[k] = 1024, opt.max_group_count[k] = 65535;
    opt.max_storage_blocks[static_cast<unsigned>(Stage::kCompute)] = 16;
    opt.max_combined_storage_blocks = opt.max_storage_bindings = opt.max_shader_outputs = 16;
    opt.max_storage_block_size = 1u << 27;
    glsl::Shader sh;
    glsl::Program p;
    assert(glsl::compile(Stage::kCompute, src, sizeof(src) - 1, opt, sh) && glsl::link_compute(sh, p));
    check(isa, p.vs);
}

// One wave with a distinct trip count per lane. Odd lanes continue, even
// lanes add the counter. Only odd lanes see lane 3 voting true.
void control(Isa isa) {
    Module m;
    m.stage = Stage::kCompute;
    m.local_size[0] = 32;
    m.sbuf(0, true);
    const auto id = isrc(m.input(Sem::kLocalIndex), swz_rep(0));
    const auto k = m.temp(), cond = m.temp(), result = m.temp(), addr = m.temp();
    auto imm = [&](uint32_t x) { return msrc(m.imm_u(x, x, x, x)); };
    auto field = [&](uint8_t c) { return rdst(result, static_cast<uint8_t>(1u << c)); };
    m.emit(Op::kUDiv, field(0), imm(~0u), id);
    m.emit(Op::kUMod, field(1), imm(~0u), id);
    m.emit(Op::kLoop);
    m.emit(Op::kIEq, rdst(cond, 1), rsrc(k), id);
    m.emit(Op::kIf, {}, rsrc(cond));
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    m.emit(Op::kIAdd, rdst(k, 1), rsrc(k), imm(1));
    m.emit(Op::kAnd, rdst(cond, 1), rsrc(k), imm(1));
    m.emit(Op::kIf, {}, rsrc(cond));
    m.emit(Op::kCont);
    m.emit(Op::kEndIf);
    m.emit(Op::kIAdd, field(2), rsrc(result), rsrc(k, swz_rep(0)));
    m.emit(Op::kEndLoop);
    m.emit(Op::kAnd, rdst(cond, 1), id, imm(1));
    m.emit(Op::kIEq, rdst(k, 1), id, imm(3));
    m.emit(Op::kIf, {}, rsrc(cond));
    m.emit(Op::kVoteAny, field(3), rsrc(k));
    m.emit(Op::kElse);
    m.emit(Op::kVoteAny, field(3), rsrc(k));
    m.emit(Op::kEndIf);
    m.emit(Op::kIEq, rdst(cond, 1), id, imm(31));
    m.emit(Op::kIf, {}, rsrc(cond));
    m.emit(Op::kRet);
    m.emit(Op::kEndIf);
    m.emit(Op::kShl, rdst(addr, 1), id, imm(4));
    m.emit(Op::kStG, {}, rsrc(addr), rsrc(result));
    check(isa, m);
}

void alu(Isa isa) {
    Module m;
    m.stage = Stage::kCompute;
    const Src a = msrc(m.imm_f(1.25f, 2, 3, -4)), b = msrc(m.imm_f(1.5f, 1, -2, 3));
    const auto r = m.temp();
    for (unsigned n = 0; n < static_cast<unsigned>(Op::kCount); ++n) {
        const auto op = static_cast<Op>(n);
        const auto& info = op_info(op);
        if (info.cls != OpClass::kF && info.cls != OpClass::kAny && info.cls != OpClass::kI) continue;
        if (op == Op::kDdx || op == Op::kDdy || is_interp(op)) continue;
        m.emit(op, rdst(r, 1), a, info.srcs >= 2 ? b : Src{}, info.srcs == 3 ? rsrc(r) : Src{});
    }
    check(isa, m);
}

void rejection(Isa isa) {
    Module m;
    m.stage = Stage::kCompute;
    ComputeShader cs;
    assert(compile_compute(isa, m, cs));
    m.emit(Op::kLdG, rdst(m.temp()), msrc(m.imm_u(0, 0, 0, 0)));
    assert(!compile_compute(isa, m, cs) && cs.code.empty() && !cs.num_vgprs);
    m.sbuf(0, false);
    assert(compile_compute(isa, m, cs));
    m.temp(64);
    assert(!compile_compute(isa, m, cs) && cs.code.empty());
    m.temps = 1;
    m.cbuf(16, 1);
    m.emit(Op::kMov, rdst(0), csrc(16, 0));
    assert(!compile_compute(isa, m, cs) && cs.code.empty());
}

} // namespace

int main(int argc, char** argv) {
    assert(argc == 2);
    const auto isa = static_cast<Isa>(std::atoi(argv[1]));
    rejection(isa);
    control(isa);
    gl(isa);
    vulkan(isa, kSpv_ssbo_comp);
    vulkan(isa, kSpv_atomic_comp);
    vulkan(isa, kSpv_satomic_comp);
    vulkan(isa, kSpv_shared_comp);
    vulkan(isa, kSpv_indirect_comp);
    vulkan(isa, kSpv_exchange_comp);
    vulkan(isa, kSpv_scratch_comp);
    if (isa == Isa::kGfx103) gather();
    alu(isa);
}
