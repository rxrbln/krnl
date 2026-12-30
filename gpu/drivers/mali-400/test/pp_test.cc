// Host unit tests for Mali-400 PP VLIW compiler, render state/texture descriptors, and GP+PP job submission
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "fake-kernel.h"
#include "core/shader/ir.h"
#include "core/shader/jit.h"
#include "core/util/sw_pipe.h"
#include "core/util/sw_pipe_rast_jit.h"
#include "drivers/mali-400/driver.cc"
#include "drivers/mali-400/mali_render.cc"
#include "drivers/mali-400/pp_shader.cc"

// Minimal pass-through shader JIT stub for host tests without librivr
namespace gpu::shader::jit {
struct Compiled {
    uint32_t n_inputs = 0;
    struct Copy { uint32_t dst, src; } copies[16]{};
    uint32_t ncopies = 0;
};
Compiled* compile(const Module& m, const uint32_t*, const uint16_t*, const uint32_t*, uint32_t, uint32_t) {
    auto* c = new Compiled{};
    c->n_inputs = static_cast<uint32_t>(m.inputs.size());
    for (const auto& inst : m.code) {
        if (inst.op == Op::kMov && inst.dst.file == File::kOutput && inst.src[0].file == File::kInput && c->ncopies < 16u) {
            c->copies[c->ncopies++] = {inst.dst.index, inst.src[0].index};
        }
    }
    return c;
}
void destroy(Compiled* c) { delete c; }
uint32_t state_regs(const Module&) { return 0; }
void run(const Compiled* c, RunCtx* ctx) {
    if (!c || !ctx) return;
    const uint32_t out_base = ctx->in_base + c->n_inputs;
    for (uint32_t g = 0; g < ctx->ng; ++g) {
        for (uint32_t i = 0; i < c->ncopies; ++i) {
            ctx->regs[(out_base + c->copies[i].dst) * interp::kGroups + g] =
                ctx->regs[(ctx->in_base + c->copies[i].src) * interp::kGroups + g];
        }
    }
}
} // namespace gpu::shader::jit

namespace gpu::sw {
bool sw_pack_clear(abi::PipeFmt, const pipe::Clear&, uint8_t[16]) { return false; }
bool sw_pipe_clear(uint8_t*, uint64_t, const pipe::State&, const pipe::Clear&) { return false; }
} // namespace gpu::sw

namespace gpu::sw::detail::jit_rop {
RtFn lookup_rt(PipeFmt, const pipe::Blend&, bool) { return nullptr; }
RtGroupFn lookup_rt_group(PipeFmt, const pipe::Blend&, bool) { return nullptr; }
DsFn lookup_ds(PipeFmt, PipeCompare, bool) { return nullptr; }
InterpFn lookup_interp(uint32_t, uint32_t) { return nullptr; }
Tex2dFn lookup_tex2d(PipeFmt, bool, abi::PipeWrap, abi::PipeWrap, bool) { return nullptr; }
VFetchFn lookup_vfetch(PipeFmt) { return nullptr; }
} // namespace gpu::sw::detail::jit_rop

#include <cstdio>
#include <cstring>
#include <vector>

namespace {

using namespace fb::pp;

void test_fp16() {
    CHECK(f32_to_f16(0.0f) == 0x0000u);
    CHECK(f32_to_f16(-0.0f) == 0x8000u);
    CHECK(f32_to_f16(1.0f) == 0x3C00u);
    CHECK(f32_to_f16(-1.0f) == 0xBC00u);
    CHECK(f32_to_f16(0.5f) == 0x3800u);
    CHECK(f32_to_f16(2.0f) == 0x4000u);
    CHECK(f32_to_f16(65504.0f) == 0x7BFFu);
    CHECK(f32_to_f16(1e10f) == 0x7C00u); // +Inf
}

void test_pp_vliw_bit_exact() {
    // 1. Reproduce the identity varying shader in mali-400/driver.cc word-for-word:
    //    { 0x000000a3, 0xf0003c60, 0x00000000 }
    {
        Instruction ins{};
        ins.stop = true;
        ins.varying.active = true;
        ins.varying.alignment = 3u;
        ins.varying.offset_vector = 15u;
        ins.varying.index = 0u;
        ins.varying.dest = kRegFragColor;
        ins.varying.mask = 0xFu;

        uint32_t words[8]{};
        const uint32_t n = encode_instruction(ins, words, 8u);
        CHECK(n == 3u);
        CHECK(abi::le32_to_cpu(words[0]) == 0x000000a3u);
        CHECK(abi::le32_to_cpu(words[1]) == 0xf0003c60u);
        CHECK(abi::le32_to_cpu(words[2]) == 0x00000000u);
    }

    // 2. Reproduce Mesa Lima's kReloadProgram (clear_program.h) word-for-word:
    //    { 0x000005e6, 0xf1003c20, 0x00000000, 0x39001000, 0x00000e4e, 0x000007cf }
    {
        Instruction ins{};
        ins.stop = true;
        ins.sync = true;
        ins.varying.active = true;
        ins.varying.alignment = 1u; // vec2
        ins.varying.offset_vector = 15u;
        ins.varying.index = 0u;
        ins.varying.dest = 1u;
        ins.varying.mask = 0xFu;
        ins.sampler.active = true;
        ins.sampler.index = 0u;
        ins.sampler.type = 0x00u;
        ins.vec4_mul.active = true;
        ins.vec4_mul.op = MulOp::kMov;
        ins.vec4_mul.arg0_src = kRegTexture;
        ins.vec4_mul.arg0_swz = kSwzXyzw;
        ins.vec4_mul.dest = kRegFragColor;
        ins.vec4_mul.mask = 0xFu;

        uint32_t words[8]{};
        const uint32_t n = encode_instruction(ins, words, 8u);
        CHECK(n == 6u);
        for (uint32_t i = 0; i < 6u; ++i) {
            CHECK(abi::le32_to_cpu(words[i]) == fb::kReloadProgram[i]);
        }
    }

    // 3. Multi-instruction Program chaining: verify next_count, prefetch, and stop bit
    {
        Program p;
        Instruction i0{};
        i0.varying.active = true;
        i0.varying.dest = 1u;
        CHECK(p.emit(i0));
        CHECK(p.first_instr_words == 3u);

        Instruction i1{};
        i1.const0.active = true;
        i1.const0.fp16[0] = f32_to_f16(0.5f);
        i1.vec4_mul.active = true;
        i1.vec4_mul.op = MulOp::kMul;
        i1.vec4_mul.arg0_src = 1u;
        i1.vec4_mul.arg0_swz = kSwzXyzw;
        i1.vec4_mul.arg1_src = kRegConst0;
        i1.vec4_mul.arg1_swz = kSwzXyzw;
        i1.vec4_mul.dest = kRegFragColor;
        i1.vec4_mul.mask = 0xFu;
        CHECK(p.emit(i1));
        p.mark_stop();

        const uint32_t c0 = abi::le32_to_cpu(p.words[0]);
        const uint32_t c1 = abi::le32_to_cpu(p.words[3]);
        CHECK((c0 & 0x1Fu) == 3u);
        CHECK(((c0 >> 5) & 1u) == 0u);  // not stop
        CHECK(((c0 >> 19) & 0x3Fu) == (c1 & 0x1Fu)); // next_count matches i1's size
        CHECK(((c0 >> 25) & 1u) == 1u); // prefetch enabled
        CHECK(((c1 >> 5) & 1u) == 1u);  // stop set on last instruction
    }
}

void test_pp_ir_lowering() {
    using namespace gpu::shader;

    // 1. Identity varying color -> fast path produces exact 3-word shader
    {
        Module fs;
        fs.stage = Stage::kFragment;
        const auto col = isrc(fs.input(Sem::kColor));
        fs.emit(Op::kMov, odst(fs.output(Sem::kColor)), col);
        CompiledFragment cf;
        CHECK(compile_fragment(fs, cf));
        CHECK(cf.varying_count == 1u && cf.texture_count == 0u && cf.uniform_vec4s == 0u);
        CHECK(cf.program.word_count == 3u && cf.program.first_instr_words == 3u);
        CHECK(abi::le32_to_cpu(cf.program.words[0]) == 0x000000a3u);
        CHECK(abi::le32_to_cpu(cf.program.words[1]) == 0xf0003c60u);
    }

    // 2. Solid constant color (no varyings, inline FP16 const0)
    {
        Module fs;
        fs.stage = Stage::kFragment;
        fs.emit(Op::kMov, odst(fs.output(Sem::kColor)), msrc(fs.imm_f(1.0f, 0.5f, 0.25f, 1.0f)));
        CompiledFragment cf;
        CHECK(compile_fragment(fs, cf));
        CHECK(cf.varying_count == 0u && cf.program.instr_count == 1u);
        const uint32_t ctrl = abi::le32_to_cpu(cf.program.words[0]);
        CHECK(((ctrl >> 5) & 1u) == 1u); // stop
        CHECK(((ctrl >> (7u + kFieldVec4Mul)) & 1u) == 1u);
        CHECK(((ctrl >> (7u + kFieldConst0)) & 1u) == 1u);
    }

    // 3. Textured + vertex-color modulated + uniform tint + fused MAD + saturate
    {
        Module fs;
        fs.stage = Stage::kFragment;
        const auto uv  = isrc(fs.input(Sem::kTexCoord));
        const auto col = isrc(fs.input(Sem::kColor));
        const auto out0 = odst(fs.output(Sem::kColor));
        fs.sampler(0, TexTarget::k2D);
        fs.cbuf(0, 2);
        const auto t_tex = fs.temp();
        Inst ti{};
        ti.op = Op::kTex; ti.unit = 0; ti.target = TexTarget::k2D;
        ti.dst = rdst(t_tex); ti.src[0] = uv;
        fs.code.push(ti);
        auto dsat = out0;
        dsat.sat = true;
        fs.emit(Op::kMad, dsat, rsrc(t_tex), col, csrc(0, 0));
        CompiledFragment cf;
        CHECK(compile_fragment(fs, cf));
        CHECK(cf.varying_count == 2u && cf.texture_count == 1u && cf.uniform_vec4s == 1u);
        CHECK(cf.tex_units[0] == 0u && cf.uniforms[0].buf == 0u && cf.uniforms[0].vec4_index == 0u);
        CHECK(cf.program.instr_count == 4u); // 2 varying loads + 1 tex + 1 fused MAD
        // Verify the tex instruction has sync=1 and sampler+varying+vec4_mul fields
        const uint32_t off_tex = (abi::le32_to_cpu(cf.program.words[0]) & 0x1Fu) +
                                 (abi::le32_to_cpu(cf.program.words[abi::le32_to_cpu(cf.program.words[0]) & 0x1Fu]) & 0x1Fu);
        const uint32_t tex_ctrl = abi::le32_to_cpu(cf.program.words[off_tex]);
        CHECK(((tex_ctrl >> 6) & 1u) == 1u); // sync
        CHECK(((tex_ctrl >> (7u + kFieldSampler)) & 1u) == 1u);
        // Verify the last instruction (fused MAD) has vec4_mul + vec4_acc + uniform + stop
        const uint32_t mad_ctrl = abi::le32_to_cpu(cf.program.words[cf.program.last_ctrl_idx]);
        CHECK(((mad_ctrl >> 5) & 1u) == 1u); // stop
        CHECK(((mad_ctrl >> (7u + kFieldVec4Mul)) & 1u) == 1u);
        CHECK(((mad_ctrl >> (7u + kFieldVec4Acc)) & 1u) == 1u);
        CHECK(((mad_ctrl >> (7u + kFieldUniform)) & 1u) == 1u);
    }

    // 4. Dot products (Dp2/Dp3/Dp4), combine ops (Rcp/Rsq/Sqrt/Sin/Cos), Sel, and Kill (discard)
    {
        Module fs;
        fs.stage = Stage::kFragment;
        const auto v0 = isrc(fs.input(Sem::kGeneric, 0));
        const auto v1 = isrc(fs.input(Sem::kGeneric, 1));
        const auto out0 = odst(fs.output(Sem::kColor));
        const auto t0 = fs.temp();
        const auto t1 = fs.temp();
        const auto t2 = fs.temp();
        fs.emit(Op::kDp3, rdst(t0), v0, v1);
        fs.emit(Op::kRsq, rdst(t1), rsrc(t0));
        fs.emit(Op::kSlt, rdst(t2), rsrc(t1), msrc(fs.imm_f(0.1f, 0.1f, 0.1f, 0.1f)));
        fs.emit(Op::kKill, {}, rsrc(t2));
        fs.emit(Op::kSel, out0, rsrc(t2), v0, v1);
        CompiledFragment cf;
        CHECK(compile_fragment(fs, cf));
        CHECK(cf.uses_discard && cf.varying_count == 2u && cf.program.word_count > 10u);
    }
}

void test_render_state_and_texture_desc() {
    // 1. Alpha blend state encoding (SRC_ALPHA, ONE_MINUS_SRC_ALPHA)
    gpu::pipe::Blend b{};
    b.enable = true;
    b.src_rgb = abi::PipeBlendFactor::kSrcAlpha;
    b.dst_rgb = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    b.eq_rgb  = abi::PipeBlendEq::kAdd;
    b.src_a   = abi::PipeBlendFactor::kOne;
    b.dst_a   = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    b.eq_a    = abi::PipeBlendEq::kAdd;
    b.color_mask = 0xFu;
    const float bc[4] = {1.0f, 0.5f, 0.25f, 0.75f};

    RenderStateConfig rsc{};
    rsc.blend = b;
    for (int i = 0; i < 4; ++i) rsc.blend_color[i] = bc[i];
    rsc.depth_func = abi::PipeCompare::kLess;
    rsc.depth_write = true;
    rsc.shader_va = 0x01C01000u;
    rsc.first_instr_words = 6u;
    rsc.varying_count = 2u;
    rsc.varyings_va = 0x01C40000u;
    rsc.uniform_ptrs_va = 0x01C01900u;
    rsc.uniform_bytes = 16u;
    rsc.tex_ptrs_va = 0x01C01B00u;
    rsc.sampler_count = 1u;
    rsc.uses_discard = false;

    uint32_t st[16]{};
    CHECK(pack_render_state(rsc, st));
    const uint32_t w2 = abi::le32_to_cpu(st[2]);
    CHECK((w2 & 7u) == kBlendAdd);
    CHECK(((w2 >> 3) & 7u) == kBlendAdd);
    CHECK(((w2 >> 6) & 0x1Fu) == kFactorSrcAlpha);
    CHECK(((w2 >> 11) & 0x1Fu) == kFactorInvSrcAlpha);
    CHECK(((w2 >> 16) & 0xFu) == kFactorOne);
    CHECK(((w2 >> 20) & 0xFu) == (kFactorInvSrcAlpha & 0xFu));
    CHECK(((w2 >> 28) & 0xFu) == 0xFu);
    CHECK(abi::le32_to_cpu(st[9]) == (0x01C01000u | 6u));
    const uint32_t w13 = abi::le32_to_cpu(st[13]);
    CHECK((w13 & 0x1Fu) == 4u);          // 2 varyings * 16 / 8 = 4
    CHECK(((w13 >> 5) & 1u) == 1u);      // has_samplers
    CHECK(((w13 >> 7) & 1u) == 1u);      // has_uniforms
    CHECK(((w13 >> 9) & 1u) == 1u);      // early_z
    CHECK(((w13 >> 12) & 1u) == 0u);     // pixel_kill disabled when blended!
    CHECK(((w13 >> 14) & 0x3FFFu) == 1u);// sampler_count
    CHECK(((abi::le32_to_cpu(st[14]) >> 16) & 1u) == 1u); // uniform_bit
    CHECK(abi::le32_to_cpu(st[15]) == 0x01C40000u);

    // 2. Texture Descriptor encoding (common.xml)
    gpu::pipe::Sampler samp{};
    samp.wrap[0] = abi::PipeWrap::kRepeat;
    samp.wrap[1] = abi::PipeWrap::kClampToEdge;
    samp.min = abi::PipeFilter::kLinear;
    samp.mag = abi::PipeFilter::kNearest;
    uint32_t td[16]{};
    pack_texture_desc(td, 0x01C80100u, 32u, 16u, 128u, samp, true);
    const uint32_t tw0 = abi::le32_to_cpu(td[0]);
    const uint32_t tw1 = abi::le32_to_cpu(td[1]);
    const uint32_t tw2 = abi::le32_to_cpu(td[2]);
    const uint32_t tw3 = abi::le32_to_cpu(td[3]);
    CHECK((tw0 & 0x3Fu) == 0x16u);        // RGBA_8888
    CHECK(((tw0 >> 7) & 1u) == 1u);       // swap_rb
    CHECK(((tw0 >> 16) & 0x7FFFu) == 128u);// pitch
    CHECK(((tw1 >> 10) & 3u) == 1u);      // 2D
    CHECK(((tw2 >> 8) & 1u) == 1u);       // Has Stride
    CHECK(((tw2 >> 11) & 1u) == 0u);      // min linear
    CHECK(((tw2 >> 12) & 1u) == 1u);      // mag nearest
    CHECK(((tw2 >> 13) & 7u) == 0u);      // wrap S = repeat
    CHECK(((tw2 >> 16) & 7u) == 1u);      // wrap T = clamp to edge
    CHECK(((tw2 >> 22) & 0x3FFu) == 32u); // width
    CHECK(((tw3 >> 3) & 0x1FFFu) == 16u); // height
    CHECK(abi::le32_to_cpu(td[7]) == (0x01C80100u >> 8));
}

void test_mock_gp_pp_submission() {
    // Allocate a low 32-bit physical pool for Mali-400's 32-bit MMU addresses
    static constexpr uint32_t kMmioSize = 0xC000u;
    static uint32_t mmio[kMmioSize / 4]{};
    static uint32_t gp_plbu_jobs = 0u, pp_jobs = 0u;
    static uint32_t last_pp_rsw_va = 0u;

    auto walk_mali400 = [&](uint32_t dir_pa, uint32_t va) -> uint32_t {
        if (!dir_pa) return 0u;
        const auto* dir = reinterpret_cast<const uint32_t*>(uintptr_t(dir_pa));
        const uint32_t pde = abi::le32_to_cpu(dir[va >> 22]);
        if ((pde & 1u) == 0u) return 0u;
        const auto* pt = reinterpret_cast<const uint32_t*>(uintptr_t(pde & ~0xFFFu));
        const uint32_t pte = abi::le32_to_cpu(pt[(va >> 12) & 0x3FFu]);
        if ((pte & 1u) == 0u) return 0u;
        return (pte & ~0xFFFu) | (va & 0xFFFu);
    };

    // Advance simulated Mali-400 GP/PP/MMU register transitions on every fake-kernel call/sleep!
    auto step_hw = [&]() {
        const uint32_t gp_cmd = abi::le32_to_cpu(mmio[fb::mali::kGpCommand / 4]);
        if (gp_cmd & (1u << 10)) {
            mmio[fb::mali::kGpInterrupt / 4] = abi::cpu_to_le32(1u << 19);
            mmio[fb::mali::kGpCommand / 4] = 0u;
        } else if (gp_cmd & (1u << 1)) {
            ++gp_plbu_jobs;
            const uint32_t dir = abi::le32_to_cpu(mmio[fb::mali::kGeometryMmu / 4]);
            const uint32_t plbu_start = abi::le32_to_cpu(mmio[(fb::mali::kGeometry + 8) / 4]);
            const uint32_t plbu_end   = abi::le32_to_cpu(mmio[(fb::mali::kGeometry + 12) / 4]);
            const uint32_t plbu_pa = walk_mali400(dir, plbu_start);
            if (plbu_pa && plbu_end > plbu_start) {
                const auto* cmds = reinterpret_cast<const fb::mali::PlbuCommand*>(uintptr_t(plbu_pa));
                const uint32_t n = (plbu_end - plbu_start) / sizeof(fb::mali::PlbuCommand);
                for (uint32_t i = 0; i < n; ++i) {
                    const uint32_t op = abi::le32_to_cpu(cmds[i].opcode);
                    if ((op & 0xF0000000u) == 0x80000000u) {
                        last_pp_rsw_va = abi::le32_to_cpu(cmds[i].value);
                    }
                }
            }
            mmio[fb::mali::kGpInterrupt / 4] = abi::cpu_to_le32(1u << 1);
            mmio[fb::mali::kGpCommand / 4] = 0u;
        }
        const uint32_t pp_ctl = abi::le32_to_cpu(mmio[fb::mali::kPpControl / 4]);
        if (pp_ctl & (1u << 7)) {
            mmio[fb::mali::kPpStatus / 4] = 0u;
            mmio[fb::mali::kPpInterrupt / 4] = abi::cpu_to_le32(1u << 12);
            mmio[fb::mali::kPpControl / 4] = 0u;
        } else if (pp_ctl & (1u << 6)) {
            ++pp_jobs;
            mmio[fb::mali::kPpInterrupt / 4] = abi::cpu_to_le32(1u);
            mmio[fb::mali::kPpControl / 4] = 0u;
        }
        for (uint32_t mmu : {fb::mali::kGeometryMmu, fb::mali::kPixelMmu}) {
            const uint32_t cmd = abi::le32_to_cpu(mmio[(mmu + 8) / 4]);
            if (cmd == 6u) {
                mmio[(mmu + 0) / 4] = 0u;
                mmio[(mmu + 4) / 4] = 0u;
                mmio[(mmu + 8) / 4] = 0xFFu;
            } else if (cmd == 0u) {
                mmio[(mmu + 4) / 4] = abi::cpu_to_le32(1u);
                mmio[(mmu + 8) / 4] = 0xFFu;
            }
        }
    };

    fake::device = step_hw;
    fake::handler = [&](const abi::Sqe& q, int32_t& r) {
        if (q.opcode == uint8_t(abi::OpCode::kDmaAlloc)) {
            const uint64_t bytes = (q.len + 4095u) & ~4095ULL;
            void* p = mmap(nullptr, bytes, PROT_READ | PROT_WRITE,
                           MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT, -1, 0);
            if (p == MAP_FAILED) return r = abi::kErrNoMem, true;
            const uint64_t addr = reinterpret_cast<uintptr_t>(p);
            *reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(q.aux[0])) = addr;
            *reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(q.aux[1])) = addr;
            return r = 0, true;
        }
        return false;
    };

    static abi::IoRing ring{};
    usr::ring_init(ring);
    static fb::FbDev display{};
    fb::mali::device = {};
    fb::mali::device.mmio = mmio;
    fb::mali::device.io = &ring;
    fb::mali::device.cores = 1u;
    CHECK(fb::mali::device.allocate(ring));
    fb::mali::init_job(*fb::mali::device.job);
    fb::mali::device.ready = true;

    // Build VS + textured & alpha-blended programmable FS
    using namespace gpu::shader;
    Module vs;
    vs.stage = Stage::kVertex;
    const auto a_pos = isrc(vs.input(Sem::kGeneric, 0));
    const auto a_uv  = isrc(vs.input(Sem::kGeneric, 1));
    const auto a_col = isrc(vs.input(Sem::kGeneric, 2));
    vs.emit(Op::kMov, odst(vs.output(Sem::kPosition)), a_pos);
    vs.emit(Op::kMov, odst(vs.output(Sem::kTexCoord)), a_uv);
    vs.emit(Op::kMov, odst(vs.output(Sem::kColor)), a_col);

    Module fs;
    fs.stage = Stage::kFragment;
    const auto f_uv  = isrc(fs.input(Sem::kTexCoord));
    const auto f_col = isrc(fs.input(Sem::kColor));
    const auto f_out = odst(fs.output(Sem::kColor));
    fs.sampler(0, TexTarget::k2D);
    fs.cbuf(0, 1);
    const auto t_tex = fs.temp();
    Inst ti{};
    ti.op = Op::kTex; ti.unit = 0; ti.target = TexTarget::k2D;
    ti.dst = rdst(t_tex); ti.src[0] = f_uv;
    fs.code.push(ti);
    fs.emit(Op::kMad, f_out, rsrc(t_tex), f_col, csrc(0, 0));

    gpu::pipe::Shader* sh = fb::mali::pp_shader_create(&display, fs);
    CHECK(sh != nullptr);
    fb::mali::pp_shader_destroy(&display, sh);

    gpu::pipe::Shader* sw_vs = gpu::sw::sw_shader_create(vs);
    gpu::pipe::Shader* sw_fs = gpu::sw::sw_shader_create(fs);
    CHECK(sw_vs != nullptr && sw_fs != nullptr);

    struct Vert { float pos[4]; float uv[4]; float col[4]; };
    Vert verts[3] = {
        {{-0.5f, -0.5f, 0.5f, 1.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f, 0.5f}},
        {{ 0.5f, -0.5f, 0.5f, 1.0f}, {1.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f, 0.5f}},
        {{ 0.0f,  0.5f, 0.5f, 1.0f}, {0.5f, 1.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 1.0f, 0.5f}},
    };
    std::vector<uint32_t> color_buf(32u * 32u, 0u);
    std::vector<uint32_t> tex_buf(16u * 16u, 0xFF804020u);
    uint8_t ubuf[16]{};
    for (int i = 0; i < 4; ++i) abi::wr_le32(ubuf + i * 4, gpu::fmath::bits(0.1f));

    gpu::pipe::State st{};
    st.ncolor = 1u;
    st.color[0].mem = {reinterpret_cast<uintptr_t>(color_buf.data()), color_buf.size() * 4u};
    st.color[0].width = 32u; st.color[0].height = 32u; st.color[0].pitch = 128u;
    st.color[0].fmt = abi::PipeFmt::kR8G8B8A8Unorm;
    st.vs_ir = &vs;
    st.fs_ir = &fs;
    st.vs = sw_vs;
    st.fs = sw_fs;
    st.vp = {0.0f, 32.0f, 32.0f, -32.0f, 0.0f, 1.0f};
    st.vb[0] = {{reinterpret_cast<uintptr_t>(verts), sizeof(verts)}, sizeof(Vert)};
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    st.attrib[1] = {1, 0, abi::PipeFmt::kR32G32B32A32Float, 16};
    st.attrib[2] = {2, 0, abi::PipeFmt::kR32G32B32A32Float, 32};
    st.nattrib = 3u;
    st.cb[gpu::pipe::kStageFs][0] = {ubuf, {}, sizeof(ubuf)};
    st.blend[0].enable = true;
    st.blend[0].src_rgb = abi::PipeBlendFactor::kSrcAlpha;
    st.blend[0].dst_rgb = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    st.blend[0].eq_rgb  = abi::PipeBlendEq::kAdd;
    st.blend[0].src_a   = abi::PipeBlendFactor::kOne;
    st.blend[0].dst_a   = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    st.blend[0].eq_a    = abi::PipeBlendEq::kAdd;
    st.tex[gpu::pipe::kStageFs][0].tex.mem = {reinterpret_cast<uintptr_t>(tex_buf.data()), tex_buf.size() * 4u};
    st.tex[gpu::pipe::kStageFs][0].tex.fmt = abi::PipeFmt::kR8G8B8A8Unorm;
    st.tex[gpu::pipe::kStageFs][0].tex.target = abi::PipeTexTarget::k2D;
    st.tex[gpu::pipe::kStageFs][0].tex.width = 16u;
    st.tex[gpu::pipe::kStageFs][0].tex.height = 16u;

    gpu::pipe::Draw draw{abi::PipePrim::kTriangles, false, 0, 3};
    CHECK(fb::mali::raster(&display, st, draw) == fb::FbDev::RasterResult::kSubmitted);
    CHECK(gp_plbu_jobs == 1u);
    CHECK(pp_jobs == 1u);
    CHECK(fb::mali::pp_draws == 1u);
    CHECK(last_pp_rsw_va == fb::mali::pp_aux.va(fb::mali::pp_aux.mem->custom_state));

    // Verify all GPU VAs in custom_state walk cleanly through the Mali-400 2-level page tables!
    const uint32_t dir = fb::mali::device.directory;
    const uint32_t rsw_pa = walk_mali400(dir, last_pp_rsw_va);
    CHECK(rsw_pa != 0u);
    const auto* rsw = reinterpret_cast<const uint32_t*>(uintptr_t(rsw_pa));
    const uint32_t shader_va = abi::le32_to_cpu(rsw[9]) & ~31u;
    const uint32_t uni_va    = abi::le32_to_cpu(rsw[11]) & ~15u;
    const uint32_t tex_va    = abi::le32_to_cpu(rsw[12]) & ~15u;
    const uint32_t var_va    = abi::le32_to_cpu(rsw[15]) & ~15u;
    CHECK(walk_mali400(dir, shader_va) != 0u);
    CHECK(walk_mali400(dir, uni_va) != 0u);
    CHECK(walk_mali400(dir, tex_va) != 0u);
    CHECK(walk_mali400(dir, var_va) != 0u);
    // Walk through texture pointer array -> texture descriptor -> mip0 pixel buffer
    const uint32_t tex_desc_va = abi::le32_to_cpu(*reinterpret_cast<const uint32_t*>(uintptr_t(walk_mali400(dir, tex_va))));
    const uint32_t tex_desc_pa = walk_mali400(dir, tex_desc_va);
    CHECK(tex_desc_pa != 0u);
    const uint32_t mip0_va = abi::le32_to_cpu(reinterpret_cast<const uint32_t*>(uintptr_t(tex_desc_pa))[7]) << 8;
    CHECK(walk_mali400(dir, mip0_va) != 0u);

    gpu::sw::sw_shader_destroy(sw_vs);
    gpu::sw::sw_shader_destroy(sw_fs);
}

} // namespace

int main() {
    test_fp16();
    test_pp_vliw_bit_exact();
    test_pp_ir_lowering();
    test_render_state_and_texture_desc();
    test_mock_gp_pp_submission();
    return fake::result("mali-400 pp");
}
