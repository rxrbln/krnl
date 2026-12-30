// Host unit tests for Mali Bifrost (JM v7): MMU config, v7.xml descriptors, ISA encoder, and 3D job submission
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "fake-kernel.h"
#include "abi/platform.h"
#include "core/shader/ir.h"
#include "core/shader/jit.h"
#include "core/util/sw_pipe.h"
#include "core/util/sw_pipe_rast_jit.h"
#include "drivers/fb_drv.h"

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

namespace gpu::sw::detail::jit_rop {
RtFn lookup_rt(PipeFmt, const pipe::Blend&, bool) { return nullptr; }
RtGroupFn lookup_rt_group(PipeFmt, const pipe::Blend&, bool) { return nullptr; }
DsFn lookup_ds(PipeFmt, PipeCompare, bool) { return nullptr; }
InterpFn lookup_interp(uint32_t, uint32_t) { return nullptr; }
Tex2dFn lookup_tex2d(PipeFmt, bool, abi::PipeWrap, abi::PipeWrap, bool) { return nullptr; }
VFetchFn lookup_vfetch(PipeFmt) { return nullptr; }
} // namespace gpu::sw::detail::jit_rop

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace sim {

constexpr uint32_t kMmioBytes = 0x4000u;
uint32_t regs[kMmioBytes / 4]{};

struct SubmittedJob {
    uint32_t slot;
    uint64_t va;
    uint8_t  type;
};
std::vector<SubmittedJob> submitted;

uint64_t rd64(uint64_t pa) {
    return *reinterpret_cast<volatile uint64_t*>(static_cast<uintptr_t>(pa));
}

uint64_t walk_as0(uint64_t va) {
    uint64_t table = (uint64_t(regs[0x2404 / 4]) << 32 | regs[0x2400 / 4]) & ~0xFFFULL;
    if (!table) return 0;
    uint64_t e = 0;
    for (int level = 0; level < 4; ++level) {
        e = rd64(table + ((va >> (39 - 9 * level)) & 0x1FFu) * 8u);
        if ((e & 3u) != 3u) return 0;
        table = e & 0x0000FFFFFFFFF000ULL;
    }
    return (e & 0x0000FFFFFFFFF000ULL) | (va & 0xFFFULL);
}

void exec_job(uint32_t slot) {
    const uint32_t js = 0x1800u + slot * 0x80u;
    uint64_t va = uint64_t(regs[(js + 0x44) / 4]) << 32 | regs[(js + 0x40) / 4];
    bool ok = (va != 0);
    for (uint32_t chain = 0; ok && va && chain < 16u; ++chain) {
        const uint64_t pa = walk_as0(va);
        if (!pa) { ok = false; break; }
        const uint32_t w4 = *reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(pa + 16));
        ok = (w4 & 1u) != 0; // Is 64b
        const uint8_t jtype = static_cast<uint8_t>((w4 >> 1) & 0x7Fu);
        const uint64_t next_va = rd64(pa + 24);
        submitted.push_back({slot, va, jtype});
        if (jtype == 2u) { // WRITE_VALUE
            const uint64_t dst = walk_as0(rd64(pa + 32));
            const uint32_t vtype = *reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(pa + 40));
            if (dst && vtype == 3u) *reinterpret_cast<volatile uint64_t*>(static_cast<uintptr_t>(dst)) = 0;
            ok = (dst != 0);
        } else if (jtype == 5u || jtype == 6u) { // VERTEX (5) or COMPUTE (6)
            // ComputeJob layout: header(32) + invocation(8) + params(24) + DrawDesc(128 at offset 64)
            const uint64_t draw_off = pa + 64u;
            const uint64_t state_va = rd64(draw_off + 56u);
            const uint64_t push_va = rd64(draw_off + 48u);
            ok = (walk_as0(state_va) != 0);
            if (ok && push_va) ok = (walk_as0(push_va) != 0);
            if (ok) {
                const uint64_t state_pa = walk_as0(state_va);
                const uint64_t shader_va = rd64(state_pa);
                ok = (walk_as0(shader_va) != 0);
            }
            if (ok && jtype == 5u) { // VERTEX also checks position + attribute tables
                const uint64_t pos_va = rd64(draw_off + 16u);
                const uint64_t abufs_va = rd64(draw_off + 64u);
                const uint64_t attrs_va = rd64(draw_off + 72u);
                ok = walk_as0(pos_va) && walk_as0(abufs_va) && walk_as0(attrs_va);
            }
        } else if (jtype == 7u) { // TILER
            const uint64_t tiler_va = rd64(pa + 72);
            const uint64_t pos_va = rd64(pa + 128 + 16);
            const uint64_t state_va = rd64(pa + 128 + 56);
            const uint64_t vp_va = rd64(pa + 128 + 96);
            ok = walk_as0(tiler_va) && walk_as0(pos_va) && walk_as0(state_va) && walk_as0(vp_va);
            if (ok) {
                const uint64_t state_pa = walk_as0(state_va);
                const uint64_t shader_va = rd64(state_pa);
                ok = (walk_as0(shader_va) != 0);
            }
        } else if (jtype == 9u) { // FRAGMENT
            const uint64_t fbd_ptr = rd64(pa + 40);
            const uint64_t mfbd_va = fbd_ptr & ~0x3FULL;
            ok = ((fbd_ptr & 1ULL) != 0) && (walk_as0(mfbd_va) != 0);
            if (ok) {
                const uint64_t mfbd_pa = walk_as0(mfbd_va);
                const bool has_zs = (fbd_ptr & 2ULL) != 0;
                const uint64_t rtd_pa = mfbd_pa + (has_zs ? 192u : 128u);
                const uint64_t rt_base = rd64(rtd_pa + 32);
                ok = (walk_as0(rt_base) != 0);
            }
        }
        va = next_va;
    }
    regs[0x1000 / 4] |= ok ? (1u << slot) : (1u << (slot + 16u));
}

uint32_t read(uint32_t off) {
    return off < kMmioBytes ? regs[off / 4] : 0;
}

void write(uint32_t off, uint32_t v) {
    if (off >= kMmioBytes) return;
    switch (off) {
    case 0x24: regs[0x20 / 4] &= ~v; return;
    case 0x1004: regs[0x1000 / 4] &= ~v; return;
    case 0x2004: regs[0x2000 / 4] &= ~v; return;
    case 0x30:
        if (v == 0x01u) regs[0x20 / 4] |= 1u << 8;
        if (v == 0x08u) regs[0x20 / 4] |= 1u << 17;
        return;
    case 0x180: case 0x190: case 0x1A0:
        regs[(off - 0x40) / 4] |= v;
        regs[0x20 / 4] |= 1u << 9;
        return;
    default: break;
    }
    regs[off / 4] = v;
    if (off >= 0x1800u && off < 0x1980u && (off & 0x7Fu) == 0x60u && v == 1u) {
        exec_job((off - 0x1800u) / 0x80u);
    }
}

} // namespace sim

uint32_t mali_host_rd(const volatile uint32_t*, uint32_t off) { return sim::read(off); }
void mali_host_wr(volatile uint32_t*, uint32_t off, uint32_t v) { sim::write(off, v); }

#include "drivers/mali-bifrost/driver.cc"
#include "drivers/mali-bifrost/bifrost_shader.cc"
#include "drivers/mali-bifrost/bifrost_render.cc"

namespace {

using namespace fb::bifrost;
using namespace fb::bifrost::isa;

void test_mmu_config() {
    // 1. AS_MEMATTR: slot 0 must NOT be 0xFF (AArch64 FAULT), must be WB RW-alloc inner-shareable (0x8F)
    const uint64_t memattr = make_as_memattr();
    const uint8_t slot0 = static_cast<uint8_t>(memattr & 0xFFu);
    const uint8_t slot1 = static_cast<uint8_t>((memattr >> 8) & 0xFFu);
    CHECK(slot0 != 0xFFu);
    CHECK((slot0 >> 6) == 2u); // AArch64 Write-Back (NOT 3 = FAULT)
    CHECK(slot0 == 0x8Fu);
    CHECK((slot1 >> 6) == 1u); // AArch64 Non-Cached
    CHECK(slot1 == 0x4Cu);
    CHECK(memattr == 0x00004C8FULL);

    // 2. AS_TRANSCFG: ADRMODE_AARCH64_4K (6) | INA_BITS(55 - va_bits) | PTW_WB | PTW_RA
    const uint64_t tc48 = make_as_transcfg(48u);
    CHECK(tc48 != 0x1006ULL);
    CHECK((tc48 & 0x3Fu) == 6ULL);
    CHECK(((tc48 >> 6) & 0xFFu) == (55u - 48u));
    CHECK(((tc48 >> 24) & 3u) == 2u); // PTW_MEMATTR_WB
    CHECK(((tc48 >> 30) & 1u) == 1u); // PTW_RA
    CHECK(tc48 == 0x420001C6ULL);

    const uint64_t tc40 = make_as_transcfg(40u);
    CHECK(((tc40 >> 6) & 0xFFu) == 15u);
    CHECK(tc40 == 0x420003C6ULL);

    const uint64_t tc36 = make_as_transcfg(36u);
    CHECK(((tc36 >> 6) & 0xFFu) == 19u);
    // Out-of-range defaults safely to 48-bit VA
    CHECK(make_as_transcfg(0u) == tc48);
}

void test_v7_descriptors() {
    // Verify job type constants against Panfrost genxml/v7.xml
    CHECK(kJobTypeNull == 1u);
    CHECK(kJobTypeWriteValue == 2u);
    CHECK(kJobTypeCompute == 4u);
    CHECK(kJobTypeVertex == 5u);
    CHECK(kJobTypeTiler == 7u);
    CHECK(kJobTypeFragment == 9u);

    // Job Header (v7.xml: w4[0]=Is64b, w4[7:1]=Type, w4[8]=Barrier, w4[9]=InvCache, w4[12]=TexMapper, w4[31:16]=Index)
    JobHeader h{};
    pack_job_header(h, kJobTypeTiler, 0x1234u, 5u, 6u, 0x123456789ABC0ULL, true, true, true);
    const uint32_t hw4 = rd_w32(h.words, 4);
    CHECK((hw4 & 1u) == 1u);
    CHECK(((hw4 >> 1) & 0x7Fu) == kJobTypeTiler);
    CHECK(((hw4 >> 8) & 1u) == 1u);
    CHECK(((hw4 >> 9) & 1u) == 1u);
    CHECK(((hw4 >> 12) & 1u) == 1u);
    CHECK((hw4 >> 16) == 0x1234u);
    CHECK(rd_w32(h.words, 5) == (5u | (6u << 16)));
    CHECK(rd_w64(h.words, 6) == 0x123456789ABC0ULL);

    // Framebuffer pointer (v7.xml: bit 0=1 MFBD, bit 1=ZS CRC, bits [5:2]=rt_count-1, bits [63:6]=addr>>6)
    const uint64_t fbdp = pack_fbd_pointer(0x80001000ULL, 2u, true);
    CHECK((fbdp & 1ULL) == 1ULL);
    CHECK(((fbdp >> 1) & 1ULL) == 1ULL);
    CHECK(((fbdp >> 2) & 0xFULL) == 1ULL); // 2 - 1
    CHECK((fbdp & ~0x3FULL) == 0x80001000ULL);

    // MFBD (v7.xml Framebuffer Parameters)
    MfbdDescriptor fb{};
    MfbdConfig fbc{};
    fbc.width = 640u;
    fbc.height = 480u;
    fbc.rt_count = 1u;
    fbc.tile_size_px = 256u; // 16x16
    fbc.color_buf_alloc = 1024u;
    fbc.sample_locations_va = 0x50007F40ULL;
    fbc.tiler_va = 0x50007400ULL;
    fbc.has_zs_crc = true;
    fbc.z_write_en = true;
    fbc.z_internal_fmt = kZInternalD24;
    fbc.z_clear = 1.0f;
    pack_mfbd(fb, fbc);
    CHECK(rd_w64(fb.words, 4) == 0x50007F40ULL);
    CHECK(rd_w32(fb.words, 8) == (639u | (479u << 16)));
    CHECK(rd_w32(fb.words, 10) == (639u | (479u << 16)));
    const uint32_t fbw11 = rd_w32(fb.words, 11);
    CHECK(((fbw11 >> 9) & 0xFu) == 8u);   // log2(256)
    CHECK(((fbw11 >> 19) & 0xFu) == 0u);  // rt_count - 1
    CHECK(((fbw11 >> 24) & 0xFFu) == 1u); // 1024 >> 10
    const uint32_t fbw12 = rd_w32(fb.words, 12);
    CHECK(((fbw12 >> 16) & 3u) == kZInternalD24);
    CHECK(((fbw12 >> 18) & 1u) == 1u); // Z Write Enable
    CHECK(((fbw12 >> 21) & 1u) == 1u); // Has ZS CRC Extension
    CHECK(rd_w32(fb.words, 13) == f32_bits(1.0f));
    CHECK(rd_w64(fb.words, 14) == 0x50007400ULL);

    // ZS Target (v7.xml ZS Target)
    ZsCrcExtensionDesc zs{};
    pack_zs_target(zs, 0x60040000ULL, 1024u, kZsFmtD24S8, true);
    const uint32_t zw3 = rd_w32(zs.words, 3);
    CHECK((zw3 & 0xFu) == kZsFmtD24S8);
    CHECK(((zw3 >> 4) & 0xFu) == kBlockFormatLinear);
    CHECK(((zw3 >> 10) & 1u) == 1u);
    CHECK(rd_w64(zs.words, 4) == 0x60040000ULL);
    CHECK(rd_w32(zs.words, 6) == 1024u);

    // Render Target (v7.xml RGB Render Target)
    RenderTargetDescriptor rt{};
    RtConfig rtc{};
    rtc.base_va = 0x60000000ULL;
    rtc.row_stride = 2560u;
    rtc.swizzle = kSwizzleBgra;
    rtc.clear_rgba = 0xFFBF8040u;
    pack_render_target(rt, rtc);
    CHECK(((rd_w32(rt.words, 0) >> 26) & 0x3Fu) == kInternalFmtR8G8B8A8);
    const uint32_t rtw1 = rd_w32(rt.words, 1);
    CHECK((rtw1 & 1u) == 1u);
    CHECK(((rtw1 >> 3) & 0x1Fu) == kColorFmtR8G8B8A8);
    CHECK(((rtw1 >> 8) & 0xFu) == kBlockFormatLinear);
    CHECK(((rtw1 >> 16) & 0xFFFu) == kSwizzleBgra);
    CHECK(((rtw1 >> 31) & 1u) == 1u);
    CHECK(rd_w64(rt.words, 8) == 0x60000000ULL);
    CHECK(rd_w32(rt.words, 10) == 2560u);
    CHECK(rd_w32(rt.words, 12) == 0xFFBF8040u);

    // Tiler Heap & Tiler Context
    TilerHeapDesc th{};
    pack_tiler_heap(th, 0x50020000ULL, 128u * 1024u);
    CHECK(rd_w32(th.words, 1) == 128u * 1024u);
    CHECK(rd_w64(th.words, 2) == 0x50020000ULL);
    CHECK(rd_w64(th.words, 4) == 0x50020000ULL);
    CHECK(rd_w64(th.words, 6) == 0x50040000ULL);

    TilerContextDesc tc{};
    pack_tiler_context(tc, 0x50010000ULL, 0x50007300ULL, 256u, 256u, 0x28u);
    CHECK(rd_w64(tc.words, 0) == 0x50010000ULL);
    CHECK((rd_w32(tc.words, 2) & 0x1FFFu) == 0x28u);
    CHECK(rd_w32(tc.words, 3) == (255u | (255u << 16)));
    CHECK(rd_w64(tc.words, 6) == 0x50007300ULL);

    // Tiler Job + DCD (256 bytes: Draw at byte offset 128)
    CHECK(offsetof(TilerJob, invocation) == 32u);
    CHECK(offsetof(TilerJob, primitive) == 40u);
    CHECK(offsetof(TilerJob, prim_size) == 64u);
    CHECK(offsetof(TilerJob, tiler) == 72u);
    CHECK(offsetof(TilerJob, draw) == 128u);

    TilerJob tj{};
    TilerJobConfig tjc{};
    tjc.index = 7u;
    tjc.index_count = 3u;
    tjc.tiler_ctx_va = 0x50007400ULL;
    tjc.draw.position_va = 0x60080000ULL;
    tjc.draw.state_va = 0x50007500ULL;
    tjc.draw.viewport_va = 0x50007580ULL;
    pack_tiler_job(tj, tjc);
    CHECK(((rd_w32(tj.header.words, 4) >> 1) & 0x7Fu) == kJobTypeTiler);
    CHECK((rd_w32(tj.primitive, 0) & 0xFFu) == kDrawModeTriangles);
    CHECK(rd_w32(tj.primitive, 3) == 2u); // index_count - 1
    CHECK(rd_w64(tj.tiler, 0) == 0x50007400ULL);
    CHECK(rd_w64(tj.draw.words, 4) == 0x60080000ULL);
    CHECK(rd_w64(tj.draw.words, 14) == 0x50007500ULL);
    CHECK(rd_w64(tj.draw.words, 24) == 0x50007580ULL);

    // RSD + Blend + Texture + Sampler
    RendererStateDesc rsd{};
    RsdConfig rsc{};
    rsc.shader_va = 0x50008000ULL;
    rsc.texture_count = 1u;
    rsc.sampler_count = 1u;
    rsc.varying_count = 2u;
    rsc.depth_func = kFuncLess;
    rsc.depth_write = true;
    pack_rsd(rsd, rsc);
    CHECK(rd_w64(rsd.words, 0) == 0x50008000ULL);
    CHECK(rd_w32(rsd.words, 2) == (1u | (1u << 16)));
    CHECK(rd_w32(rsd.words, 3) == (2u << 16));
    CHECK(((rd_w32(rsd.words, 8) >> 24) & 7u) == kFuncLess);
    CHECK(((rd_w32(rsd.words, 8) >> 27) & 1u) == 1u);

    BlendDesc bd{};
    BlendConfig bc{};
    bc.mode = kBlendModeFixedFunction;
    bc.load_dest = true;
    bc.rgb_func = pack_blend_func(kBlendOpADest, false, kBlendOpBSrcMinusDest, false, kBlendOpCSrcAlpha, false);
    pack_blend(bd, bc);
    CHECK((rd_w32(bd.words, 0) & 1u) == 1u);
    CHECK(((rd_w32(bd.words, 0) >> 9) & 1u) == 1u);
    CHECK((rd_w32(bd.words, 2) & 3u) == kBlendModeFixedFunction);
    CHECK(((rd_w32(bd.words, 3) >> 24) & 7u) == kRegFileFmtF32);

    TextureDesc td{};
    pack_texture(td, 64u, 32u, pack_pixel_format(kFmtRgba8Unorm), kSwizzleRgba, 0x50007900ULL);
    CHECK((rd_w32(td.words, 0) & 0xFu) == 2u);
    CHECK(((rd_w32(td.words, 0) >> 4) & 3u) == kTexDim2D);
    CHECK(rd_w32(td.words, 1) == (63u | (31u << 16)));
    CHECK(((rd_w32(td.words, 2) >> 12) & 0xFu) == kTexLayoutLinear);
    CHECK(rd_w64(td.words, 4) == 0x50007900ULL);

    SamplerDesc sd{};
    pack_sampler(sd, kWrapRepeat, kWrapClampToEdge, true, false);
    CHECK((rd_w32(sd.words, 0) & 0xFu) == 1u);
    CHECK(((rd_w32(sd.words, 0) >> 12) & 0xFu) == kWrapClampToEdge);
    CHECK(((rd_w32(sd.words, 0) >> 16) & 0xFu) == kWrapRepeat);
    CHECK(((rd_w32(sd.words, 0) >> 27) & 1u) == 1u); // min nearest
    CHECK(((rd_w32(sd.words, 0) >> 28) & 1u) == 0u); // mag linear
}

void test_bifrost_isa_and_shaders() {
    // 1. Exact instruction bit encodings against Mesa bifrost/ISA.xml
    CHECK(fma_nop() == 0x701963u);
    CHECK(add_nop() == 0x3d964u);
    CHECK(fma_mov_i32(SrcPort::kFauLo) == 0x70196Cu);
    CHECK(add_mov_i32(SrcPort::kPort0) == 0x3d968u);
    CHECK(add_atest(SrcPort::kPort0, SrcPort::kPort1) == (0xc8f00u | 0u | (1u << 3) | (1u << 6)));
    CHECK(add_blend(SrcPort::kPort0, SrcPort::kFauLo, SrcPort::kFauHi) == (0xca800u | 0u | (4u << 3) | (5u << 6)));
    CHECK(add_texs_2d_f32(SrcPort::kPort0, SrcPort::kPort1, 2u, 3u, true, false) ==
          (0x58000u | 0u | (1u << 3) | (2u << 6) | (3u << 10) | (1u << 13)));
    CHECK(add_ld_var_imm_f32(SrcPort::kPort0, 1u, 3u, 0u) == (0x50000u | (1u << 3) | (3u << 8)));
    CHECK(add_ld_var_flat_imm_f32(0u, 3u) == (0x53800u | 3u | (3u << 8)));

    // 2. Register control 63-x trick when slot[0] > 31 (e.g. r60 & r61)
    RegCtrl rc{};
    rc.enabled[0] = true; rc.slot[0] = 60u;
    rc.enabled[1] = true; rc.slot[1] = 61u;
    rc.first_instruction = true;
    const uint64_t rbits = pack_regs(rc);
    CHECK(((rbits >> 20) & 0x1Fu) == 3u); // 63 - 60 = 3
    CHECK(((rbits >> 25) & 0x3Fu) == 2u); // 63 - 61 = 2

    // 3. Multi-tuple clause packing (1..4 tuples + embedded constants)
    for (uint8_t nt = 1u; nt <= 4u; ++nt) {
        Clause c{};
        c.header.flow_control = Flow::kEnd;
        c.tuple_count = nt;
        for (uint8_t i = 0u; i < nt; ++i) {
            RegCtrl tr{};
            tr.first_instruction = (i == 0u);
            c.tuples[i] = pack_tuple(pack_regs(tr), fma_nop(), add_nop());
        }
        c.constants[0] = 0x3F8000003F000000ULL;
        c.constant_count = 1u;
        gpu::Vec<Quadword> out;
        CHECK(emit_clause(c, out));
        CHECK(!out.empty());
        // For 1-tuple with 1 constant: 1 format quadword + 1 constant quadword = 2 quadwords
        if (nt == 1u) {
            CHECK(out.size() == 2u);
            // Constant quadword tag must be FINAL (0x7) at bits [7:4]
            const uint64_t clo = abi::le64_to_cpu(out[1].lo);
            CHECK(((clo >> 4) & 0xFu) == 0x7u);
        }
    }

    // 4. Built-in shader emitters & deterministic CRC
    CompiledShader solid1, solid2, vcol, texmod;
    CHECK(emit_solid_fs(1.0f, 0.5f, 0.25f, 1.0f, solid1));
    CHECK(emit_solid_fs(1.0f, 0.5f, 0.25f, 1.0f, solid2));
    CHECK(solid1.code.size() >= 6u);
    CHECK(solid1.crc32 != 0u && solid1.crc32 == solid2.crc32);

    CHECK(emit_varying_color_fs(0u, false, vcol));
    CHECK(vcol.varying_count == 1u && vcol.preload_sample_id && vcol.code.size() == 3u);
    CHECK(vcol.crc32 != solid1.crc32);

    CHECK(emit_textured_fs(0u, 0u, true, 1u, texmod));
    CHECK(texmod.varying_count == 2u && texmod.texture_count == 1u && texmod.code.size() >= 9u);

    // 5. Lower gpu::shader::Module IR: solid, vertex-colored, textured+modulated+uniform+ALU+discard, and vertex shader
    using namespace gpu::shader;

    // 5a. Vertex-colored fragment shader
    {
        Module fs;
        fs.stage = Stage::kFragment;
        const auto col_in = isrc(fs.input(Sem::kColor));
        const auto out0 = odst(fs.output(Sem::kColor));
        fs.emit(Op::kMov, out0, col_in);
        CompiledShader cs;
        CHECK(compile_shader(fs, cs));
        CHECK(cs.is_fragment && cs.varying_count == 1u && cs.texture_count == 0u && cs.code.size() >= 3u);
    }

    // 5b. Textured + color-modulated + uniform tint + saturate + conditional discard fragment shader
    {
        Module fs;
        fs.stage = Stage::kFragment;
        const auto uv_in = isrc(fs.input(Sem::kTexCoord));
        const auto col_in = isrc(fs.input(Sem::kColor));
        const auto out0 = odst(fs.output(Sem::kColor));
        fs.sampler(0, TexTarget::k2D);
        fs.cbuf(0, 1);
        const auto t_tex = fs.temp();
        const auto t_mod = fs.temp();
        const auto t_cmp = fs.temp();
        Inst tex_i{};
        tex_i.op = Op::kTex;
        tex_i.unit = 0;
        tex_i.target = TexTarget::k2D;
        tex_i.dst = rdst(t_tex);
        tex_i.src[0] = uv_in;
        fs.code.push(tex_i);
        fs.emit(Op::kMul, rdst(t_mod), rsrc(t_tex), col_in);
        fs.emit(Op::kSlt, rdst(t_cmp), rsrc(t_mod, swz_rep(3)), msrc(fs.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
        fs.emit(Op::kKill, {}, rsrc(t_cmp));
        auto dsat = out0;
        dsat.sat = true;
        fs.emit(Op::kMad, dsat, rsrc(t_mod), csrc(0, 0), msrc(fs.imm_f(0, 0, 0, 0)));
        CompiledShader cs;
        CHECK(compile_shader(fs, cs));
        CHECK(cs.is_fragment && cs.varying_count == 2u && cs.texture_count == 1u);
        CHECK(cs.uniform_count == 4u && cs.uses_discard && cs.crc32 != 0u);
    }

    // 5c. Vertex shader (LD_ATTR_IMM + DP4 + ST_CVT)
    {
        Module vs;
        vs.stage = Stage::kVertex;
        const auto a0 = isrc(vs.input(Sem::kGeneric));
        const auto pos = odst(vs.output(Sem::kPosition));
        vs.cbuf(0, 4);
        vs.emit(Op::kDp4, Dst{File::kOutput, 1, false, 0, pos.index, kNoRel}, a0, csrc(0, 0));
        vs.emit(Op::kDp4, Dst{File::kOutput, 2, false, 0, pos.index, kNoRel}, a0, csrc(0, 1));
        vs.emit(Op::kDp4, Dst{File::kOutput, 4, false, 0, pos.index, kNoRel}, a0, csrc(0, 2));
        vs.emit(Op::kDp4, Dst{File::kOutput, 8, false, 0, pos.index, kNoRel}, a0, csrc(0, 3));
        CompiledShader cs;
        CHECK(compile_shader(vs, cs));
        CHECK(!cs.is_fragment && !cs.is_compute && cs.attr_count == 1u && cs.preload_pos_ptr && cs.preload_vertex_id);
        CHECK(cs.code.size() >= 10u);
    }

    // 5d. Compute shader (GlobalId + WorkgroupId + LD_BUFFER + BARRIER + ST_BUFFER)
    {
        Module cs_mod;
        cs_mod.stage = Stage::kCompute;
        cs_mod.local_size[0] = 8u; cs_mod.local_size[1] = 4u; cs_mod.local_size[2] = 1u;
        const auto gid = isrc(cs_mod.input(Sem::kGlobalId));
        const auto wgid = isrc(cs_mod.input(Sem::kGroupId));
        cs_mod.sbuf(0, false);
        cs_mod.sbuf(1, true);
        cs_mod.cbuf(0, 1);
        const auto t_off = cs_mod.temp();
        const auto t_val = cs_mod.temp();
        const auto t_sum = cs_mod.temp();
        const auto shift4 = msrc(cs_mod.imm_u(4u, 4u, 4u, 4u));
        cs_mod.emit(Op::kShl, rdst(t_off, 1), gid, shift4); // byte offset = gid.x << 4
        Inst ld{};
        ld.op = Op::kLdG; ld.unit = 0; ld.dst = rdst(t_val); ld.src[0] = rsrc(t_off);
        cs_mod.code.push(ld);
        Inst bar{};
        bar.op = Op::kBarrier;
        cs_mod.code.push(bar);
        cs_mod.emit(Op::kIAdd, rdst(t_sum, 1), gid, wgid);
        cs_mod.emit(Op::kAdd, rdst(t_val), rsrc(t_val), csrc(0, 0));
        Inst st{};
        st.op = Op::kStG; st.unit = 1; st.dst.mask = kMaskAll; st.src[0] = rsrc(t_off); st.src[1] = rsrc(t_val);
        cs_mod.code.push(st);
        CompiledShader compiled;
        CHECK(compile_shader(cs_mod, compiled));
        CHECK(compiled.is_compute && !compiled.is_fragment);
        CHECK(compiled.preload_global_id && compiled.preload_wg_id && compiled.uses_barrier);
        CHECK(compiled.sbuf_mask == 0x3u && compiled.sbuf_push_word[0] != 0xFFu && compiled.sbuf_push_word[1] != 0xFFu);
        CHECK(compiled.local_size[0] == 8u && compiled.local_size[1] == 4u && compiled.local_size[2] == 1u);
        CHECK(compiled.code.size() >= 10u);
    }
}

void test_end_to_end_3d_submission() {
    using namespace sim;
    std::memset(regs, 0, sizeof(regs));
    submitted.clear();
    regs[0x00 / 4] = 0x70930000u; // Mali-G31 r0p0 (v7)
    regs[0x04 / 4] = 0x07120206u; // L2_FEATURES: 256 KiB
    regs[0x14 / 4] = 0x00002830u; // MMU_FEATURES: 48-bit VA, 40-bit PA
    regs[0x100 / 4] = 0x3u;       // SHADER_PRESENT: 2 cores
    regs[0x110 / 4] = 0x1u;       // TILER_PRESENT
    regs[0x120 / 4] = 0x1u;       // L2_PRESENT

    fake::handler = [](const abi::Sqe& q, int32_t& r) {
        if (q.opcode == uint8_t(abi::OpCode::kDevMap) && q.op_flags == abi::kDevMapPlatform) {
            if (q.aux[0] > 0) return r = abi::kErrNoEnt, true;
            auto* info = reinterpret_cast<abi::PlatformDevInfo*>(static_cast<uintptr_t>(q.addr));
            *info = {};
            info->mmio_va = reinterpret_cast<uintptr_t>(regs);
            info->mmio_size = kMmioBytes;
            info->kind = abi::kPlatformMaliBifrost;
            return r = 0, true;
        }
        if (q.opcode == uint8_t(abi::OpCode::kDmaAlloc)) {
            const uint64_t bytes = (q.len + 4095u) & ~4095ULL;
            void* p = mmap(nullptr, bytes, PROT_READ | PROT_WRITE,
                           MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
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
    display.width = 64u;
    display.height = 64u;
    display.pitch = 64u * 4u;
    void* fb_mem = mmap(nullptr, 64u * 64u * 4u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    CHECK(fb_mem != MAP_FAILED);
    display.fb_dma = reinterpret_cast<uintptr_t>(fb_mem);
    display.vram_bytes = 64u * 64u * 4u;
    fb::attach_mali_bifrost(ring, display);
    if (!display.hw_3d_accel) fprintf(stderr, "%s", fake::log.c_str());

    // Verify fixed MMU registers were programmed into AS0
    CHECK(regs[0x2408 / 4] == 0x00004C8Fu);
    CHECK(regs[0x240C / 4] == 0x00000000u);
    CHECK(regs[0x2430 / 4] == 0x420001C6u);
    CHECK(regs[0x2434 / 4] == 0x00000000u);

    // Verify all 3D + compute + 2D-via-3D hooks are attached
    CHECK(display.hw_3d_accel);
    CHECK(display.pipe_2d_pitch == 64u && display.pipe_tex_linear && display.pipe_write != nullptr);
    CHECK(display.pipe_caps != nullptr);
    CHECK(display.pipe_fmt_caps != nullptr);
    CHECK(display.pipe_shader_create != nullptr);
    CHECK(display.pipe_shader_destroy != nullptr);
    CHECK(display.pipe_draw_supported != nullptr && display.pipe_draw != nullptr && display.pipe_clear != nullptr);
    CHECK(display.pipe_dispatch_supported != nullptr && display.pipe_dispatch != nullptr);
    CHECK(display.hw_sys_take != nullptr && display.hw_sys_give != nullptr && display.hw_sys_cpu != nullptr);
    CHECK(display.pipe_raster != nullptr);
    CHECK(display.pipe_raster_flush != nullptr);
    CHECK(display.pipe_raster_present != nullptr);
    CHECK(display.pipe_raster_clear != nullptr);
    if (!display.pipe_caps || !display.pipe_raster || !display.pipe_shader_create) return;

    abi::PipeCaps caps{};
    display.pipe_caps(&display, caps);
    CHECK(caps.max_fs_units >= 4u && caps.max_varyings >= 4u &&
          (caps.features & abi::kPipeFeatHw) && (caps.features & abi::kPipeFeatCompute) &&
          (caps.features & abi::kPipeFeatVertexHw));

    // Verify clear job submits Fragment job (type 9) on JS0
    std::vector<uint32_t> color_buf(64u * 64u, 0u);
    gpu::pipe::State st{};
    st.ncolor = 1u;
    st.color[0].mem = {reinterpret_cast<uintptr_t>(color_buf.data()), color_buf.size() * 4u};
    st.color[0].width = 64u; st.color[0].height = 64u; st.color[0].pitch = 256u;
    st.color[0].fmt = abi::PipeFmt::kB8G8R8A8Unorm;
    gpu::pipe::Clear cl{};
    cl.mask = abi::kPipeClearColor;
    cl.color[0] = 0.2f; cl.color[1] = 0.4f; cl.color[2] = 0.8f; cl.color[3] = 1.0f;
    CHECK(display.pipe_raster_clear(&display, st, cl) == fb::FbDev::RasterResult::kSubmitted);
    CHECK(submitted.size() >= 2u); // WRITE_VALUE(JS1) + FRAGMENT(JS0)
    CHECK(submitted.back().slot == 0u && submitted.back().type == kJobTypeFragment);

    // Build VS + textured, alpha-blended FS and submit 3D triangle draw!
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
    const auto t_tex = fs.temp();
    Inst ti{};
    ti.op = Op::kTex; ti.unit = 0; ti.target = TexTarget::k2D;
    ti.dst = rdst(t_tex); ti.src[0] = f_uv;
    fs.code.push(ti);
    fs.emit(Op::kMul, f_out, rsrc(t_tex), f_col);

    gpu::pipe::Shader* hw_fs = display.pipe_shader_create(&display, fs);
    CHECK(hw_fs != nullptr);
    display.pipe_shader_destroy(&display, hw_fs);

    gpu::pipe::Shader* sw_vs = gpu::sw::sw_shader_create(vs);
    gpu::pipe::Shader* sw_fs = gpu::sw::sw_shader_create(fs);
    CHECK(sw_vs != nullptr && sw_fs != nullptr);

    struct Vert { float pos[4]; float uv[4]; float col[4]; };
    Vert verts[3] = {
        {{-0.8f, -0.8f, 0.5f, 1.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f, 0.5f}},
        {{ 0.8f, -0.8f, 0.5f, 1.0f}, {1.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f, 0.5f}},
        {{ 0.0f,  0.8f, 0.5f, 1.0f}, {0.5f, 1.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 1.0f, 0.5f}},
    };
    std::vector<uint32_t> tex_pixels(16u * 16u, 0xFFFFFFFFu);

    st.vs_ir = &vs;
    st.fs_ir = &fs;
    st.vs = sw_vs;
    st.fs = sw_fs;
    st.vp = {0.0f, 64.0f, 64.0f, -64.0f, 0.0f, 1.0f};
    st.vb[0] = {{reinterpret_cast<uintptr_t>(verts), sizeof(verts)}, sizeof(Vert)};
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    st.attrib[1] = {1, 0, abi::PipeFmt::kR32G32B32A32Float, 16};
    st.attrib[2] = {2, 0, abi::PipeFmt::kR32G32B32A32Float, 32};
    st.nattrib = 3u;
    st.blend[0].enable = true;
    st.blend[0].src_rgb = abi::PipeBlendFactor::kSrcAlpha;
    st.blend[0].dst_rgb = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    st.blend[0].eq_rgb  = abi::PipeBlendEq::kAdd;
    st.blend[0].src_a   = abi::PipeBlendFactor::kOne;
    st.blend[0].dst_a   = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    st.blend[0].eq_a    = abi::PipeBlendEq::kAdd;
    st.tex[gpu::pipe::kStageFs][0].tex.mem = {reinterpret_cast<uintptr_t>(tex_pixels.data()), tex_pixels.size() * 4u};
    st.tex[gpu::pipe::kStageFs][0].tex.fmt = abi::PipeFmt::kR8G8B8A8Unorm;
    st.tex[gpu::pipe::kStageFs][0].tex.target = abi::PipeTexTarget::k2D;
    st.tex[gpu::pipe::kStageFs][0].tex.width = 16u;
    st.tex[gpu::pipe::kStageFs][0].tex.height = 16u;
    st.tex[gpu::pipe::kStageFs][0].samp.min = abi::PipeFilter::kLinear;
    st.tex[gpu::pipe::kStageFs][0].samp.mag = abi::PipeFilter::kLinear;

    const size_t before = submitted.size();
    gpu::pipe::Draw draw{abi::PipePrim::kTriangles, false, 0, 3};
    CHECK(display.pipe_raster(&display, st, draw) == fb::FbDev::RasterResult::kSubmitted);
    CHECK(display.pipe_raster_flush(&display, false));
    // Must have submitted TILER (type 7) on JS1 followed by FRAGMENT (type 9) on JS0!
    CHECK(submitted.size() == before + 2u);
    if (submitted.size() >= before + 2u) {
        CHECK(submitted[before].slot == 1u && submitted[before].type == kJobTypeTiler);
        CHECK(submitted[before + 1u].slot == 0u && submitted[before + 1u].type == kJobTypeFragment);
    }

    gpu::sw::sw_shader_destroy(sw_vs);
    gpu::sw::sw_shader_destroy(sw_fs);

    // Verify GPU-side pipe_clear + pipe_draw (VertexJob -> TilerJob on JS1 + FragmentJob on JS0)
    display.sys_limit = 16ull << 20;
    uint64_t vb_off = 0, tex_off = 0, sb0_off = 0, sb1_off = 0;
    uint8_t *vb_cpu = nullptr, *tex_cpu = nullptr, *sb0_cpu = nullptr, *sb1_cpu = nullptr;
    CHECK(display.hw_sys_take(&display, 4096u, vb_off, vb_cpu));
    CHECK(display.hw_sys_take(&display, 4096u, tex_off, tex_cpu));
    CHECK(display.hw_sys_take(&display, 4096u, sb0_off, sb0_cpu));
    CHECK(display.hw_sys_take(&display, 4096u, sb1_off, sb1_cpu));
    CHECK(display.hw_sys_cpu(&display, vb_off, 64u) == vb_cpu);

    gpu::pipe::Shader* hw_vs = display.pipe_shader_create(&display, vs);
    gpu::pipe::Shader* hw_fs2 = display.pipe_shader_create(&display, fs);
    CHECK(hw_vs != nullptr && hw_fs2 != nullptr);

    gpu::pipe::State pst{};
    pst.ncolor = 1u;
    pst.color[0].mem = {0u, 64u * 64u * 4u};
    pst.color[0].width = 64u; pst.color[0].height = 64u; pst.color[0].pitch = 256u;
    pst.color[0].fmt = abi::PipeFmt::kB8G8R8A8Unorm;
    pst.vs = hw_vs; pst.fs = hw_fs2;
    pst.vp = {0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f};
    pst.vb[0] = {{vb_off, 4096u}, sizeof(Vert), 0u, 0u};
    pst.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    pst.attrib[1] = {1, 0, abi::PipeFmt::kR32G32B32A32Float, 16};
    pst.attrib[2] = {2, 0, abi::PipeFmt::kR32G32B32A32Float, 32};
    pst.nattrib = 3u;
    pst.tex[gpu::pipe::kStageFs][0].tex.mem = {tex_off, 4096u};
    pst.tex[gpu::pipe::kStageFs][0].tex.fmt = abi::PipeFmt::kR8G8B8A8Unorm;
    pst.tex[gpu::pipe::kStageFs][0].tex.target = abi::PipeTexTarget::k2D;
    pst.tex[gpu::pipe::kStageFs][0].tex.width = 16u; pst.tex[gpu::pipe::kStageFs][0].tex.height = 16u;
    pst.tex[gpu::pipe::kStageFs][0].tex.pitch = 64u;

    const size_t clr_idx = submitted.size();
    CHECK(display.pipe_clear(&display, pst, cl));
    CHECK(submitted.size() == clr_idx + 1u && submitted[clr_idx].slot == 0u && submitted[clr_idx].type == kJobTypeFragment);

    const size_t draw_idx = submitted.size();
    CHECK(display.pipe_draw_supported(&display, pst, draw));
    CHECK(display.pipe_draw(&display, pst, draw));
    // Must emit VertexJob (JS1, type 5) -> TilerJob (JS1, type 7) -> FragmentJob (JS0, type 9)
    CHECK(submitted.size() == draw_idx + 3u);
    if (submitted.size() >= draw_idx + 3u) {
        CHECK(submitted[draw_idx].slot == 1u && submitted[draw_idx].type == kJobTypeVertex);
        CHECK(submitted[draw_idx + 1u].slot == 1u && submitted[draw_idx + 1u].type == kJobTypeTiler);
        CHECK(submitted[draw_idx + 2u].slot == 0u && submitted[draw_idx + 2u].type == kJobTypeFragment);
    }

    // Verify ComputeJob emission on JS2 via pipe_dispatch
    Module cs_mod;
    cs_mod.stage = Stage::kCompute;
    cs_mod.local_size[0] = 8u; cs_mod.local_size[1] = 1u; cs_mod.local_size[2] = 1u;
    const auto gid = isrc(cs_mod.input(Sem::kGlobalId));
    cs_mod.sbuf(0, false); cs_mod.sbuf(1, true);
    const auto t_off = cs_mod.temp(), t_val = cs_mod.temp();
    cs_mod.emit(Op::kShl, rdst(t_off, 1), gid, msrc(cs_mod.imm_u(4u, 4u, 4u, 4u)));
    Inst ld{}; ld.op = Op::kLdG; ld.unit = 0; ld.dst = rdst(t_val); ld.src[0] = rsrc(t_off);
    cs_mod.code.push(ld);
    Inst bar{}; bar.op = Op::kBarrier;
    cs_mod.code.push(bar);
    Inst st_i{}; st_i.op = Op::kStG; st_i.unit = 1; st_i.dst.mask = kMaskAll; st_i.src[0] = rsrc(t_off); st_i.src[1] = rsrc(t_val);
    cs_mod.code.push(st_i);

    gpu::pipe::Shader* hw_cs = display.pipe_shader_create(&display, cs_mod);
    CHECK(hw_cs != nullptr);
    pst.cs = hw_cs;
    pst.sbuf[0] = {sb0_off, 4096u};
    pst.sbuf[1] = {sb1_off, 4096u};
    gpu::pipe::Dispatch dp{};
    dp.groups[0] = 4u; dp.groups[1] = 2u; dp.groups[2] = 1u;
    const size_t cs_idx = submitted.size();
    CHECK(display.pipe_dispatch_supported(&display, pst, dp));
    CHECK(display.pipe_dispatch(&display, pst, dp));
    CHECK(submitted.size() == cs_idx + 1u);
    if (submitted.size() >= cs_idx + 1u) {
        CHECK(submitted[cs_idx].slot == 2u && submitted[cs_idx].type == kJobTypeCompute);
    }

    display.pipe_shader_destroy(&display, hw_vs);
    display.pipe_shader_destroy(&display, hw_fs2);
    display.pipe_shader_destroy(&display, hw_cs);
    display.hw_sys_give(&display, vb_off);
    display.hw_sys_give(&display, tex_off);
    display.hw_sys_give(&display, sb0_off);
    display.hw_sys_give(&display, sb1_off);
    CHECK(display.sys_used == 0u);
}

} // namespace

int main() {
    test_mmu_config();
    test_v7_descriptors();
    test_bifrost_isa_and_shaders();
    test_end_to_end_3d_submission();
    return fake::result("mali-bifrost");
}
