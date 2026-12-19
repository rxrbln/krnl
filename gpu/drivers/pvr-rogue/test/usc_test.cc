// Host checks for PowerVR Rogue USC encoders, fragment emitter and PDS wrappers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/usc.h"
#include "drivers/pvr-rogue/pds.h"
#include "drivers/pvr-rogue/target.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace {

using namespace pvr::rogue;

void expect_bytes(const uint8_t* got, const uint8_t* want, size_t n) {
    if (std::memcmp(got, want, n) != 0) {
        std::fprintf(stderr, "byte mismatch:\n got:");
        for (size_t i = 0; i < n; ++i) std::fprintf(stderr, " %02x", got[i]);
        std::fprintf(stderr, "\nwant:");
        for (size_t i = 0; i < n; ++i) std::fprintf(stderr, " %02x", want[i]);
        std::fprintf(stderr, "\n");
        std::abort();
    }
}

void test_encoders() {
    uint8_t b[16]{};
    {
        static const uint8_t w[] = {0x48, 0x20, 0xb0, 0x01, 0xc4, 0x40, 0x90, 0xc0,
                                    0x00, 0xc0, 0x00, 0x00, 0x00, 0xff, 0xf1, 0xff};
        assert(usc::enc_pixiter_w(b, usc::temp(0), 0, usc::coeff(4), usc::coeff(0), 1) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x02, 0x80, 0x6a, 0xff};
        assert(usc::enc_wdf(b, 0) == 4);
        expect_bytes(b, w, 4);
        static const uint8_t w1[] = {0x02, 0x80, 0xea, 0xff};
        assert(usc::enc_wdf(b, 1) == 4);
        expect_bytes(b, w1, 4);
    }
    {
        static const uint8_t w[] = {0x68, 0x42, 0xd0, 0x3c, 0xfa, 0x10, 0x87, 0xc0,
                                    0xc0, 0x80, 0x10, 0x00, 0x32, 0xc1, 0x00, 0xff};
        assert(usc::enc_max(b, usc::temp(1), usc::temp(0), usc::const_reg(0)) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x68, 0x42, 0xd0, 0x3c, 0xf0, 0x11, 0x87, 0xc1,
                                    0xc0, 0x82, 0x10, 0x00, 0x32, 0xa4, 0x00, 0xff};
        assert(usc::enc_min(b, usc::internal(0), usc::temp(1), usc::const_reg(64)) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x58, 0x92, 0x06, 0x9c, 0x20, 0xa4, 0x00, 0x00,
                                    0x00, 0x2c, 0xc0, 0x00, 0xf2, 0xff, 0xff, 0xff};
        assert(usc::enc_pack_u8888(b, usc::temp(0), usc::internal(0)) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x48, 0x4a, 0xd0, 0x3f, 0x87, 0xc0, 0x00, 0x00,
                                    0x00, 0x00, 0xa0, 0x00, 0xf2, 0xff, 0xff, 0xff};
        assert(usc::enc_mov(b, usc::pixout(0), usc::temp(0), true) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x88, 0x92, 0x40, 0x91, 0x80, 0x80, 0x40, 0xff,
                                    0x00, 0x00, 0xc0, 0x00, 0xf2, 0xff, 0xff, 0xff};
        assert(usc::enc_mov_imm(b, usc::temp(0), 0xff408080u) == 16);
        expect_bytes(b, w, 16);
    }
    {
        static const uint8_t w[] = {0x04, 0x80, 0xee, 0x00, 0xf2, 0xff, 0xff, 0xff};
        assert(usc::enc_end_frag(b) == 8);
        expect_bytes(b, w, 8);
    }
}

void test_fragment_ir() {
    // Matches the fixed-function Gouraud fragment shader IR:
    //   r0 = in0; r1 = max(r0, 0); r0 = min(r1, 1); out0 = r0
    gpu::shader::Module m;
    m.stage = gpu::shader::Stage::kFragment;
    const uint32_t in = m.input(gpu::shader::Sem::kColor, 0);
    const uint32_t i0 = m.imm_f(0.0f, 0.0f, 0.0f, 0.0f);
    const uint32_t i1 = m.imm_f(1.0f, 1.0f, 1.0f, 1.0f);
    const uint32_t out = m.output(gpu::shader::Sem::kColor, 0);
    const uint32_t r0 = m.temp(), r1 = m.temp();
    m.emit(gpu::shader::Op::kMov, gpu::shader::rdst(r0), gpu::shader::isrc(in));
    m.emit(gpu::shader::Op::kMax, gpu::shader::rdst(r1), gpu::shader::rsrc(r0),
           gpu::shader::msrc(i0));
    m.emit(gpu::shader::Op::kMin, gpu::shader::rdst(r0), gpu::shader::rsrc(r1),
           gpu::shader::msrc(i1));
    m.emit(gpu::shader::Op::kMov, gpu::shader::odst(out), gpu::shader::rsrc(r0));
    assert(!m.failed());

    usc::FragProgram p{};
    assert(usc::compile_fragment(m, p));
    assert(p.uses_varying);
    assert(p.bytes > 0 && (p.bytes & 15u) == 0);
    assert(p.temps > 0 && p.temps <= 64);
    // Must contain BXE ditr varying fetches and end.frag.
    uint32_t ditr = 0;
    bool end = false, olchk = false;
    for (uint32_t i = 0; i + 8 <= p.bytes; ++i) {
        if (p.code[i] == 0x04 && p.code[i + 1] == 0x80 && p.code[i + 2] == 0x78) ++ditr;
        if (p.code[i] == 0x04 && p.code[i + 1] == 0x80 && p.code[i + 2] == 0xee) end = true;
        if (p.code[i] == 0x48 && p.code[i + 1] == 0x4a) olchk = true;
    }
    assert(ditr == 4u && end && olchk);

    // Constant color shader.
    gpu::shader::Module mc;
    mc.stage = gpu::shader::Stage::kFragment;
    const uint32_t ci = mc.imm_f(1.0f, 0.5f, 0.25f, 1.0f);
    const uint32_t co = mc.output(gpu::shader::Sem::kColor, 0);
    mc.emit(gpu::shader::Op::kMov, gpu::shader::odst(co), gpu::shader::msrc(ci));
    usc::FragProgram pc{};
    assert(usc::compile_fragment(mc, pc));
    assert(!pc.uses_varying);
    assert(pc.bytes > 0 && (pc.bytes & 15u) == 0);

    // Unsupported op is declined cleanly.
    gpu::shader::Module mu;
    mu.stage = gpu::shader::Stage::kFragment;
    const uint32_t uo = mu.output(gpu::shader::Sem::kColor, 0);
    const uint32_t ui = mu.input(gpu::shader::Sem::kColor, 0);
    mu.emit(gpu::shader::Op::kDp4, gpu::shader::rdst(mu.temp()), gpu::shader::isrc(ui),
            gpu::shader::isrc(ui));
    mu.emit(gpu::shader::Op::kMov, gpu::shader::odst(uo), gpu::shader::rsrc(0));
    usc::FragProgram pu{};
    assert(!usc::compile_fragment(mu, pu));
    assert(pu.why != nullptr);
}

void test_pds() {
    // Captured vertex PDS (A04 +0x400).
    {
        const auto p = pds::vertex_passthrough(0x18000u, 0x200006000ULL, 8u);
        static const uint32_t dw[] = {0x00018000u, 0x00000000u, 0x00000020u, 0x00000000u,
                                      0x00006000u, 0x00000002u, 0x80000008u, 0x00000000u};
        static const uint32_t cw[] = {0xe0080083u, 0xfc000002u, 0xd3000000u};
        assert(p.data_words == 8u && p.code_words == 3u);
        for (uint32_t i = 0; i < 8u; ++i) assert(p.data[i] == dw[i]);
        for (uint32_t i = 0; i < 3u; ++i) assert(p.code[i] == cw[i]);
    }
    // Captured triangle pixel kick (A04 +0xa0).
    {
        const auto p = pds::pixel_kick(0x18560u, 8u);
        assert(p.data[0] == 0x00018560u && p.data[1] == 0x00000010u && p.data_words == 8u);
        assert(p.code[0] == 0xf4000002u && p.code_words == 1u);
        const auto p4 = pds::pixel_kick(0x184d0u, 4u);
        assert(p4.data[1] == 0x00000008u);
    }
    // Captured pixel event PDS (A04 +0x000) and PBE state words.
    {
        const auto p = pds::pixel_event(0x18480u, 0x200000000ULL);
        static const uint32_t dw[] = {0x00018480u, 0x00000008u, 0x80000000u, 0x00082000u, 0x90000002u};
        assert(p.data_words == 8u && p.code_words == 2u);
        for (uint32_t i = 0; i < 5u; ++i) assert(p.data[i] == dw[i]);
        for (uint32_t i = 5u; i < 8u; ++i) assert(p.data[i] == 0u);
        assert(p.code[0] == 0xf0040101u && p.code[1] == 0xf4000002u);
        const auto s = pds::pixel_event(0x18480u, 0x4000000000ULL);
        assert(s.data[2] == 0u && s.data[3] == 0x00082010u);
    }
    // Captured flat coefficient program and perspective W+vec4 variant.
    {
        const auto f = pds::coeff_flat_vec4();
        static const uint32_t fw[] = {0x000c0000u, 0x80000000u, 0u, 0u};
        for (uint32_t i = 0; i < 4u; ++i) assert(f.data[i] == fw[i]);
        assert(f.code[0] == 0xf4000004u && f.code_words == 1u);
        const auto p = pds::coeff_perspective_vec4();
        static const uint32_t pw[] = {0x03000000u, 0u, 0x030d0202u, 0x80400000u};
        for (uint32_t i = 0; i < 4u; ++i) assert(p.data[i] == pw[i]);
        assert(p.code[0] == 0xf0000004u && p.code[1] == 0xf4000104u && p.code_words == 2u);
        const auto n = pds::coeff_noperspective_vec4();
        assert(n.data[0] == 0x030c0000u && n.data[1] == 0x80000000u);
        assert(n.code[0] == 0xf4000004u && n.code_words == 1u);
    }
}

} // namespace

int main() {
    test_encoders();
    test_fragment_ir();
    test_pds();
    std::puts("pvr-rogue usc/pds: ok");
    return 0;
}
