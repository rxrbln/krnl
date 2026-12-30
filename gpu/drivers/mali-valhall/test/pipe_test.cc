// Host tests for Mali Valhall v10 ISA encoder, descriptors (cross-checked against genxml/v10.xml),
// shader compiler (VS/FS/CS), and 3D/compute CSF command stream execution against model.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "model.h"

#include "drivers/mali-valhall/device.cc"
#include "drivers/mali-valhall/valhall_isa.h"
#include "drivers/mali-valhall/desc.h"
#include "drivers/mali-valhall/valhall_shader.cc"
#include "drivers/mali-valhall/pipe.cc"

#include <fstream>
#include <map>
#include <sstream>
#include <string>

namespace isa = fb::valhall::isa;
namespace desc = fb::valhall::desc;
namespace csf = fb::valhall::csf;
namespace sh = gpu::shader;

namespace {

// Little-endian 8-byte helper matching Mesa assembler-cases.txt byte order
constexpr uint64_t le8(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3, uint8_t b4, uint8_t b5, uint8_t b6, uint8_t b7) {
    return uint64_t(b0) | (uint64_t(b1) << 8) | (uint64_t(b2) << 16) | (uint64_t(b3) << 24) |
           (uint64_t(b4) << 32) | (uint64_t(b5) << 40) | (uint64_t(b6) << 48) | (uint64_t(b7) << 56);
}

// 1. Valhall v10 64-bit ISA bit-exact tests (cross-checked against Mesa valhall/test/assembler-cases.txt)
void test_valhall_isa() {
    // MOV.i32 r1, r2 -> 02 00 00 00 00 c1 91 00
    CHECK(isa::mov_i32(1, isa::reg(2)) == le8(0x02, 0x00, 0x00, 0x00, 0x00, 0xc1, 0x91, 0x00));
    // MOV.i32 r1, u5.w0 (u10) -> 8a 00 00 00 00 c1 91 00
    CHECK(isa::mov_i32(1, isa::uniform(10)) == le8(0x8a, 0x00, 0x00, 0x00, 0x00, 0xc1, 0x91, 0x00));
    // MOV.i32 r1, thread_local_pointer.w1 -> e3 00 00 00 00 c1 91 02
    CHECK(isa::mov_i32(1, isa::kFauTlsPtrHi, isa::Flow::kNone, isa::FauPage::kPage1) ==
          le8(0xe3, 0x00, 0x00, 0x00, 0x00, 0xc1, 0x91, 0x02));
    // MOV.i32 r1, workgroup_local_pointer.w0 -> e6 00 00 00 00 c1 91 02
    CHECK(isa::mov_i32(1, isa::kFauWlsPtrLo, isa::Flow::kNone, isa::FauPage::kPage1) ==
          le8(0xe6, 0x00, 0x00, 0x00, 0x00, 0xc1, 0x91, 0x02));
    // MOV.i32 r1, lane_id.w0 -> e2 00 00 00 00 c1 91 06
    CHECK(isa::mov_i32(1, isa::kFauLaneId, isa::Flow::kNone, isa::FauPage::kPage3) ==
          le8(0xe2, 0x00, 0x00, 0x00, 0x00, 0xc1, 0x91, 0x06));

    // FADD.f32 r0, r1, r2 (+ abs/neg/clamp)
    CHECK(isa::fadd_f32(0, isa::reg(1), isa::reg(2)) == le8(0x01, 0x02, 0x00, 0x00, 0x00, 0xc0, 0xa4, 0x00));
    CHECK(isa::fadd_f32(0, isa::reg(1), isa::reg(2), false, false, false, true) ==
          le8(0x01, 0x02, 0x00, 0x00, 0x20, 0xc0, 0xa4, 0x00));
    CHECK(isa::fadd_f32(0, isa::reg(1), isa::reg(2), false, false, true, false) ==
          le8(0x01, 0x02, 0x00, 0x00, 0x10, 0xc0, 0xa4, 0x00));
    CHECK(isa::fadd_f32(0, isa::reg(1), isa::reg(2), false, false, true, true, isa::Clamp::kM1_1) ==
          le8(0x01, 0x02, 0x00, 0x00, 0x32, 0xc0, 0xa4, 0x00));
    CHECK(isa::fadd_f32(0, isa::reg(1), isa::kImmOneF) == le8(0x01, 0xd0, 0x00, 0x00, 0x00, 0xc0, 0xa4, 0x00));

    // FMA.f32 r1, r1^, u4.w0, 0x0.neg -> 41 88 c0 00 04 c1 b2 00
    CHECK(isa::fma_f32(1, isa::reg(1, true), isa::uniform(8), isa::kImmZero, false, false, false, false, true, false) ==
          le8(0x41, 0x88, 0xc0, 0x00, 0x04, 0xc1, 0xb2, 0x00));
    // FMA.f32.wait1 r0, r0^, u4.w0, 0x0.neg -> 40 88 c0 00 04 c0 b2 10
    CHECK(isa::fmul_f32(0, isa::reg(0, true), isa::uniform(8), false, false, false, false, isa::Clamp::kNone,
                        isa::RoundMode::kRte, isa::Flow::kWait1) ==
          le8(0x40, 0x88, 0xc0, 0x00, 0x04, 0xc0, 0xb2, 0x10));

    // IADD.u32 r0, r1, 0x7060504 -> 01 c9 00 00 00 c0 a0 00
    CHECK(isa::iadd_u32(0, isa::reg(1), isa::imm_lut(9)) == le8(0x01, 0xc9, 0x00, 0x00, 0x00, 0xc0, 0xa0, 0x00));
    // IADD_IMM.i32 r54, 0x0, #0x0 -> c0 00 00 00 00 f6 10 01
    CHECK(isa::iadd_imm_i32(54, isa::kImmZero, 0u) == le8(0xc0, 0x00, 0x00, 0x00, 0x00, 0xf6, 0x10, 0x01));

    // LSHIFT_AND.i32.wait0 r11, r11^, 0x0.b00, r12^ -> 4b c0 4c 10 01 cb b4 08
    CHECK(isa::lshift_and_i32(11, isa::reg(11, true), isa::kImmZero, isa::reg(12, true), false, false, isa::Flow::kWait0) ==
          le8(0x4b, 0xc0, 0x4c, 0x10, 0x01, 0xcb, 0xb4, 0x08));

    // ICMP_OR.u32.ne.m1 r1, r0, u1.w0, 0x0 -> 00 82 c0 80 03 c1 f0 00
    CHECK(isa::icmp_or_u32(1, isa::reg(0), isa::uniform(2), isa::kImmZero, isa::Cond::kNe, isa::CmpResult::kM1) ==
          le8(0x00, 0x82, 0xc0, 0x80, 0x03, 0xc1, 0xf0, 0x00));
    // MUX.i32 r0, r0^, r4^, u0.w0 -> 40 44 80 00 01 c0 b8 00
    CHECK(isa::mux_i32(0, isa::reg(0, true), isa::reg(4, true), isa::uniform(0), isa::MuxMode::kIntZero) ==
          le8(0x40, 0x44, 0x80, 0x00, 0x01, 0xc0, 0xb8, 0x00));

    // BRANCHZ.reconverge r1^, offset:3 -> 41 03 00 00 00 c0 1f 50
    CHECK(isa::branchz(isa::reg(1, true), 3, false, isa::Flow::kReconverge) ==
          le8(0x41, 0x03, 0x00, 0x00, 0x00, 0xc0, 0x1f, 0x50));
    // BRANCHZ.reconverge r1^, offset:-8 -> 41 f8 ff ff 07 c0 1f 50
    CHECK(isa::branchz(isa::reg(1, true), -8, false, isa::Flow::kReconverge) ==
          le8(0x41, 0xf8, 0xff, 0xff, 0x07, 0xc0, 0x1f, 0x50));

    // NOP.end / NOP.wait0126 / BARRIER.slot7.wait
    CHECK(isa::nop(isa::Flow::kEnd) == le8(0x00, 0x00, 0x00, 0x00, 0x00, 0xc0, 0x00, 0x78));
    CHECK(isa::nop(isa::Flow::kWait0126) == le8(0x00, 0x00, 0x00, 0x00, 0x00, 0xc0, 0x00, 0x40));
    CHECK(isa::barrier(7u, isa::Flow::kWait) == le8(0x00, 0x00, 0x00, 0xc0, 0x01, 0xc0, 0x45, 0x48));

    // LEA_BUF_IMM.slot1.wait0 @r4:r5, r59^, table:0xD, index:0x0 -> 7b 0d 00 40 04 84 5e 08
    CHECK(isa::lea_buf_imm(4, isa::reg(59, true), 0xDu, 0u, 1u, isa::Flow::kWait0) ==
          le8(0x7b, 0x0d, 0x00, 0x40, 0x04, 0x84, 0x5e, 0x08));

    // LOAD.i32 / LOAD.i128 / STORE.i32 / STORE.i128
    CHECK(isa::load_i32(0, isa::reg(0, true), 0, true, isa::MemAccess::kNone, 0u, isa::Flow::kWait0) ==
          le8(0x40, 0x00, 0x00, 0x18, 0x82, 0x80, 0x60, 0x08));
    CHECK(isa::load_i128(4, isa::uniform(0), 0, true, isa::MemAccess::kNone, 0u, isa::Flow::kNone) ==
          le8(0x80, 0x00, 0x00, 0x38, 0xf8, 0x84, 0x60, 0x00));
    CHECK(isa::store_i32(0, isa::reg(2, true), 0, isa::MemAccess::kNone, 0u, isa::Flow::kReconverge) ==
          le8(0x42, 0x00, 0x00, 0x18, 0x02, 0x40, 0x61, 0x50));
    CHECK(isa::store_i128(4, isa::reg(0, true), 0, isa::MemAccess::kNone, 0u, isa::Flow::kEnd) ==
          le8(0x40, 0x00, 0x00, 0x38, 0x08, 0x44, 0x61, 0x78));

    // SHADDX.u64 [r0:r1], u1, [r60:r61].w0, shift:0x2 -> 82 3c 27 20 00 c0 a3 01
    CHECK(isa::shaddx_u64(0, isa::uniform(2), isa::reg(60), 2u) ==
          le8(0x82, 0x3c, 0x27, 0x20, 0x00, 0xc0, 0xa3, 0x01));

    // LD_ATTR_IMM.v4.f16.slot0 @r0:r1, r60^, r61^, index:0x1, table:0x1 -> 7c 7d 11 33 04 80 66 00
    CHECK(isa::ld_attr_imm(0, 2, isa::VecSize::kV4, isa::RegFmt::kF16, isa::reg(60, true), isa::reg(61, true), 1u, 1u, 0u) ==
          le8(0x7c, 0x7d, 0x11, 0x33, 0x04, 0x80, 0x66, 0x00));

    // ATEST.discard @r60, r60, 0x3F800000, atest_datum.w0 -> 3c d0 ea 00 02 bc 7d 68
    CHECK(isa::atest(60, isa::reg(60), isa::kImmOneF, isa::kFauAtestDatum, isa::Flow::kDiscard) ==
          le8(0x3c, 0xd0, 0xea, 0x00, 0x02, 0xbc, 0x7d, 0x68));

    // BLEND.slot0.v4.f32.end @r0:r1:r2:r3, blend_descriptor_0.w0, r60, target:0x0 -> f0 00 3c 32 08 40 7f 78
    CHECK(isa::blend(0, 4, isa::VecSize::kV4, isa::RegFmt::kF32, isa::fau_blend_desc(0), isa::reg(60), 0u, 0u, isa::Flow::kEnd) ==
          le8(0xf0, 0x00, 0x3c, 0x32, 0x08, 0x40, 0x7f, 0x78));

    // FRCP.f32.wait0126 r0, r0^.neg.abs -> 40 00 00 00 c0 c0 9c 40
    CHECK(isa::frcp_f32(0, isa::reg(0, true), true, true, isa::Flow::kWait0126) ==
          le8(0x40, 0x00, 0x00, 0x00, 0xc0, 0xc0, 0x9c, 0x40));
    // FRSQ.f32 r2, r1 -> 01 00 02 00 00 c2 9c 00
    CHECK(isa::frsq_f32(2, isa::reg(1)) == le8(0x01, 0x00, 0x02, 0x00, 0x00, 0xc2, 0x9c, 0x00));
    // F32_TO_S32.rtz r2, r2^.neg -> 42 00 0c c0 40 c2 90 00
    CHECK(isa::f32_to_s32(2, isa::reg(2, true), isa::RoundMode::kRtz, true, false) ==
          le8(0x42, 0x00, 0x0c, 0xc0, 0x40, 0xc2, 0x90, 0x00));
    // U32_TO_F32 r62, r62^ -> 7e 00 19 00 00 fe 90 00
    CHECK(isa::u32_to_f32(62, isa::reg(62, true)) == le8(0x7e, 0x00, 0x19, 0x00, 0x00, 0xfe, 0x90, 0x00));

    // LD_VAR_IMM & TEX_SINGLE sanity checks (opcode & fields)
    const uint64_t ldv = isa::ld_var_imm(4, 4, isa::VecSize::kV4, isa::RegFmt::kF32, isa::reg(61), 0u, 2u);
    CHECK(((ldv >> 48) & 0x1FFu) == 0x54u);
    CHECK(((ldv >> 40) & 0xFFu) == (0x80u | 4u));
    CHECK(((ldv >> 12) & 0xFFu) == 2u);

    const uint64_t tex = isa::tex_single(8, 4, 48, 2, isa::reg(52), isa::TexDim::k2D, 0xFu, isa::TexRegType::kF, true,
                                         isa::TexLod::kComputed);
    CHECK(((tex >> 48) & 0x1FFu) == 0x128u);
    CHECK(((tex >> 16) & 0x3Fu) == 8u);
    CHECK(((tex >> 40) & 0x3Fu) == 48u);
    CHECK(((tex >> 46) & 1u) == 1u); // 32-bit register width
    CHECK(((tex >> 36) & 7u) == 3u); // write_count - 1 = 3
    CHECK(((tex >> 33) & 7u) == 2u); // read_count = 2
}

// 2. Valhall v10 Descriptor packing & genxml/v10.xml field verification
struct XmlField {
    uint32_t word, bit, size;
};

std::string xml_attr(const std::string& tag, const char* name) {
    const std::string key = std::string(name) + "=\"";
    const size_t a = tag.find(key);
    if (a == std::string::npos) return {};
    const size_t b = tag.find('"', a + key.size());
    return tag.substr(a + key.size(), b - a - key.size());
}

std::map<std::string, std::map<std::string, XmlField>> load_v10_structs(const std::string& path) {
    std::map<std::string, std::map<std::string, XmlField>> out;
    std::ifstream f(path);
    if (!f) return out;
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string x = ss.str();
    for (size_t p = x.find("<struct name=\""); p != std::string::npos; p = x.find("<struct name=\"", p + 1)) {
        const size_t end = x.find("</struct>", p);
        const std::string sname = xml_attr(x.substr(p, x.find('>', p) - p), "name");
        for (size_t q = x.find("<field ", p); q < end; q = x.find("<field ", q + 1)) {
            const std::string tag = x.substr(q, x.find('>', q) - q);
            const std::string st = xml_attr(tag, "start");
            const std::string sz = xml_attr(tag, "size");
            if (st.empty() || sz.empty()) continue;
            uint32_t w = 0, b = 0;
            const size_t col = st.find(':');
            if (col != std::string::npos) {
                w = uint32_t(std::stoul(st.substr(0, col)));
                b = uint32_t(std::stoul(st.substr(col + 1)));
            } else {
                const uint32_t tot = uint32_t(std::stoul(st));
                w = tot / 32u, b = tot % 32u;
            }
            out[sname][xml_attr(tag, "name")] = {w, b, uint32_t(std::stoul(sz))};
        }
    }
    return out;
}

uint64_t extract_bits(const uint32_t* words, XmlField f) {
    const uint32_t start_bit = f.word * 32u + f.bit;
    uint64_t val = 0;
    for (uint32_t i = 0; i < f.size; ++i) {
        const uint32_t b = start_bit + i;
        if ((words[b / 32u] >> (b % 32u)) & 1u) val |= (1ull << i);
    }
    return val;
}

void test_v10_descriptors(const std::string& xml_path) {
    // Unconditional deterministic descriptor tests
    uint32_t spd[8]{};
    desc::SpdCfg sc{};
    sc.stage = desc::Stage::kFragment;
    sc.requires_helper_threads = true;
    sc.reg_alloc = desc::RegAlloc::k64PerThread;
    sc.preload = 0x3800u;
    sc.binary = 0x0000123456789AB0ull;
    desc::pack_spd(sc, spd);
    CHECK((spd[0] & 0xFu) == uint32_t(desc::DescType::kShader));
    CHECK(((spd[0] >> 4) & 0xFu) == uint32_t(desc::Stage::kFragment));
    CHECK(((spd[0] >> 28) & 1u) == 1u);
    CHECK(spd[1] == 0x3800u);
    CHECK((uint64_t(spd[2]) | (uint64_t(spd[3]) << 32)) == sc.binary);

    uint32_t fbd[16]{};
    desc::FbdCfg fc{};
    fc.width = 1920u, fc.height = 1080u;
    fc.bound_max_x = 1919u, fc.bound_max_y = 1079u;
    fc.tile_size = 16u, fc.rt_count = 2u, fc.color_buf_alloc = 8192u;
    fc.has_zs_crc_ext = true, fc.z_write_en = true, fc.z_clear = 1.0f;
    fc.tiler = 0x0000000100200000ull;
    desc::pack_fbd(fc, fbd);
    CHECK((fbd[8] & 0xFFFFu) == 1919u);
    CHECK((fbd[8] >> 16) == 1079u);
    CHECK(((fbd[11] >> 9) & 0xFu) == 4u);  // log2(16)
    CHECK(((fbd[11] >> 19) & 0xFu) == 1u); // rt_count - 1
    CHECK(((fbd[11] >> 24) & 0xFFu) == 8u); // 8192 >> 10
    CHECK(((fbd[12] >> 21) & 1u) == 1u);   // has_zs_crc_ext
    CHECK(fbd[13] == 0x3F800000u);

    const uint64_t fptr = desc::pack_fbd_ptr(0x10004000ull, 2u, true);
    CHECK((fptr & 1ull) == 1ull);
    CHECK(((fptr >> 1) & 1ull) == 1ull);
    CHECK(((fptr >> 2) & 0xFull) == 1ull);
    CHECK((fptr & ~63ull) == 0x10004000ull);

    uint32_t rtd[16]{};
    desc::RtdCfg rc{};
    rc.internal_buf_offset = 1024u;
    rc.internal_fmt = desc::ColorInternalFmt::kR8G8B8A8;
    rc.write_enable = true;
    rc.writeback_fmt = desc::ColorWriteFmt::kR8G8B8A8;
    rc.block_fmt = desc::BlockFmt::kLinear;
    rc.clean_tile_write = true;
    rc.base = 0x0000000100000000ull;
    rc.row_stride = 7680u;
    rc.clear[0] = 0xFF112233u;
    desc::pack_rtd(rc, rtd);
    CHECK(((rtd[0] >> 4) & 0xFFFu) == (1024u >> 4));
    CHECK((rtd[1] & 1u) == 1u);
    CHECK(((rtd[1] >> 31) & 1u) == 1u);
    CHECK(rtd[10] == 7680u);
    CHECK(rtd[12] == 0xFF112233u);

    uint32_t tctx[32]{};
    desc::TilerCtxCfg tc{};
    tc.polygon_list = 0x0000000101000000ull;
    tc.fb_width = 1920u, tc.fb_height = 1080u;
    tc.heap = 0x0000000102000000ull;
    tc.geom_buf = 0x0000000103000000ull;
    tc.geom_buf_size = 65536u;
    desc::pack_tiler_ctx(tc, tctx);
    CHECK((tctx[3] & 0xFFFFu) == 1919u);
    CHECK((tctx[3] >> 16) == 1079u);
    CHECK((tctx[8] & 0xFFFu) == (65536u >> 12));

    uint32_t dcd[32]{};
    desc::DcdCfg dc{};
    dc.flags0.front_ccw = true, dc.flags0.cull_back = true;
    dc.sample_mask = 0xFFFFu, dc.rt_mask = 0x3u;
    dc.depth_stencil = 0x0000000104000000ull;
    dc.blend_count = 2u, dc.blend = 0x0000000105000000ull;
    dc.shader = 0x0000000106000000ull;
    desc::pack_dcd(dc, dcd);
    CHECK(((dcd[0] >> 16) & 1u) == 1u);
    CHECK(((dcd[0] >> 18) & 1u) == 1u);
    CHECK((dcd[12] & 0xFu) == 2u);
    CHECK(((uint64_t(dcd[12]) | (uint64_t(dcd[13]) << 32)) & ~15ull) == dc.blend);
    CHECK((uint64_t(dcd[26]) | (uint64_t(dcd[27]) << 32)) == dc.shader);

    CHECK(desc::pack_compute_wg_size(8u, 4u, 2u) == ((7u) | (3u << 10) | (1u << 20)));

    // Cross-check descriptor bit positions against Mesa genxml/v10.xml if available
    const auto xml = load_v10_structs(xml_path);
    if (xml.empty()) {
        printf("pipe_test: SKIP v10.xml descriptor cross-check (%s not readable)\n", xml_path.c_str());
        return;
    }

    auto chk = [&](const char* sname, const char* fname, const uint32_t* words, uint64_t want) {
        auto sit = xml.find(sname);
        CHECK(sit != xml.end());
        if (sit == xml.end()) return;
        auto fit = sit->second.find(fname);
        CHECK(fit != sit->second.end());
        if (fit == sit->second.end()) return;
        const uint64_t got = extract_bits(words, fit->second);
        if (got != want) {
            fprintf(stderr, "v10.xml %s.%s: got 0x%llx want 0x%llx\n", sname, fname,
                    (unsigned long long)got, (unsigned long long)want);
        }
        CHECK(got == want);
    };

    chk("Shader Program", "Type", spd, uint64_t(desc::DescType::kShader));
    chk("Shader Program", "Stage", spd, uint64_t(desc::Stage::kFragment));
    chk("Shader Program", "Requires helper threads", spd, 1u);
    chk("Shader Program", "Register allocation", spd, uint64_t(desc::RegAlloc::k64PerThread));
    chk("Shader Program", "Preload", spd, 0x3800u);
    chk("Shader Program", "Binary", spd, sc.binary);

    chk("Framebuffer Parameters", "Width", fbd, 1919u);
    chk("Framebuffer Parameters", "Height", fbd, 1079u);
    chk("Framebuffer Parameters", "Effective Tile Size", fbd, 4u);
    chk("Framebuffer Parameters", "Render Target Count", fbd, 1u);
    chk("Framebuffer Parameters", "Color Buffer Allocation", fbd, 8u);
    chk("Framebuffer Parameters", "Has ZS CRC Extension", fbd, 1u);
    chk("Framebuffer Parameters", "Z Write Enable", fbd, 1u);
    chk("Framebuffer Parameters", "Z Clear", fbd, 0x3F800000u);
    chk("Framebuffer Parameters", "Tiler", fbd, fc.tiler);

    chk("RGB Render Target", "Internal Buffer Offset", rtd, 1024u >> 4);
    chk("RGB Render Target", "Internal Format", rtd, uint64_t(desc::ColorInternalFmt::kR8G8B8A8));
    chk("RGB Render Target", "Write Enable", rtd, 1u);
    chk("RGB Render Target", "Writeback Format", rtd, uint64_t(desc::ColorWriteFmt::kR8G8B8A8));
    chk("RGB Render Target", "Writeback Block Format", rtd, uint64_t(desc::BlockFmt::kLinear));
    chk("RGB Render Target", "Clean Tile Write Enable", rtd, 1u);

    chk("Tiler Context", "Polygon List", tctx, tc.polygon_list);
    chk("Tiler Context", "FB Width", tctx, 1919u);
    chk("Tiler Context", "FB Height", tctx, 1079u);
    chk("Tiler Context", "Heap", tctx, tc.heap);
    chk("Tiler Context", "Geometry buffer size", tctx, 65536u >> 12);
    chk("Tiler Context", "Geometry buffer", tctx, tc.geom_buf >> 12);

    chk("Draw", "Blend count", dcd, 2u);
    chk("Draw", "Blend", dcd, dc.blend >> 4);
    chk("Draw", "Depth/stencil", dcd, dc.depth_stencil);
}

// Helper shader IR builders
sh::Module make_vs() {
    sh::Module m;
    m.stage = sh::Stage::kVertex;
    const uint32_t in_pos = m.input(sh::Sem::kGeneric, 0);
    const uint32_t in_uv  = m.input(sh::Sem::kGeneric, 1);
    const uint32_t out_pos = m.output(sh::Sem::kPosition, 0);
    const uint32_t out_uv  = m.output(sh::Sem::kGeneric, 0);
    m.cbuf(0, 4); // MVP matrix in cbuf 0[0..3]
    m.emit(sh::Op::kDp4, sh::odst(out_pos, 0x1), sh::isrc(in_pos), sh::csrc(0, 0));
    m.emit(sh::Op::kDp4, sh::odst(out_pos, 0x2), sh::isrc(in_pos), sh::csrc(0, 1));
    m.emit(sh::Op::kDp4, sh::odst(out_pos, 0x4), sh::isrc(in_pos), sh::csrc(0, 2));
    m.emit(sh::Op::kDp4, sh::odst(out_pos, 0x8), sh::isrc(in_pos), sh::csrc(0, 3));
    m.emit(sh::Op::kMov, sh::odst(out_uv), sh::isrc(in_uv));
    return m;
}

sh::Module make_fs() {
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    const uint32_t in_uv = m.input(sh::Sem::kGeneric, 0, sh::Interp::kSmooth);
    const uint32_t out_col = m.output(sh::Sem::kColor, 0);
    const uint32_t t0 = m.temp();
    const uint32_t t1 = m.temp();
    const uint32_t im_half = m.imm_f(0.5f, 0.5f, 0.5f, 0.0f);
    m.sampler(0, sh::TexTarget::k2D);
    m.cbuf(0, 1);
    m.emit(sh::Op::kTex, sh::rdst(t0), sh::isrc(in_uv));
    m.emit(sh::Op::kSlt, sh::rdst(t1, 0x1), sh::rsrc(t0, sh::swz_rep(3)), sh::msrc(im_half, sh::swz_rep(0)));
    m.emit(sh::Op::kKill, {}, sh::rsrc(t1));
    m.emit(sh::Op::kMad, sh::odst(out_col), sh::rsrc(t0), sh::csrc(0, 0), sh::msrc(im_half));
    return m;
}

sh::Module make_cs() {
    sh::Module m;
    m.stage = sh::Stage::kCompute;
    m.local_size[0] = 8u, m.local_size[1] = 4u, m.local_size[2] = 1u;
    m.shared_bytes = 256u;
    const uint32_t gid = m.input(sh::Sem::kGlobalId, 0);
    const uint32_t lid = m.input(sh::Sem::kLocalId, 0);
    const uint32_t t_off = m.temp();
    const uint32_t t_val = m.temp();
    const uint32_t t_cmp = m.temp();
    const uint32_t im4 = m.imm_u(4u, 1u, 0u, 0u);
    m.sbuf(0, false);
    m.sbuf(1, true);
    m.cbuf(0, 1);
    // byte_off = gid.x * 4
    m.emit(sh::Op::kIMul, sh::rdst(t_off, 0x1), sh::isrc(gid), sh::msrc(im4));
    sh::Inst& ld = m.emit(sh::Op::kLdG, sh::rdst(t_val, 0x1), sh::rsrc(t_off));
    ld.unit = 0u;
    // store to shared memory at lid.x * 4, barrier, reload
    m.emit(sh::Op::kIMul, sh::rdst(t_cmp, 0x1), sh::isrc(lid), sh::msrc(im4));
    m.emit(sh::Op::kStS, sh::Dst{sh::File::kNone, 0x1, false, 0, 0, sh::kNoRel}, sh::rsrc(t_cmp), sh::rsrc(t_val));
    m.emit(sh::Op::kBarrier);
    m.emit(sh::Op::kLdS, sh::rdst(t_val, 0x1), sh::rsrc(t_cmp));
    // conditional branch + add
    m.emit(sh::Op::kINe, sh::rdst(t_cmp, 0x1), sh::rsrc(t_val), sh::msrc(im4, sh::swz_rep(2)));
    m.emit(sh::Op::kIf, {}, sh::rsrc(t_cmp));
    m.emit(sh::Op::kIAdd, sh::rdst(t_val, 0x1), sh::rsrc(t_val), sh::csrc(0, 0));
    m.emit(sh::Op::kEndIf);
    sh::Inst& st = m.emit(sh::Op::kStG, sh::Dst{sh::File::kNone, 0x1, false, 0, 0, sh::kNoRel}, sh::rsrc(t_off), sh::rsrc(t_val));
    st.unit = 1u;
    return m;
}

// 3. Valhall v10 Shader Compiler tests
void test_shader_compiler() {
    fb::valhall::CompiledShader vs, fs, cs;
    CHECK(fb::valhall::compile_shader(make_vs(), vs));
    CHECK(vs.stage == sh::Stage::kVertex);
    CHECK(vs.num_attribs == 2u);
    CHECK(vs.num_varyings == 1u);
    CHECK(vs.fau_count == 8u); // 4 vec4s = 16 dwords = 8 64-bit FAU slots
    CHECK(vs.words.size() > 10u);
    CHECK(((vs.words[vs.words.size() - 1u] >> 59) & 0xFu) == uint64_t(isa::Flow::kEnd));

    CHECK(fb::valhall::compile_shader(make_fs(), fs));
    CHECK(fs.stage == sh::Stage::kFragment);
    CHECK(fs.num_varyings == 1u);
    CHECK(fs.num_color_outs == 1u);
    CHECK(fs.uses_tex);
    CHECK(fs.uses_discard);
    CHECK(!fs.early_depth);
    bool saw_ld_var = false, saw_tex = false, saw_atest = false, saw_blend_end = false;
    for (uint64_t w : fs.words) {
        const uint32_t op = uint32_t((w >> 48) & 0x1FFu);
        if (op == 0x54u) saw_ld_var = true;
        if (op == 0x128u) saw_tex = true;
        if (op == 0x7Du) saw_atest = true;
        if (op == 0x7Fu && ((w >> 59) & 0xFu) == uint64_t(isa::Flow::kEnd)) saw_blend_end = true;
    }
    CHECK(saw_ld_var && saw_tex && saw_atest && saw_blend_end);

    CHECK(fb::valhall::compile_shader(make_cs(), cs));
    CHECK(cs.stage == sh::Stage::kCompute);
    CHECK(cs.local_size[0] == 8u && cs.local_size[1] == 4u && cs.local_size[2] == 1u);
    CHECK(cs.shared_bytes == 256u);
    bool saw_lea = false, saw_ld = false, saw_st = false, saw_bar = false, saw_brz = false;
    for (uint64_t w : cs.words) {
        const uint32_t op = uint32_t((w >> 48) & 0x1FFu);
        if (op == 0x5Eu) saw_lea = true;
        if (op == 0x60u) saw_ld = true;
        if (op == 0x61u) saw_st = true;
        if (op == 0x45u) saw_bar = true;
        if (op == 0x1Fu) saw_brz = true;
    }
    CHECK(saw_lea && saw_ld && saw_st && saw_bar && saw_brz);
}

// Synthetic firmware image for booting Device on model::Gpu
std::vector<uint8_t> synth_fw() {
    std::vector<uint8_t> b;
    auto u32 = [&](uint32_t v) { for (int i = 0; i < 4; ++i) b.push_back(uint8_t(v >> (8 * i))); };
    u32(csf::kImageMagic);
    b.insert(b.end(), {0, 0, 0, 0});
    u32(0x11223344u);
    u32(0);
    u32(0);
    // Single shared section
    const char name[] = "shared\0";
    const uint32_t ebytes = 4u + 20u + 8u;
    u32(csf::kEntryInterface | (ebytes << 8));
    u32(csf::kSecRead | csf::kSecWrite | csf::kSecShared | csf::kSecZero);
    u32(csf::kSharedRegionStart);
    u32(csf::kSharedRegionStart + model::kSharedBytes);
    const uint32_t data_off = uint32_t(b.size() + 8u + 8u);
    u32(data_off);
    u32(data_off);
    b.insert(b.end(), name, name + 8);
    const uint32_t sz = uint32_t(b.size());
    memcpy(&b[16], &sz, 4);
    return b;
}

// 4. End-to-End 3D & Compute CSF Pipe Submission against model::Gpu
void test_end_to_end_pipe() {
    model::Gpu gpu;
    model::g_gpu = &gpu;
    abi::IoRing ring{};
    usr::ring_init(ring);
    fake::device = [&] { gpu.tick(); };

    fb::valhall::Device dev;
    uint32_t mmio_dummy = 0;
    dev.ring = &ring;
    dev.mmio.base = &mmio_dummy;
    dev.mmio_bytes = 0x200000u;
    dev.clock_hz = 500000000u;

    CHECK(dev.probe());
    CHECK(dev.reset());
    CHECK(dev.power_l2());
    CHECK(dev.init_vms());

    auto fw = synth_fw();
    auto* fw_copy = static_cast<uint8_t*>(usr::malloc(fw.size()));
    memcpy(fw_copy, fw.data(), fw.size());
    CHECK(dev.load_firmware(fw_copy, fw.size()));
    CHECK(dev.boot());

    fb::valhall::Group* grp = dev.create_group(1u, 64u * 1024u);
    CHECK(grp != nullptr);

    // Fake display FbDev with 64 KiB DMA framebuffer
    uint64_t fb_pa = 0, fb_va = 0;
    abi::Sqe dq = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, 64u * 1024u, abi::kDmaWc, 1);
    dq.aux[0] = reinterpret_cast<uintptr_t>(&fb_pa);
    dq.aux[1] = reinterpret_cast<uintptr_t>(&fb_va);
    CHECK(usr::ring_call(ring, dq) == 0);

    fb::FbDev disp{};
    disp.width = 128u, disp.height = 128u, disp.pitch = 512u, disp.bpp = 32u;
    disp.pixels = reinterpret_cast<volatile uint32_t*>(uintptr_t(fb_va));
    disp.fb_bytes = 64u * 1024u, disp.vram_bytes = 64u * 1024u, disp.fb_dma = fb_pa;
    disp.sys_limit = 16ull << 20;

    fb::valhall::ValhallPipe pipe;
    CHECK(pipe.init(dev, *grp, disp));
    pipe.attach(disp);
    CHECK(disp.hw_3d_accel && disp.hw_stencil && disp.hw_depth24);
    CHECK(disp.pipe_2d_pitch == 64u && disp.pipe_tex_linear && disp.pipe_write != nullptr);
    CHECK(disp.pipe_caps && disp.pipe_shader_create && disp.pipe_draw && disp.pipe_clear && disp.pipe_dispatch);
    CHECK(disp.hw_sys_take && disp.hw_sys_map);

    // Verify caps & format caps
    abi::PipeCaps pc{};
    disp.pipe_caps(&disp, pc);
    CHECK(pc.level == uint32_t(abi::PipeLevel::kSm4));
    CHECK((pc.features & abi::kPipeFeatCompute) != 0u);
    CHECK((pc.features & abi::kPipeFeatVertexHw) != 0u);
    CHECK((disp.pipe_fmt_caps(&disp, abi::PipeFmt::kR8G8B8A8Unorm) & abi::kFmtCapRender) != 0u);
    CHECK((disp.pipe_fmt_caps(&disp, abi::PipeFmt::kZ24UnormS8Uint) & abi::kFmtCapRender) != 0u);

    // Test hw_sys_take / hw_sys_cpu / hw_sys_map
    uint64_t vb_off = 0, ib_off = 0, sb0_off = 0, sb1_off = 0, ind_off = 0;
    uint8_t *vb_cpu = nullptr, *ib_cpu = nullptr, *sb0_cpu = nullptr, *sb1_cpu = nullptr, *ind_cpu = nullptr;
    CHECK(disp.hw_sys_take(&disp, 4096u, vb_off, vb_cpu));
    CHECK(disp.hw_sys_take(&disp, 4096u, ib_off, ib_cpu));
    CHECK(disp.hw_sys_take(&disp, 4096u, sb0_off, sb0_cpu));
    CHECK(disp.hw_sys_take(&disp, 4096u, sb1_off, sb1_cpu));
    CHECK(disp.hw_sys_take(&disp, 4096u, ind_off, ind_cpu));
    CHECK(disp.hw_sys_cpu(&disp, vb_off, 64u) == vb_cpu);

    // Zero-copy hw_sys_map test
    uint64_t sh_pa = 0, sh_va = 0, mapped_off = 0;
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, 4096u, abi::kDmaWc, 2);
    sq.aux[0] = reinterpret_cast<uintptr_t>(&sh_pa);
    sq.aux[1] = reinterpret_cast<uintptr_t>(&sh_va);
    CHECK(usr::ring_call(ring, sq) == 0);
    CHECK(disp.hw_sys_map(&disp, &sh_pa, 1u, 4096u, reinterpret_cast<uint8_t*>(uintptr_t(sh_va)), mapped_off));
    CHECK(disp.hw_sys_cpu(&disp, mapped_off, 4096u) == reinterpret_cast<uint8_t*>(uintptr_t(sh_va)));
    disp.hw_sys_unmap(&disp, mapped_off);
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, uintptr_t(sh_va), 4096u, 0, 3));

    // Create VS, FS, CS shaders
    gpu::pipe::Shader* vs = disp.pipe_shader_create(&disp, make_vs());
    gpu::pipe::Shader* fs = disp.pipe_shader_create(&disp, make_fs());
    gpu::pipe::Shader* cs = disp.pipe_shader_create(&disp, make_cs());
    CHECK(vs && fs && cs);
    CHECK(pipe.shaders_live == 3u);

    // Prepare render state
    gpu::pipe::State st{};
    st.ncolor = 1u;
    st.color[0].mem = {0u, 64u * 1024u};
    st.color[0].width = 128u, st.color[0].height = 128u, st.color[0].pitch = 512u;
    st.color[0].fmt = abi::PipeFmt::kB8G8R8A8Unorm;
    st.zs.mem = {sb0_off, 4096u};
    st.zs.width = 128u, st.zs.height = 128u, st.zs.pitch = 512u;
    st.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint;
    st.vp = {0.0f, 0.0f, 128.0f, 128.0f, 0.0f, 1.0f};
    st.vs = vs, st.fs = fs, st.cs = cs;
    st.nattrib = 2u;
    st.vb[0] = {{vb_off, 4096u}, 32u, 0u, 0u};
    st.attrib[0] = {0u, 0u, abi::PipeFmt::kR32G32B32A32Float, 0u};
    st.attrib[1] = {1u, 0u, abi::PipeFmt::kR32G32Float, 16u};
    st.ib = {{ib_off, 4096u}, 2u, false, 0xFFFFu, 0u};
    st.blend[0].enable = true;
    st.blend[0].src_rgb = abi::PipeBlendFactor::kSrcAlpha;
    st.blend[0].dst_rgb = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    st.ds.depth_test = true, st.ds.depth_write = true;
    float mvp[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    st.cb[0][0] = {reinterpret_cast<const uint8_t*>(mvp), {}, sizeof(mvp)};
    float tint[4] = {1.0f, 0.5f, 0.25f, 1.0f};
    st.cb[1][0] = {reinterpret_cast<const uint8_t*>(tint), {}, sizeof(tint)};
    st.tex[1][0].tex.mem = {sb1_off, 4096u};
    st.tex[1][0].tex.fmt = abi::PipeFmt::kR8G8B8A8Unorm;
    st.tex[1][0].tex.width = 32u, st.tex[1][0].tex.height = 32u, st.tex[1][0].tex.pitch = 128u;

    // 4a. Test pipe_clear
    gpu::pipe::Clear cl{};
    cl.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil;
    cl.color[0] = 0.2f, cl.color[1] = 0.4f, cl.color[2] = 0.8f, cl.color[3] = 1.0f;
    cl.depth = 1.0f, cl.stencil = 0x5Au;
    CHECK(disp.pipe_clear(&disp, st, cl));
    CHECK(dev.wait(*grp, 0u, pipe.last_seq, 1000u));
    CHECK(gpu.frag_runs == 1u && gpu.frag_finishes == 1u);
    CHECK((gpu.last_fbd_ptr & 3ull) == 3ull); // valid MFBD tag + ZS ext present
    CHECK(dev.faults == 0u);

    // 4b. Test pipe_draw (non-indexed + indexed)
    gpu::pipe::Draw dr{};
    dr.prim = abi::PipePrim::kTriangles, dr.indexed = false, dr.first = 0u, dr.count = 3u, dr.instances = 1u;
    CHECK(disp.pipe_draw_supported(&disp, st, dr));
    CHECK(disp.pipe_draw(&disp, st, dr));
    CHECK(dev.wait(*grp, 0u, pipe.last_seq, 1000u));
    CHECK(gpu.idvs_runs == 1u && gpu.tiling_finishes == 1u && gpu.frag_runs == 2u);
    CHECK(gpu.last_index_count == 3u && gpu.last_heap_va != 0u);
    CHECK(dev.faults == 0u);

    dr.indexed = true, dr.count = 6u, dr.instances = 2u;
    CHECK(disp.pipe_draw(&disp, st, dr));
    CHECK(dev.wait(*grp, 0u, pipe.last_seq, 1000u));
    CHECK(gpu.idvs_runs == 2u && gpu.last_index_count == 6u);
    CHECK(dev.faults == 0u);

    // 4c. Test pipe_dispatch (direct + indirect)
    st.sbuf[0] = {sb0_off, 4096u};
    st.sbuf[1] = {sb1_off, 4096u};
    uint32_t cs_c[4] = {42u, 0u, 0u, 0u};
    st.cb[2][0] = {reinterpret_cast<const uint8_t*>(cs_c), {}, sizeof(cs_c)};

    gpu::pipe::Dispatch dp{};
    dp.groups[0] = 4u, dp.groups[1] = 2u, dp.groups[2] = 1u;
    CHECK(disp.pipe_dispatch_supported(&disp, st, dp));
    CHECK(disp.pipe_dispatch(&disp, st, dp));
    CHECK(dev.wait(*grp, 0u, pipe.last_seq, 1000u));
    CHECK(gpu.compute_runs == 1u);
    CHECK(gpu.last_wg_size == desc::pack_compute_wg_size(8u, 4u, 1u));
    CHECK(gpu.last_job_size[0] == 4u && gpu.last_job_size[1] == 2u && gpu.last_job_size[2] == 1u);
    CHECK(dev.faults == 0u);

    // Indirect compute dispatch (reads [7, 3, 2] from ind_off via LOAD_MULTIPLE)
    reinterpret_cast<uint32_t*>(ind_cpu)[0] = 7u;
    reinterpret_cast<uint32_t*>(ind_cpu)[1] = 3u;
    reinterpret_cast<uint32_t*>(ind_cpu)[2] = 2u;
    gpu::pipe::Dispatch dp_ind{};
    dp_ind.indirect = {ind_off, 12u};
    CHECK(disp.pipe_dispatch(&disp, st, dp_ind));
    CHECK(dev.wait(*grp, 0u, pipe.last_seq, 1000u));
    CHECK(gpu.compute_indirect_runs == 1u);
    CHECK(gpu.last_job_size[0] == 7u && gpu.last_job_size[1] == 3u && gpu.last_job_size[2] == 2u);
    CHECK(dev.faults == 0u);

    // Clean teardown
    disp.pipe_shader_destroy(&disp, vs);
    disp.pipe_shader_destroy(&disp, fs);
    disp.pipe_shader_destroy(&disp, cs);
    CHECK(pipe.shaders_live == 0u);
    disp.hw_sys_give(&disp, vb_off);
    disp.hw_sys_give(&disp, ib_off);
    disp.hw_sys_give(&disp, sb0_off);
    disp.hw_sys_give(&disp, sb1_off);
    disp.hw_sys_give(&disp, ind_off);
    CHECK(disp.sys_used == 0u);
    pipe.shutdown();
    dev.shutdown();
    fake::device = nullptr;
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, uintptr_t(fb_va), 64u * 1024u, 0, 4));
}

} // namespace

int main(int argc, char** argv) {
    const char* home = getenv("HOME");
    const std::string xml = argc > 1 ? argv[1] : std::string(home ? home : "") + "/src/mesa/src/panfrost/genxml/v10.xml";
    test_valhall_isa();
    test_v10_descriptors(xml);
    test_shader_compiler();
    test_end_to_end_pipe();
    return fake::result("mali-valhall pipe");
}
