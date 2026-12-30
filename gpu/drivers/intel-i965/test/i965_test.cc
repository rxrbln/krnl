// Host unit test suite for Intel Gen4 / Gen4.5 / Gen5 (Ironlake) i965 driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/pci.h"
#include "core/pipe.h"
#include "core/shader/ir.h"
#include "drivers/intel-i965/i965_3d.h"
#include "drivers/intel-i965/i965_eu.h"
#include "drivers/intel-i965/i965_internal.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void  free(void* p)    { std::free(p); }
} // namespace usr

namespace i2c {
void udelay(uint32_t) {}
} // namespace i2c

using namespace fb::i965;

namespace {

int g_tests = 0;
int g_fails = 0;

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        ++g_tests;                                                                       \
        if (!(cond)) {                                                                   \
            ++g_fails;                                                                   \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
        }                                                                                \
    } while (0)

#define CHECK_EQ(a, b)                                                                   \
    do {                                                                                 \
        ++g_tests;                                                                       \
        const auto _a = (a);                                                             \
        const auto _b = (b);                                                             \
        if (_a != _b) {                                                                  \
            ++g_fails;                                                                   \
            std::fprintf(stderr, "FAIL %s:%d: %s (0x%llx) != %s (0x%llx)\n",             \
                         __FILE__, __LINE__, #a, (unsigned long long)_a,                 \
                         #b, (unsigned long long)_b);                                    \
        }                                                                                \
    } while (0)

// Host-backed mock I965 hardware fixture (MMIO + 2 MiB GMADR + 64 KiB DMA)
struct MockI965 {
    static constexpr size_t kMmioBytes  = 0x240000u; // > 2 MiB so GTT window at 0x200000 fits
    static constexpr size_t kGmadrBytes = 4u * 1024u * 1024u; // 4 MiB (3 MiB VRAM + 1 MiB reserved tail)

    uint8_t* mmio_buf  = nullptr;
    uint8_t* gmadr_buf = nullptr;
    uint8_t* dma_buf   = nullptr;
    I965Dev dev{};

    explicit MockI965(I965Gen gen) {
        mmio_buf  = static_cast<uint8_t*>(std::calloc(1, kMmioBytes));
        gmadr_buf = static_cast<uint8_t*>(std::calloc(1, kGmadrBytes));
        dma_buf   = static_cast<uint8_t*>(std::calloc(1, kDmaTotalBytes));

        dev = I965Dev{};
        dev.gen = gen;
        dev.device_id = (gen == I965Gen::kGen5)  ? abi::kPciDevIntelIlkD :
                        (gen == I965Gen::kGen45) ? abi::kPciDevIntelG45  : abi::kPciDevIntelG965;
        dev.mmio = reinterpret_cast<uintptr_t>(mmio_buf);
        dev.dma_va = reinterpret_cast<uintptr_t>(dma_buf);
        dev.dma_pa = 0x10000000u;

        // Pre-set MI_MODE idle bit so i965_ring_init returns immediately.
        w32(&dev, kRegMiMode, kMiModeIdle);
        w32(&dev, kRegPgetblCtl, kPgetblEnabled);
        w32(&dev, kRegPipeADsl, 1000u); // past active height for ILK vblank wait

        const uintptr_t gtt_off = i965_gtt_mmio_offset(gen);
        dev.gtt_enabled = true;
        dev.gtt_va = dev.mmio + gtt_off;
        dev.gtt_max_entries = static_cast<uint32_t>((kMmioBytes - gtt_off) / 4u);

        const uint32_t tail_base = static_cast<uint32_t>(kGmadrBytes - kTailReserveBytes);
        const uintptr_t gmadr_va = reinterpret_cast<uintptr_t>(gmadr_buf);

        dev.base.name = i965_chip_name(dev.device_id, &dev.gen);
        dev.base.hw_present = true;
        dev.base.hw_2d_accel = true;
        dev.base.hw_cursor = true;
        dev.base.width = 640u;
        dev.base.height = 480u;
        dev.base.pitch = 640u * 4u;
        dev.base.bpp = 32u;
        dev.base.pixels = reinterpret_cast<volatile uint32_t*>(gmadr_va);
        dev.base.vram_bytes = tail_base;

        dev.inst_pool_gtt_off  = tail_base + kInstPoolOffRel;
        dev.inst_pool_va       = gmadr_va + dev.inst_pool_gtt_off;
        dev.state_pool_gtt_off = tail_base + kStatePoolOffRel;
        dev.state_pool_va      = gmadr_va + dev.state_pool_gtt_off;
        dev.scratch_gtt_off    = tail_base + kScratchOffRel;
        dev.scratch_va         = gmadr_va + dev.scratch_gtt_off;
        dev.ring_gtt_off       = tail_base + kRingOffRel;
        dev.ring_va            = gmadr_va + dev.ring_gtt_off;
        dev.cursor_gtt_off     = tail_base + kCursorOffRel;
    }

    ~MockI965() {
        std::free(mmio_buf);
        std::free(gmadr_buf);
        std::free(dma_buf);
    }

    void init_ring_and_3d() {
        CHECK(i965_ring_init(&dev));
        CHECK(dev.ring_ready);
        // Pre-advance HWS fence so i965_wait_idle completes immediately in host tests.
        auto* hws = reinterpret_cast<volatile uint32_t*>(dev.dma_va + kHwsOffset);
        hws[kHwsFenceIdx] = 0x7FFFFFFFu;
        i965_attach_3d(&dev);
        CHECK(dev.base.hw_3d_accel);
        CHECK(dev.base.pipe_draw != nullptr);
    }

    uint32_t ring_dw(uint32_t idx) const {
        const auto* ring = reinterpret_cast<const uint32_t*>(dev.ring_va);
        return ring[idx & (kRingDwords - 1u)];
    }

    const uint32_t* state_at_gtt(uint32_t gtt_addr) const {
        CHECK(gtt_addr >= dev.state_pool_gtt_off);
        CHECK(gtt_addr < dev.state_pool_gtt_off + kStatePoolBytes);
        return reinterpret_cast<const uint32_t*>(dev.state_pool_va + (gtt_addr - dev.state_pool_gtt_off));
    }
};

// ============================================================================
// 1. Chip Classification, Ironlake PCI IDs, GTT, DPLL, Display & Ring Tests
// ============================================================================

void test_chip_classification_and_quirks() {
    I965Gen g = I965Gen::kGen4;
    CHECK(std::strcmp(i965_chip_name(abi::kPciDevIntelI946GZ, &g), "intel-gma3000") == 0);
    CHECK(g == I965Gen::kGen4);
    CHECK(std::strcmp(i965_chip_name(abi::kPciDevIntelG35, &g), "intel-x3500") == 0);
    CHECK(g == I965Gen::kGen4);
    CHECK(std::strcmp(i965_chip_name(abi::kPciDevIntelG965, &g), "intel-x3000") == 0);
    CHECK(g == I965Gen::kGen4);
    CHECK(std::strcmp(i965_chip_name(abi::kPciDevIntelGM965, &g), "intel-x3100") == 0);
    CHECK(g == I965Gen::kGen4);

    CHECK(std::strcmp(i965_chip_name(abi::kPciDevIntelGM45, &g), "intel-x4500") == 0);
    CHECK(g == I965Gen::kGen45);
    CHECK(std::strcmp(i965_chip_name(abi::kPciDevIntelG45, &g), "intel-x4500") == 0);
    CHECK(g == I965Gen::kGen45);
    CHECK(std::strcmp(i965_chip_name(abi::kPciDevIntelG41, &g), "intel-x4500") == 0);
    CHECK(g == I965Gen::kGen45);

    // Ironlake Gen5 PCI IDs
    CHECK_EQ(abi::kPciDevIntelIlkD, 0x0042u);
    CHECK_EQ(abi::kPciDevIntelIlkM, 0x0046u);
    CHECK(std::strcmp(i965_chip_name(abi::kPciDevIntelIlkD, &g), "intel-ilk") == 0);
    CHECK(g == I965Gen::kGen5);
    CHECK(std::strcmp(i965_chip_name(abi::kPciDevIntelIlkM, &g), "intel-ilk-m") == 0);
    CHECK(g == I965Gen::kGen5);
    CHECK(std::strcmp(abi::pci_device_name(abi::kPciVendIntel, abi::kPciDevIntelIlkD, abi::kPciClassDisplay, 0), "intel-ilk") == 0);
    CHECK(std::strcmp(abi::pci_device_name(abi::kPciVendIntel, abi::kPciDevIntelIlkM, abi::kPciClassDisplay, 0), "intel-ilk") == 0);

    // Per-generation capability helpers
    CHECK_EQ(i965_gtt_mmio_offset(I965Gen::kGen4),  kGttMmioOffGen4);
    CHECK_EQ(i965_gtt_mmio_offset(I965Gen::kGen45), kGttMmioOffGen45);
    CHECK_EQ(i965_gtt_mmio_offset(I965Gen::kGen5),  kGttMmioOffGen5);
    CHECK(!i965_has_pln(I965Gen::kGen4));
    CHECK(i965_has_pln(I965Gen::kGen45));
    CHECK(i965_has_pln(I965Gen::kGen5));
    CHECK(!i965_gtt_cursor(I965Gen::kGen4));
    CHECK(i965_gtt_cursor(I965Gen::kGen45));
    CHECK(i965_gtt_cursor(I965Gen::kGen5));
}

void test_dpll_and_display_quirks() {
    // Verify DPLL divider search for Gen4, Gen4.5, and Gen5 (Ironlake 120 MHz PCH)
    const uint32_t clocks[] = {25175u, 40000u, 65000u, 108000u, 148500u};
    const I965Gen gens[] = {I965Gen::kGen4, I965Gen::kGen45, I965Gen::kGen5};
    for (I965Gen gen : gens) {
        for (uint32_t target : clocks) {
            uint32_t fp = 0, dpll = 0;
            CHECK(i965_calc_dpll(gen, target, false, &fp, &dpll));
            CHECK((dpll & kDpllVcoEnable) != 0u);
            const uint32_t n  = (fp >> 16) & 0x3Fu;
            const uint32_t m1 = (fp >> 8) & 0x3Fu;
            const uint32_t m2 = fp & 0x3Fu;
            const uint32_t m  = 5u * (m1 + 2u) + (m2 + 2u);
            const uint32_t ref = (gen == I965Gen::kGen5) ? 120000u : 96000u;
            const uint32_t vco = static_cast<uint32_t>((uint64_t{ref} * m) / (n + 2u));
            const uint32_t p1_bits = (dpll >> 16) & 0xFFu;
            uint32_t p1 = 0u;
            for (uint32_t b = 0; b < 8u; ++b) if (p1_bits & (1u << b)) p1 = b + 1u;
            CHECK(p1 >= 1u && p1 <= 8u);
            const uint32_t p2 = (dpll & (1u << 24)) ? 5u : 10u;
            const uint32_t actual = vco / (p1 * p2);
            const uint32_t diff = (actual > target) ? (actual - target) : (target - actual);
            CHECK(diff * 100u < target * 2u); // within 2%
            if (gen == I965Gen::kGen5) {
                // Ironlake PCH DPLL duplicates P1 bitmask into low byte [7:0] too
                CHECK_EQ(dpll & 0xFFu, p1_bits);
            }
        }
    }

    // Ironlake LVDS DPLL (p2 = 14)
    {
        uint32_t fp = 0, dpll = 0;
        CHECK(i965_calc_dpll(I965Gen::kGen5, 65000u, true, &fp, &dpll));
        CHECK((dpll & kDpllModeLvds) == kDpllModeLvds);
    }

    // Ironlake ring init & PCH/North display modeset verification
    {
        MockI965 ilk(I965Gen::kGen5);
        CHECK(i965_ring_init(&ilk.dev));
        CHECK_EQ(r32(&ilk.dev, kRegGtIer), kGtIrqRcsUser);
        CHECK_EQ(r32(&ilk.dev, kRegGtImr), ~kGtIrqRcsUser);
        CHECK((r32(&ilk.dev, kRegDeIer) & kDeIrqMaster) != 0u);
        CHECK_EQ(r32(&ilk.dev, kRegPrb0Start), ilk.dev.ring_gtt_off);

        // Mode set 800x600x32 on Ironlake must program PCH DPLL, FDI TX/RX, Transcoder A, CPU VGA, ILK Palette
        CHECK(i965_hw_set_mode(&ilk.dev.base, 800u, 600u, 32u));
        CHECK_EQ(r32(&ilk.dev, kRegCpuVgaCntrl), kVgaDispDisable);
        CHECK((r32(&ilk.dev, kRegPchDpllA) & kDpllVcoEnable) != 0u);
        CHECK((r32(&ilk.dev, kRegFdiTxACtl) & kFdiEnable) != 0u);
        CHECK((r32(&ilk.dev, kRegFdiRxACtl) & kFdiEnable) != 0u);
        CHECK((r32(&ilk.dev, kRegTransAConf) & kPipeConfEnable) != 0u);
        CHECK((r32(&ilk.dev, kRegPipeAConf) & kPipeConfEnable) != 0u);
        CHECK((r32(&ilk.dev, kRegPchAdpa) & kAdpaDacEnable) != 0u);
        CHECK_EQ(r32(&ilk.dev, kRegIlkPaletteA + 0x40u), 0x00101010u);
        CHECK((r32(&ilk.dev, kRegDspACntr) & kDspPlaneEnable) != 0u);

        // Ironlake cursor uses GTT offset
        uint32_t cur[64 * 64]{};
        cur[0] = 0xFF112233u;
        CHECK(i965_hw_cursor_set(&ilk.dev.base, cur, 4u, 4u));
        CHECK_EQ(r32(&ilk.dev, kRegCurABase), ilk.dev.cursor_gtt_off);

        // GTT mapping & repeated scratch page detection
        for (uint32_t p = 0; p < 16u; ++p) {
            CHECK(i965_gtt_map_page(&ilk.dev, p, 0x100000000ULL + uint64_t{p} * 4096ULL, true));
        }
        // Scratch pages after page 16
        for (uint32_t p = 16u; p < 24u; ++p) {
            CHECK(i965_gtt_map_page(&ilk.dev, p, 0x20000000ULL, true));
        }
        CHECK_EQ(i965_gtt_count_valid_pages(&ilk.dev, 32u), 16u);
    }

    // Gen4 uses physical DMA address for cursor and legacy IER/IMR
    {
        MockI965 gen4(I965Gen::kGen4);
        CHECK(i965_ring_init(&gen4.dev));
        CHECK_EQ(r32(&gen4.dev, kRegIer), kIrqUserInterrupt);
        CHECK_EQ(r32(&gen4.dev, kRegImr), ~kIrqUserInterrupt);

        uint32_t cur[64 * 64]{};
        cur[0] = 0xFF445566u;
        CHECK(i965_hw_cursor_set(&gen4.dev.base, cur, 0u, 0u));
        CHECK_EQ(r32(&gen4.dev, kRegCurABase), gen4.dev.dma_pa + kCursorDmaOff);

        CHECK(i965_hw_set_mode(&gen4.dev.base, 800u, 600u, 32u));
        CHECK_EQ(r32(&gen4.dev, kRegVgaCntrl), kVgaDispDisable);
        CHECK((r32(&gen4.dev, kRegDpllA) & kDpllVcoEnable) != 0u);
        CHECK((r32(&gen4.dev, kRegAdpa) & kAdpaDacEnable) != 0u);
    }
}

// ============================================================================
// 2. Gen4 / Gen4.5 / Gen5 EU ISA Instruction Encoding Tests
// ============================================================================

void test_eu_instruction_encoding() {
    // Test basic ALU ops: MOV, ADD, MUL, MAD, DP4, SEL, CMP (Align1 & Align16)
    {
        EuBuilder b(I965Gen::kGen4);
        b.align16 = true;
        b.exec = EuExec::k8;

        // MOV(8) r5.xy:f, -|r2.zwxy|:f {sat}
        b.saturate = true;
        b.mov(EuReg::grf(5).with_mask(0x3u), EuReg::grf(2).with_swz(0x4Eu).do_abs().neg());
        b.saturate = false;
        CHECK_EQ(b.size(), 1u);
        const EuInst& m = b.code[0];
        CHECK_EQ(m.get_bits(6, 0), static_cast<uint32_t>(EuOp::kMov));
        CHECK_EQ(m.get_bits(8, 8), 1u);    // Align16
        CHECK_EQ(m.get_bits(23, 21), static_cast<uint32_t>(EuExec::k8));
        CHECK_EQ(m.get_bits(31, 31), 1u);  // saturate
        CHECK_EQ(m.get_bits(33, 32), static_cast<uint32_t>(EuFile::kGrf));
        CHECK_EQ(m.get_bits(36, 34), static_cast<uint32_t>(EuType::kF));
        CHECK_EQ(m.get_bits(51, 48), 0x3u); // writemask .xy
        CHECK_EQ(m.get_bits(60, 53), 5u);   // dst r5
        CHECK_EQ(m.get_bits(76, 69), 2u);   // src0 r2
        CHECK_EQ(m.get_bits(77, 77), 1u);   // abs
        CHECK_EQ(m.get_bits(78, 78), 1u);   // neg
        CHECK_EQ(m.get_bits(65, 64), 2u);   // swz x = z
        CHECK_EQ(m.get_bits(67, 66), 3u);   // swz y = w
        CHECK_EQ(m.get_bits(81, 80), 0u);   // swz z = x
        CHECK_EQ(m.get_bits(83, 82), 1u);   // swz w = y

        // ADD(8) r6, r2, r3
        b.add(EuReg::grf(6), EuReg::grf(2), EuReg::grf(3));
        CHECK_EQ(b.code[1].get_bits(6, 0), static_cast<uint32_t>(EuOp::kAdd));
        CHECK_EQ(b.code[1].get_bits(108, 101), 3u);

        // MUL(8) r7, r4, r5
        b.mul(EuReg::grf(7), EuReg::grf(4), EuReg::grf(5));
        CHECK_EQ(b.code[2].get_bits(6, 0), static_cast<uint32_t>(EuOp::kMul));

        // MAD(8) r8, r2, r3, r4 via tmp r15 {sat} -> emits MUL(r15, r2, r3) + ADD(r8, r15, r4){sat}
        b.saturate = true;
        b.mad(EuReg::grf(8), EuReg::grf(2), EuReg::grf(3), EuReg::grf(4), EuReg::grf(15));
        b.saturate = false;
        CHECK_EQ(b.size(), 5u);
        CHECK_EQ(b.code[3].get_bits(6, 0), static_cast<uint32_t>(EuOp::kMul));
        CHECK_EQ(b.code[3].get_bits(31, 31), 0u); // MUL must not saturate
        CHECK_EQ(b.code[3].get_bits(60, 53), 15u);
        CHECK_EQ(b.code[4].get_bits(6, 0), static_cast<uint32_t>(EuOp::kAdd));
        CHECK_EQ(b.code[4].get_bits(31, 31), 1u); // ADD saturates
        CHECK_EQ(b.code[4].get_bits(60, 53), 8u);

        // DP4(8) r9, r2, r3
        b.dp4(EuReg::grf(9), EuReg::grf(2), EuReg::grf(3));
        CHECK_EQ(b.code[5].get_bits(6, 0), static_cast<uint32_t>(EuOp::kDp4));

        // SEL.ge(8) r10, r2, r3
        b.sel(EuReg::grf(10), EuReg::grf(2), EuReg::grf(3), EuCond::kGe);
        CHECK_EQ(b.code[6].get_bits(6, 0), static_cast<uint32_t>(EuOp::kSel));
        CHECK_EQ(b.code[6].get_bits(27, 24), static_cast<uint32_t>(EuCond::kGe));

        // CMP.l(8) null, r2, r3
        b.cmp(EuReg::null_reg(EuType::kF), EuCond::kL, EuReg::grf(2), EuReg::grf(3));
        CHECK_EQ(b.code[7].get_bits(6, 0), static_cast<uint32_t>(EuOp::kCmp));
        CHECK_EQ(b.code[7].get_bits(27, 24), static_cast<uint32_t>(EuCond::kL));
        CHECK_EQ(b.code[7].get_bits(33, 32), static_cast<uint32_t>(EuFile::kArf));
        CHECK_EQ(b.code[7].get_bits(60, 53), kArfNull);
    }

    // Test PLN (Gen4.5/5 native vs Gen4 LINE + MAC fallback)
    {
        EuBuilder b4(I965Gen::kGen4);
        b4.pln(EuReg::grf(12), EuReg::grf(4, 16), EuReg::grf(8));
        CHECK_EQ(b4.size(), 2u);
        CHECK_EQ(b4.code[0].get_bits(6, 0), static_cast<uint32_t>(EuOp::kLine));
        CHECK_EQ(b4.code[1].get_bits(6, 0), static_cast<uint32_t>(EuOp::kMac));
        CHECK_EQ(b4.code[1].get_bits(60, 53), 12u);

        EuBuilder b45(I965Gen::kGen45);
        b45.pln(EuReg::grf(12), EuReg::grf(4, 16), EuReg::grf(8));
        CHECK_EQ(b45.size(), 1u);
        CHECK_EQ(b45.code[0].get_bits(6, 0), static_cast<uint32_t>(EuOp::kPln));
        CHECK_EQ(b45.code[0].get_bits(60, 53), 12u);
        CHECK_EQ(b45.code[0].get_bits(108, 101), 8u);

        EuBuilder b5(I965Gen::kGen5);
        b5.pln(EuReg::grf(12), EuReg::grf(4, 16), EuReg::grf(8));
        CHECK_EQ(b5.size(), 1u);
        CHECK_EQ(b5.code[0].get_bits(6, 0), static_cast<uint32_t>(EuOp::kPln));
    }

    // Test SEND descriptors across Gen4, Gen4.5, and Gen5 (URB, FB Write, Sampler, Math, FF_SYNC)
    for (I965Gen gen : {I965Gen::kGen4, I965Gen::kGen45, I965Gen::kGen5}) {
        EuBuilder b(gen);
        b.exec = EuExec::k8;

        // 0: URB WRITE (mlen=4, rlen=0, offset=4, transpose, used=1, complete=1, eot=1)
        b.send_urb_write(EuReg::null_reg(EuType::kUd), 0u, EuReg::grf(0, 0, EuType::kUd),
                         4u, 0u, 4u, kUrbSwzTranspose, false, true, true, true);
        // 1: FB WRITE (bti=1, mlen=6, last_rt=1, eot=1)
        b.send_fb_write(0u, EuReg::grf(0, 0, EuType::kUw), 1u, 6u, true, true);
        // 2: SAMPLER (bti=9, sampler=1, msg_type=0, mlen=3, rlen=4, simd8)
        b.send_sampler(EuReg::grf(10), 0u, EuReg::grf(0, 0, EuType::kUd), 9u, 1u, 0u, 3u, 4u, kSampSimd8);
        // 3: MATH INV (base_mrf=1, mlen=1, rlen=1)
        b.send_math(EuReg::grf(14), kMathInv, 1u, EuReg::grf(15), false, false);

        const EuInst& urb  = b.code[0];
        const EuInst& fb   = b.code[1];
        const EuInst& samp = b.code[2];
        const EuInst& math = b.code[3];

        for (uint32_t i = 0; i < 4u; ++i) {
            CHECK_EQ(b.code[i].get_bits(6, 0), static_cast<uint32_t>(EuOp::kSend));
        }

        if (gen == I965Gen::kGen5) {
            // Gen5: SFID in DW2[31:28] (bits 95:92), mlen[124:121], rlen[120:116], header[115]
            CHECK_EQ(urb.get_bits(95, 92), kSfidUrb);
            CHECK_EQ(urb.get_bits(124, 121), 4u);
            CHECK_EQ(urb.get_bits(120, 116), 0u);
            CHECK_EQ(urb.get_bits(115, 115), 1u);
            CHECK_EQ(urb.get_bits(127, 127), 1u); // EOT

            CHECK_EQ(fb.get_bits(95, 92), kSfidDpWrite);
            CHECK_EQ(fb.get_bits(124, 121), 6u);
            CHECK_EQ(fb.get_bits(115, 115), 1u);
            CHECK_EQ(fb.get_bits(127, 127), 1u);
            CHECK_EQ(fb.get_bits(103, 96), 1u);   // BTI = 1
            CHECK_EQ(fb.get_bits(106, 104), kRtMsgSimd8Sub01);
            CHECK_EQ(fb.get_bits(107, 107), 1u);  // last_rt
            CHECK_EQ(fb.get_bits(110, 108), kDpWriteRt);

            CHECK_EQ(samp.get_bits(95, 92), kSfidSampler);
            CHECK_EQ(samp.get_bits(124, 121), 3u);
            CHECK_EQ(samp.get_bits(120, 116), 4u);
            CHECK_EQ(samp.get_bits(113, 112), kSampSimd8); // MD[17:16]
            CHECK_EQ(samp.get_bits(107, 104), 1u);         // sampler=1
            CHECK_EQ(samp.get_bits(103, 96), 9u);          // BTI=9

            CHECK_EQ(math.get_bits(95, 92), kSfidMath);
            CHECK_EQ(math.get_bits(115, 115), 0u); // header_present = false
            CHECK_EQ(math.get_bits(99, 96), kMathInv);
        } else {
            // Gen4 / Gen4.5: SFID in DW3[27:24] (bits 123:120), mlen[119:116], rlen[115:112]
            CHECK_EQ(urb.get_bits(123, 120), kSfidUrb);
            CHECK_EQ(urb.get_bits(119, 116), 4u);
            CHECK_EQ(urb.get_bits(115, 112), 0u);
            CHECK_EQ(urb.get_bits(127, 127), 1u);
            CHECK_EQ(urb.get_bits(107, 106), kUrbSwzTranspose);
            CHECK_EQ(urb.get_bits(111, 110), 3u); // complete | used

            CHECK_EQ(fb.get_bits(123, 120), kSfidDpWrite);
            CHECK_EQ(fb.get_bits(119, 116), 6u);
            CHECK_EQ(fb.get_bits(127, 127), 1u);
            CHECK_EQ(fb.get_bits(103, 96), 1u);
            CHECK_EQ(fb.get_bits(110, 108), kDpWriteRt);

            CHECK_EQ(samp.get_bits(123, 120), kSfidSampler);
            CHECK_EQ(samp.get_bits(119, 116), 3u);
            CHECK_EQ(samp.get_bits(115, 112), 4u);
            CHECK_EQ(samp.get_bits(107, 104), 1u);
            CHECK_EQ(samp.get_bits(103, 96), 9u);

            CHECK_EQ(math.get_bits(123, 120), kSfidMath);
            CHECK_EQ(math.get_bits(119, 116), 1u);
            CHECK_EQ(math.get_bits(115, 112), 1u);
            CHECK_EQ(math.get_bits(99, 96), kMathInv);
        }
    }

    // Test Gen4 vs Gen5 control flow jump scaling (1 vs 2)
    {
        EuBuilder b4(I965Gen::kGen4);
        const uint32_t if4 = b4.emit_if(EuExec::k8);
        b4.nop();
        const uint32_t end4 = b4.emit_endif(EuExec::k8);
        b4.patch_jump(if4, static_cast<int32_t>(end4 - if4));
        CHECK_EQ(b4.code[if4].dw[3], 2u);

        EuBuilder b5(I965Gen::kGen5);
        const uint32_t if5 = b5.emit_if(EuExec::k8);
        b5.nop();
        const uint32_t end5 = b5.emit_endif(EuExec::k8);
        b5.patch_jump(if5, static_cast<int32_t>(end5 - if5));
        CHECK_EQ(b5.code[if5].dw[3], 4u);
    }
}

// ============================================================================
// 3. VS / SF / CLIP / WM Shader Lowering Tests
// ============================================================================

gpu::shader::Module build_test_vs() {
    using namespace gpu::shader;
    Module m;
    m.stage = Stage::kVertex;
    const uint32_t in_pos = m.input(Sem::kGeneric, 0);
    const uint32_t in_col = m.input(Sem::kGeneric, 1);
    const uint32_t in_uv  = m.input(Sem::kGeneric, 2);
    const uint32_t out_pos = m.output(Sem::kPosition, 0);
    const uint32_t out_col = m.output(Sem::kColor, 0);
    const uint32_t out_uv  = m.output(Sem::kTexCoord, 0);
    m.cbuf(0, 4); // 4x4 MVP matrix in c[0][0..3]
    const uint32_t t0 = m.temp();
    const uint32_t t1 = m.temp();
    const uint32_t imm_scale = m.imm_f(0.5f, 0.5f, 0.5f, 1.0f);

    // out_pos = MVP * in_pos via 4 DP4s
    m.emit(Op::kDp4, odst(out_pos, 0x1), isrc(in_pos), csrc(0, 0));
    m.emit(Op::kDp4, odst(out_pos, 0x2), isrc(in_pos), csrc(0, 1));
    m.emit(Op::kDp4, odst(out_pos, 0x4), isrc(in_pos), csrc(0, 2));
    m.emit(Op::kDp4, odst(out_pos, 0x8), isrc(in_pos), csrc(0, 3));
    // out_col = mad(in_col, imm_scale, imm_scale)
    m.emit(Op::kMad, rdst(t0), isrc(in_col), msrc(imm_scale), msrc(imm_scale));
    m.emit(Op::kSlt, rdst(t1), rsrc(t0), msrc(imm_scale));
    m.emit(Op::kSel, odst(out_col), rsrc(t1), rsrc(t0), isrc(in_col));
    m.emit(Op::kMov, odst(out_uv), isrc(in_uv));
    m.emit(Op::kRet);
    return m;
}

gpu::shader::Module build_test_fs(bool with_tex, bool with_kill, bool with_fragcoord) {
    using namespace gpu::shader;
    Module m;
    m.stage = Stage::kFragment;
    const uint32_t in_col = m.input(Sem::kColor, 0, Interp::kSmooth);
    const uint32_t in_uv  = m.input(Sem::kTexCoord, 0, Interp::kSmooth);
    uint32_t in_fc = 0;
    if (with_fragcoord) in_fc = m.input(Sem::kFragCoord, 0, Interp::kNoPerspective);
    const uint32_t out_col = m.output(Sem::kColor, 0);
    m.cbuf(0, 2); // tint + alpha cutoff
    const uint32_t t0 = m.temp();
    const uint32_t t1 = m.temp();

    if (with_tex) {
        m.sampler(0, TexTarget::k2D, TexRet::kFloat);
        Inst& tex = m.emit(Op::kTex, rdst(t0), isrc(in_uv));
        tex.unit = 0;
        tex.target = TexTarget::k2D;
        m.emit(Op::kMul, rdst(t0), rsrc(t0), isrc(in_col));
    } else {
        m.emit(Op::kMul, rdst(t0), isrc(in_col), csrc(0, 0));
    }
    if (with_fragcoord) {
        m.emit(Op::kAdd, rdst(t0), rsrc(t0), isrc(in_fc));
    }
    if (with_kill) {
        m.emit(Op::kSlt, rdst(t1), rsrc(t0, swz_rep(3)), csrc(0, 1, swz_rep(0)));
        m.emit(Op::kKill, {}, rsrc(t1, swz_rep(0)));
    }
    Dst d = odst(out_col);
    d.sat = true;
    m.emit(Op::kMov, d, rsrc(t0));
    m.emit(Op::kRet);
    return m;
}

void test_shader_lowering() {
    const gpu::shader::Module vs_ir = build_test_vs();
    const gpu::shader::Module fs_ir = build_test_fs(true, true, true);

    for (I965Gen gen : {I965Gen::kGen4, I965Gen::kGen45, I965Gen::kGen5}) {
        // VS compilation
        CompiledVs cvs;
        const char* err = nullptr;
        CHECK(compile_vs(gen, vs_ir, cvs, &err));
        CHECK_EQ(cvs.num_inputs, 3u);
        CHECK_EQ(cvs.vue.num_slots, 5u); // PSIZ, NDC, POS, COL0, TEX0
        CHECK_EQ(cvs.curbe_vec4s, 4u);
        CHECK_EQ(cvs.curbe_grfs, 2u);
        CHECK(cvs.code.size() > 10u);
        // Final VS instruction must be SEND URB WRITE with EOT=1
        const EuInst& vs_last = cvs.code[cvs.code.size() - 1u];
        CHECK_EQ(vs_last.get_bits(6, 0), static_cast<uint32_t>(EuOp::kSend));
        CHECK_EQ(vs_last.get_bits(127, 127), 1u); // EOT
        CHECK_EQ(vs_last.get_bits(107, 106), kUrbSwzInterleave);

        // FS compilation matched against VS VUE
        CompiledFs cfs;
        CHECK(compile_fs(gen, fs_ir, &cvs.vue, cfs, &err));
        CHECK(cfs.uses_kill);
        CHECK(cfs.uses_frag_coord);
        CHECK_EQ(cfs.sampler_mask, 1u);
        CHECK_EQ(cfs.color_outputs, 1u);
        CHECK(cfs.code.size() > 15u);

        // Count PLN vs LINE+MAC and verify SAMPLER + FB WRITE SENDs exist
        uint32_t pln_cnt = 0, line_cnt = 0, samp_cnt = 0, fb_cnt = 0;
        for (uint32_t i = 0; i < cfs.code.size(); ++i) {
            const EuInst& ins = cfs.code[i];
            const auto op = static_cast<EuOp>(ins.get_bits(6, 0));
            if (op == EuOp::kPln) ++pln_cnt;
            if (op == EuOp::kLine) ++line_cnt;
            if (op == EuOp::kSend) {
                const uint32_t sfid = (gen == I965Gen::kGen5) ? ins.get_bits(95, 92) : ins.get_bits(123, 120);
                if (sfid == kSfidSampler) ++samp_cnt;
                if (sfid == kSfidDpWrite) ++fb_cnt;
            }
        }
        if (gen == I965Gen::kGen4) {
            CHECK_EQ(pln_cnt, 0u);
            CHECK(line_cnt > 0u);
        } else {
            CHECK(pln_cnt > 0u);
            CHECK_EQ(line_cnt, 0u);
        }
        CHECK_EQ(samp_cnt, 1u);
        CHECK_EQ(fb_cnt, 1u);
        CHECK_EQ(cfs.code[cfs.code.size() - 1u].get_bits(127, 127), 1u); // EOT

        // SF compilation (triangle, line, point)
        for (SfPrimKind pk : {SfPrimKind::kTri, SfPrimKind::kLine, SfPrimKind::kPoint}) {
            SfKey key{};
            key.gen = gen;
            key.prim = pk;
            key.num_vue_slots = cvs.vue.num_slots;
            key.front_ccw = true;
            key.interp_modes[3] = static_cast<uint8_t>(gpu::shader::Interp::kSmooth);
            key.interp_modes[4] = static_cast<uint8_t>(gpu::shader::Interp::kFlat);
            CompiledSf csf;
            CHECK(compile_sf(key, csf));
            CHECK(csf.code.size() >= 4u);
            const EuInst& sf_last = csf.code[csf.code.size() - 1u];
            CHECK_EQ(sf_last.get_bits(6, 0), static_cast<uint32_t>(EuOp::kSend));
            CHECK_EQ(sf_last.get_bits(127, 127), 1u); // EOT
            CHECK_EQ(sf_last.get_bits(107, 106), kUrbSwzTranspose);
        }

        // CLIP compilation (Gen5 must include FF_SYNC before EOT URB write)
        CompiledClip ccl;
        CHECK(compile_clip(gen, cvs.vue.num_slots, ccl));
        if (gen == I965Gen::kGen5) {
            CHECK_EQ(ccl.code.size(), 2u);
            CHECK_EQ(ccl.code[0].get_bits(95, 92), kSfidUrb);
            CHECK_EQ(ccl.code[0].get_bits(99, 96), kUrbOpFfSync);
            CHECK_EQ(ccl.code[0].get_bits(127, 127), 0u);
            CHECK_EQ(ccl.code[1].get_bits(127, 127), 1u);
        } else {
            CHECK_EQ(ccl.code.size(), 1u);
            CHECK_EQ(ccl.code[0].get_bits(123, 120), kSfidUrb);
            CHECK_EQ(ccl.code[0].get_bits(127, 127), 1u);
        }
    }

    // Unsupported shader rejection (clean SW fallback)
    {
        gpu::shader::Module cs;
        cs.stage = gpu::shader::Stage::kCompute;
        CompiledVs cvs;
        const char* err = nullptr;
        CHECK(!compile_vs(I965Gen::kGen5, cs, cvs, &err));
        CHECK(err != nullptr);

        gpu::shader::Module fp64_fs = build_test_fs(false, false, false);
        fp64_fs.emit(gpu::shader::Op::kDAdd, gpu::shader::rdst(0), gpu::shader::rsrc(0), gpu::shader::rsrc(0));
        CompiledFs cfs;
        CHECK(!compile_fs(I965Gen::kGen5, fp64_fs, nullptr, cfs, &err));
    }
}

// ============================================================================
// 4. 3D Batch State & Primitive Packet Emission Tests (Gen4 / Gen4.5 / Gen5)
// ============================================================================

void test_3d_pipeline_submission_for_gen(I965Gen gen) {
    MockI965 hw(gen);
    hw.init_ring_and_3d();

    // Check pipe_caps
    abi::PipeCaps caps{};
    hw.dev.base.pipe_caps(&hw.dev.base, caps);
    CHECK_EQ(caps.hw_level, static_cast<uint32_t>(abi::PipeLevel::kSm3));
    CHECK((caps.features & abi::kPipeFeatHw) != 0u);
    CHECK((caps.features & abi::kPipeFeatVertexHw) != 0u);
    CHECK((caps.features & abi::kPipeFeatFallback) != 0u);
    if (gen == I965Gen::kGen5) {
        CHECK((caps.features & abi::kPipeFeatInstancing) != 0u);
    } else {
        CHECK((caps.features & abi::kPipeFeatInstancing) == 0u);
    }

    // Compile VS and FS via pipe_shader_create
    const gpu::shader::Module vs_ir = build_test_vs();
    const gpu::shader::Module fs_ir = build_test_fs(true, false, true);
    gpu::pipe::Shader* vs = hw.dev.base.pipe_shader_create(&hw.dev.base, vs_ir);
    gpu::pipe::Shader* fs = hw.dev.base.pipe_shader_create(&hw.dev.base, fs_ir);
    CHECK(vs != nullptr);
    CHECK(fs != nullptr);

    // Unsupported stage must return nullptr
    gpu::shader::Module gs_ir;
    gs_ir.stage = gpu::shader::Stage::kGeometry;
    CHECK(hw.dev.base.pipe_shader_create(&hw.dev.base, gs_ir) == nullptr);

    // Set up complete pipeline state: RT + Z24S8 depth + 1 texture + 1 VB + 3 attribs + blend + scissor + CBs
    gpu::pipe::State st{};
    st.vs = vs;
    st.fs = fs;
    st.vs_ir = &vs_ir;
    st.fs_ir = &fs_ir;
    st.ncolor = 1u;
    st.color[0].mem = {0x000000u, 640u * 480u * 4u};
    st.color[0].width = 640u;
    st.color[0].height = 480u;
    st.color[0].pitch = 640u * 4u;
    st.color[0].fmt = abi::PipeFmt::kB8G8R8A8Unorm;

    st.zs.mem = {0x140000u, 640u * 480u * 4u};
    st.zs.width = 640u;
    st.zs.height = 480u;
    st.zs.pitch = 640u * 4u;
    st.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint;

    st.vp = {0.0f, 0.0f, 640.0f, 480.0f, 0.0f, 1.0f};
    st.scissor_en = true;
    st.scissor = {10u, 20u, 300u, 200u};

    st.blend[0].enable = true;
    st.blend[0].src_rgb = abi::PipeBlendFactor::kSrcAlpha;
    st.blend[0].dst_rgb = abi::PipeBlendFactor::kOneMinusSrcAlpha;
    st.blend[0].color_mask = 0x7u; // RGB enabled, A disabled -> WRITEDISABLE_ALPHA (8)
    st.blend_color[0] = 0.25f;
    st.blend_color[1] = 0.5f;
    st.blend_color[2] = 0.75f;
    st.blend_color[3] = 1.0f;

    st.ds.depth_test = true;
    st.ds.depth_write = true;
    st.ds.depth_func = abi::PipeCompare::kLessEqual;

    st.rs.flags = abi::kPipeRsFrontCcw;
    st.rs.cull = abi::PipeCull::kBack;

    // Vertex buffer at 0x280000 (stride 36 bytes: pos3 + col4 + uv2)
    st.vb[0].mem = {0x280000u, 36u * 6u};
    st.vb[0].stride = 36u;
    st.nattrib = 3u;
    st.attrib[0] = {0u, 0u, abi::PipeFmt::kR32G32B32Float, 0u};
    st.attrib[1] = {1u, 0u, abi::PipeFmt::kR32G32B32A32Float, 12u};
    st.attrib[2] = {2u, 0u, abi::PipeFmt::kR32G32Float, 28u};

    // Index buffer at 0x281000 (16-bit indices)
    st.ib.mem = {0x281000u, 12u};
    st.ib.index_bytes = 2u;

    // Constant buffers
    float vs_cb[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    float fs_cb[8]  = {1,1,1,1, 0.5f,0,0,0};
    st.cb[0][0].cpu = reinterpret_cast<const uint8_t*>(vs_cb);
    st.cb[0][0].bytes = sizeof(vs_cb);
    st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(fs_cb);
    st.cb[1][0].bytes = sizeof(fs_cb);

    // Texture unit 0 at 0x290000 (64x64 RGBA8)
    st.tex[gpu::pipe::kStageFs][0].tex.mem = {0x290000u, 64u * 64u * 4u};
    st.tex[gpu::pipe::kStageFs][0].tex.fmt = abi::PipeFmt::kR8G8B8A8Unorm;
    st.tex[gpu::pipe::kStageFs][0].tex.target = abi::PipeTexTarget::k2D;
    st.tex[gpu::pipe::kStageFs][0].tex.width = 64u;
    st.tex[gpu::pipe::kStageFs][0].tex.height = 64u;
    st.tex[gpu::pipe::kStageFs][0].tex.levels = 1u;
    st.tex[gpu::pipe::kStageFs][0].samp.min = abi::PipeFilter::kLinear;
    st.tex[gpu::pipe::kStageFs][0].samp.mag = abi::PipeFilter::kLinear;
    st.tex[gpu::pipe::kStageFs][0].samp.wrap[0] = abi::PipeWrap::kClampToEdge;
    st.tex[gpu::pipe::kStageFs][0].samp.wrap[1] = abi::PipeWrap::kRepeat;

    gpu::pipe::Draw draw{};
    draw.prim = abi::PipePrim::kTriangles;
    draw.indexed = true;
    draw.first = 0u;
    draw.count = 6u;
    draw.instances = (gen == I965Gen::kGen5) ? 2u : 1u;
    draw.base_vertex = 0;

    // Verify draw_supported accepts valid draw and declines unsupported MSAA/instancing on Gen4
    CHECK(hw.dev.base.pipe_draw_supported(&hw.dev.base, st, draw));
    if (gen != I965Gen::kGen5) {
        gpu::pipe::Draw inst_draw = draw;
        inst_draw.instances = 4u;
        CHECK(!hw.dev.base.pipe_draw_supported(&hw.dev.base, st, inst_draw));
    }

    const uint32_t start_dw = hw.dev.ring_tail >> 2;
    CHECK(hw.dev.base.pipe_draw(&hw.dev.base, st, draw));
    const uint32_t end_dw = hw.dev.ring_tail >> 2;
    CHECK(end_dw > start_dw);
    CHECK_EQ(r32(&hw.dev, kRegPrb0Tail), hw.dev.ring_tail);

    // Parse & verify EVERY emitted command packet in exact order!
    uint32_t p = start_dw;

    // 1. PIPELINE_SELECT
    CHECK_EQ(hw.ring_dw(p++), (gen == I965Gen::kGen4) ? kCmdPipelineSelectGen4 : kCmdPipelineSelectGen45);

    // 2. STATE_BASE_ADDRESS (6 dwords Gen4/4.5, 8 dwords Gen5)
    if (gen == I965Gen::kGen5) {
        CHECK_EQ(hw.ring_dw(p++), kCmdStateBaseAddrGen5);
        CHECK_EQ(hw.ring_dw(p++), 1u);
        CHECK_EQ(hw.ring_dw(p++), (hw.dev.state_pool_gtt_off & ~0xFFFu) | 1u);
        CHECK_EQ(hw.ring_dw(p++), 1u);
        CHECK_EQ(hw.ring_dw(p++), (hw.dev.inst_pool_gtt_off & ~0xFFFu) | 1u);
        CHECK_EQ(hw.ring_dw(p++), 0xFFFFF001u);
        CHECK_EQ(hw.ring_dw(p++), 1u);
        CHECK_EQ(hw.ring_dw(p++), 1u);
    } else {
        CHECK_EQ(hw.ring_dw(p++), kCmdStateBaseAddrGen4);
        CHECK_EQ(hw.ring_dw(p++), 1u);
        CHECK_EQ(hw.ring_dw(p++), (hw.dev.state_pool_gtt_off & ~0xFFFu) | 1u);
        CHECK_EQ(hw.ring_dw(p++), 1u);
        CHECK_EQ(hw.ring_dw(p++), 1u);
        CHECK_EQ(hw.ring_dw(p++), 1u);
    }

    // 3. 3DSTATE_VF_STATISTICS
    CHECK_EQ(hw.ring_dw(p++), (gen == I965Gen::kGen4) ? kCmdVfStatisticsGen4 : kCmdVfStatisticsGen45);

    // 4. 3DSTATE_CONSTANT_COLOR
    CHECK_EQ(hw.ring_dw(p++), kCmdConstantColor);
    p += 4u;

    // 5. 3DSTATE_DRAWING_RECTANGLE
    CHECK_EQ(hw.ring_dw(p++), kCmdDrawingRectangle);
    CHECK_EQ(hw.ring_dw(p++), 0u);
    CHECK_EQ(hw.ring_dw(p++), ((479u << 16) | 639u));
    CHECK_EQ(hw.ring_dw(p++), 0u);

    // 6. 3DSTATE_DEPTH_BUFFER (5 dwords Gen4, 6 dwords Gen4.5/5)
    CHECK_EQ(hw.ring_dw(p++), (gen == I965Gen::kGen4) ? kCmdDepthBufferGen4 : kCmdDepthBufferGen45);
    const uint32_t db1 = hw.ring_dw(p++);
    CHECK_EQ((db1 >> 29) & 7u, kSurfType2D);
    CHECK_EQ((db1 >> 18) & 7u, kDepthFmtD24S8);
    CHECK_EQ(hw.ring_dw(p++), 0x140000u);
    p += 2u;
    if (gen >= I965Gen::kGen45) p += 1u;

    // Gen5: 3DSTATE_CLEAR_PARAMS + MI_FLUSH before PIPELINED_POINTERS
    if (gen == I965Gen::kGen5) {
        CHECK_EQ(hw.ring_dw(p++), kCmdClearParamsGen5);
        p += 1u;
        CHECK_EQ(hw.ring_dw(p++), kMiFlush);
    }

    // 7. 3DSTATE_PIPELINED_POINTERS (7 dwords)
    CHECK_EQ(hw.ring_dw(p++), kCmdPipelinedPointers);
    const uint32_t vs_ptr   = hw.ring_dw(p++);
    const uint32_t gs_ptr   = hw.ring_dw(p++);
    const uint32_t clip_ptr = hw.ring_dw(p++);
    const uint32_t sf_ptr   = hw.ring_dw(p++);
    const uint32_t wm_ptr   = hw.ring_dw(p++);
    const uint32_t cc_ptr   = hw.ring_dw(p++);
    CHECK_EQ(gs_ptr, 0u);
    CHECK((clip_ptr & 1u) != 0u);

    // Inspect unit state structs in the state pool!
    const uint32_t* vs_st = hw.state_at_gtt(vs_ptr);
    CHECK_EQ(vs_st[6], 1u); // VS Enable
    const uint32_t* wm_st = hw.state_at_gtt(wm_ptr);
    CHECK((wm_st[5] & 1u) != 0u);          // 8-pixel dispatch enable
    CHECK((wm_st[5] & (1u << 19)) != 0u);  // Thread dispatch enable
    CHECK((wm_st[5] & (1u << 20)) != 0u);  // Uses source depth / FragCoord
    // Check Gen4/4.5 absolute vs Gen5 relative KSP
    const uint32_t vs_ksp = vs_st[0] & ~0x3Fu;
    if (gen == I965Gen::kGen5) {
        CHECK(vs_ksp < kInstPoolBytes);
    } else {
        CHECK(vs_ksp >= hw.dev.inst_pool_gtt_off);
    }
    const uint32_t* sf_st = hw.state_at_gtt(sf_ptr);
    CHECK((sf_st[5] & (1u << 1)) != 0u);  // Viewport Transform Enable
    CHECK((sf_st[6] & (1u << 17)) != 0u); // Scissor Enable
    CHECK_EQ((sf_st[6] >> 29) & 3u, 3u);  // CULL_BACK
    const uint32_t* cc_st = hw.state_at_gtt(cc_ptr);
    CHECK((cc_st[2] & (1u << 15)) != 0u); // Depth Test Enable
    CHECK((cc_st[2] & (1u << 11)) != 0u); // Depth Write Enable
    CHECK_EQ((cc_st[2] >> 12) & 7u, 4u);  // LEQUAL
    CHECK((cc_st[3] & (1u << 12)) != 0u); // Blend Enable

    // 8. URB_FENCE & CS_URB_STATE & CONSTANT_BUFFER
    CHECK_EQ(hw.ring_dw(p++) & 0xFFFF00FFu, kCmdUrbFence);
    p += 2u;
    CHECK_EQ(hw.ring_dw(p++), kCmdCsUrbState);
    p += 1u;
    CHECK_EQ(hw.ring_dw(p++), kCmdConstantBuffer | kConstBufValid);
    p += 1u;
    if (gen == I965Gen::kGen4) {
        // Broadwater FragCoord workaround packet
        CHECK_EQ(hw.ring_dw(p++), kCmdGlobalDepthClamp);
        p += 1u;
    }

    // 9. 3DSTATE_BINDING_TABLE_POINTERS
    CHECK_EQ(hw.ring_dw(p++), kCmdBindingTablePtrs);
    p += 4u;
    const uint32_t ps_bt_off = hw.ring_dw(p++);
    const uint32_t* bt = hw.state_at_gtt(hw.dev.state_pool_gtt_off + ps_bt_off);
    const uint32_t* rt_ss = hw.state_at_gtt(hw.dev.state_pool_gtt_off + bt[0]);
    CHECK_EQ((rt_ss[0] >> 29) & 7u, kSurfType2D);
    CHECK_EQ((rt_ss[0] >> 18) & 0x1FFu, kFmtB8G8R8A8Unorm);
    CHECK_EQ((rt_ss[0] >> 14) & 0xFu, 8u); // WRITEDISABLE_ALPHA (color_mask=0x7)
    CHECK_EQ(rt_ss[1], 0x000000u);
    const uint32_t* tx_ss = hw.state_at_gtt(hw.dev.state_pool_gtt_off + bt[8]);
    CHECK_EQ((tx_ss[0] >> 29) & 7u, kSurfType2D);
    CHECK_EQ((tx_ss[0] >> 18) & 0x1FFu, kFmtR8G8B8A8Unorm);
    CHECK_EQ(tx_ss[1], 0x290000u);

    // 10. 3DSTATE_VERTEX_BUFFERS (Gen4/4.5 MaxIndex vs Gen5 EndAddress)
    CHECK_EQ(hw.ring_dw(p++), kCmdVertexBuffers | 3u);
    CHECK_EQ(hw.ring_dw(p++), 36u);
    CHECK_EQ(hw.ring_dw(p++), 0x280000u);
    const uint32_t vb_dw2 = hw.ring_dw(p++);
    if (gen == I965Gen::kGen5) {
        CHECK_EQ(vb_dw2, 0x280000u + 36u * 6u - 1u);
    } else {
        CHECK_EQ(vb_dw2, 6u);
    }
    CHECK_EQ(hw.ring_dw(p++), 0u);

    // 11. 3DSTATE_VERTEX_ELEMENTS (3 elements = 6 dwords)
    CHECK_EQ(hw.ring_dw(p++), kCmdVertexElements | 5u);
    p += 6u;

    // 12. 3DSTATE_INDEX_BUFFER (3 dwords)
    CHECK_EQ(hw.ring_dw(p++), kCmdIndexBuffer | (1u << 8)); // WORD indices
    CHECK_EQ(hw.ring_dw(p++), 0x281000u);
    CHECK_EQ(hw.ring_dw(p++), 0x281000u + 11u);

    // 13. 3DPRIMITIVE (6 dwords)
    CHECK_EQ(hw.ring_dw(p++), kCmd3dPrimitive | (1u << 15) | (kPrimTriList << 10));
    CHECK_EQ(hw.ring_dw(p++), 6u);
    CHECK_EQ(hw.ring_dw(p++), 0u);
    CHECK_EQ(hw.ring_dw(p++), draw.instances);
    CHECK_EQ(hw.ring_dw(p++), 0u);
    CHECK_EQ(hw.ring_dw(p++), 0u);

    // 14. PIPE_CONTROL flush (DW0 flush bits!)
    const uint32_t pc0 = hw.ring_dw(p++);
    CHECK_EQ(pc0 & 0xFFFF00FFu, kCmdPipeControl);
    CHECK((pc0 & kPipeCtrlWriteCacheFlush) != 0u);
    CHECK((pc0 & kPipeCtrlDepthStall) != 0u);
    if (gen >= I965Gen::kGen45) CHECK((pc0 & kPipeCtrlTexCacheFlush) != 0u);
    CHECK_EQ(hw.ring_dw(p++), 0u);
    CHECK_EQ(hw.ring_dw(p++), 0u);
    CHECK_EQ(hw.ring_dw(p++), 0u);

    // Test pipe_clear (color + Z24S8)
    {
        st.blend[0].color_mask = 0xFu;
        gpu::pipe::Clear clr{};
        clr.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil;
        clr.color[0] = 1.0f; clr.color[1] = 0.0f; clr.color[2] = 0.5f; clr.color[3] = 1.0f;
        clr.depth = 1.0f;
        clr.stencil = 0x5Au;
        const uint32_t before = hw.dev.ring_tail;
        CHECK(hw.dev.base.pipe_clear(&hw.dev.base, st, clr));
        CHECK(hw.dev.ring_tail > before);
        // Partial color mask must decline for SW fallback
        st.blend[0].color_mask = 0x5u;
        CHECK(!hw.dev.base.pipe_clear(&hw.dev.base, st, clr));
    }

    // Test pipe_blit, pipe_write, pipe_copy
    {
        gpu::pipe::Surface s1 = st.color[0];
        gpu::pipe::Surface s2 = st.color[0];
        s2.mem.vram = 0x100000u;
        gpu::pipe::Rect r{0u, 0u, 32u, 32u};
        CHECK(hw.dev.base.pipe_blit(&hw.dev.base, s2, r, s1, r, abi::PipeFilter::kNearest, false, false));
        // Mirrored blit must decline cleanly
        CHECK(!hw.dev.base.pipe_blit(&hw.dev.base, s2, r, s1, r, abi::PipeFilter::kNearest, true, false));

        const uint32_t pattern[4] = {0xDEADBEEFu, 0xCAFEBABEu, 0x12345678u, 0x87654321u};
        CHECK(hw.dev.base.pipe_write(&hw.dev.base, 0x200000u, pattern, sizeof(pattern)));
        const auto* vram_w = reinterpret_cast<const uint32_t*>(hw.gmadr_buf + 0x200000u);
        for (uint32_t i = 0; i < 4u; ++i) CHECK_EQ(vram_w[i], pattern[i]);

        // Unaligned copy falls back to idle + memmove; verify exact bytes copied
        CHECK(hw.dev.base.pipe_copy(&hw.dev.base, 0x200101u, 0x200000u, sizeof(pattern)));
        CHECK(std::memcmp(hw.gmadr_buf + 0x200101u, pattern, sizeof(pattern)) == 0);
    }

    hw.dev.base.pipe_shader_destroy(&hw.dev.base, vs);
    hw.dev.base.pipe_shader_destroy(&hw.dev.base, fs);
}

void test_urb_partitioning() {
    for (I965Gen gen : {I965Gen::kGen4, I965Gen::kGen45, I965Gen::kGen5}) {
        I965UrbLayout urb{};
        CHECK(i965_calc_urb_layout(gen, 2u, 4u, 2u, urb));
        CHECK(urb.vs_fence <= urb.gs_fence);
        CHECK(urb.gs_fence <= urb.clip_fence);
        CHECK(urb.clip_fence <= urb.sf_fence);
        CHECK(urb.sf_fence <= urb.cs_fence);
        CHECK(urb.cs_fence <= urb.total_rows);
    }
}

} // namespace

int main() {
    test_chip_classification_and_quirks();
    test_dpll_and_display_quirks();
    test_eu_instruction_encoding();
    test_shader_lowering();
    test_urb_partitioning();
    test_3d_pipeline_submission_for_gen(I965Gen::kGen4);
    test_3d_pipeline_submission_for_gen(I965Gen::kGen45);
    test_3d_pipeline_submission_for_gen(I965Gen::kGen5);

    std::printf("intel-i965 host tests: %d checks, %d failures\n", g_tests, g_fails);
    return (g_fails == 0) ? 0 : 1;
}
