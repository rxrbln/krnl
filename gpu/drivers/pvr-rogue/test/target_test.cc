// Host checks for PowerVR Rogue target geometry and PBE state encodings
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/target.h"
#include <cassert>
#include <cstdio>

int main() {
    using namespace pvr::rogue;

    // Captured 16x16 fixture values match the vendor blobs.
    {
        const auto m = mtile_info(16, 16);
        assert(m.num_tiles_x == 1 && m.num_tiles_y == 1);
        assert(m.mtile_x1 == 2 && m.mtile_y1 == 2);
        assert(m.mtile_stride == 4);
        assert(m.te_screen == 0x00001001u);
        assert(m.te_mtile1 == 0x00080000u && m.te_mtile2 == 0x00080000u);
        assert(m.tpc_size == 0x80u);
        assert(m.rgn_header_size == 16u);
        assert(m.isp_mtile_size == 0x00020002u);
        assert(screen_pixel_max(16, 16) == 0x000f000fu);
        assert(pbe_word0(16, kPbeChan2, kPbeChan1, kPbeChan0, kPbeZero) ==
               0x0200001ca0a00000ULL);
        assert(pbe_word1(16, 16) == 0x0000000f0000000fULL);
        assert(pbe_state_word0(0x200000000ULL) == 0x80000000u);
        assert(pbe_state_word1(0x200000000ULL) == 0x00082000u);
        const auto t = ppp_terminate(16, 16);
        assert(t.word0 == 0 && t.word1 == 0);
        // Captured target memory order is B,G,R,alpha-zero.
        assert(pbe_word0_bgra8(16) == 0x0200001c60a00000ULL);
        assert(pbe_word0_rgba8(16) == 0x0200001c68800000ULL);
    }

    // Additional sizes derived from Mesa pvr_job_render.c formulas.
    {
        const auto m = mtile_info(64, 64);
        assert(m.mtile_x1 == 2 && m.mtile_y1 == 2);
        assert(m.te_screen == 0x00003003u);
        assert(m.tpc_size == 0x80u && m.rgn_header_size == 16u);
        assert(pbe_word0_bgra8(64) == 0x0200007c60a00000ULL);
        assert(pbe_word1(64, 64) == 0x0000003f0000003fULL);
        assert(ppp_terminate(64, 64).word0 == ((1u << 18u) | 1u));
    }
    {
        const auto m = mtile_info(129, 128);
        assert(m.mtile_x1 == 4 && m.mtile_y1 == 2);
        assert(m.mtile_stride == 8);
        assert(m.te_screen == 0x00007009u);
        assert(m.te_mtile1 == 0x00100000u && m.te_mtile2 == 0x00080000u);
        assert(m.tpc_size == 0x200u && m.rgn_header_size == 32u);
        assert(m.isp_mtile_size == 0x00040002u);
    }
    {
        const auto m = mtile_info(256, 256);
        assert(m.mtile_x1 == 4 && m.mtile_y1 == 4);
        assert(m.mtile_stride == 16 && m.te_screen == 0x0000f00fu);
        assert(m.tpc_size == 0x200u && m.rgn_header_size == 64u);
        assert(m.isp_mtile_size == 0x00040004u);
    }
    {
        const auto m = mtile_info(1024, 1024);
        assert(m.mtile_x1 == 16 && m.mtile_y1 == 16);
        assert(m.mtile_stride == 256 && m.te_screen == 0x0003f03fu);
        assert(m.tpc_size == 0x2000u && m.rgn_header_size == 1024u);
        assert(m.isp_mtile_size == 0x00100010u);
    }
    {
        const auto t = ppp_terminate(256, 256);
        assert(t.word0 == ((7u << 18u) | 7u));
        assert(t.word1 == 0u);
        const auto t2 = ppp_terminate(1280, 1024);
        assert(t2.word0 == ((39u << 18u) | 31u));
        assert(t2.word1 == 0u);
    }

    // Hardware scissor and region clip encodings.
    {
        assert(scissor_word0(660, 780) == ((660u << 16u) | 780u));
        assert(scissor_word1(220, 340) == ((220u << 16u) | 340u));
        assert(region_clip0(0, 1280) == 0x8000004fu);
        assert(region_clip1(0, 1024) == 0x0000003fu);
        assert(region_clip0(660, 120) == (0x80000000u | (41u << 16u) | 48u));
        assert(region_clip1(220, 120) == ((13u << 16u) | 21u));
    }

    // Depth/stencil register encodings and packed Z24S8 clear.
    {
        assert(kIspbStencilOff == 0x0e000000u);
        assert(ispb_word(7, 0, 0, 0, 0, 0) == kIspbStencilOff);
        // EQUAL compare, KEEP fail/zfail, REPLACE on zpass, full masks.
        assert(ispb_word(2, 0, 0, 2, 0xff, 0xff) == 0x0402ffffu);
        assert(ispb_word(0, 5, 6, 3, 0x0f, 0xf0) ==
               ((0u << 25u) | (5u << 22u) | (6u << 19u) | (3u << 16u) |
                (0x0fu << 8u) | 0xf0u));

        // ISPA: depth test off is ALWAYS/nowrite, ref goes into bits 0..7.
        assert(ispa_word(5, false, true, 0x3c) == 0x002e003cu);
        assert(ispa_word(1, true, true, 0x5a) == 0x0002005au);
        assert(ispa_word(1, true, false, 0) == ((1u << 17u) | (1u << 21u)));
        assert(ispa_word(7, true, true, 0xa5) == ((7u << 17u) | 0xa5u));

        // ZLSCTL for 64x64 Z24S8: packed stencil load/store bits 14/18.
        assert(zls_word(4, 4, 1, true) == 0x1a8cc01eu);
        assert(zls_word(4, 4, 1, false) == 0x1a88801eu);
        assert(zls_word(1, 1, 2, false) == 0x05088006u);

        // Packed Z24S8 clear preserves the opposite aspect.
        assert(z24s8_clear_word(0x5a123456u, true, 0xabcdefu, 0x33u, 0) == 0x5aabcdefu);
        assert(z24s8_clear_word(0x5a123456u, false, 0xabcdefu, 0x33u, 0xff) == 0x33123456u);
        assert(z24s8_clear_word(0x5a123456u, true, 0xabcdefu, 0x33u, 0xff) == 0x33abcdefu);
        assert(z24s8_clear_word(0x5a123456u, false, 0xabcdefu, 0x33u, 0x0f) == 0x53123456u);
        assert(z24s8_clear_word(0x5a123456u, true, 0xffabcdefu, 0x33u, 0) == 0x5aabcdefu);
    }

    // Texture descriptors (TEXSTATE image/sampler words) and PPP offsets.
    {
        // 16x16 RGBA8 / BGRA8 linear image words.
        assert(tex_image_word0(16, 16, kTexFmtU8U8U8U8, kTexSwizSrc0, kTexSwizSrc1,
                               kTexSwizSrc2, kTexSwizSrc3) == 0x000f003c60000a64ULL);
        assert(tex_image_word0(16, 16, kTexFmtU8U8U8U8, kTexSwizSrc2, kTexSwizSrc1,
                               kTexSwizSrc0, kTexSwizSrc3) == 0x000f003c60008864ULL);
        // 8x8 dimensions carry width-1/height-1 and an 8-pixel stride.
        assert(tex_image_word0(8, 8, kTexFmtU8U8U8U8, kTexSwizSrc0, kTexSwizSrc1,
                               kTexSwizSrc2, kTexSwizSrc3) == 0x0007001c60000a64ULL);
        assert(tex_image_word1(16, 0x100080000ULL, true) == 0x180040020000000fULL);
        assert(tex_image_word1(8, 0x200000000ULL, true) == 0x1800800000000007ULL);
        // 16-bit packed formats: R5G6B5 (no alpha), A4R4G4B4 and A1R5G5B5
        // (alpha MSB in word1), with stride in pixels.
        assert(tex_image_word0(16, 16, kTexFmtR5G6B5, kTexSwizSrc2, kTexSwizSrc1,
                               kTexSwizSrc0, kTexSwizOne) == 0x000f003c28008884ULL);
        assert(tex_image_word0(16, 16, kTexFmtA4R4G4B4, kTexSwizSrc2, kTexSwizSrc1,
                               kTexSwizSrc0, kTexSwizSrc3) == 0x000f003c10008864ULL);
        assert(tex_image_word0(16, 16, kTexFmtA1R5G5B5, kTexSwizSrc2, kTexSwizSrc1,
                               kTexSwizSrc0, kTexSwizSrc3) == 0x000f003c20008864ULL);
        assert(tex_image_word1(16, 0x100080000ULL, false) == 0x100040020000000fULL);
        // Mip chain: present bit 15 and accessible-level count in bits 60..63.
        assert(tex_image_word1(16, 0x100080000ULL, true, 3u, true) == 0x380040020000800fULL);

        // Sampler word 0: zero bias, default point/clamp fields.
        const uint64_t s0 = tex_sampler_word0(kTexSamplerZeroBias, 0, 0,
                                              kTexFilterPoint, kTexFilterPoint, 0,
                                              kTexWrapClampToEdge, kTexWrapClampToEdge);
        assert(s0 == 0x0000240000000fffULL);
        assert((s0 & 0x1fffu) == kTexSamplerZeroBias);
        assert(((s0 >> 13u) & 0x3ffu) == 0u && ((s0 >> 23u) & 0x3ffu) == 0u);
        assert(((s0 >> 36u) & 3u) == kTexFilterPoint &&
               ((s0 >> 38u) & 3u) == kTexFilterPoint);
        assert(((s0 >> 41u) & 7u) == kTexWrapClampToEdge &&
               ((s0 >> 44u) & 7u) == kTexWrapClampToEdge);
        assert((s0 >> 49u) == 0u); // no nncoords/border/compare
        const uint64_t s1 = tex_sampler_word0(kTexSamplerZeroBias, 0, 0,
                                              kTexFilterLinear, kTexFilterLinear, 0,
                                              kTexWrapRepeat, kTexWrapFlip);
        assert(s1 == 0x0000105000000fffULL);
        assert(((s1 >> 36u) & 3u) == kTexFilterLinear &&
               ((s1 >> 38u) & 3u) == kTexFilterLinear);
        assert(((s1 >> 41u) & 7u) == kTexWrapRepeat &&
               ((s1 >> 44u) & 7u) == kTexWrapFlip);
        // Mip clamp and filter fields: minlod bits 13..22, maxlod 23..32,
        // mipfilter bit 40; dadjust is signed 5.8 around 4095.
        const uint64_t s2 = tex_sampler_word0(4095u + 128u, 64u, 192u,
                                              kTexFilterPoint, kTexFilterLinear, 1u,
                                              kTexWrapClampToEdge, kTexWrapClampToEdge);
        assert((s2 & 0x1fffu) == 4223u);
        assert(((s2 >> 13u) & 0x3ffu) == 64u && ((s2 >> 23u) & 0x3ffu) == 192u);
        assert(((s2 >> 40u) & 1u) == 1u);
        assert(((s2 >> 38u) & 3u) == kTexFilterLinear);

        // PPP layout after ISPDBSC and PDS_TEXTUREDATABASE insertion.
        assert(kPppHeaderOff == 0x04u && kPppPdsTexUnicodeBaseOff == 0x24u);
        assert(kPppPdsSizeInfo1Off == 0x28u && kPppPdsSizeInfo2Off == 0x2cu);
        assert(kPppPdsVaryingBaseOff == 0x30u &&
               kPppPdsTextureDataBaseOff == 0x34u);
        assert(kPppRegionClip0Off == 0x38u && kPppRegionClip1Off == 0x3cu);
        assert(kPppOutputSelOff == 0x40u && kPppVarying0Off == 0x44u);
        assert(kPppTerminateHeaderOff == 0x58u && kPppTerminate0Off == 0x5cu &&
               kPppTerminate1Off == 0x60u && kPppBytes == 0x64u);
        assert(kPppMainUpdateWords == 21u);
        assert(kPppHeaderPresIspDbsc == (1u << 5u));
        assert(kPppHeaderPresPdsStatePtr2 == (1u << 8u));
        // Baseline header 0x007e04df plus both pres bits.
        assert((0x007e04dfu | kPppHeaderPresIspDbsc | kPppHeaderPresPdsStatePtr2) ==
               0x007e05ffu);
        assert((1u << kPppSizeInfoTextureStateShift) == 0x00010000u);
        assert((1u << kPppSizeInfo2UscSharedShift) == 0x00800000u);
    }

    // System BO arena GPU address used by the runtime.
    {
        const uint64_t va = 0x0000004000000000ULL;
        assert(pbe_state_word0(va) == 0u);
        assert(pbe_state_word1(va) == 0x00082010u);
        const uint64_t va2 = 0x00000040fff00000ULL;
        const uint64_t rebuilt = (uint64_t{pbe_state_word0(va2)} << 2u) |
                                 (uint64_t{pbe_state_word1(va2) & 0x3fu} << 34u);
        assert(rebuilt == (va2 & ~uint64_t{3}));
    }

    std::puts("pvr-rogue target geometry: ok");
    return 0;
}
