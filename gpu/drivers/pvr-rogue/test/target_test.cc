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
