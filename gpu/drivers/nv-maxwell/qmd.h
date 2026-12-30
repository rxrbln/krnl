// NVIDIA Maxwell / Pascal Queue Meta Data (QMD V01_07 / V02_01) and GM107 TIC v2 descriptor builders
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// QMD fields follow clb0c0qmd.h (V01_07, Maxwell 0xB0C0/0xB1C0) and clc0c0qmd.h (V02_01, Pascal 0xC0C0/0xC1C0).
// TIC v2 fields follow gm107_texture.xml.h and Mesa nvc0_tex.c gm107_create_sampler_view.

#pragma once

#include <stdint.h>

namespace fb::max {

inline constexpr uint32_t kQmdWords = 64; // 256 bytes
inline constexpr uint32_t kQmdMaxCbs = 8;
inline constexpr uint32_t kCrsBytes = 0x800; // Mesa nve4_compute_setup_launch_desc

struct QmdCb {
    bool valid = false;
    uint64_t va = 0;
    uint32_t size = 0;
};

struct QmdDesc {
    bool pascal_v2 = false; // false: Maxwell QMD V01_07 (0xB0C0/0xB1C0); true: Pascal QMD V02_01 (0xC0C0/0xC1C0)
    uint32_t program_offset = 0;
    uint32_t grid[3] = {1, 1, 1};
    uint32_t block[3] = {1, 1, 1};
    uint32_t shared_bytes = 0;
    uint32_t local_low_bytes = 0;
    uint32_t local_high_bytes = 0;
    uint32_t crs_bytes = kCrsBytes;
    uint8_t gprs = 0;
    uint8_t barriers = 0;
    uint8_t sass_version = 0x50; // 0x50 Maxwell, 0x60/0x61 Pascal (or 0x30 compat)
    QmdCb cb[kQmdMaxCbs]{};
};

// MW(hi:lo) bit setter matching NVIDIA's class QMD headers
inline void qmd_set(uint32_t* q, uint32_t hi, uint32_t lo, uint64_t v) {
    for (uint32_t b = lo; b <= hi; ++b, v >>= 1)
        if (v & 1) q[b / 32] |= 1u << (b % 32);
}

inline uint64_t qmd_get(const uint32_t* q, uint32_t hi, uint32_t lo) {
    uint64_t r = 0;
    for (uint32_t b = hi + 1; b-- > lo;) r = (r << 1) | ((q[b / 32] >> (b % 32)) & 1u);
    return r;
}

inline void build_qmd(const QmdDesc& d, uint32_t (&q)[kQmdWords]) {
    for (uint32_t& w : q) w = 0;
    const uint32_t shared = (d.shared_bytes + 0xffu) & ~0xffu;
    const uint32_t local_low = (d.local_low_bytes + 0xfu) & ~0xfu;
    const uint32_t local_high = (d.local_high_bytes + 0xfu) & ~0xfu;

    if (!d.pascal_v2) {
        // Maxwell QMD V01_07 (clb0c0qmd.h / clb1c0qmd.h)
        qmd_set(q, 198, 198, 1);                          // SM_GLOBAL_CACHING_ENABLE
        qmd_set(q, 255, 250, 0x3f);                       // INVALIDATE_TEXTURE_HEADER .. SHADER_CONSTANT caches
        qmd_set(q, 287, 256, d.program_offset);           // PROGRAM_OFFSET
        qmd_set(q, 366, 366, 1);                          // RELEASE_MEMBAR_TYPE FE_SYSMEMBAR
        qmd_set(q, 369, 368, 1);                          // CWD_MEMBAR_TYPE L1_SYSMEMBAR
        qmd_set(q, 378, 378, 1);                          // API_VISIBLE_CALL_LIMIT NO_CHECK
        qmd_set(q, 415, 384, d.grid[0]);                  // CTA_RASTER_WIDTH
        qmd_set(q, 431, 416, d.grid[1]);                  // CTA_RASTER_HEIGHT
        qmd_set(q, 447, 432, d.grid[2]);                  // CTA_RASTER_DEPTH
        qmd_set(q, 561, 544, shared);                     // SHARED_MEMORY_SIZE
        qmd_set(q, 579, 576, 7);                          // QMD_VERSION = 7
        qmd_set(q, 583, 580, 1);                          // QMD_MAJOR_VERSION = 1
        qmd_set(q, 607, 592, d.block[0]);                 // CTA_THREAD_DIMENSION0
        qmd_set(q, 623, 608, d.block[1]);                 // CTA_THREAD_DIMENSION1
        qmd_set(q, 639, 624, d.block[2]);                 // CTA_THREAD_DIMENSION2
        qmd_set(q, 671, 669, shared > 32 * 1024 ? 3 : shared > 16 * 1024 ? 2 : 1); // L1_CONFIGURATION
        for (uint32_t i = 0; i < kQmdMaxCbs; ++i) {
            if (!d.cb[i].valid) continue;
            qmd_set(q, 640 + i, 640 + i, 1);
            qmd_set(q, 959 + i * 64, 928 + i * 64, static_cast<uint32_t>(d.cb[i].va));
            qmd_set(q, 967 + i * 64, 960 + i * 64, (d.cb[i].va >> 32) & 0xffu);
            qmd_set(q, 991 + i * 64, 975 + i * 64, d.cb[i].size);
        }
        qmd_set(q, 1463, 1440, local_low);                // SHADER_LOCAL_MEMORY_LOW_SIZE
        qmd_set(q, 1471, 1467, d.barriers);               // BARRIER_COUNT
        qmd_set(q, 1495, 1472, local_high);               // SHADER_LOCAL_MEMORY_HIGH_SIZE
        qmd_set(q, 1503, 1496, d.gprs);                   // REGISTER_COUNT
        qmd_set(q, 1527, 1504, d.crs_bytes);              // SHADER_LOCAL_MEMORY_CRS_SIZE
        qmd_set(q, 1535, 1528, d.sass_version);           // SASS_VERSION
    } else {
        // Pascal QMD V02_01 (clc0c0qmd.h / clc1c0qmd.h)
        qmd_set(q, 134, 134, 1);                          // SM_GLOBAL_CACHING_ENABLE
        qmd_set(q, 191, 186, 0x3f);                       // INVALIDATE_TEXTURE_HEADER .. SHADER_CONSTANT caches
        qmd_set(q, 287, 256, d.program_offset);           // PROGRAM_OFFSET
        qmd_set(q, 366, 366, 1);                          // RELEASE_MEMBAR_TYPE FE_SYSMEMBAR
        qmd_set(q, 369, 368, 1);                          // CWD_MEMBAR_TYPE L1_SYSMEMBAR
        qmd_set(q, 378, 378, 1);                          // API_VISIBLE_CALL_LIMIT NO_CHECK
        qmd_set(q, 382, 382, 1);                          // SAMPLER_INDEX INDEPENDENTLY
        qmd_set(q, 415, 384, d.grid[0]);                  // CTA_RASTER_WIDTH
        qmd_set(q, 431, 416, d.grid[1]);                  // CTA_RASTER_HEIGHT
        qmd_set(q, 463, 448, d.grid[2]);                  // CTA_RASTER_DEPTH (shifted on V02_01)
        qmd_set(q, 561, 544, shared);                     // SHARED_MEMORY_SIZE
        qmd_set(q, 579, 576, 1);                          // QMD_VERSION = 1
        qmd_set(q, 583, 580, 2);                          // QMD_MAJOR_VERSION = 2
        qmd_set(q, 607, 592, d.block[0]);                 // CTA_THREAD_DIMENSION0
        qmd_set(q, 623, 608, d.block[1]);                 // CTA_THREAD_DIMENSION1
        qmd_set(q, 639, 624, d.block[2]);                 // CTA_THREAD_DIMENSION2
        qmd_set(q, 951, 928, local_low);                  // SHADER_LOCAL_MEMORY_LOW_SIZE
        qmd_set(q, 959, 955, d.barriers);                 // BARRIER_COUNT
        qmd_set(q, 983, 960, local_high);                 // SHADER_LOCAL_MEMORY_HIGH_SIZE
        qmd_set(q, 991, 984, d.gprs);                     // REGISTER_COUNT
        qmd_set(q, 1015, 992, d.crs_bytes);               // SHADER_LOCAL_MEMORY_CRS_SIZE
        qmd_set(q, 1023, 1016, d.sass_version);           // SASS_VERSION
        for (uint32_t i = 0; i < kQmdMaxCbs; ++i) {
            if (!d.cb[i].valid) continue;
            qmd_set(q, 640 + i, 640 + i, 1);
            qmd_set(q, 1055 + i * 64, 1024 + i * 64, static_cast<uint32_t>(d.cb[i].va));
            qmd_set(q, 1072 + i * 64, 1056 + i * 64, (d.cb[i].va >> 32) & 0x1ffffu);
            qmd_set(q, 1087 + i * 64, 1075 + i * 64, (d.cb[i].size + 15u) >> 4); // SIZE_SHIFTED4
        }
    }
}

// GM107+ TIC v2 texture header descriptor (gm107_texture.xml.h / Mesa nvc0_tex.c gm107_create_sampler_view)
struct Tic2Desc {
    uint32_t fmt_word0 = 0;     // components sizes + data types + swizzles (identical to G80 TIC word 0)
    uint64_t va = 0;            // 48-bit GPU virtual address
    bool is_buffer = false;
    bool normalized = true;
    bool srgb = false;
    bool is_3d = false;
    uint8_t tex_type = 1;       // 0=1D, 1=2D, 2=3D, 3=CUBE, 4=1D_ARRAY, 5=2D_ARRAY, 6=1D_BUF, 8=CUBE_ARRAY
    uint8_t gob_h = 0;          // log2 GOBs per block height (0..5)
    uint8_t gob_d = 0;          // log2 GOBs per block depth  (0..5)
    uint32_t width = 1;
    uint32_t height = 1;
    uint32_t depth = 1;
    uint8_t levels = 1;
    uint8_t base_level = 0;
    uint8_t max_level = 0;
    uint8_t ms_mode = 0;        // GM107_TIC2_7_MULTI_SAMPLE_COUNT
};

inline void build_tic2(const Tic2Desc& d, uint32_t (&w)[8]) {
    for (uint32_t& x : w) x = 0;
    w[0] = d.fmt_word0;
    w[1] = static_cast<uint32_t>(d.va);
    if (d.is_buffer) {
        const uint32_t wm1 = d.width ? d.width - 1 : 0;
        w[2] = static_cast<uint32_t>((d.va >> 32) & 0xffffu); // HEADER_VERSION_ONE_D_BUFFER = 0
        w[3] = (wm1 >> 16) & 0xffffu;
        w[4] = (wm1 & 0xffffu) | (6u << 23) | (7u << 29) | (d.srgb ? 1u << 22 : 0u);
        return;
    }
    w[2] = static_cast<uint32_t>((d.va >> 32) & 0xffffu) | (3u << 21); // HEADER_VERSION_BLOCKLINEAR
    w[3] = (uint32_t{d.gob_h & 7u} << 3) | (uint32_t{d.gob_d & 7u} << 6) | (d.is_3d ? 1u << 13 : 0u) |
           (1u << 16) | (1u << 17) | (1u << 18) | (uint32_t{(d.levels ? d.levels - 1 : 0) & 0xfu} << 28);
    w[4] = ((d.width ? d.width - 1 : 0) & 0xffffu) | (d.srgb ? 1u << 22 : 0u) |
           (uint32_t{d.tex_type & 0xfu} << 23) | (7u << 29); // BORDER_SIZE_SAMPLER_COLOR
    w[5] = ((d.height ? d.height - 1 : 0) & 0xffffu) |
           (((d.depth ? d.depth - 1 : 0) & 0x3fffu) << 16) | (d.normalized ? 1u << 31 : 0u);
    w[6] = 0;
    w[7] = (d.base_level & 0xfu) | (uint32_t{d.max_level & 0xfu} << 4) | (uint32_t{d.ms_mode & 0xfu} << 8);
}

} // namespace fb::max
