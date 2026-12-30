// NVIDIA Turing / Ampere / Ada Queue Meta Data (QMD V02_02 / V03_00) and TIC v2 descriptor builders
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// QMD fields follow clc3c0qmd.h / clc5c0qmd.h (QMD V02_02, Turing 0xC5C0) and
// clc6c0qmd.h / clc7c0qmd.h / clc9c0qmd.h (QMD V03_00, Ampere 0xC6C0/0xC7C0 & Ada 0xC9C0).
// TIC v2 fields follow gm107_texture.xml.h / clc597tex.h.

#pragma once

#include <stdint.h>

namespace fb::tur {

inline constexpr uint32_t kQmdWords = 64; // 256 bytes
inline constexpr uint32_t kQmdMaxCbs = 8;
inline constexpr uint32_t kCrsBytes = 0x800; // V02_02 only; V03_00 removes CRS_SIZE

struct QmdCb {
    bool valid = false;
    uint64_t va = 0;
    uint32_t size = 0;
};

struct QmdDesc {
    bool v3_0 = false; // false: Turing QMD V02_02 (0xC5C0); true: Ampere/Ada QMD V03_00 (0xC6C0/0xC7C0/0xC9C0)
    uint64_t program_va = 0; // 49-bit full GPU virtual address (PROGRAM_ADDRESS_LOWER/UPPER)
    uint32_t grid[3] = {1, 1, 1};
    uint32_t block[3] = {1, 1, 1};
    uint32_t shared_bytes = 0;
    uint32_t shared_max_bytes = 64 * 1024; // 64 KiB Turing, 100 KiB GA102+/AD10x, 164 KiB GA100
    uint32_t local_low_bytes = 0;
    uint32_t local_high_bytes = 0;
    uint32_t crs_bytes = 0; // V02_02 only
    uint16_t gprs = 0;      // 9-bit REGISTER_COUNT_V (0..255)
    uint8_t barriers = 0;
    QmdCb cb[kQmdMaxCbs]{};
};

// MW(hi:lo) bit setter/getter matching NVIDIA's class QMD headers
inline void qmd_set(uint32_t* q, uint32_t hi, uint32_t lo, uint64_t v) {
    for (uint32_t b = lo; b <= hi; ++b, v >>= 1)
        if (v & 1) q[b / 32] |= 1u << (b % 32);
}

inline uint64_t qmd_get(const uint32_t* q, uint32_t hi, uint32_t lo) {
    uint64_t r = 0;
    for (uint32_t b = hi + 1; b-- > lo;) r = (r << 1) | ((q[b / 32] >> (b % 32)) & 1u);
    return r;
}

// GV100/TU100/GA100/AD100 SM shared-memory carveout encoding (NAK gv100_smem_size_to_hw: (kb / 4) + 1)
inline uint32_t smem_config_hw(uint32_t bytes) {
    const uint32_t kb = ((bytes + 4095u) >> 12) * 4u;
    return (kb / 4u) + 1u;
}

inline void build_qmd(const QmdDesc& d, uint32_t (&q)[kQmdWords]) {
    for (uint32_t& w : q) w = 0;
    const uint32_t shared = (d.shared_bytes + 0xffu) & ~0xffu;
    const uint32_t local_low = (d.local_low_bytes + 0xfu) & ~0xfu;
    const uint32_t local_high = (d.local_high_bytes + 0xfu) & ~0xfu;
    const uint32_t sm_min = smem_config_hw(shared ? shared : 8 * 1024);
    const uint32_t sm_max = smem_config_hw(d.shared_max_bytes ? d.shared_max_bytes : 64 * 1024);
    const uint32_t sm_tgt = sm_min < sm_max ? sm_min : sm_max;

    // Fields shared identically by QMD V02_02 and V03_00
    qmd_set(q, 134, 134, 1);                          // SM_GLOBAL_CACHING_ENABLE
    qmd_set(q, 191, 186, 0x3f);                       // INVALIDATE_TEXTURE_HEADER .. SHADER_CONSTANT caches
    qmd_set(q, 369, 368, 1);                          // CWD_MEMBAR_TYPE L1_SYSMEMBAR
    qmd_set(q, 378, 378, 1);                          // API_VISIBLE_CALL_LIMIT NO_CHECK
    qmd_set(q, 382, 382, 1);                          // SAMPLER_INDEX INDEPENDENTLY
    qmd_set(q, 415, 384, d.grid[0]);                  // CTA_RASTER_WIDTH
    qmd_set(q, 431, 416, d.grid[1]);                  // CTA_RASTER_HEIGHT
    qmd_set(q, 463, 448, d.grid[2]);                  // CTA_RASTER_DEPTH
    qmd_set(q, 561, 544, shared);                     // SHARED_MEMORY_SIZE
    qmd_set(q, 607, 592, d.block[0]);                 // CTA_THREAD_DIMENSION0
    qmd_set(q, 623, 608, d.block[1]);                 // CTA_THREAD_DIMENSION1
    qmd_set(q, 639, 624, d.block[2]);                 // CTA_THREAD_DIMENSION2
    qmd_set(q, 656, 648, d.gprs & 0x1ffu);            // REGISTER_COUNT_V (9-bit)
    qmd_set(q, 1567, 1536, static_cast<uint32_t>(d.program_va));
    qmd_set(q, 1584, 1568, (d.program_va >> 32) & 0x1ffffu); // PROGRAM_ADDRESS_UPPER (49-bit VA)

    for (uint32_t i = 0; i < kQmdMaxCbs; ++i) {
        if (!d.cb[i].valid) continue;
        qmd_set(q, 640 + i, 640 + i, 1);
        qmd_set(q, 1055 + i * 64, 1024 + i * 64, static_cast<uint32_t>(d.cb[i].va));
        qmd_set(q, 1072 + i * 64, 1056 + i * 64, (d.cb[i].va >> 32) & 0x1ffffu);
        qmd_set(q, 1087 + i * 64, 1075 + i * 64, (d.cb[i].size + 15u) >> 4); // SIZE_SHIFTED4
    }

    if (!d.v3_0) {
        // Turing QMD V02_02 (clc3c0qmd.h / clc5c0qmd.h)
        qmd_set(q, 366, 366, 1);                      // RELEASE_MEMBAR_TYPE FE_SYSMEMBAR
        qmd_set(q, 568, 562, sm_min & 0x7fu);         // MIN_SM_CONFIG_SHARED_MEM_SIZE (7-bit)
        qmd_set(q, 575, 569, sm_max & 0x7fu);         // MAX_SM_CONFIG_SHARED_MEM_SIZE (7-bit)
        qmd_set(q, 579, 576, 2);                      // QMD_VERSION = 2
        qmd_set(q, 583, 580, 2);                      // QMD_MAJOR_VERSION = 2
        qmd_set(q, 663, 657, sm_tgt & 0x7fu);         // TARGET_SM_CONFIG_SHARED_MEM_SIZE (7-bit)
        qmd_set(q, 951, 928, local_low);              // SHADER_LOCAL_MEMORY_LOW_SIZE
        qmd_set(q, 959, 955, d.barriers);             // BARRIER_COUNT
        qmd_set(q, 983, 960, local_high);             // SHADER_LOCAL_MEMORY_HIGH_SIZE
        qmd_set(q, 1015, 992, d.crs_bytes);           // SHADER_LOCAL_MEMORY_CRS_SIZE
    } else {
        // Ampere / Ada QMD V03_00 (clc6c0qmd.h / clc7c0qmd.h / clc9c0qmd.h)
        qmd_set(q, 567, 562, sm_min & 0x3fu);         // MIN_SM_CONFIG_SHARED_MEM_SIZE (6-bit)
        qmd_set(q, 574, 569, sm_max & 0x3fu);         // MAX_SM_CONFIG_SHARED_MEM_SIZE (6-bit)
        qmd_set(q, 579, 576, 0);                      // QMD_VERSION = 0
        qmd_set(q, 583, 580, 3);                      // QMD_MAJOR_VERSION = 3
        qmd_set(q, 662, 657, sm_tgt & 0x3fu);         // TARGET_SM_CONFIG_SHARED_MEM_SIZE (6-bit)
        qmd_set(q, 759, 736, local_low);              // SHADER_LOCAL_MEMORY_LOW_SIZE (moved on V03_00)
        qmd_set(q, 767, 763, d.barriers);             // BARRIER_COUNT (moved on V03_00)
        qmd_set(q, 1623, 1600, local_high);           // SHADER_LOCAL_MEMORY_HIGH_SIZE (moved on V03_00)
    }
}

// Turing / Ampere / Ada TIC v2 texture header descriptor (clc597tex.h / gm107_texture.xml.h)
struct Tic2Desc {
    uint32_t fmt_word0 = 0;
    uint64_t va = 0;
    bool is_buffer = false;
    bool normalized = true;
    bool srgb = false;
    bool is_3d = false;
    uint8_t tex_type = 1; // 0=1D, 1=2D, 2=3D, 3=CUBE, 4=1D_ARRAY, 5=2D_ARRAY, 6=1D_BUF, 8=CUBE_ARRAY
    uint8_t gob_h = 0;
    uint8_t gob_d = 0;
    uint32_t width = 1;
    uint32_t height = 1;
    uint32_t depth = 1;
    uint8_t levels = 1;
    uint8_t base_level = 0;
    uint8_t max_level = 0;
    uint8_t ms_mode = 0;
};

inline void build_tic2(const Tic2Desc& d, uint32_t (&w)[8]) {
    for (uint32_t& x : w) x = 0;
    w[0] = d.fmt_word0;
    w[1] = static_cast<uint32_t>(d.va);
    if (d.is_buffer) {
        const uint32_t wm1 = d.width ? d.width - 1 : 0;
        w[2] = static_cast<uint32_t>((d.va >> 32) & 0xffffu);
        w[3] = (wm1 >> 16) & 0xffffu;
        w[4] = (wm1 & 0xffffu) | (6u << 23) | (7u << 29) | (d.srgb ? 1u << 22 : 0u);
        return;
    }
    w[2] = static_cast<uint32_t>((d.va >> 32) & 0xffffu) | (3u << 21); // HEADER_VERSION_BLOCKLINEAR
    w[3] = (uint32_t{d.gob_h & 7u} << 3) | (uint32_t{d.gob_d & 7u} << 6) | (d.is_3d ? 1u << 13 : 0u) |
           (1u << 16) | (1u << 17) | (1u << 18) | (uint32_t{(d.levels ? d.levels - 1 : 0) & 0xfu} << 28);
    w[4] = ((d.width ? d.width - 1 : 0) & 0xffffu) | (d.srgb ? 1u << 22 : 0u) |
           (uint32_t{d.tex_type & 0xfu} << 23) | (7u << 29);
    w[5] = ((d.height ? d.height - 1 : 0) & 0xffffu) |
           (((d.depth ? d.depth - 1 : 0) & 0x3fffu) << 16) | (d.normalized ? 1u << 31 : 0u);
    w[6] = 0;
    w[7] = (d.base_level & 0xfu) | (uint32_t{d.max_level & 0xfu} << 4) | (uint32_t{d.ms_mode & 0xfu} << 8);
}

} // namespace fb::tur
