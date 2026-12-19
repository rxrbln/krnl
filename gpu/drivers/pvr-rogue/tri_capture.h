// Captured vendor BXE-4-32 TA/3D 16x16 triangle fixture payloads (DDK 1.19)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include <stdint.h>

namespace pvr::rogue::cap {

extern const uint8_t kCapCmdTa[64];
constexpr uint32_t kCapCmdTa_size = 64;
extern const uint8_t kCapCmd3d[320];
constexpr uint32_t kCapCmd3d_size = 320;
extern const uint8_t kCapIdx[12];
constexpr uint32_t kCapIdx_size = 12;
extern const uint8_t kCapPds[8192];
constexpr uint32_t kCapPds_size = 8192;
extern const uint8_t kCapVtx[352];
constexpr uint32_t kCapVtx_size = 352;
extern const uint8_t kCapVdm[64];
constexpr uint32_t kCapVdm_size = 64;
extern const uint8_t kCapPpp[88];
constexpr uint32_t kCapPpp_size = 88;
extern const uint8_t kCapUsc[8192];
constexpr uint32_t kCapUsc_size = 8192;

} // namespace pvr::rogue::cap
