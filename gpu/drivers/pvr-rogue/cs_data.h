// Generated context-switch PDS/USC programs for the BXE-4-32 render fixture
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include <stdint.h>

namespace pvr::rogue::cs {

constexpr uint32_t kSrStoreTask0Lo = 0x22001004u;
constexpr uint32_t kSrStoreTask0Hi = 0x00008005u;
constexpr uint32_t kSrStoreTask1 = 0x00008040u;
constexpr uint32_t kSrLoadTask0Lo = 0x20001004u;
constexpr uint32_t kSrLoadTask0Hi = 0x00009005u;
constexpr uint32_t kSrLoadTask1 = 0x00009040u;
constexpr uint32_t kPtStoreStream1 = 0x00000420u;
constexpr uint32_t kPtStoreStream2 = 0x0000a000u;
constexpr uint32_t kPtResumeStream1 = 0x00000420u;
constexpr uint32_t kPtResumeStream2 = 0x0000b000u;

extern const uint8_t kUscStoreSr[320];
extern const uint8_t kUscLoadSr[232];
extern const uint32_t kSrStorePage[64];
constexpr uint32_t kSrStorePage_len = 64;
extern const uint32_t kSrLoadPage[64];
constexpr uint32_t kSrLoadPage_len = 64;
extern const uint32_t kPtStorePage[64];
constexpr uint32_t kPtStorePage_len = 64;
extern const uint32_t kPtResumePage[64];
constexpr uint32_t kPtResumePage_len = 64;

} // namespace pvr::rogue::cs
