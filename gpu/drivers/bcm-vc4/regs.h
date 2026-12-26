// VideoCore IV V3D register map and identification
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

// Offsets and fields of section 10 of the VideoCore IV 3D Architecture Reference Guide (VideoCoreIV-AG100-R, pages
// 82 - 111), checked against Linux drivers/gpu/drm/vc4/vc4_regs.h
namespace fb::vc4 {

namespace reg {
constexpr uint32_t kIdent0 = 0x000, kIdent1 = 0x004, kIdent2 = 0x008, kScratch = 0x010;
constexpr uint32_t kL2CaCtl = 0x020, kSlCaCtl = 0x024;
constexpr uint32_t kIntCtl = 0x030, kIntEna = 0x034, kIntDis = 0x038;
constexpr uint32_t ct_cs(uint32_t t) { return 0x100 + 4 * t; } // thread 0 bins, thread 1 renders
constexpr uint32_t ct_ea(uint32_t t) { return 0x108 + 4 * t; } // the write starts the thread
constexpr uint32_t ct_ca(uint32_t t) { return 0x110 + 4 * t; }
constexpr uint32_t ct_ra0(uint32_t t) { return 0x118 + 4 * t; }
constexpr uint32_t kPcs = 0x130, kBfc = 0x134, kRfc = 0x138;
constexpr uint32_t kBpca = 0x300, kBpcs = 0x304, kBpoa = 0x308, kBpos = 0x30c;
constexpr uint32_t kVpmBase = 0x504, kErrStat = 0xf20;

constexpr uint32_t kL2Clear = 1u << 2;
constexpr uint32_t kSlClearAll = 0x0f0f0f0fu; // TMU 1, TMU 0, uniforms and instructions of every slice
constexpr uint32_t kSlClearTmu = 0x0f0f0000u;
constexpr uint32_t kCtReset = 1u << 15, kCtRun = 1u << 5, kCtError = 1u << 3;
constexpr uint32_t kIntFrameDone = 1u << 0, kIntFlushDone = 1u << 1, kIntOutOfMem = 1u << 2, kIntSpillUse = 1u << 3;
constexpr uint32_t kIrqs = kIntFrameDone | kIntFlushDone | kIntOutOfMem;

constexpr uint32_t kWindow = 0x1000;
constexpr uint32_t kIdent0V3d = 0x02443356u; // "V3D", version 2
} // namespace reg

struct Ident {
    uint32_t rev = 0, slices = 0, qpus = 0, tmus = 0, semaphores = 0, vpm_bytes = 0;
};

// False unless both words look like a V3D of version 2: memory behind missing registers gives other values
inline bool decode_ident(uint32_t id0, uint32_t id1, Ident& i) {
    auto f = [&](unsigned at) { return id1 >> at & 15u; };
    i.rev = f(0), i.slices = f(4), i.qpus = f(4) * f(8), i.tmus = f(4) * f(12), i.semaphores = id1 >> 16 & 0xffu;
    i.vpm_bytes = (f(28) ? f(28) : 16u) * 1024u;
    return id0 == reg::kIdent0V3d && i.slices && i.qpus && i.tmus;
}

} // namespace fb::vc4
