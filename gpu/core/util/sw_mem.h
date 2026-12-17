// Memory of one interpreted shader stage: storage buffers, shared memory and storage images
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"
#include "core/shader/interp.h"

namespace gpu::sw {

struct FmtOps {
    uint32_t bytes = 0;
    void (*unpack)(const uint8_t*, float[4]) = nullptr;
    void (*pack)(const float[4], uint8_t*) = nullptr;
    void (*unpack_i)(const uint8_t*, uint32_t[4]) = nullptr; // integer formats
    void (*pack_i)(const uint32_t[4], uint8_t*) = nullptr;
};

struct ImgUnit {
    bool ok = false;
    uint8_t* base = nullptr; // level start
    uint32_t w = 0, h = 0, d = 0; // d: layers or 3D depth of the level
    uint32_t pitch = 0;
    uint64_t slice = 0;
    FmtOps ops;
    abi::PipeFmt fmt = abi::PipeFmt::kNone;
};

struct Buf {
    uint8_t* p = nullptr;
    uint64_t size = 0;
};

struct StageMem {
    Buf sb[pipe::kMaxStorageBufs];
    ImgUnit img[pipe::kMaxImages];
    Buf shared;
    const shader::interp::Machine* m = nullptr; // what runs the stage
    uint32_t writers = ~0u; // lanes of its groups whose stores and atomics take effect: helper invocations have none
};

// Binds n storage buffers and images, clipped to VRAM, to the stage that runner runs
void stage_mem_init(StageMem& m, shader::interp::Machine& runner, uint8_t* vram, uint64_t vram_size, const pipe::Mem* sb, uint32_t nsb, const pipe::Image* img,
                    uint32_t nimg);

} // namespace gpu::sw
