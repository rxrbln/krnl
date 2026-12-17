// gpu-srv 2D commands: fills, copies, composition and batched text on the pipe, driver hooks or the CPU
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "gpu-srv/pipe_srv.h"

namespace gpusrv {

constexpr bool is_2d_op(abi::GpuCmdOp op) {
    return op == abi::GpuCmdOp::kFillRect || op == abi::GpuCmdOp::kBlit2d || op == abi::GpuCmdOp::kBlitMono1bpp ||
           op == abi::GpuCmdOp::kComposite || op == abi::GpuCmdOp::kText;
}

// Executes one command of words 32-bit words. Returns 0 or a negative kErr*; fills, copies and mono blits with
// invalid arguments are skipped as they always were.
int32_t exec_2d(fb::FbDev* dev, FileId file, const uint8_t* cmd, uint32_t words);

// kFillRect and kBlit2d for the server's own use.
int32_t clear_2d(fb::FbDev* dev, const BoView& d, uint32_t argb); // all of the surface, with the alpha of the colour
int32_t blit_2d(fb::FbDev* dev, const BoView& d, const BoView& s, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy,
             uint32_t w, uint32_t h);

// Uploads rows in the format of d when the CPU cannot address that surface; false: the caller writes memory itself.
bool host_write_2d(fb::FbDev* dev, const BoView& d, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const uint8_t* rows,
                   uint32_t pitch, int32_t& rc);

// Offscreen VRAM of the server core; freed ranges must be idle.
bool vram_alloc(fb::FbDev* dev, uint64_t bytes, uint64_t& off, uint64_t align = 4096);
void vram_free(uint64_t off, uint64_t bytes);

// 2D commands executed by the GPU and by the CPU
extern uint64_t g_2d_hw, g_2d_sw;

} // namespace gpusrv
