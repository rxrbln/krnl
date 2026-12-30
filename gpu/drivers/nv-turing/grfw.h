// NVIDIA Turing / Ampere / Ada PGRAPH firmware: FECS/GPCCS ctxsw microcode and GR init tables
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/vec.h"
#include <stddef.h>
#include <stdint.h>

namespace fb::tur {

struct Chip;

struct FwFile {
    uint8_t* data = nullptr;
    size_t len = 0;
};
struct FwLoader {
    bool (*load)(void* ctx, const char* name, FwFile& out, size_t min_bytes, size_t max_bytes) = nullptr;
    void* ctx = nullptr;
};

struct GrInit {
    uint32_t addr, data;
};
struct GrMthd {
    uint16_t cls, mthd;
    uint32_t data;
};

enum class CtxswAbi : uint8_t { kNvidia };

struct GrUcode {
    gpu::Vec<uint32_t> code, data;
};

struct GrFw {
    CtxswAbi abi = CtxswAbi::kNvidia;
    GrUcode fecs, gpccs;
    gpu::Vec<GrInit> nonctx;
    gpu::Vec<GrInit> ctx;
    gpu::Vec<GrInit> bundle;
    gpu::Vec<GrMthd> method;
    char file[64]{};
    uint32_t bad = 0;
};

bool parse_av(const uint8_t* p, size_t n, gpu::Vec<GrInit>& out, const char*& why);
bool parse_aiv(const uint8_t* p, size_t n, gpu::Vec<GrInit>& out, const char*& why);
bool parse_methods(const uint8_t* p, size_t n, const Chip& chip, gpu::Vec<GrMthd>& out, const char*& why);
bool parse_ucode(const uint8_t* p, size_t n, gpu::Vec<uint32_t>& out, size_t max_bytes, const char*& why);
bool check_regs(const gpu::Vec<GrInit>& l, uint32_t& bad);
bool check_bundles(const gpu::Vec<GrInit>& l, uint32_t& bad);
bool gr_fw_load(const FwLoader& ld, const Chip& chip, GrFw& fw, const char*& why);

} // namespace fb::tur
