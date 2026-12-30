// NVIDIA Tegra20/30 GR3D pipe state: shaders, render targets, draws, the order against the 2D engine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/fb_drv.h"
#include "core/util/fallback_geom.h"
#include "drivers/nvidia-tegra/gr2d.h"
#include "drivers/nvidia-tegra/gr3d_prog.h"
#include "drivers/nvidia-tegra/gr3d_tex.h"

namespace fb::tegra::gr3d {

struct Variant {
    fp::Key key;
    fp::Program prog;
    uint64_t id = 0;
    bool ok = false;
    const char* why = nullptr;
};

struct ShaderObj {
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
    uint64_t id = 0;
    vp::Program vp;
    bool ok = false;
    const char* why = nullptr;
    bool kills = false;     // fragment programs with a discard
    bool colors_clamped = false; // vertex programs: every colour export clamped to [0, 1]
    gpu::Vec<Variant*> variants;
    // vertex programs of the draw fallback: the program on the CPU, the pass-through programs of its outputs
    gpu::shader::interp::Program* cpu = nullptr;
    ShaderObj* pass = nullptr;
    ShaderObj* pass_aa = nullptr; // with the coverage geometry of smooth lines as generic pass_aa_generic
    int16_t pass_aa_generic = -1;
    // Lowered compute shader state (executed as a fullscreen-quad GPGPU pass on GR3D)
    struct CsInfo {
        bool valid = false;
        uint32_t local[3] = {1, 1, 1};
        uint32_t nouts = 0;
        uint8_t out_sbuf[fp::kMaxRts] = {};
        uint16_t drv_cb = 0;
        gpu::shader::Module fs_ir;
    } cs;
};
inline ShaderObj* obj(gpu::pipe::Shader* s) { return reinterpret_cast<ShaderObj*>(s); }

// A render target: device address and RT_PARAMS without the dither bit
struct Rt {
    uint32_t iova = 0, params = 0;
    uint32_t width = 0, height = 0;
    Surface s2d; // the same memory for gr2d fills; iova 0 when the 2D engine cannot reach it in one fill
    uint32_t hw = 0;
    uint8_t swizzle[4] = {0, 1, 2, 3};
};
bool color_rt(const Driver& drv, const gpu::pipe::Surface& s, Rt& out);
// Depth plane and, for formats with stencil, the S8 plane
bool zs_rt(const Driver& drv, const gpu::pipe::Surface& s, Rt& depth, Rt& stencil, bool& has_stencil);

// Tiled colour buffers the display was asked to show (scanout_layout)
struct Shown {
    uint64_t off = 0, bytes = 0;
    uint32_t pitch = 0;
};

constexpr uint32_t kDummyTexOffset = 0, kDummyAttribOffset = 64; // in Gr3d::dummy

struct Gr3d {
    FbDev* fb = nullptr;
    Driver* drv = nullptr;
    Job job;
    uint64_t next_id = 0;
    Bo spill[2], pixel_spill[2], dummy;
    Bo logic_table[16]; // per abi::PipeLogicOp, made on first use
    bool pending3d = false; // 3D work the 2D engine has not waited for
    bool pending2d = false; // 2D work the 3D engine has not waited for
    // the hooks of attach_2d the 3D part wraps
    bool (*fill_rect)(FbDev*, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t) = nullptr;
    bool (*blit_2d)(FbDev*, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t,
                    uint32_t) = nullptr;
    bool (*fill_area)(FbDev*, const Area&, uint32_t, uint32_t, uint32_t, uint32_t) = nullptr;
    bool (*copy_area)(FbDev*, const Area&, const Area&, uint32_t, uint32_t, uint32_t) = nullptr;
    gpu::pipe::State pass_state; // of the draw fallback's pass-through draws
    fallback::Output fallback;
    gpu::Vec<uint32_t> consts;   // VP constant words of a draw
    gpu::Vec<uint8_t> staging;   // CPU view of a tiled colour buffer
    gpu::Vec<Shown> shown;
    ShaderObj* cs_vs = nullptr;
    gpu::shader::Module cs_vs_ir;
};
extern Gr3d g_gr3d;

uint64_t new_id(Gr3d& g);
const uint8_t* cbuf_cpu(const gpu::pipe::CBuf& c, uint32_t& bytes);
// Vertex fetch format: ATTRIB_MODE type and size, false for packed and BGRA formats
bool attrib_format(abi::PipeFmt f, uint32_t& type, uint32_t& comps);
// The fragment program variant of the state; aaline: the coverage varying of smooth lines as quads, -1 without
Variant* fs_variant(Gr3d& g, const gpu::pipe::State& st, ShaderObj& fs, abi::PipePrim prim, const char** why,
                    int16_t aaline = -1);
void build_key(const gpu::pipe::State& st, const ShaderObj& vs, const ShaderObj& fs, abi::PipePrim prim, fp::Key& key);

// Both engines: before 2D work the 3D work it may depend on is waited for, and the other way round
void sync_before_2d(Gr3d& g);
void sync_before_3d(Gr3d& g);
bool idle(Gr3d& g);

bool draw_supported(Gr3d& g, const gpu::pipe::State& st, const gpu::pipe::Draw& d, const char** why, uint32_t& val);
// Vertices of a pass-through draw of the fallback in CPU memory: attribute i at word 4 i, four floats
struct PassVerts {
    const uint32_t* words = nullptr;
    uint32_t count = 0, stride = 0; // stride in words
    int16_t aaline = -1;
};
bool draw(Gr3d& g, const gpu::pipe::State& st, const gpu::pipe::Draw& d, const char** why, const PassVerts* pass = nullptr);

} // namespace fb::tegra::gr3d
