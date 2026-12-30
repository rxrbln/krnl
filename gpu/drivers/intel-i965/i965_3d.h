// Intel Gen4 / Gen4.5 / Gen5 (Ironlake) 3D Pipeline State & Command Definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"
#include "i965_eu.h"
#include "i965_internal.h"
#include <stdint.h>

namespace fb::i965 {

// --- Gen4 / Gen4.5 / Gen5 3D Command Packet Headers ---
// PIPELINE_SELECT: Gen4 uses SubType=0 (0x6104), Gen4.5/5 use SubType=1 (0x6904).
constexpr uint32_t kCmdPipelineSelectGen4   = 0x61040000u;
constexpr uint32_t kCmdPipelineSelectGen45  = 0x69040000u;

// STATE_BASE_ADDRESS: 6 dwords on Gen4/4.5 (len=4), 8 dwords on Gen5 (len=6).
constexpr uint32_t kCmdStateBaseAddrGen4    = 0x61010004u;
constexpr uint32_t kCmdStateBaseAddrGen5    = 0x61010006u;

// URB_FENCE (3 dwords), CS_URB_STATE (2 dwords), CONSTANT_BUFFER (2 dwords)
constexpr uint32_t kCmdUrbFence             = 0x60000001u;
constexpr uint32_t kCmdCsUrbState           = 0x60010000u;
constexpr uint32_t kCmdConstantBuffer       = 0x60020000u;
constexpr uint32_t kConstBufValid           = 1u << 8;

// 3DSTATE_VF_STATISTICS: Gen4 uses SubType=0 (0x600B), Gen4.5/5 use SubType=1 (0x680B).
constexpr uint32_t kCmdVfStatisticsGen4     = 0x600B0000u;
constexpr uint32_t kCmdVfStatisticsGen45    = 0x680B0000u;

// 3DSTATE Pipelined / Non-Pipelined Commands (SubType = 3)
constexpr uint32_t kCmdPipelinedPointers    = 0x78000005u; // 7 dwords
constexpr uint32_t kCmdBindingTablePtrs     = 0x78010004u; // 6 dwords
constexpr uint32_t kCmdVertexBuffers        = 0x78080000u; // variable: (4*N - 1) in [7:0]
constexpr uint32_t kCmdVertexElements       = 0x78090000u; // variable: (2*M - 1) in [7:0]
constexpr uint32_t kCmdIndexBuffer          = 0x780A0001u; // 3 dwords
constexpr uint32_t kCmdDrawingRectangle     = 0x79000002u; // 4 dwords
constexpr uint32_t kCmdConstantColor        = 0x79010003u; // 5 dwords
constexpr uint32_t kCmdDepthBufferGen4      = 0x79050003u; // 5 dwords on Gen4
constexpr uint32_t kCmdDepthBufferGen45     = 0x79050004u; // 6 dwords on Gen4.5/5
constexpr uint32_t kCmdGlobalDepthClamp     = 0x79090000u; // 2 dwords (Gen4 Broadwater WA)
constexpr uint32_t kCmdClearParamsGen5      = 0x79100000u; // 2 dwords (Gen5 Ironlake)
constexpr uint32_t kCmd3dPrimitive          = 0x7B000004u; // 6 dwords

// --- 3DPRIMITIVE Topology Values (3D_Prim_Topo_Type) ---
constexpr uint32_t kPrimPointList = 1u;
constexpr uint32_t kPrimLineList  = 2u;
constexpr uint32_t kPrimLineStrip = 3u;
constexpr uint32_t kPrimTriList   = 4u;
constexpr uint32_t kPrimTriStrip  = 5u;
constexpr uint32_t kPrimTriFan    = 6u;
constexpr uint32_t kPrimQuadList  = 7u;
constexpr uint32_t kPrimQuadStrip = 8u;
constexpr uint32_t kPrimPolygon   = 14u;
constexpr uint32_t kPrimRectList  = 15u;

// --- Vertex Element Component Control (3D_Vertex_Component_Control) ---
constexpr uint32_t kVfCompNoStore  = 0u;
constexpr uint32_t kVfCompStoreSrc = 1u;
constexpr uint32_t kVfCompStore0   = 2u;
constexpr uint32_t kVfCompStore1Fp = 3u;
constexpr uint32_t kVfCompStore1Int = 4u;

// --- Surface Types (RENDER_SURFACE_STATE & 3DSTATE_DEPTH_BUFFER) ---
constexpr uint32_t kSurfType1D     = 0u;
constexpr uint32_t kSurfType2D     = 1u;
constexpr uint32_t kSurfType3D     = 2u;
constexpr uint32_t kSurfTypeCube   = 3u;
constexpr uint32_t kSurfTypeBuffer = 4u;
constexpr uint32_t kSurfTypeNull   = 7u;

// --- Hardware Surface / Vertex Format IDs (ISL / BRW_SURFACEFORMAT_*) ---
constexpr uint32_t kFmtInvalid          = 0xFFFFu;
constexpr uint32_t kFmtR32G32B32A32F    = 0u;
constexpr uint32_t kFmtR32G32B32A32Sint = 1u;
constexpr uint32_t kFmtR32G32B32A32Uint = 2u;
constexpr uint32_t kFmtR32G32B32F       = 64u;
constexpr uint32_t kFmtR32G32B32Sint    = 65u;
constexpr uint32_t kFmtR32G32B32Uint    = 66u;
constexpr uint32_t kFmtR16G16B16A16Unorm = 128u;
constexpr uint32_t kFmtR16G16B16A16F    = 132u;
constexpr uint32_t kFmtR32G32F          = 133u;
constexpr uint32_t kFmtR32G32Sint       = 134u;
constexpr uint32_t kFmtR32G32Uint       = 135u;
constexpr uint32_t kFmtR16G16B16A16Ssc  = 147u;
constexpr uint32_t kFmtB8G8R8A8Unorm    = 192u;
constexpr uint32_t kFmtB8G8R8A8Srgb     = 193u;
constexpr uint32_t kFmtR10G10B10A2Unorm = 194u;
constexpr uint32_t kFmtR8G8B8A8Unorm    = 199u;
constexpr uint32_t kFmtR8G8B8A8Srgb     = 200u;
constexpr uint32_t kFmtR8G8B8A8Snorm    = 201u;
constexpr uint32_t kFmtR8G8B8A8Sint     = 202u;
constexpr uint32_t kFmtR8G8B8A8Uint     = 203u;
constexpr uint32_t kFmtR16G16Unorm      = 204u;
constexpr uint32_t kFmtR16G16F          = 208u;
constexpr uint32_t kFmtR32Sint          = 214u;
constexpr uint32_t kFmtR32Uint          = 215u;
constexpr uint32_t kFmtR32F             = 216u;
constexpr uint32_t kFmtR8G8B8A8Usc      = 245u;
constexpr uint32_t kFmtR16G16Ssc        = 246u;
constexpr uint32_t kFmtB5G6R5Unorm      = 256u;
constexpr uint32_t kFmtB5G5R5A1Unorm    = 258u;
constexpr uint32_t kFmtB4G4R4A4Unorm    = 260u;
constexpr uint32_t kFmtR8G8Unorm        = 262u;
constexpr uint32_t kFmtR16F             = 270u;
constexpr uint32_t kFmtR8Unorm          = 320u;
constexpr uint32_t kFmtBc1Unorm         = 390u;
constexpr uint32_t kFmtBc2Unorm         = 391u;
constexpr uint32_t kFmtBc3Unorm         = 392u;

// --- Depth Buffer Formats (3DSTATE_DEPTH_BUFFER DW1[20:18]) ---
constexpr uint32_t kDepthFmtD32Float    = 1u;
constexpr uint32_t kDepthFmtD24S8       = 2u;
constexpr uint32_t kDepthFmtD16Unorm    = 5u;

// --- URB Partitioning Layout ---
struct I965UrbLayout {
    uint32_t total_rows = 256u;
    uint32_t vs_size = 1u, vs_entries = 16u, vs_fence = 0u;
    uint32_t gs_entries = 4u, gs_fence = 0u;
    uint32_t clip_entries = 5u, clip_fence = 0u;
    uint32_t sf_size = 2u, sf_entries = 8u, sf_fence = 0u;
    uint32_t cs_size = 1u, cs_entries = 4u, cs_fence = 0u;
};

bool i965_calc_urb_layout(I965Gen gen, uint32_t vsize, uint32_t sfsize, uint32_t csize, I965UrbLayout& out);

// --- Format & State Mapping Helpers ---
uint32_t i965_rt_format(abi::PipeFmt fmt);
uint32_t i965_tex_format(abi::PipeFmt fmt);
uint32_t i965_vb_format(abi::PipeFmt fmt);
uint32_t i965_depth_format(abi::PipeFmt fmt);
uint32_t i965_prim_topo(abi::PipePrim prim);
uint32_t i965_compare_func(abi::PipeCompare c);
uint32_t i965_blend_factor(abi::PipeBlendFactor f);
uint32_t i965_blend_eq(abi::PipeBlendEq e);
uint32_t i965_stencil_op(abi::PipeStencilOp op);
uint32_t i965_logic_op(abi::PipeLogicOp op);
uint32_t i965_wrap_mode(abi::PipeWrap w);

// --- Pipe Hooks (exposed for direct unit testing) ---
void i965_pipe_caps(FbDev* self, abi::PipeCaps& caps);
gpu::pipe::Shader* i965_shader_create(FbDev* self, const gpu::shader::Module& ir);
void i965_shader_destroy(FbDev* self, gpu::pipe::Shader* sh);
bool i965_draw_supported(FbDev* self, const gpu::pipe::State& st, const gpu::pipe::Draw& draw);
bool i965_draw(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Draw& draw);
bool i965_clear(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Clear& clear);
bool i965_blit(FbDev* self, const gpu::pipe::Surface& dst, const gpu::pipe::Rect& dr,
               const gpu::pipe::Surface& src, const gpu::pipe::Rect& sr, abi::PipeFilter filter,
               bool mirror_x, bool mirror_y);
bool i965_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes);
bool i965_copy(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes);

} // namespace fb::i965
