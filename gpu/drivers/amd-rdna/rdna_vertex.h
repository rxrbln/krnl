// AMD RDNA wave32 vertex shader ABI: legacy VS on GFX10.x, NGG primitive shader on GFX11.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "drivers/amd-rdna/rdna_cg.h"
#include "core/pipe.h"

namespace fb::rdna {

struct VertexShader {
    gpu::Vec<uint32_t> code;
    uint32_t num_vgprs = 0;
    const char* why = nullptr; // the refused construct after a failure
    bool instance_id = false;  // reads InstanceID: set DrawState::instance_id
    bool point_size = false;
    uint8_t clip_mask = 0, cull_mask = 0; // written clip/cull distance bits (0..7)
};

// v0 is the zero-based vertex record number. s[0:1] points to one raw V#
// per VS input, s[2:3] to one raw V# per constant buffer binding, as for
// compute. Resident streams use hardware byte bounds. Staged streams use
// checked, rebased indices. Descriptors start at the attribute's offset
// within record zero. Unbound locations use one vec4 from attrib_value.
// The dword after the V# table is the base gl_VertexID adds to the record number.
// InstanceID counts from zero (isa::instance_vgpr).
// The code depends on the IR, linked varying, input formats and strides,
// never on the addresses, uniform values or instance of the draw.
// Exports homogeneous position in POS0 and the linked varying in PARAM0. On GFX11
// the tables arrive in user SGPRs s[8:11] with the attribute ring V# in s[12:15],
// and the varying goes to attribute ring slot 0 (isa::Encoder::ngg_begin).
bool compile_vertex(Isa target, const gpu::pipe::State& st, uint32_t fs_input, VertexShader& out);
// General form: PARAMn (attribute ring slot n) carries the VS output linked to
// FS input fs_inputs[n]. Slots the VS does not write hold undefined values;
// program SPI_PS_INPUT_CNTL DEFAULT_VAL for them.
bool compile_vertex(Isa target, const gpu::pipe::State& st, const uint8_t* fs_inputs, uint32_t count,
                    VertexShader& out);

// GFX10.3 native HW tessellation (merged LS-HS + TES as VS).
struct TessLayout {
    uint8_t in_cp = 0, out_cp = 0, num_patches = 0;
    uint8_t ls_slots = 0, hs_v_slots = 0, hs_p_slots = 0;
    uint32_t lds_hs_v = 0, lds_hs_p = 0, lds_bytes = 0;
    uint32_t oc_p_base = 0, oc_wg_bytes = 0;
    int8_t ls_out[48]{}, hs_in[48]{};
    int8_t hs_out[80]{}, tes_in[80]{};
    int8_t outer_out = -1, inner_out = -1;
};

struct TessShader {
    gpu::Vec<uint32_t> code;
    uint32_t num_vgprs = 0, lds_bytes = 0;
    const char* why = nullptr;
};

bool plan_tess(const gpu::shader::Module& vs_ir, const gpu::shader::Module& tcs_ir,
               const gpu::shader::Module& tes_ir, uint32_t patch_vertices, TessLayout& out);
bool compile_lshs(Isa target, const gpu::pipe::State& st, const gpu::shader::Module& vs_ir,
                  const gpu::shader::Module& tcs_ir, const gpu::shader::Module& tes_ir,
                  const TessLayout& tl, TessShader& out);
bool compile_tes(Isa target, const gpu::pipe::State& st, const gpu::shader::Module& tes_ir,
                 const TessLayout& tl, const uint8_t* fs_inputs, uint32_t count, VertexShader& out);

// GFX10.3 native HW geometry shader (merged ES-GS + Copy VS, optionally with TES as ES).
struct GsLayout {
    uint8_t in_verts = 0;      // 1, 2, 3, 4, or 6 (gs_prim_vertices)
    uint8_t es_slots = 0;      // vec4 slots passed ES -> GS via LDS
    uint8_t gs_out_slots = 0;  // total vec4 slots written to GSVS ring
    uint8_t num_params = 0;    // FS params exported by Copy VS
    uint16_t max_verts = 0;    // output vertices per invocation
    uint16_t es_verts_per_subgrp = 0, gs_prims_per_subgrp = 0;
    uint32_t esgs_itemsize = 0; // dwords per ES vertex in LDS
    uint32_t gsvs_vert_dw = 0;  // dwords per GS output vertex
    uint32_t gsvs_itemsize = 0; // dwords per GS lane in GSVS ring
    uint32_t lds_bytes = 0;
    int8_t es_out[48]{}, gs_in[48]{};
    int8_t slot_to_out[40]{};  // GSVS slot -> gs_ir.outputs index
    int8_t gs_param_slot[32]{}; // FS param n -> GSVS slot (-1 if unlinked)
    int8_t pos1_slot = -1, pos2_slot = -1;
    int8_t es_patch_id_slot = -1; // TES->GS patch_id forwarded via LDS for gl_PrimitiveIDIn
    uint8_t clip_mask = 0, cull_mask = 0;
    bool point_size = false;
};

struct GsShader {
    gpu::Vec<uint32_t> code;
    uint32_t num_vgprs = 0, lds_bytes = 0;
    const char* why = nullptr;
};

bool plan_gs(const gpu::pipe::State& st, const gpu::shader::Module& es_ir, const gpu::shader::Module& gs_ir,
             const uint8_t* fs_inputs, uint32_t count, GsLayout& out);
bool compile_esgs(Isa target, const gpu::pipe::State& st, const gpu::shader::Module& es_ir,
                  const gpu::shader::Module& gs_ir, const GsLayout& gl, const TessLayout* tl, GsShader& out);
bool compile_gs_copy(Isa target, const GsLayout& gl, VertexShader& out);

} // namespace fb::rdna
