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

} // namespace fb::rdna
