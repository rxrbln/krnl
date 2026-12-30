// AMD R600/R700 (TeraScale 1): compiler of vendor-neutral shader IR vertex and fragment shaders to VLIW5 programs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"
#include "core/vec.h"
#include "isa.h"

namespace fb::r600 {

// Components [first, first + count) of VS output (sem, index) to dword `dword` of the vertex in stream buffer `buffer`
struct StreamOut {
    gpu::shader::Sem sem = gpu::shader::Sem::kGeneric;
    uint8_t index = 0, first = 0, count = 0, buffer = 0;
    uint16_t dword = 0;
};

// A vertex attribute (VS input kGeneric `index`) read by one VTX instruction from a buffer resource
struct VsAttr {
    bool used = false;
    uint8_t resource = 0;     // BUFFER_ID, relative to the VS resource base
    uint8_t format = 0;       // DATA_FORMAT
    uint8_t num_format = 0;   // NUM_FORMAT_ALL: 0 norm, 1 int, 2 scaled
    bool signed_comp = false; // FORMAT_COMP_ALL
    bool srf_mode = false;    // SRF_MODE_ALL
    uint16_t offset = 0;      // bytes into the element
    uint8_t mega = 16;        // MEGA_FETCH_COUNT + 1
    uint8_t dst_sel[4] = {0, 1, 2, 3};
    uint32_t divisor = 0;     // 0: per vertex, n: per n instances (FETCH_TYPE instance data)
    bool raw_index = false;   // FETCH_TYPE NO_INDEX_OFFSET: R0.x as it is
};

// A vec4 of a ring: the ESGS ring holds those a geometry shader reads of each vertex, in the order of its inputs
struct RingSlot {
    gpu::shader::Sem sem = gpu::shader::Sem::kGeneric;
    uint8_t index = 0;
};

struct CompileOptions {
    isa::Chip chip = isa::Chip::kR600;
    const VsAttr* attrs = nullptr; // VS: indexed by generic location
    uint32_t nattrs = 0;
    uint8_t tex_resource_base = 0; // RESOURCE_ID of sampler unit 0 (VS: after the vertex buffers)
    uint8_t sampler_base = 0;      // SAMPLER_ID of sampler unit 0
    uint32_t color_targets = 1;    // FS with color0_all: render targets kColor 0 goes to
    bool two_side = false;         // FS: kColor n takes kBackColor n on back faces
    bool alpha_one = false;        // FS: colour exports with alpha 1 (GL SAMPLE_ALPHA_TO_ONE)
    bool alpha_coverage = false;   // FS with alpha_one: colour 0's alpha in the Z export for COVERAGE_TO_MASK
    bool sin_normalized = false;   // SIN/COS take x / 2pi in [-0.5, 0.5] instead of radians in [-pi, pi]
    uint32_t max_gprs = 124;       // 128 less NUM_CLAUSE_TEMP_GPRS
    uint8_t cbuf_resource_base = 0; // RESOURCE_ID of the buffer of kcache bank 0, for relative constant reads
    bool frag_rows = false;         // FS: kFragCoord.y = .x * row + .y of constant 0 of the driver bank (coord_rows)
    const StreamOut* so = nullptr;  // VS: outputs written to stream buffers
    uint32_t nso = 0;
    bool es = false;                // VS before a geometry shader (ES): outputs to the ESGS ring at es_ring
    const RingSlot* es_ring = nullptr;
    uint32_t nes_ring = 0;
    uint8_t ring_resource = 0;      // GS: RESOURCE_ID of the ESGS ring
    bool copy_shader = false;       // VS: R0.x is a GSVS ring dword offset with the stream in bits 31:30
    bool prim_id = false;           // VS of GS_SCENARIO_A: R0.z, the primitive id, as parameter 0x63
    // VS or copy shader drawing points without sprite rules: 1 size of the PointRow buffer, 2 of the shader;
    // point_resource the RESOURCE_ID of that buffer (stride 0)
    uint8_t point_grid = 0, point_resource = 0;
    uint8_t layer_pass = 0; // copy shader: VS resource of {pass, layers}, vertices of other layers culled
    uint8_t instance_base = 0; // VS: resource of {first instance} added to R0.w, draws of a packet per instance
    uint8_t edge_resource = 0; // VS: resource of the vertices' edge flag bytes, for VS_OUT_MISC_VEC y
    uint8_t sbuf_resource_base = 0; // CS: VS resource of storage buffer 0 (stride 4), for kLdG reads
};

// Maximum storage buffers supported by R600/R700 compute (MEM_STREAM0-3)
constexpr uint32_t kMaxComputeSbufs = 4;

// SPI_PS_INPUT_CNTL_n and the GPR n of a fragment shader input slot
enum class PsSlot : uint8_t { kParam, kPosition, kFace };
struct PsInput {
    PsSlot kind = PsSlot::kParam;
    uint8_t semantic = 0; // SEMANTIC; 0 matches no VS output (position, face, point coordinate)
    bool flat = false, linear = false, centroid = false, sprite = false;
};

// Constant buffer `binding` in kcache bank `bank` (SQ_ALU_CONST_CACHE_*_bank); rel: read with a relative index,
// through a VTX fetch from buffer resource cbuf_resource_base + bank
struct ConstPlace {
    uint16_t binding = 0;
    uint8_t bank = 0;
    bool rel = false;
    uint16_t vec4s = 0;
};

struct ShaderInfo {
    uint32_t gprs = 0;
    // Stack: most pushes (subentries) in use where n loops (entries) are, for each loop depth n
    gpu::Vec<uint8_t> pushes_at_loop_depth;
    gpu::Vec<ConstPlace> consts;
    uint32_t driver_bank = 0; // bank of the driver's constants (kFragCoord rows), after those of the module
    uint32_t driver_vec4s = 0;
    uint32_t samplers = 0; // bit per sampler unit
    // Units of buffer textures, VTX fetches with kBufferRows driver constants each from buffer_row on (BufferRow)
    uint32_t tex_buffers = 0, buffer_row = 0;
    // VS
    gpu::Vec<uint8_t> params; // SPI_VS_OUT_ID semantic of each PARAM export, at least one
    bool point_size = false;  // POS 61 .x
    bool edge_flag = false;   // POS 61 .y: the vertex's edge flag, 0 or 1 (PA_CL_VS_OUT_CNTL USE_VTX_EDGE_FLAG)
    bool layer = false;       // POS 61 .z: RenderTargetArrayIndx, copy shaders only
    uint8_t clip_vecs = 0;    // POS 62, 63: clip distances 0-3, 4-7
    bool vertex_id = false, instance_id = false; // R0.x, R0.w
    // FS
    gpu::Vec<PsInput> inputs; // SPI slot n loads GPR n: NUM_INTERP = inputs.size()
    int32_t position_gpr = -1, face_gpr = -1; // POSITION_ADDR, FRONT_FACE_ADDR (FRONT_FACE_ALL_BITS, channel X)
    uint32_t color_exports = 0; // PIXEL exports 0..n-1
    bool depth = false, kills = false;
    bool coverage = false; // the Z export's alpha is colour 0's for DB_SHADER_CONTROL COVERAGE_TO_MASK_ENABLE
    uint32_t gs_vert_vec4s = 0; // GS: ring vec4s of a vertex it emits, its outputs in order
    uint32_t gs_max_vertices = 0; // GS: of all invocations together
    bool gs_prim_id = false;      // GS: reads the primitive id
    // CS (VS-stage scatter dispatch with MEM_STREAM0-3)
    uint32_t sbuf_reads = 0;  // bitmask of storage buffer bindings read (kLdG)
    uint32_t sbuf_writes = 0; // bitmask of storage buffer bindings written (kStG, 0..3)
    uint32_t cs_row = 0;      // driver constant row of ComputeRow (groups.xyz, local_size)
    bool cs_has_ids = false;  // uses compute ID inputs (needs ComputeRow driver constants)
    // STACK_SIZE for `sub` subentries per entry (ISA 3.6.5 tables 3.5, 3.6)
    uint32_t stack_entries(uint32_t sub) const {
        uint32_t n = 0, reserve = 0;
        for (uint8_t p : pushes_at_loop_depth)
            if (p) reserve = 2; // the active masks, once there is a push
        for (uint32_t a = 0; a < pushes_at_loop_depth.size(); ++a) {
            const uint32_t b = pushes_at_loop_depth[a] + reserve;
            const uint32_t e = a + (b + sub - 1) / sub;
            if (e > n) n = e;
        }
        return n ? n : 1;
    }
};

// Driver constants of a buffer texture unit: the VTX fetch has no DST_SEL in its resource, so the components are
// picked by masks (result c = OR over k of fetched k & kMaskK.c, | kOr.c) for format defaults and the view swizzle
enum BufferRow : uint32_t { kBufMaskX, kBufMaskY, kBufMaskZ, kBufMaskW, kBufOr, kBufSize, kBufferRows };
// The vec4s of the buffer for points without sprites: PA_CL_VPORT X/Y scale and offset, their reciprocal scales,
// GL's row direction (-1 against the target rows) and the rounded point size
enum PointRow : uint32_t { kPointView, kPointInv, kPointRows };
// Driver constants for compute dispatch: kCsGroups = (groups.x, groups.y, groups.z, local_x),
// kCsLocal = (local_y, local_z, local_x * local_y, local_x * local_y * local_z)
enum ComputeRow : uint32_t { kCsGroups, kCsLocal, kComputeRows };

// SEMANTIC of a VS output / FS input; 0 for those not passed as parameters
uint8_t spi_semantic(gpu::shader::Sem sem, uint8_t index);

// m (vertex or fragment shader, validated) into p, which is finished; nullptr or what is not supported
const char* compile(const gpu::shader::Module& m, const CompileOptions& o, isa::Program& p, ShaderInfo& info);

// The ESGS ring vec4s of a geometry shader's per-vertex inputs
bool gs_ring_inputs(const gpu::shader::Module& gs, gpu::Vec<RingSlot>& out);
// The copy shader of a geometry shader: a vertex shader with input generic k for ring vec4 k, moved to output k
bool copy_module(const gpu::shader::Module& gs, gpu::shader::Module& out);

} // namespace fb::r600
