// Intel shader compiler (Gfx12, Gfx7.5, Gfx6): vendor-neutral shader IR to EU programs (SIMD8 VS, HS, DS and GS,
// SIMD8 and SIMD16 FS, either for CS)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"
#include "core/vec.h"
#include <stdint.h>

namespace fb::xe::eu {

struct Gen; // gen.h

// Driver contract:
//  - Binding table: FS render target n at n; texture unit u at kBtTex + u (sampler state u);
//    pulled constant buffer Program::pull[k] at kBtCbuf + k (RAW buffer surface, 16 byte granular);
//    storage buffer b of Program::sbuf_mask at kBtBuf + b (RAW buffer surface of whole dwords).
//  - Push constants: Program::push lists the vec4s of the push buffer in order (two per GRF); the
//    driver gathers them from the bound constant buffers into one 3DSTATE_CONSTANT_XS buffer. Entries
//    with binding kDriverCb hold driver values: VS (vertex id base u32 = indexed ? base_vertex : first,
//    0, 0, 0); FS (fragcoord y scale, fragcoord y offset, 0, 0) as f32; CS vec4 0 the workgroup counts, vec4 1 + u
//    (width, height, depth or layers, texels per row) of image unit u, all u32. Images of VS, GS and FS have the same place.
//  - VS: inputs are vertex elements in Program::vs_attrs order, 4 dwords each, then one element whose
//    components 2 / 3 receive VertexID / InstanceID (3DSTATE_VF_SGVS) when either is used. Outputs go to
//    the VUE: slot 0 header (point size in dword 3), slot 1 position, then Program::vue from slot 2.
//  - GS: compiled for the vertex shader's VUE (CgOptions::prev_vue), which it reads through the vertex handles; writes the
//    same kind of VUE per vertex, with the layer and the viewport index in dwords 1 and 2 of the header.
//  - Control shaders (HS, Gfx12): compiled for the vertex shader's VUE, the vertices of the input patch and whether the domain of
//    the evaluation shader is isolines; MULTI_PATCH dispatch with Program::gs_invocations instances, vertex handles and, with
//    gs_prim_id, the primitive ids. Outputs go to the URB entry of the patch, Program::patch, with the reversed patch header.
//  - Evaluation shaders (DS): compiled for that layout (CgOptions::prev_patch); SINGLE_PATCH dispatch without pushed patch data,
//    W coordinate for triangles; write a VUE like a VS.
//  - FS: attribute k of 3DSTATE_SBE_SWIZ is Program::fs_inputs[k], matched to a VUE slot by the driver;
//    from attribute kSwizAttrs on, attribute k is VUE slot fs_first_slot + k. With no attributes and no push constants SBE must still declare one attribute (Mesa
//    gfx9_ps_header_only_workaround).
//  - Image unit u at ImageAccess::bti (buffer surfaces of kImageTexels texels each from the start of the level). CS: the push
//    constants are cross-thread constants, followed per thread by a GRF of 16-bit local ids for each dimension in local_ids;
//    invocation n runs on channel n % simd of thread n / simd. Images with ImageAccess::bytes are one RAW buffer surface
//    instead, what generations before Gfx9 take, whose typed messages read too few formats.
// Gfx7.5 differs in (docs/intel-xe.md, Gfx7.5 programs):
//  - Pulled constant buffers are R32G32B32A32_UINT buffer surfaces with a pitch of 16 bytes.
//  - VS: SIMD4x2 dispatch, grf_start 1; two vertex elements per 32 bytes of URB read length.
//  - GS: SIMD4x2 dispatch of two primitives, or one; reads the pushed vertex entries from their start, no vertex handles.
//  - HS: also compiled for the domain and the spacing of the evaluation shader; SINGLE_PATCH dispatch, Program::gs_invocations
//    instances of two invocations, vertex handles, a semaphore with more than one instance. The primitive id is always there.
//  - DS: SIMD4x2 dispatch, reads the entry of the patch from its start.
//  - FS: color_mask 0 still writes to binding table entry 0, which then has to be a null surface.
// Gfx6 is like Gfx7.5 and differs further in:
//  - Pulled constant buffers are typed buffers of R32G32B32A32_FLOAT with a pitch of 16 bytes.
//  - Texture channel selects of the surface come as CgOptions::tex_swizzle; 16 samplers per stage.
//  - resinfo does not know buffers: vec4s from kTexSizes on of kDriverCb hold the texels of buffer textures.
//  - FS: programs writing depth or two colours are SIMD8 only.
//  - GS: one primitive per thread, grf_start 2, SVBI payload always. gs_entry_rows is the size of one vertex, an entry each.
//    Stream output is part of the program, also without a geometry shader: the driver builds one with stream_pass() from the
//    vertex shader. Entry k of CgOptions::streams writes binding table entry kBtStream + k, a typed buffer with the stride of
//    the stream buffer as its pitch, the offset of the entry in its address and a format of as many components as are kept.
//    Stream index 0 (3DSTATE_GS_SVB_INDEX) counts vertices in all of them and its maximum is the room for vertices.
//  - CS: one MEDIA_OBJECT per thread, at most CgOptions::cs_threads in a workgroup. Its data follows the push constants: a GRF
//    with the dwords of CsThread6, then the local ids. A thread may have Program::sets of invocations, set k of thread n is
//    k * threads + n; it has the local ids of each, 0xffff for channels without an invocation, and all channels in use.
//    The shared memory of a workgroup is a part of the buffer at kBtShared, which no other running one uses. Vec4s from kCsSizes on of kDriverCb hold the dwords of storage buffers 0.., 0 for those
//    not bound, which still need a surface of 16 bytes: reads of null surfaces never return. A program with a barrier needs the
//    barrier id in g0; the barrier may write any byte. The slots of MEDIA_VFE_STATE's scratch space are not freed, it has to be
//    off. Programs with Program::scratch use kCsScratchSlots parts by the number of the hardware thread. No images.
inline constexpr uint16_t kDriverCb = 0xffff;
inline constexpr uint32_t kSamplerStateBytes = 16;
inline constexpr uint32_t kMaxAttrs = 32, kSwizAttrs = 16; // of a fragment shader, and those 3DSTATE_SBE_SWIZ covers
inline constexpr uint32_t kBtTex = 8, kMaxTexUnits = 32, kBtCbuf = kBtTex + kMaxTexUnits, kMaxPullBufs = 16;
inline constexpr uint32_t kBtBuf = kBtCbuf + kMaxPullBufs, kMaxBufs = 32, kBtImage = kBtBuf + kMaxBufs, kMaxImageUnits = 32;
inline constexpr uint32_t kBtGather = kBtImage + kMaxImageUnits; // surfaces for gather4 of Program::gather_mask units
inline constexpr uint32_t kBtEnd = 240;         // binding table indices from here on are reserved
inline constexpr uint32_t kBtScratch = kBtEnd;  // Gfx7.5: raw buffer with the scratch memory of all threads of the stage
inline constexpr uint32_t kImageTexelBits = 27; // log2 of the elements of a typed buffer surface
inline constexpr uint32_t kMaxCsThreads = 64, kMaxCsThreads6 = 60, kMaxCsItems = 1024; // of a workgroup; on Gfx6; invocations
inline constexpr uint32_t kCsScratchSlots = 128;
inline constexpr uint32_t kBtShared = kBtGather; // CS on Gfx6
// Vec4s of kDriverCb after the sizes of images. Raw buffers in Y tiles: column and row of the level, rows from layer to layer,
// for 3D also columns from slice to slice with the level in bits 16 and up. Then the sizes of storage buffers (Gfx6)
inline constexpr uint32_t kImagePlace = 1 + kMaxImageUnits, kCsSizes = kImagePlace + kMaxImageUnits;
// The vec4s of S::FragmentTests, then a dword per texture unit: texels of buffer textures (Gfx6)
inline constexpr uint32_t kTestState = kCsSizes + kMaxBufs / 4, kTestVec4s = 10, kTexSizes = kTestState + kTestVec4s;
// Dwords: written by barriers; group id x, y, z; start of the shared memory in dwords; channels in use; address of the scratch
// memory, log2 of the bytes of a slot (10 to 21)
enum CsThread6 : uint32_t { kCsBarrier = 0, kCsGroup = 1, kCsShared = 4, kCsLanes = 5, kCsScratch = 6, kCsScratchLog = 7 };
inline constexpr uint32_t kBtStream = kBtCbuf + kMaxPullBufs, kMaxStreams = 128; // GS on Gfx6

struct VueSlot {
    gpu::shader::Sem sem = gpu::shader::Sem::kGeneric;
    uint8_t index = 0;
};

// URB entry of a patch, all slots of 16 bytes: outer and inner levels, values of the patch, then the values of each vertex
struct PatchLayout {
    gpu::Vec<VueSlot> patch, vertex;
    uint32_t vertices = 0;
    static constexpr uint32_t kLevels = 2;
    uint32_t owords() const { return kLevels + static_cast<uint32_t>(patch.size()) + vertices * static_cast<uint32_t>(vertex.size()); }
};

// Four components of an output from first on, written to the buffer surface of this entry
struct StreamOut {
    gpu::shader::Sem sem = gpu::shader::Sem::kGeneric;
    uint8_t index = 0, first = 0;
};

// How a shader accesses the texels of an image unit. Formats without typed messages are packed from R16_UINT or R32_UINT
// texels or from the dwords of a raw buffer.
struct ImageAccess {
    enum class Pack : uint8_t { kNative, kUnorm, kUint, kUfloat, kSnorm, kSint, kFloat }; // the last three: raw buffers only
    Pack pack = Pack::kNative;
    uint8_t channels = 4;           // kNative: stored channels
    uint8_t off[4] = {}, bits[4] = {}; // otherwise the bits of R, G, B and A, width 0 when absent
    bool srgb = false, integer = false;
    bool atomic = true;             // a 32-bit integer format
    uint8_t bti = 0, surfaces = 1;  // binding table entries
    bool tiled = false;             // a 2D surface with layers, addressed by texel; raw buffers: Y tiles (kImagePlace)
    uint8_t bytes = 0, skew = 0;    // raw buffers: texel size, 0 for typed ones, and the offset of the first texel
};

struct CgOptions {
    const Gen* gen = nullptr;     // hardware generation: Gfx12.0 when not set, gen_for(75) or gen_for(60)
    uint32_t max_push_regs = 32;  // GRFs of push constants (8 dwords each), the rest is pulled
    uint32_t pull_bufs = 0;       // constant buffer bindings that are only pulled, a bit each
    uint8_t rt_count = 1;         // FS: render targets written by a color0_all shader
    bool alpha_to_coverage = false; // FS: by the alpha of output 0, which the other targets get too, or into a written sample mask
    uint8_t prim_id_shift = 0;    // FS: the hardware's primitive ids are shifted right by this
    bool flatshade = false;       // FS: smooth kColor inputs are flat (glShadeModel(GL_FLAT))
    uint32_t max_array_regs = 48; // GRFs for temp arrays, larger ones live in scratch memory
    bool optimize = true;         // false: selected code as it is, to narrow down code generation problems
    bool simd16 = true;           // FS: also build a 16 pixel program when it needs no spilling
    const gpu::Vec<VueSlot>* prev_vue = nullptr; // HS, GS, FS with more than kSwizAttrs inputs: Program::vue of the stage before
    uint32_t patch_vertices = 0;  // HS: vertices of an input patch
    // HS: of the evaluation shader. Gfx12 only has to know isolines, whose outer levels are in reverse order
    gpu::shader::Domain domain = gpu::shader::Domain::kTriangles;
    gpu::shader::Spacing spacing = gpu::shader::Spacing::kEqual;
    const PatchLayout* prev_patch = nullptr; // DS: Program::patch of the control shader
    bool gs_single = false;       // GS on Gfx7.5: one primitive per thread, also chosen when two need too many registers
    // Texture channel selects per unit, 3 bits each for r g b a from bit 0: 0 zero, 1 one, 4..7 r g b a of the texel, with
    // kTexSwizzle set; 0 for the entry is r g b a. Only before Gfx7.5, which has: bits 12..15, gathers of r g b a give integer 1.
    static constexpr uint16_t kTexSwizzle = 1u << 12;
    static constexpr uint16_t kGatherBlue = 1u << 13; // Gfx7: gathers of green read blue (R32G32 formats, Mesa crocus_program.c:200)
    uint16_t tex_swizzle[kMaxTexUnits] = {};
    // GS on Gfx6
    const gpu::Vec<StreamOut>* streams = nullptr; // stream output
    bool pv_first = false;        // the first vertex of a primitive is the provoking one
    bool gs_pass = false;         // one primitive in and out, which keeps its topology: stream_pass() programs
    bool gs_strip = false;        // a triangle strip, with or without adjacency, is drawn with this GS
    bool gs_polygon = false;      // and is a triangle of a quad or polygon
    uint32_t max_grfs = 0;        // when set, values use only this many GRFs after the payload (tests spilling)
    // FS: samples per pixel and their positions in it; per_sample: shaded one by one even if the shader does not ask
    uint32_t samples = 1;
    const float (*sample_pos)[2] = nullptr;
    bool per_sample = false;
    uint32_t cs_threads = 0;      // CS: most threads of a workgroup, 0: those of the generation
    const ImageAccess* images = nullptr; // per unit; native (before Gfx9: R32_UINT) at kBtImage + unit without it
};

struct PushRef {
    uint16_t binding = 0; // IR constant buffer binding
    uint32_t vec4 = 0;    // vec4 index within it
};

struct VsAttr {
    gpu::shader::Sem sem = gpu::shader::Sem::kGeneric; // kGeneric (location = index), kVertexId, kInstanceId
    uint8_t index = 0;
};

struct FsInput {
    gpu::shader::Sem sem = gpu::shader::Sem::kGeneric;
    uint8_t index = 0;
    bool flat = false;
    bool hole = false; // attribute nothing reads
};

struct Program {
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
    gpu::Vec<uint32_t> code;      // native instructions, dwords in host order
    uint32_t simd16 = 0;          // FS: byte offset of the 16 pixel program in code, 0 without one
    uint32_t grf_start16 = 0;     // and its dispatch GRF start register
    uint32_t grf_start = 0;       // dispatch GRF start register (data after g0 / g1 / barycentrics)
    uint32_t push_regs = 0;       // constant URB read length in GRFs
    gpu::Vec<PushRef> push;       // 2 * push_regs entries (padding repeats the last)
    gpu::Vec<uint16_t> pull;      // constant buffer bindings read through the data port
    uint32_t sbuf_mask = 0;       // storage buffers declared
    uint32_t tex_mask = 0;        // texture units sampled
    uint32_t gather_mask = 0;     // Gfx7 and Gfx7.5: and of these, gathered from at kBtGather + unit
    uint32_t rect_mask = 0;       // and of these, with coordinates in texels
    uint32_t grfs = 0;            // registers used
    uint32_t insts = 0;
    // VS, DS and GS
    gpu::Vec<VsAttr> vs_attrs;    // vertex elements read, in payload order
    gpu::Vec<VueSlot> vue;        // VUE slots from 2 on
    uint32_t urb_read_regs = 0;   // VS, GS and DS on Gfx7.5: URB entry read length in 256-bit units
    uint32_t vue_slots = 0;       // total VUE slots including the header and position
    bool point_size = false, vertex_id = false, instance_id = false;
    uint8_t clip_mask = 0, cull_mask = 0; // the 8 distances in VUE slots 2 and 3: clip distance n at n, cull distances in free ones
    // HS
    PatchLayout patch;
    // GS; HS, too: gs_entry_rows, gs_invocations (a thread each) and gs_prim_id, the latter for DS as well
    uint32_t gs_entry_rows = 0;   // URB entry size in 64 byte rows
    uint32_t gs_invocations = 1;
    uint32_t gs_ctl_hwords = 0;   // control data header: a bit per vertex that ends the strip after it, or two with its stream
    uint32_t gs_streams = 1;      // vertex streams, more than one only with points
    uint32_t gs_vertices = 0;     // vertices written when gs_fixed, the most otherwise
    bool gs_fixed = false;        // the vertex count is known: not in the URB entry, where it never is on Gfx7.5
    bool gs_dual = false;         // Gfx7.5: DUAL_OBJECT dispatch; otherwise DUAL_INSTANCE with invocations, SINGLE without
    bool gs_prim_id = false, layer = false; // reads the primitive id; writes the layer
    bool viewport = false;                  // and the viewport index
    // FS
    gpu::Vec<FsInput> fs_inputs;  // setup attributes in SBE order
    uint32_t fs_first_slot = 0;   // VUE slot of the first attribute read in order, 0: the swizzles reach all
    uint32_t bary_mask = 0;       // FS: barycentric modes delivered in the payload (kBary* bits)
    bool prim_id = false;         // FS: reads the primitive id
    bool src_depth = false, src_w = false; // FS: payload pieces requested
    bool kills = false, writes_depth = false;
    bool stores = false;          // FS: writes storage buffers or images, which every live pixel has to run for
    bool early_tests = false;     // FS: depth and stencil tests come before the program
    uint8_t color_mask = 0;       // FS: render targets written
    bool per_sample = false;      // FS: one invocation per sample, only one of the programs is dispatched
    bool at_sample = false;       // FS: positions and inputs are those of the sample; not where only the hardware asks for per_sample
    bool pos_offset = false, sample_mask_in = false; // FS: payload pieces requested
    bool sample_mask = false;     // FS: writes the sample mask
    bool denormals = false;       // keeps denormal doubles; FS: 3DSTATE_PS has to say so
    bool pulls_bary = false;      // FS: sends messages to the pixel interpolator
    bool sample_table = false;    // FS: depends on CgOptions::samples without per_sample
    bool dual_source = false;     // FS: target 0 gets two colours, which only SIMD8 messages carry
    // CS
    uint32_t simd = 8;            // channels per thread; FS: of the program at 0
    uint8_t local_ids = 0;        // workgroup dimensions whose ids are in the payload
    bool many_threads = false, barrier = false;
    uint32_t sets = 1;            // of simd invocations each that a thread runs one after the other (Gfx6)
    uint32_t scratch = 0;         // scratch bytes per thread (3DSTATE_VS / PS PerThreadScratchSpace)
    uint32_t spilled = 0;         // values living in scratch for lack of registers
};

// Compiles a module that passed gpu::shader::validate(); false with *err when the module is beyond what
// the backend supports (the caller then runs it in software).
bool compile(const gpu::shader::Module& m, const CgOptions& o, Program& p, const char** err);

// Geometry program that passes points, lines or triangles of a vertex shader on, with their primitive ids if asked for
bool stream_pass(const gpu::shader::Module& vs, gpu::shader::GsPrim prim, bool prim_id, gpu::shader::Module& out);

} // namespace fb::xe::eu
