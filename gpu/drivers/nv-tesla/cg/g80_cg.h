// NVIDIA Tesla (G80 ISA) shader compiler: vendor-neutral shader IR to header-less G80 machine code
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"
#include "core/vec.h"
#include <stdint.h>

namespace fb::nvt {

// Driver contract (nv50 has no shader header: the driver programs the equivalent state by methods):
//  - code = G80 instruction words, uploaded at a 0x40 aligned offset `base` (bytes) from the stage code
//    address (VP_ADDRESS / FP_ADDRESS) after g80_relocate(code, relocs, base); START_ID = base.
//  - REG_ALLOC_TEMP = alloc_temp. local_bytes > 0 needs l[] (LOCAL_ADDRESS, per thread).
//  - IR constant buffer binding b is program c[b + 1] (SET_PROGRAM_CB slot b + 1); c[0] is the driver buffer:
//      0x00 vec4 (rt_width, rt_height, 1 / rt_width, 1 / rt_height)
//      0x10 vec4 (fragcoord_y_scale, fragcoord_y_offset, pointcoord_t_scale, pointcoord_t_offset)
//    FP kFragCoord.y and kPointCoord.y (t) are transformed with these.
//      0x20 + 16 * u, for each unit u in ms_units: (sx, sy, (1 << sx) - 1, (1 << sy) - 1) of its multisampled
//    texture, whose samples form an image of (w << sx) x (h << sy) texels (TIC TWO_D_NO_MIPMAP / TWO_D_ARRAY).
//  - IR sampler unit u uses binding h = unit_map[u] (u without a map) of the stage: h < 16 is TIC and TSC slot h
//    (BIND_TIC / BIND_TSC), h in 16..31 (texel fetches and size queries only) is TIC slot kG80FetchTic + h - 16, TSC 0.
//  - VP inputs: attribute location L (Sem::kGeneric) with components m enables VP_ATTR_EN[L / 8] nibble
//    (L % 8) = m; the enabled components of all locations are numbered consecutively in location order.
//    kVertexId / kInstanceId follow (in that order) with their VP_GP_BUILTIN_ATTR_EN bits.
//  - VP outputs: result slots (one per written component), kPosition first as slots 0..3, then the other
//    outputs in module order; G80Program::outputs[i] gives the first slot and component mask of output i.
//  - GP (kGeometry): code at GP_ADDRESS, GP_REG_ALLOC_TEMP = alloc_temp, GP_REG_ALLOC_RESULT = result_count,
//    GP_OUTPUT_PRIMITIVE_TYPE = gp_prim, GP_VERTEX_OUTPUT_COUNT = gp_vertices (the hardware drops further vertices).
//    Inputs: G80Program::inputs gives the per-vertex input slots (VP_RESULT_MAP entries, one per component);
//    a kPrimitiveId input needs VP_GP_BUILTIN_ATTR_EN bit 0x100 (builtin_en). Outputs as VP outputs.
//    gs_invocations > 1 run in a loop of one thread (no GS instancing): gp_vertices = max_vertices x invocations.
//  - FP inputs: interpolant slots; the position components read come first (w always), then the inputs in
//    G80Program::inputs order (non-flat before flat). FP_INTERPOLANT_CTRL = interp_ctrl | map_start << 8.
//  - FP outputs: colour n component c in $r(4n + c) at exit; depth in $r(result_count - 1).
//  - CS (COMPUTE class, STRIPED registers, $r0 = thread id at entry): one launch covers a 2D grid of groups,
//    s[0x10] uvec3 group id of launch group (0, 0) (z: the launch's slice), USER_PARAM latched per LAUNCH.
//    c[0] holds per dispatch values: 0x10 uvec3 group counts,
//      0x20 + 4b storage buffer binding b: bound bytes / 4 (accesses beyond read 0 and are dropped).
//      kG80ImgInfo + kG80ImgInfoStride * k image k (k-th set bit of img_units): byte offset in its g[] slot, row
//      pitch, layer (3D: slice) stride, width, height and layers (3D: depth) of the bound level, pitch-linear.
//    Storage buffer binding b is g[b], b < kG80CsBufs. shared_bytes is SHARED_SIZE (user data at kG80SharedBase).
//    Image k is g[img_slot[k]], a slot no storage buffer uses; texels converted per G80Options::image_fmt.
//    With vram_shared, all shared memory is g[kG80SharedSlot] at (ctaid.y * nctaid.x + ctaid.x) * vram_shared.
//    flush_slot: g[kG80FlushSlot] maps kG80FlushBytes of scratch read by memory barriers.
inline constexpr uint32_t kG80LocalMax = 0x10000; // l[] per thread the hardware addresses (Mesa nv50 max_tls_space)
inline constexpr uint32_t kG80SharedMax = 0x4000;  // SHARED_SIZE limit, the first 0x10 bytes the hardware writes
inline constexpr uint32_t kG80SharedBase = 0x20;   // after the hardware words and the launch base user params
inline constexpr uint32_t kG80CsBufs = 14, kG80SharedSlot = 14, kG80FlushSlot = 15;
inline constexpr uint32_t kG80FlushBytes = 0x800;
inline constexpr uint32_t kG80MaxImages = 8, kG80ImgInfo = 0x60, kG80ImgInfoStride = 0x20;
// Graphics stages read storage buffer b (read only) through an R32UI buffer TIC bound at slot kG80SbufTic + b, TSC 0
inline constexpr uint32_t kG80GfxSbufs = 16, kG80SbufTic = 16;
// Unit bindings 16..31 without a sampler: TIC slots 32..47 (TEX_LIMITS 3D textures 64 per stage), TSC 0
inline constexpr uint32_t kG80FetchUnits = 16, kG80FetchTic = 32;
inline constexpr uint32_t kG80UnitBinds = 16 + kG80FetchUnits;
inline constexpr uint32_t g80_unit_tic(uint32_t h) { return h < 16 ? h : kG80FetchTic + h - 16; }

// Storage image texel layout of the bound format: components from bit 0 in memory order
enum G80ImgKind : uint8_t { kImgUnorm, kImgSnorm, kImgUint, kImgSint, kImgFloat };
struct G80ImgFmt {
    uint8_t bits[4] = {}; // per component; 16 float: half, 11 / 10 float: unsigned small floats; 0 ends
    uint8_t kind = kImgUnorm;
    bool bgra = false; // memory order B, G, R, A
    bool srgb = false; // unorm R, G, B sRGB encoded
    bool operator==(const G80ImgFmt&) const = default;
};

struct G80Options {
    uint32_t max_gprs = 63;          // r0..r62 ($r63 above REG_ALLOC_TEMP reads 0); lower values force spilling
    uint32_t max_local_bytes = 2048; // l[] per thread available in the driver's TLS
    bool flatshade = false;          // smooth FP kColor inputs use flat interpolation (glShadeModel)
    bool color0_broadcast = false;   // colour 0 is copied to every render target register (gl_FragColor)
    uint32_t targets = 1;            // render targets for color0_broadcast
    uint8_t clamp_unorm = 0, clamp_snorm = 0; // FP: colour results of these render targets clamped to [0, 1] / [-1, 1]
    const uint8_t* unit_map = nullptr; // IR sampler unit -> TIC / TSC binding (32 entries), nullptr: the same
    const G80ImgFmt* image_fmt = nullptr; // CS: per IR image unit (32 entries), the bound format
};

struct G80Reloc {
    uint32_t word; // index into code of the low word of an instruction with an absolute code address
};

struct G80Io {
    uint8_t slot = 0; // first result slot (VP / GP output), interpolant slot (FP input) or input slot (GP input)
    uint8_t mask = 0; // components present, consecutive in slot order
    bool flat = false, linear = false; // FP inputs: no interpolation / no perspective correction
    uint32_t ir_index = 0;             // FP / GP inputs: index into Module::inputs
};

struct G80Program {
    gpu::Vec<uint32_t> code;
    gpu::Vec<G80Reloc> relocs;
    uint32_t alloc_temp = 0;   // VP/FP_REG_ALLOC_TEMP
    uint32_t local_bytes = 0;  // temp arrays + spills per thread, 16 byte aligned
    uint32_t cbuf_mask = 0;    // program c[] slots read (bit 0 = driver c[0])
    uint32_t tex_mask = 0;     // unit bindings used
    uint32_t level_mask = 0;   // units of texel fetches and size queries: levels by number, whatever the sampler
    uint32_t ms_units = 0;     // units fetched by sample (k2DMS / k2DMSArray): their shape words in c[0]
    uint32_t insns = 0, spills = 0;
    // VP
    uint32_t attr_en[2] = {};  // VP_ATTR_EN(0..1)
    uint32_t builtin_en = 0;   // VP_GP_BUILTIN_ATTR_EN bits for kVertexId / kInstanceId / kPrimitiveId
    uint32_t result_count = 0; // VP_REG_ALLOC_RESULT / FP_RESULT_COUNT
    gpu::Vec<G80Io> outputs;   // VP / GP: per Module::outputs entry
    uint8_t clip_mask = 0;     // VP: clip distances written
    uint8_t cull_mask = 0;     // VP / GP: cull distances written, in the hardware distances after the clip ones
    // GP: GP_OUTPUT_PRIMITIVE_TYPE, GP_VERTEX_OUTPUT_COUNT; inputs lists the per-vertex input slots
    uint32_t gp_prim = 0, gp_vertices = 0;
    // FP
    gpu::Vec<G80Io> inputs;    // FP: varyings in interpolant order (position excluded); GP: per-vertex inputs read
    uint32_t interp_ctrl = 0;  // FP_INTERPOLANT_CTRL without the map offset (bits 8..15)
    uint32_t fp_control = 0;   // FP_CONTROL: MULTIPLE_RESULTS, EXPORTS_Z, USES_KIL
    uint32_t fp_ctrl_196c = 0; // FP_CTRL_UNK196C (0x11 with a depth export, as Mesa)
    uint8_t color_mask = 0;    // FP: render targets written
    bool kills = false, writes_depth = false, early_depth = false;
    bool dual_source = false;  // FP: second source colour of target 0, in the result block of target 1
    bool vertex_id = false, instance_id = false, point_size = false;
    // CS
    uint32_t shared_bytes = 0; // SHARED_SIZE, 0x40 aligned
    uint32_t vram_shared = 0;  // shared memory bytes per group in g[kG80SharedSlot], 0: in s[]
    uint32_t gmem_mask = 0;    // g[] slots of storage buffers used; VP / GP / FP: their buffer TICs
    uint32_t img_units = 0;    // IR image units used, at most kG80MaxImages
    uint8_t img_slot[kG80MaxImages] = {}; // g[] slot of the k-th image
    bool flush_slot = false;
};

// Compiles a module that passed gpu::shader::validate(); on failure *err describes the reason.
bool g80_compile(const gpu::shader::Module& m, const G80Options& o, G80Program& p, const char** err);

// Adds `base` (bytes, the upload offset from the stage code address) to every absolute code address.
void g80_relocate(uint32_t* code, const G80Reloc* relocs, uint32_t n, uint32_t base);

} // namespace fb::nvt
