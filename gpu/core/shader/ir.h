// Vendor-neutral GPU shader IR: vec4 registers, typed ops, structured control flow
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/vec.h"
#include <stddef.h>
#include <stdint.h>

// Registers hold four 32-bit lanes; each op defines how it interprets them (f32, i32, u32).
// Booleans are 0 / 0xffffffff. All ops are component-wise under the destination write mask
// except DP2/DP3/DP4 (replicated), the texture ops and the control flow ops.
// A double is two lanes, low word first: xy is double 0 of a register and zw double 1, a dvec3 or dvec4 takes two
// registers. Only the ops of class kD know doubles, all others move or change the words.
// Control flow is structured: IF/ELSE/ENDIF, LOOP/ENDLOOP with BREAK/CONT, KILL, RET.
namespace gpu::shader {

// Enums carried by serialize() are defined through macros whose text feeds kWireVersion (see below).
#define GPU_SHADER_STAGES kVertex, kFragment, kCompute, kGeometry, kTessCtrl, kTessEval
enum class Stage : uint8_t { GPU_SHADER_STAGES };

#define GPU_SHADER_FILES                                                                                               \
    kNone,   /* unused operand */                                                                                      \
    kTemp,   /* r[index] */                                                                                            \
    kInput,  /* in[index] = Module::inputs[index]; geometry and tessellation shaders: of vertex Src::buf */            \
    kOutput, /* out[index] = Module::outputs[index]; control shaders read it of vertex Src::buf */                     \
    kConst,  /* c[buf][index]: vec4 slot of a bound constant buffer */                                                 \
    kImm     /* immediate vec4 Module::imm[index] */
enum class File : uint8_t { GPU_SHADER_FILES };

constexpr uint8_t swz(uint8_t x, uint8_t y, uint8_t z, uint8_t w) {
    return static_cast<uint8_t>(x | y << 2 | z << 4 | w << 6);
}
constexpr uint8_t swz_rep(uint8_t c) { return swz(c, c, c, c); }
constexpr uint8_t swz_comp(uint8_t s, uint8_t c) { return (s >> (2 * c)) & 3; }
constexpr uint8_t kSwzId = swz(0, 1, 2, 3);
constexpr uint8_t kMaskAll = 0xf;
constexpr uint32_t kNoRel = 0xffffffffu;
constexpr uint32_t kMaxCode = 1u << 20; // instructions per module
constexpr uint32_t kMaxIo = 48;         // inputs, and outputs, of a module
constexpr uint32_t kMaxPatchIo = 80;    // per vertex and per patch: control shader outputs, evaluation shader inputs

// Source operand. neg/abs apply to float ops and to the sign of the doubles of kD ops only (abs first). rel adds the i32 in
// r[rel].rel_comp to index (kTemp inside a declared array, or kConst), or to the vertex number of a geometry or
// tessellation shader input or of a control shader output. A control shader writes the outputs of its own vertex
// (kInvocationId) and those of the patch; others see them after a Barrier.
struct Src {
    File file = File::kNone;
    uint8_t swizzle = kSwzId;
    bool neg = false, abs = false;
    uint16_t buf = 0;
    uint8_t rel_comp = 0;
    uint32_t index = 0;
    uint32_t rel = kNoRel;
};

struct Dst {
    File file = File::kNone;
    uint8_t mask = kMaskAll;
    bool sat = false; // clamp float or double result to [0, 1]
    uint8_t rel_comp = 0;
    uint32_t index = 0;
    uint32_t rel = kNoRel;
};

#define GPU_SHADER_OPS(X)                                                                                              \
    /* name, sources, class */                                                                                         \
    X(Nop, 0, kCtl) X(Mov, 1, kAny) X(Sel, 3, kAny) /* dst = s0 != 0 ? s1 : s2 */                                      \
    X(Add, 2, kF) X(Mul, 2, kF) X(Mad, 3, kF) X(Div, 2, kF) X(Dp2, 2, kF) X(Dp3, 2, kF) X(Dp4, 2, kF)                  \
    X(Min, 2, kF) X(Max, 2, kF) X(Rcp, 1, kF) X(Rsq, 1, kF) X(Sqrt, 1, kF) X(Exp2, 1, kF) X(Log2, 1, kF)               \
    X(Pow, 2, kF) /* undefined for x < 0 and for x = 0, y <= 0 */ X(Sin, 1, kF) X(Cos, 1, kF) X(Floor, 1, kF)          \
    X(Ceil, 1, kF) X(Fract, 1, kF) /* x - floor(x): 1.0 for tiny negative x */ X(Trunc, 1, kF)                          \
    X(Round, 1, kF) /* half to even */ X(Sign, 1, kF) X(Ddx, 1, kF) X(Ddy, 1, kF)                                      \
    X(Slt, 2, kF) X(Sle, 2, kF) X(Seq, 2, kF) X(Sne, 2, kF) X(Sge, 2, kF) X(Sgt, 2, kF) /* -> bool */                  \
    X(IAdd, 2, kI) X(ISub, 2, kI) X(IMul, 2, kI) X(INeg, 1, kI) X(IAbs, 1, kI) X(IMin, 2, kI) X(IMax, 2, kI)           \
    X(UMin, 2, kI) X(UMax, 2, kI) X(IDiv, 2, kI) X(UDiv, 2, kI) X(IMod, 2, kI) X(UMod, 2, kI) /* x/0 = 0 */             \
    X(Shl, 2, kI) X(IShr, 2, kI) X(UShr, 2, kI) /* shift count & 31 */                                                 \
    X(And, 2, kI) X(Or, 2, kI) X(Xor, 2, kI) X(Not, 1, kI)                                                             \
    X(ILt, 2, kI) X(IGe, 2, kI) X(IEq, 2, kI) X(INe, 2, kI) X(ULt, 2, kI) X(UGe, 2, kI) /* -> bool */                  \
    /* F2I / F2U saturate; NaN gives one unspecified value for each execution, so that all uses of the result see the same one */ \
    X(I2F, 1, kI) X(U2F, 1, kI) X(F2I, 1, kI) X(F2U, 1, kI)                                                            \
    X(Tex, 1, kTex) X(Txb, 2, kTex) X(Txl, 2, kTex) X(Txp, 1, kTex) X(Txd, 3, kTex) X(Txf, 2, kTex) X(Txs, 1, kTex)   \
    X(If, 1, kCtl) X(Else, 0, kCtl) X(EndIf, 0, kCtl) X(Loop, 0, kCtl) X(EndLoop, 0, kCtl) X(Break, 0, kCtl)           \
    X(Cont, 0, kCtl) X(Kill, 1, kCtl) /* discard if s0.x != 0, or always when s0 is kNone */ X(Ret, 0, kCtl)           \
    /* opcodes are the serialize() wire numbers: new ops are appended */                                               \
    X(Tg4, 2, kTex) X(Lodq, 1, kTex)                                                                                   \
    /* memory: s0.x byte address (G: storage buffer `unit`, S: shared memory), dword c at s0.x + 4c */                 \
    X(LdG, 1, kMem) X(StG, 2, kMem) X(LdS, 1, kMem) X(StS, 2, kMem) X(AtomG, 3, kMem) X(AtomS, 3, kMem)               \
    /* images: s0 = i32 coordinates and layer, s1 = texel / atomic operand, s2.x = comparand */                      \
    X(LdImg, 1, kMem) X(StImg, 2, kMem) X(AtomImg, 3, kMem)                                                            \
    X(Barrier, 0, kCtl) /* execution and memory barrier of a workgroup or of the control shader's patch */ X(MemBar, 0, kCtl) /* memory ordering */                                                                              \
    /* geometry shaders: output a vertex of all outputs, which are undefined afterwards; end the strip */              \
    X(Emit, 0, kCtl) X(EndPrim, 0, kCtl)                                                                               \
    /* fragment shaders, s0 = an input: its value at the centroid, at sample s1.x (i32), or at the offset s1.xy (f32) */  \
    /* from the pixel centre along the axes of kFragCoord; flat inputs keep their value */                             \
    X(InterpC, 1, kF) X(InterpS, 2, kF) X(InterpO, 2, kF)                                                              \
    /* bool: s0.x is not 0 in this or another invocation that runs together with it and executes the instruction */    \
    X(VoteAny, 1, kI)                                                                                                  \
    /* doubles, see below: double results, double results of 32-bit sources, 32-bit results */                         \
    X(DAdd, 2, kD) X(DMul, 2, kD) X(DMad, 3, kD) X(DFma, 3, kD) X(DDiv, 2, kD) X(DRcp, 1, kD) X(DSqrt, 1, kD)          \
    X(DRsq, 1, kD) X(DMin, 2, kD) X(DMax, 2, kD) X(DFloor, 1, kD) X(DCeil, 1, kD) X(DTrunc, 1, kD)                     \
    X(DRound, 1, kD) /* half to even */ X(DFract, 1, kD) X(DSign, 1, kD)                                               \
    X(F2D, 1, kD) X(I2D, 1, kD) X(U2D, 1, kD)                                                                          \
    X(DLt, 2, kD) X(DGe, 2, kD) X(DEq, 2, kD) X(DNe, 2, kD) /* -> bool */ X(D2F, 1, kD) X(D2I, 1, kD) X(D2U, 1, kD)

enum class Op : uint8_t {
#define GPU_SHADER_OP_ENUM(n, s, c) k##n,
    GPU_SHADER_OPS(GPU_SHADER_OP_ENUM)
#undef GPU_SHADER_OP_ENUM
        kCount
};

enum class OpClass : uint8_t { kAny, kF, kI, kTex, kCtl, kMem, kD };

struct OpInfo {
    const char* name;
    uint8_t srcs;
    OpClass cls;
};
const OpInfo& op_info(Op op);

// Class kD: bits 0 and 1 of the write mask stand for doubles 0 and 1, the others are 0. The x and y entries of a swizzle
// pick the double (0 or 1) that double 0 and 1 of the result take, z and w are ignored. 32-bit operands of the
// conversions and 32-bit results (bool, f32, i32, u32) are component k for double k and take neither neg, abs nor sat.
// Add, mul, fma and conversions are rounded to nearest even (hardware may round differently by GLSL 4.60 section 4.7.1
// and SPIR-V), DFma once, DMad after the multiplication or not. D2I and D2U truncate and saturate. Comparisons are those of
// IEEE 754: with a NaN only DNe is true. Open are: whether denormals become 0, which operand DMin and DMax return for a
// NaN or zeros of both signs, D2I, D2U, DSign and sat of a NaN, DSign of a denormal, the sign of a zero from DSign.
// The specifications ask of doubles no more precision than of floats; DDiv, DRcp, DSqrt and DRsq here keep 2.5 ulp of the
// double for normal operands and results.
constexpr bool is_double(Op op) { return op >= Op::kDAdd && op <= Op::kD2U; }
constexpr bool double_result(Op op) { return op >= Op::kDAdd && op <= Op::kU2D; }
constexpr bool double_sources(Op op) { return is_double(op) && !(op >= Op::kF2D && op <= Op::kU2D); }
// Components that hold the doubles of a mask, and the components a double swizzle reads
constexpr uint8_t double_words(uint8_t mask) { return static_cast<uint8_t>((mask & 1 ? 0x3 : 0) | (mask & 2 ? 0xc : 0)); }
constexpr uint8_t double_swizzle(uint8_t s) {
    const uint8_t x = swz_comp(s, 0) & 1, y = swz_comp(s, 1) & 1;
    return swz(static_cast<uint8_t>(2 * x), static_cast<uint8_t>(2 * x + 1), static_cast<uint8_t>(2 * y), static_cast<uint8_t>(2 * y + 1));
}

// Texture ops: s0 = coordinates (shadow reference in the component after the coordinates,
// array layer after the coordinates and before the reference); TXB s1.x = bias; TXL s1.x = lod;
// TXP divides s0 by s0.w; TXD s1 = d/dx, s2 = d/dy; TXF s0 = i32 texel coords, s1.x = i32 lod;
// TXS s0.x = i32 lod, result = i32 (width, height, depth/layers, levels).
// TG4 (gather) s0 as TEX, s1.x = i32 component: that component of the base level's bilinear footprint texels
// (i0,j1), (i1,j1), (i1,j0), (i0,j0), or their depth compare results for shadow targets.
// LODQ (fragment only) s0 as TEX: result.x = mip level accessed by the sampler, .y = computed LOD (with bias).
// kShadowCubeArray has no room for the reference in s0 (direction, layer): it is s1.y, so only TXB, TXL and TG4
// (besides TXS and LODQ) sample it; TG4 then has no component immediate.
// The multisampled k2DMS and k2DMSArray only take TXF, whose s1.x is the sample index, and TXS with lod 0.
// kBuffer (texel buffers) only takes TXF with s0.x the texel index and lod 0, and TXS with lod 0.
#define GPU_SHADER_TEX_TARGETS                                                                                         \
    k1D, k2D, k3D, kCube, k1DArray, k2DArray, kCubeArray, kRect, kShadow1D, kShadow2D, kShadowCube, kShadow2DArray,    \
        kShadowRect, kShadow1DArray, kShadowCubeArray, k2DMS, k2DMSArray, kBuffer
enum class TexTarget : uint8_t { GPU_SHADER_TEX_TARGETS };
inline constexpr bool is_ms(TexTarget t) { return t == TexTarget::k2DMS || t == TexTarget::k2DMSArray; }
// Targets addressed by one coordinate
inline constexpr bool is_1d(TexTarget t) { return t == TexTarget::k1D || t == TexTarget::kBuffer; }
// Texel coordinate axes that take offsets: 1D 1, 2D / rect 2, 3D 3, none for cube maps, buffers and multisampling
inline constexpr uint8_t offset_axes(TexTarget t) {
    switch (t) {
    case TexTarget::k1D: case TexTarget::k1DArray: case TexTarget::kShadow1D: case TexTarget::kShadow1DArray: return 1;
    case TexTarget::k2D: case TexTarget::k2DArray: case TexTarget::kRect: case TexTarget::kShadow2D: case TexTarget::kShadow2DArray:
    case TexTarget::kShadowRect: return 2;
    case TexTarget::k3D: return 3;
    default: return 0;
    }
}
#define GPU_SHADER_TEX_RETS kFloat, kInt, kUint
enum class TexRet : uint8_t { GPU_SHADER_TEX_RETS };

// Atomics return the old value in dst.x; s1.x is the operand, s2.x the comparand of kCmpXchg.
#define GPU_SHADER_ATOMS kAdd, kIMin, kIMax, kUMin, kUMax, kAnd, kOr, kXor, kXchg, kCmpXchg
enum class AtomOp : uint8_t { GPU_SHADER_ATOMS };

// Texel offsets are added to the integer texel coordinates of every level sampled (GLSL textureOffset)
constexpr int8_t kMinTexelOffset = -8, kMaxTexelOffset = 7;

struct Inst {
    Op op = Op::kNop;
    uint8_t unit = 0;                      // sampler unit for texture ops, vertex stream of Emit and EndPrim
    TexTarget target = TexTarget::k2D;     // texture and image ops
    AtomOp atom = AtomOp::kAdd;            // atomic ops
    int8_t offset[3] = {};                 // constant texel offsets of Tex/Txb/Txl/Txd/Txf, kMinTexelOffset..kMaxTexelOffset
    Dst dst;                               // stores: kNone with the components to store in mask
    Src src[3];
    bool exact = false; // float result neither contracted nor reassociated (GLSL precise / invariant)
};
bool has_tex_offset(const Inst& i);

#define GPU_SHADER_SEMS                                                                                                \
    kGeneric,    /* VS input: attribute location; VS output / FS input: user varying index */                          \
    kPosition,   /* VS output: clip-space position */                                                                  \
    kColor,      /* VS output / FS input: front color (0 primary, 1 secondary); FS output: render target n */          \
    kBackColor,  /* VS output: back-face color for two-sided lighting */                                               \
    kTexCoord,   /* VS output / FS input: fixed-function texture coordinate set n */                                   \
    kFog,        /* VS output / FS input: fog coordinate in .x */                                                      \
    kPointSize,  /* VS output: .x */                                                                                   \
    kClipDist,   /* VS output: clip distances 4n..4n+3 (enabled ones selected by pipeline state) */                    \
    kFragCoord,  /* FS input: window x, y, z, 1/w */                                                                   \
    kFrontFace,  /* FS input: bool in .x */                                                                            \
    kPointCoord, /* FS input: point sprite coordinate in .xy */                                                        \
    kDepth,      /* FS output: depth in .x */                                                                          \
    kVertexId,   /* VS input: i32 in .x */                                                                             \
    kInstanceId, /* VS input: i32 in .x */                                                                             \
    kLocalId,    /* CS input: u32 invocation in the workgroup in .xyz */                                               \
    kGroupId,    /* CS input: u32 workgroup in .xyz */                                                                 \
    kNumGroups,  /* CS input: u32 workgroup counts in .xyz */                                                          \
    kGlobalId,   /* CS input: u32 group * size + local in .xyz */                                                      \
    kLocalIndex, /* CS input: u32 flattened local invocation in .x */                                                 \
    kPrimitiveId, /* GS / TCS / TES / FS input, GS output: i32 in .x; of the primitive or patch, not per vertex */     \
    kLayer,      /* GS, VS output / FS input: i32 in .x, layer of the render targets */                                  \
    kColor1,     /* FS output: second source colour blended into render target 0 */                                    \
    kInvocationId, /* GS, TCS input: i32 in .x, 0 to gs_invocations - 1 or to patch_vertices - 1 */                    \
    kSampleId,   /* FS input: i32 in .x, sample this invocation shades */                                              \
    kSamplePos,  /* FS input: its position in the pixel in .xy, 0 to 1 along the axes of kFragCoord */                 \
    kSampleMask, /* FS input: u32 in .x, covered samples this invocation shades; FS output: samples to keep */ \
    kViewport,   /* GS, VS output / FS input: i32 in .x, viewport index of the primitive */                         \
    kCullDist,   /* VS, GS output / FS input (linear): cull distances 4n..4n+3, numbered apart from kClipDist; always \
                    active when written: a primitive with one negative or NaN distance at all its vertices is dropped */ \
    kPatch,      /* TCS output / TES input: user varying n of the patch */                                             \
    kTessOuter,  /* TCS output / TES input: outer levels; a patch with one <= 0 or NaN that its domain uses is dropped */ \
    kTessInner,  /* TCS output / TES input: inner levels in .xy */                                                     \
    kTessCoord,  /* TES input: position in the domain in .xyz (u, v, and w = 1 - u - v for triangles, else 0) */       \
    kPatchVertices, /* TCS / TES input: i32 in .x, vertices of the input patch */                                      \
    kHelper      /* FS input: bool in .x, an invocation only for derivatives of its neighbours */
enum class Sem : uint8_t { GPU_SHADER_SEMS };

#define GPU_SHADER_INTERPS kSmooth, kFlat, kNoPerspective
enum class Interp : uint8_t { GPU_SHADER_INTERPS };

struct Io {
    Sem sem = Sem::kGeneric;
    uint8_t index = 0;
    Interp interp = Interp::kSmooth;
    bool centroid = false; // no effect in shaders that run per sample: they interpolate at the sample
    uint8_t mask = kMaskAll; // components read (inputs) or written (outputs)
    bool sample = false;     // FS input: interpolated at the sample
};

struct ConstBuf {
    uint16_t binding = 0; // 0 = default uniform block / push constants
    uint32_t vec4s = 0;   // declared size; constant indices must stay below it
};

struct Sampler {
    uint8_t unit = 0;
    TexTarget target = TexTarget::k2D;
    TexRet ret = TexRet::kFloat;
};

// Storage buffer `binding`, addressed by LdG / StG / AtomG with unit = binding.
struct StorageBuf {
    uint8_t binding = 0;
    bool writes = false;
};

// Image `unit` of LdImg / StImg / AtomImg: one level of a texture, texels converted per its bound format.
struct Image {
    uint8_t unit = 0;
    TexTarget target = TexTarget::k2D; // non-shadow targets
    TexRet ret = TexRet::kFloat;
    bool writes = false;
};

// Temps [first, first + len) addressed with a relative index; out-of-range access reads 0 / is dropped.
struct TempArray {
    uint32_t first = 0, len = 0;
};

// Stages whose inputs are those of the vertices of a primitive or patch
constexpr bool vertex_arrays(Stage s) { return s == Stage::kGeometry || s == Stage::kTessCtrl || s == Stage::kTessEval; }
// Values of the patch in control shader outputs and evaluation shader inputs, all others are per vertex
constexpr bool patch_io(Sem s) { return s == Sem::kPatch || s == Sem::kTessOuter || s == Sem::kTessInner; }
// Inputs of the primitive or patch in those stages
constexpr bool prim_input(Sem s) {
    return s == Sem::kPrimitiveId || s == Sem::kInvocationId || s == Sem::kTessCoord || s == Sem::kPatchVertices || patch_io(s);
}

constexpr bool is_interp(Op op) { return op >= Op::kInterpC && op <= Op::kInterpO; }

// Primitives a geometry shader takes and outputs (points, line strips or triangle strips)
#define GPU_SHADER_GS_PRIMS kPoints, kLines, kLinesAdj, kTriangles, kTrianglesAdj
enum class GsPrim : uint8_t { GPU_SHADER_GS_PRIMS };
constexpr uint32_t kMaxGsVertices = 1024;
constexpr uint32_t kMaxGsInvocations = 32;
constexpr uint32_t kMaxVertexStreams = 4; // others than 0 are for stream output only and consist of points
constexpr uint32_t gs_prim_vertices(GsPrim p) {
    constexpr uint8_t kN[] = {1, 2, 4, 3, 6};
    return kN[static_cast<uint8_t>(p)];
}

// Domain an evaluation shader runs on. The fixed-function tessellator follows the Vulkan 1.0 chapter 21 rules.
#define GPU_SHADER_DOMAINS kTriangles, kQuads, kIsolines
enum class Domain : uint8_t { GPU_SHADER_DOMAINS };
#define GPU_SHADER_SPACINGS kEqual, kFractionalOdd, kFractionalEven
enum class Spacing : uint8_t { GPU_SHADER_SPACINGS };
constexpr uint32_t kMaxPatchVertices = 32;
constexpr uint32_t kMaxTessLevel = 64;
constexpr uint32_t outer_levels(Domain d) { return d == Domain::kTriangles ? 3 : d == Domain::kQuads ? 4 : 2; }

struct Module {
    Stage stage = Stage::kVertex;
    GsPrim gs_in = GsPrim::kPoints, gs_out = GsPrim::kPoints;
    uint16_t gs_max_vertices = 0; // per invocation, later ones are dropped
    uint8_t gs_invocations = 1;   // runs per input primitive, their output is in the order of kInvocationId
    uint8_t patch_vertices = 0;   // TCS: vertices of the output patch, one invocation each
    Domain domain = Domain::kTriangles;  // TES, with the next three
    Spacing spacing = Spacing::kEqual;
    bool ccw = true;         // triangles are counter-clockwise with u to the right and v up
    bool point_mode = false; // points at the vertices instead of triangles or lines
    // FS: depth, stencil and samples count before the shader, whose discard and depth output then do not change them.
    // Without it a shader that stores has them after it
    bool early_depth = false;
    bool color0_all = false;  // FS kColor 0 is written to every bound render target (gl_FragColor)
    uint32_t temps = 0;
    Vec<Io> inputs, outputs;
    Vec<ConstBuf> cbufs;
    Vec<Sampler> samplers;
    Vec<TempArray> arrays;
    Vec<uint32_t> imm; // 4 lanes per immediate vec4
    Vec<Inst> code;
    Vec<StorageBuf> sbufs;
    Vec<Image> images;
    uint32_t local_size[3] = {1, 1, 1}; // CS workgroup size
    uint32_t shared_bytes = 0;          // CS shared memory, LdS / StS / AtomS addresses below it

    // Builder helpers; on allocation failure Module::failed() is set.
    uint32_t temp(uint32_t n = 1) {
        const uint32_t t = temps;
        temps += n;
        return t;
    }
    uint32_t input(Sem sem, uint8_t index = 0, Interp in = Interp::kSmooth, uint8_t mask = kMaskAll);
    uint32_t output(Sem sem, uint8_t index = 0, uint8_t mask = kMaskAll);
    uint32_t imm_u(uint32_t x, uint32_t y, uint32_t z, uint32_t w);
    uint32_t imm_f(float x, float y, float z, float w);
    void cbuf(uint16_t binding, uint32_t vec4s);
    void sampler(uint8_t unit, TexTarget target, TexRet ret = TexRet::kFloat);
    void array(uint32_t first, uint32_t len) { arrays.push({first, len}); }
    void sbuf(uint8_t binding, bool writes);
    void image(uint8_t unit, TexTarget target, TexRet ret, bool writes);
    Inst& emit(Op op, const Dst& d = {}, const Src& a = {}, const Src& b = {}, const Src& c = {});
    bool failed() const;
    bool copy_header(const Module& m); // everything but the code
};

// Vertex streams a geometry shader emits to: the highest one + 1
uint32_t vertex_streams(const Module& m);

// Fragment shaders that have to run once per sample whatever the state: gl_SampleID, gl_SamplePosition, sample inputs
bool per_sample(const Module& m);

// Operations on doubles the module uses, double_bit() of each
constexpr uint32_t double_bit(Op op) { return 1u << (static_cast<uint32_t>(op) - static_cast<uint32_t>(Op::kDAdd)); }
static_assert(static_cast<uint32_t>(Op::kD2U) - static_cast<uint32_t>(Op::kDAdd) < 32);
uint32_t double_ops(const Module& m);

// Operand helpers
inline Src rsrc(uint32_t r, uint8_t s = kSwzId) { return {File::kTemp, s, false, false, 0, 0, r, kNoRel}; }
inline Src isrc(uint32_t i, uint8_t s = kSwzId) { return {File::kInput, s, false, false, 0, 0, i, kNoRel}; }
inline Src gsrc(uint32_t vertex, uint32_t i, uint8_t s = kSwzId) { return {File::kInput, s, false, false, static_cast<uint16_t>(vertex), 0, i, kNoRel}; }
inline Src vosrc(uint32_t vertex, uint32_t o, uint8_t s = kSwzId) { return {File::kOutput, s, false, false, static_cast<uint16_t>(vertex), 0, o, kNoRel}; }
inline Src csrc(uint16_t buf, uint32_t i, uint8_t s = kSwzId) { return {File::kConst, s, false, false, buf, 0, i, kNoRel}; }
inline Src msrc(uint32_t i, uint8_t s = kSwzId) { return {File::kImm, s, false, false, 0, 0, i, kNoRel}; }
inline Src neg(Src s) { s.neg = !s.neg; return s; }
inline Src abs(Src s) { s.abs = true, s.neg = false; return s; }
inline Src swizzled(Src s, uint8_t sw) {
    s.swizzle = swz(swz_comp(s.swizzle, swz_comp(sw, 0)), swz_comp(s.swizzle, swz_comp(sw, 1)),
                    swz_comp(s.swizzle, swz_comp(sw, 2)), swz_comp(s.swizzle, swz_comp(sw, 3)));
    return s;
}
inline Dst rdst(uint32_t r, uint8_t m = kMaskAll) { return {File::kTemp, m, false, 0, r, kNoRel}; }
inline Dst odst(uint32_t o, uint8_t m = kMaskAll) { return {File::kOutput, m, false, 0, o, kNoRel}; }

// Structural validation (operand files, indices, sizes, control flow nesting, stage rules).
// Required for any module received from an untrusted client before compiling or running it.
bool validate(const Module& m, const char** err = nullptr);

// Copy of in with the coordinates of texture ops on units whose clamp[unit] bits are set (bit 0 s, 1 t, 2 r)
// clamped to [0, 1], or [0, size] for rectangles: GL_CLAMP for hardware that only clamps to the border.
bool clamp_tex_coords(const Module& in, const uint8_t* clamp, uint32_t units, Module& out);
// Geometry shader with gs_invocations > 1 for backends without GS instancing: the body runs once per invocation
// in one thread, kInvocationId reads the loop counter, EndPrim separates the runs. Error text, or nullptr.
const char* lower_gs_invocations(const Module& in, Module& out);
// Control shader for draws without one: passes the vertices of the patch on to evaluation shader tes, with the
// levels of constant buffer 0: outer in vec4 0, inner in vec4 1. Error text, or nullptr.
const char* passthrough_control(const Module& tes, uint32_t patch_vertices, Module& out);

// Whether the module uses TG4 or LODQ, which lower_gather_lodq() replaces for backends without them
bool has_gather_lodq(const Module& m);
// Whether the module filters cube maps (TEX, TXB, TXL, TXD on float kCube / kShadowCube), which
// lower_gather_lodq() with seam_unit makes seamless for backends without seamless cube filtering
bool has_cube_filtering(const Module& m);
// Copy of in with TG4 on unit u as four samples on unit gather_unit[u] at the centres of the
// footprint texels: the driver binds u's texture there with a nearest filtering, non-mipmapped copy of u's
// sampler, so wrap, border and compare apply per texel. LODQ is computed from the coordinate derivatives
// with unit n's sampler parameters from constant buffer lod_binding, filled by the driver with
// pipe::lodq_params(): vec4 5n = (mipmap mode 0 none / 1 nearest / 2 linear, bias, min lod, max lod),
// vec4 5n + 1 = (last level relative to the base, seamless, magnification linear, minification linear).
// gather_unit covers every unit TG4 uses. With seam_unit, cube map filtering on unit u is seamless while
// vec4 5n + 1 .y is set: the filter footprint's texels are fetched on unit seam_unit[u] (k2DArray, bound to
// u's faces with pipe::seam_texture()) and for kShadowCube compared in the shader with
// vec4 5n + 2 = (result for ref < texel, ref == texel, ref > texel, clamp ref to [0, 1]), giving r A + B with
// A = vec4 5n + 3, B = vec4 5n + 4 (the texture swizzle of (r, 0, 0, 1)). kKeepLodq as the binding leaves LODQ alone.
constexpr uint16_t kKeepLodq = 0xffff;
bool lower_gather_lodq(const Module& in, const uint8_t* gather_unit, uint16_t lod_binding, Module& out,
                       const uint8_t* seam_unit = nullptr);
constexpr uint32_t kLodqVec4sPerUnit = 5;

// Copy of in where only the operations of native (double_bit() of each) are left of those on doubles. With native DAdd
// and DMul the others become these, comparisons and conversions: division and roots are Newton steps within 2.5 ulp.
// Without them all is 32-bit integer and float operations, where add, mul, fma, division and root round correctly.
// Denormals become 0, also in quotients and roots of the first case. in_turn puts the large ones of the second case in a
// loop over both doubles: less code where each component takes an instruction of its own, but more of it is executed.
// Every value has a temp of its own, compact_temps() packs them.
bool lower_doubles(const Module& in, uint32_t native, Module& out, bool in_turn = false);

// Drops writes to temps nobody reads and packs the temps by live range: arrays first (overlapping ones share
// storage), then a linear scan over the rest. var_class[t] != 0 marks temps assigned more than once; without
// it the pass derives that from the code (several writes, or a write that does not enclose every read).
bool compact_temps(Module& m, const Vec<uint8_t>* var_class = nullptr, const char** err = nullptr);

// Native-endian wire format for the same-host client/server IPC; deserialize() validates.
bool serialize(const Module& m, Vec<uint8_t>& out);
bool deserialize(const uint8_t* p, size_t n, Module& m, const char** err = nullptr);

// Wire format version: derived from the text of every serialized enum (names, order, op sources and classes),
// so inserting, reordering or renaming any of them changes it without a manual bump. kWireLayout is the
// record layout of serialize() and must change with it. Clients and gpu-srv built apart refuse each other.
constexpr uint32_t kWireLayout = 8; // 8: Inst::exact in bit 1 of the dst.sat byte
constexpr uint32_t wire_hash(const char* s, uint32_t h) {
    for (; *s; ++s) h = (h ^ static_cast<uint8_t>(*s)) * 16777619u; // FNV-1a
    return (h ^ 0x2cu) * 16777619u;
}
#define GPU_SHADER_STR(...) #__VA_ARGS__
#define GPU_SHADER_XSTR(...) GPU_SHADER_STR(__VA_ARGS__)
#define GPU_SHADER_OP_TEXT(n, s, c) n s c;
constexpr uint32_t wire_version(uint32_t layout) {
    return wire_hash(GPU_SHADER_XSTR(GPU_SHADER_OPS(GPU_SHADER_OP_TEXT)),
              wire_hash(GPU_SHADER_XSTR(GPU_SHADER_TEX_TARGETS),
                        wire_hash(GPU_SHADER_XSTR(GPU_SHADER_SEMS),
                                  wire_hash(GPU_SHADER_XSTR(GPU_SHADER_FILES),
                                            wire_hash(GPU_SHADER_XSTR(GPU_SHADER_INTERPS),
                                                      wire_hash(GPU_SHADER_XSTR(GPU_SHADER_TEX_RETS),
                                                                wire_hash(GPU_SHADER_XSTR(GPU_SHADER_STAGES),
                                                                          wire_hash(GPU_SHADER_XSTR(GPU_SHADER_GS_PRIMS),
                                                                          wire_hash(GPU_SHADER_XSTR(GPU_SHADER_ATOMS),
                                                                          wire_hash(GPU_SHADER_XSTR(GPU_SHADER_DOMAINS),
                                                                          wire_hash(GPU_SHADER_XSTR(GPU_SHADER_SPACINGS),
                                                                                    2166136261u ^ layout)))))))))));
}
constexpr uint32_t kWireVersion = wire_version(kWireLayout);
constexpr uint32_t kWireVersionPrev = wire_version(7); // records of layout 7 (exact false) still deserialize
#undef GPU_SHADER_OP_TEXT

// Human-readable listing for debugging; returns bytes written excluding NUL (truncates).
size_t dump(const Module& m, char* out, size_t cap);

} // namespace gpu::shader
