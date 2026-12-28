// AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI / GFX9 wave64) shader IR compiler internal definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/amd-gcn/gcn_internal.h"

namespace fb::gcn::cg {

namespace S = gpu::shader;
using gpu::Vec;

constexpr uint32_t kMaxPipeCbufs = gpu::pipe::kMaxCbufs; // V#s in the stage's table (si_set_constant_buffer slots)
constexpr uint32_t kNone = 0xffffffffu;

// Hardware operand codes
constexpr uint32_t kVcc = 106u, kM0 = 124u, kExec = 126u, kLitCode = 255u;
constexpr uint32_t kInl0 = 128u, kInlF1 = 242u;
// Inline integer constant operand for -16..64
constexpr uint32_t inline_int(int32_t v) { return static_cast<uint32_t>(v >= 0 ? 128 + v : 192 - v); }

inline uint32_t f32_bits(float f) {
    uint32_t u = 0;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

// Inline constant code of a 32-bit value, kNone when it needs a literal
inline uint32_t inline_code(uint32_t b) {
    const int32_t i = static_cast<int32_t>(b);
    if (i >= 0 && i <= 64) return 128u + b;
    if (i >= -16 && i <= -1) return static_cast<uint32_t>(192 - i);
    switch (b) {
        case 0x3F000000u: return 240u;
        case 0xBF000000u: return 241u;
        case 0x3F800000u: return 242u;
        case 0xBF800000u: return 243u;
        case 0x40000000u: return 244u;
        case 0xC0000000u: return 245u;
        case 0x40800000u: return 246u;
        case 0xC0800000u: return 247u;
        default:          return kNone;
    }
}

// Texture target address layout: coordinates, then the s0 components of the array layer and the shadow reference
// (kRefS1: s1.y of kShadowCubeArray), as gpu::sw target_info reads them
constexpr int8_t kNoComp = -1, kRefS1 = 4;
struct TexGeom {
    uint8_t dims = 0; // coordinates; cube maps take a direction
    int8_t layer = kNoComp, ref = kNoComp;
    bool cube = false, ok = false;
    bool rect = false; // unnormalized coordinates (MIMG UNRM)
    bool da() const { return layer != kNoComp || cube; } // MIMG DA: array and cube addresses
};
// Multisampled targets only for TXF and TXS (ms)
inline TexGeom tex_geom(S::TexTarget t, bool ms = false) {
    if (S::is_ms(t) && !ms) return {};
    switch (t) {
        case S::TexTarget::k1D:
        case S::TexTarget::kBuffer:          return {1u, kNoComp, kNoComp, false, true}; // texel buffers as 1D
        case S::TexTarget::k2D:              return {2u, kNoComp, kNoComp, false, true};
        case S::TexTarget::k3D:              return {3u, kNoComp, kNoComp, false, true};
        case S::TexTarget::kCube:            return {3u, kNoComp, kNoComp, true, true};
        case S::TexTarget::k1DArray:         return {1u, 1, kNoComp, false, true};
        case S::TexTarget::k2DArray:         return {2u, 2, kNoComp, false, true};
        case S::TexTarget::kCubeArray:       return {3u, 3, kNoComp, true, true};
        case S::TexTarget::kShadow1D:        return {1u, kNoComp, 1, false, true};
        case S::TexTarget::kShadow2D:        return {2u, kNoComp, 2, false, true};
        case S::TexTarget::kShadowCube:      return {3u, kNoComp, 3, true, true};
        case S::TexTarget::kShadow2DArray:   return {2u, 2, 3, false, true};
        case S::TexTarget::kShadow1DArray:   return {1u, 1, 2, false, true};
        case S::TexTarget::kShadowCubeArray: return {3u, 3, kRefS1, true, true};
        case S::TexTarget::kRect:            return {2u, kNoComp, kNoComp, false, true, true};
        case S::TexTarget::kShadowRect:      return {2u, kNoComp, 2, false, true, true};
        case S::TexTarget::k2DMS:            return {2u, kNoComp, kNoComp, false, true};
        case S::TexTarget::k2DMSArray:       return {2u, 2, kNoComp, false, true};
        default:                             return {};
    }
}

// --- VALU opcodes (aco_opcodes.py): short encoding and generation, VOP3 opcodes follow from it ---
enum VFmt : uint8_t { kV1, kV2, kVC, kV3 };
enum : uint8_t { kComm = 1, kCarry = 2, kLitK = 4, kViV3 = 8 }; // kViV3: VOP3-only on GFX8 (vi = VOP3 opcode)
struct VDesc {
    uint16_t si, vi;
    VFmt fmt;
    uint8_t fl;
};
enum class VOp : uint8_t {
    kMov, kCvtF32I32, kCvtF32U32, kCvtU32F32, kCvtI32F32, kFract, kTrunc, kCeil, kRndne, kFloor, kExp, kLog, kRcp,
    kRsq, kSqrt, kSin, kCos, kNot,
    kCndmask, kAddF, kSubF, kSubrevF, kMulF, kMinF, kMaxF, kMinI, kMaxI, kMinU, kMaxU, kLshrrev, kAshrrev, kLshlrev,
    kAnd, kOr, kXor, kMadmk, kMadak, kAddI, kSubI, kSubrevI, kPkrtz, kPknormI16, kPknormU16, kPkU16U32, kPkI16I32,
    kCmpLtF, kCmpEqF, kCmpLeF, kCmpGtF, kCmpNeqF, kCmpGeF,
    kCmpLtI, kCmpEqI, kCmpLeI, kCmpGtI, kCmpNeI, kCmpGeI,
    kCmpLtU, kCmpEqU, kCmpLeU, kCmpGtU, kCmpNeU, kCmpGeU,
    kMadF, kMulLoU, kMulHiU, kBfeU, kCubeid, kCubesc, kCubetc, kCubema,
    kMbcntLo, kMbcntHi,
    // doubles: operands and results are VGPR pairs
    kCvtI32F64, kCvtF64I32, kCvtF32F64, kCvtF64F32, kCvtU32F64, kCvtF64U32, kTruncF64, kCeilF64, kRndneF64, kFloorF64,
    kCmpLtF64, kCmpEqF64, kCmpGeF64, kCmpNeqF64, kFmaF64, kAddF64, kMulF64, kMinF64, kMaxF64,
};
constexpr VDesc kVOps[] = {
    {0x01, 0x01, kV1, 0}, {0x05, 0x05, kV1, 0}, {0x06, 0x06, kV1, 0}, {0x07, 0x07, kV1, 0}, {0x08, 0x08, kV1, 0},
    {0x20, 0x1B, kV1, 0}, {0x21, 0x1C, kV1, 0}, {0x22, 0x1D, kV1, 0}, {0x23, 0x1E, kV1, 0}, {0x24, 0x1F, kV1, 0},
    {0x25, 0x20, kV1, 0}, {0x27, 0x21, kV1, 0}, {0x2A, 0x22, kV1, 0}, {0x2E, 0x24, kV1, 0}, {0x33, 0x27, kV1, 0},
    {0x35, 0x29, kV1, 0}, {0x36, 0x2A, kV1, 0}, {0x37, 0x2B, kV1, 0},
    {0x00, 0x00, kV2, 0}, {0x03, 0x01, kV2, kComm}, {0x04, 0x02, kV2, 0}, {0x05, 0x03, kV2, 0},
    {0x08, 0x05, kV2, kComm}, {0x0F, 0x0A, kV2, kComm}, {0x10, 0x0B, kV2, kComm}, {0x11, 0x0C, kV2, kComm},
    {0x12, 0x0D, kV2, kComm}, {0x13, 0x0E, kV2, kComm}, {0x14, 0x0F, kV2, kComm}, {0x16, 0x10, kV2, 0},
    {0x18, 0x11, kV2, 0}, {0x1A, 0x12, kV2, 0}, {0x1B, 0x13, kV2, kComm}, {0x1C, 0x14, kV2, kComm},
    {0x1D, 0x15, kV2, kComm}, {0x20, 0x17, kV2, kLitK}, {0x21, 0x18, kV2, kLitK}, {0x25, 0x19, kV2, kComm | kCarry},
    {0x26, 0x1A, kV2, kCarry}, {0x27, 0x1B, kV2, kCarry}, {0x2F, 0x296, kV2, kViV3},
    {0x2D, 0x294, kV2, kViV3}, {0x2E, 0x295, kV2, kViV3}, {0x30, 0x297, kV2, kViV3}, {0x31, 0x298, kV2, kViV3},
    {0x01, 0x41, kVC, 0}, {0x02, 0x42, kVC, kComm}, {0x03, 0x43, kVC, 0}, {0x04, 0x44, kVC, 0},
    {0x0D, 0x4D, kVC, kComm}, {0x06, 0x46, kVC, 0},
    {0x81, 0xC1, kVC, 0}, {0x82, 0xC2, kVC, kComm}, {0x83, 0xC3, kVC, 0}, {0x84, 0xC4, kVC, 0},
    {0x85, 0xC5, kVC, kComm}, {0x86, 0xC6, kVC, 0},
    {0xC1, 0xC9, kVC, 0}, {0xC2, 0xCA, kVC, kComm}, {0xC3, 0xCB, kVC, 0}, {0xC4, 0xCC, kVC, 0},
    {0xC5, 0xCD, kVC, kComm}, {0xC6, 0xCE, kVC, 0},
    {0x141, 0x1C1, kV3, 0}, {0x169, 0x285, kV3, 0}, {0x16A, 0x286, kV3, 0}, {0x148, 0x1C8, kV3, 0},
    {0x144, 0x1C4, kV3, 0}, {0x145, 0x1C5, kV3, 0}, {0x146, 0x1C6, kV3, 0}, {0x147, 0x1C7, kV3, 0},
    {0x23, 0x28C, kV2, kViV3}, {0x24, 0x28D, kV2, kViV3},
    {0x03, 0x03, kV1, 0}, {0x04, 0x04, kV1, 0}, {0x0F, 0x0F, kV1, 0}, {0x10, 0x10, kV1, 0}, {0x15, 0x15, kV1, 0},
    {0x16, 0x16, kV1, 0}, {0x17, 0x17, kV1, 0}, {0x18, 0x18, kV1, 0}, {0x19, 0x19, kV1, 0}, {0x1A, 0x1A, kV1, 0},
    {0x21, 0x61, kVC, 0}, {0x22, 0x62, kVC, kComm}, {0x26, 0x66, kVC, 0}, {0x2D, 0x6D, kVC, kComm},
    {0x14C, 0x1CC, kV3, 0}, {0x164, 0x280, kV3, 0}, {0x165, 0x281, kV3, 0}, {0x166, 0x282, kV3, 0}, {0x167, 0x283, kV3, 0},
};
inline const VDesc& vdesc(VOp op) { return kVOps[static_cast<uint8_t>(op)]; }

// Compare with swapped operands (lt <-> gt, le <-> ge)
inline VOp swap_cmp(VOp op) {
    switch (op) {
        case VOp::kCmpLtF: return VOp::kCmpGtF;
        case VOp::kCmpGtF: return VOp::kCmpLtF;
        case VOp::kCmpLeF: return VOp::kCmpGeF;
        case VOp::kCmpGeF: return VOp::kCmpLeF;
        case VOp::kCmpLtI: return VOp::kCmpGtI;
        case VOp::kCmpGtI: return VOp::kCmpLtI;
        case VOp::kCmpLeI: return VOp::kCmpGeI;
        case VOp::kCmpGeI: return VOp::kCmpLeI;
        case VOp::kCmpLtU: return VOp::kCmpGtU;
        case VOp::kCmpGtU: return VOp::kCmpLtU;
        case VOp::kCmpLeU: return VOp::kCmpGeU;
        case VOp::kCmpGeU: return VOp::kCmpLeU;
        default:           return op;
    }
}

// SALU opcodes for SI/CIK and VI
struct SOp {
    uint8_t si, vi;
};
constexpr SOp kSMovB32{3, 0}, kSMovB64{4, 1}, kSWqmB64{10, 7}, kSGetpc{0x1F, 0x1C}, kSSetpc{0x20, 0x1D};
constexpr SOp kSAddU32{0, 0}, kSAddcU32{4, 4}, kSMulI32{0x26, 0x24}, kSLshlB32{0x1E, 0x1C};
constexpr SOp kSAndB64{15, 13}, kSOrB64{17, 15}, kSXorB64{19, 17}, kSAndn2B64{21, 19};
// SOPP
constexpr uint16_t kPEnd = 1, kPBranch = 2, kPExecz = 8, kPExecnz = 9, kPBarrier = 10, kPWait = 12;
constexpr uint16_t kPNop = 0, kPSendmsg = 16;
// s_sendmsg GS (2) with EMIT (2 << 4) / CUT (1 << 4) of stream 0, GS_DONE (3); M0 holds the GS wave id
constexpr uint16_t kMsgGsEmit = 0x22u, kMsgGsCut = 0x12u, kMsgGsDone = 0x03u;
// SMRD: s_load_dword{,x2,x4,x8}, s_buffer_load_dword{,x2,x4}
constexpr uint16_t kSmLoad2 = 1, kSmLoad4 = 2, kSmLoad8 = 3, kSmBuf4 = 10;
// MUBUF: buffer_load_format_xyzw, buffer_load_dword(x4), buffer_store_dword
constexpr SOp kBufLoadFmt1{0, 0}, kBufLoadFmt4{3, 3}, kBufStoreFmt4{7, 7}, kBufLoad1{0x0C, 0x14}, kBufLoad4{0x0E, 0x17}, kBufStore1{0x1C, 0x1C};
// buffer_atomic_* in AtomOp order (add, smin, smax, umin, umax, and, or, xor, swap, cmpswap)
constexpr SOp kBufAtom[] = {{0x32, 0x42}, {0x35, 0x44}, {0x37, 0x46}, {0x36, 0x45}, {0x38, 0x47},
                            {0x39, 0x48}, {0x3A, 0x49}, {0x3B, 0x4A}, {0x30, 0x40}, {0x31, 0x41}};
// MIMG: image_load, image_store, image_atomic_* in AtomOp order
constexpr uint16_t kImgLoad = 0x00, kImgStore = 0x08;
constexpr SOp kImgAtom[] = {{0x11, 0x12}, {0x14, 0x14}, {0x16, 0x16}, {0x15, 0x15}, {0x17, 0x17},
                            {0x18, 0x18}, {0x19, 0x19}, {0x1A, 0x1A}, {0x0F, 0x10}, {0x10, 0x11}};
// DS (same numbers on GFX6-8 except ds_swizzle_b32): ds_read_b32, ds_write_b32, then ds_*_rtn_b32 in AtomOp order
constexpr uint16_t kDsRead = 0x36, kDsWrite = 0x0D;
constexpr uint16_t kDsAtom[] = {0x20, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2D, 0x30};

// --- Machine IR ---
enum class Rc : uint8_t { kV, kS };
enum : uint8_t { kRegSpill = 1, kRegRemat = 2, kRegDemote = 4, kRegWhole = 8 };
struct VReg {
    Rc rc = Rc::kV;
    uint8_t size = 1, align = 1, flags = 0;
    int32_t fixed = -1;    // precolored hardware register
    uint32_t remat = kNone; // kRegRemat: index of the loading instruction in Cg::remat
};

constexpr uint8_t kAbs = 1, kNeg = 2;
struct Opd {
    enum Kind : uint8_t { kNo, kReg, kHw, kLit };
    Kind k = kNo;
    uint8_t off = 0;  // register within a multi-register vreg
    uint8_t mods = 0; // VALU float source modifiers
    uint32_t v = 0;   // vreg, hardware operand code or literal bits
};
inline Opd R(uint32_t v, uint8_t off = 0) { return {Opd::kReg, off, 0, v}; }
inline Opd H(uint32_t code) { return {Opd::kHw, 0, 0, code}; }
inline Opd L(uint32_t bits) { return {Opd::kLit, 0, 0, bits}; }
inline bool same(const Opd& a, const Opd& b) { return a.k == b.k && a.v == b.v && a.off == b.off; }

enum class Mk : uint8_t { kValu, kSop1, kSop2, kSopp, kSmrd, kMubuf, kMimg, kExp, kDs, kIntrp, kCopy, kReadlane,
                          kWritelane, kBranch, kLabel };
enum : uint16_t {
    kFClamp = 1, kFDefReads = 2, kFEarly = 4, kFIdxen = 8, kFOffen = 16, kFDa = 32, kFUnorm = 64, kFDone = 128,
    kFVm = 256, kFCompr = 512, kFStore = 1024, kFAtom = 2048, // kFAtom: MUBUF atomic returning the old value (GLC)
    kFGlc = 4096, // MUBUF store through L2 (stream output, as radeonsi's non-temporal stores)
    kFSlc = 8192, // MUBUF streaming (ESGS / GSVS rings)
};
inline uint16_t mimg_fl(const TexGeom& g) { return static_cast<uint16_t>((g.da() ? kFDa : 0) | (g.rect ? kFUnorm : 0)); }
struct MInst {
    Mk k = Mk::kValu;
    uint16_t op = 0;
    uint16_t fl = 0;
    Opd d;
    Opd s[4];
    uint32_t a = 0, b = 0;
};

struct Edge {
    uint32_t from, to;
};

struct LoopFrame {
    uint32_t saved, active, cont; // S2 masks
    uint32_t header_blk, header_label, exit_label;
    uint32_t brk_first; // first index of this loop's break blocks in Cg::brk
};
struct IfFrame {
    uint32_t save;
    uint32_t head_blk; // block ending in the IF
    uint32_t then_end; // last block of the THEN part (kNone until ELSE)
    bool has_else;
};

// Scratch-backed temp array
struct ScrArray {
    uint32_t first, len, base; // IR temps, per-lane byte offset
};

struct Cg {
    GcnGen gen;
    const S::Module& ir;
    GcnPipeShader& meta;
    GcnCgOpts opts;
    bool vs, cs, fs, gs, tcs, tes;
    bool ok = true;

    Vec<VReg> regs;
    Vec<MInst> code;
    Vec<uint32_t> blk_start;
    Vec<Edge> edges;
    Vec<uint32_t> label_blk; // label -> block
    Vec<MInst> remat;

    // IR registers
    Vec<uint32_t> temp_vr, in_vr, out_vr; // 4 per register, kNone until used
    Vec<uint8_t> uniform;                 // per temp component: lives in an SGPR
    Vec<int32_t> temp_arr;                // temp -> scratch array index or -1
    Vec<ScrArray> arrays;
    uint32_t scratch_lane = 0; // bytes per lane used by arrays (and the dummy vec4)
    uint32_t dummy_off = 0;

    // Fixed and whole-program registers
    uint32_t r_tab = kNone, r_cb = kNone, r_vtab = kNone, r_base_inst = kNone, r_prim = kNone, r_wave_off = kNone;
    uint32_t r_vsprim = kNone;
    uint32_t r_scr = kNone; // scratch V#
    uint32_t r_sbuf = kNone, r_ngrp = kNone, r_img = kNone; // CS storage buffer table, workgroup counts, images
    uint32_t r_live = kNone, r_run = kNone;
    // GS: gs2vs offset, wave id, ESGS and GSVS V#s, emitted vertex count, ESGS slot of each input (-1: primitive)
    uint32_t r_gs2vs = kNone, r_wave = kNone, r_esgs = kNone, r_sid = kNone; // r_sid: copy shader's stream
    uint32_t r_gsvs[S::kMaxVertexStreams] = {kNone, kNone, kNone, kNone}, r_cnt[S::kMaxVertexStreams] = {kNone, kNone, kNone, kNone};
    Vec<int32_t> gs_slot;
    // Tessellation: the layout SGPRs (HS s6, TES s6), offchip and TF offsets and V#s, the patch relative to the
    // workgroup, the invocation; HS: LDS address of the patch's inputs and outputs, of the invocation's output vertex;
    // TES: rel patch * output vertices * 16. Per input the LDS or offchip slot, per HS output its LDS slot (-1: none)
    uint32_t r_lay = kNone, r_oc = kNone, r_tf = kNone, r_off = kNone, r_rp = kNone, r_inv = kNone;
    uint32_t r_inb = kNone, r_ob = kNone, r_ovb = kNone, r_pvb = kNone;
    Vec<int32_t> tess_slot, out_lds;
    uint32_t in_stride = 0, out_vstride = 0, out_patch_off = 0;
    // FS: parameter of each input (-1: none), copies of the barycentrics (i, j) of each kind (perspective, linear)
    // and location (sample, center, centroid), the FragCoord.y scale, FRONT_FACE (two-sided colours; a float,
    // positive on front faces with FRONT_FACE_ALL_BITS 0, as ACO compares it)
    Vec<int32_t> in_param;
    uint32_t ij[2][3][2];
    uint32_t r_yscale = kNone, r_face = kNone;
    uint32_t cb_desc[kMaxPipeCbufs];
    uint32_t sb_desc[gpu::pipe::kMaxStorageBufs];
    uint32_t im_desc[kGcnMaxImages], im_geo[kGcnMaxImages];
    uint32_t prologue_end = 0; // instructions before it run before any IR code

    Vec<IfFrame> ifs;
    Vec<LoopFrame> loops;
    Vec<uint32_t> brk;  // blocks ending in BREAK, per open loop from LoopFrame::brk_first
    Vec<uint32_t> cont; // blocks ending in CONT
    Vec<uint32_t> cont_first;
    Vec<uint32_t> rets; // blocks ending in RET
    bool has_kill_or_ret = false;

    // Per IR instruction caches
    struct CacheEnt {
        uint8_t kind; // 0 cbuf S, 1 cbuf rel V, 2 scratch array, 3 GS input (buf = vertex)
        uint16_t buf;
        uint32_t index, rel;
        uint8_t rel_comp;
        uint32_t vr;
        uint8_t mask; // scratch: loaded components
    };
    Vec<CacheEnt> cache;
    Vec<uint32_t> src_regs; // vregs read by the current instruction

    Cg(GcnGen g, const S::Module& m, GcnPipeShader& mt, GcnCgOpts o)
        : gen(g), ir(m), meta(mt), opts(o), vs(m.stage == S::Stage::kVertex), cs(m.stage == S::Stage::kCompute),
          fs(m.stage == S::Stage::kFragment), gs(m.stage == S::Stage::kGeometry), tcs(m.stage == S::Stage::kTessCtrl),
          tes(m.stage == S::Stage::kTessEval) {
        for (uint32_t& c : cb_desc) c = kNone;
        for (uint32_t& c : sb_desc) c = kNone;
        for (uint32_t& c : im_desc) c = kNone;
        for (uint32_t& c : im_geo) c = kNone;
    }

    bool vi() const { return gen >= GcnGen::kVi; }
    uint16_t sop(SOp o) const { return vi() ? o.vi : o.si; }

    uint32_t vreg(Rc rc, uint8_t size = 1, uint8_t align = 1, uint8_t flags = 0) {
        VReg r;
        r.rc = rc, r.size = size, r.align = align, r.flags = flags;
        if (!regs.push(r)) ok = false;
        return static_cast<uint32_t>(regs.size() - 1);
    }
    uint32_t fixed(Rc rc, uint32_t phys, uint8_t size = 1) {
        const uint32_t v = vreg(rc, size, 1, 0);
        if (ok) regs[v].fixed = static_cast<int32_t>(phys);
        return v;
    }
    Opd tv() { return R(vreg(Rc::kV)); }
    Opd ts() { return R(vreg(Rc::kS)); }
    Rc rc_of(const Opd& o) const { return regs[o.v].rc; }
    bool is_v(const Opd& o) const { return o.k == Opd::kReg && rc_of(o) == Rc::kV; }

    MInst& put(const MInst& m) {
        if (!code.push(m)) ok = false;
        return code.back();
    }

    // --- blocks and labels ---
    uint32_t cur_blk() const { return static_cast<uint32_t>(blk_start.size() - 1); }
    uint32_t new_block() {
        if (!blk_start.push(static_cast<uint32_t>(code.size()))) ok = false;
        return cur_blk();
    }
    void edge(uint32_t f, uint32_t t) {
        if (!edges.push({f, t})) ok = false;
    }
    uint32_t new_label() {
        if (!label_blk.push(kNone)) ok = false;
        return static_cast<uint32_t>(label_blk.size() - 1);
    }
    void place_label(uint32_t l) {
        label_blk[l] = cur_blk();
        MInst m;
        m.k = Mk::kLabel, m.a = l;
        put(m);
    }
    void branch(uint16_t op, uint32_t l) {
        MInst m;
        m.k = Mk::kBranch, m.op = op, m.a = l;
        put(m);
    }

    // --- instruction builders ---
    void sopp(uint16_t op, uint32_t imm = 0) {
        MInst m;
        m.k = Mk::kSopp, m.op = op, m.a = imm;
        put(m);
    }
    void wait_vm() { sopp(kPWait, 0x0F70u); }  // vmcnt(0)
    void wait_lgkm() { sopp(kPWait, 0x007Fu); } // lgkmcnt(0)
    void sop1(SOp op, Opd d, Opd s0) {
        MInst m;
        m.k = Mk::kSop1, m.op = sop(op), m.d = d, m.s[0] = s0;
        put(m);
    }
    void sop2(SOp op, Opd d, Opd s0, Opd s1) {
        MInst m;
        m.k = Mk::kSop2, m.op = sop(op), m.d = d, m.s[0] = s0, m.s[1] = s1;
        put(m);
    }
    void copy(Opd d, Opd s) {
        MInst m;
        m.k = Mk::kCopy, m.d = d, m.s[0] = s;
        put(m);
    }
    // SMRD/SMEM load of size dwords at byte offset off from the S pair base
    Opd smrd(uint16_t op, Opd base, uint32_t off, uint8_t size) {
        const Opd d = R(vreg(Rc::kS, size, size >= 4 ? 4 : size));
        MInst m;
        m.k = Mk::kSmrd, m.op = op, m.d = d, m.s[0] = base, m.a = off;
        if (!vi() && ((off & 3u) || off / 4u > 255u)) { // SI/CIK immediate: 8-bit dword offset
            const Opd so = ts();
            copy(so, L(off));
            m.s[1] = so, m.a = 0;
        }
        put(m);
        return d;
    }
    void mubuf(SOp op, Opd data, Opd vaddr, Opd rsrc, Opd soff, uint32_t off, uint16_t fl) {
        MInst m;
        m.k = Mk::kMubuf, m.op = sop(op), m.fl = fl, m.a = off;
        if (fl & kFStore) m.s[0] = data;
        else m.d = data, m.fl |= kFEarly;
        m.s[1] = vaddr, m.s[2] = rsrc, m.s[3] = soff;
        put(m);
    }

    // VALU with operand legalization: VOP2/VOPC src1 is a VGPR, VOP3 takes no literal, at most one SGPR or literal
    // reaches the constant bus (GFX6-8), VCC of the 32-bit v_cndmask counts as one
    void valu(VOp op, Opd d, Opd s0, Opd s1 = {}, Opd s2 = {}, bool clamp = false, uint32_t k = 0) {
        const VDesc& v = vdesc(op);
        Opd s[3] = {s0, s1, s2};
        const uint8_t ns = v.fmt == kV1 ? 1 : (v.fmt == kV3 || op == VOp::kCndmask) ? 3 : 2;
        const bool vop2like = v.fmt == kV2 || v.fmt == kVC;
        auto mods = [&]() { return (s[0].mods | s[1].mods | s[2].mods) != 0; };
        if (vop2like && !is_v(s[1]) && is_v(s[0]) && (v.fl & kComm || v.fmt == kVC) && !(v.fl & kLitK)) {
            const Opd t = s[0];
            s[0] = s[1], s[1] = t;
            if (v.fmt == kVC) op = swap_cmp(op);
        }
        bool vop3 = v.fmt == kV3 || clamp || mods() || (v.fmt == kVC && !(d.k == Opd::kHw && d.v == kVcc)) ||
                    (op == VOp::kCndmask && !(s[2].k == Opd::kHw && s[2].v == kVcc)) ||
                    (vi() && (v.fl & kViV3));
        if (vop2like && !is_v(s[1])) {
            if (v.fl & (kCarry | kLitK)) {
                const Opd t = tv();
                valu(VOp::kMov, t, s[1]);
                s[1] = t;
            } else {
                vop3 = true;
            }
        }
        if ((v.fl & kCarry) && vop3) { ok = false; return; } // VOP3b is not used
        // Constant bus
        Opd bus[3];
        uint32_t nbus = 0;
        if (op == VOp::kCndmask) bus[nbus++] = vop3 ? s[2] : H(kVcc); // the mask stays an SGPR pair
        if (v.fl & kLitK) bus[nbus++] = L(k);
        for (uint8_t i = 0; i < ns; ++i) {
            if (op == VOp::kCndmask && i == 2) break;
            Opd& o = s[i];
            bool cb = false;
            if (o.k == Opd::kLit && inline_code(o.v) == kNone) cb = true;
            else if ((o.k == Opd::kReg && rc_of(o) == Rc::kS) || (o.k == Opd::kHw && o.v < 128u)) cb = true;
            if (!cb) continue;
            bool dup = false;
            for (uint32_t j = 0; j < nbus; ++j) dup |= same(bus[j], o) && o.k != Opd::kLit;
            if (dup) continue;
            if ((vop3 && o.k == Opd::kLit) || nbus >= 1u) {
                const Opd t = tv();
                const uint8_t md = o.mods;
                Opd plain = o;
                plain.mods = 0;
                valu(VOp::kMov, t, plain);
                o = t, o.mods = md;
                continue;
            }
            bus[nbus++] = o;
        }
        MInst m;
        m.k = Mk::kValu, m.op = static_cast<uint16_t>(op), m.d = d, m.a = k;
        m.fl = static_cast<uint16_t>((clamp ? kFClamp : 0) | (vop3 ? kFCompr : 0)); // kFCompr: VOP3 encoding
        for (uint8_t i = 0; i < ns; ++i) m.s[i] = s[i];
        put(m);
    }
    // Bitwise modifiers for operands that take none (copies, stores, integer use)
    Opd plain(Opd o) {
        if (!o.mods) return o;
        const uint8_t md = o.mods;
        o.mods = 0;
        const Opd t = tv();
        if (md & kAbs && md & kNeg) valu(VOp::kOr, t, L(0x80000000u), o);
        else if (md & kAbs)         valu(VOp::kAnd, t, L(0x7FFFFFFFu), o);
        else                        valu(VOp::kXor, t, L(0x80000000u), o);
        return t;
    }
    Opd vgpr(Opd o) { // any operand as a VGPR
        o = plain(o);
        if (is_v(o)) return o;
        const Opd t = tv();
        valu(VOp::kMov, t, o);
        return t;
    }

    // --- IR register access ---
    uint32_t& slot(Vec<uint32_t>& v, uint32_t idx, uint8_t c) { return v[idx * 4u + c]; }
    uint32_t temp_reg(uint32_t t, uint8_t c) {
        uint32_t& r = slot(temp_vr, t, c);
        if (r == kNone) r = uniform[t * 4u + c] ? vreg(Rc::kS, 1, 1, kRegDemote) : vreg(Rc::kV, 1, 1, kRegSpill);
        return r;
    }
    uint32_t io_reg(Vec<uint32_t>& v, uint32_t i, uint8_t c) {
        uint32_t& r = slot(v, i, c);
        if (r == kNone) r = vreg(Rc::kV, 1, 1, kRegSpill);
        return r;
    }
    const ScrArray* arr_of(uint32_t t) const { return temp_arr[t] >= 0 ? &arrays[static_cast<uint32_t>(temp_arr[t])] : nullptr; }

    Opd tab_ptr() { return R(r_tab); }

    // Scratch V# of the stage's table and the wave offset (SPI scratch wave offset SGPR after the user SGPRs)
    Opd scr_rsrc() { return R(r_scr); }
    Opd wave_off() { return R(r_wave_off); }

    // Per-lane offset of a temp array access as a VGPR, or kNo for a direct one; cond: in-range lanes (S2)
    Opd array_offset(const ScrArray& a, uint32_t index, uint32_t rel, uint8_t rel_comp, Opd& cond, uint32_t& imm) {
        imm = a.base + (index - a.first) * 16u;
        cond = {};
        if (rel == kNone) return {};
        // e = rel + index - first; in range when e < len (unsigned); out-of-range lanes use the dummy slot
        const Opd relv = vgpr(fetch_temp(rel, rel_comp));
        const Opd e = tv();
        valu(VOp::kAddI, e, L(index - a.first), relv);
        const Opd off = tv();
        valu(VOp::kLshlrev, off, L(4u), e);
        const Opd off2 = tv();
        valu(VOp::kAddI, off2, L(a.base), off);
        cond = R(vreg(Rc::kS, 2, 2));
        valu(VOp::kCmpGtU, cond, L(a.len), e);
        const Opd dummy = tv();
        valu(VOp::kMov, dummy, L(dummy_off));
        const Opd sel = tv();
        valu(VOp::kCndmask, sel, dummy, off2, cond);
        imm = 0;
        return sel;
    }
    void scratch_access(bool store, Opd data, Opd voff, uint32_t imm) {
        meta.uses_scratch = true;
        Opd so = wave_off();
        if (imm >= 4096u) { // swizzled: the unswizzled SGPR offset of dword slot n is n * 256 bytes
            const Opd t = ts();
            sop2(kSAddU32, t, so, L((imm & ~3u) * 64u));
            so = t, imm &= 3u;
        }
        mubuf(store ? kBufStore1 : kBufLoad1, data, voff, scr_rsrc(), so, imm,
              static_cast<uint16_t>((store ? kFStore : 0) | (voff.k != Opd::kNo ? kFOffen : 0)));
    }

    Opd fetch_temp(uint32_t t, uint8_t c) {
        if (arr_of(t)) {
            S::Src s;
            s.file = S::File::kTemp, s.index = t, s.swizzle = S::kSwzId;
            return fetch(s, c, false);
        }
        const uint32_t r = temp_reg(t, c);
        src_regs.push(r);
        return R(r);
    }

    // Component c (after the swizzle) of a source, with float modifiers when fmods
    Opd fetch(const S::Src& s, uint8_t c, bool fmods) {
        Opd o;
        switch (s.file) {
            case S::File::kTemp: {
                const ScrArray* a = arr_of(s.index);
                if (!a) {
                    if (s.rel != S::kNoRel) { ok = false; return {}; }
                    const uint32_t r = temp_reg(s.index, c);
                    src_regs.push(r);
                    o = R(r);
                    break;
                }
                CacheEnt* ce = nullptr;
                for (CacheEnt& e : cache)
                    if (e.kind == 2 && e.index == s.index && e.rel == s.rel && e.rel_comp == s.rel_comp) ce = &e;
                if (!ce) {
                    // one vreg per component (consecutive numbers), each loaded in place
                    CacheEnt e{2, 0, s.index, s.rel, s.rel_comp, vreg(Rc::kV), 0};
                    for (uint8_t k = 1; k < 4; ++k) vreg(Rc::kV);
                    cache.push(e);
                    ce = &cache.back();
                }
                if (!(ce->mask & (1u << c))) {
                    Opd cond;
                    uint32_t imm = 0;
                    const Opd voff = array_offset(*a, s.index, s.rel, s.rel_comp, cond, imm);
                    const Opd d = R(ce->vr + c), t = cond.k != Opd::kNo ? tv() : d;
                    scratch_access(false, t, voff, imm + c * 4u);
                    wait_vm();
                    if (cond.k != Opd::kNo) valu(VOp::kCndmask, d, H(kInl0), t, cond);
                    ce->mask |= static_cast<uint8_t>(1u << c);
                }
                o = R(ce->vr + c);
                break;
            }
            case S::File::kInput:
                if (gs && s.index < gs_slot.size() && gs_slot[s.index] >= 0) {
                    o = gs_input(s, c);
                    break;
                }
                if ((tcs || tes) && s.index < tess_slot.size() && tess_slot[s.index] >= 0) {
                    o = tess_input(s, c);
                    break;
                }
                o = R(io_reg(in_vr, s.index, c));
                break;
            case S::File::kOutput:
                if (tcs) {
                    o = tcs_output(s, c);
                    break;
                }
                o = R(io_reg(out_vr, s.index, c));
                src_regs.push(o.v);
                break;
            case S::File::kImm: {
                uint32_t bits = ir.imm[s.index * 4u + c];
                if (fmods) {
                    if (s.abs) bits &= 0x7FFFFFFFu;
                    if (s.neg) bits ^= 0x80000000u;
                }
                return L(bits);
            }
            case S::File::kConst: {
                if (s.buf >= kMaxPipeCbufs) { ok = false; return {}; }
                const bool rel = s.rel != S::kNoRel;
                CacheEnt* ce = nullptr;
                for (CacheEnt& e : cache)
                    if (e.kind == (rel ? 1 : 0) && e.buf == s.buf && e.index == s.index && e.rel == s.rel &&
                        e.rel_comp == s.rel_comp)
                        ce = &e;
                if (!ce) {
                    const Opd desc = cbuf_desc(s.buf);
                    CacheEnt e{static_cast<uint8_t>(rel ? 1 : 0), s.buf, s.index, s.rel, s.rel_comp, kNone, 0};
                    if (!rel) {
                        e.vr = smrd(kSmBuf4, desc, s.index * 16u, 4).v;
                        wait_lgkm();
                    } else {
                        // c[buf][index + r.c]: BUFFER_LOAD_DWORDX4 at 16 * (index + rel); the V# bounds reads to 0
                        const Opd relv = vgpr(fetch_temp(s.rel, s.rel_comp));
                        const Opd t = tv();
                        valu(VOp::kAddI, t, L(s.index), relv);
                        // indices past 2^28 vec4s (negative ones included) must not wrap into the buffer
                        const Opd tc = tv(), o2 = tv();
                        valu(VOp::kMinU, tc, L(0x0FFFFFFFu), t);
                        valu(VOp::kLshlrev, o2, L(4u), tc);
                        e.vr = vreg(Rc::kV, 4, 1);
                        mubuf(kBufLoad4, R(e.vr), o2, desc, H(kInl0), 0, kFOffen);
                        wait_vm();
                    }
                    cache.push(e);
                    ce = &cache.back();
                }
                o = R(ce->vr, c);
                break;
            }
            default:
                ok = false;
                return {};
        }
        if (fmods) o.mods = static_cast<uint8_t>((s.abs ? kAbs : 0) | (s.neg ? kNeg : 0));
        return o;
    }

    // Constant buffer, storage buffer and image descriptors: loaded once in the prologue, reloaded when spilled
    Opd table_desc(uint32_t& slot, uint32_t tab, uint32_t i, uint32_t off = 0, uint8_t size = 4) {
        if (slot == kNone) {
            MInst m;
            m.k = Mk::kSmrd, m.op = size == 8 ? kSmLoad8 : kSmLoad4, m.s[0] = R(tab), m.a = i * 16u + off;
            const uint32_t v = vreg(Rc::kS, size, 4, kRegRemat);
            m.d = R(v);
            regs[v].remat = static_cast<uint32_t>(remat.size());
            remat.push(m);
            slot = v;
        }
        return R(slot);
    }
    Opd cbuf_desc(uint32_t buf) {
        meta.cbuf_mask |= 1u << buf;
        return table_desc(cb_desc[buf], r_cb, buf);
    }
    // CS: the storage buffer table; graphics stages: the table at the address in the texture table
    Opd sbuf_desc(uint32_t unit) {
        meta.sbuf_mask |= 1u << unit;
        return table_desc(sb_desc[unit], r_sbuf, unit);
    }
    // Storage image table entry e (GcnImgEntry): the T# or V#, then w, h, d, pitch, slice, shift, atomics, tsharp
    Opd img_desc(uint32_t e) { return table_desc(im_desc[e], r_img, 0, e * kGcnImgEntryBytes, 8); }
    Opd img_geo(uint32_t e) { return table_desc(im_geo[e], r_img, 0, e * kGcnImgEntryBytes + 32u, 8); }

    // --- destinations ---
    struct DstPlan {
        Opd target[4]; // where the result of component c is written
        uint32_t ir[4]; // IR component vreg (kNone: scratch array)
        bool def[4] = {}; // component c through a temp, copied (or stored to the scratch array) by commit_dst
        uint8_t order[4] = {0, 1, 2, 3}; // evaluation order of the components (kLater)
        Opd arr_off, arr_cond;
        uint32_t arr_imm = 0;
    };
    DstPlan dp;

    // Hazard of writing a destination component in place: kAll any source, kLater sources of components evaluated
    // later (comp_first ranges, dp.order), kNone (all sources read before the first write); only hazards defer
    enum class Haz : uint8_t { kAll, kLater, kNone };
    uint32_t comp_first[5] = {};
    bool reads(uint8_t j, uint32_t r) const {
        for (uint32_t i = comp_first[j]; i < comp_first[j + 1]; ++i)
            if (src_regs[i] == r) return true;
        return false;
    }
    // kLater: a component is evaluated after the other components reading its register, cycles defer the lowest
    void order_dst(uint8_t mask) {
        uint8_t left = mask, n = 0;
        while (left) {
            uint8_t pick = 4;
            for (uint8_t c = 0; c < 4 && pick == 4; ++c) {
                if (!((left >> c) & 1u)) continue;
                bool read = false;
                for (uint8_t j = 0; j < 4; ++j)
                    read |= j != c && ((left >> j) & 1u) && reads(j, dp.ir[c]);
                if (!read) pick = c;
            }
            if (pick == 4) pick = static_cast<uint8_t>(__builtin_ctz(left));
            dp.order[n++] = pick;
            left &= static_cast<uint8_t>(~(1u << pick));
        }
        for (uint8_t c = 0; c < 4; ++c)
            if (!((mask >> c) & 1u)) dp.order[n++] = c;
    }
    bool plan_dst(const S::Dst& d, Haz hz = Haz::kAll) {
        dp = DstPlan{};
        const ScrArray* a = d.file == S::File::kTemp ? arr_of(d.index) : nullptr;
        if (d.file != S::File::kTemp && d.file != S::File::kOutput) return false;
        if (d.rel != S::kNoRel && !a) return false;
        if (a) {
            dp.arr_off = array_offset(*a, d.index, d.rel, d.rel_comp, dp.arr_cond, dp.arr_imm);
        }
        for (uint8_t c = 0; c < 4; ++c) {
            dp.ir[c] = kNone;
            if (!((d.mask >> c) & 1u)) continue;
            dp.def[c] = a != nullptr;
            if (a) continue;
            dp.ir[c] = d.file == S::File::kTemp ? temp_reg(d.index, c) : io_reg(out_vr, d.index, c);
        }
        if (hz == Haz::kLater && !a) order_dst(d.mask & 0xFu);
        for (uint8_t k = 0; k < 4 && hz != Haz::kNone && !a; ++k) {
            const uint8_t c = dp.order[k];
            if (!((d.mask >> c) & 1u)) continue;
            if (hz == Haz::kAll) {
                for (uint32_t i = 0; i < src_regs.size(); ++i)
                    dp.def[c] |= src_regs[i] == dp.ir[c];
                continue;
            }
            for (uint8_t l = k + 1; l < 4; ++l)
                dp.def[c] |= reads(dp.order[l], dp.ir[c]);
            for (uint32_t i = comp_first[4]; i < src_regs.size(); ++i)
                dp.def[c] |= src_regs[i] == dp.ir[c];
        }
        for (uint8_t c = 0; c < 4; ++c) {
            if (!((d.mask >> c) & 1u)) continue;
            if (!dp.def[c]) dp.target[c] = R(dp.ir[c]);
            else dp.target[c] = (dp.ir[c] != kNone && regs[dp.ir[c]].rc == Rc::kS) ? ts() : tv();
        }
        return true;
    }
    // Writes the deferred results: copies, or stores to the scratch array (out-of-range lanes hit the dummy slot)
    void commit_dst(const S::Dst& d) {
        for (uint8_t c = 0; c < 4; ++c) {
            if (!((d.mask >> c) & 1u) || !dp.def[c]) continue;
            if (dp.ir[c] != kNone) copy(R(dp.ir[c]), dp.target[c]);
            else scratch_access(true, vgpr(dp.target[c]), dp.arr_off, dp.arr_imm + c * 4u);
        }
    }
    // Result value of component c from an operand (sat clamps floats to [0, 1])
    void write(uint8_t c, Opd val, bool sat) {
        const Opd t = dp.target[c];
        if (sat) valu(VOp::kMulF, t, H(kInlF1), val, {}, true);
        else if (val.mods) copy(t, plain(val));
        else copy(t, val);
    }

    // The last kKeepCbuf constant loads of a basic block are reused (their SGPR quads cannot spill); temp-dependent
    // loads hold for one instruction
    static constexpr uint32_t kKeepCbuf = 6;
    uint32_t cache_blk = kNone;
    void begin_inst() {
        if (cache_blk != cur_blk()) cache.clear();
        cache_blk = cur_blk();
        uint32_t keep = 0;
        for (uint32_t i = 0; i < cache.size(); ++i) keep += cache[i].kind == 0;
        uint32_t n = 0;
        for (uint32_t i = 0; i < cache.size(); ++i)
            if (cache[i].kind == 0 && keep-- <= kKeepCbuf) cache[n++] = cache[i];
        cache.resize(n);
        src_regs.clear();
    }

    // GS input component: ESGS ring dword (vertex offset + (slot * 4 + c) * 64) * 4 (radeonsi gfx6 layout), the
    // vertex offsets in v0, v1, v3..v6 picked by a relative vertex number
    Opd gs_input(const S::Src& s, uint8_t c) {
        CacheEnt* ce = nullptr;
        for (CacheEnt& e : cache)
            if (e.kind == 3 && e.buf == s.buf && e.index == s.index && e.rel == s.rel && e.rel_comp == s.rel_comp) ce = &e;
        if (!ce) {
            CacheEnt e{3, s.buf, s.index, s.rel, s.rel_comp, vreg(Rc::kV), 0};
            for (uint8_t k = 1; k < 4; ++k) vreg(Rc::kV);
            if (!cache.push(e)) { ok = false; return {}; }
            ce = &cache.back();
        }
        if (!(ce->mask & (1u << c))) {
            auto voff = [&](uint32_t v) { return R(fixed(Rc::kV, v < 2u ? v : v + 1u)); };
            Opd vo;
            if (s.rel == S::kNoRel) {
                if (s.buf >= 6u) { ok = false; return {}; }
                vo = voff(s.buf);
            } else {
                const Opd rv = vgpr(fetch_temp(s.rel, s.rel_comp)), vn = tv();
                valu(VOp::kAddI, vn, L(s.buf), rv);
                vo = voff(0);
                for (uint32_t v = 1; v < S::gs_prim_vertices(ir.gs_in); ++v) {
                    const Opd is = R(vreg(Rc::kS, 2, 2)), t = tv();
                    valu(VOp::kCmpEqU, is, L(v), vn);
                    valu(VOp::kCndmask, t, vo, voff(v), is);
                    vo = t;
                }
            }
            const uint32_t imm = (static_cast<uint32_t>(gs_slot[s.index]) * 4u + c) * 256u;
            const Opd a = tv();
            valu(VOp::kLshlrev, a, H(128u + 2u), vo);
            Opd addr = a;
            if (imm >= 4096u) addr = tv(), valu(VOp::kAddI, addr, L(imm), a);
            mubuf(kBufLoad1, R(ce->vr + c), addr, R(r_esgs), H(kInl0), imm >= 4096u ? 0u : imm,
                  static_cast<uint16_t>(kFOffen | kFGlc));
            wait_vm();
            ce->mask |= static_cast<uint8_t>(1u << c);
        }
        return R(ce->vr + c);
    }
    // --- tessellation (radeonsi GFX6-8 layout, ac_nir_lower_tess_io_to_mem) ---
    void ds(uint16_t op, Opd d, Opd addr, Opd data, uint32_t off) {
        MInst m;
        m.k = Mk::kDs, m.op = op, m.s[0] = addr, m.s[1] = data, m.d = d, m.a = off, m.fl = kFEarly;
        put(m);
    }
    // Vertex number of a relative input or output access, clamped to the patch's last vertex (count - 1 in last)
    Opd rel_vertex(const S::Src& s, Opd last) {
        const Opd rv = vgpr(fetch_temp(s.rel, s.rel_comp)), vn = tv(), cl = tv();
        valu(VOp::kAddI, vn, L(s.buf), rv);
        valu(VOp::kMinU, cl, last, vn);
        return cl;
    }
    // HS input: LDS at (rel patch * input vertices + vertex) * stride + slot * 16; TES input: offchip ring at
    // slot * attribute stride + (rel patch * output vertices + vertex) * 16, patch inputs at the patch base + slot *
    // patch stride + rel patch * 16
    Opd tess_input(const S::Src& s, uint8_t c) {
        CacheEnt* ce = nullptr;
        for (CacheEnt& e : cache)
            if (e.kind == 4 && e.buf == s.buf && e.index == s.index && e.rel == s.rel && e.rel_comp == s.rel_comp) ce = &e;
        if (!ce) {
            CacheEnt e{4, s.buf, s.index, s.rel, s.rel_comp, vreg(Rc::kV), 0};
            for (uint8_t k = 1; k < 4; ++k) vreg(Rc::kV);
            if (!cache.push(e)) { ok = false; return {}; }
            ce = &cache.back();
        }
        if (!(ce->mask & (1u << c))) {
            const uint32_t slot = static_cast<uint32_t>(tess_slot[s.index]);
            const Opd d = R(ce->vr + c);
            if (tcs) {
                Opd a = R(r_inb);
                uint32_t off = slot * 16u + c * 4u;
                if (s.rel == S::kNoRel) {
                    off += s.buf * in_stride;
                } else {
                    const Opd last = tv(), vb = tv();
                    a = tv();
                    valu(VOp::kSubI, last, R(r_lay, 5), H(128u + 1u));
                    valu(VOp::kMulLoU, vb, rel_vertex(s, last), L(in_stride));
                    valu(VOp::kAddI, a, vb, R(r_inb));
                }
                if (off >= 65536u) { ok = false; return {}; }
                ds(kDsRead, d, a, {}, off);
                wait_lgkm();
            } else if (S::patch_io(ir.inputs[s.index].sem)) {
                const Opd so = ts(), t = ts();
                sop2(kSMulI32, t, R(r_lay, 2), L(slot));
                sop2(kSAddU32, so, t, R(r_lay, 1));
                const Opd so2 = ts();
                sop2(kSAddU32, so2, so, R(r_oc));
                const Opd a = tv();
                valu(VOp::kLshlrev, a, H(128u + 4u), R(r_rp));
                mubuf(kBufLoad1, d, a, R(r_off), so2, c * 4u, static_cast<uint16_t>(kFOffen | kFGlc));
                wait_vm();
            } else {
                const Opd so = ts(), t = ts();
                sop2(kSMulI32, t, R(r_lay, 0), L(slot));
                sop2(kSAddU32, so, t, R(r_oc));
                Opd a = tv();
                if (s.rel == S::kNoRel) {
                    valu(VOp::kAddI, a, L(s.buf * 16u), R(r_pvb));
                } else {
                    const Opd last = tv(), vb = tv();
                    valu(VOp::kSubI, last, R(r_lay, 3), H(128u + 1u));
                    valu(VOp::kLshlrev, vb, H(128u + 4u), rel_vertex(s, last));
                    valu(VOp::kAddI, a, vb, R(r_pvb));
                }
                mubuf(kBufLoad1, d, a, R(r_off), so, c * 4u, static_cast<uint16_t>(kFOffen | kFGlc));
                wait_vm();
            }
            ce->mask |= static_cast<uint8_t>(1u << c);
        }
        return R(ce->vr + c);
    }
    // HS output read back from LDS: per-vertex ones of output vertex n at n * vertex stride + slot * 16, patch ones
    // after the vertices of the patch
    Opd tcs_output(const S::Src& s, uint8_t c) {
        if (s.index >= out_lds.size() || out_lds[s.index] < 0) { ok = false; return {}; }
        const bool patch = S::patch_io(ir.outputs[s.index].sem);
        uint32_t off = (patch ? out_patch_off : 0u) + static_cast<uint32_t>(out_lds[s.index]) * 16u + c * 4u;
        Opd a = R(r_ob);
        if (!patch && s.rel == S::kNoRel) {
            off += s.buf * out_vstride;
        } else if (!patch) {
            const Opd vb = tv();
            a = tv();
            valu(VOp::kMulLoU, vb, rel_vertex(s, L(ir.patch_vertices - 1u)), L(out_vstride));
            valu(VOp::kAddI, a, vb, R(r_ob));
        }
        if (off >= 65536u) { ok = false; return {}; }
        const Opd d = tv();
        ds(kDsRead, d, a, {}, off);
        wait_lgkm();
        return d;
    }
    // HS output write: also to LDS where the HS reads it (patch outputs and levels always)
    void tcs_mirror(const S::Dst& dst) {
        if (dst.file != S::File::kOutput || dst.index >= out_lds.size() || out_lds[dst.index] < 0) return;
        const bool patch = S::patch_io(ir.outputs[dst.index].sem);
        const uint32_t off = (patch ? out_patch_off : 0u) + static_cast<uint32_t>(out_lds[dst.index]) * 16u;
        if (off + 16u > 65536u) { ok = false; return; }
        for (uint8_t c = 0; c < 4; ++c)
            if (dst.mask >> c & 1u) ds(kDsWrite, {}, R(patch ? r_ob : r_ovb), R(io_reg(out_vr, dst.index, c)), off + c * 4u);
    }

    void gs_msg(uint16_t msg) {
        sop1(kSMovB32, H(kM0), R(r_wave));
        sopp(kPNop); // VI: SALU M0 write before s_sendmsg
        sopp(kPSendmsg, msg);
    }
    // EMIT and CUT are skipped without lanes: s_sendmsg with EXEC 0 may lock up the SQ (LLVM's
    // hasUnwantedEffectsWhenEXECEmpty), and code after a break or an untaken branch runs with EXEC 0
    void gs_msg_lanes(uint16_t msg, bool wait_vm) {
        const uint32_t pre = cur_blk(), skip = new_label();
        branch(kPExecz, skip);
        const uint32_t body = new_block();
        edge(pre, body);
        if (wait_vm) sopp(kPWait, 0x0F70u); // vmcnt(0): the vertex is in the ring when the VGT counts it
        gs_msg(msg);
        const uint32_t after = new_block();
        place_label(skip);
        edge(body, after), edge(pre, after);
    }
    // Emit: the outputs of lanes below gs_max_vertices go to the stream's GSVS ring at dword (k * max + count) of
    // each output component k, in a V# swizzled across the lanes (radeonsi), then GS EMIT; EndPrim: GS CUT; the
    // stream in bits 8-9 of the message
    bool gs_emit(bool emit, uint8_t stream) {
        if (stream >= S::kMaxVertexStreams || r_cnt[stream] == kNone) return false;
        if (!emit) return gs_msg_lanes(static_cast<uint16_t>(kMsgGsCut | stream << 8), false), true;
        const uint32_t n_out = static_cast<uint32_t>(ir.outputs.size()), mx = ir.gs_max_vertices, cnt = r_cnt[stream];
        const Opd in = R(vreg(Rc::kS, 2, 2)), save = R(vreg(Rc::kS, 2, 2)), off = tv();
        valu(VOp::kCmpGtU, in, L(mx), R(cnt));
        valu(VOp::kLshlrev, off, H(128u + 2u), R(cnt));
        Vec<Opd> addr;
        for (uint32_t k = 0; k < n_out * 4u; ++k) {
            const uint32_t base = k * mx * 4u;
            if (base < 4096u) continue;
            const Opd t = tv();
            valu(VOp::kAddI, t, L(base), off);
            if (!addr.push(t)) return false;
        }
        sop1(kSMovB64, save, H(kExec));
        sop2(kSAndB64, H(kExec), H(kExec), in);
        for (uint32_t k = 0, big = 0; k < n_out * 4u; ++k) {
            const uint32_t base = k * mx * 4u;
            const Opd a = base < 4096u ? off : addr[big++];
            mubuf(kBufStore1, R(io_reg(out_vr, k / 4u, static_cast<uint8_t>(k % 4u))), a, R(r_gsvs[stream]), R(r_gs2vs),
                  base < 4096u ? base : 0u, static_cast<uint16_t>(kFStore | kFOffen | kFGlc | kFSlc));
        }
        gs_msg_lanes(static_cast<uint16_t>(kMsgGsEmit | stream << 8), true);
        sop1(kSMovB64, H(kExec), save);
        valu(VOp::kAddI, R(cnt), H(128u + 1u), R(cnt));
        return true;
    }

    bool emit_inst(const S::Inst& ins);
    bool emit_inst1(const S::Inst& ins);
    bool emit_alu(const S::Inst& ins);
    bool emit_double(const S::Inst& ins);
    void tex_coords(const TexGeom& g, Opd* c, bool round, Opd* d = nullptr);
    void cube_derivs(Opd sc, Opd tc, Opd ma, Opd id, Opd rma, Opd* d);
    uint8_t tex_addr(const TexGeom& g, const Opd* c, Opd* slot, uint8_t n);
    bool emit_sample(const S::Inst& ins);
    bool emit_fetch(const S::Inst& ins);
    bool emit_size(const S::Inst& ins);
    bool emit_gather_lod(const S::Inst& ins);
    bool emit_txd(const S::Inst& ins);
    bool emit_cf(const S::Inst& ins);
    bool emit_mem(const S::Inst& ins);
    bool emit_img(const S::Inst& ins);

    // V# of a texel buffer unit, in place of its T#
    Opd texbuf_desc(uint8_t unit) {
        meta.tex_mask |= 1u << unit;
        const Opd v = smrd(kSmLoad4, tab_ptr(), gcn_tex_dw(unit) * 4u, 4);
        wait_lgkm();
        return v;
    }
    // T# (and S#) of a unit as S vregs
    void tex_desc(uint8_t unit, bool sampler, Opd& t, Opd& s) {
        meta.tex_mask |= 1u << unit;
        t = smrd(kSmLoad8, tab_ptr(), gcn_tex_dw(unit) * 4u, 8);
        s = sampler ? smrd(kSmLoad4, tab_ptr(), (gcn_tex_dw(unit) + 8u) * 4u, 4) : Opd{};
        wait_lgkm();
    }
    // Collects values into a contiguous address group for MIMG
    Opd collect(const Opd* v, uint32_t n) {
        const uint8_t size = static_cast<uint8_t>(n <= 4 ? n : n <= 8 ? 8 : 16);
        const Opd g = R(vreg(Rc::kV, size, 1));
        for (uint32_t i = 0; i < n; ++i) copy(R(g.v, static_cast<uint8_t>(i)), plain(v[i]));
        return g;
    }
    // gather4 returns four texels of the one dmask component
    Opd mimg(uint16_t op, Opd vaddr, Opd t, Opd s, uint8_t dmask, uint16_t fl, bool gather4 = false) {
        const uint8_t n = gather4 ? 4 : static_cast<uint8_t>(__builtin_popcount(dmask));
        const Opd d = R(vreg(Rc::kV, n, 1));
        MInst m;
        m.k = Mk::kMimg, m.op = op, m.d = d, m.s[0] = vaddr, m.s[1] = t, m.s[2] = s, m.a = dmask;
        m.fl = static_cast<uint16_t>(fl | kFEarly);
        put(m);
        wait_vm();
        return d;
    }

    // Channel c of parameter p: v_interp_p1 / p2 with (i, j), v_interp_mov P0 without them
    void intrp(Opd d, uint32_t p, uint8_t c, Opd i, Opd j) {
        MInst m;
        m.k = Mk::kIntrp, m.d = d, m.a = p, m.b = c;
        if (i.k == Opd::kNo) {
            m.op = 2, m.fl = kFEarly;
            put(m);
            return;
        }
        m.op = 0, m.s[0] = i, m.fl = kFEarly;
        put(m);
        m.op = 1, m.s[0] = j, m.fl = kFDefReads | kFEarly;
        put(m);
    }
    // Quad difference of x along the raster's x or y (ds_swizzle of the lanes)
    void quad_diff(Opd d, Opd x, bool dx, bool sat) {
        const Opd vl = tv(), vh = tv();
        MInst m;
        m.k = Mk::kDs, m.op = vi() ? 0x3Du : 0x35u, m.d = vl, m.s[0] = vgpr(x), m.a = dx ? 0x80A0u : 0x8044u; // ds_swizzle_b32
        put(m);
        m.d = vh, m.a = dx ? 0x80F5u : 0x80EEu;
        put(m);
        wait_lgkm();
        valu(VOp::kSubF, d, vh, vl, {}, sat);
    }
    bool emit_interp(const S::Inst& ins);

    void exp(uint8_t target, const Opd* v, uint8_t en, uint16_t fl) {
        MInst m;
        m.k = Mk::kExp, m.a = target, m.b = en, m.fl = fl;
        for (uint8_t i = 0; i < 4; ++i) m.s[i] = v[i];
        put(m);
    }
};

void find_uniform(Cg& g);
bool find_arrays(Cg& g);
bool insert_at(Cg& g, uint32_t pos, const Vec<MInst>& ins);
bool cg_zero_entry_temps(Cg& g);
bool cg_ra_and_encode(Cg& g, GcnGen gen, const S::Module& ir, const GcnCgOpts& opts,
                      uint32_t hw_sgprs, uint32_t hw_vgprs, GcnShaderProg& out_prog, GcnPipeShader& out_meta);

} // namespace fb::gcn::cg
